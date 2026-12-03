"""ASR -> coordinator -> production vision/bridge, fake USB and Nav2 only."""
import argparse
import json
import os
from pathlib import Path
import struct
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import rclpy
from action_msgs.srv import CancelGoal
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from robot_base_msgs.srv import SetTask
from robot_base_msgs.srv import SanitizeGoal
from robot_base_decision.nav_decision import NavDecision
from robot_base_decision.task_coordinator import TaskCoordinator
from robot_base_decision.voice_decision import VoiceDecision
from robot_base_decision.visual_follow_node import VisualFollowNode
from robot_base_decision.vision_decision import PersonApproach

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'robot_base_bringup/scripts'))
from chassis_bridge import ChassisBridge
from goal_sanitizer import GoalSanitizer
from chassis_protocol import parse_telemetry, speed_frame, service_frame, SERVICE_HANDOFF_ACK


class FakeUsb:
    def __init__(self):
        self.frames = []
        self.name = 'fake USB'
    def write(self, data):
        self.frames.append(data)
    def read(self, size):
        return b''
    def close(self):
        pass
    def flush(self):
        pass


def telemetry(epoch=0, manual=False):
    body = struct.pack('<BBBBBHI19fIIIIII', 0xcc, 0x55, 3, 0x0c, 3, 1, 100,
                       *([0.]*19), 0, 1, 0, 0, epoch, int(manual))
    checksum = 0
    for byte in body[2:]:
        checksum ^= byte
    return parse_telemetry(body+bytes([checksum]))


class VoiceVisualHandoffTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ['ROS_DOMAIN_ID'] = '79'
        rclpy.init()
    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()
    def setUp(self):
        self.bridge = ChassisBridge()
        self.usb = FakeUsb()
        self.bridge.device, self.bridge.enabled = self.usb, True
        self.bridge.motion_inhibited = True
        self.coordinator = TaskCoordinator()
        self.coordinator.execute = True
        self.visual = VisualFollowNode(argparse.Namespace(config='', distance=None,
            execute=True, auto=False, follow=False, managed=True, http_port=0,
            http_host='127.0.0.1'))
        self.voice = VoiceDecision(execute=True, preview=False)
        self.spoken = []
        self.voice.speak = self.spoken.append
        self.peer = Node('handoff_test_peer')
        self.announcements = []
        self.peer.create_subscription(String, '/decision/follow_announcement',
            lambda msg: self.announcements.append(json.loads(msg.data)['text']), 10)
        self.task_client = self.peer.create_client(SetTask, '/decision/set_task')
        self.asr = self.peer.create_publisher(String, '/asr', 5)
        self.detections = self.peer.create_publisher(String, '/perception/person_detections', 1)
        self.epoch, self.manual, self.depth = 0, False, .6
        self.nav_requests, self.cancels, self.cancel_code = [], 0, 0
        def nav(request, response):
            self.nav_requests.append(request.task)
            response.success = True
            return response
        def cancel(request, response):
            self.cancels += 1
            response.return_code = self.cancel_code
            return response
        self.peer.create_service(SetTask, '/decision/nav_task', nav)
        self.peer.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', cancel)
        self.peer.create_timer(.05, self.publish)
        self.executor = SingleThreadedExecutor()
        for node in (self.bridge, self.coordinator, self.visual, self.voice, self.peer):
            self.executor.add_node(node)
        self.wait(lambda: self.voice.coordinator_client.service_is_ready() and
                  self.coordinator.visual_client.service_is_ready() and
                  self.coordinator.claim_client.service_is_ready() and self.visual.received_at)
    def tearDown(self):
        self.visual.close()
        for node in (self.bridge, self.coordinator, self.visual, self.voice, self.peer):
            self.executor.remove_node(node)
            node.destroy_node()
        self.executor.shutdown()
    def publish(self):
        self.bridge.on_telemetry(telemetry(self.epoch, self.manual))
        stamp = time.time()
        self.detections.publish(String(data=json.dumps(dict(source_stamp=stamp,
            depth_source_stamp=stamp, image_size=[640,480], persons=[dict(
                bbox=[260,80,120,300], conf=.9, depth_m=self.depth)]))))
    def wait(self, predicate, seconds=5.):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            self.executor.spin_once(timeout_sec=.02)
            if predicate():
                return
        self.fail('Timed out: '+str(self.visual.snapshot)+' / '+self.coordinator.state)
    def say(self, text):
        self.asr.publish(String(data=text))
    def call_task(self, task, execute=True, preview=False):
        self.wait(self.task_client.service_is_ready)
        future = self.task_client.call_async(SetTask.Request(task=task,
            params_json='{}', execute=execute, preview=preview))
        self.wait(future.done)
        return future.result()
    def test_cli_announces_after_activation_and_stop_inhibits_motion(self):
        self.assertTrue(self.call_task('visual-follow').success)
        self.wait(lambda: self.announcements == ['开启跟随'])
        self.assertTrue(self.visual.controller.active)
        self.assertEqual(self.coordinator.owner, 'visual')
        self.assertIsNone(self.coordinator.pending)
        self.assertTrue(self.call_task('stop', execute=False).success)
        self.wait(lambda: self.announcements == ['开启跟随', '停止跟随']
                  and self.bridge.motion_inhibited and not self.visual.controller.active)
    def test_cli_preview_and_failed_start_never_announce_started(self):
        self.assertTrue(self.call_task('visual-follow', preview=True).success)
        self.wait(lambda: self.coordinator.pending is None)
        self.assertEqual(self.announcements, [])
        self.cancel_code = 1
        self.assertTrue(self.call_task('visual-follow').success)
        self.wait(lambda: self.coordinator.state == 'failed')
        self.assertEqual(self.announcements, [])
    def test_cli_stop_during_claim_does_not_announce_late_start(self):
        claim = Future()
        send = self.coordinator.send
        def delayed(client, task, *args, **kwargs):
            if client is self.coordinator.claim_client and task == 'visual':
                return claim
            return send(client, task, *args, **kwargs)
        with patch.object(self.coordinator, 'send', side_effect=delayed):
            self.assertTrue(self.call_task('visual-follow').success)
            self.wait(lambda: self.coordinator.pending is not None and
                      self.coordinator.pending['phase'] == 'claim')
            self.assertTrue(self.call_task('stop', execute=False).success)
            claim.set_result(SetTask.Response(success=True))
            self.wait(lambda: self.announcements == ['停止跟随'])
            self.assertFalse(self.visual.controller.active)
    def test_navigation_stop_does_not_claim_follow_was_stopped(self):
        self.assertTrue(self.call_task('move_relative').success)
        self.wait(lambda: self.coordinator.pending is None)
        self.assertTrue(self.call_task('stop', execute=False).success)
        self.assertEqual(self.announcements, [])
    def test_voice_modes_and_depth_fallback_use_real_usb_path(self):
        self.assertFalse(self.visual.controller.active)
        self.assertEqual(self.bridge._command(), (0.,0.))
        self.say('开启靠近模式')
        self.wait(lambda: self.visual.snapshot.get('output_linear_mps', 0) > 0)
        self.assertEqual(self.visual.controller.cfg['target_distance_m'], .02)
        self.assertFalse(self.visual.controller.follow)
        self.wait(lambda: any(frame[:2]==b'\xaa\x55' and
            struct.unpack('<f',frame[3:7])[0] < 0 for frame in self.usb.frames))
        self.depth = None
        self.wait(lambda: self.visual.snapshot['state']=='approaching_without_depth')
        self.assertAlmostEqual(self.visual.snapshot['output_linear_mps'], .07)
        self.depth = .02
        self.wait(lambda: self.visual.snapshot['state']=='arrived')
        self.assertTrue(self.visual.snapshot['arrived_latched'])
        self.depth = .6
        self.say('开启跟随模式')
        self.wait(lambda: self.visual.controller.follow and self.visual.controller.active)
        self.depth = .02
        self.wait(lambda: self.visual.snapshot['state']=='holding_distance')
        self.depth = .30
        self.wait(lambda: self.visual.snapshot['output_linear_mps']>0)
        self.say('停止跟随')
        self.wait(lambda: not self.visual.controller.active and self.bridge.motion_inhibited)
        self.assertEqual(self.coordinator.task, 'none')
        self.depth = .8
        until = time.monotonic()+.5
        while time.monotonic()<until:
            self.executor.spin_once(timeout_sec=.02)
        self.assertFalse(self.visual.controller.active)
        self.assertEqual(self.bridge._command(), (0., 0.))
        self.assertEqual(self.announcements, [])  # Existing voice feedback only.
    def test_bluetooth_cancels_old_work_release_requires_new_voice_task(self):
        self.say('开启跟随模式')
        self.wait(lambda: self.visual.snapshot.get('output_linear_mps',0)>0)
        cancellations = self.cancels
        self.manual, self.epoch = True, 1
        self.wait(lambda: not self.visual.controller.active and self.cancels>cancellations)
        self.assertTrue(self.bridge.motion_inhibited)
        self.say('开启靠近模式')
        self.wait(lambda: any('暂时无法执行' in text for text in self.spoken))
        self.manual = False
        self.wait(lambda: not self.coordinator.bluetooth_active)
        until = time.monotonic()+.6
        while time.monotonic()<until:
            self.executor.spin_once(timeout_sec=.02)
        self.assertFalse(self.visual.controller.active)
        self.assertEqual(self.bridge._command(),(0.,0.))
        self.say('开启靠近模式')
        self.wait(lambda: self.visual.snapshot.get('output_linear_mps',0)>0)
        self.assertIn(service_frame(SERVICE_HANDOFF_ACK), self.usb.frames)
    def test_short_manual_press_is_not_missed_and_navigation_can_be_requested_again(self):
        self.epoch, self.manual = 2, False
        self.wait(lambda: self.bridge.motion_inhibited and self.cancels>0)
        self.wait(lambda: time.monotonic()-self.bridge.handoff_at>.5)
        self.say('向前走一米')
        self.wait(lambda: self.voice.pending is not None)
        self.say('好的')
        self.wait(lambda: 'move_relative' in self.nav_requests)
        self.assertEqual(self.bridge.mode, 3)
        self.assertFalse(self.bridge.motion_inhibited)
    def test_negated_visual_command_does_not_start(self):
        self.say('不要开启跟随模式')
        until=time.monotonic()+.5
        while time.monotonic()<until:
            self.executor.spin_once(timeout_sec=.02)
        self.assertFalse(self.visual.controller.active)

    def test_rejected_nav_cancellation_keeps_gate_closed(self):
        self.cancel_code = 1
        self.say('开启跟随模式')
        self.wait(lambda: self.coordinator.state == 'failed')
        self.assertTrue(self.bridge.motion_inhibited)
        self.assertFalse(self.visual.controller.active)

    def test_managed_web_stop_cancels_pending_start(self):
        self.visual.commands.put(('follow', {}))
        self.wait(lambda: self.coordinator.pending is not None)
        self.visual.commands.put(('stop', {}))
        self.wait(lambda: self.coordinator.state == 'stopped')
        until = time.monotonic()+.5
        while time.monotonic()<until:
            self.executor.spin_once(timeout_sec=.02)
        self.assertFalse(self.visual.controller.active)
        self.assertTrue(self.bridge.motion_inhibited)

    def test_late_claim_response_after_stop_cannot_start_visual(self):
        claim = Future()
        send = self.coordinator.send
        def delayed(client, task, *args, **kwargs):
            if client is self.coordinator.claim_client and task == 'visual':
                return claim
            return send(client, task, *args, **kwargs)
        with patch.object(self.coordinator, 'send', side_effect=delayed):
            self.say('开启跟随模式')
            self.wait(lambda: self.coordinator.pending is not None and
                      self.coordinator.pending['phase'] == 'claim')
            self.coordinator.stop('test stop while waiting for claim')
            claim.set_result(SetTask.Response(success=True))
            self.assertIsNone(self.coordinator.pending)
            self.assertFalse(self.visual.controller.active)

    def test_visual_mode_ignores_lingering_navigation_centering(self):
        self.bridge.motion_inhibited = False
        self.bridge.mode = 2
        self.bridge.remote_command = (.07, .2)
        self.bridge.last_remote = time.monotonic()
        self.bridge.center_enabled = True
        self.bridge.person_status_at = time.monotonic()
        self.bridge.person_status = dict(execute=True, active=True, state='navigating')
        self.bridge.local_guard = None
        self.assertEqual(self.bridge._command(), (.07, .2))

    def test_legacy_navigation_web_requests_also_claim_and_release_motion(self):
        legacy = PersonApproach(argparse.Namespace(config=str(Path(__file__).resolve().parents[4]/'config/person_approach.json'),
            execute=True, auto=False, follow=False, managed=True, trial=False, http_port=0))
        self.executor.add_node(legacy)
        try:
            self.wait(lambda: legacy.coordinator.service_is_ready() and
                      self.coordinator.vision_client.service_is_ready())
            legacy.commands.put(('request_start', False))
            self.wait(lambda: legacy.manual_requested and self.coordinator.task=='vision-approach')
            self.assertEqual(self.bridge.mode, 3)
            self.assertFalse(self.bridge.motion_inhibited)
            legacy.commands.put('request_stop')
            self.wait(lambda: self.coordinator.state=='stopped' and self.bridge.motion_inhibited)
            self.assertTrue(legacy.stopped)
        finally:
            legacy.cancel('test complete')
            self.executor.remove_node(legacy)
            legacy.destroy_node()

    def test_late_navigation_responses_are_cancelled_after_stop(self):
        nav = NavDecision()
        try:
            sanitized, accepted = Future(), Future()
            with patch.object(nav, 'sanitizer') as sanitizer, patch.object(nav, 'nav_client') as client:
                sanitizer.service_is_ready.return_value = True
                sanitizer.call_async.return_value = sanitized
                nav.sanitize_and_send(PoseStamped(), 'approach_pose')
                nav.cancel('stopped')
                sanitized.set_result(SanitizeGoal.Response(success=True))
                client.send_goal_async.assert_not_called()
                client.server_is_ready.return_value = True
                client.send_goal_async.return_value = accepted
                nav.send_goal(PoseStamped(), 'approach_pose')
                nav.cancel('stopped')
                handle = SimpleNamespace(accepted=True, cancel_goal_async=MagicMock())
                accepted.set_result(handle)
                handle.cancel_goal_async.assert_called_once()
                self.assertIsNone(nav.action_handle)
                self.assertEqual(nav.state, 'cancelled')
        finally:
            nav.destroy_node()

    def test_external_goal_waiting_for_claim_is_invalidated_by_task_cancellation(self):
        sanitizer = GoalSanitizer()
        try:
            claim = Future()
            with patch.object(sanitizer, 'claim_client') as client, patch.object(sanitizer, 'forward_goal') as forward:
                client.service_is_ready.return_value = True
                client.call_async.return_value = claim
                sanitizer.on_goal(PoseStamped())
                sanitizer.cancel_pending(SetTask.Request(), SetTask.Response())
                claim.set_result(SetTask.Response(success=True))
                forward.assert_not_called()
        finally:
            sanitizer.destroy_node()

    def test_observed_truncated_commands_start_and_natural_stop_ends_follow(self):
        for text in ('跟随模式。', '启跟随模式。', '你跟随我。'):
            self.say(text)
            self.wait(lambda: self.visual.controller.follow and self.visual.controller.active)
            self.wait(lambda: self.voice.last_state == 'confirmed')
            self.say('停止跟随')
            self.wait(lambda: not self.visual.controller.active and self.bridge.motion_inhibited)
            self.wait(lambda: self.voice.last_state == 'cancelled')

    def test_ambiguous_and_negated_follow_requests_never_start_and_have_feedback(self):
        for text in ('只跟随。', '介绍一下跟随模式', '不要开启跟随模式', '我不想跟随模式'):
            before = len(self.spoken)
            self.say(text)
            self.wait(lambda: len(self.spoken)>before)
            self.assertFalse(self.visual.controller.active)
            self.assertTrue(self.bridge.motion_inhibited)

    def test_activation_failure_is_reported_without_false_success(self):
        self.cancel_code = 1
        self.say('跟随模式')
        self.wait(lambda: self.voice.last_state == 'failed')
        self.assertNotIn('好的，已开启跟随模式。', self.spoken)
        self.assertNotIn('暂时无法执行，请停止蓝牙遥控后重试。', self.spoken)
        self.assertFalse(self.visual.controller.active)

    def external_status(self, stamp, code, identity=7):
        item = GoalStatus()
        item.goal_info.stamp = stamp
        item.goal_info.goal_id.uuid[0] = identity
        item.status = code
        return GoalStatusArray(status_list=[item])

    def test_follow_stop_external_navigation_finish_and_follow_again(self):
        self.say('开启跟随模式')
        self.wait(lambda: self.visual.controller.active)
        self.say('停止跟随')
        self.wait(lambda: not self.visual.controller.active and self.bridge.motion_inhibited)
        goal = PoseStamped()
        goal.header.stamp = self.peer.get_clock().now().to_msg()
        self.coordinator.on_manual_goal(goal)
        self.coordinator.on_navigation_status(self.external_status(goal.header.stamp, 2))
        self.assertEqual(self.coordinator.state, 'running')
        self.coordinator.on_navigation_status(self.external_status(goal.header.stamp, 4))
        self.assertEqual(self.coordinator.state, 'succeeded')
        self.say('启跟随模式')
        self.wait(lambda: self.visual.controller.active and self.coordinator.owner == 'visual')
        self.coordinator.on_navigation_status(self.external_status(goal.header.stamp, 6))
        self.assertEqual(self.coordinator.owner, 'visual')
        self.assertTrue(self.visual.controller.active)

    def test_old_navigation_status_cannot_complete_a_new_goal(self):
        old = self.peer.get_clock().now().to_msg()
        goal = PoseStamped()
        goal.header.stamp = self.peer.get_clock().now().to_msg()
        self.coordinator.on_manual_goal(goal)
        self.coordinator.on_navigation_status(self.external_status(old, 4, 5))
        self.assertEqual(self.coordinator.state, 'running')
        self.coordinator.on_navigation_status(self.external_status(goal.header.stamp, 6))
        self.assertEqual(self.coordinator.state, 'failed')
        self.say('跟随模式')
        self.wait(lambda: self.visual.controller.active)


if __name__ == '__main__':
    unittest.main()
