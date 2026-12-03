#!/usr/bin/env python3
"""Voice-stack decision layer: turn ASR text into confirmed intents.

Explicit visual mode commands execute through the task coordinator. Relative
navigation and legacy approach requests retain their confirmation step.
It speaks through /decision/speak (model_service TTS).
"""

import argparse
import json
import re
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from robot_base_msgs.msg import DecisionIntent, TaskStatus
from robot_base_msgs.srv import SetTask

from .priority import CONFIRMED_VOICE, STOP
from .voice_commands import NEGATED, VISUAL_HINT, visual_command


APPROACH_WORDS = ('丢垃圾', '扔垃圾')
# "过来一下" and its variants are a pure voice acknowledgement: they must
# never claim motion ownership or dispatch a chassis command.
SUMMON_WORDS = (
    '过来', '过来一下', '过来吧', '来一下', '来找我', '到我身边',
    '到我这里', '来我这边',
)
MOVE_RE = re.compile(
    r'(向前|向后|向左|向右|往前|往后|往左|往右|前|后|左|右)'
    r'\s*(?:走|移动|走个|走大约)?\s*'
    r'([0-9]+(?:\.[0-9]+)?|[一二三四五六七八九十两]+)\s*米')
POSITIVE = ('好的', '好', '是', '可以', '需要', '确认', '对', '行', '嗯')
NEGATIVE = ('不用', '不要', '不好', '取消', '停', '算了', '不是', '别')
STOP_WORDS = ('停止跟随', '结束跟随', '停止', '停下', '停下来', '别动', '不要动', '取消任务')
DIRECTION = {
    '前': ('forward', '前方'), '向前': ('forward', '前方'),
    '往前': ('forward', '前方'),
    '后': ('backward', '后方'), '向后': ('backward', '后方'),
    '往后': ('backward', '后方'),
    '左': ('left', '左侧'), '向左': ('left', '左侧'),
    '往左': ('left', '左侧'),
    '右': ('right', '右侧'), '向右': ('right', '右侧'),
    '往右': ('right', '右侧'),
}
CN_NUM = {'一': 1, '二': 2, '两': 2, '三': 3, '四': 4, '五': 5,
          '六': 6, '七': 7, '八': 8, '九': 9, '十': 10}


def _number(text):
    if text in CN_NUM:
        return float(CN_NUM[text])
    try:
        return float(text)
    except ValueError:
        return None


class VoiceDecision(Node):
    def __init__(self, execute=False, preview=True):
        super().__init__('voice_decision')
        self.declare_parameter('confirmation_timeout_s', 30.0)
        self.timeout = float(
            self.get_parameter('confirmation_timeout_s').value)
        self.execute = bool(execute)
        self.preview = bool(preview)

        self.pending = None
        self.last_state = 'idle'
        self.last_detail = ''
        self.request_id = ''
        self.dispatch = None
        self.last_task_status = None

        self.create_subscription(String, '/asr', self.on_asr, 5)
        self.create_subscription(Bool, '/stop_request', self.on_stop, 1)
        self.create_subscription(TaskStatus, '/decision/status', self.on_task_status, 10)
        self.intent_pub = self.create_publisher(
            DecisionIntent, '/decision/intent', 5)
        self.coordinator_client = self.create_client(
            SetTask, '/decision/set_task')
        # Transient-local so a prompt published before model_service has
        # matched the subscription is still delivered on match.
        self.speak_pub = self.create_publisher(
            String, '/decision/speak',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status_pub = self.create_publisher(
            TaskStatus, '/decision/voice_status', 5)
        self.create_timer(0.2, self.tick)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(
            f'voice decision ready (confirmation timeout {self.timeout:g}s)')

    def speak(self, text):
        msg = String()
        msg.data = text

        # Repeat briefly: a single cross-environment one-shot can be lost
        # during DDS discovery. model_service de-duplicates identical prompts.
        def _send():
            for _ in range(4):
                self.speak_pub.publish(msg)
                time.sleep(0.25)
        threading.Thread(target=_send, daemon=True).start()

    def status(self, state, detail=''):
        self.last_state, self.last_detail = state, detail
        self.publish_status()

    def publish_status(self):
        msg = TaskStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.owner = 'voice'
        msg.task = (self.pending[0] if self.pending else
                    self.dispatch['task'] if self.dispatch else 'none')
        msg.state = self.last_state
        msg.detail = self.last_detail
        msg.request_id = self.request_id
        self.status_pub.publish(msg)

    def parse_task(self, text):
        if any(word in text for word in APPROACH_WORDS):
            return 'approach_user', {}, '好的，那现在需要我去到你身边吗？'
        match = MOVE_RE.search(text)
        if match:
            direction = DIRECTION.get(match.group(1), ('forward', '前方'))
            distance = _number(match.group(2))
            if direction and distance and 0.1 <= distance <= 5.0:
                params = {'direction': direction[0],
                          'distance_m': distance, 'yaw_deg': 0.0}
                question = (f'确认向{direction[1]}走{distance:g}米吗？')
                return 'move_relative', params, question
        return None

    def on_stop(self, msg):
        if msg.data:
            self.pending = None
            self.dispatch = None
            self.status('cancelled', 'motion preempted')

    def dispatch_failed(self, detail):
        dispatch, self.dispatch = self.dispatch, None
        self.get_logger().warn(f'Voice task failed: {detail}')
        if 'bluetooth' in detail.lower():
            message = '暂时无法执行，请停止蓝牙遥控后重试。'
        elif 'unavailable' in detail.lower():
            message = '任务服务尚未就绪，请稍后重试。'
        elif 'timed out' in detail.lower():
            message = '任务切换超时，请重新下达指令。'
        else:
            message = '任务未能启动，请查看任务状态后重试。'
        # A hardcoded acknowledgement was already spoken; do not follow it
        # with a second, contradictory reply.
        if not (dispatch and dispatch.get('ack')):
            self.speak(message)
        self.status('failed', detail)

    def on_task_status(self, msg):
        self.last_task_status = msg
        dispatch = self.dispatch
        if not dispatch or not dispatch['accepted']:
            return
        stamp_ns = msg.stamp.sec*1000000000 + msg.stamp.nanosec
        if stamp_ns < dispatch['stamp_ns']:
            return
        if msg.task == dispatch['task']:
            if msg.state in ('failed', 'timeout', 'rejected'):
                self.dispatch_failed(msg.detail)
            elif msg.owner != 'coordinator' and msg.state not in ('idle', 'switching', 'stopped', 'cancelled'):
                self.dispatch = None
                if not dispatch.get('ack'):
                    label = {'visual-follow': '跟随模式', 'visual-approach': '靠近模式'}.get(msg.task)
                    self.speak('好的，已开启'+label+'。' if label else '好的，开始执行。')
                self.status('confirmed', msg.task)
        elif msg.state in ('stopped', 'cancelled') or msg.owner == 'manual':
            self.dispatch = None
            self.status('cancelled', 'task preempted')

    def send_task(self, task, params, ack=None):
        if ack:
            # Hardcoded acknowledgement: speak it now and suppress the
            # generic success/failure sentence for this dispatch.
            self.speak(ack)
        if not self.coordinator_client.service_is_ready():
            if not ack:
                self.speak('任务控制尚未就绪，请稍后重试。')
            self.status('failed', 'coordinator unavailable')
            return
        req = SetTask.Request()
        req.task, req.params_json = task, json.dumps(
            dict(params, _voice_feedback=True), ensure_ascii=False)
        req.execute, req.preview = self.execute, self.preview
        dispatch = dict(task=task, accepted=False, started=time.monotonic(),
                        stamp_ns=self.get_clock().now().nanoseconds, ack=ack)
        self.dispatch = dispatch
        self.status('switching', task)
        future = self.coordinator_client.call_async(req)
        def done(fut):
            if self.dispatch is not dispatch:
                return
            try:
                response = fut.result()
                if not response.success:
                    self.dispatch_failed(response.message)
                    return
                dispatch['accepted'] = True
                if self.last_task_status is not None:
                    self.on_task_status(self.last_task_status)
            except Exception as exc:
                self.dispatch_failed(str(exc))
        future.add_done_callback(done)

    def on_asr(self, msg):
        text = (msg.data or '').strip()
        self.get_logger().info(f'ASR: {text!r}')
        if not text:
            return
        # Stop is always immediate, never confirmed.
        if any(word in text for word in STOP_WORDS) or re.sub(r'[\s，。！？,.!?]', '', text) == '停':
            self.pending = None
            self.dispatch = None
            self.request_id = f'{int(time.time()*1000)}'
            intent = DecisionIntent()
            intent.intent = 'stop'
            intent.source = 'voice'
            intent.confirmed = True
            intent.priority = STOP
            intent.request_id = self.request_id
            intent.params_json = '{"_voice_feedback": true}'
            self.intent_pub.publish(intent)
            self.speak('好的，已停止。')
            self.status('cancelled', 'voice stop')
            return

        # Voice-only summon: acknowledge, but never create a pending task or
        # publish a motion intent.
        if any(word in text for word in SUMMON_WORDS):
            self.pending = None
            self.speak('好的，我这就过来')
            self.status('acknowledged', 'summon reply only')
            return

        parsed = self.parse_task(text)
        task = visual_command(text)
        if task:
            self.pending = None
            # Temporarily fixed reply for follow mode.
            ack = '好的，我会跟着你的' if task == 'visual-follow' else None
            self.send_task(task, {}, ack=ack)
            return
        if VISUAL_HINT.search(text):
            self.pending = None
            if NEGATED.search(text):
                self.speak('好的，不开启该模式。')
                self.status('cancelled', 'negated visual command')
            else:
                self.speak('指令没有听清，请说开启跟随模式、开启靠近模式，或停止跟随。')
                self.status('unrecognized', text)
            return
        if self.pending is not None:
            if parsed is not None:
                # A new task replaces the old proposal.
                self.propose(*parsed)
                return
            if any(word in text for word in NEGATIVE):
                self.pending = None
                self.speak('好的，已取消。')
                self.status('cancelled', 'user declined')
                return
            if any(word in text for word in POSITIVE):
                intent, params, _ = self.pending
                self.request_id = f'{int(time.time()*1000)}'
                # Use the coordinator's service for a reliable dispatch; a
                # one-shot topic publish can be missed during DDS discovery.
                self.send_task(intent, params)
                self.pending = None
                return
            return
        if parsed is not None:
            self.propose(*parsed)

    def propose(self, intent, params, question):
        self.pending = (intent, params, time.monotonic())
        self.request_id = f'{int(time.time()*1000)}'
        self.speak(question)
        self.status('confirming', question)

    def tick(self):
        if self.dispatch and time.monotonic()-self.dispatch['started'] > 10.:
            if self.coordinator_client.service_is_ready():
                self.coordinator_client.call_async(SetTask.Request(task='stop'))
            self.dispatch_failed('task response timed out')
        if self.pending is not None:
            if time.monotonic() - self.pending[2] > self.timeout:
                self.pending = None
                self.speak('没有听到确认，已取消。')
                self.status('timeout', 'confirmation timeout')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--preview', action='store_true')
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = VoiceDecision(execute=args.execute,
                         preview=args.preview or not args.execute)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
