"""Cancel old tasks before granting an explicit new task motion ownership."""
import json
import time
import rclpy
from action_msgs.srv import CancelGoal
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from robot_base_msgs.msg import DecisionIntent, TaskStatus
from robot_base_msgs.srv import SetTask


def vision_task_for(task):
    return {'approach_user': 'follow', 'vision-approach': 'start'}.get(task, task)


class TaskCoordinator(Node):
    def __init__(self):
        super().__init__('task_coordinator')
        for key, value in [('initial_task', 'none'), ('execute', False),
                           ('preview', False), ('initial_delay_s', 10.)]:
            self.declare_parameter(key, value)
        self.initial_task = self.get_parameter('initial_task').value
        self.execute = bool(self.get_parameter('execute').value)
        self.preview = bool(self.get_parameter('preview').value)
        self.owner, self.task, self.state, self.detail = 'idle', 'none', 'idle', ''
        self.request_id, self.voice_state = '', 'idle'
        self.epoch, self.pending, self.bluetooth_active = 0, None, False
        self.manual_goal_since_ns = 0
        self.manual_goal_id = None
        self.vision_client = self.create_client(SetTask, '/decision/vision_task')
        self.visual_client = self.create_client(SetTask, '/decision/visual_task')
        self.nav_client = self.create_client(SetTask, '/decision/nav_task')
        self.claim_client = self.create_client(SetTask, '/chassis/claim_motion')
        self.external_cancel = self.create_client(SetTask, '/goal_sanitizer/cancel_pending')
        self.cancel_clients = [self.create_client(CancelGoal, name+'/_action/cancel_goal')
            for name in ('/navigate_to_pose', '/navigate_through_poses', '/spin',
                         '/backup', '/drive_on_heading', '/follow_path')]
        self.create_service(SetTask, '/decision/set_task', self.on_set_task)
        self.create_subscription(DecisionIntent, '/decision/intent', self.on_intent, 10)
        self.create_subscription(Bool, '/stop_request', self.on_stop, 1)
        self.create_subscription(Bool, '/chassis/manual_active', self.on_manual_active,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseStamped, '/goal_pose_safe', self.on_manual_goal, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
            self.on_navigation_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for topic in ('vision_status', 'visual_status', 'nav_status'):
            self.create_subscription(TaskStatus, '/decision/'+topic, self.on_task_status, 10)
        self.create_subscription(TaskStatus, '/decision/voice_status', self.on_voice_status, 10)
        self.status_pub = self.create_publisher(TaskStatus, '/decision/status', 5)
        # Volatile event: restarting the voice node must not replay an old mode.
        self.follow_announcement_pub = self.create_publisher(
            String, '/decision/follow_announcement', 10)
        self.create_timer(.5, self.publish_status)
        self.create_timer(.05, self.advance)
        self._initial_timer = None
        if self.initial_task not in ('none', ''):
            self._initial_timer = self.create_timer(
                float(self.get_parameter('initial_delay_s').value), self.start_initial_task)
        self.get_logger().info('task coordinator ready (waiting for explicit tasks)')

    def set_state(self, owner, task, state, detail='', request_id=''):
        self.owner, self.task, self.state, self.detail = owner, task, state, detail
        if request_id:
            self.request_id = request_id
        self.publish_status()

    def publish_status(self):
        msg = TaskStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.owner, msg.task, msg.state = self.owner, self.task, self.state
        msg.detail, msg.request_id = self.detail, self.request_id
        self.status_pub.publish(msg)

    def send(self, client, task, params=None, execute=False, preview=False):
        req = SetTask.Request()
        req.task, req.params_json = task, json.dumps(params or {})
        req.execute, req.preview = bool(execute), bool(preview)
        return client.call_async(req)

    def cancel_old_work(self):
        futures = [self.send(client, 'stop')
            for client in (self.visual_client, self.vision_client, self.nav_client,
                           self.claim_client, self.external_cancel)
            if client.service_is_ready()]
        futures.extend(client.call_async(CancelGoal.Request())
                       for client in self.cancel_clients if client.service_is_ready())
        return futures

    def begin(self, task, params, execute, preview):
        params = dict(params)
        announce = not bool(params.pop('_voice_feedback', False))
        if self.bluetooth_active:
            return False, 'Bluetooth manual control active; issue a new task after release'
        if task in ('visual-follow', 'visual-approach'):
            target, command, source = self.visual_client, task, 'visual'
        elif task in ('follow', 'preview', 'approach_user', 'vision-approach'):
            target, command, source = self.vision_client, vision_task_for(task), 'navigation'
        elif task in ('move_relative', 'approach_pose'):
            target, command, source = self.nav_client, task, 'navigation'
        else:
            return False, 'unsupported task '+task
        if not target.service_is_ready():
            return False, target.srv_name+' unavailable'
        self.epoch += 1
        self.pending = dict(epoch=self.epoch, target=target, command=command,
            source=source, params=params, execute=execute, preview=preview,
            announce=announce,
            started=time.monotonic(), phase='cancel', futures=self.cancel_old_work())
        self.set_state('coordinator', task, 'switching', 'cancelling previous tasks')
        return True, 'task queued; cancelling previous tasks'

    def fail(self, detail):
        self.pending = None
        self.cancel_old_work()
        self.set_state('coordinator', self.task, 'failed', detail)

    def advance(self):
        pending = self.pending
        if pending is None:
            return
        if time.monotonic()-pending['started'] > 6.:
            self.fail('task transition timed out')
            return
        if pending['phase'] != 'cancel' or not all(f.done() for f in pending['futures']):
            return
        try:
            for future in pending['futures']:
                response = future.result()
                if isinstance(response, SetTask.Response) and not response.success:
                    raise RuntimeError('previous task refused stop: '+response.message)
                if isinstance(response, CancelGoal.Response) and response.return_code != 0:
                    raise RuntimeError('Nav2 refused cancellation: '+str(response.return_code))
        except Exception as exc:
            self.fail(str(exc))
            return
        pending.setdefault('settled_at', time.monotonic()+.35)
        if time.monotonic() < pending['settled_at']:
            return
        if not pending['execute'] or pending['preview']:
            self.activate(pending)
            return
        if not self.claim_client.service_is_ready():
            self.fail('motion bridge unavailable')
            return
        pending['phase'] = 'claim'
        future = self.send(self.claim_client, pending['source'], execute=True)
        def claimed(future):
            if self.pending is not pending or pending['epoch'] != self.epoch:
                return
            try:
                response = future.result()
                if not response.success:
                    raise RuntimeError(response.message)
            except Exception as exc:
                self.fail(str(exc))
                return
            self.activate(pending)
        future.add_done_callback(claimed)

    def activate(self, pending):
        if self.pending is not pending or pending['epoch'] != self.epoch or self.bluetooth_active:
            return
        pending['phase'] = 'start'
        future = self.send(pending['target'], pending['command'], pending['params'],
                           pending['execute'], pending['preview'])
        def started(future):
            if self.pending is not pending or pending['epoch'] != self.epoch:
                return
            self.pending = None
            try:
                response = future.result()
                owner = ('nav' if pending['target'] is self.nav_client else
                         'vision' if pending['target'] is self.vision_client else 'visual')
                self.set_state(owner, self.task,
                    'running' if response.success else 'failed', response.message)
                if (response.success and pending['command'] == 'visual-follow'
                        and pending['execute'] and not pending['preview']
                        and pending['announce']):
                    self.announce_follow('开启跟随')
            except Exception as exc:
                self.fail(str(exc))
        future.add_done_callback(started)

    def announce_follow(self, text):
        event = dict(text=text, event_id=f'{self.epoch}-{time.time_ns()}')
        self.follow_announcement_pub.publish(
            String(data=json.dumps(event, ensure_ascii=False)))
        self.get_logger().info('Follow announcement requested: '+text)

    def stop(self, reason):
        self.epoch += 1
        self.pending = None
        self.cancel_old_work()
        self.set_state('coordinator', 'none', 'stopped', reason)

    def on_stop(self, msg):
        if msg.data:
            self.stop('stop requested; a fresh task is required')

    def on_manual_active(self, msg):
        was_active, self.bluetooth_active = self.bluetooth_active, msg.data
        if msg.data and not was_active:
            self.stop('Bluetooth manual takeover')

    def on_manual_goal(self, msg):
        self.epoch += 1
        self.pending = None
        self.manual_goal_since_ns = msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec
        if not self.manual_goal_since_ns:
            self.manual_goal_since_ns = self.get_clock().now().nanoseconds
        self.manual_goal_id = None
        for client in (self.visual_client, self.vision_client):
            if client.service_is_ready():
                self.send(client, 'stop')
        self.set_state('manual', 'manual_goal', 'running', 'new manual navigation goal')

    def on_navigation_status(self, msg):
        # Observe external goals only. Old terminal results must never overwrite
        # a newly requested visual task or a newer Foxglove goal.
        if self.owner != 'manual' or self.task != 'manual_goal' or self.pending is not None:
            return
        eligible = [item for item in msg.status_list
            if item.goal_info.stamp.sec*1000000000 + item.goal_info.stamp.nanosec
               >= self.manual_goal_since_ns]
        if not eligible:
            return
        item = max(eligible, key=lambda item: (
            item.goal_info.stamp.sec, item.goal_info.stamp.nanosec))
        goal_id = bytes(item.goal_info.goal_id.uuid)
        if self.manual_goal_id is not None and goal_id != self.manual_goal_id:
            return
        self.manual_goal_id = goal_id
        state, detail = {
            1: ('running', 'navigation goal accepted'),
            2: ('running', 'navigation executing'),
            3: ('cancelling', 'navigation cancelling'),
            4: ('succeeded', 'navigation goal reached'),
            5: ('cancelled', 'navigation goal cancelled'),
            6: ('failed', 'navigation goal aborted'),
        }.get(item.status, ('running', 'navigation pending'))
        if (state, detail) != (self.state, self.detail):
            self.get_logger().info(detail)
            self.set_state('manual', 'manual_goal', state, detail)

    def on_intent(self, msg):
        if msg.confirmed:
            request = SetTask.Request()
            request.task, request.params_json = msg.intent, msg.params_json
            request.execute, request.preview = self.execute, self.preview
            self.on_set_task(request, SetTask.Response())

    def on_set_task(self, request, response):
        task = (request.task or '').strip().lower()
        if task in ('stop', 'none', 'cancel'):
            # Existing voice acknowledgements stay in the voice path. Direct
            # service stops get a follow announcement without changing stop timing.
            announce = self.task in ('visual-follow', 'none')
            try:
                params = json.loads(request.params_json or '{}')
                announce = announce and not bool(params.get('_voice_feedback', False))
            except (ValueError, AttributeError):
                pass  # An invalid optional payload must never prevent stopping.
            self.stop('user stop')
            if announce:
                self.announce_follow('停止跟随')
            response.success, response.message = True, 'stopped'
            return response
        try:
            params = json.loads(request.params_json or '{}')
            if not isinstance(params, dict):
                raise ValueError('params must be an object')
        except (ValueError, TypeError) as exc:
            response.success, response.message = False, str(exc)
            return response
        execute = self.execute and request.execute and not request.preview
        response.success, response.message = self.begin(task, params, execute,
                                                       request.preview or not execute)
        return response

    def on_task_status(self, msg):
        expected = ({'approach_user': 'follow', 'vision-approach': 'approach_user'}.get(
                    self.task, self.task) if self.owner == 'vision' else self.task)
        if self.pending is None and msg.owner == self.owner and msg.task == expected:
            self.set_state(msg.owner, self.task, msg.state, msg.detail)

    def on_voice_status(self, msg):
        self.voice_state = msg.state
        if msg.state == 'confirming' and self.owner in ('idle', 'voice'):
            self.set_state('voice', msg.task, 'confirming', msg.detail)

    def start_initial_task(self):
        if self._initial_timer is not None:
            self.destroy_timer(self._initial_timer)
            self._initial_timer = None
        self.begin(self.initial_task, {}, self.execute, self.preview)


def main():
    rclpy.init()
    node = TaskCoordinator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
