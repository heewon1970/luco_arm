"""Task Planner용 팔 미션 공통 인터페이스. 10 Hz로 비동기 작업을 한 단계씩 진행한다."""
import time

from action_msgs.msg import GoalStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from luco_arm_common.joint_state_cache import JointStateCache
from luco_arm_common import arm_config
from luco_arm_common.lifecycle_group import LifecycleGroup


TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)


class Fail(Exception):
    """미션을 중지하고 Task Planner에 전달할 실패 사유."""


class MissionBase(Node):
    def __init__(self, name):
        super().__init__(name)
        self.cfg = arm_config.load()
        self.js = JointStateCache(self.cfg)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.groups = []
        self.job_gen = None
        self.pending_goal = self.goal_handle = self.result_future = None
        self.stopping = None
        prefix = f'/arm/{name}'
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, prefix + '/status', latched)
        self.create_service(Trigger, prefix + '/start', self.on_start)
        self.create_service(Trigger, prefix + '/cancel', self.on_cancel)
        self.set_status('idle')
        self.create_timer(0.1, self.tick)

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def on_joints(self, msg):
        self.js.update(msg)

    def lifecycle_group(self, names, idle):
        group = LifecycleGroup(self, names)
        group.set_target(idle)
        self.groups.append((group, idle))
        return group

    def job(self):
        """하위 미션은 단계 이름 또는 대기 중 None을 yield한다."""
        raise NotImplementedError

    def ready(self):
        return True

    def set_status(self, text):
        self.status = text
        self.status_pub.publish(String(data=text))
        # rclpy 는 한 줄에서 로그 수준을 바꿔 부르면 에러 -> warn / info 를 따로 부름
        if text.startswith('failed'):
            self.get_logger().warn(f'status: {text}')
        else:
            self.get_logger().info(f'status: {text}')

    def on_start(self, req, res):
        if self.job_gen is not None:
            res.success, res.message = False, 'already running'
        elif not self.ready():
            res.success, res.message = False, '/robot_description 을 아직 못 받음'
        else:
            self.job_gen = self.job()
            res.success, res.message = True, 'started'
        return res

    def on_cancel(self, req, res):
        if self.job_gen is not None and not self.stopping:
            self.stop('failed: canceled')
        res.success = True
        res.message = 'canceling' if self.stopping else 'canceled'
        return res

    def action(self, client, goal, what, timeout):
        self.require_feedback()
        self.pending_goal = client.send_goal_async(goal)
        handle = yield from self.wait_future(self.pending_goal, f'{what} 요청', 5.0)
        self.pending_goal = None
        if not handle.accepted:
            raise Fail(f'{what}: 거절됨')
        self.goal_handle = handle
        self.result_future = handle.get_result_async()
        result = yield from self.wait_future(self.result_future, what, timeout)
        if result.status not in TERMINAL:
            raise Fail(f'{what}: 액션 종료 미확인')
        self.goal_handle = self.result_future = None
        self.require_feedback()
        return result

    def require_feedback(self):
        names = self.cfg['arm_joints'] + [self.cfg['gripper_joint']]
        if self.js.read(names) is None:
            raise Fail('팔 또는 그리퍼 상태 누락, 만료 또는 비정상')

    def stop(self, reason):
        self.stopping = reason
        self.cancel_sent = False
        self.stop_started = time.monotonic()
        self.set_status('running: canceling')
        self.poll_stop()

    def poll_stop(self):
        # 수락 응답이 늦어도 목표를 회수하고, 종료 확인 전에는 제어권을 유지한다.
        if time.monotonic() - self.stop_started > 5.0:
            self.get_logger().warn('액션 종료 미확인, 텔레옵 복귀 보류')
            self.stop_started = time.monotonic()
        try:
            if self.pending_goal is not None:
                if not self.pending_goal.done():
                    return
                handle = self.pending_goal.result()
                if handle.accepted:
                    self.goal_handle = handle
                self.pending_goal = None
            if self.goal_handle is not None:
                if not self.cancel_sent:
                    self.goal_handle.cancel_goal_async()
                    self.cancel_sent = True
                if self.result_future is None:
                    self.result_future = self.goal_handle.get_result_async()
                if not self.result_future.done():
                    return
                if self.result_future.result().status not in TERMINAL:
                    return
                self.goal_handle = self.result_future = None
        except Exception as exc:
            self.get_logger().error(f'액션 종료 확인 실패: {exc}', throttle_duration_sec=5.)
            return
        reason, self.stopping = self.stopping, None
        self.finish(reason)

    def finish(self, status):
        if self.job_gen is not None:
            self.job_gen.close()
            self.job_gen = None
        for group, idle in self.groups:
            group.set_target(idle)
        self.set_status(status)

    def tick(self):
        now = time.monotonic()
        for group, _ in self.groups:
            group.tick(now)
        if self.stopping:
            self.poll_stop()
            return
        if self.job_gen is None:
            return
        try:
            step = next(self.job_gen)
            if step and self.status != f'running: {step}':
                self.set_status(f'running: {step}')
        except StopIteration:
            self.job_gen = None
            self.finish('succeeded')
        except Exception as e:
            self.stop(f'failed: {e}')

    def wait(self, cond, what, timeout):
        t0 = time.monotonic()
        while not cond():
            if self.pending_goal is not None or self.goal_handle is not None:
                self.require_feedback()
            if time.monotonic() - t0 > timeout:
                raise Fail(f'{what} 시간 초과 ({timeout:g} s)')
            yield None

    def wait_future(self, fut, what, timeout):
        yield from self.wait(fut.done, what, timeout)
        result = fut.result()
        if result is None:
            raise Fail(f'{what} 응답 없음')
        return result
