"""Task Planner용 팔 미션 공통 인터페이스. 10 Hz로 비동기 작업을 한 단계씩 진행한다."""
import time

from action_msgs.msg import GoalStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from luco_arm_common.joint_state_cache import JointStateCache
from luco_arm_common import arm_config


TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
STOP_REPORT_DELAY = 5.0
RETRY_DELAY = 1.0
REQUEST_TIMEOUT = 3.0
MAX_CANCEL_ATTEMPTS = 3


class Fail(Exception):
    """미션을 중지하고 Task Planner에 전달할 실패 사유."""


class MissionBase(Node):
    def __init__(self, name):
        super().__init__(name)
        self.cfg = arm_config.load()
        self.js = JointStateCache(self.cfg, track_arm=True)
        self.js.subscribe(self, self.on_joints)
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

    grip_samples = None
    _feedback_at = None
    _gaps = _expired = 0

    def on_joints(self, msg):
        self.js.update(msg)
        now = time.monotonic()
        names = self.cfg['arm_joints'] + [self.cfg['gripper_joint']]
        values = self.js.read(names, after=now - self.cfg['settle_max_gap'])
        if values is None:
            return
        if self._feedback_at is not None:
            gap = now - self._feedback_at
            self._gaps += gap > self.cfg['settle_max_gap']
            self._expired += gap >= self.js.timeout
        self._feedback_at = now
        # 10 Hz 미션 틱 사이에 발생한 파지각 이탈도 확인한다.
        if self.grip_samples is not None and self.cfg['gripper_joint'] in msg.name:
            self.grip_samples.append((now, self.feedback_epoch(), values[-1]))

    def feedback_epoch(self):
        # (정상값 간격 > settle_max_gap 횟수, joint_state_timeout 이상 끊김 횟수).
        # 그보다 짧은 읽기 실패(js.interruptions)는 넣지 않음: 재계획, 파지 재확인을 일으키지 않게 (2026-12-23)
        return self._gaps, self._expired

    def job(self, *, manual=False):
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

    def on_start(self, req, res, *, manual=False, job=None):
        if self.job_gen is not None:
            res.success, res.message = False, 'already running'
        elif not self.ready():
            res.success, res.message = False, '/robot_description 을 아직 못 받음'
        else:
            self.job_gen = self.job(manual=manual) if job is None else job()
            res.success, res.message = True, 'started'
        return res

    def on_cancel(self, req, res):
        if self.job_gen is not None and not self.stopping:
            self.stop('failed: canceled')
        res.success = True
        res.message = 'canceling' if self.stopping else 'canceled'
        return res

    def _victim_result(self, what, timeout, epoch):
        deadline = time.monotonic() + timeout
        cancel = None
        names = self.cfg['arm_joints'] + [self.cfg['gripper_joint']]
        while True:
            now = time.monotonic()
            if now >= deadline:
                raise Fail(f'{what}: 이동 시간 초과')
            if self._expired != epoch[1] or now - self._feedback_at >= self.js.timeout:
                raise Fail(f'{what}: 관절 피드백 만료')
            fresh = self.js.read(names, after=now - self.cfg['settle_max_gap'], brief=True) is not None
            if self.result_future.done():
                result = self.result_future.result()
                if result is None:
                    raise Fail(f'{what}: MoveIt 응답 없음')
                if cancel is None or result.status != GoalStatus.STATUS_CANCELED:
                    return result
                # 직접 취소한 동일 목표의 종료와 새 피드백을 모두 확인한 뒤에만 재계획.
                if cancel.done():
                    ack = cancel.result()
                    if not ack or not any(g.goal_id == self.goal_handle.goal_id for g in ack.goals_canceling):
                        raise Fail(f'{what}: 목표 취소 승인 미확인')
                    if fresh:
                        return None
            elif cancel is None and (not fresh or epoch != self.feedback_epoch()):
                self.get_logger().warn(f'{what}: 관절 피드백 중단, MoveIt 취소 요청')
                cancel = self.goal_handle.cancel_goal_async()
            yield None

    def action(self, client, goal, what, timeout, *, move=False, replan=False):
        self.require_feedback()
        epoch = self.feedback_epoch()
        self.pending_goal = client.send_goal_async(goal)
        handle = yield from self.wait_future(self.pending_goal, f'{what} 요청', 5.0)
        self.pending_goal = None
        if not handle.accepted:
            raise Fail(f'{what}: 거절됨')
        self.goal_handle = handle
        self.result_future = handle.get_result_async()
        try:
            if replan:
                result = yield from self._victim_result(what, timeout, epoch)
            else:
                result = yield from self.wait_future(self.result_future, what, timeout)
        except Exception:
            # 대기 중인 응답은 취소 처리에서도 사용한다. 이미 실패한 응답만 버린다.
            if self.result_future.done():
                self.result_future = None
            raise
        if replan and result is None:
            self.goal_handle = self.result_future = None
            return None
        if result.status not in TERMINAL:
            raise Fail(f'{what}: 액션 종료 미확인')
        self.goal_handle = self.result_future = None
        if move and (self._expired != epoch[1] or time.monotonic() - self._feedback_at >= self.js.timeout):
            raise Fail(f'{what}: 관절 피드백 만료')
        if not move:
            self.require_feedback()
        return result

    def require_feedback(self, *, waiting=False):
        names = self.cfg['arm_joints'] + [self.cfg['gripper_joint']]
        if self.js.read(names, allow_previous=waiting, brief=True) is None:
            raise Fail('팔 또는 그리퍼 상태 누락, 만료 또는 비정상')

    def stop(self, reason):
        self.stopping = reason
        self.stop_started = time.monotonic()
        self.stop_reported = False
        self.acceptance_lost = False
        self.cancel_future = None
        self.cancel_attempts = 0
        self.cancel_ack = False
        self.cancel_at = self.result_at = self.stop_started
        self.set_status('running: canceling')
        self.poll_stop()

    def _poll_cancel(self, now):
        # 취소 응답은 종료 증거가 아니다. 취소 통신이 실패해도 결과 조회는 계속한다.
        if self.cancel_ack:
            return
        try:
            if self.cancel_future is not None:
                future = self.cancel_future
                if future.done():
                    self.cancel_future = None
                    if future.result() is None:
                        raise Fail('취소 응답 없음')
                    self.cancel_ack = True
                    return
                if now < self.cancel_at:
                    return
                self.cancel_future = None
                future.cancel()
            if self.cancel_attempts < MAX_CANCEL_ATTEMPTS and now >= self.cancel_at:
                self.cancel_attempts += 1
                self.cancel_future = self.goal_handle.cancel_goal_async()
                self.cancel_at = now + REQUEST_TIMEOUT
        except Exception as exc:
            self.cancel_future = None
            self.cancel_at = now + RETRY_DELAY
            self.get_logger().warn(f'액션 취소 요청 실패: {exc}')

    def _terminal(self, now):
        # 수락 여부를 잃은 경우 원래 목표를 다시 보내거나 종료로 간주하지 않는다.
        if self.acceptance_lost:
            return False
        if self.pending_goal is not None:
            future = self.pending_goal
            if not future.done() and not future.cancelled():
                return False
            self.pending_goal = None
            try:
                handle = future.result()
                if not handle.accepted:
                    return True
                self.goal_handle = handle
            except Exception as exc:
                self.acceptance_lost = True
                self.get_logger().error(f'액션 수락 여부 미확인: {exc}')
                return False

        handle = self.goal_handle
        if handle is None or handle.status in TERMINAL:
            return True
        self._poll_cancel(now)
        if self.result_future is None and now < self.result_at:
            return False
        try:
            if self.result_future is None:
                self.result_future = handle.get_result_async()
                self.result_at = now
            future = self.result_future
            if future.done():
                result = future.result()
                if result is not None and result.status in TERMINAL:
                    return True
                raise Fail('종료 상태 응답 없음')
            if future.cancelled() or now - self.result_at >= REQUEST_TIMEOUT:
                future.cancel()  # 로컬 응답 대기만 정리. 액션 목표는 유지한다.
                raise Fail('결과 조회 취소 또는 시간 초과')
        except Exception as exc:
            self.result_future = None
            self.result_at = now + RETRY_DELAY
            self.get_logger().error(f'액션 종료 확인 실패: {exc}', throttle_duration_sec=5.)
        return False

    def poll_stop(self):
        now = time.monotonic()
        if not self._terminal(now):
            if not self.stop_reported and now - self.stop_started >= STOP_REPORT_DELAY:
                self.stop_reported = True
                self.set_status(f'failed: 액션 종료 미확인, 제어권 복귀 보류 ({self.stopping})')
            return
        for future in (self.cancel_future, self.result_future):
            if future is not None and not future.done():
                future.cancel()
        self.cancel_future = self.goal_handle = self.result_future = None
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
                self.require_feedback(waiting=True)
            if time.monotonic() - t0 > timeout:
                raise Fail(f'{what} 시간 초과 ({timeout:g} s)')
            yield None

    def wait_future(self, fut, what, timeout):
        yield from self.wait(fut.done, what, timeout)
        result = fut.result()
        if result is None:
            raise Fail(f'{what} 응답 없음')
        return result
