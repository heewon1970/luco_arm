"""여러 라이프사이클 노드를 한 목표 상태(inactive / active)로 맞추는 도우미.

  출처: lucoCV lane_nav/lifecycle_group.py (2026-12-16) 를 그대로 가져옴. 팀에서 패키지마다 따로 두기로 해서 복사본.
  팔에서 쓰는 곳: luco_arm_grasp 의 grasp_supply, box_target.

  nav2 lifecycle_manager 대신: 우리 rclpy 노드(lane_grid_node, lane_path_node)는 bond 가 없고,
  출발할 때 활성 / 끝나면 비활성을 왔다 갔다 해야 해서 (lifecycle_manager 의 STARTUP 은 한 번만).

  set_target('inactive') : 안 만들어졌으면(unconfigured) configure, 활성이면 deactivate
  set_target('active')   : configure → activate
  tick(now) 를 주기적으로 부른다 (서비스는 비동기, 여기서 기다리지 않음).
  상태는 set_target 할 때 다시 물어본다 (그 사이 노드가 다시 켜졌어도 맞춤). 노드가 늦게 떠도 서비스가 보이면 맞춤.
"""
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState

NAMES = {State.PRIMARY_STATE_UNCONFIGURED: 'unconfigured', State.PRIMARY_STATE_INACTIVE: 'inactive',
         State.PRIMARY_STATE_ACTIVE: 'active', State.PRIMARY_STATE_FINALIZED: 'finalized'}
TARGET_ID = {'inactive': State.PRIMARY_STATE_INACTIVE, 'active': State.PRIMARY_STATE_ACTIVE}
GET_TIMEOUT = 3.0           # get_state 응답을 기다리는 최대 시간 (s)
CHANGE_TIMEOUT = 30.0       # change_state (controller_server configure 는 몇 초 걸림)
RETRY_DELAY = 1.0           # 전환 실패 뒤 다시 시도까지


def next_transition(state_id, target):
    """지금 상태에서 목표로 가는 다음 전환 (없으면 None)."""
    if state_id == State.PRIMARY_STATE_UNCONFIGURED:
        return Transition.TRANSITION_CONFIGURE, 'configure'
    if state_id == State.PRIMARY_STATE_INACTIVE and target == 'active':
        return Transition.TRANSITION_ACTIVATE, 'activate'
    if state_id == State.PRIMARY_STATE_ACTIVE and target == 'inactive':
        return Transition.TRANSITION_DEACTIVATE, 'deactivate'
    return None


class _Item:
    def __init__(self, node, name):
        self.name = name
        self.get = node.create_client(GetState, f'{name}/get_state')
        self.change = node.create_client(ChangeState, f'{name}/change_state')
        self.state = None           # 마지막으로 안 상태 id (None = 다시 물어봐야 함)
        self.fut = None
        self.kind = ''              # 'get' / 전환 이름
        self.t = 0.0                # 요청 보낸 시각
        self.retry_at = 0.0
        self.error = ''


class LifecycleGroup:
    def __init__(self, node, names):
        self.node = node
        self.items = [_Item(node, '/' + n.strip('/')) for n in names if n.strip('/')]
        self.target = 'inactive'

    def set_target(self, target):
        if target != self.target:
            self.node.get_logger().info(f'라이프사이클: {", ".join(self.names())} -> {target}')
        self.target = target
        for it in self.items:
            it.state, it.error = None, ''       # 다시 물어봄 (누가 밖에서 바꿨을 수도)

    def names(self):
        return [it.name for it in self.items]

    def missing(self):
        """서비스가 안 보이는 노드 (아직 안 떴거나 라이프사이클 노드가 아님)."""
        return [it.name for it in self.items
                if not (it.get.service_is_ready() and it.change.service_is_ready())]

    def done(self):
        want = TARGET_ID[self.target]
        return all(it.state == want for it in self.items)

    def describe(self):
        return ', '.join(f'{it.name.rsplit("/", 1)[-1]}={NAMES.get(it.state, "?")}'
                         + (f' ({it.error})' if it.error else '') for it in self.items)

    def tick(self, now):
        for it in self.items:
            try:
                self._tick_item(it, now)
            except Exception as exc:
                # 요청 전송과 Future.result() 모두 통신 예외를 던질 수 있다.
                self._retry(it, now, f'{it.kind} {type(exc).__name__}: {exc}')

    def _retry(self, it, now, reason):
        # 전환이 실제 적용됐을 수 있으므로 상태부터 다시 조회한다.
        it.fut, it.state = None, None
        it.error = reason
        it.retry_at = now + RETRY_DELAY
        self.node.get_logger().warn(f'{it.name}: {reason}', throttle_duration_sec=5.0)

    def _tick_item(self, it, now):
        if it.fut is not None:
            if not it.fut.done():
                limit = GET_TIMEOUT if it.kind == 'get' else CHANGE_TIMEOUT
                if now - it.t > limit:
                    it.fut.cancel()
                    self._retry(it, now, f'{it.kind} 응답 없음')
                return
            response = it.fut.result()
            it.fut = None
            if response is None:
                self._retry(it, now, f'{it.kind} 응답 없음')
            elif it.kind == 'get':
                sid = response.current_state.id
                it.state = sid if sid in NAMES else None
                if it.state == TARGET_ID[self.target]:
                    it.error = ''
            elif not response.success:
                self._retry(it, now, f'{it.kind} 실패')
            else:
                it.state, it.error = None, ''
            return

        if now < it.retry_at:
            return
        it.kind = 'get'
        if not it.get.service_is_ready():
            return
        if it.state is None:
            it.fut = it.get.call_async(GetState.Request())
        else:
            step = next_transition(it.state, self.target)
            if step is None:
                return
            it.kind = step[1]
            if not it.change.service_is_ready():
                return
            req = ChangeState.Request()
            req.transition.id = step[0]
            it.fut = it.change.call_async(req)
            self.node.get_logger().info(f'{it.name}/change_state 전송: {it.kind} (id={step[0]})')
        it.t = now
