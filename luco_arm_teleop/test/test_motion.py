"""텔레옵 제어 로직 회귀 검사. ROS 노드나 모터 불필요."""
from unittest.mock import Mock
from types import SimpleNamespace

import numpy as np
import pytest
from rclpy.time import Time

from luco_arm_common.arm_config import GravityCompensation
from luco_arm_teleop.cartesian_motion import cartesian_step
from luco_arm_teleop.preset_motion import plan_preset, preset_step
from luco_arm_teleop.workspace_view import workspace_markers


def test_via_and_partial_preset():
    kin = SimpleNamespace(lower=-np.ones(4)*3, upper=np.ones(4)*3)
    start = np.array([0., .5, .5, .5])
    route = plan_preset('test', np.array([2., np.nan, 1., 0.]), start, kin, 1.,
                        np.zeros(4), lambda q: 0., lambda a, b: True, Mock())
    q, route = preset_step(route, start, .5, 1.)
    np.testing.assert_array_equal(q, np.zeros(4))
    q, route = preset_step(route, q, 1., 1.)
    np.testing.assert_array_equal(q, [1., .25, .5, 0.])
    q, route = preset_step(route, q, 1., 1.)
    np.testing.assert_array_equal(q, [2., .5, 1., 0.])
    assert route is None


def test_invalid_preset_replaces_old_motion():
    from luco_arm_teleop.joy_teleop import JoyTeleop
    n = object.__new__(JoyTeleop)
    n.q_cmd = n.via_pose = np.zeros(4)
    n.via_rotate_min = 1.
    n.kin = SimpleNamespace(lower=-np.ones(4), upper=np.ones(4))
    n.get_logger = Mock()
    n.workspace = Mock()
    n.workspace.allows.return_value = False
    n.violation = lambda q: 0.
    for peak in (2., .5):
        n.goto = ('old', n.q_cmd, [])
        n.start_goto('new', np.full(4, peak))
        assert n.goto is None


def test_velocity_and_workspace():
    kin = Mock()
    args = (kin, np.zeros(4), [.1, .2, .3], .4, 1/30, .04, lambda q: 0.)
    kin.velocity_step.return_value = np.ones(4)
    q, reason = cartesian_step(*args, lambda a, b: True)
    assert reason is None and q is kin.velocity_step.return_value
    np.testing.assert_array_equal(kin.velocity_step.call_args.args[1], [.1, .2, .3, .4])
    assert cartesian_step(*args, lambda a, b: False)[0] is None
    kin.velocity_step.return_value = None
    assert cartesian_step(*args, lambda a, b: True)[0] is None


def test_gravity_fallback_and_inverse():
    model = GravityCompensation({'gravity_comp_enabled': True}, None)
    q = np.arange(4, dtype=float)
    np.testing.assert_array_equal(model.to_motor(q, True), q)
    np.testing.assert_array_equal(model.from_motor(q, False), q)
    model.offset = lambda x, loaded: x * (.1 if loaded else .05)
    for loaded in (False, True):
        sent = model.to_motor(q, loaded)
        expected = sent.copy()
        for _ in range(3):
            expected = sent + model.offset(expected, loaded)
        np.testing.assert_array_equal(model.from_motor(sent, loaded), expected)


def test_workspace_markers():
    ws = SimpleNamespace(lo=np.zeros(3), hi=np.ones(3), boxes=[[0, 1, 0, 1, -1, .5]])
    markers = workspace_markers(ws, 'arm_base_link').markers
    assert [m.ns for m in markers] == ['workspace', 'keep_out']
    assert markers[1].scale.z == .5 and markers[1].header.frame_id == 'arm_base_link'


@pytest.fixture
def teleop():
    from luco_arm_teleop.joy_teleop import JoyTeleop
    n = object.__new__(JoyTeleop)
    n.get_clock, n.get_logger = Mock(), Mock()
    n.joy_time, n.joy_timeout = None, .5
    n.mode, n.recovery_future, n.wait_neutral = 'arm', None, False
    n.retry_only = n.recover_pending = False
    n.prev_buttons = []
    n.goto, n.deadman_prev = ('home',), True
    n.preset_paused = False
    n.use_deadman, n.deadzone = False, .1
    n.recover_button, n.gripper_open_button, n.gripper_close_button = 0, 1, 2
    n.presets = [(3, 'home', None)]
    n.axis_z, n.axis_pitch, n.dpad_axis_x, n.dpad_axis_y = range(4)
    n.recover = Mock()
    return n


@pytest.mark.parametrize('outcome', ['success', 'failure', 'exception'])
def test_recovery_requires_new_neutral_input(teleop, outcome):
    n = teleop
    n.get_clock.return_value.now.return_value = Time(nanoseconds=100)
    n.goto, n.deadman_prev = None, False
    n.q_ref = n.q_meas = np.ones(4)
    msg = SimpleNamespace(axes=[0.] * 4, buttons=[0] * 5)
    n.on_joy(msg)
    future = Mock()
    if outcome == 'exception':
        future.result.side_effect = RuntimeError('lost')
    else:
        future.result.return_value = SimpleNamespace(success=outcome == 'success', message=outcome)
    n.recovery_future = future
    n.recovery_deadline = float("inf")
    n._on_recovered(future)
    assert n.recovery_future is None and n.joy is None and n.q_ref is None and n.q_meas is None
    n.on_timer()
    assert n.wait_neutral
    msg.axes[0] = 1.
    n.on_joy(msg)
    n.on_timer()
    assert n.wait_neutral
    msg.axes[0] = 0.
    n.on_joy(msg)
    n.on_timer()
    assert not n.wait_neutral
    msg.buttons[0] = 1
    n.on_joy(msg)
    n.on_timer()
    n.recover.assert_called_once()


@pytest.mark.parametrize('timer_first', [True, False])
def test_reconnect_requires_arm_neutral(teleop, timer_first):
    n = teleop
    clock = n.get_clock.return_value
    msg = SimpleNamespace(axes=[1., 0., 0., 0.], buttons=[0]*5)
    for stamp in (0, 500000000):
        clock.now.return_value = Time(nanoseconds=stamp)
        n.on_joy(msg)
    assert not n.wait_neutral and n.goto and n.deadman_prev
    clock.now.return_value = Time(nanoseconds=1000000001)
    if timer_first:
        n.on_timer()
    n.on_joy(msg)
    n.on_timer()
    assert n.wait_neutral and n.goto is None and not n.deadman_prev
    msg.axes[0] = 0.
    msg.buttons[0] = 1
    n.on_joy(msg)
    n.on_timer()
    assert n.wait_neutral
    n.recover.assert_not_called()
    msg.buttons = [0, 0, 0, 0, 1]  # 팔에 쓰지 않는 버튼은 무시
    n.on_joy(msg)
    n.on_timer()
    assert not n.wait_neutral
    msg.buttons[0] = 1
    n.on_joy(msg)
    n.on_timer()
    n.recover.assert_called_once()


@pytest.mark.parametrize('response_first', [False, True])
def test_timeout_only_allows_retry_until_success(teleop, monkeypatch, response_first):
    from luco_arm_teleop import joy_teleop
    n = teleop
    del n.recover
    n.recover_client = Mock()
    old, failed, new = Mock(), Mock(), Mock()
    n.recover_client.call_async.side_effect = [old, failed, new]
    n.recover_timeout = 60.
    n.get_clock.return_value.now.return_value = Time(nanoseconds=100)
    now = 0.
    monkeypatch.setattr(joy_teleop, 'time', SimpleNamespace(monotonic=lambda: now))
    n.joy = None
    n.recover()
    now = 59.99
    n.on_timer()
    assert n.recovery_future is old
    now = 60.
    old.result.return_value.success = True
    if response_first:
        n._on_recovered(old)
    else:
        n.on_timer()
    old.cancel.assert_called_once()
    assert n.retry_only and n.wait_neutral and n.recovery_future is None

    def press(buttons):
        n.on_joy(SimpleNamespace(axes=[0.] * 4, buttons=buttons))
        n.on_timer()

    press([1, 0, 0, 0])
    assert n.wait_neutral
    press([0]*4)
    assert not n.wait_neutral
    press([0, 1, 0, 1])
    assert n.goto is None and n.recovery_future is None
    press([1, 0, 0, 0])
    n._on_recovered(old)
    assert n.recovery_future is failed and n.retry_only
    failed.result.return_value.success = False
    n._on_recovered(failed)
    assert n.retry_only and n.wait_neutral
    press([0]*4)
    press([1, 0, 0, 0])
    new.result.return_value.success = True
    n._on_recovered(new)
    assert not n.retry_only and n.wait_neutral
    press([0]*4)
    assert not n.wait_neutral


@pytest.mark.parametrize('case, warning', [
    ('success', None), ('stalled', None), ('reject', '거절'), ('cancel', '취소'),
    ('abort', '중단'), ('send_error', '전송 실패'), ('goal_error', '응답 처리 실패'),
    ('result_error', '결과 확인 실패'),
])
def test_gripper_only_warns_on_failure(teleop, case, warning):
    from action_msgs.msg import GoalStatus
    from rclpy.task import Future

    n = teleop
    n.arm = {'gripper_joint': 'finger'}
    n.gripper = Mock()
    send = n.gripper.send_goal_async
    goal, result = Future(), Future()
    send.return_value = goal
    handle = Mock(accepted=case != 'reject')
    handle.get_result_async.return_value = result
    if case == 'send_error':
        send.side_effect = RuntimeError('send')
    n.send_gripper(1.5)
    if case == 'goal_error':
        goal.set_exception(RuntimeError('goal'))
    elif case != 'send_error':
        goal.set_result(handle)
        if case == 'reject':
            handle.get_result_async.assert_not_called()
        elif case == 'result_error':
            result.set_exception(RuntimeError('result'))
        else:
            status = {'cancel': GoalStatus.STATUS_CANCELED, 'abort': GoalStatus.STATUS_ABORTED}
            state = SimpleNamespace(stalled=case == 'stalled', reached_goal=case == 'success')
            result.set_result(SimpleNamespace(status=status.get(case, GoalStatus.STATUS_SUCCEEDED), result=state))
    send.assert_called_once()
    assert list(send.call_args.args[0].command.position) == [1.5]
    log = n.get_logger.return_value
    if warning:
        log.warn.assert_called_once()
        assert warning in log.warn.call_args.args[0]
    else:
        assert not log.method_calls


def test_preset_lag_warns_and_resumes_at_limit(teleop):
    n = teleop
    n.kin = SimpleNamespace(joint_names=['arm_joint1', 'arm_joint2'])
    n.q_cmd = np.zeros(2)
    n.to_motor = Mock(return_value=np.radians([10., -20.]))
    n.q_meas = np.radians([0., -5.])
    n.max_lead, n.ready_speed = .15, 1.
    route = n.goto = ('triangle', np.ones(2), [])
    n.apply_step = Mock()
    n.step_goto(.03)
    n.apply_step.assert_not_called()
    assert n.goto is route
    warn = n.get_logger.return_value.warn
    warn.assert_called_once_with(
        'triangle 이동 대기: arm_joint2 명령 -20.0°, 실제 -5.0°, 차이 15.0° (허용 8.6°)',
        throttle_duration_sec=1.0)
    n.to_motor.return_value = np.array([n.max_lead, 0.])
    n.q_meas = np.zeros(2)
    n.step_goto(.03)
    n.apply_step.assert_called_once()
    warn.assert_called_once()


def test_fast_arm_mode_switch_requires_fresh_neutral(teleop):
    n = teleop
    n.get_clock.return_value.now.return_value = Time(nanoseconds=100)
    arm = SimpleNamespace(data='arm')
    neutral = SimpleNamespace(axes=[0.] * 4, buttons=[0] * 5)
    n.on_joy(neutral)
    n.on_mode(SimpleNamespace(data='drive'))
    n.on_mode(arm)  # 타이머가 주행 모드를 처리하기 전에 복귀
    n.on_timer()
    assert n.wait_neutral and n.joy is None and n.goto is None and not n.deadman_prev
    n.on_joy(SimpleNamespace(axes=[1., 0., 0., 0.], buttons=[0]*5))
    n.on_timer()
    assert n.wait_neutral
    n.on_joy(SimpleNamespace(axes=[0.]*4, buttons=[1, 0, 0, 0, 0]))
    n.on_timer()
    n.recover.assert_not_called()
    n.on_joy(neutral)
    n.on_timer()
    assert not n.wait_neutral
    n.goto = ('home',)
    n.on_mode(arm)
    assert not n.wait_neutral and n.goto == ('home',) and n.joy is neutral


def test_feedback_stop_reason(teleop, monkeypatch):
    from luco_arm_common import joint_state_cache as cache
    n = teleop
    n.goto = None  # 직접 조작 중에는 수신 실패 즉시 정지
    n.arm = dict(joint_state_timeout=.5, arm_joints=['arm'], gripper_joint='grip')
    n.kin = SimpleNamespace(joint_names=['arm'])
    n.js = cache.JointStateCache(n.arm)
    now = 1.
    monkeypatch.setattr(cache, 'time', SimpleNamespace(monotonic=lambda: now))
    n.get_clock.return_value.now.return_value = Time(nanoseconds=100)
    n.on_joy(SimpleNamespace(axes=[0.]*4, buttons=[0]*5))
    n.prev_buttons = []
    n.js.update(SimpleNamespace(name=['arm'], position=[0.]))
    n.on_timer()
    n.on_timer()
    n.get_logger.return_value.warn.assert_called_once_with('팔 조작 중지: grip: 미수신')
    assert n.goto is None and not n.deadman_prev
    now += .5
    n.js.update(SimpleNamespace(name=['grip'], position=[0.]))
    assert n.js.read(['arm']) is None
    assert n.js.feedback_issue(['arm', 'grip']) == 'arm: 수신 시간 초과 (0.50초)'


@pytest.mark.parametrize('names, positions, age, reason', [
    (['arm'], [0.], 0, '관절명 누락: grip'),
    (['grip', 'arm'], [0., 0.], 0, '순서 불일치'),
    (['arm', 'grip'], [0.], 0, '위치값 누락: grip'),
    (['arm', 'grip'], [np.nan, 0.], 0, 'arm: 위치 NaN'),
    (['arm', 'grip'], [0., np.inf], 0, 'grip: 위치 Inf'),
    (['arm', 'grip'], [np.nan, np.nan], 0, '전체 관절 피드백 NaN'),
    (['arm', 'grip'], [0., 0.], 1, '메시지 만료'),
    (['arm', 'grip'], [0., 0.], -1, '미래'),
])
def test_hardware_feedback_reason_and_recovery(names, positions, age, reason):
    from luco_arm_common.joint_state_cache import JointStateCache
    js = JointStateCache(dict(joint_state_timeout=.5, arm_joints=['arm'], gripper_joint='grip'))
    node = Mock()
    js.subscribe(node, js.update)
    receive = node.create_subscription.call_args_list[1].args[2]
    node.get_clock.return_value.now.return_value = Time(seconds=3)
    receive(SimpleNamespace(name=names, position=positions,
                            header=SimpleNamespace(stamp=Time(seconds=3-age).to_msg())))
    assert js.read(['arm']) is None and reason in js.feedback_issue(['arm', 'grip'])
    node.get_clock.return_value.now.return_value = Time(seconds=5)
    receive(SimpleNamespace(name=['arm', 'grip'], position=[1., 2.],
                            header=SimpleNamespace(stamp=Time(seconds=5).to_msg())))
    assert js.read(['arm', 'grip']) == [1., 2.] and js.interruptions == 1


@pytest.mark.parametrize('age_ms, delta, timeout, tolerance, use_ref', [
    (499, .149, .5, .15, True),
    (500, .149, .5, .15, False),
    (499, .150, .5, .15, False),
    (600, .180, .7, .20, True),
    (300, .090, .2, .15, False),
    (300, .090, .5, .08, False),
])
def test_start_reference_limits(teleop, age_ms, delta, timeout, tolerance, use_ref):
    n = teleop
    n.reference_timeout, n.reference_tolerance, n.max_lead = timeout, tolerance, .15
    n.q_meas, n.q_ref = np.zeros(2), np.array([0., -delta])
    n.q_ref_time = Time(nanoseconds=0)
    n.get_clock.return_value.now.return_value = Time(nanoseconds=age_ms * 1000000)
    n.kin = SimpleNamespace(lower=-np.ones(2), upper=np.ones(2))
    n.loaded = False
    n.grav = SimpleNamespace(from_motor=lambda q, loaded: q)
    np.testing.assert_array_equal(n.start_q(), n.q_ref if use_ref else n.q_meas)


def test_short_x_recovers_without_joint_feedback(teleop):
    n = teleop
    n.get_clock.return_value.now.return_value = Time(nanoseconds=100)
    n.js = Mock()
    for x in (1, 0):
        n.on_joy(SimpleNamespace(axes=[0.] * 4, buttons=[x, 0, 0, 0]))
    n.on_timer()
    n.recover.assert_called_once()
    n.js.read.assert_not_called()
    assert not n.recover_pending


def test_mode_switch_discards_pending_x(teleop):
    n = teleop
    n.get_clock.return_value.now.return_value = Time(nanoseconds=100)
    n.on_joy(SimpleNamespace(axes=[0.] * 4, buttons=[1, 0, 0, 0]))
    n.on_mode(SimpleNamespace(data='drive'))
    n.on_mode(SimpleNamespace(data='arm'))
    n.on_timer()
    assert not n.recover_pending
    n.recover.assert_not_called()


def test_overload_discards_teleop_goal_and_requires_neutral():
    from luco_arm_teleop.joy_teleop import JoyTeleop
    node = object.__new__(JoyTeleop)
    node.goto = object()
    node.deadman_prev = True
    node._overload_stop(SimpleNamespace(data='2'))
    node.on_timer()
    assert node.overload_blocked and node.goto is None
    node._overload_restored(SimpleNamespace(data='2'))
    assert node.wait_neutral and not node.deadman_prev and not node.overload_blocked


@pytest.fixture
def preset_arm(teleop, monkeypatch):
    from luco_arm_common.joint_state_cache import JointStateCache
    n = teleop
    n.clock = 10.
    monkeypatch.setattr('time.monotonic', lambda: n.clock)
    n.get_clock.return_value.now.return_value = Time(nanoseconds=100)
    n.arm = dict(joint_state_timeout=4., settle_max_gap=.15, arm_joints=list('abcd'),
                 gripper_joint='grip', grip_stable_tolerance=.04)
    n.js = JointStateCache(n.arm)
    n.kin = SimpleNamespace(joint_names=list('abcd'), lower=-np.ones(4)*3.14,
                            upper=np.ones(4)*3.14, task=lambda q: q.copy())
    n.loaded = True
    n.grav = SimpleNamespace(from_motor=lambda q, loaded: q-.01, to_motor=lambda q, loaded: q+.01)
    n.grip_time = n.q_ref = n.q_ref_time = None
    n.grip_interruptions = 0
    n.rate, n.ready_speed, n.max_lead = 30., .6, .15
    n.dpad_x_sign = n.dpad_y_sign = n.dpad_speed = n.axis_z_sign = 1.
    n.axis_pitch_sign = n.linear_speed = n.pitch_speed = 1.
    n.violation = lambda q: 0.
    n.workspace = Mock()
    n.workspace.allows.return_value = True
    n.via_pose, n.via_rotate_min = np.zeros(4), 1.
    n.send_joints = Mock()
    n.goto = None
    n.on_joy(SimpleNamespace(axes=[0.]*4, buttons=[0]*5))
    n.feed = lambda q: n.on_joint_states(SimpleNamespace(
        name=[*n.kin.joint_names, 'grip'], position=[*q, .95]))
    n.q_cmd = np.array([0., 1., .5, 0.])
    n.feed(n.q_cmd+.01)
    return n


@pytest.mark.parametrize('name', ['home', 'grasp', 'place_lidar'])
def test_resume_replans_from_encoder_to_final_goal(preset_arm, name):
    n = preset_arm
    goal = np.array([-2., .5, .6, .3])
    n.start_goto(name, goal)
    assert n.goto[2]
    n.js.invalidate('NaN')
    n.on_timer()
    assert n.preset_paused and n.goto
    n.clock += 3.9
    n.on_timer()
    n.send_joints.assert_not_called()
    n.q_ref, n.q_ref_time = n.q_cmd.copy(), Time(nanoseconds=90)
    actual = np.array([-1.9, .2, .3, .1])
    n.feed(actual)
    n.on_timer()
    assert not n.preset_paused and not n.goto[2]
    np.testing.assert_allclose(n.goto[1], goal)
    np.testing.assert_allclose(n.q_cmd, actual-.01)
    n.send_joints.assert_not_called()
    n.on_timer()
    n.send_joints.assert_called_once()
    assert np.max(np.abs(n.to_motor(n.q_cmd) - actual)) <= .020001


@pytest.mark.parametrize('event', ['timeout', 'manual', 'drive', 'x', 'deadman', 'overload', 'collision'])
def test_paused_preset_cannot_resume_after_cancel(preset_arm, event):
    n = preset_arm
    n.start_goto('grasp', np.ones(4))
    n.clock += .2  # 메시지가 아예 오지 않는 경우
    n.on_timer()
    assert n.preset_paused
    if event == 'timeout':
        n.clock = 14.
    elif event == 'manual':
        n.on_joy(SimpleNamespace(axes=[0., 0., 1., 0.], buttons=[0]*5))
        n.on_joy(SimpleNamespace(axes=[0.]*4, buttons=[0]*5))
    elif event == 'drive':
        n.on_mode(SimpleNamespace(data='drive'))
    elif event == 'x':
        from luco_arm_teleop.joy_teleop import JoyTeleop
        n.recover = lambda: JoyTeleop.recover(n)
        n.recover_client = Mock()
        n.recover_client.service_is_ready.return_value = False
        n.recover_pending = True
    elif event == 'deadman':
        n.use_deadman, n.deadman_button = True, 4
    elif event == 'overload':
        n._overload_stop(None)
    elif event == 'collision':
        n.workspace.allows.return_value = False
    n.feed(np.ones(4)*.3)
    n.on_timer()
    n.send_joints.assert_not_called()
    assert n.goto is None


def test_preset_interruption_between_timer_ticks(preset_arm):
    n = preset_arm
    n.start_goto('home', np.zeros(4))
    n.js.invalidate()
    n.clock += .01
    n.feed(np.ones(4)*.4)
    n.on_timer()
    np.testing.assert_allclose(n.q_cmd, .39)
    n.send_joints.assert_not_called()
