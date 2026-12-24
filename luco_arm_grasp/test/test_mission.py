"""ROS 그래프나 모터에 연결하지 않고 미션 순서와 명령을 검증한다."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import xacro
from ament_index_python.packages import get_package_share_directory
from rclpy.task import Future
from std_srvs.srv import Trigger

from luco_arm_common import arm_config
from luco_arm_common.joint_state_cache import JointStateCache
from luco_arm_common.lifecycle_group import LifecycleGroup, State, RETRY_DELAY, GET_TIMEOUT
from luco_arm_grasp.mission_base import Fail
from luco_arm_grasp.arm_motion import ArmMotion
from luco_arm_grasp.grasp_supply import GraspSupply
from luco_arm_grasp.gripper import Gripper
from luco_arm_grasp.held_box import BOX_ID, HeldBox, _quaternion, box_in_tip, gripper_links


def action():
    client = Mock()
    handle = client.send_goal_async.return_value.result.return_value
    handle.accepted = True
    client.send_goal_async.return_value.cancelled.return_value = False
    handle.get_result_async.return_value.cancelled.return_value = False
    response = handle.get_result_async.return_value.result.return_value
    response.status = 4
    response.result.stalled = False
    handle.get_result_async.return_value.result.return_value.result.error_code.val = 1
    return client


@pytest.fixture
def mission(monkeypatch):
    n = object.__new__(GraspSupply)
    n.get_logger = Mock()
    n.status_pub = Mock()
    n.status = 'idle'
    n.job_gen = n.goal_handle = None
    n.cfg = arm_config.load()
    presets = arm_config.presets(n.cfg)
    n.home, n.place = presets['home'], presets['place_lidar']
    n.js = JointStateCache(n.cfg, track_arm=True)
    n.stopping = n.result_future = n.pending_goal = None
    n.clock = 1.
    monkeypatch.setattr('time.monotonic', lambda: n.clock)
    n.grasp_angle, n.release_angle = 0.965, 0.
    n.release = True
    n.lc_timeout = 20.
    n.pitch = np.pi/2
    n.box_mode = 'camera'
    n.lc_box, n.lc_teleop = Mock(), Mock()
    n.source = Mock(lifecycle=n.lc_box)
    n.groups = [(n.lc_box, 'inactive')]
    item = Mock()
    item.name = '/arm_joy_teleop'
    item.get.call_async.return_value.result.return_value.current_state.id = State.PRIMARY_STATE_ACTIVE
    n.lc_teleop.items = [item]
    n.motion = object.__new__(ArmMotion)
    n.motion.mission, n.motion.cfg, n.motion.loaded = n, n.cfg, False
    n.motion.plan_time, n.motion.step_timeout = 5., 30.
    n.param = lambda name, default: default
    n.motion.vel_scale = n.motion._scale('velocity_scale')
    n.motion.accel_scale = n.motion._scale('acceleration_scale')
    n.motion.move_group = action()
    path = get_package_share_directory('luco_description') + '/urdf/luco_description.urdf.xacro'
    n.motion.on_description(SimpleNamespace(data=xacro.process_file(path).toxml()))
    n.gripper = object.__new__(Gripper)
    n.gripper.mission, n.gripper.cfg = n, n.cfg
    n.gripper.client = action()
    n.gripper.idle_client = action()
    n.gripper.grip_min, n.gripper.grip_max = n.cfg['grip_min'], n.cfg['grip_max']
    n.gripper.require_stalled = n.cfg['require_stalled']
    n.contact = SimpleNamespace(status=4, result=SimpleNamespace(stalled=True, reached_goal=False))
    future = n.gripper.client.send_goal_async.return_value.result.return_value.get_result_async.return_value
    opened = future.result.return_value
    opened.result.reached_goal = True
    future.result.side_effect = [opened, n.contact, opened]
    n.gripper.check_grip = True
    n.replan = False
    n.held_box = object.__new__(HeldBox)
    n.held_box.mission, n.held_box.cfg = n, n.cfg
    n.held_box.enabled, n.held_box.attached = True, False
    n.held_box.client = Mock()
    n.held_box.client.call_async.return_value.result.return_value.success = True

    def box():
        yield from ()
        return dict(center_arm=np.array([-.326, .009, -.207]), message='test')

    n.box_center = box
    return n


def sample(n):
    n.clock += .1
    g = 0.
    if n.status == 'running: close':
        g = n.grasp_angle
    elif n.status == 'running: release':
        g = n.release_angle
    n.on_joints(SimpleNamespace(name=n.cfg['arm_joints'] + [n.cfg['gripper_joint']],
                               position=[*n.home, g]))


def run(n):
    assert n.on_start_manual(None, Trigger.Response()).success
    assert not n.on_start_manual(None, Trigger.Response()).success
    for _ in range(150):
        sample(n)
        n.tick()
        if n.job_gen is None:
            break
    assert n.job_gen is None
    n.lc_box.set_target.assert_called_with('inactive')
    n.lc_teleop.set_target.assert_called_with('active')
    return [c.args[0].data for c in n.status_pub.publish.call_args_list]


def test_supply_sequence(mission):
    n = mission
    n.cfg.update(velocity_scale=0.25, acceleration_scale=0.15)
    n.motion.vel_scale = n.motion._scale('velocity_scale')
    n.motion.accel_scale = n.motion._scale('acceleration_scale')
    stages = 'lifecycle box open approach descend close lift home rotate place lower release retreat return_home'
    assert run(n) == ['running: ' + s for s in stages.split()] + ['succeeded']
    assert [c.args[0].command.position[0] for c in n.gripper.client.send_goal_async.call_args_list] == [
        n.cfg['gripper_open'], n.cfg['gripper_closed'], n.cfg['gripper_open']]
    goals = [c.args[0].request for c in n.motion.move_group.send_goal_async.call_args_list]
    assert len(goals) == 9
    assert all(g.group_name == 'arm' and g.max_velocity_scaling_factor == 0.25 for g in goals)
    assert all(g.max_acceleration_scaling_factor == 0.15 for g in goals)
    for index, loaded in [(5, True), (7, False)]:
        sent = [j.position for j in goals[index].goal_constraints[0].joint_constraints]
        assert np.allclose(sent, n.place - n.motion.grav.offset(n.place, loaded))


def test_empty_grip_stops_before_lift(mission):
    mission.grasp_angle = 1.4
    assert run(mission)[-1].startswith('failed: 상자를 못 쥠')
    assert mission.motion.move_group.send_goal_async.call_count == 2


def test_failed_plan(mission):
    handle = mission.motion.move_group.send_goal_async.return_value.result.return_value
    handle.get_result_async.return_value.result.return_value.result.error_code.val = -10
    assert run(mission)[-1] == 'failed: 상자 위로: MoveIt error -10'


def test_cancel_while_moving(mission):
    n = mission
    handle = n.motion.move_group.send_goal_async.return_value.result.return_value
    handle.get_result_async.return_value.done.return_value = False
    assert n.on_start_manual(None, Trigger.Response()).success
    for _ in range(15):
        sample(n)
        n.tick()
        if n.goal_handle is not None:
            break
    assert n.on_cancel(None, Trigger.Response()).success
    handle.cancel_goal_async.assert_called_once()
    assert n.stopping and not n.on_start_manual(None, Trigger.Response()).success
    n.lc_teleop.set_target.assert_called_with('inactive')
    handle.get_result_async.return_value.done.return_value = True
    handle.get_result_async.return_value.result.return_value.status = 5
    n.tick()
    assert n.job_gen is None and n.status == 'failed: canceled'
    n.lc_teleop.set_target.assert_called_with('active')


def test_nearly_open(mission):
    mission.grasp_angle = 0.01
    assert run(mission)[-1].startswith('failed: 상자를 못 쥠')


def test_release_blocked(mission):
    mission.release_angle = .965
    states = run(mission)
    assert states[-1].startswith('failed: 그리퍼 열림')
    assert 'running: retreat' not in states and mission.motion.loaded


@pytest.mark.parametrize('stalled', [True, False])
def test_contact_or_fault(mission, stalled):
    h = mission.gripper.client.send_goal_async.return_value.result.return_value
    ok = h.get_result_async.return_value.result.return_value
    fault = SimpleNamespace(status=6, result=SimpleNamespace(stalled=stalled, reached_goal=False))
    h.get_result_async.return_value.result.side_effect = [ok, fault, ok]
    assert (run(mission)[-1] == 'succeeded') == stalled


@pytest.mark.parametrize('late', [True, False])
def test_cancel_gripper(mission, late):
    n = mission
    pending = n.gripper.client.send_goal_async.return_value
    h = pending.result.return_value
    pending.done.return_value = not late
    result = h.get_result_async.return_value
    result.done.return_value = False
    n.on_start_manual(None, Trigger.Response())
    for _ in range(10):
        sample(n)
        n.tick()
        if n.pending_goal or n.goal_handle:
            break
    n.on_cancel(None, Trigger.Response())
    pending.done.return_value = True
    n.tick()
    h.cancel_goal_async.assert_called_once()
    n.lc_teleop.set_target.assert_called_with('inactive')
    result.done.return_value = True
    result.result.return_value.status = 5
    n.tick()
    assert n.status == 'failed: canceled'
    n.lc_teleop.set_target.assert_called_with('active')


@pytest.mark.parametrize('code,retry', [(-10, False), (-4, False), (-1, True), (-12, True)])
def test_retry_policy(mission, code, retry):
    n = mission
    client = n.motion.move_group
    h = client.send_goal_async.return_value.result.return_value
    h.get_result_async.return_value.result.return_value.result.error_code.val = code
    sample(n)
    with pytest.raises(Fail, match=f'MoveIt error {code}'):
        for _ in n.motion.move_any([n.home, n.place], 'test'):
            sample(n)
    assert client.send_goal_async.call_count == (2 if retry else 1)


@pytest.mark.parametrize('timeout,reason', [(1., '만료'), (4., '팔 정지 확인 시간 초과')])
def test_stale_arm_cannot_settle(mission, timeout, reason):
    n = mission
    n.js.timeout = timeout
    sample(n)
    with pytest.raises(Fail, match=reason):
        for _ in n.motion.settle():
            n.clock += .1
            n.on_joints(SimpleNamespace(name=[n.cfg['gripper_joint']], position=[.965]))


def test_invalid_sample(mission):
    sample(mission)
    names = mission.cfg['arm_joints']
    mission.on_joints(SimpleNamespace(name=names[:1], position=[np.nan]))
    assert mission.js.read(names) is None


@pytest.mark.parametrize('drop', [True, False])
def test_execution_loss_or_timeout(mission, drop):
    n = mission
    n.motion.step_timeout = 30. if drop else .35
    client = n.motion.move_group
    h = client.send_goal_async.return_value.result.return_value
    future = h.get_result_async.return_value
    future.done.return_value = False
    n.on_start_manual(None, Trigger.Response())
    for _ in range(30 + int(n.js.timeout / .1)):
        if n.goal_handle is h and drop:
            n.clock += .1
        else:
            sample(n)
        n.tick()
        if n.stopping:
            break
    assert ('만료' if drop else '시간 초과') in n.stopping
    h.cancel_goal_async.assert_called_once()
    n.lc_teleop.set_target.assert_called_with('inactive')
    future.done.return_value = True
    future.result.return_value.status = 5
    n.tick()
    assert n.status.startswith('failed:')
    assert client.send_goal_async.call_count == 1


@pytest.mark.parametrize('timeout,reason', [(1., '만료'), (4., '통신 장애')])
def test_no_new_gripper_data(mission, timeout, reason):
    n = mission
    n.js.timeout = timeout
    sample(n)
    n.on_joints(SimpleNamespace(name=[n.cfg['gripper_joint']], position=[.965]))
    with pytest.raises(Fail, match=reason):
        for _ in n.gripper.confirm(True):
            n.clock += .1
            n.on_joints(SimpleNamespace(name=n.cfg['arm_joints'], position=n.home))


@pytest.mark.parametrize('angle,stalled,reached,success', [
    (1.0094, True, False, True), (1.0416, True, False, True),
    (1.3913, False, True, False), (1.4005, False, True, False),
    (1.04, False, False, False), (1.04, True, True, False),
    (0.89, True, False, False), (1.16, True, False, False),
    (0.90, True, False, True), (1.15, True, False, True),
])
def test_supply_contact(mission, angle, stalled, reached, success):
    mission.grasp_angle = angle
    mission.contact.result.stalled = stalled
    mission.contact.result.reached_goal = reached
    states = run(mission)
    assert ('running: lift' in states) == success
    assert (states[-1] == 'succeeded') == success


def test_unstable_contact(mission):
    n = mission
    n.status = 'running: close'
    with pytest.raises(Fail, match='안정된 파지각'):
        for i, _ in enumerate(n.gripper.confirm(True)):
            n.grasp_angle = [1.03, 1.00, 1.06][i % 3]
            sample(n)


def test_mock_grip_bypass(mission):
    mission.gripper.check_grip = False
    mission.grasp_angle = 1.4
    mission.contact.result.stalled = False
    mission.contact.result.reached_goal = True
    assert run(mission)[-1] == 'succeeded'


@pytest.mark.parametrize('failure', ['send', 'result', 'timeout'])
def test_lifecycle_rechecks_before_repeating_transition(failure):
    group = LifecycleGroup(Mock(), ['box'])
    group.set_target('active')
    item, = group.items
    item.get, item.change = Mock(), Mock()
    item.state = State.PRIMARY_STATE_INACTIVE
    future = item.change.call_async.return_value
    if failure == 'send':
        item.change.call_async.side_effect = RuntimeError('offline')
    elif failure == 'result':
        future.result.side_effect = RuntimeError('offline')
    else:
        item.state = None
        future = item.get.call_async.return_value
        future.done.return_value = False
    group.tick(0.)
    now = GET_TIMEOUT + 1 if failure == 'timeout' else 0.
    group.tick(now)
    if failure == 'timeout':
        future.cancel.assert_called_once()
    assert item.fut is None and item.error and not group.done()
    item.get.reset_mock()
    item.get.call_async.return_value = Mock()
    item.get.call_async.return_value.result.return_value.current_state.id = State.PRIMARY_STATE_ACTIVE
    group.tick(now + RETRY_DELAY / 2)
    item.get.call_async.assert_not_called()
    group.tick(now + RETRY_DELAY)
    group.tick(now + RETRY_DELAY)
    assert group.done() and not item.error
    assert item.change.call_async.call_count == (0 if failure == 'timeout' else 1)


def test_lifecycle_failure_ends_mission_before_detection(mission):
    n = mission
    group = LifecycleGroup(Mock(), ['box'])
    n.groups[0] = (group, 'inactive')
    n.source.lifecycle = group
    n.source.activate.side_effect = lambda: group.set_target('active')
    item, = group.items
    item.get.call_async.return_value.result.side_effect = RuntimeError('offline')
    n.box_center = Mock()
    assert n.on_start_manual(None, Trigger.Response()).success
    for _ in range(25):
        n.tick()
        n.clock += 1.
    assert n.status.startswith('failed:') and '시간 초과' in n.status
    assert group.target == 'inactive'
    n.box_center.assert_not_called()
    n.motion.move_group.send_goal_async.assert_not_called()
    assert n.on_start_manual(None, Trigger.Response()).success


def stopping_action(n):
    n.on_start_manual(None, Trigger.Response())
    handle = n.motion.move_group.send_goal_async.return_value.result.return_value
    handle.status = 2
    n.goal_handle = handle
    list(n.prepare_teleop(True))
    return handle


def test_failed_result_rechecked_without_resending_goal(mission):
    n = mission
    h = stopping_action(n)
    failed, retry = Future(), Future()
    failed.set_exception(RuntimeError('result lost'))
    n.result_future = failed
    h.get_result_async.return_value = retry
    n.stop('failed: canceled')
    assert n.result_future is None
    n.tick()
    h.get_result_async.assert_not_called()
    n.clock += 1.
    n.tick()
    retry.set_result(SimpleNamespace(status=5))
    n.tick()
    assert n.stopping is None and n.status == 'failed: canceled'
    h.cancel_goal_async.assert_called_once()
    h.get_result_async.assert_called_once()
    n.motion.move_group.send_goal_async.assert_not_called()
    n.lc_teleop.set_target.assert_called_with('active')


def test_stop_timeout_holds_control_until_terminal_status(mission):
    n = mission
    h = stopping_action(n)
    stale = n.result_future = Future()
    h.get_result_async.return_value = Future()
    n.stop('failed: canceled')
    n.clock += 3.
    n.tick()
    assert stale.cancelled()
    n.clock += 2.
    n.tick()
    assert n.status.startswith('failed: 액션 종료 미확인,')
    assert n.stopping and not n.on_start_manual(None, Trigger.Response()).success
    n.lc_teleop.set_target.assert_called_with('inactive')
    count = n.status_pub.publish.call_count
    n.clock += 1.
    n.tick()
    assert count == n.status_pub.publish.call_count
    h.status = 6
    n.tick()
    assert n.status == 'failed: canceled' and n.job_gen is None
    n.lc_teleop.set_target.assert_called_with('active')


def test_lost_acceptance_never_releases_control(mission):
    n = mission
    n.on_start_manual(None, Trigger.Response())
    n.pending_goal = Future()
    n.pending_goal.set_exception(RuntimeError('acceptance lost'))
    n.stop('failed: canceled')
    n.clock += 6.
    n.tick()
    assert n.pending_goal is None and n.stopping
    assert n.status.startswith('failed: 액션 종료 미확인,')
    n.lc_teleop.set_target.assert_not_called()
    assert not n.on_start_manual(None, Trigger.Response()).success


def test_cancel_transport_error_does_not_hide_termination(mission):
    n = mission
    h = stopping_action(n)
    n.result_future = Future()
    failed = Future()
    failed.set_exception(RuntimeError('cancel response lost'))
    h.cancel_goal_async.side_effect = [failed, RuntimeError('offline'), Future()]
    n.stop('failed: canceled')
    n.tick()
    for _ in range(3):
        n.clock += 1.
        n.tick()
    assert h.cancel_goal_async.call_count == 3
    assert n.stopping
    h.status = 4
    n.tick()
    assert n.status == 'failed: canceled'


def test_unknown_result_is_not_terminal(mission):
    n = mission
    h = stopping_action(n)
    n.result_future = Future()
    n.result_future.set_result(SimpleNamespace(status=0))
    n.stop('failed: canceled')
    assert n.stopping and n.result_future is None
    h.get_result_async.side_effect = RuntimeError('service unavailable')
    n.clock += 1.
    n.tick()
    assert n.stopping and n.result_future is None
    h.status = 5
    n.tick()
    assert n.stopping is None
    n.lc_teleop.set_target.assert_called_with('active')


def test_settle_reuses_recent_history_but_requires_post_move_feedback(mission):
    n = mission
    for _ in range(4):
        sample(n)
    assert list(n.motion.settle()) == []
    n.motion._last_move_end = n.clock
    wait = n.motion.settle()
    assert next(wait) is None
    sample(n)
    with pytest.raises(StopIteration):
        next(wait)


def test_settle_detects_cumulative_drift_and_times_out(mission):
    n = mission
    n.home = np.array(n.home, copy=True)
    sample(n)
    wait = n.motion.settle()
    with pytest.raises(Fail, match='정지 확인 시간 초과'):
        for _ in range(34):
            assert next(wait) is None
            n.home[1] += .002
            sample(n)
    n.motion.move_group.send_goal_async.assert_not_called()


@pytest.mark.parametrize('failure', ['gap', 'invalid', 'spike', 'partial'])
def test_settle_resets_history(mission, failure):
    n = mission
    for _ in range(4):
        sample(n)
    joint = n.cfg['arm_joints'][2]
    if failure in ('invalid', 'spike'):
        n.clock += .01
        value = np.nan if failure == 'invalid' else n.home[2] + .01
        n.on_joints(SimpleNamespace(name=[joint], position=[value]))
    else:
        n.clock += .16
        if failure == 'partial':
            n.on_joints(SimpleNamespace(name=[joint], position=[n.home[2]]))
        assert not n.js.arm_settled()
    sample(n)
    assert not n.js.arm_settled()
    for _ in range(4):
        sample(n)
    assert n.js.arm_settled()


def test_settle_high_rate_samples_do_not_shorten_window(mission):
    n = mission
    for _ in range(10):
        n.clock += .01
        n.on_joints(SimpleNamespace(name=n.cfg['arm_joints'], position=n.home))
    assert not n.js.arm_settled()


def feedback_stream(n):
    subscriptions = {}
    node = Mock()
    node.create_subscription.side_effect = lambda _, name, cb, qos: subscriptions.update({name: cb})
    n.js.subscribe(node, n.on_joints)

    def send(valid=True, *, lag=0., topic='/arm/hardware_feedback'):
        now = round(n.clock * 1e9)
        node.get_clock.return_value.now.return_value.nanoseconds = now
        sec, nanosec = divmod(now - round(lag * 1e9), 10**9)
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
                              name=n.cfg['arm_joints'] + [n.cfg['gripper_joint']],
                              position=[*n.home, .965] if valid else [np.nan] * 5)
        subscriptions[topic](msg)

    return send


def test_stale_broadcaster_does_not_fill_feedback_gap(mission):
    n = mission
    send = feedback_stream(n)
    for _ in range(5):
        n.clock += .1
        send()
    assert n.js.arm_settled()
    last_good = n.clock
    n.clock += .01
    send(False)
    for _ in range(4):
        n.clock += n.js.timeout / 5
        send(topic='/joint_states')
        assert not n.js.arm_settled() and n.js.read(n.cfg['arm_joints']) is None
        n.require_feedback(waiting=True)
    n.clock = last_good + n.js.timeout + .01
    with pytest.raises(Fail, match='만료'):
        n.require_feedback(waiting=True)
    send()
    assert not n.js.arm_settled()
    for _ in range(3):
        n.clock += .1
        send()
    assert n.js.arm_settled()


@pytest.mark.parametrize('outage', [.01, .2])
def test_action_dispatch_tolerates_only_brief_read_error(mission, outage):
    n = mission
    send = feedback_stream(n)
    send()
    n.clock += .01
    send(False)
    n.clock += outage - .01
    action = n.action(n.motion.move_group, None, 'move', 5.)
    if outage < n.cfg['settle_max_gap']:
        next(action, None)   # 10 ms 실패는 무시하고 목표 전송 (Mock 결과라 바로 끝날 수 있음)
        n.motion.move_group.send_goal_async.assert_called_once()
    else:
        with pytest.raises(Fail):
            next(action)
        n.motion.move_group.send_goal_async.assert_not_called()


def test_old_or_replayed_driver_sample_not_fresh(mission):
    n = mission
    send = feedback_stream(n)
    send(lag=n.js.timeout + .1)
    assert n.js.read(n.cfg['arm_joints']) is None
    send()
    start = n.clock
    n.clock += .1
    send(lag=.1)
    assert n.js.read(n.cfg['arm_joints'], after=start) is None


def grip_done_after(n, pattern):
    """pattern: (dt, valid) 목록. 파지 확인이 끝난 시각(첫 표본 기준)을 돌려줌, 안 끝나면 None."""
    send = feedback_stream(n)
    send()
    t0 = n.clock
    confirm = n.gripper.confirm(True)
    next(confirm)
    for dt, valid in pattern:
        n.clock += dt
        send(valid)
        try:
            next(confirm)
        except StopIteration:
            return n.clock - t0
    return None


def test_grip_stability_ignores_brief_read_error(mission):
    n = mission
    # 50 ms 간격, 중간에 10 ms 읽기 실패 한 번 -> 그대로 grip_stable_time(0.25 s) 뒤 끝남
    pattern = [(.05, True)] * 3 + [(.01, False), (.04, True)] + [(.05, True)] * 6
    done = grip_done_after(n, pattern)
    assert done is not None and done < .35


def test_grip_stability_restarts_after_long_read_error(mission):
    n = mission
    # 0.2 s 끊김(> settle_max_gap) -> 복구 뒤 다시 0.25 s 연속으로 봐야 함
    pattern = [(.05, True)] * 3 + [(.01, False), (.19, True)] + [(.05, True)] * 8
    done = grip_done_after(n, pattern)
    assert done is not None and done >= .35 + .25 - 1e-9


@pytest.mark.parametrize('manual', [True, False])
def test_inactive_teleop_stays_inactive(mission, manual):
    n = mission
    n.lc_teleop.items[0].get.call_async.return_value.result.return_value.current_state.id = State.PRIMARY_STATE_INACTIVE
    assert n.on_start(None, Trigger.Response(), manual=manual).success
    assert not n.on_start_manual(None, Trigger.Response()).success
    for _ in range(150):
        sample(n)
        n.tick()
        if n.job_gen is None:
            break
    assert n.status == 'succeeded'
    n.lc_teleop.set_target.assert_not_called()
    n.lc_teleop.tick.assert_not_called()


def test_planner_refuses_active_teleop(mission):
    n = mission
    assert n.on_start(None, Trigger.Response()).success
    n.tick()
    n.tick()
    n.tick()
    assert n.status.startswith('failed: 텔레옵 inactive')
    n.lc_teleop.set_target.assert_not_called()
    n.source.activate.assert_not_called()
    n.gripper.client.send_goal_async.assert_not_called()


def test_block_starts_while_restoring(mission):
    n = mission
    list(n.prepare_teleop(True))
    n.lc_teleop.done.return_value = False
    n.finish('failed: canceled')
    n.tick()
    assert not n.on_start(None, Trigger.Response()).success
    assert not n.on_start_manual(None, Trigger.Response()).success
    n.lc_teleop.done.return_value = True
    n.tick()
    assert n.on_start(None, Trigger.Response()).success


@pytest.mark.parametrize('bad', [0, -0.1, 1.1, float('nan'), True])
def test_invalid_motion_scale(mission, bad):
    mission.cfg['acceleration_scale'] = bad
    with pytest.raises(ValueError, match='acceleration_scale'):
        mission.motion._scale('acceleration_scale')


def completed_move(n):
    for _ in range(5):
        sample(n)
    move = n.motion.move(n.home, '들기')
    assert next(move) is None
    assert n.motion._last_move_end == n.clock
    assert n.goal_handle is None
    return move


def test_move_waits_for_all_new_feedback_after_success(mission):
    n = mission
    move = completed_move(n)
    n.clock += .01
    n.js.invalidate('read failed')
    assert next(move) is None
    n.clock += .1
    n.on_joints(SimpleNamespace(name=n.cfg['arm_joints'], position=n.home))
    assert next(move) is None
    n.clock = n.motion._last_move_end + n.cfg['joint_state_timeout'] - .01
    n.on_joints(SimpleNamespace(name=[n.cfg['gripper_joint']], position=[.965]))
    with pytest.raises(StopIteration):
        next(move)
    assert n.motion.move_group.send_goal_async.call_count == 1


@pytest.mark.parametrize('late', [False, True])
def test_move_feedback_deadline(mission, late):
    n = mission
    move = completed_move(n)
    n.clock += n.cfg['joint_state_timeout']
    if late:
        sample(n)
    with pytest.raises(Fail, match='MoveIt 완료 후 새 관절 피드백 대기 시간 초과'):
        next(move)
    assert n.motion.move_group.send_goal_async.call_count == 1
    n.motion.move_group.send_goal_async.return_value.result.return_value.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('status,code,reason', [(5, -7, '취소됨'), (6, -4, 'MoveIt error -4')])
def test_failed_move_does_not_wait_for_new_feedback(mission, status, code, reason):
    n = mission
    for _ in range(5):
        sample(n)
    handle = n.motion.move_group.send_goal_async.return_value.result.return_value
    result = handle.get_result_async.return_value.result.return_value
    result.status, result.result.error_code.val = status, code
    with pytest.raises(Fail, match=reason):
        next(n.motion.move(n.home, '들기'))


@pytest.mark.parametrize('loaded', [False, True])
@pytest.mark.parametrize('silent', [True, False])
def test_brief_dropout_keeps_original_goal(mission, loaded, silent):
    n = mission
    n.motion.loaded = loaded
    feed = feedback_stream(n)
    for _ in range(5):
        n.clock += .1
        feed()
    client = n.motion.move_group
    handle = client.send_goal_async.return_value.result.return_value
    result = handle.get_result_async.return_value = Future()
    n.job_gen = n.motion.move(n.home, '운반' if loaded else 'Victim')
    n.tick()
    for _ in range(35):
        n.clock += .1
        if not silent:
            feed(False)
        n.tick()
    assert n.goal_handle is handle and not n.stopping
    n.clock += .1
    feed()
    n.tick()
    result.set_result(SimpleNamespace(status=4, result=SimpleNamespace(error_code=SimpleNamespace(val=1))))
    n.tick()
    for _ in range(10):
        n.clock += .1
        feed()
        n.tick()
    assert n.status == 'succeeded'
    handle.cancel_goal_async.assert_not_called()
    client.send_goal_async.assert_called_once()


@pytest.mark.parametrize('invalid', [True, False])
def test_grip_recovers_after_long_gap(mission, invalid):
    n = mission
    feed = feedback_stream(n)
    feed()
    check = n.gripper.confirm(True)
    next(check)
    for _ in range(3):
        n.clock += .1
        feed()
        next(check)
    if invalid:
        n.clock += .01
        feed(False)
    n.clock += 2.5
    feed()
    next(check)
    for dt in [.1, .1, .04]:
        n.clock += dt
        feed()
        next(check)
    n.clock += .02
    feed()
    with pytest.raises(StopIteration):
        next(check)
    assert n.grip_samples is None


def test_grip_late_recovery_insufficient_samples(mission):
    n = mission
    feed = feedback_stream(n)
    feed()
    check = n.gripper.confirm(True)
    next(check)
    n.clock += 3.85
    feed()
    next(check)
    n.clock += .16
    feed()
    with pytest.raises(Fail, match='통신 장애'):
        next(check)
    assert n.grip_samples is None


def test_grip_angle_spike_between_ticks_resets_stability(mission):
    n = mission
    n.status = 'running: close'
    check = n.gripper.confirm(True)
    next(check)
    for _ in range(3):
        sample(n)
        next(check)
    n.clock += .01
    n.on_joints(SimpleNamespace(name=n.cfg['arm_joints'] + [n.cfg['gripper_joint']],
                               position=[*n.home, 1.40]))
    for _ in range(3):
        sample(n)
        next(check)
    sample(n)
    with pytest.raises(StopIteration):
        next(check)


@pytest.mark.parametrize('case', ['resume', 'expired', 'rejected', 'manual', 'success'])
def test_victim_disconnect(mission, case):
    n = mission
    for _ in range(5):
        sample(n)
    send = n.motion.move_group.send_goal_async
    first = send.return_value
    send.side_effect = [first, action().send_goal_async.return_value]
    handle = first.result.return_value
    result = handle.get_result_async.return_value = Future()
    ack = handle.cancel_goal_async.return_value = Future()
    n.job_gen = n.motion.move(n.place, 'victim XY 보정', replan=n.cfg['victim_replan_on_disconnect'])
    n.tick()
    n.js.invalidate()
    n.clock += .2   # settle_max_gap 보다 긴 끊김
    n.tick()
    handle.cancel_goal_async.assert_called_once()
    ack.set_result(SimpleNamespace(goals_canceling=[] if case == 'rejected' else [SimpleNamespace(goal_id=handle.goal_id)]))
    if case == 'manual':
        n.on_cancel(None, Trigger.Response())
    n.clock += 4.1 if case == 'expired' else 3.7
    n.home = n.home.copy()
    n.home[0] += .1
    sample(n)
    n.tick()
    assert send.call_count == 1
    result.set_result(SimpleNamespace(status=4 if case == 'success' else 5,
                                      result=SimpleNamespace(error_code=SimpleNamespace(val=1))))
    for _ in range(15):
        sample(n)
        n.tick()
    assert send.call_count == (2 if case == 'resume' else 1)
    assert (n.status == 'succeeded') == (case in ('resume', 'success'))
    if case == 'resume':
        a, b = [c.args[0].request for c in send.call_args_list]
        assert a.goal_constraints == b.goal_constraints
        np.testing.assert_allclose(b.start_state.joint_state.position, n.home)


def scene_calls(n):
    """apply_planning_scene 요청 -> ('attach' | 'remove', 그 시점의 미션 상태)."""
    out = []
    for c in n.held_box.client.call_async.call_args_list:
        scene = c.args[0].scene
        attached = scene.robot_state.attached_collision_objects[0]
        out.append('attach' if attached.object.operation == attached.object.ADD else 'remove')
    return out


def test_box_attached_only_while_carrying(mission):
    n = mission
    carried = []
    send = n.motion.move_group.send_goal_async
    send.side_effect = lambda *a, **k: (carried.append(n.held_box.attached), send.return_value)[1]
    run(n)
    assert scene_calls(n) == ['remove', 'attach', 'remove']
    # 상자 위로, 잡는 높이로: 없음 / 들기 ~ 놓는 높이로: 붙음 / 올라오기, home: 없음
    assert carried == [False, False, True, True, True, True, True, False, False]
    assert not n.held_box.attached


def test_attached_box_geometry(mission):
    n = mission
    scene = []
    n.held_box.client.call_async.side_effect = lambda req: (scene.append(req.scene),
                                                            n.held_box.client.call_async.return_value)[1]
    q = n.motion.solutions(np.array([-.326, .009, -.207, np.pi / 2]), n.home)[0]
    for _ in n.held_box.attach(q, n.motion.urdf):
        pass
    obj = scene[-1].robot_state.attached_collision_objects[0]
    assert obj.link_name == obj.object.header.frame_id == n.cfg['tip_link']
    assert obj.object.id == BOX_ID and list(obj.object.primitives[0].dimensions) == [0.095] * 3
    assert {'gripper_left_finger_link', 'gripper_right_finger_link'} <= set(obj.touch_links)
    assert 'arm_link4' not in obj.touch_links
    # tip 기준 위치/회전을 다시 arm_base_link 로: 중심 = TCP - grasp_height_offset, 상자는 수평
    pos, rot = box_in_tip(n.motion.kin, q, n.cfg['grasp_height_offset'])
    t = n.motion.kin.tip_transform(q)
    center = t[:3, :3] @ pos + t[:3, 3]
    assert np.allclose(center, n.motion.kin.tcp_position(q) - [0, 0, n.cfg['grasp_height_offset']])
    assert np.allclose((t[:3, :3] @ rot)[:, 2], [0, 0, 1])
    assert n.held_box.attached


def test_attach_rejected_stops_before_lift(mission):
    n = mission
    n.held_box.client.call_async.return_value.result.return_value.success = False
    statuses = run(n)
    assert 'running: lift' not in statuses
    assert statuses[-1].startswith('failed: 상자 부착')


def test_leftover_cleanup_failure_is_not_fatal(mission):
    n = mission
    results = iter([False, True, True])
    future = n.held_box.client.call_async.return_value
    future.result.side_effect = lambda: SimpleNamespace(success=next(results))
    assert run(n)[-1] == 'succeeded'
    assert scene_calls(n) == ['remove', 'attach', 'remove']


def test_attach_disabled(mission):
    n = mission
    n.held_box.enabled = False
    assert run(n)[-1] == 'succeeded'
    n.held_box.client.call_async.assert_not_called()


def test_gripper_links_from_urdf(mission):
    links = gripper_links(mission.motion.urdf, 'gripper_base_link')
    assert links[0] == 'gripper_base_link'
    assert 'arm_link4' not in links and 'gripper_left_link1' in links


def interrupt_and_resume(n, handle, result):
    """진행 중 이동에 피드백 끊김 -> 취소 승인 -> 정지 확인까지 진행 (다음 목표 전송 직전)."""
    ack = handle.cancel_goal_async.return_value = Future()
    n.js.invalidate()
    n.clock += .2   # settle_max_gap 보다 긴 끊김
    n.tick()
    ack.set_result(SimpleNamespace(goals_canceling=[SimpleNamespace(goal_id=handle.goal_id)]))
    result.set_result(SimpleNamespace(status=5, result=SimpleNamespace(error_code=SimpleNamespace(val=1))))
    for _ in range(8):
        sample(n)
        n.tick()


def replan_clients(n, count, final_code=1):
    """첫 목표 + 재계획 count 번. 마지막 목표만 결과 final_code 로 끝남."""
    clients = [action() for _ in range(count + 1)]
    handles, results = [], []
    for c in clients:
        h = c.send_goal_async.return_value.result.return_value
        handles.append(h)
        results.append(Future())
        h.get_result_async.return_value = results[-1]
    last = clients[-1].send_goal_async.return_value.result.return_value.get_result_async.return_value
    n.motion.move_group.send_goal_async.side_effect = [c.send_goal_async.return_value for c in clients]
    return handles, results, last


def test_replan_keeps_first_epoch_and_rechecks_grip(mission):
    n = mission
    n.motion.loaded = True
    confirms = []

    def confirm(closing):
        confirms.append(closing)
        yield from ()

    n.gripper.confirm = confirm
    for _ in range(5):
        sample(n)
    handles, results, last = replan_clients(n, 1)
    n.job_gen = n.motion.move(n.place, 'place_lidar', replan=True)
    n.tick()
    interrupt_and_resume(n, handles[0], results[0])
    assert n.motion.move_group.send_goal_async.call_count == 2
    # 재계획한 목표는 끊김 없이 성공
    last.set_result(SimpleNamespace(status=4, result=SimpleNamespace(error_code=SimpleNamespace(val=1))))
    for _ in range(10):
        sample(n)
        n.tick()
    assert n.status == 'succeeded'
    assert confirms == [True]


def test_replan_limit(mission):
    n = mission
    for _ in range(5):
        sample(n)
    limit = n.cfg['replan_max']
    handles, results, _ = replan_clients(n, limit + 1)
    n.job_gen = n.motion.move(n.place, 'place_lidar', replan=True)
    n.tick()
    for i in range(limit + 1):
        interrupt_and_resume(n, handles[i], results[i])
    assert n.motion.move_group.send_goal_async.call_count == limit + 1
    for _ in range(5):
        sample(n)
        n.tick()
    assert n.status.startswith('failed: place_lidar: 재계획 횟수 초과')


def test_candidate_failure_after_replan_does_not_try_next_solution(mission):
    n = mission
    for _ in range(5):
        sample(n)
    handles, results, last = replan_clients(n, 1)
    sols = [n.place, n.place + 0.01]
    n.job_gen = n.motion.move_any(sols, '놓는 높이로', replan=True)
    n.tick()
    interrupt_and_resume(n, handles[0], results[0])
    last.set_result(SimpleNamespace(status=6, result=SimpleNamespace(error_code=SimpleNamespace(val=-1))))
    for _ in range(10):
        sample(n)
        n.tick()
    assert n.status.startswith('failed: 놓는 높이로: MoveIt error -1 (재계획 후)')
    assert n.motion.move_group.send_goal_async.call_count == 2


@pytest.mark.parametrize('replan', [False, True])
def test_supply_passes_replan_flag(mission, replan):
    n = mission
    n.replan = replan
    flags = []
    move, move_any = n.motion.move, n.motion.move_any

    def rec(f):
        def wrapped(*a, replan=False, **k):
            flags.append(replan)
            return f(*a, replan=replan, **k)
        return wrapped

    n.motion.move, n.motion.move_any = rec(move), rec(move_any)
    assert run(n)[-1] == 'succeeded'
    assert len(flags) >= 9 and set(flags) == {replan}


def _matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def test_quaternion_including_half_turns():
    rng = np.random.default_rng(0)
    mats = [np.diag([1., -1., -1.]), np.diag([-1., 1., -1.]), np.diag([-1., -1., 1.]), np.eye(3),
            np.array([[0., -1, 0], [-1, 0, 0], [0, 0, -1]]),   # 180도, 축 (1, -1, 0)
            np.array([[0., 0, -1], [0, -1, 0], [-1, 0, 0]])]   # 180도, 축 (1, 0, -1)
    for _ in range(500):
        q = rng.normal(size=4)
        mats.append(_matrix(*(q / np.linalg.norm(q))))
    for m in mats:
        np.testing.assert_allclose(_matrix(*_quaternion(m)), m, atol=1e-9)


def test_cleanup_connection_failure_stops_before_moving(mission):
    n = mission
    n.held_box.client.service_is_ready.return_value = False
    statuses = run(n)
    assert 'running: approach' not in statuses
    assert statuses[-1].startswith('failed: /apply_planning_scene 연결 시간 초과')
    n.gripper.client.send_goal_async.assert_not_called()


def test_detach_rejected_after_release_continues(mission):
    n = mission
    results = iter([True, True, False])   # 시작 정리, 부착, 놓은 뒤 떼기(거부)
    future = n.held_box.client.call_async.return_value
    future.result.side_effect = lambda: SimpleNamespace(success=next(results))
    statuses = run(n)
    assert statuses[-1] == 'succeeded'
    assert 'running: return_home' in statuses
    assert not n.held_box.attached
    warned = [c.args[0] for c in n.get_logger.return_value.warn.call_args_list]
    assert any('상자 떼기' in w and '계속 진행' in w for w in warned)


def test_detach_connection_failure_after_release_stops(mission):
    n = mission
    ready = iter([True, True, False])
    n.held_box.client.service_is_ready.side_effect = lambda: next(ready, False)
    statuses = run(n)
    assert 'running: retreat' not in statuses
    assert statuses[-1].startswith('failed: /apply_planning_scene 연결 시간 초과')


def test_settle_survives_brief_read_failures(mission):
    """2026-12-23 실물: 초당 약 20회 읽기 실패(10 ms 씩)로 정지 확인이 3초 동안 끝나지 않았음."""
    n = mission
    send = feedback_stream(n)
    start = n.clock
    settled_at = None
    for i in range(100):   # 100 Hz, 다섯 번에 한 번 읽기 실패
        n.clock += .01
        send(valid=i % 5 != 4)
        if settled_at is None and n.js.arm_settled():
            settled_at = n.clock
    assert settled_at is not None and settled_at - start < .5
    assert n.js.interruptions == 20   # 끊김 기록은 그대로 남음 (재계획, 파지 확인용)


def test_settle_resets_after_long_read_failure(mission):
    n = mission
    send = feedback_stream(n)
    for _ in range(40):
        n.clock += .01
        send()
    assert n.js.arm_settled()
    for _ in range(16):   # 0.16 s 연속 실패 > settle_max_gap
        n.clock += .01
        send(False)
    n.clock += .01
    send()
    assert not n.js.arm_settled()
    for _ in range(31):
        n.clock += .01
        send()
    assert n.js.arm_settled()


def test_settle_detects_motion_across_read_failure(mission):
    n = mission
    send = feedback_stream(n)
    for _ in range(40):
        n.clock += .01
        send()
    n.clock += .01
    send(False)
    n.home = n.home.copy()
    n.home[1] += .01   # 실패 사이에 0.01 rad 움직임 -> 허용 0.005 초과
    for _ in range(5):
        n.clock += .01
        send()
        assert not n.js.arm_settled()


def test_victim_brief_read_error_keeps_goal(mission):
    """2026-12-23 실물: 10 ms 실패 두 번으로 victim XY 보정이 2번 재계획됐음 -> 이제 무시."""
    n = mission
    feed = feedback_stream(n)
    for _ in range(5):
        n.clock += .01
        feed()
    handle = n.motion.move_group.send_goal_async.return_value.result.return_value
    result = handle.get_result_async.return_value = Future()
    n.job_gen = n.motion.move(n.place, 'victim XY 보정', replan=True)
    for i in range(60):
        n.clock += .01
        feed(i % 7 != 3)
        if i % 10 == 0:
            n.tick()
    handle.cancel_goal_async.assert_not_called()
    result.set_result(SimpleNamespace(status=4, result=SimpleNamespace(error_code=SimpleNamespace(val=1))))
    for _ in range(20):
        n.clock += .01
        feed()
        n.tick()
    assert n.status == 'succeeded'
    n.motion.move_group.send_goal_async.assert_called_once()


@pytest.mark.parametrize('loaded', [False, True])
def test_finish_opens_gripper_unless_carrying(mission, loaded):
    n = mission
    n.gripper.idle_client = action()
    n.motion.loaded = loaded
    n.finish('failed: test')
    send = n.gripper.idle_client.send_goal_async
    if loaded:
        send.assert_not_called()
    else:
        assert [c.args[0].command.position[0] for c in send.call_args_list] == [n.cfg['gripper_open']]


def test_supply_and_victim_end_with_open_gripper(mission):
    n = mission
    n.gripper.idle_client = action()
    assert run(n)[-1] == 'succeeded'
    n.gripper.idle_client.send_goal_async.assert_called_once()
