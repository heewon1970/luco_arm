"""ROS 그래프나 모터에 연결하지 않고 미션 순서와 명령을 검증한다."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import xacro
from ament_index_python.packages import get_package_share_directory
from std_srvs.srv import Trigger

from luco_arm_common import arm_config
from luco_arm_common.joint_state_cache import JointStateCache
from luco_arm_grasp.mission_base import Fail
from luco_arm_grasp.arm_motion import ArmMotion
from luco_arm_grasp.grasp_supply import GraspSupply
from luco_arm_grasp.gripper import Gripper


def action():
    client = Mock()
    handle = client.send_goal_async.return_value.result.return_value
    handle.accepted = True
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
    n.js = JointStateCache(n.cfg)
    n.stopping = n.result_future = n.pending_goal = None
    n.clock = 1.
    monkeypatch.setattr('time.monotonic', lambda: n.clock)
    n.grasp_angle, n.release_angle = 0.965, 0.
    n.release = True
    n.lc_timeout = 20.
    n.pitch = np.pi/2
    n.box_mode = 'camera'
    n.lc_box, n.lc_teleop = Mock(), Mock()
    n.groups = [(n.lc_box, 'inactive'), (n.lc_teleop, 'active')]
    n.motion = object.__new__(ArmMotion)
    n.motion.mission, n.motion.cfg, n.motion.loaded = n, n.cfg, False
    n.motion.plan_time, n.motion.vel_scale, n.motion.step_timeout = 5., 0.3, 30.
    n.motion.move_group = action()
    path = get_package_share_directory('luco_description') + '/urdf/luco_description.urdf.xacro'
    n.motion.on_description(SimpleNamespace(data=xacro.process_file(path).toxml()))
    n.gripper = object.__new__(Gripper)
    n.gripper.mission, n.gripper.cfg = n, n.cfg
    n.gripper.client = action()
    n.gripper.grip_min, n.gripper.grip_max = n.cfg['grip_min'], n.cfg['grip_max']
    n.gripper.require_stalled = n.cfg['require_stalled']
    n.contact = SimpleNamespace(status=4, result=SimpleNamespace(stalled=True, reached_goal=False))
    future = n.gripper.client.send_goal_async.return_value.result.return_value.get_result_async.return_value
    opened = future.result.return_value
    opened.result.reached_goal = True
    future.result.side_effect = [opened, n.contact, opened]
    n.gripper.check_grip = True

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
    assert n.on_start(None, Trigger.Response()).success
    assert not n.on_start(None, Trigger.Response()).success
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
    stages = 'lifecycle box open approach descend close lift home rotate place lower release retreat return_home'
    assert run(n) == ['running: ' + s for s in stages.split()] + ['succeeded']
    assert [c.args[0].command.position[0] for c in n.gripper.client.send_goal_async.call_args_list] == [
        n.cfg['gripper_open'], n.cfg['gripper_closed'], n.cfg['gripper_open']]
    goals = [c.args[0].request for c in n.motion.move_group.send_goal_async.call_args_list]
    assert len(goals) == 9
    assert all(g.group_name == 'arm' and g.max_velocity_scaling_factor == 0.3 for g in goals)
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
    assert n.on_start(None, Trigger.Response()).success
    for _ in range(15):
        sample(n)
        n.tick()
        if n.goal_handle is not None:
            break
    assert n.on_cancel(None, Trigger.Response()).success
    handle.cancel_goal_async.assert_called_once()
    assert n.stopping and not n.on_start(None, Trigger.Response()).success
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
    n.on_start(None, Trigger.Response())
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


def test_stale_arm_cannot_settle(mission):
    n = mission
    sample(n)
    with pytest.raises(Fail, match='만료'):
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
    n.on_start(None, Trigger.Response())
    for _ in range(30):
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


def test_no_new_gripper_data(mission):
    n = mission
    sample(n)
    n.on_joints(SimpleNamespace(name=[n.cfg['gripper_joint']], position=[.965]))
    with pytest.raises(Fail, match='만료'):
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
