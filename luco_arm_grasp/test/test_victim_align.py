import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from std_srvs.srv import Trigger

from luco_arm_grasp.mission_base import Fail
from luco_arm_grasp.victim_align import VictimAlign, align_target, nearest, top_point
from test_mission import mission, sample, scene_calls  # noqa: F401

Q = np.array([-0.00000260, 2.04410316, 1.74194568, -1.21475241])
ORIGIN = np.array([.006, .03, .0557])
RAY = np.array([-1., .006, -.004])


def reply(top, stamp=10.):
    tcp = np.array([-.1047, .0189, .031])
    dx, dy, dz = top - tcp
    grip = dict(frame='gripper_base_link', tcp_offset=tcp.tolist(), dx=dx, dy=dy, dz=dz)
    data = dict(stamp=stamp, camera='wrist', ok=True, gripper=grip)
    return Trigger.Response(success=True, message=json.dumps(data))


@pytest.mark.parametrize('sign', [-1, 0, 1])
def test_image_center(mission, sign):
    k = mission.motion.kin
    top = ORIGIN + .3 * RAY + sign * np.array([0., .04, .03])
    measured = top_point(reply(top), 'gripper_base_link', 9.)
    target = align_target(k, Q, measured, ORIGIN, RAY, .1)
    np.testing.assert_allclose(target[2:], k.task(Q)[2:], atol=1e-9)
    if not sign:
        np.testing.assert_allclose(target, k.task(Q))
    q = nearest(k, target, Q)
    t0, t1 = k.tip_transform(Q), k.tip_transform(q)
    box = t0[:3, :3] @ top + t0[:3, 3]
    view = t1[:3, :3].T @ (box - t1[:3, 3]) - ORIGIN
    assert np.linalg.norm(np.cross(view, RAY)) < .0011


def test_invalid_estimate(mission):
    top = ORIGIN + .3 * RAY
    for msg in (reply(top, 7.), reply(top + np.nan), Trigger.Response(success=False)):
        with pytest.raises(Fail):
            top_point(msg, 'gripper_base_link', 9.)
    with pytest.raises(Fail):
        align_target(mission.motion.kin, Q, top + [0, .2, 0], ORIGIN, RAY, .1)
    with pytest.raises(Fail):
        align_target(mission.motion.kin, Q, top, ORIGIN, -RAY, .1)


@pytest.mark.parametrize('success', [True, False])
def test_victim_mission(mission, success):
    n = mission
    n.get_clock = Mock()
    n.get_clock.return_value.now.return_value.nanoseconds = 9_000_000_000
    n.lc_box.names.return_value = ['/box_pose_node']
    v = n.victim = object.__new__(VictimAlign)
    v.node, v.params, v.estimate = n, Mock(), Mock()
    v.params.call_async.return_value.result.return_value.values = [SimpleNamespace(double_array_value=Q)]
    result = reply(ORIGIN + .3 * RAY + [0., .04, .03])
    result.success = success
    v.estimate.call_async.return_value.result.return_value = result
    tf = n.source.tf.lookup_transform.return_value.transform
    tf.translation = SimpleNamespace(x=ORIGIN[0], y=ORIGIN[1], z=ORIGIN[2])
    tf.rotation = SimpleNamespace(x=0., y=-np.sqrt(.5), z=0., w=np.sqrt(.5))
    n.motion.q_now = lambda: n.motion.grav.to_motor(Q, False)
    assert n.on_victim(None, Trigger.Response()).success
    assert not n.on_start_manual(None, Trigger.Response()).success
    for _ in range(160):
        sample(n)
        v.on_info(SimpleNamespace(header=SimpleNamespace(frame_id='optical'), width=641, height=481,
                                  k=[500., 0., 320., 0., 500., 240., 0., 0., 1.]))
        n.tick()
        if n.job_gen is None:
            break
    assert n.job_gen is None
    v.estimate.call_async.assert_called_once()
    n.gripper.client.send_goal_async.assert_not_called()
    # 이전 파지가 남긴 상자를 victim 이동 전에 정리
    assert scene_calls(n) == ['remove']
    # 성공·실패 모두 끝나면 그리퍼를 열림으로 (victim 은 상자를 들지 않음)
    n.gripper.idle_client.send_goal_async.assert_called_once()
    n.lc_teleop.set_target.assert_called_with('active')
    calls = n.motion.move_group.send_goal_async.call_args_list
    assert len(calls) > 1 if success else len(calls) == 1
    sent = [j.position for j in calls[0].args[0].request.goal_constraints[0].joint_constraints]
    np.testing.assert_allclose(sent, n.motion.grav.to_motor(Q, False))
    assert n.status == 'succeeded' if success else n.status.startswith('failed: estimate_top')


@pytest.mark.parametrize('stage', ['세모 이동 전', 'estimate_top 후 XY 보정 전'])
@pytest.mark.parametrize('late', [False, True])
def test_wait_feedback_requires_fresh_arm_and_gripper(mission, stage, late):
    n = mission
    v = object.__new__(VictimAlign)
    v.node = n
    sample(n)
    wait = v._wait_feedback(stage)
    next(wait)  # 이전 정상값만으로는 진행하지 않는다.
    start = n.clock
    n.js.invalidate()
    n.clock += .1
    next(wait)
    n.clock = start + 3.8
    n.on_joints(SimpleNamespace(name=n.cfg['arm_joints'], position=n.home))
    next(wait)
    n.clock = start + (4.01 if late else 3.9)
    n.on_joints(SimpleNamespace(name=[n.cfg['gripper_joint']], position=[0.]))
    if late:
        with pytest.raises(Fail, match=stage + '.*시간 초과'):
            next(wait)
    else:
        with pytest.raises(StopIteration):
            next(wait)
    n.motion.move_group.send_goal_async.assert_not_called()
