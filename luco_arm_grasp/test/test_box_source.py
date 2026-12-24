"""동일한 가상 CV 서비스로 진단과 자동 파지의 단일 요청 정책을 확인한다."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from luco_interfaces.srv import GetBoxPose

from luco_arm_grasp import box_source, box_target
from luco_arm_grasp.grasp_supply import GraspSupply
from luco_arm_grasp.mission_base import Fail


@pytest.fixture
def camera(monkeypatch):
    node = Mock()
    client = node.create_client.return_value
    client.service_is_ready.return_value = True
    response = GetBoxPose.Response(success=True, message='once')
    response.header.frame_id = 'base_link'
    response.box.ok = True
    response.box.x, response.box.y, response.box.z = -.46, .01, .2
    client.call_async.return_value.result.return_value = response
    tf = Mock()
    t = TransformStamped()
    t.transform.rotation.w = 1.
    t.transform.translation.x = .1
    tf.lookup_transform.return_value = t
    monkeypatch.setattr(box_source, 'Buffer', lambda: tf)
    monkeypatch.setattr(box_source, 'TransformListener', Mock())
    group = Mock()
    group.done.return_value = True
    monkeypatch.setattr(box_source, 'LifecycleGroup', lambda *_: group)
    cfg = dict(base_link='arm_base_link', box_forward_offset=.02,
               grasp_pitch_deg=85, grasp_height_offset=0., grasp_pre_height=.1, joint_state_timeout=.5,
               arm_joints=['j1', 'j2', 'j3', 'j4'], gripper_joint='grip')
    source = box_source.BoxSource(node, cfg, '00_supply_box', ['box_pose_node'])
    return SimpleNamespace(node=node, client=client, response=response, source=source, cfg=cfg)


def mission(source):
    n = object.__new__(GraspSupply)
    n.source = source
    n.box_mode = 'camera'
    n.pending_goal = n.goal_handle = None
    return n


def finish(gen):
    with pytest.raises(StopIteration) as result:
        next(gen)
    return result.value.value


def test_camera_request_once(camera):
    out = finish(mission(camera.source).box_center())
    np.testing.assert_allclose(out['center_arm'], [-.38, .01, .2])
    camera.client.call_async.assert_called_once()
    req = camera.client.call_async.call_args.args[0]
    assert req.refresh and req.class_name == '00_supply_box'


@pytest.mark.parametrize('failure', ['detection', 'confidence', 'transform'])
def test_no_redetection(camera, failure):
    if failure == 'detection':
        camera.response.success = False
    elif failure == 'confidence':
        camera.response.box.ok = False
    else:
        camera.source.tf.lookup_transform.side_effect = RuntimeError('no TF')
    with pytest.raises(Fail):
        next(mission(camera.source).box_center())
    camera.client.call_async.assert_called_once()


@pytest.mark.parametrize('stage', ['ready', 'send', 'receive'])
def test_camera_communication_failure(camera, stage):
    client = camera.client
    operation = {'ready': client.service_is_ready, 'send': client.call_async,
                 'receive': client.call_async.return_value.result}[stage]
    operation.side_effect = RuntimeError('offline')
    with pytest.raises(Fail, match='상자 인식 서비스 통신 실패.*offline'):
        next(mission(camera.source).box_center())
    assert client.call_async.call_count == (0 if stage == 'ready' else 1)


def test_fixed_without_cv(camera):
    n = mission(camera.source)
    n.box_mode, n.fixed_box = 'fixed', [-.46, .01, .2]
    camera.source.tf.can_transform.side_effect = [False, True]
    gen = n.box_center()
    assert next(gen) is None
    np.testing.assert_allclose(finish(gen)['center_arm'], [-.38, .01, .2])
    camera.client.call_async.assert_not_called()


@pytest.mark.parametrize('restore,success,state,pitch_override', [
    (True, True, 'fresh', 82.), (False, True, 'missing', None), (True, False, 'missing', None),
    (True, False, 'send', None), (True, False, 'receive', None),
    (True, True, 'expired', None), (True, True, 'nan', None),
])
def test_diagnostic(camera, monkeypatch, capsys, restore, success, state, pitch_override):
    if state == 'send':
        camera.client.call_async.side_effect = RuntimeError('offline')
    elif state == 'receive':
        camera.client.call_async.return_value.result.side_effect = RuntimeError('offline')
    camera.response.success = success
    camera.response.box.ok = False
    camera.response.box.reason = 'low score'
    node = camera.node
    def param(name, default):
        if name == 'pitch_deg' and pitch_override is not None:
            return SimpleNamespace(value=pitch_override)
        return SimpleNamespace(value=restore if name == 'restore_state' else default)
    node.declare_parameter.side_effect = param
    from builtin_interfaces.msg import Time
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    ros = Mock()
    ros.create_node.return_value = node
    monkeypatch.setattr(box_target, 'rclpy', ros)
    monkeypatch.setattr(box_target.arm_config, 'load', lambda: camera.cfg)
    monkeypatch.setattr(box_target, 'time', SimpleNamespace(monotonic=Mock(side_effect=range(100))))
    clock = Mock(return_value=1.)
    monkeypatch.setattr('luco_arm_common.joint_state_cache.time', SimpleNamespace(monotonic=clock))
    k = Mock()
    k.base_axis_xy.return_value = (0., 0.)
    k.ik_analytic_all.return_value = [np.zeros(4)]
    k.nearest_solution.return_value = (np.zeros(4), True)
    monkeypatch.setattr(box_target.arm_config, 'kinematics', lambda *_: k)

    def subscribe(_, topic, callback, qos):
        if topic == '/robot_description':
            callback(SimpleNamespace(data='<robot><ros2_control name="LucoArmSystem"><hardware>'
                                         '<plugin>mock_components/GenericSystem</plugin>'
                                         '</hardware></ros2_control></robot>'))
        elif topic == '/joint_states':
            values = [1., 2., 3., np.nan if state == 'nan' else 4.]
            if state == 'missing':
                values.pop()
            callback(SimpleNamespace(name=camera.cfg['arm_joints'], position=values))
            if state == 'expired':
                clock.return_value = 1.5

    node.create_subscription.side_effect = subscribe
    assert box_target.main() == (0 if success else 1)
    camera.client.call_async.assert_called_once()
    assert camera.client.call_async.call_args.args[0].refresh
    assert [c.args[0] for c in camera.source.lifecycle.set_target.call_args_list] == (
        ['active', 'inactive'] if restore else ['active'])
    if state in ('send', 'receive'):
        error = node.get_logger.return_value.error.call_args.args[0]
        assert '상자 인식 서비스 통신 실패' in error and 'offline' in error
        ros.shutdown.assert_called_once()
    if success:
        output = capsys.readouterr().out
        assert 'ok=False' in output and output.count('해 1개') == 2
        assert k.ik_analytic_all.call_count == 2
        for call in k.ik_analytic_all.call_args_list:
            assert call.args[0][3] == pytest.approx(np.radians(85 if pitch_override is None else pitch_override))
        if state == 'fresh':
            assert output.count('가까운 해') == 2
            assert k.nearest_solution.call_args.args[1] == [1., 2., 3., 4.]
        else:
            k.nearest_solution.assert_not_called()
            assert '가까운 해' not in output
            assert '선택 생략' in str(node.get_logger.return_value.warn.call_args_list)
        assert 'low score' in str(node.get_logger.return_value.warn.call_args_list)
