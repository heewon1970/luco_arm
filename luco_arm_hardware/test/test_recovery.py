"""하드웨어를 연결하지 않고 복구 정책과 순서 확인."""
from pathlib import Path
import runpy
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from std_srvs.srv import Trigger

hardware = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/arm_hardware.py'))
ArmHardware = hardware['ArmHardware']
ARM_CONTROLLERS = hardware['ARM_CONTROLLERS']
JSB = hardware['JSB']


def test_recovery_guard():
    node = Mock(enabled=False, busy=set())
    request = Trigger.Request()

    def recover():
        return ArmHardware.recover(node, request, Trigger.Response()).success

    assert not recover()
    node.enabled = True
    ArmHardware.on_grasp(node, SimpleNamespace(data='running: rotate'))
    assert not recover()
    ArmHardware.on_grasp(node, SimpleNamespace(data='failed: canceled'))
    for code in [GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING]:
        ArmHardware.on_goals(node, '/move_action', SimpleNamespace(status_list=[GoalStatus(status=code)]))
        assert not recover()
    node.ensure_active.assert_not_called()
    ArmHardware.on_goals(node, '/move_action', SimpleNamespace(status_list=[]))
    assert recover()
    node.ensure_active.assert_called_once_with(recovery=True)


def test_restore_optional_pan():
    for pan in (False, True):
        node = Mock()
        node.arm = {"arm_joints": ["arm"], "gripper_joint": "grip"}
        node.hw_label.side_effect = ['unconfigured', 'active']
        node.controllers.return_value = {'pan_controller': 'inactive'} if pan else {}
        node.fresh_state.wait.return_value = True
        ArmHardware.ensure_active(node, recovery=True)
        assert [call.args[1] for call in node.set_hw.call_args_list] == ['inactive', 'active']
        node.set_controllers.assert_any_call(deactivate=[JSB])
        expected = [JSB, *ARM_CONTROLLERS] + (['pan_controller'] if pan else [])
        node.set_controllers.assert_called_with(activate=expected)
        node.fresh_state.wait.assert_called_once()


def test_missing_feedback_is_not_success():
    node = Mock(enabled=True, busy=set())
    node.hw_label.return_value = 'active'
    node.controllers.return_value = {}
    node.fresh_state.wait.return_value = False
    node.ensure_active.side_effect = lambda **kwargs: ArmHardware.ensure_active(node, **kwargs)
    result = ArmHardware.recover(node, Trigger.Request(), Trigger.Response())
    assert not result.success
    assert '관절 상태' in result.message
    node.set_hw.assert_not_called()


def test_unconfirmed_stop_still_blocks_recovery():
    n = Mock(enabled=True, busy=set())
    ArmHardware.on_grasp(n, SimpleNamespace(data='failed: 액션 종료 미확인, 제어권 복귀 보류'))
    assert not ArmHardware.recover(n, None, Trigger.Response()).success
    n.ensure_active.assert_not_called()
    assert ArmHardware.on_deactivate(n, None) == hardware['TransitionCallbackReturn'].FAILURE
    n.fold_home.assert_not_called()
    ArmHardware.on_grasp(n, SimpleNamespace(data='failed: canceled'))
    assert not n.busy


def test_feedback_lost_before_recovery_returns():
    node = Mock(enabled=True, busy=set())
    node.arm = {'arm_joints': ['arm'], 'gripper_joint': 'grip'}
    node.hw_label.return_value = 'active'
    node.controllers.return_value = {}
    node.fresh_state.wait.return_value = True
    node.js.read.return_value = None
    node.ensure_active.side_effect = lambda **kwargs: ArmHardware.ensure_active(node, **kwargs)
    assert not ArmHardware.recover(node, None, Trigger.Response()).success


def test_service_timeout_cancels_only_pending_future(monkeypatch):
    from rclpy.task import Future

    node = SimpleNamespace(timeout=20.)
    client = Mock()
    pending, ready = Future(), Future()
    ready.set_result(Trigger.Response(success=True))
    client.call_async.side_effect = [pending, ready]
    clock = Mock()
    clock.monotonic.side_effect = [0., 20., 20.01, 21.]
    monkeypatch.setitem(ArmHardware.call.__globals__, 'time', clock)
    with pytest.raises(hardware['Fail'], match='조회: 응답 없음'):
        ArmHardware.call(node, client, Trigger.Request(), '조회')
    clock.sleep.assert_called_once_with(.02)
    assert pending.cancelled()
    assert ArmHardware.call(node, client, Trigger.Request(), '조회').success


@pytest.mark.parametrize('fault', ['ID 2 Torque Enable=0', 'ID 2 Hardware Error Status=32',
                                   'ID 5 read failed', ''])
def test_active_recovery_checks_real_registers(fault):
    n = Mock(enabled=True, busy=set())
    n.component.return_value.plugin_name = 'luco_arm_hardware/ArmSystem'
    n.hw_label.side_effect = None
    n.hw_label.return_value = 'active'
    n.arm = dict(arm_joints=['arm'], gripper_joint='grip')
    n.controllers.return_value = {}
    n.js.read.return_value = [0., 0.]
    n.fresh_state.wait.return_value = True
    n.call.return_value = Trigger.Response(success=not fault, message=fault)
    n.verify_motors.side_effect = lambda: ArmHardware.verify_motors(n)
    n.ensure_active.side_effect = lambda **kw: ArmHardware.ensure_active(n, **kw)
    result = ArmHardware.recover(n, None, Trigger.Response())
    assert result.success == (not fault)
    assert n.call.call_args_list[0].args[0] is n.motor_check
    if not fault:
        assert n.call.call_args_list[1].args[0] is n.sync_positions
        n.set_controllers.assert_any_call(deactivate=[*ARM_CONTROLLERS, 'pan_controller'])
    n.set_hw.assert_not_called()
    if fault:
        assert fault in result.message
        n.set_controllers.assert_not_called()


def test_only_explicit_mock_skips_motor_check():
    n = Mock(enabled=True, busy=set())
    n.component.return_value.plugin_name = 'mock_components/GenericSystem'
    ArmHardware.verify_motors(n)
    n.call.assert_not_called()
    n.component.return_value.plugin_name = 'unknown'
    with pytest.raises(hardware['Fail']):
        ArmHardware.verify_motors(n)


def test_stale_controller_stop_failure_blocks_torque():
    n = Mock(enabled=True, busy=set())
    n.hw_label.return_value = 'unconfigured'
    n.controllers.return_value = {'arm_controller': 'active', 'pan_controller': 'active'}
    n.set_controllers.side_effect = hardware['Fail']('stop failed')
    n.ensure_active.side_effect = lambda **kw: ArmHardware.ensure_active(n, **kw)
    assert not ArmHardware.recover(n, None, Trigger.Response()).success
    n.set_controllers.assert_called_once_with(deactivate=['arm_controller', 'pan_controller'])
    n.set_hw.assert_not_called()


def test_active_sync_failure_blocks_controller_restart():
    n = Mock(enabled=True, busy=set())
    n.hw_label.return_value = 'active'
    n.component.return_value.plugin_name = 'luco_arm_hardware/ArmSystem'
    n.call.return_value = Trigger.Response(success=False, message='position mismatch')
    n.ensure_active.side_effect = lambda **kw: ArmHardware.ensure_active(n, **kw)
    result = ArmHardware.recover(n, None, Trigger.Response())
    assert not result.success and 'position mismatch' in result.message
    n.set_hw.assert_not_called()
    n.set_controllers.assert_called_once_with(deactivate=[*ARM_CONTROLLERS, 'pan_controller'])


def test_x_does_not_enable_deliberately_inactive_hardware():
    n = Mock(enabled=True, busy=set(), pending_reactivation=False)
    n.hw_label.return_value = 'inactive'
    n.ensure_active.side_effect = lambda **kw: ArmHardware.ensure_active(n, **kw)
    assert not ArmHardware.recover(n, None, Trigger.Response()).success
    n.set_hw.assert_not_called()


def test_overload_stops_old_controllers_before_activation():
    n = Mock(enabled=True, busy={'grasp_supply'})
    cancel = Mock()
    cancel.call_async.side_effect = lambda req: n.busy.clear()
    n.cancel_clients = {'grasp_supply': cancel}
    n.controllers.return_value = {'pan_controller': 'inactive'}
    n.hw_label.return_value = 'unconfigured'
    ArmHardware.on_overload(n, SimpleNamespace(data='2'))
    cancel.call_async.assert_called_once()
    assert [c.args[1] for c in n.set_hw.call_args_list] == ['inactive', 'active']
    assert [c.kwargs for c in n.set_controllers.call_args_list] == [
        {'deactivate': [*ARM_CONTROLLERS, 'pan_controller', JSB]},
        {'activate': [JSB, *ARM_CONTROLLERS, 'pan_controller']}]
    n.confirm_feedback.assert_called_once()
    n.overload_done.publish.assert_called_once()
    n.fold_home.assert_not_called()


def test_overload_repeat_and_stop_failure_never_restart():
    for state in ('locked', '2'):
        n = Mock(enabled=True, busy=set())
        n.hw_label.return_value = 'unconfigured'
        n.set_controllers.side_effect = hardware['Fail']('stop failed')
        ArmHardware.on_overload(n, SimpleNamespace(data=state))
        n.set_hw.assert_not_called()
        n.fold_home.assert_not_called()
        n.overload_done.publish.assert_not_called()


def gripper_node(angle):
    node = Mock()
    node.arm = {'gripper_joint': 'grip', 'gripper_open': 0.0}
    node.grip_open_tol = 0.3
    node.js.read.return_value = None if angle is None else [angle]
    handle = node.gripper.send_goal_async.return_value.result.return_value
    handle.accepted = True
    return node


@pytest.mark.parametrize('angle,sent', [(0.08, True), (0.0, True), (0.95, False), (None, False)])
def test_open_gripper_only_when_open_enough(angle, sent):
    node = gripper_node(angle)
    ArmHardware.open_gripper(node, '팔 켜기')
    if sent:
        goal = node.gripper.send_goal_async.call_args.args[0]
        assert list(goal.command.position) == [0.0] and list(goal.command.name) == ['grip']
    else:
        node.gripper.send_goal_async.assert_not_called()


def test_open_gripper_failure_does_not_raise():
    node = gripper_node(0.08)
    node.gripper.wait_for_server.return_value = False
    ArmHardware.open_gripper(node, '팔 접기')
    node.gripper.send_goal_async.assert_not_called()
    node.get_logger.return_value.warn.assert_called_once()


def test_deactivate_opens_gripper_before_stopping_controllers():
    node = Mock(busy=set())
    node.arm = {'gripper_joint': 'grip', 'gripper_open': 0.0}
    node.grip_open_tol = 0.3
    node.js.read.return_value = [0.08]
    node.hw_label.return_value = 'active'
    node.controllers.return_value = {'arm_controller': 'active', 'gripper_controller': 'active'}
    order = []
    node.fold_home.side_effect = lambda: order.append('fold')
    node.open_gripper.side_effect = lambda what: order.append('open')
    node.set_controllers.side_effect = lambda **k: order.append('stop')
    assert ArmHardware.on_deactivate(node, None) == hardware['TransitionCallbackReturn'].SUCCESS
    assert order == ['fold', 'open', 'stop']


def test_activate_opens_gripper():
    node = Mock()
    assert ArmHardware.on_activate(node, None) == hardware['TransitionCallbackReturn'].SUCCESS
    node.open_gripper.assert_called_once()
