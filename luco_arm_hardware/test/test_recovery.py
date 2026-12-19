"""하드웨어를 연결하지 않고 복구 정책과 순서 확인."""
from pathlib import Path
import runpy
from types import SimpleNamespace
from unittest.mock import Mock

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
        node.hw_label.side_effect = ['unconfigured', 'active']
        node.controllers.return_value = {'pan_controller': 'inactive'} if pan else {}
        node.fresh_state.wait.return_value = True
        ArmHardware.ensure_active(node, recovery=True)
        node.set_hw.assert_called_once()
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
