"""중복 요청이 조작 타이머를 다시 만들거나 중립 검사를 초기화하지 않는지 확인."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState

from luco_arm_teleop.joy_teleop import JoyTeleop


@pytest.mark.parametrize('state,action,label', [
    (State.PRIMARY_STATE_ACTIVE, Transition.TRANSITION_ACTIVATE, ''),
    (State.PRIMARY_STATE_ACTIVE, 0, 'activate'),
    (State.PRIMARY_STATE_INACTIVE, Transition.TRANSITION_DEACTIVATE, ''),
    (State.PRIMARY_STATE_INACTIVE, 0, 'deactivate'),
])
def test_duplicate(state, action, label):
    node = Mock()
    node._state_machine = SimpleNamespace(current_state=(state, 'test'))
    request = ChangeState.Request(transition=Transition(id=action, label=label))
    assert JoyTeleop._guard_change_state(node, request, ChangeState.Response()).success
    node._change_state.assert_not_called()
