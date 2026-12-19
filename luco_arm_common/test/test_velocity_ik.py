"""DLS 속도 적분과 관절 제한을 하드웨어 없이 검사한다."""
from unittest.mock import Mock

import numpy as np

from luco_arm_common.kinematics import ArmKinematics


def model(jacobian):
    kin = ArmKinematics.__new__(ArmKinematics)
    kin.jacobian = Mock(return_value=jacobian)
    kin.task = lambda q: q
    kin.lower, kin.upper = -np.ones(4), np.ones(4)
    return kin


def test_one_dls_step():
    kin = model(np.eye(4))
    q = np.zeros(4)
    twist = np.array([0.05, -0.05, 0.08, 0.6])
    result = kin.velocity_step(q, twist, 1 / 30, 0.04)
    kin.jacobian.assert_called_once()
    weights = np.array([1, 1, 1, 0.1])
    expected = twist / (1 + (0.02 / weights) ** 2) / 30
    np.testing.assert_allclose(result, expected)


def test_singular_and_scaled_step():
    kin = model(np.diag([1, 1, 0, 0]))
    result = kin.velocity_step(np.zeros(4), [3, -1.5, 1, 1], 1 / 30, 0.04)
    np.testing.assert_allclose(result, [0.04, -0.02, 0, 0])


def test_stop_and_reject_invalid_commands():
    kin = model(np.eye(4))
    q = np.array([1., 0., 0., 0.])
    np.testing.assert_array_equal(kin.velocity_step(q, np.zeros(4), 1 / 30, 0.04), q)
    assert kin.velocity_step(q, q, 1 / 30, 0.04) is None
    assert kin.velocity_step(q, np.full(4, np.nan), 1 / 30, 0.04) is None


def test_pitch_reversal_at_vertical():
    kin = model(np.eye(4))
    kin.task = lambda q: [0, 0, 0, np.pi / 2 - abs(q[3])]
    assert kin.velocity_step(np.zeros(4), [0, 0, 0, 0.6], 1 / 30, 0.04) is None
