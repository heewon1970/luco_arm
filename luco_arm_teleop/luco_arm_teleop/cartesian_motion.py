"""수동 TCP 속도 명령을 한 주기의 관절 목표로 변환한다."""
import numpy as np


def cartesian_step(kin, current, velocity, pitch_rate, dt, max_joint_step, violation, allows):
    """기존 Velocity IK와 보상 전후 작업공간 검사를 적용한다."""
    q = kin.velocity_step(current, np.array([*velocity, pitch_rate]), dt, max_joint_step)
    if q is None:
        return None, 'joint limit, pitch reversal or invalid velocity, hold'
    if not allows(violation(current), violation(q)):
        return None, 'workspace limit, hold'
    return q, None
