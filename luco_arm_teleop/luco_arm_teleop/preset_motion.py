"""프리셋 경로 검사와 관절 공간 보간. ROS 상태는 호출자가 관리한다."""
import numpy as np


def plan_preset(name, pose, start, kin, via_rotate_min, via_pose, violation, allows, log):
    """NaN 관절은 유지하고, 회전량이 크면 경유지를 포함한 전체 경로를 검사한다."""
    pose = np.where(np.isnan(pose), start, pose)
    lo, hi = kin.lower, kin.upper
    if np.any(pose < lo) or np.any(pose > hi):
        log.error(f'{name} {pose.tolist()} is outside joint limits {lo} ~ {hi}')
        return None
    legs = [pose]
    if 0.0 < via_rotate_min < abs(pose[0] - start[0]) and not np.allclose(pose, via_pose):
        legs = [via_pose, pose]
    prev = violation(start)
    for leg in legs:
        n = max(2, int(np.ceil(np.max(np.abs(leg - start)) / 0.02)))
        for s in np.linspace(0.0, 1.0, n + 1)[1:]:
            v = violation(start + (leg - start) * s)
            if not allows(prev, v):
                log.warn(f'{name}: path goes into a keep-out area, move the arm away first')
                return None
            prev = v
        start = leg
    via = f' (via {np.round(via_pose, 2).tolist()})' if len(legs) > 1 else ''
    log.info(f'{name}: moving to {np.round(pose, 2).tolist()} rad{via}')
    return name, legs[0], legs[1:]


def preset_step(goto, current, speed, dt):
    """한 주기의 목표 관절각과 남은 경로를 반환한다."""
    name, pose, rest = goto
    step = pose - current
    m = float(np.max(np.abs(step)))
    s = speed * dt
    if m > s:
        return current + step * (s / m), goto
    return pose.copy(), (name, rest[0], rest[1:]) if rest else None
