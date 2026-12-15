"""작업 공간 제한 (MoveIt 없이 쓰는 간단한 충돌 방지). 텔레옵과 플래너가 같이 씀.

- 허용 박스: TCP(손가락 사이 지점)가 이 박스 밖으로 나가면 안 됨 (바닥, 최대 범위)
- 금지 박스(keep-out): 팔의 검사 지점(팔꿈치, 손목, 그리퍼 몸체, TCP)이 들어가면 안 됨
  (로봇 본체, 라이다, 카메라 마스트)

모든 좌표는 arm_base_link 기준 [m]. 박스는 [x_min, x_max, y_min, y_max, z_min, z_max].

이미 금지 영역 안에 있는 자세(예: 전원을 켰을 때 접힌 자세가 라이다 박스에 살짝 걸림)에서
꼼짝 못 하는 일이 없도록, "침범 정도가 지금보다 커지지 않는 이동"은 허용한다.
"""
import numpy as np


def _parse_boxes(flat):
    flat = [float(v) for v in flat]
    if len(flat) % 6 != 0:
        raise ValueError(f'keep_out_boxes length must be a multiple of 6, got {len(flat)}')
    boxes = np.array(flat, dtype=float).reshape(-1, 6)
    for b in boxes:
        if b[0] >= b[1] or b[2] >= b[3] or b[4] >= b[5]:
            raise ValueError(f'invalid box (min >= max): {b.tolist()}')
    return boxes


class Workspace:

    def __init__(self, bounds_min, bounds_max, keep_out_boxes):
        self.lo = np.asarray(bounds_min, dtype=float)
        self.hi = np.asarray(bounds_max, dtype=float)
        if self.lo.shape != (3,) or self.hi.shape != (3,) or np.any(self.lo >= self.hi):
            raise ValueError('workspace_min / workspace_max must be 3 values with min < max')
        self.boxes = _parse_boxes(keep_out_boxes)

    def violation(self, tcp, check_points):
        """침범 정도 [m] (0 = 안전). 허용 박스 밖으로 나간 거리 + 금지 박스 안으로 들어간 깊이."""
        tcp = np.asarray(tcp, dtype=float)
        v = float(np.sum(np.maximum(self.lo - tcp, 0.0) + np.maximum(tcp - self.hi, 0.0)))
        for p in list(check_points) + [tcp]:
            for b in self.boxes:
                inside = (b[0] < p[0] < b[1]) and (b[2] < p[1] < b[3]) and (b[4] < p[2] < b[5])
                if inside:
                    # 가장 가까운 면까지의 거리 = 빠져나가는 데 필요한 최소 거리
                    v += min(p[0] - b[0], b[1] - p[0], p[1] - b[2],
                             b[3] - p[1], p[2] - b[4], b[5] - p[2])
        return v

    def allows(self, current_violation, new_violation, eps=1e-6):
        """새 자세를 허용할지. 안전하면 허용, 이미 침범 중이면 더 깊어지지 않을 때만 허용."""
        return new_violation <= eps or new_violation <= current_violation + eps
