"""팔 공통 설정(config/arm.yaml) 읽기. 텔레옵과 자동 파지가 같이 써서 값이 어긋나지 않게 함."""
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from luco_arm_common.kinematics import ArmKinematics
from luco_arm_common.workspace import Workspace


def load():
    with open(get_package_share_directory('luco_arm_common') + '/config/arm.yaml') as f:
        return yaml.safe_load(f)


def kinematics(cfg, urdf):
    # 관절 한계는 URDF 의 <limit> (MoveIt 과 같은 값). arm.yaml 에 따로 두지 않음
    return ArmKinematics(urdf, cfg['base_link'], cfg['tip_link'], cfg['tcp_offset'], cfg['approach_axis'],
                         cfg['arm_joints'])


def workspace(cfg):
    return Workspace(cfg['workspace_min'], cfg['workspace_max'], cfg['keep_out_boxes'])


class GravityCompensation:
    """실측 pitch 처짐으로 URDF 토크의 크기를 보정. yaw는 중력 방향을 바꾸지 않는다."""

    def __init__(self, cfg, model):
        self.enabled = cfg['gravity_comp_enabled'] and model is not None
        if model is None:
            return  # 텔레옵 모델 초기화 실패 시 기존 무보상 동작 유지
        self.model = model
        self.scale = np.asarray(cfg['gravity_comp_scale'])
        self.limit = cfg['gravity_comp_max']
        poses = presets(cfg)
        names = ('home', 'grasp', 'place_lidar')
        self.anchors = np.array([poses[n][1:] for n in names])
        self.gains = np.zeros((3, 2))
        for i, name in enumerate(names[1:], 1):
            torque = self.scale * model.torque(poses[name])
            pitch = torque[1] - torque[2] - torque[3]
            if not np.isfinite(pitch) or pitch <= 1e-6:
                raise ValueError(f'invalid gravity calibration: {name}')
            self.gains[i] = np.deg2rad(cfg['gravity_tilt_deg'][name]) / pitch

    def offset(self, q, loaded):
        if not self.enabled:
            return np.zeros(4)
        # 관절 공간 거리의 역제곱으로 보간. 접힌 자세는 회전 중에도 항상 0.
        d2 = np.sum((self.anchors - q[1:]) ** 2, axis=1)
        if d2.min() < 1e-12:
            gain = self.gains[d2.argmin(), int(loaded)]
        else:
            weights = 1.0 / d2
            gain = weights @ self.gains[:, int(loaded)] / weights.sum()
        return np.clip(gain * self.scale * self.model.torque(q), -self.limit, self.limit)

    def to_motor(self, q, loaded):
        """보상 후 모터 명령각. 관절 한계 처리는 호출자가 결정한다."""
        return q - self.offset(q, loaded)

    def from_motor(self, q_sent, loaded):
        """모터 명령각에서 보상 전 각도를 기존과 같이 세 번 반복해 추정한다."""
        q = q_sent.copy()
        for _ in range(3):
            q = q_sent + self.offset(q, loaded)
        return q


def presets(cfg):
    """이름 -> 관절각 4개."""
    flat = cfg['preset_poses']
    if len(flat) != 4 * len(cfg['preset_names']):
        raise ValueError('preset_poses must have 4 values per preset_names entry')
    return {n: np.array(flat[4 * i:4 * i + 4], dtype=float) for i, n in enumerate(cfg['preset_names'])}
