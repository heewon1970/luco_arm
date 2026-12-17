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


def gravity_offset(cfg, grav, q):
    """중력으로 처지는 양 [rad] (관절별). 모터에는 원하는 각도에서 이만큼 빼서(= 더 올려서) 보냄. grav 가 없거나 gain 0 이면 0."""
    if grav is None or cfg['gravity_comp_gain'] <= 0.0:
        return np.zeros(len(q))
    d = cfg['gravity_comp_gain'] * np.asarray(cfg['gravity_comp_scale'], dtype=float) * grav.torque(q)
    return np.clip(d, -cfg['gravity_comp_max'], cfg['gravity_comp_max'])


def presets(cfg):
    """이름 -> 관절각 4개."""
    flat = cfg['preset_poses']
    if len(flat) != 4 * len(cfg['preset_names']):
        raise ValueError('preset_poses must have 4 values per preset_names entry')
    return {n: np.array(flat[4 * i:4 * i + 4], dtype=float) for i, n in enumerate(cfg['preset_names'])}
