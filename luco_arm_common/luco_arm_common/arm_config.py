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


def presets(cfg):
    """이름 -> 관절각 4개."""
    flat = cfg['preset_poses']
    if len(flat) != 4 * len(cfg['preset_names']):
        raise ValueError('preset_poses must have 4 values per preset_names entry')
    return {n: np.array(flat[4 * i:4 * i + 4], dtype=float) for i, n in enumerate(cfg['preset_names'])}
