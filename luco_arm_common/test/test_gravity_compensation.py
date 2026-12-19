"""실측 기울기 보정 회귀 검사. 실제 모터 및 ROS 노드 불필요."""
from pathlib import Path

import numpy as np
import yaml

from luco_arm_common.arm_config import GravityCompensation, presets


class Model:
    def torque(self, q):
        return np.array([0., 2., -1., -1.])


def test_pitch_and_home():
    cfg = yaml.safe_load((Path(__file__).parents[1] / 'config/arm.yaml').read_text())
    cfg['gravity_comp_enabled'] = True
    poses = presets(cfg)
    model = GravityCompensation(cfg, Model())
    for loaded in [False, True]:
        folded = poses['home'].copy()
        folded[0] = -3.098
        assert not model.offset(folded, loaded).any()
        for name in ['grasp', 'place_lidar']:
            q = poses[name]
            delta = model.offset(q, loaded)
            assert delta[0] == 0
            expected = cfg['gravity_tilt_deg'][name][int(loaded)]
            assert np.isclose(np.degrees(delta @ [0, 1, -1, -1]), expected)
            assert np.allclose(model.offset(q + 1e-6, loaded), delta, atol=1e-7)
    cfg['gravity_comp_enabled'] = False
    assert not GravityCompensation(cfg, Model()).offset(poses['grasp'], True).any()
