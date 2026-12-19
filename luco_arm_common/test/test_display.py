"""실물 또는 ROS 노드 실행 없이 표시용 URDF를 검사한다."""
from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from luco_arm_common import arm_config


def test_display_tcp():
    launch = Path(__file__).resolve().parents[1] / 'launch/display.launch.py'
    display_urdf = runpy.run_path(str(launch))['display_urdf']
    share = Path(get_package_share_directory('luco_description'))
    model = share / 'urdf/luco_description.urdf.xacro'
    cfg = arm_config.load()
    off = ET.fromstring(display_urdf(model, False))
    on = ET.fromstring(display_urdf(model, True))
    assert off.find("link[@name='tcp_link']") is None
    tcp = on.find("link[@name='tcp_link']")
    assert tcp.find('visual/geometry/sphere') is not None
    assert tcp.find('collision') is None
    joint = on.find("joint[@name='tcp_fixed_joint']")
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == cfg['tip_link']
    assert joint.find('child').get('link') == 'tcp_link'
    assert list(map(float, joint.find('origin').get('xyz').split())) == cfg['tcp_offset']


def test_luco_vertical_grasp_and_presets():
    import numpy as np
    import xacro

    share = Path(get_package_share_directory('luco_description'))
    urdf = xacro.process_file(str(share / 'urdf/luco_description.urdf.xacro')).toxml()
    cfg = arm_config.load()
    kin = arm_config.kinematics(cfg, urdf)
    # CAD 관절축이 바뀌어 기존 approach_axis로 수직 파지가 불가능했던 회귀 사례.
    target = np.array([-0.32, 0.0, 0.05, np.pi / 2])
    solutions = kin.ik_analytic_all(target)
    assert solutions and np.allclose(kin.task(solutions[0]), target, atol=1e-4)
    for pose in arm_config.presets(cfg).values():
        q = np.nan_to_num(pose)
        assert np.all((kin.lower <= q) & (q <= kin.upper))
        assert np.isfinite(kin.task(q)).all()
