"""해석적 IK 검사: 꺾인 링크, 옆 오프셋, 1.76도 돌아간 평면, 반대 부호 축이 있는 가짜 팔 URDF 로
랜덤 관절각 -> FK -> 해석적 IK -> FK 가 같은지, 원래 관절각이 해 목록에 있는지 확인."""
import numpy as np

from luco_arm_common.kinematics import ArmKinematics

URDF = """<robot name="t">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="l4"/><link name="tip"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <origin xyz="-0.03 -0.017 0.06"/><axis xyz="0 0 1"/><limit lower="-3.1" upper="3.1"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="0.001 0.026 0.056" rpy="0 0 0.0307"/><axis xyz="-0.0307 -0.9995 0"/><limit lower="0" upper="3.1"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0.23 -0.007 0"/><axis xyz="0.0307 0.9995 0"/><limit lower="0" upper="2.33"/></joint>
  <joint name="j4" type="revolute"><parent link="l3"/><child link="l4"/>
    <origin xyz="-0.18 0.003 0.034"/><axis xyz="0.0307 0.9995 0"/><limit lower="-1.55" upper="1.55"/></joint>
  <joint name="jt" type="fixed"><parent link="l4"/><child link="tip"/>
    <origin xyz="-0.09 -0.036 -0.007"/></joint>
</robot>"""


def test_analytic_matches_fk():
    k = ArmKinematics(URDF, 'base', 'tip', [-0.1, 0.03, 0.0], [-1.0, 0.0, 0.0])
    rng = np.random.default_rng(1)
    for _ in range(300):
        q = rng.uniform(k.lower, k.upper)
        target = k.task(q)
        sols = k.ik_analytic_all(target)
        assert any(np.allclose(s, q, atol=1e-6) for s in sols)
        for s in sols:
            assert np.linalg.norm(k.task(s)[:3] - target[:3]) < 1e-9
        best, ok = k.ik_analytic(target, q)
        assert ok and np.allclose(best, q, atol=1e-6)


def test_unreachable():
    k = ArmKinematics(URDF, 'base', 'tip', [-0.1, 0.03, 0.0], [-1.0, 0.0, 0.0])
    assert k.ik_analytic_all([2.0, 0.0, 0.3, 0.0]) == []


def test_nearest_solution():
    ref = [0., 0., 0., 0.]
    far = np.array([1., 1., 0., 0.])
    first = np.array([1.5, 0., 0., 0.])
    best, ok = ArmKinematics.nearest_solution([far, first, -first], ref)
    assert ok and best is first
    fallback, ok = ArmKinematics.nearest_solution([], ref)
    assert not ok and np.array_equal(fallback, ref)
