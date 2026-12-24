"""상자 좌표 확인 도구 (팔은 움직이지 않음).

CV(box_pose_node) 에서 상자 위치를 한 번 받아 arm_base_link 로 바꾸고,
잡기 위 / 잡는 높이 TCP 목표와 해석적 IK 해를 출력 + RViz 마커(~/markers)로 보여 줌.

  ros2 run luco_arm_grasp box_target
  ros2 run luco_arm_grasp box_target --ros-args -p class_name:=01_victim_box
  (잡는 높이·접근 높이는 arm.yaml 의 grasp_height_offset / grasp_pre_height, grasp_supply 와 같은 값)
"""
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from luco_arm_common import arm_config
from luco_arm_common.joint_state_cache import JointStateCache
from luco_arm_grasp.box_source import (
    BoxError, BoxSource, DEFAULT_CLASS, DEFAULT_NODE, POSE_TIMEOUT, TF_TIMEOUT, grasp_targets,
)


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def main():
    rclpy.init()
    node = rclpy.create_node('box_target')
    p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
    class_name = p('class_name', DEFAULT_CLASS)
    cfg = arm_config.load()
    pitch = np.radians(p('pitch_deg', float(cfg['grasp_pitch_deg'])))
    restore = p('restore_state', True)       # 끝나면 box_pose_node 를 inactive 로 (카메라 처리 끔)

    st = {'urdf': None}
    js = JointStateCache(cfg)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/robot_description', lambda m: st.update(urdf=m.data), latched)
    js.subscribe(node, js.update)
    pub = node.create_publisher(MarkerArray, '~/markers', latched)
    log = node.get_logger()

    source = BoxSource(node, cfg, class_name, [DEFAULT_NODE])
    lc = source.lifecycle

    def spin_until(cond, timeout):
        t0 = time.monotonic()
        while not cond() and time.monotonic() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            lc.tick(time.monotonic())
        return cond()

    try:
        print('box_pose_node 찾는 중 ...', flush=True)
        if not spin_until(source.ready, 3.0):   # /robot_description, /joint_states, TF 도 이동안 받음
            log.error('box_pose_node 가 없음: bringup_luco 를 먼저 켜세요 (with_box:=true, 기본값)')
            rclpy.shutdown()
            return 1
        print('box_pose_node 켜는 중 (카메라 처리 시작) ...', flush=True)
        source.activate()
        if not spin_until(lc.done, 20.0):
            log.warn(f'box_pose_node 를 activate 하지 못함 ({lc.describe()}), 그래도 조회해 봄')
        print('상자 추정 중 (몇 초 걸림) ...', flush=True)
        try:
            fut = source.request() if spin_until(source.ready, 5.0) else None
            if fut is not None:
                spin_until(fut.done, POSE_TIMEOUT)
        finally:
            if restore:
                source.deactivate()
                spin_until(lc.done, 10.0)
        r = source.result(fut) if fut is not None and fut.done() else None
        source.validate(r, diagnostic=True)
        spin_until(lambda: source.tf_ready(r) and st['urdf'] is not None, TF_TIMEOUT)
        res = source.transform(r)
    except BoxError as exc:
        log.error(str(exc))
        rclpy.shutdown()
        return 1

    c = res['center_arm']
    print(f"\n상자 ({class_name}) {res['message']}")
    if not res['box'].ok:
        log.warn(f"상자 추정이 불확실함: {res['box'].reason}")
    cv = res['center_cv']
    print(f"  CV 원래 값   : x {cv[0]*100:7.2f}  y {cv[1]*100:7.2f}  z {cv[2]*100:6.2f} cm ({res['frame']}), "
          + (f"보정 앞쪽 +{cfg['box_forward_offset']*100:.1f} cm" if cfg['box_forward_offset'] else '보정 없음'))
    print(f"  {res['frame']:>13s}: x {res['center_base'][0]*100:7.2f}  y {res['center_base'][1]*100:7.2f}  "
          f"z {res['center_base'][2]*100:6.2f} cm, th {np.degrees(res['box'].th):6.1f}°, ok={res['box'].ok}")
    print(f"  {cfg['base_link']:>13s}: x {c[0]*100:7.2f}  y {c[1]*100:7.2f}  z {c[2]*100:6.2f} cm, "
          f"th {np.degrees(res['th_arm']):6.1f}°, 크기 {np.round(res['size']*100, 1).tolist()} cm")

    pre, down = grasp_targets(c, cfg, pitch)
    targets = {'상자 위': pre, '잡는 높이': down}
    if st['urdf'] is None:
        log.warn('/robot_description 없음 -> IK 생략 (bringup 이나 robot_state_publisher 가 떠 있어야 함)')
    else:
        k = arm_config.kinematics(cfg, st['urdf'])
        q_now = js.read(cfg['arm_joints'])
        if q_now is None:
            log.warn('/joint_states 관절값 누락, 만료 또는 비정상 → 가까운 해 선택 생략')
        o = k.base_axis_xy()
        # 4축 팔은 그리퍼를 수직축으로 못 돌림 -> 손가락 방향 = 관절1 축에서 상자를 보는 방향.
        # 정사각 상자는 90도마다 같으니 상자 면과 어긋난 각도를 [-45, 45) 로
        approach_yaw = np.arctan2(c[1] - o[1], c[0] - o[0])
        mis = _wrap(4 * (res['th_arm'] - approach_yaw)) / 4
        print(f"  그리퍼 방향과 상자 면의 어긋남: {np.degrees(mis):+.1f}° "
              f"(관절1 축에서 수평 거리 {np.hypot(c[0]-o[0], c[1]-o[1])*100:.1f} cm)")
        for name, tgt in targets.items():
            sols = k.ik_analytic_all(tgt)
            result = f'해 {len(sols)}개' if sols else '닿지 않음 (해 없음)'
            if sols and q_now is not None:
                q, _ = k.nearest_solution(sols, q_now)
                result += f', 가까운 해 {np.round(q, 3).tolist()} rad'
            print(f"  {name}: TCP [{tgt[0]*100:.1f}, {tgt[1]*100:.1f}, {tgt[2]*100:.1f}] cm, "
                  f"pitch {np.degrees(tgt[3]):.0f}° -> {result}")

    ma = MarkerArray()
    for i, (pos, col, scale, ns) in enumerate([(c, (0.9, 0.6, 0.0), res['size'], 'box')]
                                              + [(t[:3], (0.0, 0.45, 0.7), (0.02,) * 3, n) for n, t in targets.items()]):
        m = Marker()
        m.header.frame_id, m.header.stamp = cfg['base_link'], node.get_clock().now().to_msg()
        m.ns, m.id = 'box_target', i
        m.type = Marker.CUBE if ns == 'box' else Marker.SPHERE
        m.pose.position = Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2]))
        if ns == 'box':
            m.pose.orientation.z, m.pose.orientation.w = np.sin(res['th_arm'] / 2), np.cos(res['th_arm'] / 2)
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
        m.color.r, m.color.g, m.color.b, m.color.a = (*col, 0.6)
        ma.markers.append(m)
    pub.publish(ma)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.shutdown()
    return 0
