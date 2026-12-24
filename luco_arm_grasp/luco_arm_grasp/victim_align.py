"""△ 자세에서 손목 컬러 영상 중심을 victim 상자 윗면 중앙에 맞춘다."""
import json
import time

import numpy as np
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import Trigger

from luco_arm_grasp.box_source import POSE_TIMEOUT, TF_TIMEOUT, _quat_to_rot
from luco_arm_grasp.mission_base import Fail


def top_point(response, tip, since):
    if not response.success:
        raise Fail(f'estimate_top 실패: {response.message}')
    try:
        data = json.loads(response.message)
        g = data['gripper']
        if data['ok'] is not True or data['camera'] != 'wrist' or g['frame'] != tip:
            raise Fail('손목 카메라 상자 추정 또는 기준 프레임 확인 실패')
        if not np.isfinite(data['stamp']) or data['stamp'] < since:
            raise Fail('세모 자세 정지 전의 영상')
        # CV의 기준 TCP는 팔 제어 TCP와 다를 수 있다. 그리퍼 원점 기준으로 복원한다.
        tcp = np.asarray(g['tcp_offset'], float)
        offset = np.array([g['dx'], g['dy'], g['dz']], float)
        if tcp.shape != (3,) or offset.shape != (3,) or not np.isfinite(tcp + offset).all():
            raise Fail('상자 위치값 이상')
        return tcp + offset
    except (KeyError, ValueError, TypeError) as exc:
        raise Fail(f'estimate_top 응답 형식 오류: {exc}') from exc


def camera_ray(info, tf):
    """영상 중앙 픽셀을 지나는 광선의 원점과 방향 (gripper_base_link)."""
    fx, fy, cx, cy = (info.k[i] for i in (0, 4, 2, 5))
    if min(fx, fy, info.width, info.height) <= 0 or not np.isfinite(info.k).all():
        raise Fail('손목 카메라 내부 파라미터 이상')
    p = tf.translation
    ray = [((info.width - 1) / 2 - cx) / fx, ((info.height - 1) / 2 - cy) / fy, 1.]
    return np.array([p.x, p.y, p.z]), _quat_to_rot(tf.rotation) @ ray


def align_target(kin, triangle, top, origin, ray, limit):
    """관절1 회전에 따른 카메라 위치·방향 변화까지 반영해 XY 목표만 반복 계산."""
    if not np.isfinite(limit) or limit <= 0:
        raise Fail('victim_max_xy 설정 오류')
    start = kin.task(triangle)
    target = start.copy()
    q = triangle
    t = kin.tip_transform(q)
    box = t[:3, :3] @ top + t[:3, 3]
    for _ in range(12):
        t = kin.tip_transform(q)
        cam = t[:3, :3] @ origin + t[:3, 3]
        direction = t[:3, :3] @ ray
        if not np.isfinite([*cam, *direction, *box]).all() or direction[2] >= -0.2 or box[2] >= cam[2]:
            raise Fail('손목 카메라 TF 또는 상자 높이 이상')
        hit = cam + direction * ((box[2] - cam[2]) / direction[2])
        delta = box[:2] - hit[:2]
        if np.linalg.norm(delta) < 0.001:
            return target
        target[:2] += delta
        if np.linalg.norm(target[:2] - start[:2]) > limit:
            raise Fail(f'XY 보정 한도 초과 ({limit * 100:.1f} cm)')
        q = nearest(kin, target, q)
    raise Fail('카메라 중심 XY 계산 수렴 실패')


def nearest(kin, target, ref):
    # pitch는 수직 양쪽에 같은 값이 있다. 1번 관절 회전을 제외한 손목 방향을 유지한다.
    def rotation(q):
        return kin.tip_transform(np.r_[0., q[1:]])[:3, :3]

    initial = rotation(ref)
    choices = [q for q in kin.ik_analytic_all(target)
               if np.max(np.abs(q - ref)) <= 0.6 and np.linalg.norm(rotation(q) - initial) < 0.01]
    if not choices:
        raise Fail('가까운 XY 보정 IK 해 없음')
    return min(choices, key=lambda q: np.linalg.norm(q - ref))


class VictimAlign:
    def __init__(self, node):
        self.node = node
        self.params = node.create_client(GetParameters, '/arm_joy_teleop/get_parameters')
        self.estimate = node.create_client(Trigger, '/box_pose_node/estimate_top')
        self.info = None
        node.create_subscription(CameraInfo, '/camera/camera/color/camera_info',
                                 self.on_info, qos_profile_sensor_data)

    def on_info(self, msg):
        self.info = msg

    def _wait_feedback(self, stage):
        n = self.node
        names = n.cfg['arm_joints'] + [n.cfg['gripper_joint']]
        start = time.monotonic()
        deadline = start + n.js.timeout
        while time.monotonic() < deadline:
            if n.js.read(names, after=start) is not None:
                return
            yield None
        raise Fail(f'victim {stage}: 새 관절 피드백 대기 시간 초과 ({n.js.timeout:g} s, '
                   f'{n.js.feedback_issue(names)})')

    def run(self):
        n = self.node
        motion = n.motion
        replan = n.cfg["victim_replan_on_disconnect"]
        tip = n.cfg['tip_link']
        if n.box_mode != 'camera' or n.source.lifecycle.names() != ['/box_pose_node']:
            raise Fail('victim 정렬에는 box_pose_node 카메라 모드가 필요합니다')
        yield 'victim_ready'
        yield from n.wait(self.estimate.service_is_ready, '/box_pose_node/estimate_top', TF_TIMEOUT)
        yield from n.wait(self.params.service_is_ready, '텔레옵 설정 서비스', TF_TIMEOUT)
        result = yield from n.wait_future(self.params.call_async(GetParameters.Request(names=['triangle_pose'])),
                                          '세모 자세 조회', TF_TIMEOUT)
        q = np.array(result.values[0].double_array_value)
        kin = motion.kin
        if q.shape != (4,) or not np.all((kin.lower <= q) & (q <= kin.upper)):
            raise Fail('텔레옵 triangle_pose 확인 실패')
        self.info = None
        yield from n.wait(lambda: self.info is not None, '손목 컬러 CameraInfo', TF_TIMEOUT)
        info = self.info
        frame = info.header.frame_id
        yield from n.wait(lambda: n.source.tf.can_transform(tip, frame, Time()), '손목 TF', TF_TIMEOUT)
        origin, ray = camera_ray(info, n.source.tf.lookup_transform(tip, frame, Time()).transform)
        if (kin.tip_transform(q)[:3, :3] @ ray)[2] >= -0.2:
            raise Fail('세모 자세에서 손목 카메라가 아래를 향하지 않음')
        yield from n.prepare_teleop(True)
        # victim 은 상자를 들지 않음. 실패/취소된 파지가 planning scene 에 남긴 상자를 지움
        yield from n.held_box.remove('남은 상자 정리 (planning scene)', expected=False)
        yield from self._wait_feedback('세모 이동 전')
        motion.loaded = False
        yield 'victim_triangle'
        yield from motion.move(q, 'victim 세모 자세', replan=replan)
        yield from motion.settle()
        since = n.get_clock().now().nanoseconds * 1e-9
        yield 'victim_estimate'
        n.source.activate()
        yield from n.wait(n.source.lifecycle.done, 'box_pose_node 활성화', n.lc_timeout)
        response = yield from n.wait_future(self.estimate.call_async(Trigger.Request()), 'estimate_top', POSE_TIMEOUT)
        n.source.deactivate()
        top = top_point(response, tip, since)
        yield from self._wait_feedback('estimate_top 후 XY 보정 전')
        if np.max(np.abs(motion.q_now() - motion.grav.to_motor(q, False))) > 0.05:
            raise Fail('세모 자세와 실제 관절각 차이가 큼')
        target = align_target(kin, q, top, origin, ray, n.cfg['victim_max_xy'])
        start = kin.task(q)
        delta = target[:2] - start[:2]
        n.get_logger().info(f'victim XY 보정 {np.round(delta * 1000, 1)} mm, '
                            f'Z {start[2]*1000:.1f} mm, pitch {np.degrees(start[3]):.1f}° 유지')
        # 모든 경유점의 TCP 높이와 pitch를 세모 자세에 고정한다.
        steps = int(np.ceil(np.linalg.norm(delta) / 0.02))
        path = []
        for i in range(1, steps + 1):
            waypoint = start.copy()
            waypoint[:2] += delta * i / steps
            q = nearest(kin, waypoint, q)
            path.append(q)
        yield 'victim_xy'
        for q in path:
            yield from motion.move(q, 'victim XY 보정', replan=replan)
        yield from motion.settle()
