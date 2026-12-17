"""lucoCV box_pose_node 의 상자 자세(GetBoxPose 응답)를 팔 좌표계(arm_base_link)로 바꿈."""
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time


def _quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def to_arm(tf, r, arm_frame, timeout=0.0, forward_offset=0.0):
    """GetBoxPose 응답 -> 팔 좌표계. timeout 0 이면 기다리지 않음 (TF 가 없으면 ok=False).
    forward_offset: 상자를 로봇 앞쪽(base_link -x)으로 이만큼 더 멀리 봄 [m] (arm.yaml box_forward_offset).
    반환: dict(ok, message, frame, center_base, center_arm[x,y,z], th_arm, size, box)"""
    b = r.box
    frame = r.header.frame_id
    try:
        t = tf.lookup_transform(arm_frame, frame, Time(), timeout=Duration(seconds=timeout))
    except Exception as e:  # noqa: BLE001  (tf2 예외 종류가 여러 개)
        return dict(ok=False, message=f'TF {frame} -> {arm_frame} 없음: {e}')
    rot = _quat_to_rot(t.transform.rotation)
    trans = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z])
    c_base = np.array([b.x, b.y, b.z])
    if frame == 'base_link':
        c_base = c_base + np.array([-forward_offset, 0.0, 0.0])
    heading = rot @ np.array([np.cos(b.th), np.sin(b.th), 0.0])     # 상자 yaw 도 같은 변환으로
    return dict(ok=True, message=r.message, frame=frame, center_base=c_base, center_cv=np.array([b.x, b.y, b.z]),
                center_arm=rot @ c_base + trans, th_arm=float(np.arctan2(heading[1], heading[0])),
                size=np.array([b.size.x, b.size.y, b.size.z]), box=b)


def grasp_targets(center_arm, cfg, pitch):
    """상자 중심(arm_base_link) -> TCP 목표 (상자 위, 잡는 높이) 각각 [x, y, z, pitch]. grasp_supply 와 box_target 이 같이 씀.
    잡는 높이 = 중심 + grasp_height_offset, 상자 위 = 잡는 높이 + grasp_pre_height (arm.yaml)."""
    x, y, z = center_arm[0], center_arm[1], center_arm[2] + cfg['grasp_height_offset']
    return np.array([x, y, z + cfg['grasp_pre_height'], pitch]), np.array([x, y, z, pitch])
