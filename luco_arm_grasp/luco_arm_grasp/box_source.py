"""lucoCV box_pose_node 의 상자 자세(GetBoxPose 응답)를 팔 좌표계(arm_base_link)로 바꿈."""
import numpy as np
from luco_interfaces.srv import GetBoxPose
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from luco_arm_common.lifecycle_group import LifecycleGroup


DEFAULT_CLASS = '00_supply_box'
DEFAULT_NODE = 'box_pose_node'
POSE_TIMEOUT = 30.0
TF_TIMEOUT = 5.0


class BoxError(Exception):
    """CV 응답 또는 좌표 변환 실패."""


class BoxSource:
    """상자 조회 창구. 대기 중 executor 진행은 CLI와 미션이 각자 담당한다."""

    def __init__(self, node, cfg, class_name, nodes):
        self.cfg = cfg
        self.class_name = class_name
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.lifecycle = LifecycleGroup(node, nodes)
        self.client = node.create_client(GetBoxPose, f'/{nodes[0]}/get_pose') if nodes else None

    def activate(self):
        self.lifecycle.set_target('active')

    def deactivate(self):
        self.lifecycle.set_target('inactive')

    def ready(self):
        try:
            return self.client is not None and self.client.service_is_ready()
        except Exception as exc:
            raise BoxError(f'상자 인식 서비스 통신 실패 (준비 확인): {exc}') from exc

    def request(self):
        """현재 프레임으로 한 번만 추정한다. 재시도나 재검사는 하지 않는다."""
        req = GetBoxPose.Request(class_name=self.class_name, refresh=True)
        try:
            return self.client.call_async(req)
        except Exception as exc:
            raise BoxError(f'상자 인식 서비스 통신 실패 (요청): {exc}') from exc

    @staticmethod
    def result(future):
        try:
            return future.result()
        except Exception as exc:
            raise BoxError(f'상자 인식 서비스 통신 실패 (응답): {exc}') from exc

    @staticmethod
    def validate(response, *, diagnostic=False):
        if response is None:
            raise BoxError('box_pose_node 응답 없음')
        if not response.success:
            prefix = 'box_pose 실패' if diagnostic else '상자 못 찾음'
            raise BoxError(f'{prefix}: {response.message}')
        if not diagnostic and not response.box.ok:
            raise BoxError(f'상자 추정이 불확실함: {response.box.reason}')

    @staticmethod
    def fixed(center):
        response = GetBoxPose.Response()
        response.header.frame_id = 'base_link'
        response.box.x, response.box.y, response.box.z = map(float, center)
        response.message = 'fixed_box'
        return response

    def tf_ready(self, response):
        return self.tf.can_transform(self.cfg['base_link'], response.header.frame_id, Time())

    def transform(self, response):
        out = to_arm(self.tf, response, self.cfg['base_link'],
                     forward_offset=self.cfg['box_forward_offset'])
        if not out['ok']:
            raise BoxError(out['message'])
        return out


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
