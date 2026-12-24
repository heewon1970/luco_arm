"""쥔 상자를 MoveIt planning scene 에 붙이고 뗀다 (운반 중 경로 계획이 상자 충돌을 검사하게).

상자는 tip_link(gripper_base_link)에 붙인다. 위치는 닫은 뒤 측정 관절각의 TCP 에서
grasp_height_offset 만큼 아래(상자 중심), 방향은 수평으로 놓인 상자를 그리퍼 방향으로 돌린 것.
padding 은 0 (URDF 라이다 충돌 박스에 이미 1~2 cm 여유가 있음, 2026-12-23 결정).
"""
import xml.etree.ElementTree as ET

import numpy as np
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

from luco_arm_grasp.mission_base import Fail

BOX_ID = 'held_box'
SERVICE_TIMEOUT = 5.0


def gripper_links(urdf, tip_link):
    """tip_link 과 그 아래 모든 링크 (손가락이 상자에 닿는 것은 충돌로 보지 않음)."""
    children = {}
    for j in ET.fromstring(urdf).findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j.find('child').get('link'))
    links, todo = [], [tip_link]
    while todo:
        link = todo.pop()
        links.append(link)
        todo.extend(children.get(link, []))
    return links


def box_in_tip(kin, q, height_offset):
    """측정 관절각 q 에서 상자 중심의 tip_link 기준 위치와 회전 (3x3)."""
    t = kin.tip_transform(q)
    r = t[:3, :3]
    center = kin.tcp_position(q) - np.array([0.0, 0.0, height_offset])
    # 상자는 바닥에 수평으로 놓여 있으므로 yaw 만 그리퍼를 따른다. 수직 성분이 가장 작은 tip 축의 방향을 씀.
    # 정육면체라 어느 축을 골라도 (90도 대칭) 같은 모양.
    axis = r[:, int(np.argmin(np.abs(r[2, :])))]
    yaw = np.arctan2(axis[1], axis[0])
    c, s = np.cos(yaw), np.sin(yaw)
    world = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return r.T @ (center - t[:3, 3]), r.T @ world


def _quaternion(m):
    """회전 행렬 -> (x, y, z, w). 대각 성분이 가장 큰 쪽으로 나눠서 180도 근처에서도 부호가 맞음 (Shepperd)."""
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > max(m[0, 0], m[1, 1], m[2, 2]):
        s = 2 * np.sqrt(1.0 + t)
        q = ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4)
    elif m[0, 0] >= m[1, 1] and m[0, 0] >= m[2, 2]:
        s = 2 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = (s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s)
    elif m[1, 1] >= m[2, 2]:
        s = 2 * np.sqrt(1.0 - m[0, 0] + m[1, 1] - m[2, 2])
        q = ((m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s)
    else:
        s = 2 * np.sqrt(1.0 - m[0, 0] - m[1, 1] + m[2, 2])
        q = ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4, (m[1, 0] - m[0, 1]) / s)
    q = np.array(q)
    return tuple(q / np.linalg.norm(q))


class HeldBox:
    def __init__(self, mission):
        self.mission = mission
        self.cfg = mission.cfg
        self.enabled = mission.param('attach_box', bool(self.cfg['attach_box']))
        self.client = mission.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.attached = False

    def attach(self, q, urdf):
        """닫기와 파지 확인이 끝난 뒤 호출. 실패하면 미션을 멈춘다 (상자 없는 계획으로 운반하지 않음)."""
        if not self.enabled:
            return
        motion = self.mission.motion
        tip = self.cfg['tip_link']
        position, rotation = box_in_tip(motion.kin, q, self.cfg['grasp_height_offset'])
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = (float(v) for v in _quaternion(rotation))
        obj = AttachedCollisionObject()
        obj.link_name = tip
        obj.touch_links = gripper_links(urdf, tip)
        obj.object.id = BOX_ID
        obj.object.header.frame_id = tip
        obj.object.operation = CollisionObject.ADD
        size = float(self.cfg['box_size'])
        obj.object.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[size] * 3)]
        obj.object.primitive_poses = [pose]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [obj]
        yield from self._apply(scene, '상자 부착 (planning scene)')
        self.attached = True
        p = np.round(position * 1000).astype(int).tolist()
        self.mission.get_logger().info(f'planning scene: 상자 {size * 100:g} cm 부착 ({tip} 기준 {p} mm)')

    def remove(self, what, *, expected=True):
        """붙은 상자와 (떼면서 world 에 남는) 같은 id 의 물체를 함께 지운다.

        MoveIt 거부(지울 상자 없음)는 미션을 멈추지 않는다: expected=True(놓은 뒤, 상자가 있어야 함)면 경고,
        False(시작 전 정리)면 정보 로그. 연결 실패나 응답 없음은 항상 실패.
        """
        if not self.enabled:
            return
        detach = AttachedCollisionObject()
        detach.link_name = self.cfg['tip_link']
        detach.object.id = BOX_ID
        detach.object.operation = CollisionObject.REMOVE
        world = CollisionObject(id=BOX_ID, operation=CollisionObject.REMOVE)
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [detach]
        scene.world.collision_objects = [world]
        # 연결 실패를 넘기면 시작 정리 뒤 상자를 집고 나서 부착 단계에서 멈추게 됨 -> _apply 가 실패 처리
        if not (yield from self._apply(scene, what, allow_reject=True)):
            if expected:
                # 놓은 뒤: 파지 중 move_group 재시작 등으로 이미 없어진 경우. 상자는 이미 놓았으므로 계속 진행
                self.mission.get_logger().warn(f'{what}: MoveIt 이 거부함 (붙은 상자 없음), 계속 진행')
            else:
                self.mission.get_logger().info(f'{what}: 지울 상자 없음 (MoveIt 거부)')
        self.attached = False

    def _apply(self, scene, what, *, allow_reject=False):
        yield from self.mission.wait(self.client.service_is_ready, '/apply_planning_scene 연결', SERVICE_TIMEOUT)
        req = ApplyPlanningScene.Request(scene=scene)
        res = yield from self.mission.wait_future(self.client.call_async(req), what, SERVICE_TIMEOUT)
        if not res.success and not allow_reject:
            raise Fail(f'{what}: MoveIt 이 거부함')
        return res.success
