"""URDF 의 링크 무게/무게중심으로 팔 관절에 걸리는 중력 토크를 계산 (중력 보정용).

- base_link(arm_base_link) 아래 모든 링크(팔, 그리퍼 몸체, 손가락, 손목 카메라 등)의 <inertial> 을 씀
- 팔 관절은 주어진 각도, 그 밖의 움직이는 관절(그리퍼 손가락 등)은 0 rad 로 봄
- 중력 방향은 base_link 의 -z (로봇이 평평한 바닥에 있다고 가정)
- torque(q)[i] = i 번째 팔 관절 축 방향 성분 [N*m]. + 면 중력이 그 관절을 + 방향으로 돌리려 함
"""
import xml.etree.ElementTree as ET

import numpy as np

from luco_arm_teleop.kinematics import _axis_angle_to_rot, _rpy_to_rot

G = 9.81


def _floats(el, attr, default):
    if el is None or el.get(attr) is None:
        return default
    return [float(v) for v in el.get(attr).split()]


def _origin(el):
    o = el.find('origin')
    t = np.eye(4)
    t[:3, :3] = _rpy_to_rot(*_floats(o, 'rpy', [0.0, 0.0, 0.0]))
    t[:3, 3] = _floats(o, 'xyz', [0.0, 0.0, 0.0])
    return t


class GravityModel:

    def __init__(self, urdf_xml, base_link, joint_names):
        root = ET.fromstring(urdf_xml)
        self.joint_names = list(joint_names)
        # 링크 질량 / 무게중심 (링크 프레임 기준)
        self.mass = {}
        self.com = {}
        for link in root.findall('link'):
            inertial = link.find('inertial')
            if inertial is None or inertial.find('mass') is None:
                continue
            self.mass[link.get('name')] = float(inertial.find('mass').get('value'))
            self.com[link.get('name')] = _origin(inertial)[:3, 3]
        # 부모 -> 자식 관절 목록
        self.children = {}
        for j in root.findall('joint'):
            parent = j.find('parent').get('link')
            axis = j.find('axis')
            self.children.setdefault(parent, []).append(dict(
                name=j.get('name'), type=j.get('type'), child=j.find('child').get('link'),
                origin=_origin(j),
                axis=np.array(_floats(axis, 'xyz', [1.0, 0.0, 0.0])),
            ))
        self.base_link = base_link
        missing = set(self.joint_names) - {c['name'] for cs in self.children.values() for c in cs}
        if missing:
            raise ValueError(f'gravity model: joints not in URDF: {sorted(missing)}')

    def _walk(self, q):
        """base_link 기준 모든 하위 링크의 변환과, 팔 관절의 (위치, 축, 그 아래 링크들)."""
        angles = dict(zip(self.joint_names, q))
        link_tf = {self.base_link: np.eye(4)}
        joint_info = {}   # 팔 관절 이름 -> (원점, 축 [base 기준])
        below = {}        # 팔 관절 이름 -> 그 관절 아래 링크 집합
        stack = [(self.base_link, [])]
        while stack:
            link, owners = stack.pop()
            for c in self.children.get(link, []):
                t = link_tf[link] @ c['origin']
                child_owners = owners
                if c['type'] in ('revolute', 'continuous') and c['name'] in angles:
                    joint_info[c['name']] = (t[:3, 3].copy(), t[:3, :3] @ c['axis'])
                    r = np.eye(4)
                    r[:3, :3] = _axis_angle_to_rot(c['axis'], angles[c['name']])
                    t = t @ r
                    child_owners = owners + [c['name']]
                link_tf[c['child']] = t
                for o in child_owners:
                    below.setdefault(o, set()).add(c['child'])
                stack.append((c['child'], child_owners))
        return link_tf, joint_info, below

    def torque(self, q):
        link_tf, joint_info, below = self._walk(q)
        f = np.array([0.0, 0.0, -G])
        tau = np.zeros(len(self.joint_names))
        for i, name in enumerate(self.joint_names):
            p, axis = joint_info[name]
            moment = np.zeros(3)
            for link in below.get(name, ()):
                if link not in self.mass:
                    continue
                t = link_tf[link]
                com = t[:3, :3] @ self.com[link] + t[:3, 3]
                moment += np.cross(com - p, self.mass[link] * f)
            tau[i] = float(axis @ moment)
        return tau
