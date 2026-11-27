"""URDF에서 읽은 팔 체인으로 FK / 수치 IK (감쇠 최소제곱법, DLS).

작업 변수 4개 = 끝점(TCP) 위치 x, y, z  +  접근 각도 pitch
  - 위치/방향은 base_link(기본: arm_base_link) 기준
  - 접근 방향 = tip 링크(gripper_base_link)의 approach_axis (기본 -x, 손가락이 뻗은 방향)
  - pitch = 접근 방향이 수평에서 아래로 기운 각도 [rad] (0 = 수평, +pi/2 = 바로 아래)
관절 4개(yaw + pitch 3개)와 작업 변수 4개가 같아서 야코비안이 4x4 정사각 행렬이 됨.
"""
import xml.etree.ElementTree as ET

import numpy as np


def _rpy_to_rot(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _axis_angle_to_rot(axis, angle):
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * kx + (1 - np.cos(angle)) * kx @ kx


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class ArmKinematics:

    def __init__(self, urdf_xml, base_link, tip_link, tcp_offset, approach_axis):
        # URDF는 파이썬 기본 XML 파서로 직접 읽음 (urdf_parser_py 설치가 필요 없게)
        root = ET.fromstring(urdf_xml)
        by_child = {}
        for j in root.findall('joint'):
            by_child[j.find('child').get('link')] = j
        # tip 에서 base 까지 부모 방향으로 거슬러 올라간 뒤 뒤집기
        chain_xml = []
        link = tip_link
        while link != base_link:
            if link not in by_child:
                raise ValueError(f'no chain from {base_link} to {tip_link}')
            j = by_child[link]
            chain_xml.append(j)
            link = j.find('parent').get('link')
        chain_xml.reverse()

        def floats(el, attr, default):
            if el is None or el.get(attr) is None:
                return default
            return [float(v) for v in el.get(attr).split()]

        self._chain = []          # (origin 4x4, axis or None, child link name)
        self.joint_names = []
        lower, upper = [], []
        for j in chain_xml:
            name, jtype = j.get('name'), j.get('type')
            child = j.find('child').get('link')
            o = j.find('origin')
            origin = np.eye(4)
            origin[:3, :3] = _rpy_to_rot(*floats(o, 'rpy', [0.0, 0.0, 0.0]))
            origin[:3, 3] = floats(o, 'xyz', [0.0, 0.0, 0.0])
            if jtype in ('revolute', 'continuous'):
                if j.find('mimic') is not None:
                    raise ValueError(f'mimic joint in arm chain is not supported: {name}')
                axis = floats(j.find('axis'), 'xyz', [1.0, 0.0, 0.0])
                self._chain.append((origin, np.asarray(axis, dtype=float), child))
                self.joint_names.append(name)
                lim = j.find('limit')
                if jtype == 'revolute' and lim is not None:
                    lower.append(float(lim.get('lower', -np.pi)))
                    upper.append(float(lim.get('upper', np.pi)))
                else:
                    lower.append(-np.pi)
                    upper.append(np.pi)
            elif jtype == 'fixed':
                self._chain.append((origin, None, child))
            else:
                raise ValueError(f'unsupported joint type in arm chain: {name} ({jtype})')
        if len(self.joint_names) != 4:
            raise ValueError(f'expected 4 actuated joints, got {self.joint_names}')
        self.lower = np.array(lower)
        self.upper = np.array(upper)
        self._tcp = np.asarray(tcp_offset, dtype=float)
        self._approach = np.asarray(approach_axis, dtype=float)
        self._approach = self._approach / np.linalg.norm(self._approach)

    def tip_transform(self, q, frames=None):
        """base -> tip 변환. frames(dict)를 주면 체인 중간 링크들의 위치도 채워 줌."""
        t = np.eye(4)
        i = 0
        for origin, axis, child in self._chain:
            t = t @ origin
            if axis is not None:
                r = np.eye(4)
                r[:3, :3] = _axis_angle_to_rot(axis, q[i])
                t = t @ r
                i += 1
            if frames is not None:
                frames[child] = t[:3, 3].copy()
        return t

    def link_positions(self, q, links):
        """체인 위 링크들의 원점 위치 (base 기준) 리스트."""
        frames = {}
        self.tip_transform(q, frames)
        missing = [n for n in links if n not in frames]
        if missing:
            raise ValueError(f'links not in arm chain: {missing}')
        return [frames[n] for n in links]

    def tcp_position(self, q):
        t = self.tip_transform(q)
        return t[:3, :3] @ self._tcp + t[:3, 3]

    def task(self, q):
        """관절각 4개 -> [x, y, z, pitch]."""
        t = self.tip_transform(q)
        p = t[:3, :3] @ self._tcp + t[:3, 3]
        a = t[:3, :3] @ self._approach
        pitch = np.arctan2(-a[2], np.hypot(a[0], a[1]))
        return np.array([p[0], p[1], p[2], pitch])

    def jacobian(self, q, eps=1e-6):
        f0 = self.task(q)
        jac = np.zeros((4, 4))
        for i in range(4):
            dq = np.array(q, dtype=float)
            dq[i] += eps
            d = self.task(dq) - f0
            d[3] = _wrap(d[3])
            jac[:, i] = d / eps
        return jac

    def ik(self, target, q_init, pitch_weight=0.1, lam=0.02,
           tol_pos=1e-4, tol_pitch=1e-3, max_iter=60):
        """수치 IK. 반환: (q, 성공 여부).

        pitch_weight: 위치 오차[m]와 각도 오차[rad]의 크기를 맞추는 가중치
        (0.1이면 1 rad 오차를 10 cm 오차처럼 취급)
        """
        q = np.clip(np.array(q_init, dtype=float), self.lower, self.upper)
        w = np.array([1.0, 1.0, 1.0, pitch_weight])
        for _ in range(max_iter):
            e = np.asarray(target, dtype=float) - self.task(q)
            e[3] = _wrap(e[3])
            if np.linalg.norm(e[:3]) < tol_pos and abs(e[3]) < tol_pitch:
                return q, True
            jw = self.jacobian(q) * w[:, None]
            ew = e * w
            dq = jw.T @ np.linalg.solve(jw @ jw.T + lam ** 2 * np.eye(4), ew)
            q = np.clip(q + dq, self.lower, self.upper)
        e = np.asarray(target, dtype=float) - self.task(q)
        e[3] = _wrap(e[3])
        return q, bool(np.linalg.norm(e[:3]) < tol_pos and abs(e[3]) < tol_pitch)
