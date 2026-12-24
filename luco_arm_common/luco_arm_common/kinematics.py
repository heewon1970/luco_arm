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


def _floats(el, attr, default):
    """URDF 요소의 공백 구분 숫자 속성 (없으면 default)."""
    if el is None or el.get(attr) is None:
        return default
    return [float(v) for v in el.get(attr).split()]


def _origin(el):
    """URDF 요소의 <origin> -> 4x4 변환."""
    o = el.find('origin')
    t = np.eye(4)
    t[:3, :3] = _rpy_to_rot(*_floats(o, 'rpy', [0.0, 0.0, 0.0]))
    t[:3, 3] = _floats(o, 'xyz', [0.0, 0.0, 0.0])
    return t


class ArmKinematics:

    def __init__(self, urdf_xml, base_link, tip_link, tcp_offset, approach_axis,
                 joint_names=None, joint_lower=None, joint_upper=None):
        """joint_names: 실제로 움직이는 관절(4개). 체인 위의 다른 회전 관절(예: 모터 없는 손목 roll)은
        0 rad 에 고정된 것으로 봄. None 이면 체인 위의 모든 회전 관절을 사용.
        joint_lower/upper: 관절 한계. None 이면 URDF 의 <limit> 사용 (continuous 는 -pi~pi)."""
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

        self._chain = []          # (origin 4x4, axis or None, child link name)
        self.joint_names = []
        self.frozen_joints = []   # 체인에 있지만 움직이지 않는 것으로 본 관절
        lower, upper = [], []
        for j in chain_xml:
            name, jtype = j.get('name'), j.get('type')
            child = j.find('child').get('link')
            origin = _origin(j)
            if (jtype in ('revolute', 'continuous') and joint_names is not None
                    and name not in joint_names):
                # 0 rad 에 고정 -> 회전 없음, 원점 변환만 적용
                self._chain.append((origin, None, child))
                self.frozen_joints.append(name)
            elif jtype in ('revolute', 'continuous'):
                if j.find('mimic') is not None:
                    raise ValueError(f'mimic joint in arm chain is not supported: {name}')
                axis = _floats(j.find('axis'), 'xyz', [1.0, 0.0, 0.0])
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
        if joint_names is not None and list(joint_names) != self.joint_names:
            raise ValueError(f'joint_names {list(joint_names)} must match the chain order '
                             f'{self.joint_names} (and all must be on the chain)')
        if len(self.joint_names) != 4:
            raise ValueError(f'expected 4 actuated joints, got {self.joint_names}')
        self.lower = np.array(lower if joint_lower is None else joint_lower, dtype=float)
        self.upper = np.array(upper if joint_upper is None else joint_upper, dtype=float)
        if self.lower.shape != (4,) or self.upper.shape != (4,) or np.any(self.lower >= self.upper):
            raise ValueError('joint_lower / joint_upper must be 4 values with lower < upper')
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

    def velocity_ik(self, q, twist, pitch_weight=0.1, lam=0.02):
        """TCP 속도 [m/s, m/s, m/s, rad/s]를 DLS 한 번으로 관절 속도 [rad/s]로 변환."""
        weights = np.array([1.0, 1.0, 1.0, pitch_weight])
        jw = self.jacobian(q) * weights[:, None]
        return jw.T @ np.linalg.solve(jw @ jw.T + lam ** 2 * np.eye(4), weights * twist)

    def velocity_step(self, q, twist, dt, max_joint_step):
        """한 주기 적분한 명령각. 관절 한계를 넘거나 유효하지 않은 명령이면 None."""
        if not np.all(np.isfinite(twist)) or not np.all(np.isfinite(q)):
            return None
        dq = self.velocity_ik(q, twist) * dt
        # 한 축만 잘라내면 TCP 이동 방향이 달라지므로 모든 축을 같은 비율로 줄인다.
        peak = np.max(np.abs(dq))
        if not np.isfinite(peak):
            return None
        if peak > max_joint_step:
            dq *= max_joint_step / peak
        candidate = q + dq
        if not np.all((self.lower <= candidate) & (candidate <= self.upper)):
            return None
        # pitch는 수직에서 ±π/2로 접힌다. 한 스텝에 수직을 넘어 반대로 움직이면 정지한다.
        if twist[3] and (self.task(candidate)[3] - self.task(q)[3]) * twist[3] < 0:
            return None
        return candidate

    def ik(self, target, q_init, pitch_weight=0.1, lam=0.02,
           tol_pos=1e-4, tol_pitch=1e-3, max_iter=60):
        """수치 IK. 반환: (q, 성공 여부).

        pitch_weight: 위치 오차[m]와 각도 오차[rad]의 크기를 맞추는 가중치
        (0.1이면 1 rad 오차를 10 cm 오차처럼 취급)
        """
        q = np.clip(np.array(q_init, dtype=float), self.lower, self.upper)
        for _ in range(max_iter):
            e = np.asarray(target, dtype=float) - self.task(q)
            e[3] = _wrap(e[3])
            if np.linalg.norm(e[:3]) < tol_pos and abs(e[3]) < tol_pitch:
                return q, True
            dq = self.velocity_ik(q, e, pitch_weight, lam)
            q = np.clip(q + dq, self.lower, self.upper)
        e = np.asarray(target, dtype=float) - self.task(q)
        e[3] = _wrap(e[3])
        return q, bool(np.linalg.norm(e[:3]) < tol_pos and abs(e[3]) < tol_pitch)

    # ---------------- 해석적 IK ----------------
    # 관절1 = 수직축 회전, 관절 2~4 = 서로 평행한 축 -> 관절1 이 정한 평면 안의 3관절 문제.
    # 링크 길이, 꺾임 각도, 관절 부호는 손으로 적지 않고 URDF(q = 0 자세)에서 계산함.

    def _planar(self):
        """q = 0 에서 평면 상수 계산 (처음 한 번)."""
        if getattr(self, '_pl', None) is not None:
            return self._pl
        q0 = np.zeros(4)
        pos, axes = [], []             # 움직이는 관절 4개의 위치, 축 (base 기준)
        t = np.eye(4)
        for origin, axis, _ in self._chain:
            t = t @ origin
            if axis is not None:
                pos.append(t[:3, 3].copy())
                axes.append(t[:3, :3] @ (axis / np.linalg.norm(axis)))
        z = np.array([0.0, 0.0, 1.0])
        if abs(abs(axes[0] @ z) - 1.0) > 1e-6:
            raise ValueError('analytic IK needs joint 1 to rotate about the vertical axis')
        if any(np.linalg.norm(np.cross(axes[1], a)) > 1e-6 for a in axes[2:]) or abs(axes[1] @ z) > 1e-6:
            raise ValueError('analytic IK needs horizontal, parallel axes for joints 2-4')
        n0 = np.cross(axes[1], z)
        n0 /= np.linalg.norm(n0)       # 평면의 수평 방향 (q1 = 0)
        m0 = np.cross(z, n0)           # 평면에 수직인 수평 방향
        nrm = np.cross(n0, z)          # 평면 각도는 n0 -> z 쪽이 + (이 축 기준 반시계)
        o = pos[0]                     # 관절1 축 위의 점
        t_tip = self.tip_transform(q0)
        tcp = t_tip[:3, :3] @ self._tcp + t_tip[:3, 3]
        app = t_tip[:3, :3] @ self._approach
        uv = lambda v: np.array([v @ n0, v[2]])               # 방향 벡터 -> 평면 (u, h)
        ang = lambda v: np.arctan2(*uv(v)[::-1])
        v2, v3, v4 = pos[2] - pos[1], pos[3] - pos[2], tcp - pos[3]
        self._pl = dict(
            # e: TCP 가 관절1 축에서 옆(m0)으로 비켜 있는 거리. 관절 2~4 가 돌아도 변하지 않음
            # (관절 원점은 각자 축 위 아무 점이라 옆 위치가 달라도 상관없음 -> u, h 만 씀)
            o=o[:2], n_ang=np.arctan2(n0[1], n0[0]), c1=np.sign(axes[0] @ z), e=(tcp - o) @ m0,
            p2=np.array([(pos[1] - o) @ n0, pos[1][2]]),
            c=np.array([np.sign(a @ nrm) for a in axes[1:]]),         # 관절 2~4 부호
            L=np.array([np.linalg.norm(uv(v)) for v in (v2, v3, v4)]),
            A=np.array([ang(v2), ang(v3), ang(v4)]), B=ang(app),
            al=app @ m0)               # 접근 방향 중 평면 밖(옆) 성분. 관절 2~4 가 돌아도 변하지 않음
        return self._pl

    def base_axis_xy(self):
        """관절1 회전축의 (x, y) 위치 (base_link 기준)."""
        return self._planar()['o'].copy()

    def _into_limits(self, q):
        """각 관절을 2pi 단위로 옮겨 한계 안에 넣음. 안 되면 None."""
        q = np.array(q, dtype=float)
        for i in range(4):
            k = np.ceil((self.lower[i] - q[i]) / (2 * np.pi))
            q[i] += 2 * np.pi * k
            if q[i] > self.upper[i] + 1e-9:
                return None
        return q

    def ik_analytic_all(self, target, tol_pos=1e-4, tol_pitch=1e-3):
        """해석적 IK: [x, y, z, pitch] 에 맞는 관절 한계 안의 해 전부 (최대 8개:
        관절1 정면/뒤로 넘김 x 접근 방향 2가지 x 팔꿈치 위/아래). FK 로 다시 확인한 해만 돌려줌."""
        P = self._planar()
        x, y, zt, phi = (float(v) for v in target)
        v = np.array([x, y]) - P['o']
        rho2 = v @ v - P['e'] ** 2
        if rho2 < 0:
            return []
        L2, L3, L4 = P['L']
        c2, c3, c4 = P['c']
        A2, A3, A4 = P['A']
        sols = []
        for U in (np.sqrt(rho2), -np.sqrt(rho2)):
            q1 = (np.arctan2(v[1], v[0]) - np.arctan2(P['e'], U) - P['n_ang']) / P['c1']
            # pitch = atan2(-ah, sqrt(au^2 + al^2)) (task() 와 같음) -> ah = -sin(phi), au = +-sqrt(cos^2 - al^2)
            # 평면 각도로 바깥쪽 / 안쪽을 보는 두 가지 (al = 0 이면 -phi, pi + phi)
            au2 = np.cos(phi) ** 2 - P['al'] ** 2
            if au2 < 0:
                continue
            for beta in (np.arctan2(-np.sin(phi), np.sqrt(au2)), np.arctan2(-np.sin(phi), -np.sqrt(au2))):
                S = beta - P['B']                       # = c2 q2 + c3 q3 + c4 q4
                a4 = A4 + S
                d = np.array([U, zt]) - L4 * np.array([np.cos(a4), np.sin(a4)]) - P['p2']
                D = (d @ d - L2 ** 2 - L3 ** 2) / (2 * L2 * L3)
                if abs(D) > 1 + 1e-12:
                    continue
                for delta in (np.arccos(np.clip(D, -1, 1)), -np.arccos(np.clip(D, -1, 1))):
                    a2 = np.arctan2(d[1], d[0]) - np.arctan2(L3 * np.sin(delta), L2 + L3 * np.cos(delta))
                    q2 = (a2 - A2) / c2
                    q3 = (a2 + delta - A3 - c2 * q2) / c3
                    q4 = (S - c2 * q2 - c3 * q3) / c4
                    q = self._into_limits([q1, q2, q3, q4])
                    if q is None:
                        continue
                    err = self.task(q) - np.array([x, y, zt, phi])
                    if (np.linalg.norm(err[:3]) < tol_pos and abs(_wrap(err[3])) < tol_pitch
                            and not any(np.allclose(q, s, atol=1e-6) for s in sols)):
                        sols.append(q)
        return sols

    def ik_analytic(self, target, q_ref):
        """해석적 IK 중 q_ref 에서 관절이 가장 덜 움직이는 해 (|dq| 합). 반환: (q, 성공 여부), ik() 와 같은 형식."""
        return self.nearest_solution(self.ik_analytic_all(target), q_ref)

    @staticmethod
    def nearest_solution(sols, q_ref):
        """계산된 후보 중 관절 이동량의 합이 가장 작은 해를 선택한다."""
        if not sols:
            return np.array(q_ref, dtype=float), False
        return min(sols, key=lambda q: np.abs(q - np.asarray(q_ref, dtype=float)).sum()), True
