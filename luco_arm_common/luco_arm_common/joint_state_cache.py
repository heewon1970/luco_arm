"""Per-joint local receipt times, including partial JointState messages."""
from collections import deque
import math
import threading
import time
import xml.etree.ElementTree as ET


class JointStateCache:
    def __init__(self, config, *, track_arm=False):
        self.timeout = config['joint_state_timeout']
        self._brief = config.get('settle_max_gap', 0.0)   # read(brief=True): 이보다 짧은 읽기 실패는 무시 (없으면 허용 안 함)
        self._history = {}
        if track_arm:
            self._duration = config['settle_duration']
            self._gap = config['settle_max_gap']
            self._tolerance = config['settle_tolerance']
            limit = config['settle_timeout']
            if not (0 < self._gap < self._duration < limit < math.inf and
                    self._gap <= self.timeout and 0 < self._tolerance < math.inf):
                raise ValueError('팔 정지 확인 시간 또는 허용 각도 설정 오류')
            self._history = {name: deque() for name in config['arm_joints']}
        self._names = list(config['arm_joints']) + [config['gripper_joint']]
        self.interruptions = 0
        self._invalid = None
        self._samples = {}
        self._lock = threading.Lock()

    def subscribe(self, node, callback, *, callback_group=None):
        """실물은 드라이버 전용 피드백만, 명시적인 Mock은 기존 joint_states를 사용."""
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        mock = False
        last_stamp = None

        def description(msg):
            nonlocal mock
            try:
                plugin = ET.fromstring(msg.data).findtext(
                    "./ros2_control[@name='LucoArmSystem']/hardware/plugin", '')
            except ET.ParseError:
                plugin = ''
            selected = plugin.strip() == 'mock_components/GenericSystem'
            if selected != mock:
                self.invalidate('피드백 소스 전환 후 새 값 대기')
                mock = selected

        def hardware(msg):
            nonlocal last_stamp
            if mock:
                return
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if last_stamp is not None and stamp <= last_stamp:
                return
            age = node.get_clock().now().nanoseconds - stamp
            if age < 0 or age >= self.timeout * 1e9:
                self.invalidate('피드백 시각이 미래임' if age < 0 else '피드백 메시지 만료')
                return
            last_stamp = stamp
            if list(msg.name) != self._names:
                missing = [n for n in self._names if n not in msg.name]
                self.invalidate('관절명 누락: ' + ', '.join(missing) if missing else '관절 목록 또는 순서 불일치')
                return
            if len(msg.position) != len(self._names):
                missing = self._names[len(msg.position):]
                self.invalidate('위치값 누락: ' + ', '.join(missing) if missing else '위치값 개수 초과')
                return
            if not all(math.isfinite(v) for v in msg.position):
                # 드라이버 읽기 실패(NaN): 정지 확인 기록은 유지. 앞뒤 정상값 간격이 settle_max_gap 을
                # 넘을 때만 update() 가 기록을 지운다 (2026-12-23, 초당 20회 읽기 실패로 정지 확인 시간 초과)
                if all(math.isnan(v) for v in msg.position):
                    self.invalidate('전체 관절 피드백 NaN (드라이버 읽기 상태 확인)', keep_settle=True)
                else:
                    self.invalidate(', '.join(f'{n}: {self._nonfinite(v)}'
                                              for n, v in zip(msg.name, msg.position) if not math.isfinite(v)),
                                    keep_settle=True)
                return
            callback(msg)

        def simulated(msg):
            if mock:
                callback(msg)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        kwargs = {'callback_group': callback_group} if callback_group is not None else {}
        return [
            node.create_subscription(String, '/robot_description', description, latched, **kwargs),
            node.create_subscription(JointState, '/arm/hardware_feedback', hardware, 10, **kwargs),
            node.create_subscription(JointState, '/joint_states', simulated, 10, **kwargs),
        ]

    @staticmethod
    def _nonfinite(value):
        return '위치 NaN' if math.isnan(value) else '위치 Inf'

    def feedback_issue(self, names):
        # 실패 로그를 출력할 때만 호출한다. 기존 read 판정과 부분 갱신은 유지한다.
        with self._lock:
            if self._invalid:
                return self._invalid
            now = time.monotonic()
            issues = []
            for name in names:
                if name not in self._samples:
                    issues.append(f'{name}: 미수신')
                    continue
                stamp, value = self._samples[name]
                if not math.isfinite(value):
                    issues.append(f'{name}: {self._nonfinite(value)}')
                elif now - stamp >= self.timeout:
                    issues.append(f'{name}: 수신 시간 초과 ({now - stamp:.2f}초)')
            return ', '.join(issues) or '관절 피드백 확인 실패'

    def invalidate(self, reason='관절 피드백 무효', *, keep_settle=False):
        """read() 는 다음 정상 메시지까지 None. keep_settle=True(짧은 읽기 실패)면 정지 확인 기록은 유지하고,
        정상값 사이 간격이 settle_max_gap 을 넘는지는 update() 가 검사한다."""
        with self._lock:
            if not self._invalid:
                self.interruptions += 1
            self._invalid = reason
            if not keep_settle:
                for history in self._history.values():
                    history.clear()

    def update(self, msg):
        with self._lock:
            now = time.monotonic()
            if self._invalid:
                self._samples.clear()
                self._invalid = None
            for i, name in enumerate(msg.name):
                value = msg.position[i] if i < len(msg.position) else math.nan
                self._samples[name] = (now, value)
                history = self._history.get(name)
                if history is None:
                    continue
                if not math.isfinite(value):
                    history.clear()
                    continue
                if history and now - history[-1][0] > self._gap:
                    history.clear()
                history.append((now, value))
                # 부분 메시지로 늦게 갱신된 관절까지 포함할 수 있게 한 구간 더 보관.
                cutoff = now - self._duration - self._gap
                while len(history) > 1 and history[1][0] <= cutoff:
                    history.popleft()

    def arm_settled(self, after=None):
        """모든 팔 관절이 같은 시간 구간에서 안정적이어야 한다."""
        with self._lock:
            now = time.monotonic()
            histories = self._history.values()
            if not self._history or any(
                    not h or now - h[-1][0] > self._gap or
                    (after is not None and h[-1][0] <= after) for h in histories):
                return False
            start = min(h[-1][0] for h in histories) - self._duration
            for history in histories:
                low = high = history[-1][1]
                for count, (stamp, value) in enumerate(reversed(history), 1):
                    low, high = min(low, value), max(high, value)
                    if high - low > self._tolerance:
                        return False
                    if stamp <= start + 1e-9:
                        if count < 4:  # 기존 3회 비교에 필요한 최소 표본 수
                            return False
                        break
                else:
                    return False
            return True

    def read(self, names, after=None, *, allow_previous=False, brief=False):
        """Return positions only if every joint has a recent, finite sample.

        brief=True: 지금 읽기 실패 중이어도 마지막 정상값이 settle_max_gap 이내면 그 값을 돌려줌
        (100 Hz 중 10 ms 한두 번 실패로 미션이 멈추지 않게, 2026-12-23)."""
        with self._lock:
            now = time.monotonic()
            recent = None
            if self._invalid and not allow_previous:
                if not brief:
                    return None
                recent = now - self._brief
            values = []
            for name in names:
                stamp, value = self._samples.get(name, (0., math.nan))
                if (not math.isfinite(value) or now - stamp >= self.timeout
                        or (after is not None and stamp <= after)
                        or (recent is not None and stamp <= recent)):
                    return None
                values.append(value)
            return values
