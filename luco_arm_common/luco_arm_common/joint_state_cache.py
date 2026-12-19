"""Per-joint local receipt times, including partial JointState messages."""
import math
import threading
import time


class JointStateCache:
    def __init__(self, config):
        self.timeout = config['joint_state_timeout']
        self._samples = {}
        self._lock = threading.Lock()

    def update(self, msg):
        with self._lock:
            now = time.monotonic()
            for i, name in enumerate(msg.name):
                value = msg.position[i] if i < len(msg.position) else math.nan
                self._samples[name] = (now, value)

    def read(self, names, after=None):
        """Return positions only if every joint has a recent, finite sample."""
        with self._lock:
            now = time.monotonic()
            values = []
            for name in names:
                stamp, value = self._samples.get(name, (0., math.nan))
                if (not math.isfinite(value) or now - stamp >= self.timeout
                        or (after is not None and stamp <= after)):
                    return None
                values.append(value)
            return values
