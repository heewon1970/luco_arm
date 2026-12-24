"""RViz용 작업공간과 진입 금지 영역 표시."""
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray


def workspace_markers(workspace, base_link):
    arr = MarkerArray()
    boxes = [(workspace.lo, workspace.hi, (0.2, 0.6, 1.0, 0.08))]
    for b in workspace.boxes:
        # 아래쪽이 -1 m 처럼 길게 잡힌 박스는 보기 좋게 바닥(허용 박스 아래면)에서 자름
        lo = np.array([b[0], b[2], max(b[4], workspace.lo[2])])
        hi = np.array([b[1], b[3], b[5]])
        boxes.append((lo, hi, (1.0, 0.2, 0.2, 0.35)))
    for i, (lo, hi, rgba) in enumerate(boxes):
        m = Marker()
        m.header.frame_id = base_link
        m.ns = 'workspace' if i == 0 else 'keep_out'
        m.id = i
        m.type = Marker.CUBE
        m.action = Marker.ADD
        c = (lo + hi) / 2.0
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in c)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in (hi - lo))
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        arr.markers.append(m)
    return arr
