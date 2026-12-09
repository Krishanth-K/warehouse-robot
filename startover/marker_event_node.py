"""ArUco marker -> /sim_events source (ROADMAP Phase 12, optional real-robot trigger).

A USB camera (laptop or robot) sees printed ArUco markers: a "human badge", a
"maintenance cone", a "supervisor card". Each marker id maps to the same event
strings the dashboard and scenario files use, so the recognizer and the
ontology layer do not change (one event interface).

  ros2 run startover marker_event_node --ros-args -p image_topic:=/image_raw

Mapping (config/marker_events.yaml):
  markers:
    7:  {appear: human_appears, leave: human_leaves}
    12: {appear: maintenance_start, leave: maintenance_end}
    21: {appear: "emergency_override:Supervisor_A", leave: emergency_end}

A marker counts as present while seen within `hold_sec` (debounce), so a
flickering detection does not spam events. Print markers with
`python3 -c "import cv2; cv2.imwrite('m7.png', cv2.aruco.drawMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 400))"`.
"""

import os

import numpy as np
import yaml

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


DEFAULT_MARKERS = {
    7: {"appear": "human_appears", "leave": "human_leaves"},
    12: {"appear": "maintenance_start", "leave": "maintenance_end"},
    21: {"appear": "emergency_override:Supervisor_A", "leave": "emergency_end"},
}


def detect_ids(image_bgr_or_gray) -> set:
    """ArUco DICT_4X4_50 marker ids in an image (OpenCV >= 4.6, legacy and new API)."""
    img = image_bgr_or_gray
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, "ArucoDetector"):
        _, ids, _ = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters()).detectMarkers(img)
    else:
        _, ids, _ = cv2.aruco.detectMarkers(img, dictionary, parameters=cv2.aruco.DetectorParameters_create())
    return set() if ids is None else {int(i) for i in ids.flatten()}


class MarkerEventTracker:
    """Debounced appear/leave events from per-frame marker ids (pure, testable)."""

    def __init__(self, markers: dict, hold_sec: float = 1.5):
        self.markers = {int(k): v for k, v in markers.items()}
        self.hold_sec = hold_sec
        self.last_seen = {}
        self.present = set()

    def update(self, ids: set, now: float) -> list:
        events = []
        for mid in ids:
            if mid in self.markers:
                self.last_seen[mid] = now
                if mid not in self.present:
                    self.present.add(mid)
                    if self.markers[mid].get("appear"):
                        events.append(self.markers[mid]["appear"])
        for mid in list(self.present):
            if now - self.last_seen.get(mid, now) > self.hold_sec:
                self.present.discard(mid)
                if self.markers[mid].get("leave"):
                    events.append(self.markers[mid]["leave"])
        return events


def image_msg_to_array(msg):
    """sensor_msgs/Image (bgr8, rgb8, mono8) -> numpy array, without cv_bridge."""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ("mono8", "8UC1"):
        return data.reshape(msg.height, msg.step)[:, : msg.width]
    img = data.reshape(msg.height, msg.step // 3, 3)[:, : msg.width]
    return img[:, :, ::-1].copy() if msg.encoding == "rgb8" else img


def _load_markers():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    candidates = [os.path.join(pkg_dir, "config", "marker_events.yaml")]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory("startover"), "config", "marker_events.yaml"))
    except Exception:
        pass
    for path in candidates:
        if os.path.exists(path):
            with open(path) as f:
                return (yaml.safe_load(f) or {}).get("markers") or DEFAULT_MARKERS
    return DEFAULT_MARKERS


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    class MarkerEventNode(Node):
        def __init__(self):
            super().__init__("marker_event_node")
            topic = self.declare_parameter("image_topic", "/image_raw").value
            hold = float(self.declare_parameter("hold_sec", 1.5).value)
            self.tracker = MarkerEventTracker(_load_markers(), hold)
            self.pub = self.create_publisher(String, "/sim_events", 10)
            self.create_subscription(Image, topic, self.on_image, 5)
            self.create_timer(0.5, lambda: self._emit(self.tracker.update(set(), self._now())))
            self.get_logger().info(f"Marker events from {topic}: ids {sorted(self.tracker.markers)}")

        def _now(self):
            return self.get_clock().now().nanoseconds / 1e9

        def _emit(self, events):
            for ev in events:
                self.pub.publish(String(data=ev))
                self.get_logger().info(f"[MARKER] -> /sim_events {ev}")

        def on_image(self, msg):
            try:
                ids = detect_ids(image_msg_to_array(msg))
            except Exception as e:
                self.get_logger().warn(f"marker detection failed: {e}", throttle_duration_sec=5.0)
                return
            self._emit(self.tracker.update(ids, self._now()))

    rclpy.init(args=args)
    node = MarkerEventNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
