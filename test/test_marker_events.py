"""ArUco marker -> /sim_events: detection on a synthetic image and debounced events."""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

cv2 = pytest.importorskip("cv2")
from startover.marker_event_node import MarkerEventTracker, detect_ids, image_msg_to_array  # noqa: E402


def _marker_image(mid):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.drawMarker(d, mid, 200) if hasattr(cv2.aruco, "drawMarker") else cv2.aruco.generateImageMarker(d, mid, 200)
    canvas = np.full((400, 400), 255, np.uint8)
    canvas[100:300, 100:300] = marker
    return cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)


def test_detects_marker_in_synthetic_frame():
    assert detect_ids(_marker_image(7)) == {7}
    assert detect_ids(np.full((200, 200, 3), 255, np.uint8)) == set()


def test_debounced_appear_and_leave():
    tr = MarkerEventTracker({7: {"appear": "human_appears", "leave": "human_leaves"}}, hold_sec=1.5)
    assert tr.update({7}, 0.0) == ["human_appears"]
    assert tr.update(set(), 1.0) == []          # flicker: still present
    assert tr.update({7}, 1.2) == []            # no duplicate appear
    assert tr.update(set(), 3.0) == ["human_leaves"]
    assert tr.update({99}, 3.1) == []           # unknown id ignored


def test_image_msg_conversion_rgb_to_bgr():
    class Msg:
        height, width, step, encoding = 2, 2, 6, "rgb8"
        data = bytes([255, 0, 0] * 4)
    img = image_msg_to_array(Msg)
    assert img.shape == (2, 2, 3) and tuple(img[0, 0]) == (0, 0, 255)
