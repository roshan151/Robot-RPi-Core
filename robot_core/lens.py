"""Lens correction: turn the head camera's distorted picture into a perfect pinhole picture.

calibrate_and_apply.py camera (Monitoring-Service) measures the lens with a ChArUco board and writes
robot.yaml: camera_calib_size [w, h], camera_K [fx, fy, cx, cy], camera_dist [k1, k2, p1, p2, k3]
(fisheye: [k1, k2, k3, k4]) and camera_model ("pinhole" | "fisheye"), plus hfov_deg from `pinhole()`.

Every frame is corrected once, at capture (Camera). The corrected picture has equal focal lengths and
its principal point at the centre, so all code that works from hfov_deg alone (bearings, the ToF
overlay, the Mac's 3-D map) is exact without knowing about the lens. numpy + cv2 only.
"""

from __future__ import annotations

import logging
import math
from typing import Optional, Sequence, Tuple

import numpy as np

log = logging.getLogger(__name__)


def parse(size: Sequence, K: Sequence, dist: Sequence, model: str = "pinhole") -> Optional[dict]:
    """robot.yaml's values -> a calibration, or None when there is none (K all zeros or missing)."""
    if not K or len(K) < 4 or not any(float(k) for k in K) or not size or len(size) < 2:
        return None
    return {"size": (int(size[0]), int(size[1])), "K": [float(k) for k in K[:4]],
            "dist": [float(d) for d in (dist or [])], "model": model or "pinhole"}


def from_params(p: dict) -> Optional[dict]:
    """The calibration from robot.yaml's /explorer parameters (a dict), or None."""
    return parse(p.get("camera_calib_size"), p.get("camera_K"), p.get("camera_dist"), p.get("camera_model", "pinhole"))


def same_aspect(calib: Optional[dict], w: int, h: int) -> bool:
    """A w x h picture has the calibration's shape (a scaled K is only right for the same aspect)."""
    return bool(calib) and abs(w * calib["size"][1] - h * calib["size"][0]) <= 0.01 * w * calib["size"][1]


def _K(calib: dict, w: int, h: int) -> np.ndarray:
    """The calibrated camera matrix scaled to a w x h picture (same aspect as the calibration)."""
    s = w / float(calib["size"][0])
    fx, fy, cx, cy = calib["K"]
    return np.array([[fx * s, 0, cx * s], [0, fy * s, cy * s], [0, 0, 1.0]])


def pinhole(calib: dict, w: int, h: int) -> Tuple[float, float]:
    """(f, hfov_deg) of the corrected picture: one focal length, centred, no black borders."""
    import cv2
    K, D = _K(calib, w, h), np.asarray(calib["dist"], float)
    if calib["model"] == "fisheye":
        new = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(K, D[:4], (w, h), np.eye(3), balance=0.0)
    else:
        new, _ = cv2.getOptimalNewCameraMatrix(K, D, (w, h), 0.0, (w, h), centerPrincipalPoint=True)
    f = float(max(new[0, 0], new[1, 1]))           # the larger focal length crops to valid pixels on both axes
    return f, math.degrees(2.0 * math.atan(w / (2.0 * f)))


def maps(calib: dict, w: int, h: int) -> tuple:
    """(map1, map2) for cv2.remap: distorted w x h picture -> the corrected pinhole picture."""
    import cv2
    K, D = _K(calib, w, h), np.asarray(calib["dist"], float)
    f, _ = pinhole(calib, w, h)
    P = np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1.0]])
    if calib["model"] == "fisheye":
        return cv2.fisheye.initUndistortRectifyMap(K, D[:4], np.eye(3), P, (w, h), cv2.CV_16SC2)
    return cv2.initUndistortRectifyMap(K, D, np.eye(3), P, (w, h), cv2.CV_16SC2)


class Undistorter:
    """Corrects frames of any size with the calibration's aspect (maps built once per size). A frame of
    another shape is left as it is, with a warning: its scaled K would be wrong (recalibrate at that size)."""

    def __init__(self, calib: Optional[dict]) -> None:
        self.calib, self._maps = calib, {}

    def __call__(self, img: np.ndarray) -> np.ndarray:
        if self.calib is None:
            return img
        import cv2
        h, w = img.shape[:2]
        if (w, h) not in self._maps:
            ok = same_aspect(self.calib, w, h)
            if not ok:
                log.warning("lens correction refused for %dx%d frames: calibrated at %dx%d (another aspect); "
                            "recalibrate (calibrate_and_apply.py camera) at this size", w, h, *self.calib["size"])
            self._maps[(w, h)] = maps(self.calib, w, h) if ok else None
        if self._maps[(w, h)] is None:
            return img
        m1, m2 = self._maps[(w, h)]
        return cv2.remap(img, m1, m2, cv2.INTER_LINEAR)
