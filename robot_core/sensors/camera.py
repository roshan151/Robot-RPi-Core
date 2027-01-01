"""The head camera, mounted upside down.

Two streams, one capture (VISION-DESIGN rule "capture high, send low"):
  * main  — full resolution BGR, for plant photos and crops
  * lores — small greyscale, for the visual-motion check (and later the tracker)

The mount is inverted, so the image is rotated 180° *in the ISP*
(picamera2 `Transform(hflip=1, vflip=1)`): free, and every consumer — the
detector, the photos, the motion check — sees an upright image. A camera also
mounted on its side adds `rotate_deg` (robot.yaml camera_rotate_deg): a quarter
turn makes the picture portrait, so hfov_deg must be the field of view across THAT
picture. `main_size` stays the size asked of the sensor. Note that
picamera2's "RGB888" is BGR in memory, which is exactly what OpenCV wants.

Falls back to OpenCV's VideoCapture (with a software flip) on a laptop or with
a USB camera (backend="opencv" forces it, e.g. the USB HD head camera once a
ribbon camera is fitted for something else). USB frames are requested as MJPEG
(1080p30 fits USB 2.0) with a one-frame buffer, and capture() drops the queued
frame first, so a picture taken after the head moves is from after it moved.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from .. import debug_upload

log = logging.getLogger(__name__)
FRAME_TIMEOUT_S = 4.0       # no frame for this long: the sensor link stalled, so restart the camera once
USB_READS = 5               # bad USB reads in a row before the camera is reopened (and again before giving up)


@dataclass(frozen=True)
class Frame:
    seq: int
    t_capture: float          # host monotonic seconds
    main: np.ndarray          # HxWx3 BGR
    lores: np.ndarray         # hxw uint8 grey
    pan_deg: float = 0.0
    tilt_deg: float = 0.0
    settled: bool = True


class Camera:
    def __init__(self, main_size: Tuple[int, int] = (1920, 1080),
                 lores_size: Tuple[int, int] = (320, 240),
                 inverted: bool = True, backend: str = "auto", index: int = 0,
                 calib: Optional[dict] = None, rotate_deg: int = 0) -> None:
        from ..lens import Undistorter
        self.undistort = Undistorter(calib)        # lens correction (robot_core/lens.py); None: frames as the lens gives them
        self.inverted = inverted
        # Clockwise quarter turns still to do in software: the ISP already did the 180 on the ribbon camera.
        self._turn_isp, self._turn_usb = rotate_deg % 360, (rotate_deg + (180 if inverted else 0)) % 360
        self._closed = False
        self.lores_size, self.main_size = lores_size, main_size
        self._seq = 0
        self._lock = threading.Lock()
        self._picam = None
        self._cap = None
        if backend in ("auto", "picamera2"):
            try:
                self._start()
                log.info("camera: picamera2 %s + lores %s, inverted=%s", main_size, lores_size, inverted)
            except Exception as exc:                        # noqa: BLE001
                if backend == "picamera2":
                    raise
                log.warning("camera: picamera2 unavailable (%s); falling back to OpenCV", exc)
        if self._picam is None:
            self._index = index
            self._open_usb()

    def _open_usb(self) -> None:
        import cv2
        index, main_size = self._index, self.main_size
        params = [cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"),
                  cv2.CAP_PROP_FRAME_WIDTH, main_size[0], cv2.CAP_PROP_FRAME_HEIGHT, main_size[1],
                  cv2.CAP_PROP_BUFFERSIZE, 1]
        # V4L2 by name, the format given at open so the stream is set up once. Left to
        # choose, OpenCV on the Pi took GStreamer: ~9 s to open, and it ignored MJPG and
        # the buffer size (so 1080p came as raw frames, ~0.4 s each).
        self._cap = cv2.VideoCapture(index, cv2.CAP_V4L2, params)
        if not self._cap.isOpened():                    # no V4L2 (a laptop): the default backend
            self._cap = cv2.VideoCapture(index)
            for prop, value in zip(params[::2], params[1::2]):
                self._cap.set(prop, value)
        if not self._cap.isOpened():
            raise RuntimeError(f"cannot open camera {index}")

    def _read_usb(self, fresh: bool = False) -> np.ndarray:
        """The next USB frame (`fresh`: not the one queued before this call). One bad read must not end a
        task (Dec 31: enroll died on its first): try again briefly, then reopen the camera once, then raise."""
        for attempt in range(2 * USB_READS):
            if self._closed:
                break
            if attempt == USB_READS:
                log.warning("camera: %d bad reads, reopening it", USB_READS)
                self._cap.release()
                time.sleep(0.3)
                self._open_usb()
            if fresh:
                self._cap.grab()
            ok, img = self._cap.read()
            if ok and img is not None and img.size:
                return img
            time.sleep(0.1)
        raise RuntimeError("camera read failed")

    def _start(self) -> None:
        from libcamera import Transform
        from picamera2 import Picamera2
        cam = Picamera2()
        cam.configure(cam.create_video_configuration(
            main={"size": self.main_size, "format": "RGB888"},
            lores={"size": self.lores_size, "format": "YUV420"},
            transform=Transform(hflip=int(self.inverted), vflip=int(self.inverted)),
            buffer_count=3))
        cam.start()
        self._picam = cam

    def _request(self):
        """The next frame, never waiting forever. libcamera sometimes loses the sensor
        ("frontend has timed out": a loose ribbon, a power dip) and picamera2 would then
        block for good. Restart the camera once; if it is still silent, raise."""
        for attempt in (1, 2):
            try:
                return self._picam.capture_request(wait=FRAME_TIMEOUT_S)
            except Exception as exc:                        # noqa: BLE001 — TimeoutError, libcamera errors
                if attempt == 2:
                    raise RuntimeError(f"camera gave no frames, even after a reset ({type(exc).__name__})") from exc
                log.warning("camera: no frames for %.0f s, resetting it", FRAME_TIMEOUT_S)
                try:
                    self._picam.stop()
                    self._picam.close()
                except Exception:                           # noqa: BLE001
                    pass
                time.sleep(1.0)
                self._start()

    def capture(self, gimbal=None) -> Frame:
        import cv2
        with self._lock:
            pan, tilt = gimbal.angles() if gimbal else (0.0, 0.0)
            settled = gimbal.settled() if gimbal else True
            if self._picam is not None:
                req = self._request()
                try:
                    main = req.make_array("main")
                    yuv = req.make_array("lores")
                finally:
                    req.release()
                lores = np.ascontiguousarray(yuv[: self.lores_size[1], : self.lores_size[0]])
                turn = self._turn_isp
            else:
                main = self._read_usb(fresh=True)
                small = cv2.resize(main, self.lores_size, interpolation=cv2.INTER_AREA)
                lores = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
                turn = self._turn_usb
            main, lores = _turned(main, turn), _turned(lores, turn)
            main = self.undistort(main)
            self._seq += 1
            frame = Frame(self._seq, time.monotonic(), main, lores, pan, tilt, settled)
        debug_upload.offer_frame(frame)                 # debug mode only; a reference, no copy
        return frame

    def capture_lores(self):
        """(t, lores grey) only — cheap enough to run at 5 Hz for the motion
        check without copying a full-resolution frame every time."""
        import cv2
        with self._lock:
            if self._picam is not None:
                req = self._request()
                try:
                    yuv = req.make_array("lores")
                finally:
                    req.release()
                return time.monotonic(), _turned(np.ascontiguousarray(
                    yuv[: self.lores_size[1], : self.lores_size[0]]), self._turn_isp)
            main = self._read_usb()
            # Downsample before color-convert and turning: avoids processing 6 MB 1080p buffers on Pi 4B.
            small = cv2.resize(main, self.lores_size, interpolation=cv2.INTER_NEAREST)
            grey = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
            return time.monotonic(), _turned(grey, self._turn_usb)

    def close(self) -> None:
        self._closed = True                                 # a capture still retrying must not reopen it
        if self._picam is not None:
            self._picam.stop()
            self._picam.close()
        if self._cap is not None:
            with self._lock:                                # not under a read in progress
                self._cap.release()


def _turned(img: np.ndarray, deg: int) -> np.ndarray:
    """`img` turned clockwise by deg (0, 90, 180 or 270)."""
    if not deg:
        return img
    import cv2
    return cv2.rotate(img, {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}[deg])


def jpeg(img: np.ndarray, long_edge: Optional[int] = 640, quality: int = 85) -> bytes:
    """Encode for the wire. long_edge=None keeps full resolution (plant photos)."""
    import cv2
    if long_edge:
        h, w = img.shape[:2]
        s = long_edge / max(h, w)
        if s < 1.0:
            img = cv2.resize(img, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise RuntimeError("JPEG encode failed")
    return buf.tobytes()
