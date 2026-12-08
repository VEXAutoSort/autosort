"""The overhead camera. One camera sees both the tray and the ramp.

It holds a reference photo of the empty machine, because segmentation is a
difference against that rather than a threshold on the frame: a steel screw is as
bright as the white surface under it, but it still differs from bare surface.
"""
from __future__ import annotations

import logging

from ..config import CameraCfg

log = logging.getLogger("autosort.vision")

FLUSH_FRAMES = 5   # the driver buffers a few frames; read past the stale ones


class Camera:
    def __init__(self, cfg: CameraCfg):
        self.cfg = cfg
        self.background = None
        self._cap = None

    def open(self) -> None:
        import cv2

        self._cap = cv2.VideoCapture(self.cfg.index)
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg.width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg.height)
        if not self._cap.isOpened():
            raise RuntimeError(f"camera index {self.cfg.index} would not open")
        self.learn_background()

    def learn_background(self) -> None:
        """Photograph the empty machine. Tray and ramp must both be clear."""
        self.background = self.grab()
        log.info("background captured — tray and ramp must be empty right now")

    def grab(self):
        """One frame, averaged over `average_frames` to cut sensor noise."""
        import numpy as np

        frames = []
        for _ in range(FLUSH_FRAMES + self.cfg.average_frames):
            ok, frame = self._cap.read()
            if ok:
                frames.append(frame)
        if not frames:
            raise RuntimeError("camera read failed")
        keep = frames[-self.cfg.average_frames:]
        return keep[0] if len(keep) == 1 else np.mean(keep, axis=0).astype(np.uint8)

    def tray_view(self):
        return crop(self.grab(), self.cfg.tray_roi)

    def ramp_view(self):
        return crop(self.grab(), self.cfg.ramp_roi)

    def tray_background(self):
        return crop(self.background, self.cfg.tray_roi)

    def ramp_background(self):
        return crop(self.background, self.cfg.ramp_roi)

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None


def crop(frame, roi: list[float]):
    """Cut a fractional [x0, y0, x1, y1] region out of a frame."""
    h, w = frame.shape[:2]
    x0, y0, x1, y1 = roi
    return frame[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]
