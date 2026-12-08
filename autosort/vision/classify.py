"""Name the piece sitting on the ramp.

Measure it in millimetres, match the nearest entry in the VEX part table. There is
no model and no training set: every fastener is #8-32 and every gear is 24
diametral pitch, so part sizes fall on a known lattice.

Two ways a piece comes back unknown, and they mean different things:
    distance > max_distance    nothing in the table is that shape
    margin < min_confidence    two different labels fit about equally well
Both go to the reject bin. A slow bin beats a wrong bin.
"""
from __future__ import annotations

import logging
import time

from ..config import ClassifierCfg
from .camera import Camera
from .catalog import Catalog
from .measure import Shape, measure, segment

log = logging.getLogger("autosort.vision")

UNKNOWN = "unknown"


class Classifier:
    def __init__(self, cfg: ClassifierCfg, camera: Camera, px_per_mm: float,
                 diff_threshold: int, catalog_path):
        self.cfg = cfg
        self.camera = camera
        self.px_per_mm = px_per_mm
        self.diff_threshold = diff_threshold
        self.catalog_path = catalog_path
        self.catalog: Catalog | None = None

    def connect(self) -> None:
        self.catalog = Catalog.load(self.catalog_path)
        unknown_labels = sorted(self.catalog.labels - set(self.cfg.labels))
        if unknown_labels:
            raise ValueError(
                f"catalog uses labels missing from classifier.labels: {unknown_labels}"
            )
        log.info("catalog: %d entries, %.2f px/mm", len(self.catalog.entries), self.px_per_mm)

    def disconnect(self) -> None:
        pass

    def classify_ramp(self) -> tuple[str, float, Shape | None]:
        """Image the ramp and name what is on it. Returns (label, margin, shape)."""
        time.sleep(self.cfg.settle_s)
        mask = segment(self.camera.ramp_view(), self.camera.ramp_background(),
                       self.diff_threshold)
        shape = measure(mask, self.px_per_mm)
        if shape is None:
            log.info("nothing on the ramp")
            return UNKNOWN, 0.0, None
        return self.name(shape)

    def name(self, shape: Shape) -> tuple[str, float, Shape]:
        match = self.catalog.match(shape)

        if match.distance > self.cfg.max_distance:
            log.info("no match for %s (nearest %s at %.2f)",
                     shape, match.entry.name, match.distance)
            return UNKNOWN, 0.0, shape

        if match.margin < self.cfg.min_confidence:
            log.info("%s is ambiguous against another label (margin %.2f)",
                     match.entry.name, match.margin)
            return UNKNOWN, match.margin, shape

        log.info("%s -> %s (d=%.2f, margin=%.2f)",
                 match.entry.name, match.entry.label, match.distance, match.margin)
        return match.entry.label, match.margin, shape
