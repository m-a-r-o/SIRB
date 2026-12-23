"""Camera maths for surveys: the ground a photo covers, and the line and photo spacing that gives
the overlap asked for. Everything assumes the camera points straight down.

Landscape means the long side of the photo lies across the flight line; portrait swaps the two.
This file is the only place these formulas live: the planner and the page both use it.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

# name: sensor mm, image px, focal length mm, fastest photo interval s (0 = not published).
# Sensor, image and focal length are from QGroundControl's CameraMetaData.json. The intervals marked
# there as unknown stay 0, so the speed check asks for a number instead of guessing one.
PRESETS: dict[str, tuple[float, float, int, int, float, float]] = {
    "1-inch 20 MP, 8.8 mm": (13.2, 8.8, 5472, 3648, 8.8, 2.0),
    "Sony RX100 II": (13.2, 8.8, 5472, 3648, 10.4, 0),
    "Sony RX0": (13.2, 8.8, 4800, 3200, 7.7, 0),
    "Sony a6000, 16 mm": (23.5, 15.6, 6000, 4000, 16.0, 1.0),
    "Sony QX1, 16 mm": (23.2, 15.4, 5456, 3632, 16.0, 0),
    "Sony RX1R II": (35.9, 24.0, 7952, 5304, 35.0, 1.0),
    "Sony a7R IV, 35 mm": (35.7, 23.8, 9504, 6336, 35.0, 1.0),
    "Canon S100": (7.6, 5.7, 4000, 3000, 5.2, 0),
    "Canon EOS-M, 22 mm": (22.3, 14.9, 5184, 3456, 22.0, 0),
    "Ricoh GR II": (23.7, 15.7, 4928, 3264, 18.3, 0),
    "GoPro Hero4": (6.17, 4.55, 4000, 3000, 2.98, 0),
    "MicaSense RedEdge": (4.8, 3.6, 1280, 960, 5.5, 0),
    "Parrot Sequoia, multispectral": (4.8, 3.6, 1280, 960, 4.0, 0.8),
    "Parrot Sequoia, RGB": (6.17, 4.63, 4608, 3456, 4.9, 1.0),
    "Sentera 6X, multispectral": (6.57, 4.93, 1904, 1428, 8.0, 0.2),
}
DEFAULT_PRESET = "1-inch 20 MP, 8.8 mm"


@dataclass(frozen=True)
class Camera:
    sensor_w: float          # mm, the long side in landscape
    sensor_h: float          # mm
    image_w: int             # px
    image_h: int             # px
    focal: float             # mm (the real focal length, not the 35 mm equivalent)
    min_interval: float = 0  # s between photos at the camera's fastest; 0 = unknown
    portrait: bool = False
    name: str = ""

    @classmethod
    def from_dict(cls, d: dict | None) -> "Camera":
        d = dict(d or {})
        name = d.get("name") or ("" if d.get("sensor_w") else DEFAULT_PRESET)
        if name in PRESETS and not d.get("sensor_w"):
            w, h, iw, ih, f, t = PRESETS[name]
            d = {"sensor_w": w, "sensor_h": h, "image_w": iw, "image_h": ih, "focal": f, "min_interval": t,
                 "portrait": d.get("portrait", False)}
        out = {}
        for key, label in (("sensor_w", "Sensor width"), ("sensor_h", "Sensor height"), ("image_w", "Image width"),
                           ("image_h", "Image height"), ("focal", "Focal length")):
            try:
                v = float(d.get(key))
            except (TypeError, ValueError):
                raise ValueError(f"{label} is missing") from None
            if not math.isfinite(v) or v <= 0:
                raise ValueError(f"{label} must be more than 0")
            out[key] = int(v) if key.startswith("image") else v
        interval = float(d.get("min_interval") or 0)
        if not 0 <= interval <= 60:
            raise ValueError("Fastest photo interval must be 0 to 60 s")
        return cls(**out, min_interval=interval, portrait=bool(d.get("portrait")), name=name)

    def to_dict(self) -> dict:
        return asdict(self)

    def footprint(self, height: float) -> tuple[float, float]:
        """Metres of ground one photo covers: (across the line, along the line)."""
        w, h = height * self.sensor_w / self.focal, height * self.sensor_h / self.focal
        return (h, w) if self.portrait else (w, h)

    def ground_detail(self, height: float) -> float:
        """Centimetres of ground per pixel."""
        return 100.0 * height * self.sensor_w / self.focal / self.image_w

    def height_for(self, cm_per_px: float) -> float:
        if not cm_per_px or cm_per_px <= 0:
            raise ValueError("Ground detail must be more than 0 cm/pixel")
        return cm_per_px / 100.0 * self.image_w * self.focal / self.sensor_w


def spacing(covered: float, overlap_pct: float) -> float:
    """Distance between photos (or lines) that each cover `covered` metres and overlap by overlap_pct."""
    return covered * (1.0 - overlap_pct / 100.0)


def overlap(covered: float, step: float) -> float:
    """The overlap in percent when photos covering `covered` metres are `step` apart (negative = a gap)."""
    return 100.0 * (1.0 - step / covered)


def numbers(cam: Camera, height: float, front: float, side: float, speed: float,
            line_spacing: float | None = None) -> dict:
    """Every live number for one set of options. `line_spacing` set by hand replaces the calculated one,
    and the side overlap it really gives is reported beside it."""
    across, along = cam.footprint(height)
    lines = float(line_spacing) if line_spacing else spacing(across, side)
    photos = spacing(along, front)
    top = photos / cam.min_interval if cam.min_interval else None
    return {"width_m": across, "length_m": along, "line_spacing_m": lines, "photo_spacing_m": photos,
            "side_overlap": overlap(across, lines), "front_overlap": front,
            "ground_detail_cm": cam.ground_detail(height), "photo_interval_s": photos / speed if speed else None,
            "max_speed": top, "too_fast": bool(top is not None and speed > top + 1e-6)}


def describe() -> list[dict]:
    return [Camera.from_dict({"name": n}).to_dict() for n in PRESETS]
