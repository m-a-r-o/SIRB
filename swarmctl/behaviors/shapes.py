"""Formation shapes for a running formation: follower slots as (right, forward) metres from the leader.
The first six match shapeOffsets() in web/formation-editor.js, which draws the setup preview."""
from __future__ import annotations

import math

SHAPES = {"v": "V", "line": "Line abreast", "staggered": "Staggered line", "column": "Column",
          "echelon": "Echelon right", "echelon_left": "Echelon left", "diamond": "Diamond", "grid": "Grid",
          "circle": "Circle round leader"}


def slots(shape: str, n: int, spacing: float) -> list[tuple[float, float]]:
    """Slots for n followers. Neighbours are at least `spacing` apart in every shape."""
    if shape not in SHAPES:
        raise ValueError(f"Unknown shape {shape}")
    out = []
    cols = math.ceil(math.sqrt(n + 1))
    # a circle has to grow with the number of drones for neighbours to keep their spacing
    radius = max(spacing, spacing / (2 * math.sin(math.pi / n))) if n > 1 else spacing
    for i in range(n):
        k, side, j = i // 2 + 1, -1 if i % 2 else 1, i + 1
        right = forward = 0.0
        if shape == "v":
            right, forward = side * k, -k
        elif shape == "line":
            right = side * k
        elif shape == "staggered":              # line abreast, every other drone one spacing back
            right, forward = side * k, -(k % 2)
        elif shape == "column":
            forward = -j
        elif shape in ("echelon", "echelon_left"):
            right, forward = j if shape == "echelon" else -j, -j
        elif shape == "grid":
            right, forward = j % cols, -(j // cols)
        elif shape == "diamond":
            right, forward = _diamond(4 * j / (n + 1), (n + 1) / 4)
        elif shape == "circle":
            a = 2 * math.pi * i / n
            right, forward = radius * math.sin(a) / spacing, radius * math.cos(a) / spacing
        out.append((right * spacing, forward * spacing))
    return out


def _diamond(at: float, size: float) -> tuple[float, float]:
    """Point on a diamond outline with the leader at the front corner. `at` counts sides walked, 0 to 4.
    Drones are evenly spread along it, so with four they stand on the corners."""
    right = at if at <= 1 else 2 - at if at <= 3 else at - 4
    return right * size, -(at if at <= 2 else 4 - at) * size


def icons() -> list[dict]:
    """For the shape buttons: name and a five-drone drawing of each shape."""
    return [{"id": s, "label": label, "slots": [[round(x, 2), round(y, 2)] for x, y in slots(s, 4, 1.0)]}
            for s, label in SHAPES.items()]
