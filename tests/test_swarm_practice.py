"""Regression coverage for the independent, fixed First formation exercise."""
import math

import pytest

from swarmctl.practice import SHAPES, SQUARE, first_formation
from swarmctl.simulator import FakeCopter


@pytest.mark.parametrize("shape", SHAPES)
def test_first_formation(shape, monkeypatch):
    originals = []
    init = FakeCopter.__init__

    def record(self, *args, **kwargs):
        init(self, *args, **kwargs)
        originals.append(self)

    monkeypatch.setattr(FakeCopter, "__init__", record)
    first_formation.cache_clear()
    try:
        sample = first_formation(shape)
        assert len(originals) == 3
        assert all(not c.links for c in originals)
        assert all(not c.mission[0] for c in originals[1:])
        assert len(sample["arrivals"]) == 4
        assert sample["takeoff"][0][0][2] < 1
        assert all(p[2] == 10 for p in sample["takeoff"][-1])
        for index, point in zip(sample["arrivals"], (*SQUARE[1:], SQUARE[0])):
            assert math.dist(sample["route"][index][0][:2], point) < 1.5
        for frame in [sample["join"][-1], *sample["route"]]:
            for pos, offset in zip(frame[1:], SHAPES[shape]):
                actual = [a - b for a, b in zip(pos, frame[0])]
                assert math.dist(actual, offset) < 1.0
        assert sample["route"][-1] == sample["join"][-1]
    finally:
        first_formation.cache_clear()


def test_no_custom_input():
    with pytest.raises(KeyError):
        first_formation("unknown")
