from pathlib import Path
import os

import pytest

from swarmctl.sim_manager import _candidates


@pytest.mark.skipif(os.name != "nt", reason="Windows Mission Planner paths")
@pytest.mark.parametrize("docs", ["Documents", "OneDrive/Documents"])
def test_mission_planner_discovery(tmp_path, monkeypatch, docs):
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: tmp_path))
    folder = tmp_path / docs / "Mission Planner/sitl"
    folder.mkdir(parents=True)
    exe = folder / "ArduCopter.exe"
    elf = folder / "ArduCopter.elf"

    def find(user_path=None):
        return next((p for p in _candidates(user_path, tmp_path) if p.is_file()), None)

    assert find() is None
    elf.touch()
    assert find() == elf
    exe.touch()
    assert find() == exe
    custom = tmp_path / "custom"
    custom.mkdir()
    binary = custom / "ArduCopter.exe"
    binary.touch()
    assert find(str(custom)) == binary
    assert find(str(elf)) == elf
