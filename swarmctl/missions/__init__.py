"""Mission-type plugins.

A mission type is a class with typed `Param`s (the UI builds its form from
them) and a `plan(cell, drone, ctx)` method that yields MissionItems for one
drone. The framework does the rest: splitting the area, routing, fences,
upload, progress tracking and Pause/Resume.

Drop a .py file defining a MissionType subclass into swarmctl/missions/ or
into a folder passed with --plugins and it appears in the UI.
"""
from __future__ import annotations

import importlib.util
import inspect
import pkgutil
from pathlib import Path

from ..planner import items  # re-exported for plugins: `from swarmctl.missions import items as mi`

__all__ = ["MissionType", "Param", "items", "load_plugins", "REGISTRY"]


class Param:
    def __init__(self, kind, default=None, *, unit: str = "", help: str = "", min=None, max=None,
                 label: str = "", advanced: bool = False):
        self.advanced = advanced
        self.kind = kind
        self.default = default
        self.unit = unit
        self.help = help
        self.min = min
        self.max = max
        self.label = label
        self.name = ""

    def __set_name__(self, owner, name):
        self.name = name
        if not self.label:
            self.label = name.replace("_", " ").capitalize()

    def __get__(self, obj, owner=None):
        if obj is None:
            return self
        return obj._values.get(self.name, self.default)

    def coerce(self, value):
        if value in (None, ""):
            return None if self.default is None else self.default
        v = self.kind(value) if self.kind in (int, float, str, bool) else value
        if self.min is not None and v < self.min:
            raise ValueError(f"{self.label} must be at least {self.min}")
        if self.max is not None and v > self.max:
            raise ValueError(f"{self.label} must be at most {self.max}")
        return v

    def describe(self) -> dict:
        return {"name": self.name, "label": self.label, "type": getattr(self.kind, "__name__", str(self.kind)),
                "default": self.default, "unit": self.unit, "help": self.help, "min": self.min, "max": self.max,
                "advanced": self.advanced}


class MissionType:
    name = "Unnamed mission"
    description = ""
    hidden = False              # True: not offered under More (it has its own button, or only old plans use it)
    needs_area = True           # False: it has points of its own instead of a drawn area
    plan_layer = None           # a type that plans all its drones together defines this instead of plan()

    def __init__(self, **values):
        self._values = {}
        for p in self.params():
            if p.name in values:
                self._values[p.name] = p.coerce(values[p.name])

    @classmethod
    def params(cls) -> list[Param]:
        out = []
        for klass in reversed(cls.__mro__):
            for v in vars(klass).values():
                if isinstance(v, Param) and v not in out:
                    out.append(v)
        return out

    def values(self) -> dict:
        return {p.name: getattr(self, p.name) for p in self.params()}

    @classmethod
    def describe(cls) -> dict:
        return {"name": cls.name, "description": cls.description, "hidden": cls.hidden,
                "params": [p.describe() for p in cls.params()]}

    def plan(self, cell, drone, ctx):  # pragma: no cover - plugins implement
        raise NotImplementedError


REGISTRY: dict[str, type[MissionType]] = {}


def _register_module(mod) -> None:
    from ..behaviors import BEHAVIORS, Behavior   # a plugin file may hold mission types and/or behaviors
    for _, obj in inspect.getmembers(mod, inspect.isclass):
        if obj.__module__ != mod.__name__:
            continue
        if issubclass(obj, MissionType) and obj is not MissionType:
            REGISTRY[obj.name] = obj
        elif issubclass(obj, Behavior) and obj is not Behavior:
            BEHAVIORS[obj.name] = obj


def load_plugins(extra_dirs: list[str] | None = None) -> dict[str, type[MissionType]]:
    pkg_dir = Path(__file__).parent
    names = {"grid_survey", "photo_grid", "waypoints"} | {info.name for info in pkgutil.iter_modules([str(pkg_dir)])}   # explicit list for frozen builds
    for name in sorted(names):
        _register_module(importlib.import_module(f"{__name__}.{name}"))
    for d in extra_dirs or []:
        if not Path(d).is_dir():
            continue
        for f in sorted(Path(d).glob("*.py")):
            spec = importlib.util.spec_from_file_location(f"swarmctl_user_{f.stem}", f)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            _register_module(mod)
    return REGISTRY
