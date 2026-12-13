"""SIRB swarmctl: ground control for ArduPilot quadcopter swarms."""
try:
    from importlib.metadata import version as _v
    __version__ = _v("swarmctl")
except Exception:          # frozen executable without package metadata
    __version__ = "0.0.0"
