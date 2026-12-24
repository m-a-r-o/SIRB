"""Stands in for an ArduCopter SITL build in tests: takes the same arguments, flies one fake drone."""
import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
from swarmctl.simulator import run  # noqa: E402

arg = {k: sys.argv[i + 1] for i, k in enumerate(sys.argv[:-1]) if k.startswith("--")}
lat, lon = map(float, arg["--home"].split(",")[:2])
Path("eeprom.bin").touch()
asyncio.run(run(1, [("127.0.0.1", int(arg["--serial0"].rsplit(":", 1)[1]))], lat, lon, 1, start_sysid=int(arg["--sysid"])))
