"""Launch N real ArduCopter SITL instances that send MAVLink to swarmctl.

    python tools/sitl_fleet.py --ardupilot ~/ardupilot --count 3

Each instance gets its own system ID (1..N), its own folder (for its
parameter storage) and a launch spot a few metres from the previous one. They
all send to UDP 127.0.0.1:14550 like WiFi bridges in client mode, so start
swarmctl with its default --udp 14550.

Build SITL first:  cd ardupilot && ./waf configure --board sitl && ./waf copter
"""
from __future__ import annotations

import argparse
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ardupilot", required=True, help="ArduPilot source folder with a SITL build")
    ap.add_argument("--count", type=int, default=3)
    ap.add_argument("--lat", type=float, default=-35.3632)
    ap.add_argument("--lon", type=float, default=149.1652)
    ap.add_argument("--spacing", type=float, default=6.0, help="metres between launch spots")
    ap.add_argument("--gcs", default="127.0.0.1:14550")
    ap.add_argument("--speedup", type=int, default=1)
    ap.add_argument("--workdir", default="sitl_runs")
    a = ap.parse_args()

    root = Path(a.ardupilot).expanduser().resolve()
    binary = root / "build/sitl/bin/arducopter"
    defaults = root / "Tools/autotest/default_params/copter.parm"
    if not binary.exists():
        sys.exit(f"No SITL build at {binary}. Run ./waf configure --board sitl && ./waf copter first.")

    procs = []
    for i in range(a.count):
        east = i * a.spacing
        lon = a.lon + math.degrees(east / (6378137.0 * math.cos(math.radians(a.lat))))
        wd = Path(a.workdir) / f"drone{i + 1}"
        wd.mkdir(parents=True, exist_ok=True)
        extra = wd / "swarm.parm"
        extra.write_text(f"SYSID_THISMAV {i + 1}\n")
        cmd = [str(binary), "--model", "+", "--speedup", str(a.speedup), "--instance", str(i),
               "--home", f"{a.lat},{lon},584,0", "--defaults", f"{defaults},{extra.resolve()}",
               "--sysid", str(i + 1), "--serial0", f"udpclient:{a.gcs}"]
        log = open(wd / "sitl.log", "w")
        procs.append(subprocess.Popen(cmd, cwd=wd, stdout=log, stderr=subprocess.STDOUT))
        print(f"drone {i + 1}: SITL instance {i}, log {wd / 'sitl.log'}")

    def stop(*_):
        for p in procs:
            p.terminate()
        sys.exit(0)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f"{a.count} SITL copters sending to {a.gcs}. Ctrl+C to stop.")
    while True:
        time.sleep(1)
        for i, p in enumerate(procs):
            if p.poll() is not None:
                print(f"drone {i + 1} exited with code {p.returncode}")
                stop()


if __name__ == "__main__":
    main()
