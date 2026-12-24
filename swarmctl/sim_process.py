"""Autopilot processes of simulated fleets that outlived the SIRB that started them.

Closing SIRB's console window or a crash ends SIRB without a chance to stop its ArduPilot SITL
processes. They keep sending to the same UDP port, so the next SIRB shows them as drones. Two defences:
  * on Windows the processes are put in a job object, which Windows ends together with SIRB;
  * leftovers are found by their command line, which names a file in SIRB's own data folder, so no
    other program's simulator is ever matched.
"""
from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import time
from pathlib import Path

_PS = ("[Console]::OutputEncoding=[Text.Encoding]::UTF8; Get-CimInstance Win32_Process | "
       "Select-Object ProcessId,ParentProcessId,CommandLine | ConvertTo-Json -Compress")


def _processes() -> dict[int, tuple[int, str]]:
    """pid -> (parent pid, command line) of everything running that we may look at."""
    out = {}
    if os.name == "nt":
        raw = subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-Command", _PS], capture_output=True,
                             timeout=30, check=True, creationflags=subprocess.CREATE_NO_WINDOW).stdout
        for p in json.loads(raw.decode("utf-8-sig", errors="replace")):
            out[p["ProcessId"]] = (p["ParentProcessId"] or 0, p["CommandLine"] or "")
        return out
    raw = subprocess.run(["ps", "-axww", "-o", "pid=,ppid=,command="], capture_output=True, timeout=15, check=True).stdout
    for line in raw.decode(errors="replace").splitlines():
        pid, ppid, *cmd = line.split(None, 2)
        out[int(pid)] = (int(ppid), cmd[0] if cmd else "")
    return out


def find_leftovers(base: Path, procs: dict[int, tuple[int, str]] | None = None) -> dict[int, int]:
    """pid -> drone number of the autopilots started from data folder `base` whose SIRB is gone.
    Those of another SIRB that is still running are left out."""
    procs = _processes() if procs is None else procs
    ours = re.compile(re.escape(str(base)) + r"[\\/]drone(\d+)[\\/]swarm\.parm", re.I if os.name == "nt" else 0)
    drones = {pid: int(m[1]) for pid, (_, cmd) in procs.items() if (m := ours.search(cmd))}
    out = {}
    for pid, n in drones.items():
        parent, seen = procs[pid][0], {pid}
        while parent in drones and parent not in seen:      # an autopilot that restarted itself
            seen.add(parent)
            parent = procs[parent][0]
        if parent != os.getpid() and "swarmctl" in procs.get(parent, (0, ""))[1].lower():
            continue
        out[pid] = n
    return out


def end_leftovers(base: Path, keep=()) -> tuple[set[int], list[str]]:
    """End leftover autopilots, except process ids in `keep`. Returns the drone numbers, and what went wrong."""
    try:
        found = {pid: n for pid, n in find_leftovers(base).items() if pid not in keep}
    except Exception as e:
        return set(), [f"could not look for simulated drones left running: {e}"]
    if not found:
        return set(), []
    errors = {}

    def end(pid, sig):
        try:
            os.kill(pid, sig)
        except ProcessLookupError:
            pass
        except OSError as e:
            errors[pid] = f"could not end simulated drone {found[pid]} (process {pid}): {e}"
    for pid in found:
        end(pid, signal.SIGTERM)                # on Windows this ends the process at once
    if os.name != "nt":
        end_by = time.monotonic() + 3
        left = set(found)
        while left and time.monotonic() < end_by:
            time.sleep(0.1)
            left &= set(find_leftovers(base))
        for pid in left:
            end(pid, signal.SIGKILL)
    return {n for pid, n in found.items() if pid not in errors}, list(errors.values())


class KillWithUs:
    """A Windows job object that ends its processes when SIRB ends, however it ends. Does nothing elsewhere."""

    def __init__(self):
        self._job = None
        if os.name != "nt":
            return
        import ctypes
        from ctypes import wintypes as w

        class Basic(ctypes.Structure):
            _fields_ = [("PerProcessUserTimeLimit", w.LARGE_INTEGER), ("PerJobUserTimeLimit", w.LARGE_INTEGER),
                        ("LimitFlags", w.DWORD), ("MinimumWorkingSetSize", ctypes.c_size_t),
                        ("MaximumWorkingSetSize", ctypes.c_size_t), ("ActiveProcessLimit", w.DWORD),
                        ("Affinity", ctypes.c_size_t), ("PriorityClass", w.DWORD), ("SchedulingClass", w.DWORD)]

        class Extended(ctypes.Structure):
            _fields_ = [("Basic", Basic), ("IoInfo", ctypes.c_ulonglong * 6), ("ProcessMemoryLimit", ctypes.c_size_t),
                        ("JobMemoryLimit", ctypes.c_size_t), ("PeakProcessMemoryUsed", ctypes.c_size_t),
                        ("PeakJobMemoryUsed", ctypes.c_size_t)]
        k = ctypes.WinDLL("kernel32", use_last_error=True)
        k.CreateJobObjectW.restype, k.CreateJobObjectW.argtypes = w.HANDLE, [w.LPVOID, w.LPCWSTR]
        k.SetInformationJobObject.argtypes = [w.HANDLE, ctypes.c_int, w.LPVOID, w.DWORD]
        k.AssignProcessToJobObject.argtypes = [w.HANDLE, w.HANDLE]
        limits = Extended()
        limits.Basic.LimitFlags = 0x2000                      # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
        job = k.CreateJobObjectW(None, None)
        if job and k.SetInformationJobObject(job, 9, ctypes.byref(limits), ctypes.sizeof(limits)):
            self._job, self._k = job, k                       # the handle stays open until SIRB ends

    def add(self, proc: subprocess.Popen) -> bool:
        return bool(self._job and self._k.AssignProcessToJobObject(self._job, int(proc._handle)))
