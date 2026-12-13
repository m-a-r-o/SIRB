# PyInstaller build file. From the repository root run:
#     pyinstaller packaging/swarmctl.spec
# The result is dist/swarmctl (dist/swarmctl.exe on Windows): one file, no Python needed.
import os
from PyInstaller.utils.hooks import collect_submodules

ROOT = os.path.abspath(os.path.join(SPECPATH, ".."))
PKG = os.path.join(ROOT, "swarmctl")

datas = [
    (os.path.join(PKG, "web"), "swarmctl/web"),
    (os.path.join(PKG, "sitl"), "swarmctl/sitl"),
]
hidden = (collect_submodules("swarmctl")
          + ["pymavlink.dialects.v20.ardupilotmega", "pymavlink.dialects.v20.common",
             "serial.tools.list_ports"])

a = Analysis([os.path.join(SPECPATH, "run_swarmctl.py")], pathex=[ROOT], datas=datas,
             hiddenimports=hidden,
             excludes=["tkinter", "matplotlib", "IPython", "pytest", "PyQt5", "PySide6", "lxml"])
pyz = PYZ(a.pure)
exe = EXE(pyz, a.scripts, a.binaries, a.datas, name="swarmctl", console=True, upx=False)
