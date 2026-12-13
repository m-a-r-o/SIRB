# PyInstaller build file. From the repository root run:
#     pyinstaller packaging/swarmctl.spec
# The result is the folder dist/swarmctl/: run swarmctl.exe (Windows) or swarmctl inside it.
# No Python needed. A folder rather than one self-unpacking file: it starts faster and
# antivirus programs (Microsoft Defender in particular) are far less likely to flag it.
import os
import sys
import tomllib
from PyInstaller.utils.hooks import collect_submodules, copy_metadata

ROOT = os.path.abspath(os.path.join(SPECPATH, ".."))
PKG = os.path.join(ROOT, "swarmctl")

datas = [
    (os.path.join(PKG, "web"), "swarmctl/web"),
    (os.path.join(PKG, "sitl"), "swarmctl/sitl"),
] + copy_metadata("swarmctl")       # so the app knows its own version
hidden = (collect_submodules("swarmctl")
          + ["pymavlink.dialects.v20.ardupilotmega", "pymavlink.dialects.v20.common",
             "serial.tools.list_ports"])

with open(os.path.join(ROOT, "pyproject.toml"), "rb") as f:
    VERSION = tomllib.load(f)["project"]["version"]

version_file = None
if sys.platform == "win32":                     # publisher details shown in the file's Properties
    nums = [int(x) for x in (VERSION.split(".") + ["0"] * 4)[:4]]
    version_file = os.path.join(SPECPATH, "build_version_info.txt")
    with open(version_file, "w", encoding="utf-8") as f:
        f.write(f"""VSVersionInfo(
  ffi=FixedFileInfo(filevers={tuple(nums)}, prodvers={tuple(nums)}),
  kids=[StringFileInfo([StringTable('040904B0', [
    StringStruct('CompanyName', 'SIRB'),
    StringStruct('FileDescription', 'SIRB swarm ground control'),
    StringStruct('FileVersion', '{VERSION}'),
    StringStruct('InternalName', 'swarmctl'),
    StringStruct('OriginalFilename', 'swarmctl.exe'),
    StringStruct('ProductName', 'SIRB swarmctl'),
    StringStruct('ProductVersion', '{VERSION}')])]),
    VarFileInfo([VarStruct('Translation', [1033, 1200])])])
""")

a = Analysis([os.path.join(SPECPATH, "run_swarmctl.py")], pathex=[ROOT], datas=datas,
             hiddenimports=hidden,
             excludes=["tkinter", "matplotlib", "IPython", "pytest", "PyQt5", "PySide6", "lxml"])
pyz = PYZ(a.pure)
exe = EXE(pyz, a.scripts, [], exclude_binaries=True, name="swarmctl", console=True, upx=False,
          version=version_file)
coll = COLLECT(exe, a.binaries, a.datas, name="swarmctl", upx=False)
