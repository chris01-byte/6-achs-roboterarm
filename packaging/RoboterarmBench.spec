# -*- mode: python ; coding: utf-8 -*-

import sys
from pathlib import Path

from PyInstaller.utils.hooks import collect_submodules


PROJECT_ROOT = Path(SPECPATH).parent
HOST_DIR = PROJECT_ROOT / "host"
ICON_PATH = PROJECT_ROOT / "packaging" / "roboterarm-bench.ico"

hidden_imports = (
    collect_submodules("pymodbus.client")
    + collect_submodules("pymodbus.framer")
    + collect_submodules("serial")
)

a = Analysis(
    [str(HOST_DIR / "bench_gui.py")],
    pathex=[str(HOST_DIR)],
    binaries=[],
    datas=[(str(HOST_DIR / "robot_config.yaml"), ".")],
    hiddenimports=hidden_imports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
    optimize=0,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="RoboterarmBench",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    upx_exclude=[],
    runtime_tmpdir=None,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon=str(ICON_PATH) if sys.platform == "win32" and ICON_PATH.exists() else None,
)
