#!/usr/bin/env python3
"""holdPowerRails() must not let a held power latch dip at a deep-sleep wake."""
from pathlib import Path
import os
import subprocess
import tempfile

here = Path(__file__).resolve().parent
hardware = here.parents[2]

with tempfile.TemporaryDirectory(prefix="power-latch-") as temporary:
    exe = Path(temporary) / "power_latch"
    for device in ("X4PRO", "X4CLASSIC", "STICKY"):
        subprocess.run([os.environ.get("CXX", "c++"), "-std=c++20", "-Wall", "-Wextra",
                        f"-DFREEINK_DEVICE_{device}=1", "-I", str(hardware / "XteinkDetect/test/host/stubs"),
                        "-I", str(hardware / "BoardConfig/include"), str(here / "power_latch_test.cpp"),
                        "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
