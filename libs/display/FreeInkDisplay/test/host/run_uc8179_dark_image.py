#!/usr/bin/env python3
"""UC8179 pictures on a dark page: plane fold, hold LUT, balance and exit paint (test_uc8179_dark_image.cpp)."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
LIB = HERE.parents[1]
with tempfile.TemporaryDirectory(prefix="freeink-uc8179-dark-") as directory:
    root = Path(directory)
    shutil.copytree(LIB / "src", root / "src")
    shutil.copytree(LIB / "include", root / "include")
    shutil.copytree(HERE / "pro_stubs", root, dirs_exist_ok=True)
    shutil.copy2(HERE / "pro_stubs/EpdBus.h", root / "src/bus/EpdBus.h")  # recording bus
    exe = root / "test"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Wno-unused-parameter",
                    "-Wno-unused-function", "-Wno-unused-variable", "-DBOARD_HAS_PSRAM=1", "-DARDUINO=1",
                    "-DFREEINK_DRIVER_UC8179=1", "-DEINK_DISPLAY_SINGLE_BUFFER_MODE=1", f"-I{root}",
                    f"-I{root / 'include'}", f"-I{root / 'src'}", str(HERE / "test_uc8179_dark_image.cpp"),
                    str(root / "src/FreeInkDisplay.cpp"), str(root / "src/driver/Uc8179Driver.cpp"),
                    str(root / "src/driver/Ssd1677Driver.cpp"), str(root / "src/driver/Uc8279X4Driver.cpp"),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
