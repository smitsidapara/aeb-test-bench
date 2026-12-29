"""Build the C++ state machine as a Python module, next to this file.

Uses g++ on Linux, and on Windows the compiler in the ziglang package, so that
the Visual Studio Build Tools are not needed.

python cpp/build.py
"""
import subprocess
import sys
import sysconfig
from pathlib import Path

import pybind11

HERE = Path(__file__).parent
target = HERE / ("aeb_cpp" + sysconfig.get_config_var("EXT_SUFFIX"))
command = ["-std=c++17", "-O2", "-Wall", "-shared", str(HERE / "bindings.cpp"), "-o", str(target),
           "-I", pybind11.get_include(), "-I", sysconfig.get_paths()["include"]]
if sys.platform == "win32":
    libs = Path(sys.base_prefix) / "libs" / f"python{sys.version_info.major}{sys.version_info.minor}.lib"
    command = [sys.executable, "-m", "ziglang", "c++", "-target", "x86_64-windows-gnu", *command, str(libs)]
else:
    command = ["g++", "-fPIC", "-fvisibility=hidden", *command]
subprocess.run(command, check=True)
print(f"Built {target}")
