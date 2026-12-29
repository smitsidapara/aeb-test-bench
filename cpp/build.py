"""Build the C++ state machine as a Python module, next to this file.

Uses g++ on Linux if there is one. Otherwise, and on Windows, it uses the compiler in
the ziglang package, so nothing has to be installed on the system.

python cpp/build.py
"""
import shutil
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
    compiler = ["g++"] if shutil.which("g++") else [sys.executable, "-m", "ziglang", "c++"]
    command = [*compiler, "-fPIC", "-fvisibility=hidden", *command]
subprocess.run(command, check=True)
print(f"Built {target}")
