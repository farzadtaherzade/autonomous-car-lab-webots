# Building the C++ controller

The C++ port lives in `cpp/` and writes its Webots executable into
`controllers/line_follower_cpp/`. The Python controller and the tracked world
are left untouched. See [`CPP_VS_PYTHON.md`](CPP_VS_PYTHON.md) for the
comparison report.

## Prerequisites

- Webots R2027a (MinGW UCRT compiler under `msys64/ucrt64/bin`).
- CMake 3.28+ and Ninja (install into the venv if needed):

  ```bash
  uv pip install --python .venv/Scripts/python.exe cmake==3.31.6 ninja==1.13.0
  ```

- Eigen 3.3.7 and nlohmann/json 3.12 (fetched by CMake, or installed via vcpkg).
- OpenCV C++ — **not needed** for the classical runtime, the tests, or
  `run_report`. It is only required to enable the reserved YOLO/tools options
  (`-DLAB_BUILD_YOLO=ON`, `-DLAB_BUILD_TOOLS=ON`), which are off by default.

## Configure and build (classical runtime + tests + run_report)

```powershell
.venv\Scripts\cmake.exe -S cpp -B cpp/build -G Ninja `
  -DCMAKE_MAKE_PROGRAM="$PWD\.venv\Scripts\ninja.exe" `
  -DCMAKE_CXX_COMPILER="C:/Program Files/Webots/msys64/ucrt64/bin/g++.exe" `
  -DCMAKE_C_COMPILER="C:/Program Files/Webots/msys64/ucrt64/bin/gcc.exe" `
  -DWEBOTS_HOME="C:/Program Files/Webots" `
  -DCMAKE_BUILD_TYPE=Release -DLAB_BUILD_TESTS=ON -DLAB_BUILD_RUN_REPORT=ON
.venv\Scripts\cmake.exe --build cpp/build
```

`Release` (`-O3 -DNDEBUG`) is required for representative timings; the default
empty build type is unoptimised and roughly 4x slower in the perception loop.

## Switch Webots to C++ (temporary world)

```powershell
.venv\Scripts\cmake.exe -P cpp/cmake/make_cpp_world.cmake
```

Then open `worlds/test_track_cpp.wbt`. The generated world is gitignored.

## Headless validation

```powershell
$env:LINE_FOLLOWER_ARGS = "--max-steps 200 --tag cppcheck"
$env:PATH = "$PWD\.venv\Scripts;C:\Program Files\Webots\msys64\ucrt64\bin;$env:PATH"
& "C:\Program Files\Webots\msys64\ucrt64\bin\webotsw.exe" --mode=fast --batch --stdout --stderr worlds\test_track_cpp.wbt
```

## Tests and tools

```powershell
.venv\Scripts\ctest.exe --test-dir cpp/build --output-on-failure
cpp\build\run_report.exe logs\<run-dir>
```

`run_report` regenerates `report.md`/`report.json` from a run directory with
the same metric keys as the Python implementation (timing/RSS fields excluded
from parity by design). `LAB_BUILD_TOOLS=ON` additionally builds the reserved
`build_world`, `verify_perception` and `demo_line_detection` targets and
requires OpenCV; see the comparison report for their status.

If Webots C++ ABI symbols fail, configure with `-DLAB_WEBOTS_API=C`; the
algorithm layer is isolated behind `webots_iface.hpp`.
