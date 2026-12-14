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
- ONNX Runtime — **only** for `-DLAB_BUILD_YOLO=ON`. Download the official
  Windows x64 package (e.g. `onnxruntime-win-x64-1.19.2.zip`) from the
  microsoft/onnxruntime releases and unpack it under `build_tools/`, or set
  `ONNXRUNTIME_DIR` to its root. Its C API links cleanly from MinGW (the
  OpenCV DNN alternative does not: the official Windows OpenCV import library
  is MSVC-built). The ONNX model lives at
  `cpp/models/line_yolov8n_seg.onnx` (gitignored; exported from the tracked
  `.pt` with opset 11/dynamic axes). Copy `onnxruntime.dll` and
  `onnxruntime_providers_shared.dll` next to the controller `.exe` before
  running in Webots.
- OpenCV C++ — **not needed** for the classical runtime, the tests,
  `run_report`, or the YOLO path. It is only required by the reserved
  `-DLAB_BUILD_TOOLS=ON` tools, which are off by default.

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

## Enable YOLO inference

Add `-DLAB_BUILD_YOLO=ON` to the configure command above. This builds
`src/yolo.cpp` + `src/yolo_perception.cpp` into the controller and adds the
`yolo_parity` offline test. The build automatically defines
`LAB_HAS_ONNXRUNTIME`, `_stdcall=__stdcall` (ORT header portability) and links
`onnxruntime.lib`. Then run with `--detector yolo`:

```powershell
$env:LINE_FOLLOWER_ARGS = "--max-steps 200 --detector yolo --tag cppyolo"
& "C:\Program Files\Webots\msys64\ucrt64\bin\webotsw.exe" --mode=fast --batch --stdout --stderr worlds\test_track_cpp.wbt
```

`--model` accepts a `.pt` path (the sibling `.onnx` is used) or an `.onnx`
path directly. Without a YOLO build, `--detector yolo` prints a clear error
instead of silently falling back.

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

Camera enhancement (CLAHE + unsharp) is on by default in both controllers and
feeds perception and the viewer. Tune or disable it through `.env`:
`ENHANCE_ENABLED`, `ENHANCE_CLIP_LIMIT` (default 2.0), `ENHANCE_TILES_X/Y`
(8/6), `ENHANCE_UNSHARP_AMOUNT` (0.6), `ENHANCE_UNSHARP_SIGMA` (1.0),
`ENHANCE_UNSHARP_RADIUS` (3). Viewer-only options include `VIEW_SHOW_GRID` and
`VIEW_SHOW_ENHANCED`. Detection numbers, camera status, program identity and
timing stats are drawn on the Webots HUD in both languages.

If Webots C++ ABI symbols fail, configure with `-DLAB_WEBOTS_API=C`; the
algorithm layer is isolated behind `webots_iface.hpp`.
