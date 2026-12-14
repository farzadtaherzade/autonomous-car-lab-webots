# C++ vs Python: line-follower comparison

This report compares the original Python controller
(`controllers/line_follower/`) with the C++ port (`cpp/`,
`controllers/line_follower_cpp/`). The parity contract is **behaviour + logs**:
same `frames.jsonl`/`run.json` field names and numeric outputs within fixed
tolerances; timing and RSS fields are excluded from parity because they are
inherently run-dependent.

## 1. Scope and parity contract

| Area | Python | C++ | Status |
| --- | --- | --- | --- |
| Camera decode, calibration, start guard | yes | yes | parity |
| Camera enhancement (CLAHE + unsharp, 640x480) | yes | yes | parity (golden test, exact to 1 gray level) |
| Bird's-eye warp + luminance | yes | yes | parity (golden test) |
| EM line model, centre points, IRLS fit | yes | yes | parity (golden test) |
| Pure-pursuit control | yes | yes | parity (headless RMS identical) |
| Course projection, `frames.jsonl`/`run.json`/`summary.md` | yes | yes | parity (27 fields) |
| `report.md`/`report.json` + `run_report` tool | yes | yes | parity (deep-diff clean except timing/RSS) |
| Webots HUD (Supervisor labels) | yes | yes | implemented; GUI-only, not verified headless |
| Live camera viewer (raw/enhanced/mask panels, grid + crosshair, overlays) | yes (OpenCV GUI) | no | **not ported** (no OpenCV C++ GUI on this machine); detection/status/timing are on the Webots HUD in both |
| YOLO segmentation inference | yes (PyTorch/Ultralytics, CUDA) | yes (ONNX Runtime CPU) | parity verified (offline + 200-step Webots) |
| YOLO training, synthetic dataset generation, live-frame gate | yes | no | stays Python by design |
| `build_world`, `verify_perception`, `demo_line_detection` tools | yes | reserved (`LAB_BUILD_TOOLS`) | **not built** — OpenCV C++ ABI blocker |

The default `SIM_DETECTOR_DEFAULT=classical`, so the shipped C++ controller
drives identically to Python for normal runs. `--detector yolo` works when the
controller is built with `-DLAB_BUILD_YOLO=ON` (requires the ONNX Runtime
package and `cpp/models/line_yolov8n_seg.onnx`); without it the controller
exits with a clear message instead of silently falling back.

## 2. Architecture

Module mapping (same names as Python):

| Python | C++ | Notes |
| --- | --- | --- |
| `config.py` | `lab::Config` | `.env` parser, `*_` prefix precedence, typed getters |
| `params.py` | `lab::Params` structs | POD groups; loaded once at startup |
| `camera_enhance.py` | `lab::enhanceFrame` | hand-written CLAHE + unsharp, float32 LUT, identical arithmetic order |
| `yolo_perception.py` | `lab::Yolo` + `lab::perceiveYolo` | ONNX Runtime C API + hand-written letterbox/decode/NMS/mask (no OpenCV C++ ABI dependency) |
| `track.py` | `lab::Course` | `fromJson`, `project(x,z)`; same `argmin` tie order |
| `perception.Birdseye` | `lab::Birdseye` | precomputed `u0/u1/v0/v1/du/dv/valid`, bilinear gather |
| `perception.line_posterior` | `lab::linePosterior` | EM, log-sum-exp, percentile init |
| `perception.centre_points/fit_path` | `lab::centrePoints/fitPath` | weighted centres + IRLS quadratic (Eigen 3x3 solve) |
| `control.py` | `lab::command` | logistic speed gate, pure pursuit, same limits |
| `calibration.py` | `lab::measure/displayMeta` | mount measure, axis conventions |
| `logger.py` | `lab::RunLogger` | run dir, 27-field JSONL, `run.json`, `summary.md` |
| `report.py` | `lab::collectReport/writeReport` | streaming-equivalent metrics, same keys |
| `hud.py` | `lab::Hud` | `setLabel` IDs 10-17, disabled on error |
| `line_follower.py` | `app/line_follower_main.cpp` | CLI/`LINE_FOLLOWER_ARGS`, guard, capture PPM, reset |

Webots is isolated behind `webots_iface.hpp` (`lab::WebotsApi`). The C++ API is
used by default; `-DLAB_WEBOTS_API=C` selects the C API if ABI symbols fail
(`CppController.dll` vs `Controller.dll`). The controller executable is copied
to `controllers/line_follower_cpp/` by a `POST_BUILD` step; the Python world
still names `controller "line_follower"`, and testing uses the generated
`worlds/test_track_cpp.wbt` (gitignored) so the tracked world is never edited.

## 3. Performance

Method: headless `--mode=fast --batch`, 200 steps, same world, same
`--max-steps`. C++ built `Release` (`-O3 -DNDEBUG`); Python run in the project
venv. Build type matters: an empty `CMAKE_BUILD_TYPE` (no flags) made the C++
vision pass ~4x slower (57 ms) than the optimised build (12 ms).

| Metric (`report.json`) | Python | C++ (Release) | Delta |
| --- | --- | --- | --- |
| vision_ms mean | 13.9255 | 11.9679 | -14% |
| vision_ms median | 13.6385 | 11.9295 | -13% |
| vision_ms p95 | 15.8565 | 13.4092 | -15% |
| vision_ms max | 40.384 | 17.559 | -57% |
| control_period_ms mean | 25.9931 | 18.9688 | -27% |
| control_hz | 38.47 | 52.72 | +37% |
| vision_fps | 71.81 | 83.56 | +16% |
| process RSS (mean) | 46.30 MB | not recorded | C++ does not sample RSS |

Those figures are for the **classical** detector without enhancement (the
original baseline). With camera enhancement enabled (the new default) over
200 steps: C++ `enhance_ms` mean **26.2 ms**, Python **47.5 ms**; the enhanced
RMS cross-track is **6.263 mm in both**, with every tracked field (conf,
coverage, residual, fit error, progress, mu, clahe_delta, sharpness) matching
to its rounding unit.

YOLO detection timing (200 steps, first 60 for CPU Python): C++ ONNX Runtime
CPU `infer_ms` mean **53.3 ms**, Python CUDA **25.6 ms**, Python CPU **40.9 ms**.
The C++ YOLO path is CPU-only by design (ONNX Runtime C API); Python uses CUDA
when available. Warm-up: C++ ~56 ms (ORT CPU) vs Python ~8.2 s (CUDA init) or
~6.6 s (CPU). `det_conf`/`mask_px` means match to 3 decimals across both
runtimes (0.863 vs 0.863; 26529 vs 26530 px).

Caveats: `control_period_ms` includes Webots `step()` wall time and scheduler
noise, so it is not a pure controller cost. The C++ binary is ~0.9 MB for the
classical build; the Python interpreter + NumPy stack uses ~46 MB RSS. The
enhancement is deliberately bit-exact between Python and C++ at the cost of
Python speed (~47 ms/frame in the venv); the operator can disable it with
`ENHANCE_ENABLED=false` to restore the original timings.

## 4. Syntax and structure differences

- **Data**: Python dicts (`fit["a"]`) become typed structs (`fit.a`); a typo is
  a compile error instead of a runtime `KeyError`. JSON is built with
  `nlohmann::ordered_json`, giving the same key order as the Python writer.
- **Vector math**: NumPy broadcasting (`design * w[:, None]`) becomes explicit
  Eigen expressions; the IRLS 3x3 normal equations are a partial-pivot LU
  solve instead of `np.linalg.solve`. The EM E-step loops are scalar `double`
  loops with the same `EPS=1e-6` staging.
- **Numeric staging**: BEV and luminance stay `float32` (Eigen `MatrixXf`);
  EM, fit and control promote to `double`. Python rounds log fields at write
  time (half-to-even); C++ replicates this with `std::nearbyint`.
- **Errors**: C++ throws `std::exception` from fixtures/JSON and catches at
  `main`; Python raises `KeyError`/`JSONDecodeError` inline. Webots API
  failures (missing device/node) are null-guarded instead of raising.
- **CLI**: both accept Webots controller args plus `LINE_FOLLOWER_ARGS`;
  unknown options are ignored in both.

## 5. Memory management

- Python: NumPy arrays are reference-counted; the logger streams records to
  disk so a 500k-step run stays bounded. The report builder streams
  `frames.jsonl` line-by-line for the same reason.
- C++: RAII throughout (`std::vector`, `std::unique_ptr`-style ownership in
  `WebotsApi`, `std::ofstream` members). The perception pass allocates a fresh
  `bev_rgb`/`posterior` pair per frame (~100x120 floats, trivial); no pooling
  is needed at 20-80 Hz. The report reader loads columns into memory (same
  trade-off as the Python `_values` path) — acceptable for lab runs, but a
  500k-record run uses more RAM than the streaming Python version.
- One real bug class found during the port: reusing the EM `logp` buffer for
  the full grid without resizing (fixed by a separate `grid_logp`), and the
  row-major/column-major posterior mismatch in the golden test (Python
  row-major vs Eigen column-major), which produced a spurious ~1.0 delta.

## 6. Parity results

Golden fixtures (`tools/dump_golden.py` → `cpp/tests/fixtures/`, generated
from 5 synthetic scenes) compare the C++ enhancement + `perceive()` against
frozen Python outputs. The harness feeds the **raw** frame to both sides: each
implementation enhances it with its own code, then perceives — so the test
proves the two enhancement implementations agree as well as the perception
chain:

| Check | Tolerance | Worst observed |
| --- | --- | --- |
| posterior max abs delta | 5e-4 | 1.5e-4 |
| fit `a`, `b` | 1e-5 | 5.5e-7 |
| fit `c` | 1e-6 m | 8.2e-8 m |
| residual | 1e-6 m | < 1e-8 m |
| confidence | 1e-4 | 4.0e-8 |
| 5 golden cases | 0 failures | all PASS |

Offline YOLO parity (`tools/check_yolo_parity.py` → `cpp/build/yolo_parity`,
straight + curved synthetic frames): `det_conf` within **4e-4**, `mask_px`
within 120 px, fit confidence within **4e-4**; per-pixel mask agreement is
>99.9% (ORT conv vs torch differ in the last bits, flipping a handful of
boundary pixels). Mean-absolute and flip-count gates are used instead of a
max-pixel gate for this reason.

Headless Webots (200 steps, same start): classical RMS cross-track **4.644 mm**
in both implementations pre-enhancement and **6.263 mm** in both after
enhancement; `report.json` deep-diffs clean except timing/RSS (excluded) and
`run.directory`; `cross_track_mm.mean` differs by 1e-4 mm (float rounding
order). A 200-step `--detector yolo` run on each side had 100% detection rate,
mean `det_conf` 0.863 in both and mean `mask_px` within 1 px. `run_report`
regenerating a Python run directory reproduces the Python `report.json`
except the same two last-digit fields and the `detection None` vs
`not recorded` wording in `report.md`.

## 7. Trade-offs and limitations

- **YOLO/GPU**: Python trains and runs YOLOv8-seg on CUDA; C++ runs the same
  weights exported to ONNX on CPU via ONNX Runtime's C API. Detection outputs
  match, but CUDA remains faster (~26 ms vs ~53 ms per frame). The ONNX export
  (`cpp/models/line_yolov8n_seg.onnx`, gitignored) is produced from the tracked
  `.pt` with opset 11/dynamic axes. OpenCV DNN was deliberately dropped: the
  official Windows OpenCV import library is MSVC-built and cannot link against
  the Webots MinGW toolchain. Training stays Python.
- **Viewer**: the OpenCV live window (raw/enhanced/mask panels, grid and
  crosshair) is not ported; the Webots HUD and console banner carry detection
  numbers, camera status, program identity and timing stats in both.
- **Build complexity**: the classical C++ build needs CMake/Ninja +
  FetchContent (Eigen, JSON) and a Webots-matched MinGW; Python needs only the
  venv. The YOLO build additionally needs the ONNX Runtime package
  (`build_tools/onnxruntime-win-x64-*/`, gitignored). MinGW ABI mismatches
  against `CppController.dll` are the main fragility (mitigated by the C API
  fallback). The `-D_stdcall=__stdcall` compile define is required because the
  ORT header uses MSVC's `_stdcall` spelling (applied automatically by CMake).
- **Determinism**: EM/IRLS results match to ~1e-7; timing/RSS are
  non-deterministic in both implementations and excluded from parity.
- **RNG parity**: synthetic-scene noise (NumPy PCG64) is not reproduced
  bit-exactly in any future C++ `verify_perception`; tests must use fixtures
  instead of re-rendering.

## 8. Reproduction

```powershell
# Build + golden test (classical)
.venv\Scripts\cmake.exe -S cpp -B cpp/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DLAB_BUILD_TESTS=ON -DLAB_BUILD_RUN_REPORT=ON ...
.venv\Scripts\cmake.exe --build cpp/build
cpp\build\test_perception.exe cpp\tests\fixtures

# Regenerate goldens after a perception/enhancement change
.venv\Scripts\python.exe tools\dump_golden.py

# YOLO build (needs ORT under build_tools/, ONNX model under cpp/models/)
.venv\Scripts\cmake.exe -S cpp -B cpp/build -DLAB_BUILD_YOLO=ON ...
cpp\build\yolo_parity.exe cpp\models\line_yolov8n_seg.onnx <frame.ppm> <prefix>
.venv\Scripts\python.exe tools\check_yolo_parity.py

# Headless parity (200 steps, both controllers)
.venv\Scripts\cmake.exe -P cpp/cmake/make_cpp_world.cmake
$env:LINE_FOLLOWER_ARGS = "--max-steps 200 --tag cppcheck"
& "C:\Program Files\Webots\msys64\ucrt64\bin\webotsw.exe" --mode=fast --batch worlds\test_track_cpp.wbt
$env:LINE_FOLLOWER_ARGS = "--max-steps 200 --tag pycheck"
& "C:\Program Files\Webots\msys64\ucrt64\bin\webotsw.exe" --mode=fast --batch worlds\test_track.wbt
```

Full Course runs (`--max-steps 1500`) were not completed in this comparison;
the 200-step runs above are the parity evidence. The C++ live Viewer and the
Phase-3 tools (`build_world`, `verify_perception`, `demo_line_detection`)
remain Python-only.
