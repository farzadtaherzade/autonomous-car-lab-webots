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
| Bird's-eye warp + luminance | yes | yes | parity (golden test) |
| EM line model, centre points, IRLS fit | yes | yes | parity (golden test) |
| Pure-pursuit control | yes | yes | parity (headless RMS identical) |
| Course projection, `frames.jsonl`/`run.json`/`summary.md` | yes | yes | parity (27 fields) |
| `report.md`/`report.json` + `run_report` tool | yes | yes | parity (deep-diff clean except timing/RSS) |
| Webots HUD (Supervisor labels) | yes | yes | implemented; GUI-only, not verified headless |
| OpenCV live viewer window | yes | no | **not ported** (no OpenCV C++ on this machine) |
| YOLO segmentation inference | yes (PyTorch/Ultralytics, CUDA) | reserved (`LAB_BUILD_YOLO`) | **not built** — needs OpenCV C++ + ONNX export |
| YOLO training, synthetic dataset generation, live-frame gate | yes | no | stays Python by design |
| `build_world`, `verify_perception`, `demo_line_detection` tools | yes | reserved (`LAB_BUILD_TOOLS`) | **not built** — same OpenCV blocker |

The default `SIM_DETECTOR_DEFAULT=classical`, so the shipped C++ controller
drives identically to Python for normal runs. `--detector yolo` is accepted by
the CLI but falls back with a warning when the YOLO build is disabled.

## 2. Architecture

Module mapping (same names as Python):

| Python | C++ | Notes |
| --- | --- | --- |
| `config.py` | `lab::Config` | `.env` parser, `*_` prefix precedence, typed getters |
| `params.py` | `lab::Params` structs | POD groups; loaded once at startup |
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

Caveats: `control_period_ms` includes Webots `step()` wall time and scheduler
noise, so it is not a pure controller cost. The C++ binary is ~0.9 MB
(Release) vs the Python interpreter + NumPy stack (~46 MB RSS at runtime).
No GPU path exists in C++: the Python YOLO backend runs on CUDA when
available, which is a feature the C++ port does not replicate (see §7).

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
from 5 synthetic scenes) compare the C++ `perceive()` against frozen Python
outputs:

| Check | Tolerance | Worst observed |
| --- | --- | --- |
| posterior max abs delta | 5e-4 | 2.4e-4 |
| fit `a`, `b` | 1e-5 | 2.2e-7 |
| fit `c` | 1e-6 m | 3.6e-8 m |
| residual | 1e-6 m | < 1e-8 m |
| confidence | 1e-4 | 4.3e-9 |

Headless Webots (200 steps, same start): RMS cross-track **4.644 mm** in both
implementations; `report.json` deep-diffs clean except timing/RSS (excluded)
and `run.directory`; `cross_track_mm.mean` differs by 1e-4 mm (float rounding
order). `run_report` regenerating a Python run directory reproduces the
Python `report.json` except the same two last-digit fields and the
`detection None` vs `not recorded` wording in `report.md`.

## 7. Trade-offs and limitations

- **YOLO/GPU**: Python trains and runs YOLOv8-seg on CUDA; C++ would run the
  exported ONNX graph on CPU via OpenCV DNN. That is a real capability and
  speed loss, accepted because the classical detector is the default and the
  project has no OpenCV C++ toolchain installed. Training stays Python.
- **Viewer**: the OpenCV live window is not ported; the Webots HUD and console
  banner carry the same program information.
- **Build complexity**: C++ needs CMake/Ninja + FetchContent (Eigen, JSON) and
  a Webots-matched MinGW; Python needs only the venv. MinGW ABI mismatches
  against `CppController.dll` are the main fragility (mitigated by the C API
  fallback).
- **Determinism**: EM/IRLS results match to ~1e-7; timing/RSS are
  non-deterministic in both implementations and excluded from parity.
- **RNG parity**: synthetic-scene noise (NumPy PCG64) is not reproduced
  bit-exactly in any future C++ `verify_perception`; tests must use fixtures
  instead of re-rendering.

## 8. Reproduction

```powershell
# Build + golden test
.venv\Scripts\cmake.exe -S cpp -B cpp/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DLAB_BUILD_TESTS=ON -DLAB_BUILD_RUN_REPORT=ON ...
.venv\Scripts\cmake.exe --build cpp/build
cpp\build\test_perception.exe cpp\tests\fixtures

# Headless parity (200 steps, both controllers)
.venv\Scripts\cmake.exe -P cpp/cmake/make_cpp_world.cmake
$env:LINE_FOLLOWER_ARGS = "--max-steps 200 --tag cppcheck"
& "C:\Program Files\Webots\msys64\ucrt64\bin\webotsw.exe" --mode=fast --batch worlds\test_track_cpp.wbt
```

Full Course runs (`--max-steps 1500`) were not completed in this comparison;
the 200-step runs above are the parity evidence.
