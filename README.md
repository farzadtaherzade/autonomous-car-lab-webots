# Autonomous Car Lab — Webots line follower

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](./LICENSE)

## ATLAS 30 · C++ urban driving

[Watch the 37-second run (MP4, 2.4×)](docs/media/atlas30/course.mp4) · [Guide and gallery](docs/ATLAS30.md) · [راهنمای فارسی](docs/URBAN.md)

[![ATLAS 30 approaching the tunnel with the camera and controller overlays visible](docs/media/atlas30/tunnel.jpg)](docs/media/atlas30/course.mp4)

Run `tools/urban full sign` to follow the four-wheel robot through intersections, a tunnel and a pedestrian crossing. Try `tools/urban left tag` to change the junction command. Run `tools/test-urban` for the 11 automated scenarios.

## Line follower

[Persian README](README_FA.md) · [Detailed Persian guide](docs/GUIDE_FA.md)

[C++ build](docs/CPP_BUILD.md) · [Python and C++ comparison](docs/CPP_VS_PYTHON.md) · [Persian technical deep dive](docs/DEEP_DIVE_FA.md)

A Webots R2027a controller that follows a 45 mm black centreline with one
forward camera and pure pursuit. Every frame is logged so a run can be audited
with measured speed, memory, detection and tracking numbers.

**Original test track:** the map is an open 15.36 m course (one traversal = one pass,
then the Supervisor resets the car). The final YOLO run reached **2 passes,
0 excursions, 100% detection and 38.6 mm RMS cross-track error**.

## Live circuit dashboard on Linux

After [setting up the controllers](docs/CONTROLLER_MONITORING.md), run `tools/car-lab dashboard` from the repository root. Choose **Start practice** to run Python and C++ side by side. Change the speed cap or look-ahead limit while driving and compare measured speed, tracking error and CPU usage before and after each change.

Choose **Run benchmark** for two sequential three-lap runs with fixed settings. The [dashboard guide](docs/CIRCUIT_DASHBOARD.md) covers controls, scoring, recorded results and CSV export.

## Start here

| Your goal | Go to |
| --- | --- |
| Just prove line detection works, without Webots | [Verify detection](#2-verify-detection-in-ten-seconds) |
| Drive the car in Webots | [Run the car](#3-run-the-car) |
| Run headless and inspect the report | [Headless run](#3-run-the-car) |
| Open the live camera/tracking window | [Live viewer](#3-run-the-car) |
| Retrain the YOLO model | [YOLO workflow](#6-yolo-workflow) |
| Understand the camera fix in detail | [Persian guide](docs/GUIDE_FA.md) |

### Linux controller comparison

[Setup, overlay readings and reproducible measurements](docs/CONTROLLER_MONITORING.md)

With Webots on PATH, set WEBOTS_HOME to its installation directory and install
numpy, opencv-python and psutil in .venv. Run one command at a time from the repo.

```bash
tools/car-lab python
tools/car-lab cpp
```

Both use the S-curve and classical detector without the extra viewer. The C++
launcher builds with CMake 3.28+ and a C++17 compiler. Install Eigen and
nlohmann-json or allow CMake to fetch them. Running without a language starts
Python with the live camera viewer.

The Webots overlay shows controller CPU (100% per logical core) and resident
memory in decimal MB. CPU updates about every half second of wall time.
The first sample shows -- while the interval fills. Each run records
`cpu_percent` and `rss_mb` in `logs/<run>/frames.jsonl`. Webots itself is excluded.

## 1. Setup

Install Webots R2027a and [uv](https://docs.astral.sh/uv/getting-started/installation/). Run these commands in PowerShell from the repository root.

```powershell
uv venv --python 3.11 .venv
uv pip install --python .venv/Scripts/python.exe numpy opencv-python psutil
if (-not (Test-Path .env)) { Copy-Item .env.example .env }
```

These packages cover the classical controller, viewer, and offline checks. The pinned `requirements.txt` records the original CUDA environment. Shell environment variables override `.env`.

## 2. Verify detection in ten seconds

This deterministic demo renders the same centreline on a black background and
on a white background, runs the real perception pipeline on both, and draws a
green dot at the detected line centroid.

```powershell
.venv\Scripts\python.exe tools\demo_line_detection.py --no-window
# add the live OpenCV window:
.venv\Scripts\python.exe tools\demo_line_detection.py
# test the YOLO backend:
.venv\Scripts\python.exe tools\demo_line_detection.py --detector yolo --no-window
```

Output: `logs/probe/line_detection_demo.png`. The top banner says `PASS` only
when both feeds find a centroid with confidence ≥ `VERIFY_MIN_CONFIDENCE`
(default `0.45`). Typical classical result: confidence `0.996` on both feeds.
The feeds are synthetic; Webots is not launched.

## 3. Run the car

### Webots GUI

Launch Webots from the same PowerShell session so the controller inherits the virtual environment path. Set `WEBOTS_HOME` to your installation directory if it differs from the default.

```powershell
if (-not $env:WEBOTS_HOME) { $env:WEBOTS_HOME = 'C:\Program Files\Webots' }
$webots = Join-Path $env:WEBOTS_HOME 'msys64\ucrt64\bin\webotsw.exe'
$env:PATH = "$PWD\.venv\Scripts;$(Split-Path $webots);$env:PATH"
$env:LINE_FOLLOWER_ARGS = "--viewer"
& $webots --mode=realtime worlds\s_curve.wbt
```

Press **Play** in Webots to start the long S-curve. To open the original course, use `worlds\test_track.wbt` in the launch command. Find the run directory in `logs/latest.txt`. It contains `frames.jsonl`, `run.json`, and the Markdown and JSON reports. Set `PATH_LOG_ROOT` to store runs elsewhere.

If you launch from the Start menu, set the Webots Python command in Preferences to the full path of `.venv/Scripts/python.exe`.

The tracked world is ready to run. Use `.venv/Scripts/python.exe tools/build_world.py` after changing track or camera settings. Use **File → Reload World** to start over. Saving during a run persists the current robot pose.

### Headless run

Run the PowerShell setup in the GUI section first to define `$webots` and set `PATH`.

```powershell
$env:LINE_FOLLOWER_ARGS = "--max-steps 200 --detector classical --tag demo"
& $webots --mode=fast --batch --stdout --stderr worlds\test_track.wbt
```

Webots sometimes stays alive after the controller finishes in `--batch` mode.
The report files are already written when that happens.

### Live camera report and overlays

![Live camera report with a green detection dot on the front camera, the detector input, and a white line mask on black](docs/images/live-camera-preview.png)

Example rendered from a synthetic camera frame using the classical EM detector.

Open `worlds/s_curve.wbt` for the **25.93 m track** with three lane changes. Click the
Webots 3D scene while it runs, then use **U/J** for speed, **I/K** for steering
look-ahead, **R** to reset the settings, and **T** to save the run report.
[S-curve guide, camera examples, and speed test](docs/S_CURVE_TEST.md)

The Python GUI command above opens **Autonomous Car - Vision Lab** as soon
as the controller processes its first frame. Add `--detector yolo` to its
`LINE_FOLLOWER_ARGS` to see the YOLO run. Set `VIEW_ENABLED=true` in `.env`
if you launch Webots from the Start menu.

- **Front camera** shows the grid, fitted path in amber, and a green dot on
  detected line evidence near the steering target.
- **Detector input** shows the frame used by perception. **Detected line**
  shows white detections on a black bird's-eye grid for either algorithm.
- **Live report** shows speed, wheel commands, progress, confidence, tracking
  offset, processing latency, camera angles, and YOLO inference when active.

With the report window focused, press `1`, `2`, or `3` to toggle the grid,
path, or dot. Press `s` to save a PNG in `VIEW_SNAPSHOT_DIR`, or `q` or
`Esc` to end the run and write its report. The Webots HUD in both Python and
C++ also shows target speed, yaw rate, and wheel commands.

The enhanced frame is what perception actually sees — contrast (CLAHE) and
sharpness (unsharp mask) are applied before detection in both Python and C++.
Resolution stays 640x480. Tune or switch it off in `.env` (defaults shown):

```ini
ENHANCE_ENABLED=true
ENHANCE_CLIP_LIMIT=2.0
ENHANCE_TILES_X=8
ENHANCE_TILES_Y=6
ENHANCE_UNSHARP_AMOUNT=0.6
ENHANCE_UNSHARP_SIGMA=1.0
ENHANCE_UNSHARP_RADIUS=3
VIEW_SHOW_GRID=true
VIEW_SHOW_ENHANCED=true
```

Set `ENHANCE_ENABLED=false` to restore the original raw-camera behaviour.

### Program information and startup guard

The controller now shows what is running in four places:

- **Webots HUD** — project, actual world file, controller/detector, source hash,
  camera mount, tracking status, detection numbers (`det_conf`, `mask_px`,
  `infer_ms`), camera/exposure status and timing stats (`vision_ms`, `frame_ms`,
  `enhance_ms`, CLAHE delta, sharpness) in the top-left of the 3D view.
- **Viewer block** — the same program/world/guard/status/detection/timing
  information in the OpenCV window when `--viewer` is enabled.
- **Console banner** — printed at startup, including the full world path.
- **Periodic status** — every `SIM_STATUS_EVERY` steps (default 200).

At startup the controller compares the loaded robot pose with the authored
start. If the world was saved mid-run, it prints a loud
`START POSE MISMATCH` warning and **teleports the robot back to the start**.
Tolerances are `SIM_START_TOL_M`, `SIM_START_Y_TOL_M`, `SIM_START_TOL_DEG`
and `SIM_START_TILT_DEG`. Set `HUD_ENABLED=false` to hide the HUD; it is
GUI-only and harmless in batch runs.

Use this exact world:
`C:\Users\farza\Documents\autonomous-car-lab-webots\worlds\test_track.wbt`.
If the console path contains `autonomous-car-lab` but **not**
`autonomous-car-lab-webots`, you opened the old copy, which has a different
camera and controller.

## 4. Configuration and switches

Configuration groups in `.env`:

| Group | Covers |
| --- | --- |
| `PATH_*` | world, path JSON, dataset, weights, log root, Webots executable |
| `CAM_*`, `VEH_*`, `BEV_*` | camera mount/FOV, vehicle width, bird's-eye grid |
| `SEG_*`, `FIT_*`, `CTRL_*` | line model, robust fit, pure-pursuit gains |
| `YOLO_*`, `LOG_*`, `REPORT_*` | detector settings, logging cadence, metrics |
| `SIM_*`, `GATE_*`, `VERIFY_*`, `WORLD_*` | run defaults, sim-to-real gate, world scalars |
| `ENHANCE_*` | camera enhancement: CLAHE + unsharp (on by default, 640x480) |
| `VIEW_*` | live camera window: panels, grid, colours, positions, keys, snapshots |
| `HUD_*` | Webots supervisor HUD: enable, position, colours, update cadence |

`config.txt` is an old hand-written map note; the source of truth is
`tools/build_world.py` plus `.env`. Never commit the real `.env`.

Controller switches are set through `LINE_FOLLOWER_ARGS`:

| Switch | Effect |
| --- | --- |
| `--max-steps N` | stop after N control steps and write the report |
| `--detector classical\|yolo` | recognition backend (default `classical`) |
| `--model PATH` | YOLO segmentation weights |
| `--viewer` | open the live camera/tracking window |
| `--debug-frames` | save annotated bird's-eye PNGs periodically |
| `--capture-frame P` | write one camera frame to a PPM file |
| `--capture-at-step N` | let the renderer settle before capturing |
| `--capture-only` | stop after writing the captured frame |
| `--capture-poses DIR` | save 40 seeded poses and stop |
| `--no-reset` | do not reset at the end of the course |
| `--tag NAME` | suffix for the log directory |
| `--path-json PATH` | override the centreline metadata file |

## 5. How it works

```mermaid
flowchart LR
    A[Camera frame 640x480] --> A2[CLAHE + unsharp enhancement]
    A2 --> B[Bird's-eye grid]
    B --> C{Detector}
    C -->|classical| D[3-component line/road/floor model]
    C -->|YOLO| E[Segmentation mask]
    D --> F[Weighted centre points]
    E --> F
    F --> G[Quadratic fit: x = a*d^2 + b*d + c]
    G --> H[Pure pursuit + confidence-gated speed]
    A2 -.-> V[Viewer: raw / enhanced / mask + grid]
    C -.-> HUD[Webots HUD: detection + timing]
```

A Webots camera looks along its local **+X**, not −Z. The mount uses 40° pitch
and 270° roll about the optical axis, and `calibration.CAMERA_AXES` maps the
image axes into the (right, up, backward) frame the bird's-eye code expects.
Regenerate the world after changing any camera constant.

## 6. YOLO workflow

Install the optional inference dependencies to use the bundled model. Training with `--device 0` requires a CUDA-capable GPU and a compatible PyTorch build.

```powershell
uv pip install --python .venv/Scripts/python.exe ultralytics
.venv/Scripts/python.exe tools/demo_line_detection.py --detector yolo --no-window
```

The shipped model is `yolov8n-seg`, trained for 30 epochs at image size 320;
`params.TRAIN` defaults to 60/640, so pass the flags explicitly to reproduce it.

```powershell
.venv\Scripts\python.exe tools\make_synth_data.py
.venv\Scripts\python.exe tools\train_yolo.py --epochs 30 --imgsz 320 --batch 8 --device 0
.venv\Scripts\python.exe tools\verify_perception.py --detector yolo
```

Before driving with YOLO, capture seeded Webots frames and run the sim-to-real
gate. It checks detection rate (≥90%), median lateral difference (<20 mm) and
valid-frame fraction; it does **not** threshold IoU.

```powershell
$env:LINE_FOLLOWER_ARGS = "--capture-poses logs/probe/poses --detector yolo"
& $webots --mode=fast --batch --stdout --stderr worlds\test_track.wbt
.venv\Scripts\python.exe tools\check_live_frames.py logs\probe\poses
```

## 7. Verification and recorded results

```powershell
.venv\Scripts\python.exe tools\verify_perception.py
.venv\Scripts\python.exe tools\verify_perception.py --detector yolo
```

Each offline suite checks five cases. The results below are from earlier runs.

| Check | Result |
| --- | --- |
| Camera fix | confidence ≈0.999, ≈5 mm RMS on a short run |
| Trained model | mask mAP50 0.978 / mAP50-95 0.893 |
| Live-frame gate | 40 poses, 100% detection, median 9.1 mm difference from classical |
| Final YOLO drive | **2 passes, 0 excursions, 100% detection, 38.6 mm RMS** |

The orange obstacle was moved from `(0.225, 1.332)` to `(0.20, 1.65)`, just
outside the road edge. Earlier obstacle-blocked runs are local-only artifacts;
see the Persian guide for the full history.

## 8. Reports and logs

When a run ends, Python and C++ both write `report.md` and `report.json` next
to `run.json` and `frames.jsonl`. Read `logs/latest.txt` under the configured
log root to find the newest run. Use `--max-steps N` to let a batch run reach
report generation before closing Webots.

The HUD, console and reports identify the controller language, detector and
image processing. Classical detection uses EM on the bird’s-eye grid. Python
can use OpenCV for Unsharp and the optional viewer. YOLO uses Ultralytics/PyTorch
in Python and ONNX Runtime in C++. Both detectors feed the same path fitting
and steering stages.

To compare two completed runs, replace the example paths with their actual
directories. Use the same course, detector, model settings and step limit
when comparing Python with C++.

```powershell
.venv\Scripts\python.exe tools\run_report.py --compare logs\PY_RUN logs\CPP_RUN
```

The table includes vision and enhancement latency, YOLO inference and detection,
fit confidence, measured speed, RMS tracking error and memory. Older runs can be
refreshed with the command below. Metrics or controller identity absent from
the original logs will appear as unavailable.

```powershell
.venv\Scripts\python.exe tools\run_report.py --all
```

## 9. Troubleshooting

| Symptom | Fix |
| --- | --- |
| `python` cannot import numpy | Use `.venv\Scripts\python.exe` everywhere. |
| Webots stays open after a batch run | Expected on this machine; the report is already written. Stop the process if needed. |
| Viewer window does not open | Use `--mode=realtime` with a GUI; in headless mode use PNG snapshots or the demo. |
| `.env` edits have no effect | Make sure you copied `.env.example` to `.env` and use the exact key names. |
| Camera image looks sideways after driving | The world was probably saved mid-run. Reload it or `git restore worlds/test_track.wbt`; never save while the simulation is running. |
| Camera image looks sideways at startup | Regenerate the world after changing camera constants. |
| `START POSE MISMATCH` appears | The world was saved mid-run. The controller auto-resets; reload the world and avoid Save while running. |
| HUD is missing | HUD is GUI-only; use `--mode=realtime` and `HUD_ENABLED=true`. |
| Console path is the old project | Open `autonomous-car-lab-webots`, not `autonomous-car-lab`; the latter has an old camera and controller. |
| Demo reports `FAIL` | Check the black/white scene colours in `tools/demo_line_detection.py`; do not lower the confidence gate. |

## 10. Project layout

| Path | Purpose |
| --- | --- |
| `tools/build_world.py` | World/centreline generator and map geometry. |
| `worlds/test_track.wbt`, `worlds/test_track.path.json` | Generated world and map data. |
| `controllers/line_follower/` | Driver: perception, YOLO adapter, control, calibration, logger, report, viewer. |
| `controllers/line_follower/models/` | Trained weights and `training.json`. |
| `config.py`, `.env.example` | Configuration loader and documented defaults. |
| `tools/make_synth_data.py`, `tools/train_yolo.py` | Dataset renderer and training. |
| `tools/verify_perception.py`, `tools/check_live_frames.py` | Offline suite and sim-to-real gate. |
| `tools/demo_line_detection.py` | Black/white detection comparison demo. |
| `tools/run_report.py` | Report backfill tool. |
| `controllers/camera_probe*` | Development probes sharing the calibrated pipeline and viewer. |
| `docs/GUIDE_FA.md` | Detailed Persian explanation of every step and the camera fix. |
| `graphify-out/` | Generated knowledge-graph snapshot (pre-fix). |

## 11. Design notes and limits

- Nothing branches on raw image content: uncertainty lowers confidence and speed
  smoothly.
- Ground truth is logged next to the estimate; that is what exposed the old
  camera bug.
- Obstacle avoidance is out of scope: the car passes the moved obstacle because
  it sits off the racing line, not because it detects or avoids it.
- `graphify-out/GRAPH_REPORT.md` is a pre-fix snapshot; rebuild the graph if you
  need an up-to-date knowledge map.

## Contributing

Issues and pull requests are welcome. Please keep changes focused and describe what you changed and how you verified it.

## License

Released under the [MIT License](./LICENSE) © 2026 Farzad Taherzade.
