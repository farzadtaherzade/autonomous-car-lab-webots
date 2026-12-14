# Autonomous Car Lab — Webots line follower

[Persian README](README_FA.md) · [Detailed Persian guide](docs/GUIDE_FA.md)

A Webots R2027a controller that follows a 45 mm black centreline with one
forward camera and pure pursuit. Every frame is logged so a run can be audited
with measured speed, memory, detection and tracking numbers.

**Current status:** the map is an open 15.36 m course (one traversal = one pass,
then the Supervisor resets the car). The final YOLO run reached **2 passes,
0 excursions, 100% detection and 38.6 mm RMS cross-track error**.

## Start here

| Your goal | Go to |
| --- | --- |
| Just prove line detection works, without Webots | [Verify detection](#2-verify-detection-in-ten-seconds) |
| Drive the car in Webots | [Run the car](#3-run-the-car) |
| Run headless and inspect the report | [Headless run](#3-run-the-car) |
| Open the live camera/tracking window | [Live viewer](#3-run-the-car) |
| Retrain the YOLO model | [YOLO workflow](#6-yolo-workflow) |
| Understand the camera fix in detail | [Persian guide](docs/GUIDE_FA.md) |

## 1. Setup

- Webots R2027a.
- Python 3.11 virtual environment in `.venv` (local only, not tracked by Git).
- Dependencies from `requirements.txt`.

Use the venv interpreter for every Python command; the `python` on PATH is a
different install without numpy.

```powershell
uv pip install --python .venv/Scripts/python.exe -r requirements.txt
# or: .venv\Scripts\python.exe -m pip install -r requirements.txt
```

Copy the configuration template once:

```powershell
Copy-Item .env.example .env
```

Real environment variables override values in `.env`. The loader is `config.py`
and uses the standard library only.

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

```powershell
.venv\Scripts\python.exe tools\build_world.py
```

Open `worlds/test_track.wbt` in Webots and press Play. Logs are written to
`logs/<timestamp>_test_track.path/` with `frames.jsonl`, `summary.md`,
`run.json`, `report.md` and `report.json`.

**Do not save the world while the simulation is running.** Webots writes the
robot's current pose, joint positions and velocities into `test_track.wbt`; the
next run then starts mid-track with a rotated camera view. Use **File → Reload
World** or close Webots without saving. If the file was saved accidentally,
restore it with `git restore worlds/test_track.wbt`.

### Headless run

```powershell
$env:LINE_FOLLOWER_ARGS = "--max-steps 6000 --detector yolo --tag demo"
$env:PATH = "$PWD\.venv\Scripts;C:\Program Files\Webots\msys64\ucrt64\bin;$env:PATH"
& "C:\Program Files\Webots\msys64\ucrt64\bin\webotsw.exe" --mode=fast --batch worlds\test_track.wbt
```

Webots sometimes stays alive after the controller finishes in `--batch` mode.
The report files are already written when that happens.

### Live camera viewer and camera enhancement

Add `--viewer` to `LINE_FOLLOWER_ARGS`, or set `VIEW_ENABLED=true` in `.env`,
and use a real-time Webots GUI run (`--mode=realtime`). The window
**Autonomous Car - Vision Lab** shows three panels: the raw camera, the
enhanced camera (labelled ENHANCED), and the detected line in white on black.
Every panel has a grid and crosshair; the tracking overlay carries detection
numbers, camera status, program identity and timing stats. Press `q`/`ESC`
to stop the run, `s` to save a PNG into `VIEW_SNAPSHOT_DIR`. If the GUI is
unavailable the viewer disables itself with a warning and the car keeps driving.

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
& "C:\Program Files\Webots\msys64\ucrt64\bin\webotsw.exe" --mode=fast --batch worlds\test_track.wbt
.venv\Scripts\python.exe tools\check_live_frames.py logs\probe\poses
```

## 7. Verification and current results

```powershell
.venv\Scripts\python.exe tools\verify_perception.py
.venv\Scripts\python.exe tools\verify_perception.py --detector yolo
```

Both offline suites pass all five cases.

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

`report.md` and `report.json` are written at the end of every run. They contain
measured speed from Supervisor pose deltas, commanded speed, control and vision
rates, process RSS and GPU peak memory, YOLO latency and detection rate, fit
residual/coverage, cross-track error and per-segment breakdowns. Missing metrics
are labelled `not recorded`. Backfill older runs with:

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
