# Autonomous Car Lab — Webots line follower

[🇮🇷 Persian README](README_FA.md) · [Persian step-by-step guide](docs/GUIDE_FA.md)

A Webots R2027a controller that follows a 45 mm black centreline with one
forward camera and pure pursuit. Every frame is logged, so a run can be audited
with measured speed, memory, detection and tracking numbers.

The map is an **open 15.36 m course**: reaching the end counts as one pass, then
the Supervisor resets the car. It is not a closed loop.

## 1. Requirements

- Webots R2027a.
- Python 3.11 virtual environment in `.venv` (already present locally; not in Git).
- Dependencies from `requirements.txt`. The `python` on PATH is a different
  install without numpy — always use `.venv/Scripts/python.exe`.

```bash
uv pip install --python .venv/Scripts/python.exe -r requirements.txt
# or: .venv/Scripts/python.exe -m pip install -r requirements.txt
```

## 2. Quick start

```bash
.venv/Scripts/python.exe tools/build_world.py          # regenerate world + path JSON
.venv/Scripts/python.exe tools/verify_perception.py    # offline pipeline check
```

Open `worlds/test_track.wbt` in Webots and press Play. Logs are written to
`logs/<timestamp>_test_track.path/` with `frames.jsonl`, `summary.md`,
`run.json`, `report.md` and `report.json`.

For a headless run, `webotsw.exe --mode=fast --batch` is the reliable form on
this machine:

```bash
LINE_FOLLOWER_ARGS="--max-steps 6000 --detector yolo --tag demo" \
PATH="$PWD/.venv/Scripts:/c/Program Files/Webots/msys64/ucrt64/bin:$PATH" \
  "/c/Program Files/Webots/msys64/ucrt64/bin/webotsw.exe" \
  --mode=fast --batch worlds/test_track.wbt
```

Webots sometimes stays alive after the controller finishes in `--batch` mode;
the report files are already written when that happens.

## 3. Configuration

Copy `.env.example` to `.env` and edit values there. Real environment variables
override the file. `config.py` parses it with the standard library only.

| Group | Examples |
| --- | --- |
| `PATH_*` | world, path JSON, dataset, weights, log root, Webots executable |
| `CAM_*`, `VEH_*`, `BEV_*` | camera mount/FOV, track width, bird's-eye grid |
| `SEG_*`, `FIT_*`, `CTRL_*` | line model, robust fit, pure-pursuit gains |
| `YOLO_*`, `LOG_*`, `REPORT_*` | detector settings, logging cadence, metrics |
| `SIM_*`, `GATE_*`, `VERIFY_*`, `WORLD_*` | run defaults, sim-to-real gate, world scalars |
| `VIEW_*` | live camera window (colours, positions, keys, snapshot path) |

`config.txt` is the original hand-written map note; the source of truth is
`tools/build_world.py` plus `.env`. There are no secrets in `.env.example`, and
the real `.env` is ignored by Git.

## 4. Controller switches

Set these in `LINE_FOLLOWER_ARGS` (Webots does not pass controller arguments
directly):

| Switch | Effect |
| --- | --- |
| `--max-steps N` | stop after N control steps and write the report |
| `--detector classical\|yolo` | choose the recognition backend (default `classical`) |
| `--model PATH` | YOLO segmentation weights |
| `--viewer` | open the live camera/tracking window (off by default) |
| `--debug-frames` | save annotated bird's-eye PNGs every N steps |
| `--capture-frame P` | write one camera frame to a PPM file |
| `--capture-at-step N` | let the renderer settle N steps before capturing |
| `--capture-only` | stop after writing the captured frame |
| `--capture-poses DIR` | save 40 seeded poses into DIR and stop |
| `--no-reset` | do not teleport back to the start at the end |
| `--tag NAME` | suffix for the log directory |
| `--path-json PATH` | override the centreline metadata file |

## 5. Live camera viewer

`--viewer` (or `VIEW_ENABLED=true`) opens **Autonomous Car - Vision Lab**:
raw camera on the left with tracking text, detected line in white on black on
the right. The overlay shows error, curvature, latency, processing FPS, fit
coefficients, confidence, coverage, YOLO details and measured camera pose.
Press `q`/`ESC` to stop, `s` to save a PNG to `VIEW_SNAPSHOT_DIR`.

Use a real-time Webots GUI run (`--mode=realtime`) for the window; OpenCV GUI
calls are unreliable in `--batch`. If the GUI is unavailable the viewer
disables itself with a warning instead of stopping the car. All positions and
colours are `VIEW_*` keys.

## 6. How detection works

Both backends output the same structure, so control and logging do not change:

1. Camera pixels → bird's-eye grid built from the measured mount and FOV.
2. Three-component model (line/road/floor) → per-row weighted centre points, or
   a YOLO centreline mask warped into the same grid.
3. Robust quadratic fit `x = a·d² + b·d + c` → confidence from coverage and fit quality.
4. Pure pursuit converts curvature and lateral error into wheel speeds; low
   confidence smoothly reduces speed instead of switching behaviours.

A Webots camera looks along its local **+X**, not −Z. The mount uses 40° pitch
and 270° roll about the optical axis, and `calibration.CAMERA_AXES` maps the
image axes into the (right, up, backward) frame the bird's-eye code expects.
Regenerate the world after changing any camera constant.

## 7. Verification and results

```bash
.venv/Scripts/python.exe tools/verify_perception.py
.venv/Scripts/python.exe tools/verify_perception.py --detector yolo
.venv/Scripts/python.exe tools/check_live_frames.py logs/probe/poses
```

Both offline suites pass all five cases. The live-frame gate checks detection
rate (≥90%), median lateral difference (<20 mm) and valid-frame fraction;
it does **not** threshold IoU. Recorded results:

| Check | Result |
| --- | --- |
| Camera fix | confidence ≈0.999, ≈5 mm RMS on a short run |
| Trained model | `yolov8n-seg`, 30 epochs, imgsz 320; mask mAP50 0.978 / mAP50-95 0.893 |
| Live-frame gate | 40 poses, 100% detection, median 9.1 mm difference from classical |
| Before map fix | 459–466 mm RMS, 0 passes, 1 excursion — orange obstacle blocked segment 5 |
| **After map fix** | **2 passes, 0 excursions, 100% detection, 38.6 mm RMS** |

The map fix moved the orange obstacle from `(0.225, 1.332)` to `(0.20, 1.65)`,
just outside the road edge; the car now completes the open course. The earlier
failure was recorded in `logs/20261211T163302Z_yolo/` and
`logs/20261211T164821Z_classical_long/`, which are local-only artifacts.

The shipped weights were trained with `--epochs 30 --imgsz 320`; the defaults in
`params.TRAIN` are 60/640, so pass those flags when reproducing the model.

## 8. Post-run report

`report.md` and `report.json` are written at the end of every run. They contain
measured speed from Supervisor pose deltas, commanded speed, control rate,
vision rate, process RSS and GPU peak memory, YOLO latency and detection rate,
fit residual/coverage, cross-track error, and per-segment breakdowns. Missing
metrics are labelled "not recorded", never guessed. Backfill older runs with:

```bash
.venv/Scripts/python.exe tools/run_report.py --all
```

## 9. Project layout

| Path | Purpose |
| --- | --- |
| `tools/build_world.py` | World/centreline generator; map tables and geometry constants. |
| `worlds/test_track.wbt`, `worlds/test_track.path.json` | Generated world and the same map as data for the controller. |
| `controllers/line_follower/` | Driver: perception, YOLO adapter, control, track, calibration, logger, report, viewer, params. |
| `controllers/line_follower/models/` | Trained segmentation weights and `training.json`. |
| `config.py`, `.env.example` | Dependency-free configuration loader and documented defaults. |
| `tools/make_synth_data.py`, `tools/train_yolo.py` | Dataset renderer and YOLO training. |
| `tools/verify_perception.py`, `tools/check_live_frames.py` | Offline suite and sim-to-real gate. |
| `tools/run_report.py` | Report backfill tool. |
| `controllers/camera_probe*` | Development probes; not used by the driver, but they now share the calibrated bird's-eye pipeline and live viewer from `main`. |
| `docs/GUIDE_FA.md` | Detailed Persian explanation of every step and the camera fix. |
| `graphify-out/` | Final knowledge-graph HTML/JSON/report (generated snapshot). |

## 10. Design notes and limits

- Nothing branches on raw image content: uncertainty lowers confidence and speed
  smoothly.
- Ground truth (true pose and lateral error) is logged next to the estimate;
  that is what exposed the old camera bug.
- Obstacle avoidance is still out of scope: the car passes the moved obstacle
  because it sits off the racing line, not because it detects or avoids it.
- `graphify-out/GRAPH_REPORT.md` is a pre-fix snapshot and describes old runs;
  rebuild it if you need an up-to-date knowledge graph.

## 11. Line detection demo (black vs white)

A deterministic offline check of the perception pipeline: the same centreline
is rendered twice, once with a dark/black surround and once with a bright/white
one. Both frames go through the real detector; a green dot marks the detected
line centroid and each panel shows confidence, curvature, offset and residual.

```bash
.venv/Scripts/python.exe tools/demo_line_detection.py            # window + PNG
.venv/Scripts/python.exe tools/demo_line_detection.py --no-window
.venv/Scripts/python.exe tools/demo_line_detection.py --detector yolo --no-window
```

The PNG is written to `logs/probe/line_detection_demo.png` (or `--out PATH`).
The top banner prints `PASS` only when both feeds find a centroid with
confidence ≥ `VERIFY_MIN_CONFIDENCE` (default 0.45). Press any key to close the
window. The feeds are synthetic and Webots is not launched; this checks the
detection pipeline's response to brightness, not a physical camera.
