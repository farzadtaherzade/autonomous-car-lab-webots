# Autonomous Car Lab — Webots line follower

Target simulator: Webots R2027a. The car follows a 45 mm black centreline with a
single forward camera and a pure-pursuit controller, and logs every frame so a
run can be audited afterwards.

**Persian guide:** [`docs/GUIDE_FA.md`](docs/GUIDE_FA.md) explains every step,
the camera-mount root cause in detail, the code written, and the measured results.

**Configuration:** every behaviour-affecting value lives in `.env` (copy of
`.env.example`); real environment variables override it. `config.py` reads it
with the standard library only, so no new dependency is required.

## Live camera viewer (optional)

Add `--viewer` to `LINE_FOLLOWER_ARGS` (or set `VIEW_ENABLED=true` in `.env`)
to open an OpenCV window titled **Autonomous Car - Vision Lab** while Webots
runs. Left panel: the camera with tracking text and the fitted-line marker;
right panel: the detected line in white on black. The overlay shows the error,
curvature, latency, processing FPS, fit a/b/c, confidence, coverage, residual,
YOLO detection details and the measured camera mount/pitch/roll/yaw. Press
`q` or `ESC` to stop, `s` to save a PNG into `VIEW_SNAPSHOT_DIR`. It is off by
default, so headless runs and logs are unchanged. All colours, positions and
thresholds live under `VIEW_*` in `.env.example`.

Use a real-time Webots GUI run (`--mode=realtime`) for the window; OpenCV GUI
calls are not reliable in `--batch` mode. If the GUI is unavailable the viewer
disables itself with a warning rather than stopping the car.

## What is in here

| Path | What it is |
| --- | --- |
| `tools/build_world.py` | Generator for the world and the centreline metadata. The map is data: nine authored segments, the road/line decals, the two obstacles, the car and its camera mount all come from constants at the top of the file. |
| `worlds/test_track.wbt` | The generated world (regenerate with `python tools/build_world.py`). |
| `worlds/test_track.path.json` | Same map, as data: centreline polyline, start pose, road/line widths, vehicle and camera geometry. The controller reads this. |
| `controllers/line_follower/` | The driver: `perception.py` (bird's-eye warp + per-frame 3-component line model), `yolo_perception.py` (YOLO mask -> the same fit), `control.py` (pure pursuit, confidence-gated speed), `track.py` (ground-truth projection), `logger.py` (JSONL + summary), `report.py` (post-run metrics), `calibration.py` (camera mount), `params.py` (every tunable number). |
| `controllers/line_follower/models/` | Trained YOLO segmentation weights and their `training.json` provenance. |
| `tools/make_synth_data.py` | Renders labelled camera views from the world geometry (line / road / obstacle masks) into `datasets/line_synth/`. |
| `tools/train_yolo.py` | Trains `yolov8n-seg` on that dataset and reports mask mAP. |
| `tools/check_live_frames.py` | Sim-to-real gate: scores the trained model on captured simulator frames. |
| `tools/run_report.py` | Writes `report.md` / `report.json` for a run, or backfills all runs with `--all`. |
| `tools/verify_perception.py` | Offline check of the perception + control pipeline against scenes whose answer is known. Runs without Webots; `--detector yolo` tests the YOLO backend. |
| `controllers/camera_probe*` | Development probes that just dump camera frames. Not used by the driver. |

## Quick start

```bash
.venv/Scripts/python.exe tools/build_world.py          # regenerate the world
.venv/Scripts/python.exe tools/verify_perception.py    # offline pipeline check
```

Use the venv interpreter for every tool: the `python` on PATH is a different
install without numpy. Then open `worlds/test_track.wbt` in Webots and press
Play. The controller writes `logs/<timestamp>_test_track.path/` with
`frames.jsonl`, `summary.md`, `run.json`, `report.md` and `report.json`.

Headless (Webots renders robot cameras only with a real GL context, so the
simulation must run in real time, not in `--mode=fast`):

```bash
mkdir -p logs/probe
PATH="$PWD/.venv/Scripts:/c/Program Files/Webots/msys64/ucrt64/bin:$PATH" \
  webots.exe --mode=realtime worlds/test_track.wbt
```

Useful controller switches, via `LINE_FOLLOWER_ARGS`:

```
--max-steps N     stop and write the summary after N control steps
--capture-frame P write the first camera frame to a PPM file
--debug-frames    write annotated bird's-eye PNGs every N steps
--tag NAME        suffix for the log directory
--detector NAME   classical (default) or yolo
--model PATH      YOLO weights (default controllers/line_follower/models/line_yolov8n_seg.pt)
--capture-poses D save seeded camera poses into D and stop
```

## Line detection with YOLO

The default `--detector classical` path is unchanged. The YOLO path replaces
only the recognition step: a `yolov8n-seg` mask of the centreline is warped into
the same bird's-eye grid, and the existing centre-point fit and pure-pursuit
controller do the rest.

One-time setup (CUDA torch is a large download; a CPU-only torch also works but
inference drops the control loop to a few Hz):

```bash
uv pip install --python .venv/Scripts/python.exe -r requirements.txt
.venv/Scripts/python.exe tools/make_synth_data.py
.venv/Scripts/python.exe tools/train_yolo.py
.venv/Scripts/python.exe tools/verify_perception.py --detector yolo
```

Before driving on YOLO, check that the model transfers to the real renderer:

```bash
LINE_FOLLOWER_ARGS="--capture-poses logs/probe/poses --detector yolo" \
PATH="$PWD/.venv/Scripts:/c/Program Files/Webots/msys64/ucrt64/bin:$PATH" \
  webots.exe --mode=realtime worlds/test_track.wbt
.venv/Scripts/python.exe tools/check_live_frames.py logs/probe/poses
```

The gate must report at least 90% detection and a median lateral difference
below 20 mm from the classical fit on the same frames. Then drive normally
with `--detector yolo` in `LINE_FOLLOWER_ARGS`.

## Verified results (2026-12-11)

* Camera mount fixed: mean confidence 0.999 and 5 mm tracking error with the
  classical detector; a captured frame shows the line up the middle.
* YOLO model: `yolov8n-seg`, 30 epochs on 1200 synthetic views, mask mAP50
  0.978 / mAP50-95 0.893. Offline suite passes all five cases.
* Live-frame gate: 40 poses, 100% detection, median lateral difference 9.1 mm,
  34 ms p95 inference on the GTX 1660.
* Headless YOLO drive: 3199 steps, detector rate 78.4% overall (100% on the
  first five course segments), RMS cross-track 459 mm, inference p95 25 ms.
  The classical detector on the same course scores 466 mm RMS with 0 passes
  and one excursion: both lose the line at the orange obstacle on segment 5.
  Completing a full lap would need obstacle avoidance, which is out of scope.

## Post-run report

Every run writes `report.md` and `report.json` next to `summary.md`. The report
streams `frames.jsonl` and records measured speed (Supervisor pose deltas),
commanded speed, control rate, process RSS / GPU peak memory, YOLO inference
latency and detection rate, fit residual and coverage, cross-track error, and
per-pass / per-segment breakdowns. Metrics a run did not record are labelled
"not recorded" rather than guessed. Older runs can be backfilled with:

```bash
.venv/Scripts/python.exe tools/run_report.py --all
```

## What is verified

* **World and vehicle.** The generated world loads cleanly, the wheel joints
  drive the car along its heading (positive motor velocity forward), the front
  skid keeps the body level, and the car tracks the first straight without
  drifting.
* **Perception and control, offline.** `tools/verify_perception.py` renders the
  road and centreline by ray-casting a ground plane, runs the real pipeline on
  it, and compares the recovered curvature and lateral offsets with the truth:

  ```
  case                     a_t a_fit   e@300   e@550   resid  conf   omega
  straight, centred       0.00 -0.02   -2.4mm   -1.5mm    1.0mm  1.00    0.03
  straight, 60 mm right   0.00  0.02   -1.9mm   -2.2mm    0.9mm  1.00   -0.67
  curving right           0.50  0.50   -1.1mm   -0.6mm    1.1mm  1.00   -0.65
  curving left           -0.40 -0.39   -0.6mm   -0.9mm    1.2mm  1.00    0.88
  no line on the road        -  0.01       -       -    1.7mm  0.01    0.00
  ```

  Sub-millimetre to 2 mm error on the curve, and a confidence of 0.01 when the
  line is absent, which is what gates the speed down.

## Verified: the live camera loop

Earlier runs drove blind (`conf 0.00` on every frame while the ground truth was
on the line). The cause was the camera mount, not the perception pipeline:
`build_world.py::camera_rotation()` assumed a Webots Camera looks along its
local **-Z**, but it looks along local **+X** (compare the unrotated Camera in
Webots' stock `projects/samples/devices/worlds/camera.wbt`, which is offset
forward along the robot's +X). The old mount therefore looked sideways.

The mount now tilts local +X forward/down by 40° and rolls 270° about the
optical axis so the image arrives upright. `calibration.CAMERA_AXES` maps the
Webots image axes (right = local -Y, up = local +Z) into the OpenGL-style
(right, up, backward) frame `Birdseye` expects. A captured frame shows the road
filling the lower two thirds with the line up the middle, and the classical
pipeline reports mean confidence above 0.99 with a few millimetres of tracking
error. Regenerate the world after changing any camera constant:

```bash
.venv/Scripts/python.exe tools/build_world.py
```

## Design notes

* **Nothing branches on image content.** Pixels become a 3-component mixture
  (line / road / floor) refitted every frame, the mixture becomes a probability
  map, probabilities become per-row weighted centre points, and those become a
  robust quadratic. A row with no evidence carries ~zero weight instead of being
  skipped, so losing the line lowers confidence smoothly instead of switching
  behaviour.
* **Geometry, not estimation.** The bird's-eye grid is built from the camera
  intrinsics and extrinsics, so the runtime cost is a bilinear gather and there
  is no homography to drift.
* **Ground truth in the logs.** The supervisor records the true pose and the
  true lateral error next to the perception's estimate, which is what made the
  camera problem visible rather than silently plausible.
