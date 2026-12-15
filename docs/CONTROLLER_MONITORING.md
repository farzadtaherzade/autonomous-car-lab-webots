# Compare Python and C++ in Webots on Linux

Run the same S-curve with either controller and watch the second line of the Webots 3D overlay. It identifies the controller and shows its CPU usage and resident memory. Both launch modes use classical line detection, so no model training or GPU is required.

## Set up the project

Run these commands from the repository root with Webots R2027a, uv, Git, CMake 3.28 or newer, Make and a C++17 compiler installed. Adjust the Webots path to match your installation. CMake can download Eigen and nlohmann-json if they are missing.

```bash
export WEBOTS_HOME="$HOME/.local/opt/webots-R2027a"
export PATH="$PATH:$WEBOTS_HOME"
uv venv --python 3.11 .venv
uv pip install --python .venv/bin/python numpy opencv-python psutil
test -f .env || cp .env.example .env
```

## Run one controller at a time

| Command | Behavior |
| --- | --- |
| `tools/car-lab python` | Python controller with the Webots overlay |
| `tools/car-lab cpp` | Build and run the C++ controller with the same overlay |
| `tools/car-lab` | Python with an additional live camera window |

The C++ launcher generates `worlds/s_curve_cpp.wbt` from the Python world. Edit the original world to keep changes across launches. For comparable measurements, close the previous simulation and leave the separate camera viewer off.

If the overlay is missing, check that the simulation is playing and set `HUD_ENABLED=true` in `.env` before restarting. The default `HUD_EVERY=10` refreshes the overlay every ten simulation steps.

## Read the measurements

- **CPU** measures process CPU time per wall-clock interval. One fully occupied logical core is 100%. Multiple threads can exceed 100%. The first reading shows `--` until about half a second has elapsed.
- **RSS** counts resident pages in decimal MB, including shared pages. Python uses psutil each frame. C++ reads Linux `/proc/self/statm` at startup and approximately twice per second.
- **Scope** covers the controller process, including its threads. Webots rendering and other processes are excluded. The C++ resource overlay currently requires Linux.

## Reproduce the short check

Run each command separately. Close Webots after the controller finishes if the window stays open.

```bash
LINE_FOLLOWER_ARGS="--detector classical --max-steps 120 --tag python" tools/car-lab python
LINE_FOLLOWER_ARGS="--detector classical --max-steps 120 --tag cpp" tools/car-lab cpp
```

Each run writes `logs/<timestamp>_<tag>/frames.jsonl`. This example summarizes the latest run for each tag.

```bash
.venv/bin/python - <<'PY'
import json
from pathlib import Path
from statistics import median

for tag in ("python", "cpp"):
    path = max(Path("logs").glob(f"*_{tag}/frames.jsonl"))
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    print(path, len(rows), "frames", rows[-1]["progress_m"], "m")
    for field in ("cpu_percent", "rss_mb"):
        values = [row[field] for row in rows if row.get(field) is not None]
        print(field, median(values) if values else "unavailable")
PY
```

### Observed on Arch Linux with Webots R2027a

| Controller | Frames | Median CPU | Median RSS | Final progress |
| --- | ---: | ---: | ---: | ---: |
| Python 3.11 | 120 | 75.1% | 82.39 MB | 1.0371 m |
| C++ Release | 120 | 67.5% | 12.66 MB | 1.0371 m |

These medians use available frame values. Several frames may share one CPU sample. This short run verified that both controllers moved and logged measurements. For a performance comparison, repeat longer runs under similar system load and exclude startup from both.
