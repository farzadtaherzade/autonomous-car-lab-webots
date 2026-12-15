# Test Python and C++ on the technical circuit

The light dashboard runs on the same Linux computer as Webots. It uses the two existing camera controllers and a continuous 45 mm line. The dashboard uses Python’s standard library and runs on the loopback interface. Once the dependencies are installed, you can run it offline.

## Quick start

With the [Linux controller setup](CONTROLLER_MONITORING.md) complete, run this from the repository root.

```bash
tools/car-lab dashboard
```

Open [the local monitor](http://127.0.0.1:8080/) if it doesn't open automatically. Keep the terminal running. On the configured workstation you can also open **Car Lab Dashboard** in the application menu or run `car-lab dashboard` from any directory.

| Command | What opens |
| --- | --- |
| `tools/car-lab dashboard` | Monitor with start buttons |
| `tools/car-lab race` | Live practice with two Webots windows |
| `tools/car-lab benchmark` | Scored Python run followed by C++ |
| `tools/car-lab python` or `tools/car-lab cpp` | Original standalone S-curve |

The first C++ launch can take longer while CMake builds the controller. Use **Stop** to end a session early, then start a new one. Closing a browser tab leaves the simulations running. Ctrl+C in the original server terminal stops the dashboard and its simulations.

## Try a live experiment

1. Choose **Start practice**. Wait until both columns show Running. The blue circle tracks Python and the orange diamond tracks C++. Each Webots instance advances at its own simulation rate.
2. Watch the robot positions through a bend. Compare **Actual** with **Cap**. The first is measured motion and the second is a requested speed limit.
3. Move the linked slider from 0.50 to 0.55 m/s. Release it and confirm both caps change. Clear **Link robots** to change one at a time. Linking again copies Python's setting to both robots.
4. Increase in small steps and watch RMS error and confidence. The allowed range is 0.14–0.90 m/s. In a practice test at 0.80 m/s the C++ controller lost the line. Stop and start a fresh run if a car leaves the track.
5. Keep the Webots 3D view focused to use U/J for speed, I/K for look-ahead or R to restore defaults. Keys affect only that window. The telemetry table shows the applied caps. T ends that controller.

The circuit is 26.515 m long with two winding straights and two 180-degree bends. Three ordered checkpoints guard the start line against false laps. The robots drive three continuous laps without resets or learning. Ground-truth positions are used to measure performance and draw the map. Steering uses the camera.

## Change a setting and measure the difference

In **Start practice**, drag a slider or type a value and press Enter. Changes apply while driving and last for the current session. Clear **Link robots** to change one robot at a time. Linking again copies both Python settings to C++.

| Input | Range | Suggested first experiment |
| --- | --- | --- |
| Speed cap | 0.14–0.90 m/s | Change 0.50 to 0.55 and watch actual speed |
| Look-ahead limit | 0.20–0.72 m | Keep speed at 0.50 and reduce the limit from 0.42 to 0.35 |

Look-ahead controls how far along the fitted line the robot aims. A shorter distance can produce quicker corrections and more oscillation. The controller also adjusts distance with speed. Compare **Look-ahead used** with **Look-ahead limit** to see whether the limit is actually binding.

Let the car drive for at least three simulation seconds before changing one setting. **Before → after** compares the last three seconds under the old settings with the first three under the new ones. It shows average measured speed, RMS lateral error and average sampled CPU. A dash means insufficient data. A new adjustment starts a fresh comparison. Times use the simulation clock, which can run slower than your desktop clock.

Different bends can affect the measurements. For a stronger comparison, repeat changes at the same spot on successive laps.

### Inspect the data

Use **Export CSV** for a frame-by-frame comparison. Filter by `controller`, then use `t` (simulation seconds) to locate a change. Each controller checks for commands every five controller steps. Confirm the applied value in the telemetry table before timing an experiment.

| CSV field | Meaning |
| --- | --- |
| `cap`, `v_true` | Requested speed limit and measured speed in m/s |
| `lookahead_limit`, `lookahead_m` | Maximum and effective steering look-ahead in meters |
| `lat_err_true_m` | Signed lateral displacement in meters. The comparison displays its RMS in millimeters. |
| `cpu_percent`, `cpu_s` | Sampled process CPU percentage and cumulative controller CPU seconds |

Older sessions may lack the look-ahead fields. If the table shows a dash after several quick changes, hold one setting steady for three simulation seconds, change it once, then wait another three seconds.

## Read the score

Choose **Run benchmark** after ending practice. Keep the machine load steady and leave Webots running. Controls lock for the scored runs. The dashboard starts C++ once the Python process ends. Simulation seconds can advance much more slowly than real seconds.

| Metric | Points | Measurement |
| --- | ---: | --- |
| Completion time | 40 | Simulation seconds over all three laps |
| CPU efficiency | 35 | Controller CPU seconds divided by three official circuit lengths in meters |
| Tracking | 25 | Root mean square lateral error in mm across frames |

Each valid pair uses the lower measurement as the reference for that metric. Points equal weight × best value ÷ controller value, with a 1 mm floor on RMS error. A score of 100 means winning or tying every category within this pair. Compare raw measurements across different sessions.

Both controllers must finish to get scores. A center offset over 0.34 m, progress jump over 0.20 m in one frame, or simulation time over four times the theoretical three-lap duration invalidates a benchmark entry. The dashboard flags stale telemetry after four wall seconds and ends the run after 120 seconds without data.

CPU percentage covers the controller process, with 100% representing one logical core. RSS measures resident memory in decimal MB. Both exclude the Webots and browser processes. RAM is displayed separately from the score. Charts show the latest 30 simulation seconds for each robot, aligned to each robot's latest sample. Positive split differences mean C++ finished the lap sooner.

## History and troubleshooting

After a session ends, use the session selector to reopen a saved result. Return to **Live session** to start again. **Export CSV** includes all available complete frame records. **Export JSON** includes the summary, lap times and recent chart samples.

Local data lives in `logs/dashboard/<session>/`. Each controller has its own `console.txt` and timestamped folder with `frames.jsonl`. Check the console if a controller exits during startup. The dashboard writes `result.json` when the session ends. These local files are ignored by Git.

To check the circuit generator and the dashboard logic without launching Webots, run the following.

```bash
.venv/bin/python tools/build_world.py --track circuit --check
.venv/bin/python tools/test_dashboard.py
```

Omit `--check` to regenerate the Python world and path. The launcher creates the matching C++ world automatically.

## Local three-lap check

Webots R2027a on Arch Linux, classical detection, 0.50 m/s cap. The first C++ window closed during lap three. We kept Python's completed run and restarted C++ from lap one. The scores compare these two completed runs. The monitor recorded all three Python splits before shutdown, although the original Python process closed before writing its standalone report. A separate stop test verified report generation after the shutdown fix.

| Controller | Lap 1 (s) | Lap 2 (s) | Lap 3 (s) | Total (s) | CPU s/m | RMS (mm) | Score |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Python | 65.024 | 65.184 | 64.800 | 195.008 | 5.196 | 27.22 | 91.4 |
| C++ | 64.864 | 65.216 | 64.832 | 194.912 | 4.082 | 26.02 | 100.0 |

![Light circuit dashboard showing the two completed runs and lap splits](images/circuit-monitor.png)
