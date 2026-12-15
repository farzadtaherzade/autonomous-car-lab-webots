# Long S-curve tuning track

The [S-curve world](../worlds/s_curve.wbt) now has a **25.93 m course** on a **26 × 12 m floor**. Three lane changes link a straight approach to a straight exit. The original robot, camera, road width, and black line width make it easier to compare settings on the new geometry.

![Top-down map of the S-curve with its start, end, and direction of travel](images/s-curve-map.png)

## Open the live camera view

From the repository root in PowerShell, run the following and press **Play**. Set `WEBOTS_HOME` first if Webots is installed elsewhere.

```powershell
if (-not $env:WEBOTS_HOME) { $env:WEBOTS_HOME = 'C:\Program Files\Webots' }
$webots = Join-Path $env:WEBOTS_HOME 'msys64\ucrt64\bin\webotsw.exe'
$env:PATH = "$PWD\.venv\Scripts;$(Split-Path $webots);$env:PATH"
$env:LINE_FOLLOWER_ARGS = "--viewer --detector classical"
& $webots --mode=realtime worlds\s_curve.wbt
```

In the separate **Autonomous Car - Vision Lab** window, the amber curve is the fitted path, the green dot marks detected line evidence, and the right panel shows the binary bird’s-eye mask. Press **S** in that window to save an image.

![Replay of a Webots camera frame on the S-curve, with the path overlay, detection dot, black-and-white mask, and live metrics](images/s-curve-camera-replay.png)

*Frame 380 from the 0.50 m/s test on the long course, replayed through the viewer with its recorded telemetry.*

## Change values in Webots while the car drives

Press **Play**, then click the **3D scene inside Webots** to give it keyboard focus. The HUD shows the current speed cap and look-ahead limit. If the camera report has focus, click back on the Webots scene before tuning.

| Key | Action |
| --- | --- |
| **U / J** | Raise or lower the speed cap by 0.05 m/s |
| **I / K** | Raise or lower the maximum steering look-ahead by 0.05 m |
| **R** | Restore the starting settings for this run |
| **T** | End the run and write the reports |

Tap once per change. From the default settings, tap **U** to go from **0.50 to 0.55 m/s**, then **I** to go from **0.42 to 0.47 m**. The look-ahead limit sets a maximum. The actual steering target can be closer, depending on speed. Tap **R** to restore both starting values. End the test with **T**. The **Live tuning** section in `report.md` lists each change and its simulation time. The same events are in `report.json` and `run.json`.

The keyboard controls work with the Python world and its generated C++ copy. Choose the [Webots keyboard guide](https://raw.githubusercontent.com/cyberbotics/webots/master/docs/reference/keyboard.md) for details about focus and input sampling.

## Run a repeatable comparison

This example runs the Python classical controller twice for 520 steps and changes only the maximum target speed. The minimum target speed stays at 0.14 m/s. Run the first block, wait for `report.md` in the run folder, and close Webots before launching the second run.

```powershell
$env:PATH_LOG_ROOT = "$PWD\logs\s-curve-tuning"
$env:CTRL_LOOKAHEAD_MAX_M = "0.42"
$env:ENHANCE_ENABLED = "true"
$env:CTRL_SPEED_MIN_MPS = "0.14"
$env:CTRL_SPEED_MAX_MPS = "0.36"
$env:LINE_FOLLOWER_ARGS = "--max-steps 520 --detector classical --tag s-curve-036"
& $webots --mode=fast --batch --stdout --stderr worlds\s_curve.wbt
```

After the first run finishes, save its folder and try the second cap.

```powershell
$slow = Join-Path $env:PATH_LOG_ROOT (Get-Content "$env:PATH_LOG_ROOT\latest.txt" -Raw).Trim()
$env:CTRL_SPEED_MAX_MPS = "0.50"
$env:LINE_FOLLOWER_ARGS = "--max-steps 520 --detector classical --tag s-curve-050"
& $webots --mode=fast --batch --stdout --stderr worlds\s_curve.wbt
```

After the second run writes its report, compare both directories.

```powershell
$fast = Join-Path $env:PATH_LOG_ROOT (Get-Content "$env:PATH_LOG_ROOT\latest.txt" -Raw).Trim()
.venv\Scripts\python.exe tools\run_report.py --compare $slow $fast
```

For a follow-up test, hold the speed cap at 0.36 m/s and try `CTRL_LOOKAHEAD_MAX_M` at 0.30 m and 0.42 m. Look-ahead limits how far forward the steering controller aims. Compare how often the yaw rate changes direction and how far the robot strays from the centerline near the bend. Use a fresh PowerShell session to return to the settings in `.env`.

## Example results

Both runs reached the 520-step limit without an arena excursion. The faster car traveled farther along the line in the same simulated time. To compare tracking across common geometry, the last column uses the signed ground-truth error sampled every centimeter from 0.30 to 2.50 m of course progress, with linear interpolation between logged frames.

| Target speed cap | Mean measured speed | Course progress | RMS error over all 520 frames | RMS error over the shared section |
| ---: | ---: | ---: | ---: | ---: |
| 0.36 m/s | 0.292 m/s | 2.647 m | 7.48 mm | 6.16 mm |
| 0.50 m/s | 0.421 m/s | 3.689 m | 15.68 mm | 7.67 mm |

![Measured speed and signed cross-track error contrasted by progress for the two speed caps](images/s-curve-speed-test.png)

The higher cap increased speed and tracking error on this section. The 520-step runs ended before the finish. The shaded part of the chart begins after the shared analysis window at 2.50 m.


## Regenerate the course or open it in C++

The world carries its own path JSON argument, so the controller uses the correct map when you open it. Regenerate the world and JSON together after editing the track in the generator.

```powershell
.venv\Scripts\python.exe tools\build_world.py --track s_curve --check
.venv\Scripts\python.exe tools\build_world.py --track s_curve
```

If you’ve already built the C++ controller, generate its copy of the world and open `worlds/s_curve_cpp.wbt`.

```powershell
.venv\Scripts\cmake.exe -DTRACK=s_curve -P cpp/cmake/make_cpp_world.cmake
```
