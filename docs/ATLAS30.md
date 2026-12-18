# ATLAS 30 in Webots

[Watch or download the full run](media/atlas30/course.mp4) · [راهنمای فارسی](URBAN.md)

The car reads a right arrow while a stop board still blocks the start. In the top right of the video, **Last card** records what the camera recognized and **Queued** records what the car intends to do at the next junction. The two can differ. The top left shows the simulated camera feed. The distance is the nearest forward range reading in centimetres. The clock uses simulation seconds.

[![ATLAS 30 at the start with a right turn queued](media/atlas30/start.jpg)](media/atlas30/course.mp4)

## Run a first experiment

Use Linux with Webots R2027a, Bash, GNU core utilities, a C++17 compiler (`g++`) and Cairo development files. Put `webots` on PATH. The launcher defaults to `$HOME/.local/opt/webots-R2027a`. For another installation, point `WEBOTS_HOME` at the directory containing `include/controller` and `lib/controller`.

From the repository root, run one command at a time. Close the previous urban simulation before switching exercises because each invocation regenerates the same world, textures and model.

```bash
tools/urban full sign
tools/urban left tag
tools/urban right tag
tools/urban straight tag
tools/urban missing
```

`tools/car-lab urban full sign` is an equivalent entry point. This mode builds the two controllers and world generator directly with C++. It runs independently of the Python dashboard, YOLO weights and CMake line follower. Append `build` as the third argument to generate without launching. For example, run `tools/urban left tag build`, open `worlds/urban.wbt` and move `TURN_CARD` to test how placement affects recognition. Rebuilding replaces manual edits.

| Scenario | What to watch |
|---|---|
| `full sign` | Start release, right and left turns, tunnel, another right, crossing, straight junction and finish |
| `left`, `right`, `straight` | Change the direction card at the same junction. Choose `sign` or `tag` as argument two. |
| `missing`, `glare` | Missing or reversed card. The car holds before entry. The reversed card approximates unreadability. |
| `stop`, `yield` | Wait at least three seconds and hold when no direction is available. |
| `static`, `moving`, `pedestrian` | Stop for a stationary block, a moving block or a pedestrian proxy. Watch for clearance before resuming. |
| `bay`, `parallel` | Reverse into a prepared space and hold for 5.1 seconds. |
| `finish` | Stop at the board and stay stopped for ten seconds after removal. |

## How a card becomes a turn

![The second junction, with the left arrow visible beside the approach](media/atlas30/junction.jpg)

1. [The generator](../cpp/urban/world.cpp) draws the 9 × 6.4 m practice road, signs and robot. Every build trains 18 small templates from nine pictograms and nine corresponding square patterns. With seed 2025, it averages 128 jittered brightness samples per cell of a 16 × 16 grid and writes `controllers/urban_cpp/cards.bin`. The [shared definitions](../cpp/urban/cards.hpp) specify the class order and patch comparison.
2. [The driver](../cpp/urban/drive.cpp) projects points into an 820 × 616 image using a 48° downward pitch and 110° simulated horizontal field of view. It samples the right edge at 32 and 52 cm ahead. In normal following the target edge offset is 20.5 cm. When the near edge disappears it slows, then stops after 0.6 seconds of continued loss.
3. Every fourth 16 ms step during following or exit, the driver checks roadside cards. Two matching reads can queue a direction or crossing. A second matching method compares the 8 × 8 tag cells, allowing up to two errors. This is a fixed set of upright practice patterns, sensitive to scale, height and angle. False matches are possible, especially for the tunnel exit.
4. A scan with at least twelve brightness transitions identifies the zebra marking. The car brakes, waits 3.1 seconds and checks the front and both sides. A missing command leads to a hold. Otherwise the encoders measure entry distance and the gyroscope measures the turn to about 1.54 radians. The controller resumes lane tracking after exit.
5. The 300 × 300 mm robot has a 205 mm wheelbase and 210 mm wheel track. Ackermann steering gives the inside front wheel a tighter angle. Two rear motors accommodate the different rolling radii. Five forward range sensors and two side sensors cover part of the surroundings. In ordinary driving a forward reading below 24.5 cm overrides motion. Parking and the finish use separate close-range logic.

![ATLAS 30 approaching the striped tunnel entrance](media/atlas30/tunnel.jpg)

The tunnel opening is 90 cm wide and 47 cm high. The [course supervisor](../cpp/urban/actor.cpp) moves props, checks passage through the tunnel and reports contacts. Only the supervisor reads world coordinates. The driver receives no route map or steering instructions from it.

## Verification and limits

Run `tools/test-urban` with a working Webots graphics environment. The [test script](../tools/test-urban) runs 11 exercises sequentially and writes individual logs under `logs/urban/`. It checks for expected events and rejects reported contacts above 5 mm, controller crashes and Webots errors. The full run must report both `TUNNEL CLEARED` and `FINISH HOLD COMPLETE`. The stop, yield and glare variants are manual exercises. Parking completion checks the hold timer. Inspect final wheel placement separately.

The course follows the supplied *full-track-installation-guide.pdf* and practice sketch. The design references the Iran Open Self Driving Car League 2025 handbook v1.5.1, sections 2.1, 2.2, 3 and 4.1 and the tag patterns in figure 6. The [Auriga technical report](https://arxiv.org/html/2410.11746v1) informed sensor placement and the separation between sensing, decisions and actuation. This simulation uses a Webots loop. Physical camera calibration, embedded scheduling, general AprilTag decoding and live traffic interactions remain unverified. The traffic light is decorative. A 300 mm chassis leaves no tolerance in a 300 mm gate. Check the current rules and the actual hardware before competition.

All 11 automated scenarios passed in a clean checkout of the staged C++ implementation on Webots R2027a. The full-course log recorded tunnel clearance at z = 3.34717 m and completion of the finish hold at 88.080 s.

## Replay the recorded run

The [37-second video](media/atlas30/course.mp4) shows a continuous `full sign` run. A temporary copy of the supervisor exported the Webots viewport every six 16 ms steps. Encoding all 928 frames at 25 fps gives **2.4× playback**. The video is silent. Use the HUD clock to judge stop durations.

| Clip time | What happens |
|---|---|
| 00:00 | The first right turn is queued before the start board moves. |
| 00:02–00:03 | The car waits at the first junction from simulation time 4.544 to 7.648 s. |
| 00:07–00:11 | The second wait ends and the robot turns left. |
| 00:12–00:15 | The robot enters and clears the tunnel. The roof briefly hides the chassis. Watch the onboard view. |
| 00:22 | The robot stops at the pedestrian crossing. |
| 00:28 | The car proceeds straight through the last junction. |
| 00:32–00:37 | The finish sign is removed at 78.064 s. The hold completes at 88.080 s. |

| Pedestrian crossing | Finish board |
|---|---|
| ![Crossing and parking spaces](media/atlas30/crossing.jpg) | ![Stopping at the finish board](media/atlas30/finish.jpg) |

The screenshots are full-size frames from this run. To capture another run, use a separate working copy, enable rendering and call Webots `Supervisor::exportImage` inside the step loop in `actor.cpp` whenever `frame % 6 == 0`. Use sequential JPEG filenames starting at `0000.jpg` in an existing output directory. With FFmpeg and libx264 installed, run the following there.

```bash
ffmpeg -framerate 25 -i '%04d.jpg' -vf 'crop=trunc(iw/2)*2:trunc(ih/2)*2:0:0,format=yuv420p' \
  -c:v libx264 -crf 18 -preset fast -movflags +faststart course.mp4
```
