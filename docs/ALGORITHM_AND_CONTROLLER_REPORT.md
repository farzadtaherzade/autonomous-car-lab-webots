# Webots comparison of classical EM, YOLO, Python, and C++

[نسخهٔ فارسی](ALGORITHM_AND_CONTROLLER_REPORT_FA.md)

In the recorded Webots runs on December 15, 2026, classical C++ averaged **34.35 ms of vision processing per frame**, compared with **71.11 ms for classical Python**. Both recorded **0.781 mm RMS cross-track error** over the same 60-frame window. In the first 30 frames of the Python runs, classical EM and CPU YOLO both tracked within **0.61 mm RMS**, with YOLO taking about **7.9 ms more per frame**. These measurements cover startup on one course.

## What the two algorithms do

| Stage | Classical EM | YOLO segmentation |
| --- | --- | --- |
| Input to the detector | Brightness on a bird’s-eye grid | Perspective image from the camera |
| How it finds the line | Fits three brightness distributions by expectation-maximization on each frame and uses the darkest component’s probability as line evidence | Applies trained weights, keeps masks for the line class, and projects the merged mask onto the bird’s-eye grid |
| Training | Fits the brightness model on each frame without a saved checkpoint | Uses a segmentation checkpoint trained on labeled images |
| Drive confidence | Combines coverage, fit quality, and brightness contrast | Combines coverage, fit quality, and YOLO detection confidence |
| Main assumption | Line paint is distinguishable by intensity | Camera images resemble the conditions represented in the training data |

Both routes enhance the camera image before detection, extract weighted row centers, and use iteratively reweighted least squares to fit a quadratic path. Pure pursuit and PI feedback then convert that path into left and right wheel speeds. OpenCV provides the Unsharp filter and optional viewer in Python. The classical detection itself runs through NumPy in Python, and the YOLO inference path uses Ultralytics/PyTorch. [Classical perception](../controllers/line_follower/perception.py) · [YOLO adapter](../controllers/line_follower/yolo_perception.py) · [Image enhancement](../controllers/line_follower/camera_enhance.py) · [Wheel control](../controllers/line_follower/control.py)

## Algorithm comparison with Python held fixed

The table uses logged steps 0–29 from each Python run, covering 0.48 seconds of simulated time at a 16 ms step. YOLO ran on CPU. The controllers drove separately, so the two camera sequences can diverge as their commands change.

| Metric | Classical EM | YOLO on CPU |
| --- | ---: | ---: |
| Mean vision time per frame | 76.22 ms | 84.14 ms |
| Mean image enhancement time | 54.98 ms | 40.34 ms |
| Mean YOLO model call time | — | 28.27 ms |
| YOLO frames above 0.25 detection confidence | — | 30 of 30 |
| RMS cross-track error | 0.609 mm | 0.603 mm |
| Mean measured speed | 0.408 m/s | 0.396 m/s |
| Mean process RSS | 51.67 MB | 706.02 MB |

Both algorithms followed the opening section. The 0.006 mm RMS difference is too small to establish an accuracy advantage from these runs. The YOLO detection count measures how often the model produced a sufficiently confident detection. Mask accuracy requires labeled ground truth. The extra process memory includes the model and its runtime.

## Implementation comparison with classical EM held fixed

Both implementations ran on the same course geometry with a 16 ms step and logged 60 frames. Python uses NumPy for classical perception and OpenCV for Unsharp. C++ implements image enhancement in native code and uses Eigen for perception and fitting. Both provide a Webots HUD and per-run reports. The separate OpenCV camera viewer runs in Python. For YOLO, Python uses Ultralytics/PyTorch, while the optional C++ build loads an exported ONNX model through ONNX Runtime. [Implementation notes](CPP_VS_PYTHON.md) · [C++ setup](CPP_BUILD.md)

| Metric | Python | C++ |
| --- | ---: | ---: |
| Mean vision time per frame | 71.11 ms | 34.35 ms |
| Mean image enhancement time | 50.44 ms | 22.86 ms |
| RMS cross-track error | 0.781 mm | 0.781 mm |
| Mean measured speed | 0.423 m/s | 0.423 m/s |
| Mean process RSS | 52.10 MB | — |

C++ used **51.7% less vision processing time** in this run. Image enhancement accounted for **27.57 ms of the 36.76 ms gap**, so the result reflects the full implementation and its library choices. C++ did not record RSS in this run.

## What this report covers

The 16 ms step measures simulation time. The vision measurements use elapsed processing time, so neither classical mean met a 16 ms per-frame processing budget in these runs. The matched samples cover less than one second of simulated driving and do not test full-course behavior, lighting changes, or sustained recovery after line loss. The C++ YOLO configuration was not part of this test because the local ONNX Runtime SDK was unavailable. The measurements above come from the saved Webots logs on this machine.
