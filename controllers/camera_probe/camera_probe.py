from controller import Robot
import cv2
import numpy as np
import time

robot = Robot()
for i in range(robot.getNumberOfDevices()):
    print("[device]", robot.getDeviceByIndex(i).getName())
timestep = int(robot.getBasicTimeStep())

camera = robot.getDevice("front_camera")
camera.enable(timestep)

left_motor = robot.getDevice("left_motor")
right_motor = robot.getDevice("right_motor")
left_motor.setPosition(float("inf"))    # velocity-control mode
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

BASE_SPEED = 6.0    # rad/s (wheel radius 0.05 m -> about 0.3 m/s)
KP = 5.0            # steering gain on the normalized error (-1..1)
MAX_SPEED = 10.0

WIDTH = camera.getWidth()
HEIGHT = camera.getHeight()

# Black line is ~35 in the camera image. The red obstacle is ~85, so keep
# the threshold below that or the obstacle is detected as the line.
THRESHOLD = 60
ROI_START = int(HEIGHT * 0.55)   # just below the horizon for a level camera
MIN_AREA = 10

kernel = np.ones((3, 3), np.uint8)
center_x = WIDTH // 2

print("[vision] OpenCV line detection started")
print(f"[vision] Resolution: {WIDTH}x{HEIGHT}")

while robot.step(timestep) != -1:

    image = camera.getImage()
    if image is None:
        continue

    start = time.perf_counter()

    # Webots camera image is BGRA.
    frame = np.frombuffer(image, dtype=np.uint8).reshape((HEIGHT, WIDTH, 4))
    frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Focus on the road area below the horizon.
    roi = gray[ROI_START:, :]

    # Detect dark pixels.
    _, mask = cv2.threshold(roi, THRESHOLD, 255, cv2.THRESH_BINARY_INV)

    # Remove small noise.
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    display = frame.copy()

    # ROI boundary and image center.
    cv2.line(display, (0, ROI_START), (WIDTH, ROI_START), (0, 165, 255), 1)
    cv2.line(display, (center_x, ROI_START), (center_x, HEIGHT), (255, 0, 0), 2)

    left_speed = 0.0
    right_speed = 0.0

    if contours:
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        moments = cv2.moments(largest)

        if moments["m00"] > 0 and area > MIN_AREA:
            cx = int(moments["m10"] / moments["m00"])
            cy = int(moments["m01"] / moments["m00"]) + ROI_START

            error = cx - center_x

            # Line on the right (error > 0) -> turn right: left wheel faster.
            norm = error / (WIDTH / 2)
            left_speed = BASE_SPEED + KP * norm
            right_speed = BASE_SPEED - KP * norm

            cv2.circle(display, (cx, cy), 8, (0, 255, 0), -1)
            cv2.putText(display, f"Error: {error}px", (20, 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.putText(display, f"Area: {area:.0f}", (20, 70),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    # No line found -> both speeds stay 0 and the car stops.
    left_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left_speed)))
    right_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right_speed)))

    elapsed = time.perf_counter() - start
    latency_ms = elapsed * 1000
    proc_fps = 1.0 / elapsed if elapsed > 0 else 0

    cv2.putText(display, f"Latency: {latency_ms:.2f} ms", (20, 105),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    cv2.putText(display, f"Proc FPS: {proc_fps:.1f}", (20, 140),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

    # Put the ROI mask back at its real position in a full-size black image.
    mask_full = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
    mask_full[ROI_START:, :] = mask
    mask_display = cv2.cvtColor(mask_full, cv2.COLOR_GRAY2BGR)

    combined = np.hstack((display, mask_display))
    cv2.imshow("Autonomous Car - Vision Lab", combined)

    if cv2.waitKey(1) & 0xFF == ord("q"):
        break

left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)
cv2.destroyAllWindows()