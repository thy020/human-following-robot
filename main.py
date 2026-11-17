import cv2
import threading
from picamera2 import Picamera2
from ultralytics import YOLO
from gpiozero import DistanceSensor
from adafruit_servokit import ServoKit       # PCA9685 driver
import movement_udlrs as movement


# Frame
FRAME_W, FRAME_H = 1280, 1280

# Dead zones 
DEAD_ZONE_X = 0.15
DEAD_ZONE_Y = 0.15

# PCA9685 servo channels
#   Wire: PCA9685 SDA → GPIO 2 (pin 3), SCL → GPIO 3 (pin 5), Vcc → 3.3 V, GND → GND
#   Change these numbers to match whichever output headers you plug into.
STEER_CHANNEL = 15   # pan / left-right steering servo
TILT_CHANNEL  = 0   # tilt / up-down camera servo

# Ultrasonic pins 
LEFT_TRIGGER  = 6
LEFT_ECHO     = 5
RIGHT_TRIGGER = 24
RIGHT_ECHO    = 25
FRONT_TRIGGER = 22
FRONT_ECHO    = 23
BACK_TRIGGER  = 17   
BACK_ECHO     = 27   

# Thresholds & speeds
OBSTACLE_CM      = 30   # cm — side sensors trigger avoidance below this
BACK_OBSTACLE_CM = 25   # cm — rear sensor blocks backward movement below this
TRACK_SPEED      = 300
AVOID_SPEED      = 250
STEER_MAX        = 45.0  # degrees either side of 90° centre
TILT_GAIN        = 15.0 # 30.0  # degrees added per frame when outside dead-zone

# PCA9685 / Servo init
#   set_pulse_width_range() matches the original 600–2400 µs pulse spec.
kit = ServoKit(channels=16)
kit.servo[STEER_CHANNEL].set_pulse_width_range(600, 2400)
kit.servo[TILT_CHANNEL].set_pulse_width_range(600, 2400)

# Centre both servos on start-up
kit.servo[STEER_CHANNEL].angle = 90.0
kit.servo[TILT_CHANNEL].angle  = 130.0 #110.0

# Ultrasonic sensors
left_sensor  = DistanceSensor(echo=LEFT_ECHO,  trigger=LEFT_TRIGGER,  max_distance=4)
right_sensor = DistanceSensor(echo=RIGHT_ECHO, trigger=RIGHT_TRIGGER, max_distance=4)
front_sensor = DistanceSensor(echo=FRONT_ECHO, trigger=FRONT_TRIGGER, max_distance=4)
back_sensor  = DistanceSensor(echo=BACK_ECHO,  trigger=BACK_TRIGGER,  max_distance=4)

# Shared sensor state─
_left_dist   = 999.0   # out-of-zone flag
_right_dist  = 999.0
_front_dist  = 999.0
_back_dist   = 999.0
_sensor_lock = threading.Lock()
_tilt_angle  = 90.0    # start at centre (0–180 ° range)

# States
TRACKING       = "TRACKING"
AVOIDING_LEFT  = "AVOIDING_LEFT"
AVOIDING_RIGHT = "AVOIDING_RIGHT"
AVOIDING_BOTH  = "AVOIDING_BOTH"
SEARCHING      = "SEARCHING"


#─
def _sensor_loop():
    global _left_dist, _right_dist, _front_dist, _back_dist
    while True:
        l = left_sensor.distance  * 100
        r = right_sensor.distance * 100
        f = front_sensor.distance * 100
        b = back_sensor.distance  * 100
        with _sensor_lock:
            _left_dist  = l
            _right_dist = r
            _front_dist = f
            _back_dist  = b


def _get_distances():
    with _sensor_lock:
        return _left_dist, _right_dist, _front_dist, _back_dist


def _determine_state(object_detected):
    l, r, _, _ = _get_distances()
    l_blocked = l < OBSTACLE_CM
    r_blocked = r < OBSTACLE_CM

    if l_blocked and r_blocked:     # highest priority
        print("determine_state: AVOIDING_BOTH")
        return AVOIDING_BOTH
    if l_blocked:
        print("determine_state: AVOIDING_LEFT")
        return AVOIDING_LEFT
    if r_blocked:
        print("determine_state: AVOIDING_RIGHT")
        return AVOIDING_RIGHT
    if object_detected:
        print("determine_state: TRACKING")
        return TRACKING

    print("determine_state: SEARCHING")
    return SEARCHING                # fallback


def _servo_command(dx_norm, dy_norm):
    """
    Drive the two PCA9685 servos based on normalised error values.

    Steering (pan, horizontal):
        90 ° = straight ahead
        90 + STEER_MAX ° = full right
        90 - STEER_MAX ° = full left

    Tilt (vertical):
        Accumulated from current position; clamped to 80–130 °.
        dy_norm > 0  → object below centre → tilt down
        dy_norm < 0  → object above centre → tilt up
    """
    global _tilt_angle

    print(f"dx_norm: {dx_norm:.3f}  dy_norm: {dy_norm:.3f}")

    dead_x = abs(dx_norm) < DEAD_ZONE_X
    dead_y = abs(dy_norm) < DEAD_ZONE_Y
    print(f"    dead_x: {dead_x}  dead_y: {dead_y}")

    if dead_x and dead_y:
        print("_servo_command() -> IN ZONE")
        # Return steering to centre so the robot rolls straight
        kit.servo[STEER_CHANNEL].angle = 90.0
        return

    if not dead_x:
        # Centre at 90 °; STEER_MAX degrees either side
        if dx_norm < 0: # left
            steer_angle = max(0.0, min(135, 90.0 - (dx_norm - 0.05) * STEER_MAX))
            
        if dx_norm > 0: # right
            # steer_angle = max(0.0, min(135, 90.0 - (dx_norm + 0.03) * STEER_MAX))
            steer_angle = max(0.0, min(135, 90.0 - (dx_norm + 0.05) * STEER_MAX))

        kit.servo[STEER_CHANNEL].angle = steer_angle
        
        print(f"STEERING → {steer_angle:.1f} °")

    if not dead_y:
        print(f"TESTING ONLY: Title angle before adjusting: {_tilt_angle}\n")
        _tilt_angle = max(80, min(130.0, _tilt_angle + dy_norm * TILT_GAIN)) # range [80, 130]
        
        kit.servo[TILT_CHANNEL].angle = _tilt_angle

        print(f"TILTING  → {_tilt_angle:.1f} °")


def _front_speed(dist_cm):
    """Proportional speed from front sensor distance."""
    if dist_cm > 100:
        return TRACK_SPEED, TRACK_SPEED, "forward"
    elif dist_cm > 51:
        spd = int(dist_cm * 2)
        return spd, spd, "forward"
    elif dist_cm >= 49:
        return 0, 0, "stop"
    else:
        spd = int((49 - dist_cm) * 5)
        return spd, spd, "backward"


def _safe_backward(l_spd, r_spd):
    """
    Move backward only when the rear is clear.
    If the back sensor reads below BACK_OBSTACLE_CM, stop instead — the robot
    is about to reverse into something.
    """
    _, _, _, b = _get_distances()
    if b < BACK_OBSTACLE_CM:
        print(f"_safe_backward: REAR BLOCKED ({b:.1f} cm) → stopping")
        movement.stop()
    else:
        movement.backward(l_spd, r_spd)


def _execute_state(current_state, dx_norm=0.0, dy_norm=0.0):
    print(f"    CURRENT STATE: {current_state}")

    if current_state == TRACKING:
        _servo_command(dx_norm, dy_norm)
        _, _, f, _ = _get_distances()
        l_spd, r_spd, direction = _front_speed(f)
        if direction == "forward":
            movement.forward(l_spd, r_spd)
        elif direction == "backward":
            _safe_backward(l_spd, r_spd)
        else:
            movement.stop()

    elif current_state == AVOIDING_LEFT:
        # obstacle on left → reverse while favouring right turn
        _safe_backward(AVOID_SPEED, AVOID_SPEED // 2)

    elif current_state == AVOIDING_RIGHT:
        # obstacle on right → reverse while favouring left turn
        _safe_backward(AVOID_SPEED // 2, AVOID_SPEED)

    elif current_state == AVOIDING_BOTH:
        _safe_backward(AVOID_SPEED, AVOID_SPEED)

    elif current_state == SEARCHING:
        movement.left()   # spin slowly to scan for object


# Camera + YOLO setup─
picam2 = Picamera2()
picam2.preview_configuration.main.size   = (FRAME_W, FRAME_H)
picam2.preview_configuration.main.format = "RGB888"
picam2.preview_configuration.align()
picam2.configure("preview")
picam2.start()

model = YOLO("yolov8n_ncnn_model")

threading.Thread(target=_sensor_loop, daemon=True).start()

# Main loop ─
while True:
    frame   = picam2.capture_array()
    results = model(frame)
    annotated_frame = results[0].plot()

    boxes        = results[0].boxes
    person_boxes = [b for b in boxes if int(b.cls[0]) == 0]

    dx_norm, dy_norm = 0.0, 0.0
    object_detected  = False

    if person_boxes:
        object_detected = True
        target = max(person_boxes, key=lambda b: float(b.conf[0]))

        x1, y1, x2, y2 = target.xyxy[0].tolist()
        cx = (x1 + x2) / 2
        cy = (y1 + y2) / 2

        frame_cx = FRAME_W / 2
        frame_cy = FRAME_H / 2

        dx_norm = (cx - frame_cx) / frame_cx
        dy_norm = (cy - frame_cy) / frame_cy

        cv2.circle(annotated_frame, (int(cx), int(cy)), 8, (0, 255, 0), -1)
        cv2.line(annotated_frame, (int(frame_cx), 0),     (int(frame_cx), FRAME_H), (255, 0, 0), 1)
        cv2.line(annotated_frame, (0, int(frame_cy)),     (FRAME_W, int(frame_cy)), (255, 0, 0), 1)

        dz_w   = int(DEAD_ZONE_X * frame_cx)
        dz_h   = int(DEAD_ZONE_Y * frame_cy)
        box_tl = (int(frame_cx) - dz_w, int(frame_cy) - dz_h)
        box_br = (int(frame_cx) + dz_w, int(frame_cy) + dz_h)
        inside = abs(dx_norm) < DEAD_ZONE_X and abs(dy_norm) < DEAD_ZONE_Y
        cv2.rectangle(annotated_frame, box_tl, box_br,
                      (0, 255, 0) if inside else (0, 0, 255), 2)

    state = _determine_state(object_detected)
    print("GOING THROUGH execute_state()")
    _execute_state(state, dx_norm, dy_norm)

    # HUD─
    l, r, f, b = _get_distances()
    hud = cv2.FONT_HERSHEY_SIMPLEX

    cv2.putText(annotated_frame, f"State: {state}",               (10, 30),  hud, 0.8, (0, 255, 255), 2)
    cv2.putText(annotated_frame, f"L: {l:.1f}cm  R: {r:.1f}cm",  (10, 60),  hud, 0.8, (0, 255, 255), 2)
    cv2.putText(annotated_frame, f"Front: {f:.1f}cm",             (10, 90),  hud, 0.8, (0, 255, 255), 2)
    back_color = (0, 0, 255) if b < BACK_OBSTACLE_CM else (0, 255, 255)   # red when blocked
    cv2.putText(annotated_frame, f"Back: {b:.1f}cm",              (10, 120), hud, 0.8, back_color,     2)
    cv2.putText(annotated_frame, f"Steer ch{STEER_CHANNEL}: {kit.servo[STEER_CHANNEL].angle:.0f}°  "
                                 f"Tilt ch{TILT_CHANNEL}: {_tilt_angle:.0f}°",
                                 (10, 150), hud, 0.8, (0, 255, 255), 2)

    fps      = 1000 / results[0].speed['inference']
    fps_text = f"FPS: {fps:.1f}"
    tw, _    = cv2.getTextSize(fps_text, hud, 1, 2)[0]
    cv2.putText(annotated_frame, fps_text,
                (annotated_frame.shape[1] - tw - 10, 30), hud, 1, (255, 255, 255), 2, cv2.LINE_AA)

    cv2.imshow("Camera", annotated_frame)
    if cv2.waitKey(1) == ord("q"):
        movement.stop()
        kit.servo[STEER_CHANNEL].angle = 90.0   # centre on quit
        kit.servo[TILT_CHANNEL].angle  = 90.0
        break

cv2.destroyAllWindows()
