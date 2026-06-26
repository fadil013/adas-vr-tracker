import cv2
import numpy as np
import math
import os
import RPi.GPIO as GPIO
import time

# ===== TURN CAMERA LED ON =====
os.system("sudo sh -c 'echo 1 > /sys/class/leds/led1/brightness'")

# ===== L298N MOTOR SETUP =====
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

IN1, IN2, IN3, IN4 = 22, 23, 17, 27
ENA, ENB = 19, 18

GPIO.setup([IN1, IN2, IN3, IN4], GPIO.OUT)
GPIO.setup([ENA, ENB], GPIO.OUT)

pwmA = GPIO.PWM(ENA, 1000)
pwmB = GPIO.PWM(ENB, 1000)
pwmA.start(0)
pwmB.start(0)

def clamp_pwm(v):
    return max(0, min(80, int(v)))

def move_forward(speed):
    s = clamp_pwm(speed)
    GPIO.output(IN1, True)
    GPIO.output(IN2, False)
    GPIO.output(IN3, True)
    GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(s)
    pwmB.ChangeDutyCycle(s)

def turn_left(speed):
    s = clamp_pwm(speed)
    GPIO.output(IN1, False)
    GPIO.output(IN2, False)
    GPIO.output(IN3, True)
    GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(0)
    pwmB.ChangeDutyCycle(s)

def turn_right(speed):
    s = clamp_pwm(speed)
    GPIO.output(IN1, True)
    GPIO.output(IN2, False)
    GPIO.output(IN3, False)
    GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(s-10)
    pwmB.ChangeDutyCycle(0)

def stop_motors():
    GPIO.output([IN1, IN2, IN3, IN4], False)
    pwmA.ChangeDutyCycle(0)
    pwmB.ChangeDutyCycle(0)


# ===== ADAS VISUAL SYSTEM =====
aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
params = cv2.aruco.DetectorParameters_create()

cap = cv2.VideoCapture(0)
cap.set(3, 640)
cap.set(4, 480)

# --- Distance estimation variables ---
MARKER_SIZE_CM = 4.0       # Your marker size
FOCAL_LENGTH = 598.68      # Your calibrated focal length

# --- Accurate Distance Calculation ---
def estimate_distance_cm(area):
    if area < 1:
        return 0

    pixel_side = math.sqrt(area)
    distance_cm = (MARKER_SIZE_CM * FOCAL_LENGTH) / pixel_side
    return distance_cm


# --- Compass ---
def draw_compass(img, angle):
    h, w = img.shape[:2]
    cx, cy = 100, h - 100
    rad = 60
    cv2.circle(img, (cx, cy), rad, (255,255,255), 2)
    ang = math.radians(angle)
    nx = int(cx + rad * math.sin(ang))
    ny = int(cy - rad * math.cos(ang))
    cv2.line(img, (cx, cy), (nx, ny), (0, 200, 255), 4)
    cv2.putText(img, "Compass", (cx - 40, cy + 80),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,255), 2)


# --- Lane bezier drawing ---
def draw_bezier(img, p0, p1, p2, color, thickness):
    pts = []
    for t in np.linspace(0, 1, 40):
        x = int((1-t)**2 * p0[0] + 2*(1-t)*t * p1[0] + t*t * p2[0])
        y = int((1-t)**2 * p0[1] + 2*(1-t)*t * p1[1] + t*t * p2[1])
        pts.append((x, y))
    for i in range(len(pts)-1):
        cv2.line(img, pts[i], pts[i+1], color, thickness)


print("ADAS + MOTOR system running...")

STOP_DIST = 20
SLOW_DIST = 30
MAX_SPEED = 100
MIN_SPEED = 40


# ============= MAIN LOOP =============
while True:
    ret, frame = cap.read()
    if not ret:
        continue

    h, w = frame.shape[:2]
    cx = w // 2

    road_color = (0, 160, 0)

    corners, ids, _ = cv2.aruco.detectMarkers(frame, aruco_dict, parameters=params)

    direction = "CENTER"
    offset = 0
    steer_angle = 0
    status = "MOVE"
    dist_cm = 0

    if ids is not None:
        for corn in corners:
            pts = corn[0].astype(int)
            mx = int(pts[:, 0].mean())
            offset = mx - cx
            steer_angle = (w//2 - mx) * 0.20

            area = cv2.contourArea(pts)
            dist_cm = estimate_distance_cm(area)

            # Motor logic based on distance
            if dist_cm < STOP_DIST:
                status = "STOP"
                road_color = (0, 0, 255)
                stop_motors()

            else:
                status = "MOVE"
                road_color = (0, 160, 0)

                # speed curve
                if dist_cm > SLOW_DIST:
                    speed = MAX_SPEED
                else:
                    speed = MIN_SPEED + (MAX_SPEED - MIN_SPEED) * \
                            ((dist_cm - STOP_DIST) / (SLOW_DIST - STOP_DIST))

                if offset < -40:
                    direction = "LEFT"
                    turn_left(speed)
                elif offset > 40:
                    direction = "RIGHT"
                    turn_right(speed)
                else:
                    direction = "STRAIGHT"
                    move_forward(speed)

            cv2.polylines(frame, [pts], True, (0,255,0), 2)
            cv2.circle(frame, (mx, mx), 6, (0,0,255), -1)

    else:
        stop_motors()
        status = "SEARCH"
        road_color = (0, 0, 255)

    # --- 3D ROAD ---
    overlay = frame.copy()
    road_poly = np.array([
        [int(w*0.05), h],
        [int(w*0.40), int(h*0.45)],
        [int(w*0.60), int(h*0.45)],
        [int(w*0.95), h]
    ])
    cv2.fillPoly(overlay, [road_poly], road_color)
    frame = cv2.addWeighted(overlay, 0.45, frame, 0.55, 0)

    # --- Lane lines ---
    off = int(offset * 0.4)
    draw_bezier(frame, (int(w*0.25), h), (int(w*0.33 + off*0.5), int(h*0.60)),
                (int(w*0.40 + off), int(h*0.40)), (0,255,230), 8)
    draw_bezier(frame, (int(w*0.75), h), (int(w*0.66 + off*0.5), int(h*0.60)),
                (int(w*0.60 + off), int(h*0.40)), (0,255,230), 8)

    # --- HUD ---
    cv2.putText(frame, status, (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 1,
                (0,255,0) if status=="MOVE" else (0,0,255), 3)

    cv2.putText(frame, f"Dist: {dist_cm:.1f} cm", (20, 80),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255,255,255), 2)

    cv2.putText(frame, direction, (int(w*0.42), 50),
                cv2.FONT_HERSHEY_SIMPLEX, 1, (255,255,255), 2)

    draw_compass(frame, steer_angle)

    cv2.imshow("ADAS Tracker + Motor Control", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break


# ===== CLEANUP =====
stop_motors()
GPIO.cleanup()
cap.release()
cv2.destroyAllWindows()
os.system("sudo sh -c 'echo 0 > /sys/class/leds/led1/brightness'")
