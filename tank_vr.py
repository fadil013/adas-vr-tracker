import cv2
import numpy as np
import math
import os
import RPi.GPIO as GPIO
import time
import asyncio
import json
import threading
import ssl
import pigpio
from http.server import HTTPServer, BaseHTTPRequestHandler

# =====================================================================
#  TANK VR — single file
#  Ports:  8080 = MJPEG stream
#          8765 = WebSocket (gyro input)
#          8888 = VR viewer HTML page
# =====================================================================

# ===== CAMERA LED =====
os.system("sudo sh -c 'echo 1 > /sys/class/leds/led1/brightness'")

# ===== L298N MOTOR PINS =====
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)
IN1, IN2, IN3, IN4 = 22, 23, 17, 27
ENA, ENB = 19, 18
GPIO.setup([IN1, IN2, IN3, IN4], GPIO.OUT)
GPIO.setup([ENA, ENB], GPIO.OUT)
pwmA = GPIO.PWM(ENA, 1000); pwmA.start(0)
pwmB = GPIO.PWM(ENB, 1000); pwmB.start(0)

# ===== PAN/TILT SERVO PINS =====
PAN_PIN  = 12   # yaw  → left/right
TILT_PIN = 13   # pitch → up/down
pi = pigpio.pi()
if not pi.connected:
    raise RuntimeError("pigpio daemon not running — run: sudo pigpiod")
pi.set_servo_pulsewidth(PAN_PIN,  1500)
pi.set_servo_pulsewidth(TILT_PIN, 1500)

# ===== SHARED STATE =====
latest_jpeg   = b""
frame_lock    = threading.Lock()
head_lock     = threading.Lock()
head_state    = {"yaw": 0.0, "pitch": 0.0}

# =====================================================================
#  MOTOR HELPERS
# =====================================================================
def clamp(v): return max(0, min(80, int(v)))

def move_forward(s):
    s = clamp(s)
    GPIO.output(IN1, True);  GPIO.output(IN2, False)
    GPIO.output(IN3, True);  GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(s); pwmB.ChangeDutyCycle(s)

def turn_left(s):
    s = clamp(s)
    GPIO.output(IN1, False); GPIO.output(IN2, False)
    GPIO.output(IN3, True);  GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(0); pwmB.ChangeDutyCycle(s)

def turn_right(s):
    s = clamp(s)
    GPIO.output(IN1, True);  GPIO.output(IN2, False)
    GPIO.output(IN3, False); GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(s - 10); pwmB.ChangeDutyCycle(0)

def stop_motors():
    GPIO.output([IN1, IN2, IN3, IN4], False)
    pwmA.ChangeDutyCycle(0); pwmB.ChangeDutyCycle(0)

# =====================================================================
#  SERVO HELPER
# =====================================================================
def angle_to_pulse(angle, lo=-90, hi=90):
    angle = max(lo, min(hi, angle))
    return int(500 + (angle - lo) / (hi - lo) * 2000)

# =====================================================================
#  VR VIEWER HTML  (embedded so no separate file needed)
# =====================================================================
VR_HTML = b"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Tank VR</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#000;width:100vw;height:100vh;overflow:hidden;font-family:monospace}
#vr{display:none;width:100%;height:100%;position:relative}
.eye{position:absolute;top:0;width:50%;height:100%;overflow:hidden}
#le{left:0;border-right:2px solid #111}
#re{right:0}
.eye img{width:100%;height:100%;object-fit:cover}
.dot{position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);
     width:6px;height:6px;border-radius:50%;background:rgba(255,255,255,.4);
     pointer-events:none;z-index:10}
.hud{position:absolute;top:10px;left:10px;color:#0ff;font-size:11px;
     line-height:1.7;text-shadow:0 0 4px #000;pointer-events:none}
#bar{position:absolute;bottom:0;left:0;right:0;height:26px;
     background:rgba(0,0,0,.6);display:flex;align-items:center;
     justify-content:center;gap:20px;color:#0ff;font-size:11px;z-index:20}
#wd{width:8px;height:8px;border-radius:50%;background:#f00;display:inline-block;margin-right:4px}
#wd.ok{background:#0f0}
#splash{position:absolute;inset:0;background:#000;display:flex;flex-direction:column;
        align-items:center;justify-content:center;gap:16px;color:#fff;z-index:100}
#splash h1{font-size:22px;letter-spacing:2px;color:#0ff}
#splash p{font-size:12px;color:#888;text-align:center;padding:0 20px}
#ip{background:#111;border:1px solid #333;color:#fff;padding:10px 14px;
    font-size:15px;border-radius:8px;width:210px;text-align:center}
#btn{background:#0ff;color:#000;border:none;padding:12px 32px;font-size:15px;
     font-weight:bold;border-radius:8px;cursor:pointer}
</style>
</head>
<body>
<div id="splash">
  <h1>&#9113; TANK VR</h1>
  <p>Enter Raspberry Pi IP address</p>
  <input id="ip" type="text" placeholder="192.168.1.100">
  <button id="btn" onclick="go()">ENTER VR</button>
  <p style="font-size:11px;color:#555">Stream :8080 &nbsp;|&nbsp; Gyro WS :8765</p>
</div>
<div id="vr">
  <div class="eye" id="le">
    <img id="li" src="" alt="">
    <div class="hud">
      YAW: <span id="hy">--</span>&deg;<br>
      PITCH: <span id="hp">--</span>&deg;<br>
      WS: <span id="hw">--</span>
    </div>
  </div>
  <div class="eye" id="re"><img id="ri" src="" alt=""></div>
  <div class="dot"></div>
  <div id="bar">
    <span><span id="wd"></span>Gyro</span>
    <span id="fps">-- fps</span>
    <span id="ss">connecting...</span>
  </div>
</div>
<script>
let ws=null,pip="",fc=0,lt=Date.now(),ls=0;
function go(){
  pip=document.getElementById("ip").value.trim()||"192.168.1.100";
  if(typeof DeviceOrientationEvent!="undefined"&&
     typeof DeviceOrientationEvent.requestPermission=="function"){
    DeviceOrientationEvent.requestPermission().then(s=>{if(s=="granted")launch()}).catch(console.error);
  } else { launch(); }
}
function launch(){
  document.getElementById("splash").style.display="none";
  document.getElementById("vr").style.display="block";
  const u="http://"+pip+":8080/stream";
  document.getElementById("li").src=u;
  document.getElementById("ri").src=u;
  document.getElementById("li").onload=()=>document.getElementById("ss").textContent="stream OK";
  document.getElementById("li").onerror=()=>document.getElementById("ss").textContent="stream ERR";
  cws(); requestAnimationFrame(floop);
  if("wakeLock" in navigator) navigator.wakeLock.request("screen").catch(()=>{});
}
function cws(){
  ws=new WebSocket("ws://"+pip+":8765");
  ws.onopen=()=>{document.getElementById("wd").classList.add("ok");document.getElementById("hw").textContent="OK";}
  ws.onclose=()=>{document.getElementById("wd").classList.remove("ok");document.getElementById("hw").textContent="RETRY";setTimeout(cws,2000);}
  ws.onerror=()=>ws.close();
}
window.addEventListener("deviceorientation",e=>{
  const n=Date.now();if(n-ls<50)return;ls=n;
  const y=e.alpha||0,p=e.beta||0,r=e.gamma||0;
  document.getElementById("hy").textContent=y.toFixed(1);
  document.getElementById("hp").textContent=p.toFixed(1);
  if(ws&&ws.readyState===1) ws.send(JSON.stringify({yaw:y,pitch:p,roll:r}));
},true);
function floop(){
  fc++;const n=Date.now();
  if(n-lt>=1000){document.getElementById("fps").textContent=fc+" fps";fc=0;lt=n;}
  requestAnimationFrame(floop);
}
</script>
</body>
</html>"""

# =====================================================================
#  HTTP SERVERS  (MJPEG stream + HTML page)
# =====================================================================
class StreamHandler(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type","multipart/x-mixed-replace; boundary=frame")
            self.send_header("Access-Control-Allow-Origin","*")
            self.end_headers()
            try:
                while True:
                    with frame_lock:
                        jpg = latest_jpeg
                    if jpg:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n")
                        self.wfile.write(jpg)
                        self.wfile.write(b"\r\n")
                    time.sleep(0.033)
            except: pass
        else:
            self.send_response(404); self.end_headers()

class PageHandler(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type","text/html")
        self.end_headers()
        self.wfile.write(VR_HTML)

def run_stream_server():
    HTTPServer(("0.0.0.0", 8080), StreamHandler).serve_forever()

def run_page_server():
    srv = HTTPServer(("0.0.0.0", 8888), PageHandler)
    cert = os.path.join(os.path.dirname(__file__), "cert.pem")
    key  = os.path.join(os.path.dirname(__file__), "key.pem")
    if os.path.exists(cert) and os.path.exists(key):
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(cert, key)
        srv.socket = ctx.wrap_socket(srv.socket, server_side=True)
        print("VR page   →  https://<PI_IP>:8888")
    else:
        print("VR page   →  http://<PI_IP>:8888  (HTTP only — iOS gyro won't work)")
    srv.serve_forever()

# =====================================================================
#  WEBSOCKET SERVER  (gyro input → servo)
# =====================================================================
async def gyro_handler(websocket, path=None):
    print(f"Phone connected: {websocket.remote_address}")
    try:
        async for msg in websocket:
            try:
                d = json.loads(msg)
                yaw   = float(d.get("yaw",   0))
                pitch = float(d.get("pitch", 0))
                with head_lock:
                    head_state["yaw"]   = yaw
                    head_state["pitch"] = pitch
                pan   = max(-90, min(90, yaw - 180))
                tilt  = max(-45, min(45, pitch))
                pi.set_servo_pulsewidth(PAN_PIN,  angle_to_pulse(pan))
                pi.set_servo_pulsewidth(TILT_PIN, angle_to_pulse(tilt))
            except: pass
    except: pass

async def ws_main():
    import websockets
    print("Gyro WS   →  ws://<PI_IP>:8765")
    async with websockets.serve(gyro_handler, "0.0.0.0", 8765):
        await asyncio.Future()

def run_ws():
    asyncio.run(ws_main())

# =====================================================================
#  START ALL SERVERS IN BACKGROUND THREADS
# =====================================================================
threading.Thread(target=run_stream_server, daemon=True).start()
threading.Thread(target=run_page_server,   daemon=True).start()
threading.Thread(target=run_ws,            daemon=True).start()

# =====================================================================
#  ADAS VISION SETUP
# =====================================================================
aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
params     = cv2.aruco.DetectorParameters_create()

cap = cv2.VideoCapture(0)
cap.set(3, 640); cap.set(4, 480)

MARKER_CM  = 4.0
FOCAL_LEN  = 598.68
STOP_DIST  = 20
SLOW_DIST  = 30
MAX_SPEED  = 100
MIN_SPEED  = 40

def est_dist(area):
    return (MARKER_CM * FOCAL_LEN) / math.sqrt(area) if area > 1 else 0

def draw_compass(img, angle):
    h, w = img.shape[:2]
    cx, cy, r = 100, h-100, 60
    cv2.circle(img, (cx, cy), r, (255,255,255), 2)
    a = math.radians(angle)
    cv2.line(img, (cx, cy),
             (int(cx + r*math.sin(a)), int(cy - r*math.cos(a))),
             (0, 200, 255), 4)
    cv2.putText(img, "Compass", (cx-40, cy+80),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,255,255), 2)

def bezier(img, p0, p1, p2, col, thick):
    pts = [(int((1-t)**2*p0[0]+2*(1-t)*t*p1[0]+t*t*p2[0]),
            int((1-t)**2*p0[1]+2*(1-t)*t*p1[1]+t*t*p2[1]))
           for t in np.linspace(0,1,40)]
    for i in range(len(pts)-1):
        cv2.line(img, pts[i], pts[i+1], col, thick)

print("\n========================================")
print("  TANK VR — all systems starting...")
print("========================================")
print(f"  Run: python3 tank_vr.py")
print(f"  Then open phone browser:")
print(f"  https://<PI_IP>:8888")
print("========================================\n")

# =====================================================================
#  MAIN LOOP
# =====================================================================
while True:
    ret, frame = cap.read()
    if not ret: continue

    h, w = frame.shape[:2]
    cx = w // 2
    road_col = (0, 160, 0)

    corners, ids, _ = cv2.aruco.detectMarkers(frame, aruco_dict, parameters=params)
    direction = "CENTER"; offset = 0; steer = 0
    status = "MOVE"; dist = 0

    if ids is not None:
        for corn in corners:
            pts = corn[0].astype(int)
            mx  = int(pts[:,0].mean())
            offset = mx - cx
            steer  = (cx - mx) * 0.20
            dist   = est_dist(cv2.contourArea(pts))

            if dist < STOP_DIST:
                status = "STOP"; road_col = (0,0,255); stop_motors()
            else:
                status = "MOVE"; road_col = (0,160,0)
                speed = MAX_SPEED if dist > SLOW_DIST else \
                        MIN_SPEED + (MAX_SPEED-MIN_SPEED)*((dist-STOP_DIST)/(SLOW_DIST-STOP_DIST))
                if   offset < -40: direction="LEFT";     turn_left(speed)
                elif offset >  40: direction="RIGHT";    turn_right(speed)
                else:              direction="STRAIGHT"; move_forward(speed)

            cv2.polylines(frame, [pts], True, (0,255,0), 2)
            cv2.circle(frame, (mx, int(pts[:,1].mean())), 6, (0,0,255), -1)
    else:
        stop_motors(); status="SEARCH"; road_col=(0,0,255)

    # Road overlay
    ov = frame.copy()
    cv2.fillPoly(ov, [np.array([[int(w*.05),h],[int(w*.40),int(h*.45)],
                                [int(w*.60),int(h*.45)],[int(w*.95),h]])], road_col)
    frame = cv2.addWeighted(ov, 0.45, frame, 0.55, 0)

    # Lane lines
    off = int(offset*0.4)
    bezier(frame,(int(w*.25),h),(int(w*.33+off*.5),int(h*.60)),(int(w*.40+off),int(h*.40)),(0,255,230),8)
    bezier(frame,(int(w*.75),h),(int(w*.66+off*.5),int(h*.60)),(int(w*.60+off),int(h*.40)),(0,255,230),8)

    # HUD
    cv2.putText(frame, status,          (20,40),  cv2.FONT_HERSHEY_SIMPLEX, 1,
                (0,255,0) if status=="MOVE" else (0,0,255), 3)
    cv2.putText(frame, f"Dist:{dist:.1f}cm", (20,80),  cv2.FONT_HERSHEY_SIMPLEX, 0.9,(255,255,255),2)
    cv2.putText(frame, direction,        (int(w*.42),50), cv2.FONT_HERSHEY_SIMPLEX, 1,(255,255,255),2)

    with head_lock:
        hy, hp = head_state["yaw"], head_state["pitch"]
    cv2.putText(frame, f"Head Y:{hy:.0f} P:{hp:.0f}", (20,115),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,220,255), 2)

    draw_compass(frame, steer)

    _, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
    with frame_lock:
        latest_jpeg = jpg.tobytes()

    cv2.imshow("TANK VR", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# ===== CLEANUP =====
stop_motors()
pi.set_servo_pulsewidth(PAN_PIN, 0)
pi.set_servo_pulsewidth(TILT_PIN, 0)
pi.stop()
GPIO.cleanup()
cap.release()
cv2.destroyAllWindows()
os.system("sudo sh -c 'echo 0 > /sys/class/leds/led1/brightness'")
