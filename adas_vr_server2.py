"""
ADAS VR Server — single file, drop on Pi and run.
Servo control via PCA9685 (I2C) using adafruit_servokit.
Pan servo  → Channel 0  (left/right, controlled by phone yaw)
Tilt servo → Channel 1  (up/down,   controlled by phone pitch)

Setup:
  pip3 install adafruit-circuitpython-servokit websockets opencv-python numpy
  sudo pigpiod   (only needed for motors, not servos)
  openssl req -x509 -newkey rsa:2048 -keyout key.pem -out cert.pem \
    -days 3650 -nodes -subj "/CN=tank-vr"
  sudo raspi-config → Interface Options → I2C → Enable

Run:
  python3 adas_vr_server.py

Phone:
  https://192.168.10.151:8443/
"""

import cv2, numpy as np, math, os, time, threading, asyncio, json, ssl, socket
import RPi.GPIO as GPIO
import websockets
import smbus2
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn

# ─────────────────────────────────────────────
# EMBEDDED VR PAGE
# ─────────────────────────────────────────────
VR_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<title>ADAS VR</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#000;overflow:hidden;font-family:monospace;color:#fff;touch-action:none}

#setup{
  display:flex;flex-direction:column;align-items:center;
  justify-content:center;height:100vh;gap:18px;
  background:radial-gradient(ellipse at center,#0a1a2e 0%,#000 70%);
}
#setup h1{font-size:1.5rem;color:#0ff;letter-spacing:3px;text-transform:uppercase}
#setup p{font-size:.75rem;color:#555;text-align:center;max-width:300px;line-height:1.6}
#ipInput{
  font-size:1.1rem;padding:12px 18px;width:260px;text-align:center;
  background:#0a1a2e;border:2px solid #0ff;border-radius:10px;color:#fff;
  outline:none;letter-spacing:2px
}
#enterBtn{
  padding:14px 40px;font-size:1.1rem;font-weight:700;letter-spacing:2px;
  background:linear-gradient(135deg,#00e5ff,#0070cc);
  color:#000;border:none;border-radius:10px;cursor:pointer;
  box-shadow:0 0 20px #0ff4;transition:transform .1s
}
#enterBtn:active{transform:scale(.96)}

#vr{display:none;width:100vw;height:100vh;position:relative}

.eye{
  position:absolute;top:0;height:100%;width:50%;overflow:hidden;background:#000;
}
#eyeL{left:0}
#eyeR{left:50%}

.eye img{
  width:100%;height:100%;object-fit:contain;
  filter:contrast(1.1) saturate(1.15) brightness(1.05);
}

.eye::after{
  content:'';position:absolute;inset:0;pointer-events:none;
  background:radial-gradient(ellipse 70% 70% at 50% 50%,transparent 55%,rgba(0,0,0,.7) 100%);
}

#bridge{
  position:absolute;left:50%;top:0;transform:translateX(-50%);
  width:6px;height:100%;background:#000;z-index:50;
}

.xhair{
  position:absolute;top:50%;left:50%;z-index:60;pointer-events:none;
  transform:translate(-50%,-50%);
}
.xhair svg{width:36px;height:36px;opacity:.7}

#hud{
  position:absolute;top:12px;left:10px;z-index:70;
  font-size:.68rem;line-height:1.9;
  background:rgba(0,0,0,.5);padding:6px 10px;border-radius:6px;
  color:#0ff;pointer-events:none;
}

#err{
  position:absolute;bottom:18px;left:50%;transform:translateX(-50%);
  color:#f55;font-size:.75rem;z-index:80;text-align:center;
}
</style>
</head>
<body>

<div id="setup">
  <h1>ADAS VR</h1>
  <input id="ipInput" type="text" inputmode="decimal"
         placeholder="Pi IP  e.g. 192.168.10.151"
         value="192.168.10.151"
         autocomplete="off" autocorrect="off" spellcheck="false">
  <button id="enterBtn">ENTER VR</button>
  <p>Phone and Pi must share the same Wi-Fi.<br>
     Tap Advanced then Proceed on the cert warning.</p>
</div>

<div id="vr">
  <div class="eye" id="eyeL">
    <img id="imgL" src="" alt="" draggable="false">
    <div class="xhair">
      <svg viewBox="0 0 36 36">
        <line x1="18" y1="4"  x2="18" y2="32" stroke="#0ff" stroke-width="1.5"/>
        <line x1="4"  y1="18" x2="32" y2="18" stroke="#0ff" stroke-width="1.5"/>
        <circle cx="18" cy="18" r="4" fill="none" stroke="#0ff" stroke-width="1.2"/>
      </svg>
    </div>
  </div>

  <div id="bridge"></div>

  <div class="eye" id="eyeR">
    <img id="imgR" src="" alt="" draggable="false">
    <div class="xhair">
      <svg viewBox="0 0 36 36">
        <line x1="18" y1="4"  x2="18" y2="32" stroke="#0ff" stroke-width="1.5"/>
        <line x1="4"  y1="18" x2="32" y2="18" stroke="#0ff" stroke-width="1.5"/>
        <circle cx="18" cy="18" r="4" fill="none" stroke="#0ff" stroke-width="1.2"/>
      </svg>
    </div>
  </div>

  <div id="hud">
    <div id="hudStatus">Connecting...</div>
    <div id="hudGyro">Head: waiting</div>
    <div id="hudCam">Pan: --</div>
    <div id="hudFPS">FPS: --</div>
  </div>
  <div id="err"></div>
</div>

<script>
'use strict';
let ws=null, piIP='', baseYaw=null, basePitch=null;
let frameCount=0, lastFPS=performance.now();
let smoothYaw=0, smoothPitch=0;
const ALPHA=0.15;

document.getElementById('enterBtn').addEventListener('click', startVR);
document.getElementById('ipInput').addEventListener('keydown', e=>{
  if(e.key==='Enter') startVR();
});

document.getElementById('vr').addEventListener('click', ()=>{
  document.documentElement.requestFullscreen &&
    document.documentElement.requestFullscreen();
  screen.orientation && screen.orientation.lock('landscape').catch(()=>{});
});

function startVR(){
  piIP = document.getElementById('ipInput').value.trim();
  if(!piIP){ alert('Enter the Pi IP address first.'); return; }

  document.getElementById('setup').style.display='none';
  document.getElementById('vr').style.display='block';

  document.documentElement.requestFullscreen &&
    document.documentElement.requestFullscreen();
  screen.orientation && screen.orientation.lock('landscape').catch(()=>{});

  const src = 'http://'+piIP+':8080/stream';
  document.getElementById('imgL').src = src;
  document.getElementById('imgR').src = src;
  document.getElementById('imgL').addEventListener('load', ()=>{ frameCount++; });

  connectWS();
  requestGyro();
  setInterval(updateFPS, 1000);
}

function connectWS(){
  try{
    ws = new WebSocket('ws://'+piIP+':8765');
    ws.onopen  = ()=>setStatus('Connected');
    ws.onclose = ()=>{ setStatus('Reconnecting...'); setTimeout(connectWS,3000); };
    ws.onerror = ()=>showErr('WebSocket error');
  }catch(e){ showErr(e.message); }
}

function sendGyro(y,p){
  if(ws && ws.readyState===WebSocket.OPEN)
    ws.send(JSON.stringify({yaw:+y.toFixed(2), pitch:+p.toFixed(2)}));
}

function requestGyro(){
  if(typeof DeviceOrientationEvent!=='undefined' &&
     typeof DeviceOrientationEvent.requestPermission==='function'){
    DeviceOrientationEvent.requestPermission()
      .then(s=>{ if(s==='granted') listenGyro(); else showErr('Gyro permission denied'); })
      .catch(showErr);
  } else { listenGyro(); }
}

function listenGyro(){
  window.addEventListener('deviceorientation', e=>{
    const ry=e.alpha??0, rp=e.beta??0;
    if(baseYaw===null)   baseYaw   = ry;
    if(basePitch===null) basePitch = rp;

    const rawY = ((ry - baseYaw  + 540)%360)-180;
    const rawP =   rp - basePitch;

    smoothYaw   = ALPHA*rawY   + (1-ALPHA)*smoothYaw;
    smoothPitch = ALPHA*rawP   + (1-ALPHA)*smoothPitch;

    sendGyro(smoothYaw, smoothPitch);

    document.getElementById('hudGyro').textContent =
      'Head: '+smoothYaw.toFixed(1)+'deg';
    document.getElementById('hudCam').textContent =
      'Pan: '+(90-smoothYaw).toFixed(0)+'deg';
  }, true);
}

function updateFPS(){
  const now=performance.now(), dt=(now-lastFPS)/1000;
  document.getElementById('hudFPS').textContent='FPS: '+(frameCount/dt).toFixed(1);
  frameCount=0; lastFPS=now;
}

function setStatus(m){ document.getElementById('hudStatus').textContent=m; }
function showErr(m){   document.getElementById('err').textContent=m; }
</script>
</body>
</html>
""".encode('utf-8')

# ─────────────────────────────────────────────
# MOTOR SETUP (L298N)
# ─────────────────────────────────────────────
os.system("sudo sh -c 'echo 1 > /sys/class/leds/led1/brightness'")

GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

IN1, IN2, IN3, IN4 = 22, 23, 17, 27
ENA, ENB = 19, 18
GPIO.setup([IN1, IN2, IN3, IN4], GPIO.OUT)
GPIO.setup([ENA, ENB], GPIO.OUT)
pwmA = GPIO.PWM(ENA, 1000); pwmA.start(0)
pwmB = GPIO.PWM(ENB, 1000); pwmB.start(0)

def clamp_pwm(v): return max(0, min(80, int(v)))

def move_forward(speed):
    s = clamp_pwm(speed)
    GPIO.output(IN1, True);  GPIO.output(IN2, False)
    GPIO.output(IN3, True);  GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(s); pwmB.ChangeDutyCycle(s)

def turn_left(speed):
    s = clamp_pwm(speed)
    GPIO.output(IN1, False); GPIO.output(IN2, False)
    GPIO.output(IN3, True);  GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(0); pwmB.ChangeDutyCycle(s)

def turn_right(speed):
    s = clamp_pwm(speed)
    GPIO.output(IN1, True);  GPIO.output(IN2, False)
    GPIO.output(IN3, False); GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(s - 10); pwmB.ChangeDutyCycle(0)

def stop_motors():
    GPIO.output([IN1, IN2, IN3, IN4], False)
    pwmA.ChangeDutyCycle(0); pwmB.ChangeDutyCycle(0)

# ─────────────────────────────────────────────
# PCA9685 SERVO DRIVER (pure smbus2, Python 3.7 safe)
# Channel 0 = Pan  (left/right)
# Channel 1 = Tilt (up/down)
# ─────────────────────────────────────────────
class PCA9685:
    # MG90S pulse widths (microseconds)
    PULSE_MIN_US  = 500    # 0 degrees
    PULSE_MID_US  = 1500   # 90 degrees  ← exact center
    PULSE_MAX_US  = 2500   # 180 degrees
    PERIOD_US     = 20000  # 50Hz = 20ms
    RESOLUTION    = 4096   # 12-bit

    def __init__(self, address=0x40, bus=1):
        self.bus     = smbus2.SMBus(bus)
        self.address = address
        self.bus.write_byte_data(self.address, 0x00, 0x00)
        time.sleep(0.05)
        self._set_freq(50)

    def _set_freq(self, freq):
        prescale = int(round(25000000.0 / (self.RESOLUTION * freq)) - 1)
        old      = self.bus.read_byte_data(self.address, 0x00)
        self.bus.write_byte_data(self.address, 0x00, (old & 0x7F) | 0x10)
        self.bus.write_byte_data(self.address, 0xFE, prescale)
        self.bus.write_byte_data(self.address, 0x00, old)
        time.sleep(0.005)
        self.bus.write_byte_data(self.address, 0x00, old | 0x80)

    def set_angle(self, channel, angle):
        angle    = max(0, min(180, float(angle)))
        # Convert angle → pulse width in µs, then → ticks
        # 0°=500µs, 90°=1500µs (exact center), 180°=2500µs
        pulse_us = self.PULSE_MIN_US + (angle / 180.0) * (self.PULSE_MAX_US - self.PULSE_MIN_US)
        ticks    = int(round(pulse_us / self.PERIOD_US * self.RESOLUTION))
        reg      = 0x06 + 4 * channel
        self.bus.write_byte_data(self.address, reg,     0)
        self.bus.write_byte_data(self.address, reg + 1, 0)
        self.bus.write_byte_data(self.address, reg + 2, ticks & 0xFF)
        self.bus.write_byte_data(self.address, reg + 3, ticks >> 8)

pca = PCA9685()
pca.set_angle(0, 90)   # pan starts at exact center = 1500µs = 90°

PAN_MIN, PAN_MAX = 20, 160

head_lock = threading.Lock()
head_yaw  = 0.0

def apply_servos(yaw, pitch=0):
    yaw       = max(-70.0, min(70.0, float(yaw)))  # ±70 maps to 20°–160°
    pan_angle = 90.0 + yaw              # center=90°, right=160°, left=20°
    pan_angle = max(PAN_MIN, min(PAN_MAX, pan_angle))
    pca.set_angle(0, pan_angle)

# ─────────────────────────────────────────────
# ADAS (ArUco + lane overlay)
# ─────────────────────────────────────────────
aruco_dict   = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
aruco_params = cv2.aruco.DetectorParameters_create()

cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

MARKER_SIZE_CM = 4.0
FOCAL_LENGTH   = 598.68
STOP_DIST, SLOW_DIST = 20, 30
MAX_SPEED, MIN_SPEED = 100, 40

def estimate_distance_cm(area):
    return 0 if area < 1 else (MARKER_SIZE_CM * FOCAL_LENGTH) / math.sqrt(area)

def draw_compass(img, angle):
    h, w = img.shape[:2]
    cx, cy, r = 80, h - 80, 50
    cv2.circle(img, (cx, cy), r, (255, 255, 255), 2)
    a = math.radians(angle)
    cv2.line(img, (cx, cy),
             (int(cx + r * math.sin(a)), int(cy - r * math.cos(a))),
             (0, 200, 255), 3)
    cv2.putText(img, "N", (cx - 5, cy - r - 6),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

def draw_bezier(img, p0, p1, p2, color, thickness):
    pts = [(int((1-t)**2*p0[0]+2*(1-t)*t*p1[0]+t*t*p2[0]),
            int((1-t)**2*p0[1]+2*(1-t)*t*p1[1]+t*t*p2[1]))
           for t in np.linspace(0, 1, 40)]
    for i in range(len(pts)-1):
        cv2.line(img, pts[i], pts[i+1], color, thickness)

# ─────────────────────────────────────────────
# MJPEG STREAM  :8080/stream
# ─────────────────────────────────────────────
frame_lock   = threading.Lock()
latest_frame = None

class MJPEGHandler(BaseHTTPRequestHandler):
    def log_message(self, *_): pass

    def do_GET(self):
        if self.path != "/stream":
            self.send_error(404); return
        self.send_response(200)
        self.send_header("Content-Type",
                         "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        try:
            while True:
                with frame_lock:
                    f = latest_frame
                if f is None:
                    time.sleep(0.03); continue
                ok, jpg = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 72])
                if not ok: continue
                data = jpg.tobytes()
                self.wfile.write(
                    ("--frame\r\nContent-Type: image/jpeg\r\n"
                     "Content-Length: {}\r\n\r\n".format(len(data))).encode()
                )
                self.wfile.write(data + b"\r\n")
                time.sleep(0.033)
        except (BrokenPipeError, ConnectionResetError):
            pass

class ThreadedHTTP(ThreadingMixIn, HTTPServer):
    daemon_threads = True

def start_mjpeg():
    s = ThreadedHTTP(("0.0.0.0", 8080), MJPEGHandler)
    s.serve_forever()

threading.Thread(target=start_mjpeg, daemon=True).start()

# ─────────────────────────────────────────────
# CONTROLLER PAGE HTML (Phone 2 — arrow buttons)
# ─────────────────────────────────────────────
CTRL_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>Tank Control</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
html,body{
  width:100%;height:100%;background:#0a0a0a;
  font-family:monospace;touch-action:none;
  user-select:none;overflow:hidden;
}

/* Top bar */
#bar{
  position:fixed;top:0;left:0;right:0;height:54px;
  background:#0a0a0a;border-bottom:1px solid #0ff2;
  display:flex;align-items:center;justify-content:center;gap:10px;
  z-index:10;padding:0 12px;
}
#ipIn{
  font-size:.9rem;padding:6px 10px;width:160px;text-align:center;
  background:#111;border:2px solid #0ff;border-radius:8px;
  color:#fff;outline:none;
}
#connBtn{
  padding:6px 14px;background:#0ff;color:#000;
  border:none;border-radius:8px;font-weight:700;
  cursor:pointer;font-size:.9rem;
}
#status{
  position:fixed;top:58px;left:50%;transform:translateX(-50%);
  font-size:.72rem;color:#555;z-index:10;
}
#cmdLabel{
  position:fixed;top:76px;left:50%;transform:translateX(-50%);
  font-size:1rem;color:#0ff;letter-spacing:2px;z-index:10;
  font-weight:700;
}

/* Two giant buttons */
#btns{
  position:fixed;top:54px;left:0;right:0;bottom:0;
  display:flex;gap:6px;padding:6px;
}
.bigbtn{
  flex:1;height:100%;border-radius:20px;
  background:#111;border:3px solid #0ff2;
  display:flex;flex-direction:column;
  align-items:center;justify-content:center;
  gap:10px;
  transition:background .08s, border-color .08s;
  cursor:pointer;
  -webkit-tap-highlight-color:transparent;
}
.bigbtn.pressed{
  background:#0ff2;border-color:#0ff;
}
.bigbtn svg{width:64px;height:64px;opacity:.7}
.bigbtn.pressed svg{opacity:1}
.bigbtn span{
  font-size:.75rem;color:#0ff8;letter-spacing:2px;text-transform:uppercase;
}

#centerBtn{
  position:fixed;bottom:18px;left:50%;transform:translateX(-50%);
  z-index:20;
}
#btnCenter{
  padding:14px 36px;background:#111;border:2px solid #0ff;
  color:#0ff;border-radius:12px;font-size:1rem;font-weight:700;
  letter-spacing:2px;cursor:pointer;
  -webkit-tap-highlight-color:transparent;
}
#btnCenter:active{background:#0ff2;}
</style>
</head>
<body>

<div id="bar">
  <input id="ipIn" type="text" value="192.168.10.151" placeholder="Pi IP"
         autocomplete="off" autocorrect="off" spellcheck="false">
  <button id="connBtn">CONNECT</button>
</div>

<div id="status">Disconnected</div>
<div id="cmdLabel">-</div>

<div id="btns">
  <!-- LEFT button -->
  <div class="bigbtn" id="btnL">
    <svg viewBox="0 0 64 64">
      <polygon points="48,8 16,32 48,56" fill="#0ff"/>
    </svg>
    <span>LEFT</span>
  </div>

  <!-- RIGHT button -->
  <div class="bigbtn" id="btnR">
    <svg viewBox="0 0 64 64">
      <polygon points="16,8 48,32 16,56" fill="#0ff"/>
    </svg>
    <span>RIGHT</span>
  </div>
</div>

<!-- CENTER button -->
<div id="centerBtn">
  <button id="btnCenter">&#9632; CENTER 90°</button>
</div>

<script>
'use strict';
let ws=null;
let leftDown=false, rightDown=false;
const SPEED=65;

document.getElementById('connBtn').addEventListener('click', connect);
document.getElementById('ipIn').addEventListener('keydown', e=>{
  if(e.key==='Enter') connect();
});

function connect(){
  const ip=document.getElementById('ipIn').value.trim();
  if(!ip) return;
  if(ws) ws.close();
  ws=new WebSocket('ws://'+ip+':8765');
  ws.onopen  =()=>setStatus('Connected');
  ws.onclose =()=>{ setStatus('Disconnected'); };
  ws.onerror =()=>setStatus('Error — check IP');
}

function send(cmd){
  if(ws && ws.readyState===WebSocket.OPEN)
    ws.send(JSON.stringify({cmd:cmd, speed:SPEED}));
}

function update(){
  let cmd='S', label='-';
  if(leftDown && rightDown){ cmd='F'; label='FORWARD'; }
  else if(leftDown)         { cmd='L'; label='LEFT';    }
  else if(rightDown)        { cmd='R'; label='RIGHT';   }
  else                      { cmd='S'; label='STOP';    }
  send(cmd);
  document.getElementById('cmdLabel').textContent=label;
}

function setStatus(m){ document.getElementById('status').textContent=m; }

// ── Left button ──
const BL=document.getElementById('btnL');
const BR=document.getElementById('btnR');

BL.addEventListener('touchstart',  e=>{ e.preventDefault(); leftDown=true;  BL.classList.add('pressed');    update(); }, {passive:false});
BL.addEventListener('touchend',    e=>{ e.preventDefault(); leftDown=false; BL.classList.remove('pressed'); update(); }, {passive:false});
BL.addEventListener('touchcancel', e=>{ e.preventDefault(); leftDown=false; BL.classList.remove('pressed'); update(); }, {passive:false});

BR.addEventListener('touchstart',  e=>{ e.preventDefault(); rightDown=true;  BR.classList.add('pressed');    update(); }, {passive:false});
BR.addEventListener('touchend',    e=>{ e.preventDefault(); rightDown=false; BR.classList.remove('pressed'); update(); }, {passive:false});
BR.addEventListener('touchcancel', e=>{ e.preventDefault(); rightDown=false; BR.classList.remove('pressed'); update(); }, {passive:false});

// Mouse fallback
BL.addEventListener('mousedown',  ()=>{ leftDown=true;  BL.classList.add('pressed');    update(); });
BL.addEventListener('mouseup',    ()=>{ leftDown=false; BL.classList.remove('pressed'); update(); });
BL.addEventListener('mouseleave', ()=>{ leftDown=false; BL.classList.remove('pressed'); update(); });

BR.addEventListener('mousedown',  ()=>{ rightDown=true;  BR.classList.add('pressed');    update(); });
BR.addEventListener('mouseup',    ()=>{ rightDown=false; BR.classList.remove('pressed'); update(); });
BR.addEventListener('mouseleave', ()=>{ rightDown=false; BR.classList.remove('pressed'); update(); });

// CENTER button — resets servo to exactly 90°
const BC = document.getElementById('btnCenter');
function sendCenter(){
  if(ws && ws.readyState===WebSocket.OPEN){
    ws.send(JSON.stringify({cmd:'CENTER'}));
    document.getElementById('cmdLabel').textContent='CAM 90°';
  }
}
BC.addEventListener('touchstart', e=>{ e.preventDefault(); sendCenter(); }, {passive:false});
BC.addEventListener('click', sendCenter);
</script>
</body>
</html>
""".encode('utf-8')

# ─────────────────────────────────────────────
# HTTPS PAGE SERVER  :8443/  and  :8443/control
# ─────────────────────────────────────────────
class PageHandler(BaseHTTPRequestHandler):
    def log_message(self, *_): pass

    def do_GET(self):
        if self.path == "/control":
            data = CTRL_HTML
        else:
            data = VR_HTML
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

def start_page_server():
    srv = ThreadedHTTP(("0.0.0.0", 8443), PageHandler)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain("cert.pem", "key.pem")
    srv.socket = ctx.wrap_socket(srv.socket, server_side=True)
    srv.serve_forever()

threading.Thread(target=start_page_server, daemon=True).start()

# ─────────────────────────────────────────────
# WEBSOCKET GYRO SERVER  :8765
# ─────────────────────────────────────────────
async def gyro_handler(websocket, path):
    global head_yaw
    async for msg in websocket:
        try:
            d = json.loads(msg)

            # Motor command from controller phone
            if "cmd" in d:
                cmd = d["cmd"]
                spd = int(d.get("speed", 60))
                if   cmd == "F": move_forward(spd)
                elif cmd == "B":
                    GPIO.output(IN1, False); GPIO.output(IN2, True)
                    GPIO.output(IN3, False); GPIO.output(IN4, True)
                    pwmA.ChangeDutyCycle(clamp_pwm(spd))
                    pwmB.ChangeDutyCycle(clamp_pwm(spd))
                elif cmd == "L": turn_left(spd)
                elif cmd == "R": turn_right(spd)
                elif cmd == "S": stop_motors()
                elif cmd == "CENTER":
                    with head_lock:
                        head_yaw = 0.0
                    pca.set_angle(0, 90)   # exact 1500µs center

            # Gyro from VR phone
            elif "yaw" in d:
                y = float(d["yaw"])
                with head_lock:
                    head_yaw = y
                apply_servos(y)

        except (json.JSONDecodeError, ValueError, KeyError):
            pass

def start_ws():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    srv  = websockets.serve(gyro_handler, "0.0.0.0", 8765)
    loop.run_until_complete(srv)
    loop.run_forever()

threading.Thread(target=start_ws, daemon=True).start()

# ─────────────────────────────────────────────
# STARTUP MESSAGES
# ─────────────────────────────────────────────
try:
    local_ip = socket.gethostbyname(socket.gethostname())
except:
    local_ip = "192.168.10.151"

print("=" * 50)
print("MJPEG stream  ->  http://{}:8080/stream".format(local_ip))
print("WebSocket     ->  ws://{}:8765".format(local_ip))
print("VR page       ->  https://{}:8443/         (Phone 1 - VR headset)".format(local_ip))
print("Controller    ->  https://{}:8443/control  (Phone 2 - tank control)".format(local_ip))
print("Pan servo     ->  PCA9685 Channel 0  (center=90, right=0, left=180)")
print("Press Q to quit")
print("=" * 50)

# ─────────────────────────────────────────────
# MAIN LOOP
# ─────────────────────────────────────────────
STOP_DIST = 20
SLOW_DIST = 30
MAX_SPEED = 100
MIN_SPEED = 40

while True:
    ret, frame = cap.read()
    if not ret:
        continue
    frame = cv2.rotate(frame, cv2.ROTATE_180)

    h, w     = frame.shape[:2]
    cx_frame = w // 2

    road_color = (0, 160, 0)
    corners, ids, _ = cv2.aruco.detectMarkers(
        frame, aruco_dict, parameters=aruco_params)

    direction, offset, steer_angle = "CENTER", 0, 0
    status, dist_cm = "MOVE", 0.0

    if ids is not None:
        for corn in corners:
            pts    = corn[0].astype(int)
            mx     = int(pts[:, 0].mean())
            my     = int(pts[:, 1].mean())
            offset = mx - cx_frame
            steer_angle = (cx_frame - mx) * 0.20

            dist_cm = estimate_distance_cm(cv2.contourArea(pts))

            if dist_cm < STOP_DIST:
                status = "STOP"; road_color = (0, 0, 255)
                stop_motors()
            else:
                status = "MOVE"; road_color = (0, 160, 0)
                speed = MAX_SPEED if dist_cm > SLOW_DIST else (
                    MIN_SPEED + (MAX_SPEED - MIN_SPEED) *
                    (dist_cm - STOP_DIST) / (SLOW_DIST - STOP_DIST))

                if offset < -40:
                    direction = "LEFT";     turn_left(speed)
                elif offset > 40:
                    direction = "RIGHT";    turn_right(speed)
                else:
                    direction = "STRAIGHT"; move_forward(speed)

            cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
            cv2.circle(frame, (mx, my), 6, (0, 0, 255), -1)
    else:
        stop_motors()
        status = "SEARCH"; road_color = (0, 0, 255)

    # Road overlay
    overlay   = frame.copy()
    road_poly = np.array([
        [int(w*.05), h], [int(w*.40), int(h*.45)],
        [int(w*.60), int(h*.45)], [int(w*.95), h]
    ])
    cv2.fillPoly(overlay, [road_poly], road_color)
    frame = cv2.addWeighted(overlay, 0.45, frame, 0.55, 0)

    # Lane beziers
    off = int(offset * 0.4)
    draw_bezier(frame, (int(w*.25), h),
                (int(w*.33+off*.5), int(h*.60)),
                (int(w*.40+off),    int(h*.40)), (0, 255, 230), 8)
    draw_bezier(frame, (int(w*.75), h),
                (int(w*.66+off*.5), int(h*.60)),
                (int(w*.60+off),    int(h*.40)), (0, 255, 230), 8)

    # HUD
    status_color = (0, 255, 0) if status == "MOVE" else (0, 0, 255)
    cv2.putText(frame, status,
                (20, 38), cv2.FONT_HERSHEY_SIMPLEX, 1.0, status_color, 3)
    cv2.putText(frame, "Dist:{:.1f}cm".format(dist_cm),
                (20, 76), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.putText(frame, direction,
                (int(w*.42), 46), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)

    with head_lock:
        hy = head_yaw
    cv2.putText(frame, "Pan:{:.0f}deg".format(90 + hy),
                (20, 112), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 255), 2)

    draw_compass(frame, steer_angle)

    with frame_lock:
        latest_frame = frame.copy()

    cv2.imshow("ADAS VR", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# ─────────────────────────────────────────────
# CLEANUP
# ─────────────────────────────────────────────
stop_motors()
pca.set_angle(0, 90)
GPIO.cleanup()
cap.release()
cv2.destroyAllWindows()
os.system("sudo sh -c 'echo 0 > /sys/class/leds/led1/brightness'")
