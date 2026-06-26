"""
ADAS VR Server — single file, drop on Pi and run.
Servo control via PCA9685 (I2C) using pure smbus2 — Python 3.7 safe.
Pan servo  -> Channel 0  (left/right, controlled by phone gyro yaw)

Setup (run once on Pi):
  pip3 install smbus2 websockets opencv-python numpy RPi.GPIO
  sudo raspi-config -> Interface Options -> I2C -> Enable
  openssl req -x509 -newkey rsa:2048 -keyout key.pem -out cert.pem \
    -days 3650 -nodes -subj "/CN=tank-vr"

Run:
  python3 adas_vr_server.py

Phone 1 (VR headset) :  https://192.168.10.151:8443/
Phone 2 (controller)  :  https://192.168.10.151:8443/control
"""

import cv2, numpy as np, math, os, time, threading, asyncio, json, ssl, socket
import RPi.GPIO as GPIO
import websockets
import smbus2
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn

# ─────────────────────────────────────────────
# EMBEDDED VR PAGE  (kept exactly from adas_vr_server2.py)
# gyro: stable 20-sample base + dead zone so camera stays still when head still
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
  position:absolute;bottom:80px;left:50%;transform:translateX(-50%);
  color:#f55;font-size:.75rem;z-index:80;text-align:center;
}

#camCenterBtn{
  position:absolute;bottom:14px;left:50%;transform:translateX(-50%);
  z-index:70;padding:12px 38px;
  background:rgba(0,0,0,.75);border:1.5px solid #0ff;
  color:#0ff;border-radius:10px;font-size:.88rem;font-weight:700;
  letter-spacing:3px;cursor:pointer;white-space:nowrap;
  -webkit-tap-highlight-color:transparent;touch-action:none;
  box-shadow:0 0 10px #0ff3;transition:background .12s,box-shadow .12s;
}
#camCenterBtn:active{background:#0ff2;box-shadow:0 0 20px #0ff8;}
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
    <div id="hudStatus">Calibrating...</div>
    <div id="hudGyro">Head: waiting</div>
    <div id="hudCam">Pan: --</div>
    <div id="hudFPS">FPS: --</div>
  </div>
  <div id="err"></div>
  <button id="camCenterBtn">&#11096; CAM CENTER</button>
</div>

<script>
'use strict';
let ws=null, piIP='';
let frameCount=0, lastFPS=performance.now();

// ── Gyro tuning ─────────────────────────────────────────
const SMOOTH      = 0.08;  // low-pass: responsive yet smooth
const DEAD_ZONE   = 4.0;   // deg — camera holds still when head barely moves
const MAX_YAW     = 70.0;  // deg each side → full servo range 20..160
const MAX_DELTA   = 18.0;  // deg — discard single-frame spike (jerk filter)
const MIN_SEND    = 0.8;   // deg — minimum change before sending to Pi
const BASE_SAMPLES= 30;    // readings averaged for stable zero point
const NOD_THRESH  = 32.0;  // deg — how far to nod up to trigger hands-free center
// BETA_LOCK removed — was blocking camera in VR headset
// jerk filter + smoothing handle stability instead
// ────────────────────────────────────────────────────────

let smoothYaw = 0, lastSentYaw = 0, prevRawY = null;
let baseYaw = null, baseBeta = null;
let alphaReadings = [], betaReadings = [];
let lastRawAlpha = null, lastRawBeta = null;
// Double-nod detection for hands-free center
let nodUp = false, nodCount = 0, nodResetTimer = null;

document.getElementById('enterBtn').addEventListener('click', startVR);
document.getElementById('ipInput').addEventListener('keydown', e=>{
  if(e.key==='Enter') startVR();
});

// Tap anywhere on VR screen = CAM CENTER (easy to reach through headset)
document.getElementById('vr').addEventListener('click', ()=>{
  sendCenter();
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
    // Pi broadcasts recenter when controller presses CENTER/volume
    // VR phone recalibrates so gyro doesn't override the 90° position
    ws.onmessage = e=>{
      try{
        const d=JSON.parse(e.data);
        if(d.recenter){
          if(lastRawAlpha!==null){ baseYaw=lastRawAlpha; baseBeta=lastRawBeta; }
          smoothYaw=0; lastSentYaw=0; prevRawY=null;
          document.getElementById('hudCam').textContent='Pan: 90deg';
          setStatus('CENTERED!');
          setTimeout(()=>setStatus('Connected'),2000);
        }
      }catch(_){}
    };
  }catch(e){ showErr(e.message); }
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
    const rawAlpha = e.alpha ?? 0;
    const rawBeta  = e.beta  ?? 0;

    // Phase 1: calibration — average alpha + beta for stable baselines
    if(baseYaw === null){
      alphaReadings.push(rawAlpha);
      betaReadings.push(rawBeta);
      setStatus('Calibrating '+alphaReadings.length+'/'+BASE_SAMPLES+'...');
      if(alphaReadings.length >= BASE_SAMPLES){
        // circular mean for alpha (handles 0/360 wrap)
        let sinSum=0, cosSum=0;
        alphaReadings.forEach(a=>{
          sinSum += Math.sin(a * Math.PI / 180);
          cosSum += Math.cos(a * Math.PI / 180);
        });
        baseYaw  = Math.atan2(sinSum, cosSum) * 180 / Math.PI;
        if(baseYaw < 0) baseYaw += 360;
        baseBeta = betaReadings.reduce((s,v)=>s+v, 0) / betaReadings.length;
        prevRawY = null;
        setStatus('Connected');
      }
      return;
    }

    // Track latest readings so CENTER can recalibrate to current position
    lastRawAlpha = rawAlpha;
    lastRawBeta  = rawBeta;

    const betaDelta = rawBeta - baseBeta;

    // ── Hands-free center: double-nod up ──
    // Nod head up (beta drops sharply) twice within 2s → auto-center
    if(!nodUp && betaDelta < -NOD_THRESH){
      nodUp = true;
      nodCount++;
      clearTimeout(nodResetTimer);
      nodResetTimer = setTimeout(()=>{ nodCount=0; nodUp=false; }, 2000);
      if(nodCount >= 2){
        baseYaw  = rawAlpha;
        baseBeta = rawBeta;
        smoothYaw=0; lastSentYaw=0; prevRawY=null;
        nodCount=0; nodUp=false;
        if(ws && ws.readyState===WebSocket.OPEN) ws.send(JSON.stringify({yaw:0}));
        document.getElementById('hudCam').textContent='Pan: 90deg';
        setStatus('CENTERED!');
        setTimeout(()=>setStatus('Connected'),2000);
        return;
      }
    } else if(nodUp && betaDelta > -NOD_THRESH*0.4){
      nodUp = false;
    }

    // Relative yaw wrapped to -180..+180
    let rawY = ((rawAlpha - baseYaw + 540) % 360) - 180;

    // Jerk filter — discard single-frame spikes
    if(prevRawY !== null && Math.abs(rawY - prevRawY) > MAX_DELTA) return;
    prevRawY = rawY;

    // Hard clamp — servo physically limited to 20..160
    if(rawY < -MAX_YAW) rawY = -MAX_YAW;
    if(rawY >  MAX_YAW) rawY =  MAX_YAW;

    // Low-pass smooth — fluid motion, no micro-jitter
    smoothYaw = SMOOTH * rawY + (1 - SMOOTH) * smoothYaw;

    // Dead zone — camera holds at 90° when head is nearly still
    const yawToSend = (Math.abs(smoothYaw) < DEAD_ZONE) ? 0 : smoothYaw;

    // Only send when change is meaningful — prevents servo buzz
    if(Math.abs(yawToSend - lastSentYaw) >= MIN_SEND){
      if(ws && ws.readyState === WebSocket.OPEN)
        ws.send(JSON.stringify({yaw: +yawToSend.toFixed(1)}));
      lastSentYaw = yawToSend;
    }

    document.getElementById('hudGyro').textContent =
      'Head: '+yawToSend.toFixed(1)+'deg';
    document.getElementById('hudCam').textContent =
      'Pan: '+(90+yawToSend).toFixed(0)+'deg';
  }, true);
}

function sendCenter(){
  if(ws && ws.readyState === WebSocket.OPEN){
    if(lastRawAlpha !== null){ baseYaw=lastRawAlpha; baseBeta=lastRawBeta; }
    smoothYaw=0; lastSentYaw=0; prevRawY=null;
    ws.send(JSON.stringify({yaw:0}));
    document.getElementById('hudCam').textContent='Pan: 90deg';
    setStatus('CENTERED!');
    setTimeout(()=>setStatus('Connected'),2000);
  }
}

// ── Hands-free center: press volume up OR volume down ──
// Physical button on side of phone — pressable through/around VR headset
window.addEventListener('keydown', e=>{
  if(e.key==='AudioVolumeUp'||e.key==='AudioVolumeDown'||
     e.key==='VolumeUp'||e.key==='VolumeDown'){
    e.preventDefault();
    sendCenter();
  }
});

function updateFPS(){
  const now=performance.now(), dt=(now-lastFPS)/1000;
  document.getElementById('hudFPS').textContent='FPS: '+(frameCount/dt).toFixed(1);
  frameCount=0; lastFPS=now;
}

function setStatus(m){ document.getElementById('hudStatus').textContent=m; }
function showErr(m){   document.getElementById('err').textContent=m; }

// CAM CENTER button — works on both touch and click
const ccb = document.getElementById('camCenterBtn');
ccb.addEventListener('touchstart', e=>{ e.preventDefault(); sendCenter(); },{passive:false});
ccb.addEventListener('click', sendCenter);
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

def clamp_pwm(v): return max(0, min(100, int(v)))

def move_forward(speed):
    sL = clamp_pwm(int(speed * 0.60))  # left motor 60% to go straight
    sR = clamp_pwm(speed)               # right motor 100%
    GPIO.output(IN1, True);  GPIO.output(IN2, False)
    GPIO.output(IN3, True);  GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(sL); pwmB.ChangeDutyCycle(sR)

def turn_left(speed):
    s = clamp_pwm(speed)
    GPIO.output(IN1, False); GPIO.output(IN2, False)
    GPIO.output(IN3, True);  GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(0); pwmB.ChangeDutyCycle(s)

def turn_right(speed):
    s = clamp_pwm(speed)
    GPIO.output(IN1, True);  GPIO.output(IN2, False)
    GPIO.output(IN3, False); GPIO.output(IN4, False)
    pwmA.ChangeDutyCycle(s); pwmB.ChangeDutyCycle(0)

def stop_motors():
    GPIO.output([IN1, IN2, IN3, IN4], False)
    pwmA.ChangeDutyCycle(0); pwmB.ChangeDutyCycle(0)

# ─────────────────────────────────────────────
# PCA9685 SERVO DRIVER (pure smbus2, Python 3.7 safe)
# Channel 0 = Pan (left/right)
# ─────────────────────────────────────────────
class PCA9685:
    PULSE_MIN_US  = 500
    PULSE_MID_US  = 1500
    PULSE_MAX_US  = 2500
    PERIOD_US     = 20000
    RESOLUTION    = 4096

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
        pulse_us = self.PULSE_MIN_US + (angle / 180.0) * (self.PULSE_MAX_US - self.PULSE_MIN_US)
        ticks    = int(round(pulse_us / self.PERIOD_US * self.RESOLUTION))
        reg      = 0x06 + 4 * channel
        self.bus.write_byte_data(self.address, reg,     0)
        self.bus.write_byte_data(self.address, reg + 1, 0)
        self.bus.write_byte_data(self.address, reg + 2, ticks & 0xFF)
        self.bus.write_byte_data(self.address, reg + 3, ticks >> 8)

PAN_MIN, PAN_MAX, PAN_CENTER = 20, 160, 90

pca = PCA9685()

head_lock = threading.Lock()
head_yaw  = 0.0

def pan_safe(angle):
    angle = float(angle)
    if angle < PAN_MIN: angle = PAN_MIN
    if angle > PAN_MAX: angle = PAN_MAX
    pca.set_angle(0, angle)

def apply_servos(yaw, pitch=0):
    yaw = float(yaw)
    if yaw < -70.0: yaw = -70.0
    if yaw >  70.0: yaw =  70.0
    pan_safe(PAN_CENTER + yaw)

pan_safe(PAN_CENTER)   # startup — exact center = 1500us = 90deg

# ─────────────────────────────────────────────
# ADAS (ArUco detection + overlays)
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
# CONTROLLER PAGE HTML — red/black, 2 buttons, max power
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
  width:100%;height:100%;
  background:#0a0000;
  font-family:'Courier New',monospace;
  touch-action:none;user-select:none;overflow:hidden;
  color:#fff;
}
#bar{
  position:fixed;top:0;left:0;right:0;height:52px;
  background:rgba(0,0,0,.9);
  border-bottom:1px solid #ff000033;
  display:flex;align-items:center;justify-content:center;gap:8px;
  z-index:100;padding:0 10px;
  backdrop-filter:blur(6px);
}
#ipIn{
  font-size:.85rem;padding:7px 10px;width:148px;text-align:center;
  background:#0d0000;border:1.5px solid #cc0000;border-radius:7px;
  color:#fff;outline:none;letter-spacing:1px;
}
#connBtn{
  padding:7px 16px;
  background:linear-gradient(135deg,#ff2200,#880000);
  color:#fff;border:none;border-radius:7px;
  font-weight:900;font-size:.85rem;letter-spacing:1px;cursor:pointer;
  box-shadow:0 0 10px #ff220055;
}
#badge{
  position:fixed;top:58px;left:50%;transform:translateX(-50%);
  z-index:99;display:flex;flex-direction:column;align-items:center;gap:3px;
}
#statusDot{
  width:9px;height:9px;border-radius:50%;background:#330000;
  transition:background .2s, box-shadow .2s;
}
#statusDot.on{ background:#ff3300; box-shadow:0 0 10px #ff330099; }
#cmdLabel{
  font-size:1.15rem;font-weight:900;letter-spacing:5px;
  color:#ff2200;text-shadow:0 0 14px #ff220099;
  min-height:1.5rem;text-align:center;
}
#btns{
  position:fixed;top:52px;left:0;right:0;bottom:70px;
  display:flex;gap:5px;padding:5px;
}
.bigbtn{
  position:relative;flex:1;height:100%;
  border-radius:18px;overflow:hidden;
  background:linear-gradient(170deg,#0d0000,#110000);
  border:2px solid #2a0000;
  display:flex;flex-direction:column;
  align-items:center;justify-content:center;gap:16px;
  cursor:pointer;-webkit-tap-highlight-color:transparent;
  transition:border-color .1s, box-shadow .1s;
}
.bigbtn::before{
  content:'';position:absolute;inset:0;border-radius:16px;
  background:radial-gradient(circle at 50% 40%, #ff220018 0%, transparent 70%);
  opacity:0;transition:opacity .12s;
}
.bigbtn.pressed{ border-color:#ff2200; box-shadow:0 0 36px #ff220055, inset 0 0 24px #ff220018; }
.bigbtn.pressed::before{ opacity:1; }
.bigbtn .icon{ width:76px;height:76px; filter:drop-shadow(0 0 6px #ff220077); transition:transform .1s, filter .1s; }
.bigbtn.pressed .icon{ transform:scale(1.13); filter:drop-shadow(0 0 18px #ff2200); }
.bigbtn .lbl{ font-size:.85rem;font-weight:700;letter-spacing:5px; color:#ff220077;text-transform:uppercase; transition:color .1s, text-shadow .1s; }
.bigbtn.pressed .lbl{ color:#ff4422; text-shadow:0 0 10px #ff2200; }
#btnL{ border-left:4px solid #44000088; }
#btnL.pressed{ border-left-color:#ff2200; }
#btnR{ border-right:4px solid #44000088; }
#btnR.pressed{ border-right-color:#ff2200; }
#centerRow{
  position:fixed;bottom:0;left:0;right:0;height:70px;
  display:flex;align-items:center;justify-content:center;
  background:rgba(0,0,0,.8);border-top:1px solid #ff000022;
  backdrop-filter:blur(4px);
}
#btnCenter{
  padding:13px 46px;
  background:linear-gradient(135deg,#1a0000,#0d0000);
  border:1.5px solid #cc000077;color:#ff3300;
  border-radius:10px;font-size:.9rem;font-weight:700;
  letter-spacing:3px;cursor:pointer;
  -webkit-tap-highlight-color:transparent;
  transition:border-color .1s, box-shadow .1s, background .1s;
}
#btnCenter:active, #btnCenter.pressed{
  background:#ff220022;border-color:#ff2200;
  box-shadow:0 0 18px #ff220055;
}
</style>
</head>
<body>

<div id="bar">
  <input id="ipIn" type="text" value="192.168.10.151" placeholder="Pi IP"
         autocomplete="off" autocorrect="off" spellcheck="false">
  <button id="connBtn">CONNECT</button>
</div>

<div id="badge">
  <div id="statusDot"></div>
  <div id="cmdLabel">READY</div>
</div>

<div id="btns">
  <div class="bigbtn" id="btnL">
    <svg class="icon" viewBox="0 0 72 72">
      <polygon points="54,10 18,36 54,62" fill="#ff2200"/>
      <line x1="18" y1="10" x2="18" y2="62" stroke="#ff2200" stroke-width="6" stroke-linecap="round"/>
    </svg>
    <span class="lbl">LEFT</span>
  </div>
  <div class="bigbtn" id="btnR">
    <svg class="icon" viewBox="0 0 72 72">
      <polygon points="18,10 54,36 18,62" fill="#ff2200"/>
      <line x1="54" y1="10" x2="54" y2="62" stroke="#ff2200" stroke-width="6" stroke-linecap="round"/>
    </svg>
    <span class="lbl">RIGHT</span>
  </div>
</div>

<div id="centerRow">
  <button id="btnCenter">&#11096; CAM CENTER</button>
</div>

<script>
'use strict';
let ws=null;
let leftDown=false, rightDown=false;
const SPEED=100;

document.getElementById('connBtn').addEventListener('click', connect);
document.getElementById('ipIn').addEventListener('keydown', e=>{ if(e.key==='Enter') connect(); });

function connect(){
  const ip=document.getElementById('ipIn').value.trim();
  if(!ip) return;
  if(ws){ try{ws.close();}catch(e){} }
  ws=new WebSocket('ws://'+ip+':8765');
  ws.onopen  =()=>{ setDot(true);  setLabel('READY'); };
  ws.onclose =()=>{ setDot(false); setLabel('---');   };
  ws.onerror =()=>{ setDot(false); setLabel('ERR');   };
}

function send(cmd){
  if(ws && ws.readyState===WebSocket.OPEN)
    ws.send(JSON.stringify({cmd:cmd, speed:SPEED}));
}

function update(){
  if(leftDown && rightDown){ send('F'); setLabel('FORWARD'); }
  else if(leftDown)         { send('L'); setLabel('LEFT');    }
  else if(rightDown)        { send('R'); setLabel('RIGHT');   }
  else                      { send('S'); setLabel('STOP');    }
}

function setLabel(t){ document.getElementById('cmdLabel').textContent=t; }
function setDot(on){ document.getElementById('statusDot').className=on?'on':''; }

const BL=document.getElementById('btnL');
const BR=document.getElementById('btnR');

BL.addEventListener('touchstart',  e=>{ e.preventDefault(); leftDown=true;  BL.classList.add('pressed');    update(); },{passive:false});
BL.addEventListener('touchend',    e=>{ e.preventDefault(); leftDown=false; BL.classList.remove('pressed'); update(); },{passive:false});
BL.addEventListener('touchcancel', e=>{ e.preventDefault(); leftDown=false; BL.classList.remove('pressed'); update(); },{passive:false});

BR.addEventListener('touchstart',  e=>{ e.preventDefault(); rightDown=true;  BR.classList.add('pressed');    update(); },{passive:false});
BR.addEventListener('touchend',    e=>{ e.preventDefault(); rightDown=false; BR.classList.remove('pressed'); update(); },{passive:false});
BR.addEventListener('touchcancel', e=>{ e.preventDefault(); rightDown=false; BR.classList.remove('pressed'); update(); },{passive:false});

BL.addEventListener('mousedown',  ()=>{ leftDown=true;  BL.classList.add('pressed');    update(); });
BL.addEventListener('mouseup',    ()=>{ leftDown=false; BL.classList.remove('pressed'); update(); });
BL.addEventListener('mouseleave', ()=>{ leftDown=false; BL.classList.remove('pressed'); update(); });

BR.addEventListener('mousedown',  ()=>{ rightDown=true;  BR.classList.add('pressed');    update(); });
BR.addEventListener('mouseup',    ()=>{ rightDown=false; BR.classList.remove('pressed'); update(); });
BR.addEventListener('mouseleave', ()=>{ rightDown=false; BR.classList.remove('pressed'); update(); });

const BC=document.getElementById('btnCenter');
function sendCenter(){
  if(ws && ws.readyState===WebSocket.OPEN){
    ws.send(JSON.stringify({cmd:'CENTER'}));
    setLabel('CAM 90');
  }
}
BC.addEventListener('touchstart', e=>{ e.preventDefault(); BC.classList.add('pressed'); sendCenter(); },{passive:false});
BC.addEventListener('touchend',   e=>{ e.preventDefault(); BC.classList.remove('pressed'); },{passive:false});
BC.addEventListener('click', sendCenter);

// Shake controller phone = CAM CENTER
// Android blocks volume key events in browser, so shake is used instead
// Threshold 22 m/s² = firm shake, won't trigger from normal button pressing
let lastShake = 0;
if(typeof DeviceMotionEvent !== 'undefined'){
  window.addEventListener('devicemotion', e=>{
    const a = e.accelerationIncludingGravity;
    if(!a) return;
    const mag = Math.sqrt(a.x*a.x + a.y*a.y + a.z*a.z);
    const now = Date.now();
    if(mag > 22 && now - lastShake > 1500){
      lastShake = now;
      sendCenter();
    }
  });
}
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
# WEBSOCKET SERVER  :8765
# ─────────────────────────────────────────────
connected_clients = set()

async def gyro_handler(websocket, path):
    global head_yaw
    connected_clients.add(websocket)
    try:
        async for msg in websocket:
            try:
                d = json.loads(msg)

                if "cmd" in d:
                    cmd = d["cmd"]
                    spd = int(d.get("speed", 60))
                    if   cmd == "F": move_forward(spd)
                    elif cmd == "B":
                        GPIO.output(IN1, False); GPIO.output(IN2, True)
                        GPIO.output(IN3, False); GPIO.output(IN4, True)
                        pwmA.ChangeDutyCycle(clamp_pwm(spd))
                        pwmB.ChangeDutyCycle(clamp_pwm(spd))
                    elif cmd == "L": turn_right(spd)   # inverted — correct direction
                    elif cmd == "R": turn_left(spd)    # inverted — correct direction
                    elif cmd == "S": stop_motors()
                    elif cmd == "CENTER":
                        with head_lock:
                            head_yaw = 0.0
                        pan_safe(PAN_CENTER)
                        # Broadcast recenter to ALL clients so VR phone recalibrates
                        # This stops VR gyro from immediately overriding the 90° position
                        out = json.dumps({"recenter": 1})
                        for c in list(connected_clients):
                            try: await c.send(out)
                            except: pass

                elif "yaw" in d:
                    y = float(d["yaw"])
                    with head_lock:
                        head_yaw = y
                    apply_servos(y)

            except (json.JSONDecodeError, ValueError, KeyError):
                pass
    finally:
        connected_clients.discard(websocket)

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
print("Pan servo     ->  PCA9685 Channel 0  (left=20, center=90, right=160)")
print("Press Q to quit")
print("=" * 50)

# ─────────────────────────────────────────────
# MAIN LOOP
# ─────────────────────────────────────────────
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
            else:
                status = "MOVE"; road_color = (0, 160, 0)

            cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
            cv2.circle(frame, (mx, my), 6, (0, 0, 255), -1)
    else:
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
pan_safe(PAN_CENTER)
GPIO.cleanup()
cap.release()
cv2.destroyAllWindows()
os.system("sudo sh -c 'echo 0 > /sys/class/leds/led1/brightness'")
