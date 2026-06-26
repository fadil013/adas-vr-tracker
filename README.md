# ADAS VR Rover — Tank Robot

A VR-teleoperated tracked rover built on a Raspberry Pi. A live FPV camera feed is streamed into a phone-based VR headset; the operator's head movement (phone gyroscope) pans the camera servo in real time, while a second phone acts as a dual-stick gamepad to drive the robot. Includes an OpenCV object-tracking module (`ADAS-tracker`) for autonomous follow behaviour.

## What it does

- **FPV streaming** — low-latency MJPEG camera stream from the Pi to the VR phone.
- **Head-tracked camera** — the VR phone's gyroscope drives a PCA9685-controlled pan/tilt servo so the camera follows where you look.
- **Remote driving** — a second phone shows an on-screen dual-joystick controller; commands travel over WebSockets to the L298N motor driver.
- **HTTPS page server** — self-signed TLS so mobile browsers grant motion + camera permissions.
- **ADAS tracker** — OpenCV-based visual tracker for autonomous target following.

## Architecture

```
 VR Phone (headset)  ──gyro──▶  WebSocket :8765  ──▶  Pi  ──▶  PCA9685 ──▶ camera servo
 Controller Phone    ──sticks─▶  WebSocket :8765  ──▶  Pi  ──▶  L298N    ──▶ drive motors
 Camera  ──▶  MJPEG :8080  ──▶  VR Phone display
 HTTPS page server :8443  serves the VR + controller web UIs
```

| Port | Role |
|---|---|
| `8080` | Live camera stream (MJPEG) |
| `8443` | VR + controller web pages (HTTPS) |
| `8765` | WebSocket — gyro data + motor commands |

## Stack

Python · OpenCV · `websockets` · `smbus2` (PCA9685 I²C servo driver) · `RPi.GPIO` / `pigpio` · L298N H-bridge · Raspberry Pi

## Files

| File | Purpose |
|---|---|
| `adas_vr_server.py` | Main server — camera stream, WebSocket control, HTTPS pages |
| `tank_vr.py` | Tank drive + servo control logic |
| `ADAS-tracker Final.py` | OpenCV object-tracking module |
| `vr_viewer.html` | VR headset web UI |
| `serve_vr.py` | Lightweight static page server |
| `SETUP_GUIDE.md` | Full step-by-step Raspberry Pi setup |

## Setup

See [`SETUP_GUIDE.md`](SETUP_GUIDE.md) for the complete wiring + install walkthrough. Quick start on the Pi:

```bash
pip3 install smbus2 websockets numpy RPi.GPIO opencv-python
cd ~/tank && python3 adas_vr_server.py
```

Then open `https://<pi-ip>:8443/` on the VR phone and `https://<pi-ip>:8443/control` on the controller phone.

---

Built by **Muhammad Fadil Falak Awan** — [portfolio](https://fadil-awan.vercel.app) · [github.com/fadil013](https://github.com/fadil013)
