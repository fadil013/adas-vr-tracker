# Tank Robot — Complete Setup & Run Guide

Copy and paste each block into the Raspberry Pi terminal **in order**.
Every command is on its own line — paste one block at a time and wait for it to finish.

---

## STEP 1 — Update the Pi (do this first, always)

```bash
sudo apt update && sudo apt upgrade -y
```

> This may take 5–10 minutes. Wait for it to finish before moving on.

---

## STEP 2 — Install system packages

```bash
sudo apt install -y python3-pip python3-dev python3-opencv libopencv-dev i2c-tools git
```

---

## STEP 3 — Enable I2C (for the PCA9685 servo driver)

```bash
sudo raspi-config nonint do_i2c 0
```

Then reboot:

```bash
sudo reboot
```

> After reboot, open a new terminal and continue from STEP 4.

---

## STEP 4 — Verify I2C is working (PCA9685 should show up)

```bash
sudo i2cdetect -y 1
```

> You should see **40** in the table. That is the PCA9685 address.
> If nothing shows, check your wiring — SDA → Pin 3, SCL → Pin 5, VCC → 3.3V, GND → GND.

---

## STEP 5 — Create the project folder

```bash
mkdir -p ~/tank
```

---

## STEP 6 — Copy the server file onto the Pi

Transfer `adas_vr_server.py` from your computer to the Pi.

**Option A — USB drive:**
Plug in the USB, then:
```bash
cp /media/pi/*/adas_vr_server.py ~/tank/
```
(Replace `*` with your USB drive name if it doesn't work — run `ls /media/pi/` to see the name.)

**Option B — SCP from Windows (run this on your Windows PC, not the Pi):**
```
scp "C:\Users\Muhammad Fadil Falak\OneDrive\Desktop\AXI\adas_vr_server.py" pi@192.168.10.151:~/tank/
```
> Default Pi password is `raspberry` unless you changed it.

**Option C — Nano editor (if you have the file open):**
```bash
nano ~/tank/adas_vr_server.py
```
Paste the full file content, then press `Ctrl+X` → `Y` → `Enter` to save.

---

## STEP 7 — Install Python libraries

```bash
pip3 install smbus2 websockets numpy RPi.GPIO
```

> `opencv-python` is NOT installed via pip — it was installed via apt in Step 2 as `python3-opencv`.
> If Step 2 gave an error for opencv, install it via pip now:
> ```bash
> pip3 install opencv-python
> ```

---

## STEP 8 — Generate the SSL certificate (required for phone gyro)

```bash
cd ~/tank
```

```bash
openssl req -x509 -newkey rsa:2048 -keyout key.pem -out cert.pem -days 3650 -nodes -subj "/CN=tank-vr"
```

> This creates `cert.pem` and `key.pem` in `~/tank/`.
> These are needed so the phone browser allows camera and gyroscope access over HTTPS.
> **You only need to do this once ever.**

---

## STEP 9 — Find your Pi's IP address

```bash
hostname -I
```

> You will see something like `192.168.10.151`. Write it down — you will need it on the phone.
> Make sure the Pi and both phones are on the **same WiFi network**.

---

## STEP 10 — Go to the project folder

```bash
cd ~/tank
```

---

## STEP 11 — Run the server

```bash
python3 adas_vr_server.py
```

> You should see output like:
> ```
> [STREAM] MJPEG stream  → http://192.168.10.151:8080
> [WS]    WebSocket      → ws://192.168.10.151:8765
> [HTTPS] Page server    → https://192.168.10.151:8443
> ```
> The server is now running. **Do not close this terminal.**

---

## STEP 12 — Open on the phones

| Phone | URL to open |
|---|---|
| **VR Phone** (goes in headset) | `https://192.168.10.151:8443/` |
| **Controller Phone** | `https://192.168.10.151:8443/control` |

> Replace `192.168.10.151` with your Pi's actual IP from Step 9.

**IMPORTANT — Accept the certificate warning:**
- Tap **Advanced** → **Proceed** (Chrome) or **Show Details** → **visit this website** (Safari)
- You must do this on both phones
- This warning appears because the SSL certificate is self-signed (not from a paid authority) — it is safe to accept

---

## STEP 13 — Grant permissions on VR phone

When prompted:
- Allow **Motion & Orientation** access (for gyro camera control)
- Allow **Camera** access (if asked)

Tap the IP input field, type the Pi IP (e.g. `192.168.10.151`), tap **ENTER VR**.

---

## How to stop the server

In the terminal, press:
```
Ctrl + C
```

---

## How to restart the server (next time)

Every time you want to use the robot, just run:

```bash
cd ~/tank && python3 adas_vr_server.py
```

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `No module named 'smbus2'` | Run `pip3 install smbus2` |
| `No module named 'websockets'` | Run `pip3 install websockets` |
| `No module named 'cv2'` | Run `pip3 install opencv-python` |
| `No module named 'RPi.GPIO'` | Run `pip3 install RPi.GPIO` |
| `cert.pem not found` | Re-run the openssl command in Step 8 |
| Phone says "Not Secure" | Accept the warning — tap Advanced → Proceed |
| Camera not showing | Check USB camera is plugged in, run `ls /dev/video*` |
| I2C device not found (no 40 in grid) | Check PCA9685 wiring, make sure SDA/SCL are connected |
| Motors not moving | Check L298N wiring: IN1=GPIO22, IN2=GPIO23, IN3=GPIO17, IN4=GPIO27, ENA=GPIO19, ENB=GPIO18 |
| Servo not moving | Check PCA9685 is powered (separate 5V supply needed for servo power rail) |
| Phone gyro not moving camera | Make sure you accepted Motion permission on the VR phone |
| CAM CENTER not working | Shake the controller phone firmly or tap the red CAM CENTER button |

---

## Quick reference — all ports

| Port | What it does |
|---|---|
| `8080` | Live camera stream (MJPEG) |
| `8443` | Web pages (VR + Controller) — HTTPS |
| `8765` | WebSocket — gyro data + motor commands |

---

## One-liner to run everything from scratch (after first setup)

```bash
cd ~/tank && python3 adas_vr_server.py
```

That's it. One command, every time.
