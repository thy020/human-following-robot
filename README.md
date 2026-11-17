# Human-Following Robot - Raspberry Pi 5

A Raspberry Pi robot that finds a person with YOLOv8 and follows them. It steers and tilts the camera with servos, and it uses four ultrasonic sensors to keep its distance and avoid obstacles.

## Hardware

- Raspberry Pi with a Pi Camera
- Pololu Motoron motor controller (I2C) driving two DC motors
- PCA9685 16-channel servo driver (I2C)
- 2 servos: steering (pan) and camera tilt
- 4 ultrasonic distance sensors (front, back, left, right)

## Wiring

### I2C (PCA9685 and Motoron share the bus)

| Signal | Pi pin |
|---|---|
| SDA | GPIO 2 (pin 3) |
| SCL | GPIO 3 (pin 5) |
| Vcc (logic) | 3.3 V |
| GND | GND |

The servos need their own 5–6 V supply on the PCA9685's **V+** terminal. Don't power them from the Pi.

### Servos (PCA9685 channels)

| Servo | Channel |
|---|---|
| Steering (pan) | 15 |
| Tilt | 0 |

### Ultrasonic sensors (BCM GPIO numbers)

| Sensor | Trigger | Echo |
|---|---|---|
| Left | 6 | 5 |
| Right | 24 | 25 |
| Front | 22 | 23 |
| Back | 17 | 27 |

If your sensors are 5 V (for example HC-SR04), put a voltage divider on each **echo** line. The Pi's GPIO pins only handle 3.3 V.

## Setup (on the Pi)

1. Enable I2C with `sudo raspi-config` (Interface Options → I2C), then reboot.
2. Check that both boards show up:
   ```bash
   i2cdetect -y 1
   ```
   You should see `40` (PCA9685) and `10` (Motoron).
3. Install picamera2 through apt:
   ```bash
   sudo apt install -y python3-picamera2
   ```
4. Create a virtual environment that can see apt packages, then install the rest:
   ```bash
   python3 -m venv --system-site-packages venv
   source venv/bin/activate
   pip install -r requirements.txt
   ```

## Model

The repo includes the exported NCNN model in `yolov8n_ncnn_model/`. To regenerate it:

```bash
python ncnn_conversion.py
```

## Run

```bash
python main.py
```

Press `q` in the camera window to stop. The motors stop and the servos re-centre.

## Files

| File | Purpose |
|---|---|
| `main.py` | Camera, detection, state machine, servo and motor control |
| `movement_udlrs.py` | Motor helpers: forward, backward, left, right, stop |
| `ncnn_conversion.py` | Exports `yolov8n.pt` to NCNN format |
| `yolov8n_ncnn_model/` | Exported model used by `main.py` |
| `requirements.txt` | Python dependencies |
