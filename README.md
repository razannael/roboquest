# RoboQuest — Edge-AI Autonomous Treasure-Hunting Robot

RoboQuest is a small autonomous robot that follows a taped track, uses an on-device
neural network to recognise "treasure" cards (marked **X**) and ignore "decoy" cards
(marked **O**), aligns to each treasure, stops when its mission target is reached, and
then enters deep sleep. All sensing, inference and control run on the ESP32 itself — no
laptop or cloud is involved.

Built for **COE 515 – Introduction to Smart Systems** (KFUPM).

## Hardware

- **Freenove 4WD Car Kit for ESP32** (FNK0053), controller built around an **ESP32-WROVER**
  module (dual core, 4 MB flash, 4 MB PSRAM)
- **OV2640** camera (card recognition)
- **3 infrared line sensors** via a PCF8574 I2C expander (line following)
- **HC-SR04** ultrasonic sensor (obstacle stop)
- **4 DC gear motors** driven through a **PCA9685** 16-channel PWM controller
- **12 × WS2812** RGB LEDs (state feedback) and a passive buzzer (event tones)
- **2 × 18650** Li-ion cells in series (7.4–8.4 V)

## Software

- **PlatformIO** + Arduino-ESP32 (see `platformio.ini`, env `freenove-car`)
- **FreeRTOS**, two tasks pinned to separate cores:
  - `visionTask` (core 0) — camera frame → Edge Impulse FOMO model → label + position
  - `controlTask` (core 1, 10 ms) — line sensors, ultrasonic, state machine, motors, buzzer
- **Edge Impulse** FOMO (MobileNetV2 0.35) object-detection model, 96×96 greyscale, int8,
  EON-compiled, trained on images captured through the robot's own camera (classes: `x`, `decoy`)
- A custom non-blocking Wi-Fi dashboard served from the ESP32

## Features

- Line following with a stop-and-look cycle (the camera blurs in motion, so the robot
  stops to take sharp pictures before deciding)
- On-device AI recognition of treasure vs decoy cards, with a majority vote over several frames
- PID alignment to centre a detected treasure in the camera
- Ultrasonic obstacle detection and stop
- Live Wi-Fi dashboard (state, treasures found, what the camera sees, distance, timings)
- Power saving: inference is gated by state, and the robot enters **deep sleep** 60 s after
  completing its mission (wake by the reset button)

## Build and flash

Install [PlatformIO](https://platformio.org/), then from this folder:

```bash
pio run                # build
pio run -t upload      # flash over USB (set the port in platformio.ini)
pio device monitor     # serial log at 115200 baud
```

## Using the dashboard

With Wi-Fi enabled, the robot creates an access point **RoboQuest** (password
`treasure123`). Join it and open `http://192.168.4.1` in a browser to see the live
dashboard. The network has no internet access, which is expected.

## Project structure

```
src/            main firmware (main.cpp) + Freenove board support
lib/            Edge Impulse inferencing library (the exported model)
dataset/        training images used for the final model (x / decoy / background)
dataset_v1/     earlier dataset (kept for reference)
tools/          capture_server.py — photo-collection tool
saved/          earlier firmware versions, kept as development history
platformio.ini  board, framework and build configuration
```

## Build size (final firmware)

- Flash image: 1,190,344 bytes (37.8 % of the 3 MB app partition)
- Static RAM: 65,784 bytes (20.1 %)

## Author

Razan Tohimer — KFUPM, COE 515, Term 261.
