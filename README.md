# Gesture-Controlled Drone with SITL & Raspberry Pi 🚁✋

## 🧩 Problem Statement

Design and build a compact, reliable, and safe unmanned aerial vehicle that is fully controlled by hand gestures — with no physical transmitter or touch interaction. The system should interpret intuitive gestures in real time and reliably translate them to standard flight commands (takeoff, land, hover, move/translate, yaw, emergency stop, etc.).

## 📖 Project Description

This project presents the design and development of a gesture-controlled autonomous drone, aimed at creating an intuitive and human-friendly interface for drone operation without the need for physical transmitters or handheld controllers. The user controls the drone through simple hand gestures, which are detected, interpreted, converted, and then executed by the drone in real time.

The complete workflow is divided into three major stages:

1. **Gesture detection & command generation on laptop**
2. **Signal processing & transmission through SITL (Software-In-The-Loop)**
3. **Onboard command execution via Raspberry Pi and ArduPilot**

---

## 🔁 System Pipeline

### 1️⃣ Gesture Detection & Command Generation – `gesture_detect.py`

- Runs on the **laptop**.
- Uses a webcam + computer vision (Mediapipe / OpenCV) to capture hand gestures frame by frame.
- Each gesture (forward, backward, left, right, up, down, rotate, stop, etc.) is predefined in the code.
- When a gesture is recognized, it is converted into a **high-level command string** such as:
  - `"TAKEOFF"`, `"LAND"`, `"MOVE_FORWARD"`, `"MOVE_LEFT"`, `"ROTATE_RIGHT"`, `"EMERGENCY_STOP"`, etc.
- Instead of sending these directly to the drone, the commands are passed into **SITL**.

### 2️⃣ SITL Interface & MAVLink Bridge – `gesture_sitl.py`

- Runs on the **same laptop**.
- Connects the gesture command generator to an **ArduPilot SITL** instance.
- Maps the high-level gesture strings into **MAVLink-compatible commands** that a real flight controller understands.
- Acts as a safety layer:
  - Checks that commands are valid
  - Converts them into appropriate MAVLink messages
  - Keeps behaviour consistent between simulation and the real drone.

### 3️⃣ Raspberry Pi Command Receiver – `gesture_control_rpi.py`

- Runs on the **Raspberry Pi** mounted on the drone.
- Receives MAVLink messages or high-level commands from the laptop (e.g., over Wi-Fi / telemetry).
- Forwards these to the **ArduPilot flight controller** via a serial/UDP connection.
- Ensures real-time, low-latency communication between the gesture system and the drone hardware.

---

## 🛡 Safety & Failsafes

To keep the system safe and reliable:

- **ArduPilot failsafes**:
  - Return-to-Launch (RTL) on signal loss, low battery, or system failure
- **Emergency stop gesture** mapped to an immediate halt / disarm behaviour
- **Safety switch & buzzer** on the drone for manual override and status indication

These mechanisms ensure the drone behaves predictably even in unexpected conditions.

---

## 🧰 Tech Stack

- **Languages / Libraries**
  - Python, OpenCV, Mediapipe, PySerial / MAVLink-related libraries
- **Simulation**
  - ArduPilot SITL
- **Onboard**
  - Raspberry Pi
  - ArduPilot-based flight controller
  - Brushless motors, ESCs, LiPo battery, UAV frame

---

## 📂 Files in This Repository

- `gesture_detect.py`  
  Laptop-side script for **gesture detection** using webcam and converting gestures into commands.

- `gesture_sitl.py`  
  Laptop-side **SITL / MAVLink bridge** that translates gesture commands into MAVLink messages and sends them to the simulated / real drone.

- `gesture_control_rpi.py`  
  **Raspberry Pi script** which receives commands from the laptop and forwards them to the ArduPilot flight controller.

- `testing.mp4`  
  Short test/demo video clip of the system in action.

- `README.md`  
  Documentation for the project (this file).

*(If you later add `requirements.txt`, CAD, diagrams, etc., you can list them here too.)*

---

## ▶️ Running the System (High-Level
