# 3D Motion Tracker

A wearable IMU-based system that visualizes full-body movement in 3D and analyzes exercise form in real time.

---

## Overview

Three Arduino-based IMU units strap to different body segments (one arm, one leg, one torso). The system streams orientation data to a web app that renders a live 3D body model and, on a second tab, scores squat and bicep curl form against a reference baseline.

---

## Hardware

- 3× Arduino (e.g. Nano 33 IoT or ESP32) each paired with an IMU (MPU-6050 or similar)
- Worn on: upper arm, thigh (or shin), and torso/chest
- Communication: WiFi or BLE to a host machine
- Power: LiPo per unit or USB tethered

---

## Software Stack

| Layer | Choice |
|---|---|
| Firmware | Arduino C++ — reads IMU at ~50 Hz, streams over serial/WiFi |
| Backend | Python (Flask or FastAPI) — receives sensor data, runs fusion + form analysis |
| Sensor fusion | Complementary or Madgwick filter → quaternion/Euler angles |
| Frontend | React + Three.js — 3D body visualization and form feedback UI |

---

## Tab 1 — Live 3D Body Visualization

- Renders a simplified 3D skeleton or body mesh using Three.js
- Active IMU unit drives rotation of its corresponding limb in real time
- The other two limbs hold a neutral/rest pose (arms at sides, legs straight)
- Shows which unit is active and current joint angles as an overlay
- Smooth interpolation so the model doesn't jerk between readings

**Data flow:**
```
Arduino IMU → WiFi/Serial → Python backend (sensor fusion) → WebSocket → Three.js scene
```

---

## Tab 2 — Form Analysis

### Supported exercises
- **Squat**
- **Bicep curl**

### How it works
1. User selects an exercise and hits **Calibrate** — performs 3–5 clean reps
2. System records and time-normalizes each rep into a reference curve (or uses a hardcoded good-form baseline)
3. During live reps, deviation from the reference is computed at each time step
4. A **Form Score (0–100)** is shown in real time
5. When score drops below a threshold, a specific text cue fires (e.g. *"Knees caving in"*, *"Elbow drifting forward"*)

### Feedback
- Color-coded score gauge (green → yellow → red)
- Text cues mapped to specific deviation types
- Rep-by-rep history so the user can see trends across a session

---

## Challenges to Expect

- **Drift** — cheap IMUs drift over time; complementary/Madgwick filter is essential
- **Sync** — three units need consistent timestamps; use a polling scheme or sequence numbers
- **Small calibration data** — normalize and filter aggressively before any model fitting
- **3D model rigging** — mapping Euler angles to a Three.js skeleton cleanly takes iteration

---

## Milestones

1. Single IMU streaming to browser and rotating a 3D object
2. All three IMUs streaming simultaneously, limbs mapped correctly
3. Full 3D body model rigged and driven by live data
4. Squat form baseline recorded and deviation detection working
5. Bicep curl form detection added
6. UI polish — score gauge, cue text, rep history

---

## What's Next

- On-device inference so no laptop is needed
- Expand exercise library (deadlift, shoulder press, lunge)
- Session reports exportable as PDF
- Haptic feedback module on the Arduino when bad form is detected