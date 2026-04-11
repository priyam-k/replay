# IRONFORM — Bitcamp 2026 Hackathon Project Context

## Overview
IRONFORM is a real-time skeleton reconstruction and workout form analysis system built with body-mounted IMU sensors. It reconstructs a stick-figure skeleton from sensor orientations using forward kinematics, analyzes exercise form (starting with squats), and provides haptic feedback when form breaks down. Built for Bitcamp 2026 (April 10–12, UMD, 36-hour hackathon).

## Target Prizes
- Best Hardware Hack
- Fire Prize (overall best)
- Up to 3 Bitcamp challenges max (excluding sponsored/MLH)
- Potentially: ML track, Social Good, Funniest (if we add AI trash-talk coach)

## Competitive Angle
We're positioning this as "FormFight" during the demo — competitive multiplayer form battles where two people do squats side-by-side and get scored, with an optional AI commentator that roasts bad form. The competitive/interactive angle is what differentiates this from the dozens of "IMU workout tracker" projects judges have seen before. Judges physically participate at the expo table.

---

## Hardware Inventory

| Component | Quantity | Notes |
|---|---|---|
| Arduino 101 (Intel Curie, onboard BMI160 6-axis IMU + BLE) | 3 | Main sensor nodes. Intel discontinued Curie support — need to verify board package still installs in Arduino IDE |
| ESP32 | 1+ | Used as haptic feedback node (receives "bad form" signal, triggers buzzer/vibration motor) |
| MPU6050 (GY-521 breakout) | 1 | External 6-axis IMU, currently paired with ESP32. Could be a 4th sensor node or backup |
| Grove 3-axis accelerometer (ADXL345-like) | 1 | Accelerometer only (no gyro). Usable for slow-moving segments like chest as a backup. Not ideal for fast movements |
| Arduino Duemilanove | 1 | Old Arduino, no wireless, no onboard IMU. Probably not using it |
| Breadboards + jumper wires | several | Standard prototyping supplies |
| Pulse/heart rate sensor (unconfirmed) | 1 | Needs identification — flat square pad board. Could add heart rate to dashboard if confirmed |
| Power | USB power banks (phone chargers) | Each node powered by a small power bank over USB. Don't use 9V batteries (too low capacity, ~30-45 min with ESP32) |

### Hardware we need from Bitcamp's hardware lab:
- Flex sensors (for elbow/knee angle measurement — eliminates need for extra IMU nodes per limb)
- Buzzer or vibration motor (for haptic feedback on the ESP32 node)
- Velcro straps / athletic tape (for mounting nodes to body)
- Extra MPU6050s or any 6-axis IMUs if available

---

## Architecture

### System Diagram
```
SENSOR NODES (send data):
  Arduino 101 #1 → chest    → BLE → laptop
  Arduino 101 #2 → thigh    → BLE → laptop
  Arduino 101 #3 → shin     → BLE → laptop

FEEDBACK NODE (receives commands):
  ESP32 + buzzer/vibration motor → strapped to thigh or wrist
  Laptop sends "bad form" → WiFi → ESP32 → buzzzz

LAPTOP:
  Python script (asyncio)
    ├── bleak (BLE receiver for 3 Arduinos simultaneously)
    ├── Madgwick filter (raw accel+gyro → quaternion orientation)
    ├── Forward kinematics (orientations + bone lengths → joint positions)
    ├── Form classifier (joint angles → good/bad + specific errors)
    └── WebSocket server → pushes to browser at ~30fps

BROWSER:
  React + Three.js
    ├── Real-time 3D stick figure skeleton
    ├── Form dashboard (rep count, joint angles, form score)
    ├── Error callouts ("knees caving in", "not deep enough")
    └── AI trash-talk coach (stretch goal — LLM roasts bad form)
```

### Repo Structure
```
ironform/
├── firmware/              # Arduino C++ (runs on the 101s and ESP32)
│   ├── sensor_node/       # Arduino 101 BLE broadcaster sketch
│   └── feedback_node/     # ESP32 WiFi buzzer receiver sketch
│
├── server/                # Python (the brain)
│   ├── ble_receiver.py    # bleak, connects to 3 Arduinos via BLE
│   ├── imu_fusion.py      # Madgwick filter, raw → orientation quaternion
│   ├── kinematics.py      # Forward kinematics, orientation → joint positions
│   ├── form_analyzer.py   # Joint angles → good/bad + rep counting
│   └── ws_server.py       # WebSocket, pushes skeleton + form data to browser
│
└── frontend/              # React + Three.js (the demo face)
    └── src/
        ├── Skeleton3D.jsx     # Three.js stick figure rendering
        ├── FormDashboard.jsx  # Rep count, angles, score, errors
        └── AICoach.jsx        # LLM trash-talk overlay (stretch goal)
```

### Data Flow
```
Arduino 101 → BLE → Python (bleak)
  raw accel (ax,ay,az) + gyro (gx,gy,gz) at ~50Hz
       ↓
  Madgwick filter → quaternion orientation per node
       ↓
  Forward kinematics (using premeasured bone lengths):
    hip_pos = root (fixed reference point)
    knee_pos = hip + thigh_length * direction_from_thigh_IMU
    ankle_pos = knee + shin_length * direction_from_shin_IMU
    shoulder_pos = hip + torso_length * direction_from_chest_IMU
       ↓
  Form analysis:
    - hip_flexion = angle between trunk and thigh
    - knee_flexion = angle between thigh and shin
    - trunk_lean = chest pitch angle
    - depth_check = did hip drop below knee?
    - valgus_check = knee medial deviation (if front-view data available)
    - rep_detection = knee_flexion crossing threshold with hysteresis
       ↓
  WebSocket JSON push at ~30fps:
  {
    "joints": {
      "hip": [x, y, z],
      "knee": [x, y, z],
      "ankle": [x, y, z],
      "shoulder": [x, y, z]
    },
    "form": {
      "score": 82,
      "errors": ["knees caving inward", "not hitting parallel"],
      "rep_count": 3
    }
  }
       ↓
  React/Three.js renders skeleton + dashboard in browser
```

---

## Key Technical Details

### Skeleton Reconstruction via Forward Kinematics
- Each IMU gives ORIENTATION (quaternion from Madgwick filter on accel+gyro data), NOT position
- We NEVER double-integrate acceleration for position — drift makes this completely unusable (meters of error within seconds)
- Instead: skeleton is a kinematic chain anchored at a root (hip/pelvis). Each joint position is computed from the parent joint + bone length + bone orientation
- Bone lengths are premeasured once during calibration (tape measure the person)
- Calibration: "stand in T-pose for 3 seconds" to capture sensor-to-body-frame offsets

### IMU Orientation Math
```python
# Per sensor, per frame:
trunk_angle = imu_chest.pitch   # forward lean relative to vertical
thigh_angle = imu_thigh.pitch   # thigh tilt relative to vertical
shin_angle  = imu_shin.pitch    # shin tilt relative to vertical

# Joint angles derived:
hip_flexion  = trunk_angle - thigh_angle
knee_flexion = thigh_angle - shin_angle

# Forward kinematics (2D side-view):
hip_pos = (0, hip_height)  # root reference
knee_pos = hip_pos + thigh_length * (sin(thigh_angle), -cos(thigh_angle))
ankle_pos = knee_pos + shin_length * (sin(shin_angle), -cos(shin_angle))
shoulder_pos = hip_pos + torso_length * (sin(trunk_angle), cos(trunk_angle))
```

### Drift Considerations
- Pitch and roll: continuously corrected by accelerometer sensing gravity — minimal drift
- Yaw: drifts over time (no absolute reference without magnetometer). For sagittal-plane exercises (squats) yaw barely matters
- Recalibrate between sets: stand still for 2 seconds, reset reference quaternions
- BMI160 (onboard Arduino 101) and MPU6050 both work with Madgwick filter

### Flex Sensor Integration (if available from hardware lab)
- Flex sensor = resistive strip, resistance changes with bend angle
- Tape across elbow or knee joint
- Wiring: 3.3V → flex sensor → ADC pin + 10kΩ pulldown to GND
- One analogRead() gives bend angle
- Eliminates need for extra IMU per limb segment — directly measures joint angle
- Useful if we expand beyond squat-focused demo to upper body exercises

### Arduino 101 BLE Broadcasting
- Uses CurieIMU library for onboard BMI160
- Each Arduino advertises a unique BLE service with a characteristic for IMU data
- Data packet: 12 bytes (6 int16 values: ax,ay,az,gx,gy,gz) at ~50Hz
- Python receives via bleak library (asyncio-based, handles multiple simultaneous BLE connections)

### ESP32 Feedback Node
- Connects to laptop over WiFi (WebSocket client or simple TCP)
- Receives "bad form" signals
- Triggers buzzer/vibration motor on a GPIO pin
- Could also have MPU6050 attached as a 4th sensor node if needed

---

## Sensor Node Placement (Squat-Focused Config)

```
      [Chest] ← Arduino 101 #1
         |
    ─────┼─────  (shoulders, derived from chest orientation + measurements)
         |
         |  ← torso (known length)
         |
      [Hip] ← root reference point (derived)
         |
      [Thigh] ← Arduino 101 #2
         |
      [Knee] ← derived from thigh orientation + thigh length
         |
      [Shin] ← Arduino 101 #3
         |
      [Ankle] ← derived from shin orientation + shin length
```

All on ONE side of the body. Bilateral symmetry assumed (mirror the skeleton for the other side).

---

## Form Analysis Logic (Squats)

### Metrics to Detect
1. **Depth**: Did hip joint descend below knee joint? (hip_pos.y < knee_pos.y)
2. **Knee valgus**: Knees caving inward (requires front-view data or second leg sensors)
3. **Trunk lean**: Excessive forward lean (chest pitch > threshold, e.g., 45°)
4. **Knee tracking**: Knees traveling too far past toes (ankle-knee horizontal distance)
5. **Asymmetry**: If we have both legs, compare left vs right knee flexion

### Rep Detection
- Track knee_flexion over time
- Rep starts when knee_flexion exceeds threshold (e.g., 30°) going down
- Rep ends when knee_flexion returns below threshold going up
- Use hysteresis to avoid double-counting (two thresholds: start at 30°, end at 20°)

### Form Scoring
- Start at 100 per rep
- Deduct for: insufficient depth (-20), excessive trunk lean (-15), knee valgus (-25), asymmetry (-15)
- Average over all reps for session score

---

## Build Timeline

### Saturday Morning (hack starts Friday 9PM, so first real morning)
- [ ] CRITICAL: Verify Arduino 101 Curie board package installs and works
- [ ] Flash one Arduino 101 with BLE IMU broadcaster
- [ ] Confirm Python (bleak) receives data on laptop
- [ ] Print raw accel+gyro numbers to console — validate pipeline

### Saturday Afternoon
- [ ] Implement Madgwick filter in Python, get clean orientations
- [ ] Flash and connect all 3 Arduinos
- [ ] Implement forward kinematics — see joint positions updating in console
- [ ] Measure bone lengths on the demo person, hardcode them

### Saturday Evening
- [ ] Stand up React app with Three.js
- [ ] Render stick figure from hardcoded data first
- [ ] Wire WebSocket from Python to browser
- [ ] See real-time skeleton moving on screen — THIS IS THE KEY MILESTONE

### Saturday Night
- [ ] Form analysis: threshold joint angles for squat depth, trunk lean
- [ ] Rep counter with hysteresis
- [ ] Wire ESP32 feedback node: buzzer on bad form
- [ ] Polish skeleton visualization (colors, joint markers, angle overlays)

### Sunday Morning (demos ~10-11AM typically)
- [ ] UI polish: form score display, error callouts, rep counter
- [ ] Competitive mode (stretch): two skeletons side by side
- [ ] AI coach (stretch): pipe form errors into LLM for roast commentary
- [ ] Record Devpost video
- [ ] Write Devpost submission (emphasize: forward kinematics, real-time skeleton reconstruction, no camera needed, works in any environment)

---

## Devpost Narrative Angles
1. **Technical flex**: Real-time skeleton reconstruction from sparse IMU data using forward kinematics — the same math used in motion capture studios, running on $5 microcontrollers
2. **Privacy angle**: No cameras needed. Works in any gym, any lighting, any clothing. Your form data stays on-device.
3. **Accessibility**: Could be used for physical therapy rehab monitoring at home, where patients need to do exercises correctly without a PT watching every session
4. **Hardware innovation**: Wireless BLE sensor network with haptic feedback loop — full-stack from silicon to screen
5. **Interactive demo**: Judges try it themselves, see their own skeleton on screen in real time

## Prize Strategy (max 3 Bitcamp challenges + sponsored + MLH)
1. Best Hardware Hack (primary target)
2. Fire Prize (overall)
3. ML Track or Social Good (pick based on how strong the form classifier ends up)
4. Capital One financial track (only if we add a "gym membership ROI" angle, probably skip)
5. Any relevant sponsored prizes

---

## Dependencies & Libraries

### Firmware
- Arduino IDE with Intel Curie board package (for Arduino 101)
- ESP32 board package (for feedback node)
- CurieIMU library (built into Curie package)
- Wire.h / MPU6050 library (if using ESP32 as sensor node)

### Python Server
- bleak (BLE communication)
- numpy (quaternion math, kinematics)
- scipy (signal processing, filtering)
- websockets or aiohttp (WebSocket server)
- asyncio (concurrent BLE + WebSocket handling)

### Frontend
- React
- Three.js (3D skeleton rendering) or 2D canvas for simpler side-view
- WebSocket client (native browser API)
- Tailwind CSS (styling)

---

## Risk Register

| Risk | Impact | Mitigation |
|---|---|---|
| Arduino 101 Curie board package no longer installs | PROJECT KILLER | Test TONIGHT. Fallback: use ESP32s as sensor nodes with external MPU6050, but we only have 1 MPU6050 |
| BLE connection drops during demo | HIGH | Have USB serial fallback ready. Keep boards close to laptop. Test range beforehand |
| Madgwick filter tuning takes too long | MEDIUM | Use well-known beta parameter (0.1), don't over-optimize. A slightly laggy but working skeleton beats a perfectly tuned one that isn't ready |
| Skeleton looks janky/jittery | MEDIUM | Low-pass filter on joint positions before rendering. Even a simple exponential moving average helps a lot |
| Form classifier is unreliable | MEDIUM | Fall back to just showing joint angles numerically + skeleton. The skeleton alone is impressive enough to win hardware prize |
| Can't find flex sensors at hardware lab | LOW | Use squat-focused config (3 nodes = chest/thigh/shin). No flex sensors needed. Skip upper body |
| Power bank dies during demo | LOW | Turn on nodes right before judges arrive. Bring multiple power banks |

---

## Key Design Decisions & Rationale

1. **Why not camera-based (MediaPipe/MoveNet)?** Camera-based pose estimation is easier but (a) judges have seen it 100 times, (b) it doesn't work well at crowded expo tables with people walking behind, (c) hardware hack prize requires actual hardware
2. **Why forward kinematics, not ML pose estimation from IMUs?** FK is deterministic, debuggable, and doesn't need training data. ML on raw IMU data would need hours of labeled data collection we don't have time for
3. **Why BLE, not WiFi?** Arduino 101 only has BLE. Also BLE is lower latency for short packets than WiFi HTTP
4. **Why Python server, not Node?** bleak (Python BLE library) is way more reliable than noble (Node BLE). Also numpy makes kinematics math clean
5. **Why one repo?** Hackathon. No time for multi-repo CI/CD. One folder per layer, done
6. **Why squat-focused?** 3 sensor nodes cover the full kinematic chain for squats. Other exercises need more nodes or flex sensors. Squats are the most visually dramatic exercise for a demo. Everyone can try one
