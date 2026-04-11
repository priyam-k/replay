# Forward Kinematics Engine

A flexible, scipy-based forward kinematics engine for 3D pose reconstruction from IMU quaternion sensor data. Transforms quaternion inputs → joint coordinates + relative angles (JSON-ready output).

## Features

- **Flexible Sensor Configuration**: One sensor per segment; missing sensors freeze in place. Switch sensor placements without code changes.
- **T-Pose Calibration**: Separate calibration method for offset-based pose alignment (`Q_live × Q_initial^-1`).
- **Config-Based Hierarchy**: Reusable joint configurations (ARM, FULL_BODY) — easily add new profiles.
- **Sparse Input Handling**: Joints with missing sensor data use cached/identity rotations.
- **Gimbal-Lock Safe**: All math uses `scipy.spatial.transform.Rotation` (no manual quaternion ops).
- **JSON-Ready Output**: Returns `{"coordinates": {...}, "angles": {...}}` perfect for WebSocket/REST.
- **Extensible**: Add new joint hierarchies by creating new config dataclasses.

## Installation

```bash
cd inverse-kinematics
pip install scipy numpy
```

## Quick Start

### 1. Basic Usage (3-Sensor Arm)

```python
from inverse_kinematics import ForwardKinematics, ARM_CONFIG
import numpy as np

# Create FK engine
fk = ForwardKinematics(ARM_CONFIG)

# Provide sensor quaternion data [x, y, z, w]
sensor_data = {
    "root": np.array([0, 0, 0, 1]),        # chest
    "upper_arm": np.array([0, 0, 0, 1]),   # upper arm
    "forearm": np.array([0, 0, 0, 1]),     # forearm
}

# Compute frame (coordinates + angles)
frame = fk.compute_frame(sensor_data)
print(frame)
# {
#   "coordinates": {
#     "root": [0, 0, 0],
#     "shoulder": [0.15, 0, 0],
#     "upper_arm": [0.45, 0, 0],
#     "forearm": [0.7, 0, 0]
#   },
#   "angles": {
#     "shoulder": 0.0,
#     "upper_arm": 0.0,
#     "forearm": 0.0
#   }
# }
```

### 2. T-Pose Calibration

```python
# Set calibration (user holds T-pose, you record initial quaternions)
fk.set_calibration({
    "root": np.array([0, 0, 0, 1]),
    "upper_arm": np.array([0, 0, 0, 1]),
    "forearm": np.array([0, 0, 0, 1]),
})

# Live data is now offset relative to calibration frame
frame = fk.compute_frame(live_quaternions)
```

### 3. Full-Body Configuration

```python
from inverse_kinematics import ForwardKinematics, FULL_BODY_CONFIG

# ~12 sensors across spine, arms, legs
fk = ForwardKinematics(FULL_BODY_CONFIG)

frame = fk.compute_frame(sensor_data)
# Returns 15 joint coordinates, 14 relative angles
```

### 4. Sparse Input (Missing Sensors)

```python
# Frame 1: all sensors
frame1 = fk.compute_frame({
    "root": q1,
    "upper_arm": q2,
    "forearm": q3,
})

# Frame 2: forearm sensor missing
frame2 = fk.compute_frame({
    "root": q1,
    "upper_arm": q2,
    # forearm missing
}, use_last_if_missing=True)  # forearm freezes at frame1 position
```

## Architecture

### `ForwardKinematics` Class

**Constructor:**
- `__init__(config: KinematicConfig)` — Initialize with a hierarchy config

**Methods:**
- `set_calibration(initial_quaternions: Dict[str, np.ndarray])` — Store T-pose baseline
- `compute(sensor_quaternions, use_last_if_missing=True) → Dict[str, np.ndarray]` — Compute joint positions
- `compute_angles(sensor_quaternions, use_last_if_missing=True) → Dict[str, float]` — Compute relative angles (degrees)
- `compute_frame(sensor_quaternions, use_last_if_missing=True) → Dict` — Complete frame (both coords + angles)

### `KinematicConfig` Class

Defines joint hierarchy:
```python
config = KinematicConfig()
config.joints = {
    "root": JointConfig(name="root", parent=None, bone_length=0.0, has_sensor=True),
    "shoulder": JointConfig(name="shoulder", parent="root", bone_length=0.15, has_sensor=False),
    "upper_arm": JointConfig(name="upper_arm", parent="shoulder", bone_length=0.30, has_sensor=True),
    ...
}
config.root_position = np.array([0, 0, 0])
config.validate()  # Check for cycles, missing parents
```

### Preset Configurations

**ARM_CONFIG** (3 sensors)
```
root (chest) ← sensor
  └─ shoulder
      └─ upper_arm ← sensor
          └─ forearm ← sensor
```

**FULL_BODY_CONFIG** (10 sensors, 15 joints)
```
root (pelvis) ← sensor
  ├─ lower_back
  │   └─ chest ← sensor
  │       ├─ shoulder_l
  │       │   └─ upper_arm_l ← sensor
  │       │       └─ forearm_l ← sensor
  │       └─ shoulder_r
  │           └─ upper_arm_r ← sensor
  │               └─ forearm_r ← sensor
  ├─ hip_l
  │   └─ upper_leg_l ← sensor
  │       └─ lower_leg_l ← sensor
  └─ hip_r
      └─ upper_leg_r ← sensor
          └─ lower_leg_r ← sensor
```

## How It Works

### Kinematic Chain Traversal

1. **Start at root** (fixed world position)
2. **For each joint** (parent → children):
   - Get sensor rotation (or use cached/identity)
   - Apply calibration offset if set: `R_calibrated = R_live × R_initial^-1`
   - Accumulate global rotation: `R_global = R_parent × R_local`
   - Rotate bone vector by global rotation: `bone_rotated = R_global.apply([length, 0, 0])`
   - Accumulate position: `pos = pos_parent + bone_rotated`

### Angle Computation

For each joint with a sensor and a parent with a sensor:
- **Relative rotation**: `R_rel = R_parent^-1 × R_child`
- **Angle (degrees)**: `norm(R_rel.as_rotvec())` converted to degrees

Example: Forearm angle = angle between upper_arm and forearm quaternions.

## Testing

Run the test suite:
```bash
cd inverse-kinematics
python -m pytest test_forward_kinematics.py -v
```

**Tests cover:**
- Identity quaternions (neutral pose)
- Rotated segments (arm raised, elbow bent)
- Calibration offset
- Sparse input (missing sensors)
- Full-body config
- Complete frame output

**Run demo:**
```bash
python demo_fk.py
```

## Integration Example (WebSocket)

```python
from inverse_kinematics import ForwardKinematics, ARM_CONFIG
import json

fk = ForwardKinematics(ARM_CONFIG)
fk.set_calibration(initial_pose)

async def handle_sensor_stream(websocket):
    async for sensor_json in websocket:
        # {"root": [0, 0, 0, 1], "upper_arm": ..., "forearm": ...}
        sensor_data = json.loads(sensor_json)
        
        # Convert lists to numpy arrays
        sensor_quat = {
            name: np.array(quat) for name, quat in sensor_data.items()
        }
        
        # Compute frame
        frame = fk.compute_frame(sensor_quat)
        
        # Send to frontend
        await websocket.send(json.dumps(frame))
```

## Customization

### Add a New Configuration

```python
# configs.py
def create_arm_extended_config():
    """Add hand fingers, wrist, etc."""
    config = KinematicConfig()
    config.joints = {
        "root": JointConfig(...),
        "shoulder": JointConfig(...),
        "upper_arm": JointConfig(...),
        "forearm": JointConfig(...),
        "hand": JointConfig(parent="forearm", bone_length=0.10, has_sensor=False),
        "finger1": JointConfig(parent="hand", bone_length=0.08, has_sensor=True),
        ...
    }
    config.validate()
    return config
```

### Adjust Bone Lengths

Edit `ARM_CONFIG` or `FULL_BODY_CONFIG` in `configs.py`:
```python
JointConfig(name="upper_arm", parent="shoulder", bone_length=0.32, has_sensor=True)  # Adjust 0.32
```

## Notes

- **Quaternion Format**: `[x, y, z, w]` (scipy default)
- **Units**: All bone lengths in **meters** (matches frontend Three.js scale)
- **Bone Orientation**: Assumes all bones align with local +X axis (standard FK convention)
- **Gimbal Lock**: Eliminated by using `scipy.spatial.transform.Rotation` (axis-angle internal representation)
- **Performance**: ~1ms per frame for full-body config (on modern hardware)

## API Reference

### ForwardKinematics

```python
class ForwardKinematics:
    def __init__(self, config: KinematicConfig) -> None: ...
    def set_calibration(self, initial_quaternions: Dict[str, np.ndarray]) -> None: ...
    def compute(self, sensor_quaternions: Dict[str, np.ndarray], use_last_if_missing: bool = True) -> Dict[str, np.ndarray]: ...
    def compute_angles(self, sensor_quaternions: Dict[str, np.ndarray], use_last_if_missing: bool = True) -> Dict[str, float]: ...
    def compute_frame(self, sensor_quaternions: Dict[str, np.ndarray], use_last_if_missing: bool = True) -> Dict: ...
```

### KinematicConfig

```python
@dataclass
class KinematicConfig:
    joints: Dict[str, JointConfig]
    root_position: np.ndarray  # [x, y, z]
    
    def validate(self) -> None: ...
    def get_joint_children(self, parent_name: str) -> List[str]: ...
    def get_sensor_joints(self) -> Dict[str, str]: ...
```

### JointConfig

```python
@dataclass
class JointConfig:
    name: str
    parent: Optional[str]
    bone_length: float  # meters
    has_sensor: bool
```

## Troubleshooting

**Q: Coordinates seem inverted/mirrored**  
A: Check quaternion sign or bone orientation. Try negating the quaternion: `quat * -1`.

**Q: Angles always 0°**  
A: Ensure parent joint also has a sensor. Angles only compute when both parent and child have sensor data.

**Q: Missing sensor data causes NaN**  
A: Use `use_last_if_missing=True` (default) to freeze joints. Or pre-fill missing sensors with identity quaternions.

**Q: Calibration doesn't seem to work**  
A: Verify all sensor names in `set_calibration()` match the config. Calibration only affects joints that are calibrated.

## Future Enhancements

- [ ] Multi-sensor redundancy (average/fuse multiple sensors per joint)
- [ ] Inverse kinematics solver (IK for end-effector targeting)
- [ ] Constraint enforcement (joint limits, collision detection)
- [ ] Temporal smoothing/filtering
- [ ] Performance optimizations (Numba JIT, vectorization)
- [ ] Interactive config editor (web UI)

## License

Same as parent IRONFORM project.
