"""
Quick demo: Forward Kinematics Engine for 3D Pose Reconstruction

Example usage of the FK engine with different sensor configurations.
Run with: python demo_fk.py
"""

import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).parent))
from kinematics import ForwardKinematics
from configs import ARM_CONFIG, FULL_BODY_CONFIG


def demo_basic_arm():
    """Demo 1: Basic arm pose with 3 sensors."""
    print("\n" + "="*60)
    print("DEMO 1: Basic 3-Sensor Arm Configuration")
    print("="*60)
    
    fk = ForwardKinematics(ARM_CONFIG)
    print(f"Loaded config: {len(fk.config.joints)} joints")
    print(f"Sensor map: {[name for name, cfg in fk.config.joints.items() if cfg.has_sensor]}")
    
    # Neutral pose: all identity quaternions
    sensor_data = {
        "root": np.array([0, 0, 0, 1]),
        "upper_arm": np.array([0, 0, 0, 1]),
        "forearm": np.array([0, 0, 0, 1]),
    }
    
    frame = fk.compute_frame(sensor_data)
    print("\n✓ Neutral pose (all sensors identity):")
    print("  Coordinates:")
    for joint, pos in frame["coordinates"].items():
        print(f"    {joint:15s}: {pos}")
    print("  Angles:")
    for joint, angle in frame["angles"].items():
        print(f"    {joint:15s}: {angle:.2f}°")


def demo_arm_raised():
    """Demo 2: Arm raised forward (upper_arm rotated 90° around Y)."""
    print("\n" + "="*60)
    print("DEMO 2: Arm Raised Forward")
    print("="*60)
    
    fk = ForwardKinematics(ARM_CONFIG)
    
    # Upper arm rotated 90° around Y-axis (arm raised forward)
    rot_90_y = Rotation.from_rotvec([0, np.pi/2, 0])
    quat_90_y = rot_90_y.as_quat()
    
    sensor_data = {
        "root": np.array([0, 0, 0, 1]),
        "upper_arm": quat_90_y,
        "forearm": np.array([0, 0, 0, 1]),
    }
    
    frame = fk.compute_frame(sensor_data)
    print("\n✓ Arm raised (upper_arm rotated 90° around Y-axis):")
    print("  Coordinates:")
    for joint, pos in frame["coordinates"].items():
        print(f"    {joint:15s}: [{pos[0]:7.3f}, {pos[1]:7.3f}, {pos[2]:7.3f}]")


def demo_arm_bent():
    """Demo 3: Arm bent at elbow."""
    print("\n" + "="*60)
    print("DEMO 3: Arm Bent at Elbow")
    print("="*60)
    
    fk = ForwardKinematics(ARM_CONFIG)
    
    # Upper arm neutral, forearm bent 90°
    rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
    quat_90 = rot_90.as_quat()
    
    sensor_data = {
        "root": np.array([0, 0, 0, 1]),
        "upper_arm": np.array([0, 0, 0, 1]),
        "forearm": quat_90,
    }
    
    frame = fk.compute_frame(sensor_data)
    print("\n✓ Elbow bent (forearm rotated 90° relative to upper_arm):")
    print("  Coordinates:")
    for joint, pos in frame["coordinates"].items():
        print(f"    {joint:15s}: [{pos[0]:7.3f}, {pos[1]:7.3f}, {pos[2]:7.3f}]")
    print("  Angles:")
    for joint, angle in frame["angles"].items():
        print(f"    {joint:15s}: {angle:.2f}°")


def demo_calibration():
    """Demo 4: T-pose calibration."""
    print("\n" + "="*60)
    print("DEMO 4: T-Pose Calibration")
    print("="*60)
    
    fk = ForwardKinematics(ARM_CONFIG)
    
    # Calibration: arm at 45° around Y (rest pose)
    rot_45 = Rotation.from_rotvec([0, np.pi/4, 0])
    quat_45 = rot_45.as_quat()
    
    fk.set_calibration({
        "root": np.array([0, 0, 0, 1]),
        "upper_arm": quat_45,
        "forearm": np.array([0, 0, 0, 1]),
    })
    print("✓ Calibration set (upper_arm at 45°, others neutral)")
    
    # Live data: arm at 90° (more raised than rest)
    rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
    quat_90 = rot_90.as_quat()
    
    sensor_data = {
        "root": np.array([0, 0, 0, 1]),
        "upper_arm": quat_90,
        "forearm": np.array([0, 0, 0, 1]),
    }
    
    frame = fk.compute_frame(sensor_data)
    print("\n✓ After calibration (live data at 90°, offset from rest pose):")
    print("  Coordinates (relative to calibration frame):")
    for joint, pos in frame["coordinates"].items():
        print(f"    {joint:15s}: [{pos[0]:7.3f}, {pos[1]:7.3f}, {pos[2]:7.3f}]")


def demo_sparse_input():
    """Demo 5: Missing sensor data (sparse input)."""
    print("\n" + "="*60)
    print("DEMO 5: Sparse Input (Missing Forearm Sensor)")
    print("="*60)
    
    fk = ForwardKinematics(ARM_CONFIG)
    
    # Frame 1: all sensors
    rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
    quat_90 = rot_90.as_quat()
    
    frame1_data = {
        "root": np.array([0, 0, 0, 1]),
        "upper_arm": quat_90,
        "forearm": np.array([0, 0, 0, 1]),
    }
    frame1 = fk.compute_frame(frame1_data)
    print("✓ Frame 1: All sensors present")
    print(f"  Wrist position: {frame1['coordinates']['forearm']}")
    
    # Frame 2: forearm sensor missing (will freeze at frame 1 position)
    frame2_data = {
        "root": np.array([0, 0, 0, 1]),
        "upper_arm": quat_90,
        # forearm missing
    }
    frame2 = fk.compute_frame(frame2_data, use_last_if_missing=True)
    print("\n✓ Frame 2: Forearm sensor missing (use_last_if_missing=True)")
    print(f"  Wrist position (frozen): {frame2['coordinates']['forearm']}")
    print(f"  Position unchanged: {np.allclose(frame1['coordinates']['forearm'], frame2['coordinates']['forearm'])}")


def demo_full_body():
    """Demo 6: Full-body configuration."""
    print("\n" + "="*60)
    print("DEMO 6: Full-Body Configuration")
    print("="*60)
    
    fk = ForwardKinematics(FULL_BODY_CONFIG)
    print(f"Loaded config: {len(fk.config.joints)} joints")
    
    sensor_joints = {name: cfg.name for name, cfg in fk.config.joints.items() if cfg.has_sensor}
    print(f"Sensors: {len(sensor_joints)} (flexible placement)")
    
    # Neutral pose
    sensor_data = {
        name: np.array([0, 0, 0, 1])
        for name in fk.config.joints
        if fk.config.joints[name].has_sensor
    }
    
    frame = fk.compute_frame(sensor_data)
    print(f"\n✓ Neutral pose computed:")
    print(f"  Total coordinates: {len(frame['coordinates'])}")
    print(f"  Total angles: {len(frame['angles'])}")
    print(f"\n  Sample coordinates (spine chain):")
    for joint in ["root", "lower_back", "chest"]:
        if joint in frame["coordinates"]:
            pos = frame["coordinates"][joint]
            print(f"    {joint:15s}: [{pos[0]:7.3f}, {pos[1]:7.3f}, {pos[2]:7.3f}]")


def demo_sensor_flexibility():
    """Demo 7: Flexible sensor configuration (switch sensors around)."""
    print("\n" + "="*60)
    print("DEMO 7: Flexible Sensor Configuration")
    print("="*60)
    
    print("✓ Same ARM_CONFIG can be used for different sensor placements:")
    print("  - 3 sensors on arm (chest, upper_arm, forearm) — default")
    print("  - 3 sensors on arm + leg (chest, upper_leg, lower_leg) — adjust input dict")
    print("  - etc.")
    print("\nNo code changes needed! Just provide different sensor_quaternions dict.")
    
    # Example: using arm config for leg sensors (conceptually)
    fk = ForwardKinematics(ARM_CONFIG)
    
    # Input as if sensors were on left leg
    sensor_data_leg = {
        "root": np.array([0, 0, 0, 1]),       # pelvis
        "upper_arm": np.array([0, 0, 0, 1]),  # thigh  (reusing "upper_arm" slot)
        "forearm": np.array([0, 0, 0, 1]),    # shin   (reusing "forearm" slot)
    }
    
    frame = fk.compute_frame(sensor_data_leg)
    print("\n  (Reusing ARM_CONFIG slots for leg data)")
    print("  Coordinates would represent leg joint positions")


if __name__ == "__main__":
    try:
        demo_basic_arm()
        demo_arm_raised()
        demo_arm_bent()
        demo_calibration()
        demo_sparse_input()
        demo_full_body()
        demo_sensor_flexibility()
        
        print("\n" + "="*60)
        print("✅ All demos completed successfully!")
        print("="*60 + "\n")
    except Exception as e:
        print(f"\n❌ Error: {e}")
        import traceback
        traceback.print_exc()
