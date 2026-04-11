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
from kinematics import ForwardKinematics, InverseKinematics, IKAxesConfig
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


def demo_ik_basic():
    """Demo 8: Inverse kinematics - reach a target with forearm roll."""
    print("\n" + "="*60)
    print("DEMO 8: Inverse Kinematics — Target Position + Forearm Roll")
    print("="*60)

    ik = InverseKinematics(upper_arm_length=0.30, forearm_length=0.25)
    shoulder = np.array([0.15, 0.28, 0.0])

    target = np.array([0.35, 0.10, -0.20])
    roll = 30.0

    result = ik.solve(shoulder, target, forearm_roll_deg=roll)
    if result is None:
        print("  Target unreachable!")
        return

    print(f"\n  Shoulder:         [{shoulder[0]:.3f}, {shoulder[1]:.3f}, {shoulder[2]:.3f}]")
    print(f"  Target wrist:     [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}]")
    print(f"  Forearm roll:     {roll}°")
    print(f"  ---")
    e = result["elbow_pos"]
    w = result["wrist_pos"]
    print(f"  Elbow position:   [{e[0]:.3f}, {e[1]:.3f}, {e[2]:.3f}]")
    print(f"  Wrist position:   [{w[0]:.3f}, {w[1]:.3f}, {w[2]:.3f}]")
    print(f"  Elbow bend angle: {result['elbow_angle_deg']:.1f}°")
    print(f"  Wrist error:      {np.linalg.norm(w - target):.6f} m")


def demo_ik_roll_comparison():
    """Demo 9: Same target, different forearm rolls."""
    print("\n" + "="*60)
    print("DEMO 9: Forearm Roll Does NOT Affect Wrist Position")
    print("="*60)

    ik = InverseKinematics(upper_arm_length=0.30, forearm_length=0.25)
    shoulder = np.array([0.15, 0.28, 0.0])
    target = np.array([0.40, 0.15, -0.10])

    for roll in [0.0, 45.0, 90.0, -30.0]:
        result = ik.solve(shoulder, target, forearm_roll_deg=roll)
        if result is None:
            print(f"  Roll {roll:6.1f}°: UNREACHABLE")
            continue
        w = result["wrist_pos"]
        err = np.linalg.norm(w - target)
        print(f"  Roll {roll:6.1f}° -> elbow bend {result['elbow_angle_deg']:5.1f}°, wrist error {err:.2e} m")

    print("\n  Roll only spins the forearm around its own bone axis.")


def demo_ik_from_imu():
    """Demo 10: IK from forearm IMU — decompose pitch/yaw/roll."""
    print("\n" + "="*60)
    print("DEMO 10: IK from Forearm IMU (Intrinsic Pitch->Yaw->Roll)")
    print("="*60)

    ik = InverseKinematics(upper_arm_length=0.30, forearm_length=0.25)
    shoulder = np.array([0.15, 0.28, 0.0])

    # Build a quaternion: 20° pitch (Y), 15° yaw (Z), 30° roll (X)
    # Intrinsic YZX: R = Ry(20) * Rz(15) * Rx(30)
    rot = Rotation.from_euler("YZX", [20, 15, 30], degrees=True)
    forearm_quat = rot.as_quat()

    print(f"  Built quat from pitch=20° yaw=15° roll=30°")

    pitch, yaw, roll = ik.decompose_imu(forearm_quat)
    print(f"  Decomposed -> pitch={pitch:.1f}°  yaw={yaw:.1f}°  roll={roll:.1f}°")

    result = ik.solve_from_imu(shoulder, forearm_quat)
    if result is None:
        print("  Target unreachable!")
        return
    e = result["elbow_pos"]
    w = result["wrist_pos"]
    print(f"  Elbow:  [{e[0]:.3f}, {e[1]:.3f}, {e[2]:.3f}]")
    print(f"  Wrist:  [{w[0]:.3f}, {w[1]:.3f}, {w[2]:.3f}]")
    print(f"  Elbow bend: {result['elbow_angle_deg']:.1f}°")


def demo_ik_roll_swaps_axes():
    """Demo 11: Roll at 90° swaps pitch and yaw roles."""
    print("\n" + "="*60)
    print("DEMO 11: Roll Rotates the Pitch/Yaw Frame")
    print("="*60)

    ik = InverseKinematics(upper_arm_length=0.30, forearm_length=0.25)

    # Pure pitch 30° (up/down), no roll
    rot_no_roll = Rotation.from_euler("YZX", [30, 0, 0], degrees=True)
    p, y, r = ik.decompose_imu(rot_no_roll.as_quat())
    bone_dir_no_roll = Rotation.from_euler("YZX", [30, 0, 0], degrees=True).apply([1, 0, 0])
    print(f"  No roll:   pitch={p:5.1f}°  yaw={y:5.1f}°  roll={r:5.1f}°")
    print(f"             bone dir = [{bone_dir_no_roll[0]:.3f}, {bone_dir_no_roll[1]:.3f}, {bone_dir_no_roll[2]:.3f}]")

    # Same physical movement but with 90° roll — pitch becomes yaw
    rot_with_roll = Rotation.from_euler("YZX", [0, 30, 90], degrees=True)
    p2, y2, r2 = ik.decompose_imu(rot_with_roll.as_quat())
    bone_dir_with_roll = Rotation.from_euler("YZX", [0, 30, 0], degrees=True).apply([1, 0, 0])
    print(f"  90° roll:  pitch={p2:5.1f}°  yaw={y2:5.1f}°  roll={r2:5.1f}°")
    print(f"             bone dir = [{bone_dir_with_roll[0]:.3f}, {bone_dir_with_roll[1]:.3f}, {bone_dir_with_roll[2]:.3f}]")

    print("\n  With 90° roll, what was a 30° pitch (up/down) is now a")
    print("  30° yaw (side to side). The intrinsic decomposition")
    print("  handles this automatically.")


def demo_ik_reversed_axes():
    """Demo 12: Reversed axes config swaps pitch and yaw."""
    print("\n" + "="*60)
    print("DEMO 12: Reversed Axes Config (Swap Pitch <-> Yaw)")
    print("="*60)

    axes_default = IKAxesConfig()
    axes_reversed = axes_default.reversed()

    print(f"  Default:  euler={axes_default.euler_sequence}  (pitch={axes_default.pitch_axis}, yaw={axes_default.yaw_axis})")
    print(f"  Reversed: euler={axes_reversed.euler_sequence}  (pitch={axes_reversed.pitch_axis}, yaw={axes_reversed.yaw_axis})")

    ik_default = InverseKinematics(0.30, 0.25, axes=axes_default)
    ik_reversed = InverseKinematics(0.30, 0.25, axes=axes_reversed)

    rot = Rotation.from_euler("YZX", [25, 10, 40], degrees=True)
    quat = rot.as_quat()

    p1, y1, r1 = ik_default.decompose_imu(quat)
    p2, y2, r2 = ik_reversed.decompose_imu(quat)

    print(f"\n  Same quat, default axes:  pitch={p1:5.1f}°  yaw={y1:5.1f}°  roll={r1:5.1f}°")
    print(f"  Same quat, reversed axes: pitch={p2:5.1f}°  yaw={y2:5.1f}°  roll={r2:5.1f}°")
    print("\n  Reversing swaps which physical direction is 'up/down' vs 'side to side'.")


if __name__ == "__main__":
    try:
        demo_basic_arm()
        demo_arm_raised()
        demo_arm_bent()
        demo_calibration()
        demo_sparse_input()
        demo_full_body()
        demo_sensor_flexibility()
        demo_ik_basic()
        demo_ik_roll_comparison()
        demo_ik_from_imu()
        demo_ik_roll_swaps_axes()
        demo_ik_reversed_axes()

        print("\n" + "="*60)
        print("All demos completed successfully!")
        print("="*60 + "\n")
    except Exception as e:
        print(f"\nError: {e}")
        import traceback
        traceback.print_exc()
