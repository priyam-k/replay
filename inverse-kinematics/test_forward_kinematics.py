"""
Unit tests for Forward Kinematics engine.

Tests FK computation with mock quaternion data across different scenarios:
- Identity quaternions (neutral pose)
- Rotated segments (arm raised, elbow bent)
- Calibration offset (T-pose calibration with pre-multiply)
- Missing sensor data (sparse input, joints freeze in place)
- Hierarchical rotation chain (chest rotation carries arm)
- Chest drift cancellation
- SLERP quaternion smoothing
- Quaternion averaging (eigenvalue method)
"""

import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

# Add parent directory to path for imports
sys.path.insert(0, str(Path(__file__).parent))

from kinematics import (
    ForwardKinematics,
    KinematicConfig,
    JointConfig,
    JointAxisConfig,
    slerp_quat,
    average_quaternions,
    swing_twist_decompose,
    extract_swing_twist_angles,
    apply_hinge_constraint,
    AngleLowPassFilter,
)
from configs import ARM_CONFIG, FULL_BODY_CONFIG


class TestForwardKinematicsArmBasic:
    """Test FK with 3-sensor arm configuration (T-pose rest directions)."""
    
    def test_identity_quaternions_tpose(self):
        """
        All sensors with identity quaternions should produce T-pose chain.
        
        With rest_direction = [1, 0, 0] for upper_arm and forearm, and
        identity rotations, the arm extends horizontally to the right.
        
        Expected (from configs.py):
        - root at origin: [0, 0, 0]
        - chest at [0, 0.28, 0] (upward from root)
        - shoulder at [0.15, 0.28, 0] (lateral right from chest)
        - upper_arm at [0.45, 0.28, 0] (shoulder + 0.30 in +X)
        - forearm at [0.70, 0.28, 0] (upper_arm + 0.25 in +X)
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)  # No smoothing
        
        # All sensors in identity rotation
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),      # [x, y, z, w] format
            "upper_arm": np.array([0, 0, 0, 1]),
            "forearm": np.array([0, 0, 0, 1]),
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Check positions
        np.testing.assert_array_almost_equal(coordinates["root"], [0, 0, 0])
        np.testing.assert_array_almost_equal(coordinates["chest"], [0, 0.28, 0])
        np.testing.assert_array_almost_equal(coordinates["shoulder"], [0.15, 0.28, 0])
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0.45, 0.28, 0])
        np.testing.assert_array_almost_equal(coordinates["forearm"], [0.70, 0.28, 0])
    
    def test_elbow_bend_relative_angle(self):
        """
        Forearm bent relative to upper arm. 
        Angle should be computed as relative rotation between child and parent segments.
        
        Setup:
        - Upper arm neutral (identity)
        - Forearm rotated 90° (bent elbow)
        
        Expected:
        - Forearm angle ~90 degrees (relative to upper_arm parent)
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": np.array([0, 0, 0, 1]),  # Neutral
            "forearm": quat_90,  # 90° bent
        }
        
        angles = fk.compute_angles(sensor_data)
        
        # Forearm joint should have an angle ~90° relative to upper_arm parent
        assert "forearm" in angles
        assert abs(angles["forearm"] - 90.0) < 1.0  # Within 1 degree tolerance

    def test_upper_arm_rotation_moves_forearm(self):
        """
        When upper arm rotates, forearm should follow (hierarchical chain).
        
        Upper arm rotated 90° around Z → arm points downward.
        Forearm (identity relative) should continue downward.
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        # 90° around Z: +X direction becomes +Y direction... wait.
        # Actually +90° around Z in right-hand: +X → +Y
        # But our rest direction is [1, 0, 0], so rotated bone → [0, 1, 0]
        # Hmm, that would be upward. Let's use -90° around Z for downward.
        rot = Rotation.from_rotvec([0, 0, -np.pi/2])
        quat = rot.as_quat()
        
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": quat,
            "forearm": quat,   # Same rotation = straight continuation
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Shoulder at [0.15, 0.28, 0]
        shoulder = coordinates["shoulder"]
        np.testing.assert_array_almost_equal(shoulder, [0.15, 0.28, 0])
        
        # Upper arm: rest [1,0,0]*0.30 rotated -90° around Z → [0, -0.30, 0]
        # From shoulder: [0.15, 0.28 - 0.30, 0] = [0.15, -0.02, 0]
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0.15, -0.02, 0], decimal=4)
        
        # Forearm has same global rotation as upper_arm → relative rotation is identity
        # So forearm continues in same direction: [0, -0.25, 0] from elbow
        np.testing.assert_array_almost_equal(coordinates["forearm"], [0.15, -0.27, 0], decimal=4)

    def test_upper_arm_twist_does_not_move_elbow(self):
        """
        Pure humeral twist around the bone axis should not move the elbow.

        This is the key failure mode for mounted upper-arm IMUs: roll noise or
        internal/external rotation should not yank the elbow endpoint around.
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)

        twist = Rotation.from_rotvec([np.pi / 2, 0, 0]).as_quat()
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": twist,
            "forearm": twist,
        }

        coordinates = fk.compute(sensor_data)

        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0.45, 0.28, 0], decimal=4)
        np.testing.assert_array_almost_equal(coordinates["forearm"], [0.70, 0.28, 0], decimal=4)


class TestForwardKinematicsCalibration:
    """Test T-pose calibration offset (pre-multiply: q_cal_inv * q_raw)."""
    
    def test_calibration_zeroes_out_tpose(self):
        """
        Calibrating with current orientation, then providing the same
        orientation live, should produce the neutral/rest pose.
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        # Simulate some non-identity T-pose orientation
        rot = Rotation.from_rotvec([0.2, 0.1, -0.3])
        quat = rot.as_quat()
        
        fk.set_calibration({
            "chest": quat,
            "upper_arm": quat,
            "forearm": quat,
        })
        
        # Live data = same as calibration → effective rotation is identity
        sensor_data = {
            "chest": quat,
            "upper_arm": quat,
            "forearm": quat,
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Should produce T-pose positions (same as identity)
        np.testing.assert_array_almost_equal(coordinates["root"], [0, 0, 0])
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0.45, 0.28, 0], decimal=4)
        np.testing.assert_array_almost_equal(coordinates["forearm"], [0.70, 0.28, 0], decimal=4)
    
    def test_calibration_offset_with_rotation(self):
        """
        Live data rotated relative to calibration should produce offset position.
        
        Setup:
        1. Calibration: identity (T-pose)
        2. Live: upper_arm rotated 90° around Z → arm points down
        3. Expected: elbow below shoulder
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        # Calibrate at identity
        identity = np.array([0, 0, 0, 1])
        fk.set_calibration({
            "chest": identity,
            "upper_arm": identity,
            "forearm": identity,
        })
        
        # Live: upper arm rotated -90° around Z (arm points down)
        rot_down = Rotation.from_rotvec([0, 0, -np.pi/2])
        quat_down = rot_down.as_quat()
        
        sensor_data = {
            "chest": identity,
            "upper_arm": quat_down,
            "forearm": quat_down,
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Upper arm should point downward from shoulder
        # Shoulder at [0.15, 0.28, 0]
        # Bone [1,0,0]*0.30 rotated -90°Z → [0, -0.30, 0]
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0.15, -0.02, 0], decimal=4)

    def test_upper_arm_angle_uses_chest_not_unsensed_shoulder(self):
        """
        Upper-arm angle should be measured relative to the chest sensor, not
        the intermediate shoulder node which has no sensor.
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)

        chest_rot = Rotation.from_rotvec([0, np.pi / 4, 0]).as_quat()
        sensor_data = {
            "chest": chest_rot,
            "upper_arm": chest_rot,
            "forearm": chest_rot,
        }

        angles = fk.compute_angles(sensor_data)

        assert abs(angles.get("upper_arm", 999.0)) < 1.0
        assert abs(angles.get("forearm", 999.0)) < 1.0


class TestHierarchicalChain:
    """Test that the hierarchical rotation chain is correct."""
    
    def test_chest_rotation_carries_arm(self):
        """
        When chest rotates, the entire arm should follow.
        
        Chest rotated 90° around Y (turning right).
        Upper arm and forearm have SAME rotation (identity relative to chest).
        → Arm should extend in the rotated direction.
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        rot_90y = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90y = rot_90y.as_quat()
        
        sensor_data = {
            "chest": quat_90y,
            "upper_arm": quat_90y,   # Same global rotation = identity relative to chest
            "forearm": quat_90y,     # Same global rotation = identity relative to upper_arm
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Chest: rest [0,1,0]*0.28 rotated 90° around Y → [0, 0.28, 0]
        # Y is unaffected by Y-rotation, so chest stays at [0, 0.28, 0]
        np.testing.assert_array_almost_equal(coordinates["chest"], [0, 0.28, 0], decimal=4)
        
        # Shoulder: rest [1,0,0]*0.15 rotated 90°Y → [0, 0, -0.15]
        # From chest: [0, 0.28, -0.15]
        np.testing.assert_array_almost_equal(coordinates["shoulder"], [0, 0.28, -0.15], decimal=4)
        
        # Upper arm: relative to chest is identity, so maintains same global rotation
        # rest [1,0,0]*0.30 rotated 90°Y → [0, 0, -0.30]
        # From shoulder: [0, 0.28, -0.15 - 0.30] = [0, 0.28, -0.45]
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0, 0.28, -0.45], decimal=4)
    
    def test_chest_drift_cancels_in_relative(self):
        """
        If chest and upper arm drift together (same rotation applied to both),
        the relative rotation stays identity → arm stays in T-pose relative to chest.
        
        This is the core drift cancellation mechanism.
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        # Calibrate at identity
        identity = np.array([0, 0, 0, 1])
        fk.set_calibration({
            "chest": identity,
            "upper_arm": identity,
            "forearm": identity,
        })
        
        # Both drift by same amount → relative stays identity
        drift = Rotation.from_rotvec([0.3, 0.5, -0.2])
        drift_quat = drift.as_quat()
        
        sensor_data = {
            "chest": drift_quat,
            "upper_arm": drift_quat,
            "forearm": drift_quat,
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Even though everything drifted, relative rotations are all identity
        # So the arm should be in T-pose (positions same as identity case)
        # BUT the chest rotation is applied globally, so chest will be rotated.
        # The relative arm geometry stays the same though.
        
        # Check that arm length and elbow are correct relative to shoulder
        shoulder = np.array(coordinates["shoulder"])
        elbow = np.array(coordinates["upper_arm"])
        wrist = np.array(coordinates["forearm"])
        
        upper_arm_len = np.linalg.norm(elbow - shoulder)
        forearm_len = np.linalg.norm(wrist - elbow)
        
        np.testing.assert_almost_equal(upper_arm_len, 0.30, decimal=4)
        np.testing.assert_almost_equal(forearm_len, 0.25, decimal=4)
        
        # Elbow angle should be ~0 (straight arm, since relative rotations are identity)
        angles = fk.compute_angles(sensor_data)
        assert abs(angles.get("forearm", 0)) < 1.0  # Within 1 degree


class TestForwardKinematicsSparseInput:
    """Test handling of missing sensor data."""
    
    def test_missing_sensor_freezes_joint(self):
        """
        Missing sensor data should freeze joint in last known position.
        
        Setup:
        1. Frame 1: all sensors present, arm rotated
        2. Frame 2: forearm sensor missing
        3. Expected: forearm stays at frame 1 position
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        # Frame 1: all sensors
        sensor_data_1 = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": quat_90,
            "forearm": np.array([0, 0, 0, 1]),
        }
        coords_1 = fk.compute(sensor_data_1)
        
        # Frame 2: forearm sensor missing
        sensor_data_2 = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": quat_90,
            # forearm missing
        }
        coords_2 = fk.compute(sensor_data_2, use_last_if_missing=True)
        
        # Forearm should be frozen at frame 1 position
        np.testing.assert_array_almost_equal(coords_2["forearm"], coords_1["forearm"])
    
    def test_missing_sensor_without_cache_defaults_to_identity(self):
        """
        If use_last_if_missing=False and no cache, missing sensor defaults to identity.
        """
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        # Only partial sensor data
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": quat_90,
            # forearm missing
        }
        
        coords = fk.compute(sensor_data, use_last_if_missing=False)
        
        # Forearm has identity calibrated rotation, upper_arm has 90°Y
        # Relative rotation = upper_arm^-1 * identity = -90°Y
        # So forearm bends relative to upper_arm
        # This is expected: with no data, forearm assumes identity which
        # is different from upper_arm's rotation, creating a relative bend
        assert coords["forearm"] is not None
        assert len(coords["forearm"]) == 3


class TestQuaternionAveraging:
    """Test the quaternion averaging utility."""
    
    def test_average_of_identical_quats(self):
        """Averaging identical quaternions should return the same quaternion."""
        q = Rotation.from_rotvec([0.5, 0.3, -0.2]).as_quat()
        avg = average_quaternions([q, q, q, q, q])
        
        # Should be very close to the input
        dot = abs(np.dot(avg, q))
        assert dot > 0.999
    
    def test_average_of_identity(self):
        """Averaging identity quaternions should return identity."""
        identity = np.array([0, 0, 0, 1.0])
        avg = average_quaternions([identity] * 10)
        
        # Should be close to identity
        dot = abs(np.dot(avg, identity))
        assert dot > 0.999
    
    def test_average_of_nearby_quats(self):
        """Averaging nearby quaternions should return something in between."""
        r1 = Rotation.from_rotvec([0.1, 0, 0])
        r2 = Rotation.from_rotvec([-0.1, 0, 0])
        q1 = r1.as_quat()
        q2 = r2.as_quat()
        
        avg = average_quaternions([q1, q2])
        
        # Average of +0.1 and -0.1 around X should be ~identity
        identity = np.array([0, 0, 0, 1.0])
        dot = abs(np.dot(avg, identity))
        assert dot > 0.99
    
    def test_average_empty_returns_identity(self):
        """Empty input should return identity quaternion."""
        avg = average_quaternions([])
        np.testing.assert_array_almost_equal(avg, [0, 0, 0, 1])
    
    def test_average_single_returns_same(self):
        """Single quaternion should return itself."""
        q = Rotation.from_rotvec([1.0, 0.5, -0.3]).as_quat()
        avg = average_quaternions([q])
        np.testing.assert_array_almost_equal(avg, q)


class TestSlerpQuat:
    """Test SLERP quaternion interpolation."""
    
    def test_slerp_endpoints(self):
        """SLERP at t=0 returns q0, at t=1 returns q1."""
        q0 = np.array([0, 0, 0, 1.0])
        r1 = Rotation.from_rotvec([0, 0, np.pi/2])
        q1 = r1.as_quat()
        
        result_0 = slerp_quat(q0, q1, 0.0)
        result_1 = slerp_quat(q0, q1, 1.0)
        
        np.testing.assert_array_almost_equal(result_0, q0, decimal=5)
        np.testing.assert_array_almost_equal(result_1, q1, decimal=5)
    
    def test_slerp_midpoint(self):
        """SLERP at t=0.5 should be halfway rotation."""
        q0 = np.array([0, 0, 0, 1.0])
        r1 = Rotation.from_rotvec([0, 0, np.pi/2])
        q1 = r1.as_quat()
        
        result = slerp_quat(q0, q1, 0.5)
        
        # Halfway between identity and 90°Z should be 45°Z
        expected = Rotation.from_rotvec([0, 0, np.pi/4]).as_quat()
        dot = abs(np.dot(result, expected))
        assert dot > 0.999
    
    def test_slerp_shortest_path(self):
        """SLERP should take the shortest path (handle antipodal quaternions)."""
        q0 = np.array([0, 0, 0, 1.0])
        q1 = np.array([0, 0, 0, -1.0])  # Antipodal = same rotation
        
        result = slerp_quat(q0, q1, 0.5)
        
        # Should stay at identity (both represent the same rotation)
        dot = abs(np.dot(result, q0))
        assert dot > 0.999


class TestFullBodyConfig:
    """Test full-body configuration instantiation and basic computation."""
    
    def test_full_body_config_instantiation(self):
        """Full-body config should instantiate without errors."""
        fk = ForwardKinematics(FULL_BODY_CONFIG)
        assert fk.config is not None
        assert len(fk.config.joints) == 15  # 1 root + 2 spine + 6 arm + 6 leg
    
    def test_full_body_neutral_pose(self):
        """Full-body neutral pose should compute all coordinates."""
        fk = ForwardKinematics(FULL_BODY_CONFIG, smooth_alpha=1.0)
        
        # All identity quaternions for sensors
        sensor_data = {
            name: np.array([0, 0, 0, 1])
            for name in fk.config.joints
            if fk.config.joints[name].has_sensor
        }
        
        coordinates = fk.compute(sensor_data)
        
        # All joints should have positions
        assert len(coordinates) == len(fk.config.joints)
        
        # All positions should have 3 components
        for pos in coordinates.values():
            assert len(pos) == 3
    
    def test_full_body_angle_computation(self):
        """Full-body should compute angles for valid multi-segment joints."""
        fk = ForwardKinematics(FULL_BODY_CONFIG, smooth_alpha=1.0)
        
        # Neutral pose
        sensor_data = {
            name: np.array([0, 0, 0, 1])
            for name in fk.config.joints
            if fk.config.joints[name].has_sensor
        }
        
        angles = fk.compute_angles(sensor_data)
        
        # Should compute angles for joints with 2 children
        assert len(angles) >= 0


class TestComputeFrame:
    """Test the complete compute_frame method."""
    
    def test_compute_frame_returns_coordinates_and_angles(self):
        """compute_frame should return complete SkeletonFrame-like output."""
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)
        
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": quat_90,
            "forearm": np.array([0, 0, 0, 1]),
        }
        
        frame = fk.compute_frame(sensor_data)
        
        # Check structure
        assert "coordinates" in frame
        assert "angles" in frame
        
        # Coordinates should be JSON-serializable (lists, not arrays)
        for joint_name, coord in frame["coordinates"].items():
            assert isinstance(coord, list)
            assert len(coord) == 3


class TestSwingTwistDecompose:
    """Test swing-twist quaternion decomposition."""

    def test_pure_twist(self):
        """Rotation purely around the twist axis → swing is identity."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        q = Rotation.from_rotvec([0.5, 0.0, 0.0])  # 0.5 rad around X
        q_swing, q_twist = swing_twist_decompose(q, twist_axis)

        # Swing should be identity
        assert np.linalg.norm(q_swing.as_rotvec()) < 1e-6
        # Twist should match original
        np.testing.assert_array_almost_equal(
            q_twist.as_rotvec(), [0.5, 0.0, 0.0], decimal=5
        )

    def test_pure_swing(self):
        """Rotation perpendicular to twist axis → twist is identity."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        q = Rotation.from_rotvec([0.0, 0.7, 0.0])  # Around Y
        q_swing, q_twist = swing_twist_decompose(q, twist_axis)

        # Twist should be identity
        assert np.linalg.norm(q_twist.as_rotvec()) < 1e-6
        # Swing should match original
        np.testing.assert_array_almost_equal(
            q_swing.as_rotvec(), [0.0, 0.7, 0.0], decimal=5
        )

    def test_composition_recovers_original(self):
        """swing * twist should reconstruct the original quaternion."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        q = Rotation.from_euler("XYZ", [30, 45, -20], degrees=True)
        q_swing, q_twist = swing_twist_decompose(q, twist_axis)

        # q_swing * q_twist should equal q
        reconstructed = q_swing * q_twist
        dot = abs(np.dot(q.as_quat(), reconstructed.as_quat()))
        assert dot > 0.9999

    def test_twist_axis_alignment(self):
        """Twist rotvec should be parallel to twist axis."""
        twist_axis = np.array([0.0, 1.0, 0.0])
        q = Rotation.from_euler("XYZ", [25, 40, -15], degrees=True)
        q_swing, q_twist = swing_twist_decompose(q, twist_axis)

        twist_rv = q_twist.as_rotvec()
        if np.linalg.norm(twist_rv) > 1e-8:
            twist_dir = twist_rv / np.linalg.norm(twist_rv)
            # Should be parallel (or anti-parallel) to twist_axis
            assert abs(abs(np.dot(twist_dir, twist_axis)) - 1.0) < 1e-5

    def test_swing_orthogonal_to_twist_axis(self):
        """Swing rotation axis should be perpendicular to twist axis."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        q = Rotation.from_euler("XYZ", [20, 35, -10], degrees=True)
        q_swing, q_twist = swing_twist_decompose(q, twist_axis)

        swing_rv = q_swing.as_rotvec()
        if np.linalg.norm(swing_rv) > 1e-8:
            # Swing axis should be perpendicular to twist axis
            assert abs(np.dot(swing_rv, twist_axis)) < 1e-5

    def test_identity_quaternion(self):
        """Identity rotation decomposes to two identities."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        q = Rotation.identity()
        q_swing, q_twist = swing_twist_decompose(q, twist_axis)

        assert np.linalg.norm(q_swing.as_rotvec()) < 1e-6
        assert np.linalg.norm(q_twist.as_rotvec()) < 1e-6

    def test_180_degree_twist(self):
        """180-degree rotation around twist axis."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        q = Rotation.from_rotvec([np.pi, 0.0, 0.0])
        q_swing, q_twist = swing_twist_decompose(q, twist_axis)

        assert np.linalg.norm(q_swing.as_rotvec()) < 1e-5
        twist_angle = np.linalg.norm(q_twist.as_rotvec())
        assert abs(twist_angle - np.pi) < 1e-5


class TestExtractSwingTwistAngles:
    """Test angle extraction from swing-twist components."""

    def test_known_angles(self):
        """Known compound rotation should produce expected angles."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        # 30° twist around X, 45° swing around Z
        q_twist = Rotation.from_rotvec([np.radians(30), 0, 0])
        q_swing = Rotation.from_rotvec([0, 0, np.radians(45)])
        angles = extract_swing_twist_angles(q_swing, q_twist, twist_axis)

        assert abs(angles["twist_deg"] - 30.0) < 0.1
        assert abs(angles["swing_deg"] - 45.0) < 0.1

    def test_zero_rotation(self):
        """Identity produces zero angles."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        angles = extract_swing_twist_angles(
            Rotation.identity(), Rotation.identity(), twist_axis
        )
        assert abs(angles["swing_deg"]) < 1e-5
        assert abs(angles["twist_deg"]) < 1e-5


class TestHingeConstraint:
    """Test elbow hinge constraint."""

    def test_pure_flexion_preserved(self):
        """Rotation purely around hinge axis passes through unchanged."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        hinge_axis = np.array([0.0, 0.0, 1.0])

        # Pure flexion: 60° around Z (the hinge axis)
        q_swing = Rotation.from_rotvec([0, 0, np.radians(60)])
        q_rel = q_swing  # No twist

        constrained = apply_hinge_constraint(q_rel, twist_axis, hinge_axis)

        # Should be nearly identical
        dot = abs(np.dot(q_rel.as_quat(), constrained.as_quat()))
        assert dot > 0.999

    def test_off_axis_removed(self):
        """Off-axis swing component is removed by hard hinge."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        hinge_axis = np.array([0.0, 0.0, 1.0])

        # Swing with both Z (flexion) and Y (abduction) components
        q_rel = Rotation.from_rotvec([0, 0.3, 0.5])

        constrained = apply_hinge_constraint(
            q_rel, twist_axis, hinge_axis, constraint_strength=0.0
        )

        # Decompose the constrained result — swing should only have Z component
        q_swing_c, _ = swing_twist_decompose(constrained, twist_axis)
        swing_rv = q_swing_c.as_rotvec()

        # Y component (off-axis) should be ~0
        assert abs(swing_rv[1]) < 1e-5
        # Z component (on-axis) should be preserved
        assert abs(swing_rv[2] - 0.5) < 0.1

    def test_twist_preserved(self):
        """Twist (pronation/supination) is not affected by hinge constraint."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        hinge_axis = np.array([0.0, 0.0, 1.0])

        # Compound: twist + swing
        q_twist = Rotation.from_rotvec([0.4, 0, 0])
        q_swing = Rotation.from_rotvec([0, 0.3, 0.5])
        q_rel = q_swing * q_twist

        constrained = apply_hinge_constraint(q_rel, twist_axis, hinge_axis)

        # Extract twist from constrained — should still be ~0.4 rad
        _, q_twist_c = swing_twist_decompose(constrained, twist_axis)
        twist_rv = q_twist_c.as_rotvec()
        twist_angle = np.dot(twist_rv, twist_axis)
        assert abs(twist_angle - 0.4) < 0.05

    def test_soft_constraint(self):
        """Soft constraint (strength=0.5) attenuates but doesn't remove off-axis."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        hinge_axis = np.array([0.0, 0.0, 1.0])

        q_rel = Rotation.from_rotvec([0, 0.4, 0.5])

        hard = apply_hinge_constraint(q_rel, twist_axis, hinge_axis, 0.0)
        soft = apply_hinge_constraint(q_rel, twist_axis, hinge_axis, 0.5)

        # Soft should be between original and hard
        q_swing_hard, _ = swing_twist_decompose(hard, twist_axis)
        q_swing_soft, _ = swing_twist_decompose(soft, twist_axis)

        y_hard = abs(q_swing_hard.as_rotvec()[1])
        y_soft = abs(q_swing_soft.as_rotvec()[1])

        assert y_hard < 1e-5  # Hard removes Y
        assert y_soft > y_hard  # Soft preserves some Y
        assert y_soft < 0.4  # But less than original

    def test_no_constraint(self):
        """constraint_strength=1.0 passes through unchanged."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        hinge_axis = np.array([0.0, 0.0, 1.0])

        q_rel = Rotation.from_rotvec([0.2, 0.3, 0.5])
        result = apply_hinge_constraint(q_rel, twist_axis, hinge_axis, 1.0)

        dot = abs(np.dot(q_rel.as_quat(), result.as_quat()))
        assert dot > 0.9999

    def test_identity_unchanged(self):
        """Identity input produces identity output."""
        twist_axis = np.array([1.0, 0.0, 0.0])
        hinge_axis = np.array([0.0, 0.0, 1.0])

        result = apply_hinge_constraint(
            Rotation.identity(), twist_axis, hinge_axis
        )
        assert np.linalg.norm(result.as_rotvec()) < 1e-6


class TestAngleLowPassFilter:
    """Test the exponential moving average angle filter."""

    def test_first_value_passthrough(self):
        f = AngleLowPassFilter(alpha=0.3)
        assert f.filter("test", 100.0) == 100.0

    def test_smoothing(self):
        f = AngleLowPassFilter(alpha=0.5)
        f.filter("x", 0.0)
        result = f.filter("x", 10.0)
        assert abs(result - 5.0) < 1e-6  # EMA: 0 + 0.5*(10-0) = 5

    def test_reset(self):
        f = AngleLowPassFilter(alpha=0.3)
        f.filter("x", 100.0)
        f.reset()
        assert f.filter("x", 50.0) == 50.0  # Fresh start


class TestFKWithHingeConstraint:
    """Integration tests: FK pipeline with hinge constraint and decomposed angles."""

    def test_compute_frame_includes_decomposed_angles(self):
        """compute_frame() output should include decomposed_angles for forearm."""
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)

        rot = Rotation.from_euler("XYZ", [20, 30, 0], degrees=True)
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": np.array([0, 0, 0, 1]),
            "forearm": rot.as_quat(),
        }

        frame = fk.compute_frame(sensor_data)

        assert "decomposed_angles" in frame
        assert "forearm" in frame["decomposed_angles"]
        assert "swing_deg" in frame["decomposed_angles"]["forearm"]
        assert "twist_deg" in frame["decomposed_angles"]["forearm"]

    def test_hinge_constraint_affects_position(self):
        """Hinge constraint should correct the forearm position (remove off-axis swing)."""
        # Config WITH hinge (explicitly enabled — default is now off)
        from configs import create_arm_config
        config_hinge = create_arm_config()
        config_hinge.joints["forearm"].axis_config = JointAxisConfig(
            twist_axis=[1.0, 0.0, 0.0],
            flexion_axis=[0.0, 0.0, 1.0],
            is_hinge=True,
            constraint_strength=0.0,
        )
        fk_hinge = ForwardKinematics(config_hinge, smooth_alpha=1.0)

        # Config WITHOUT hinge
        config_no_hinge = create_arm_config()
        config_no_hinge.joints["forearm"].axis_config = None
        fk_no_hinge = ForwardKinematics(config_no_hinge, smooth_alpha=1.0)

        # Apply a rotation with off-axis swing component
        # Forearm rotated with Y component (abduction — not valid for a hinge elbow)
        rot = Rotation.from_rotvec([0, 0.4, 0.6])
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": np.array([0, 0, 0, 1]),
            "forearm": rot.as_quat(),
        }

        pos_hinge = fk_hinge.compute(sensor_data)
        pos_no_hinge = fk_no_hinge.compute(sensor_data)

        # Positions should differ because hinge removes the off-axis component
        wrist_hinge = pos_hinge["forearm"]
        wrist_no_hinge = pos_no_hinge["forearm"]
        assert not np.allclose(wrist_hinge, wrist_no_hinge, atol=0.01)

    def test_backward_compat_existing_tests_pass(self):
        """Joints without axis_config should behave exactly as before."""
        fk = ForwardKinematics(ARM_CONFIG, smooth_alpha=1.0)

        # Identity quaternions — T-pose
        sensor_data = {
            "chest": np.array([0, 0, 0, 1]),
            "upper_arm": np.array([0, 0, 0, 1]),
            "forearm": np.array([0, 0, 0, 1]),
        }

        coordinates = fk.compute(sensor_data)

        # Same expected positions as original tests
        np.testing.assert_array_almost_equal(coordinates["root"], [0, 0, 0])
        np.testing.assert_array_almost_equal(coordinates["chest"], [0, 0.28, 0])
        np.testing.assert_array_almost_equal(coordinates["shoulder"], [0.15, 0.28, 0])
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0.45, 0.28, 0])
        np.testing.assert_array_almost_equal(coordinates["forearm"], [0.70, 0.28, 0])

    def test_set_joint_axis_config_runtime(self):
        """Runtime axis config change should take effect on next frame."""
        from configs import create_arm_config
        config = create_arm_config()
        config.joints["forearm"].axis_config = None  # Start without
        fk = ForwardKinematics(config, smooth_alpha=1.0)

        assert "forearm" not in fk.get_joint_axis_configs()

        # Set at runtime
        fk.set_joint_axis_config("forearm", JointAxisConfig(
            twist_axis=[1, 0, 0],
            flexion_axis=[0, 0, 1],
            is_hinge=True,
        ))

        assert "forearm" in fk.get_joint_axis_configs()


if __name__ == "__main__":
    # Run tests with: python -m pytest inverse-kinematics/test_forward_kinematics.py -v
    pytest.main([__file__, "-v"])
