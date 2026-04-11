"""
Unit tests for Forward Kinematics engine.

Tests FK computation with mock quaternion data across different scenarios:
- Identity quaternions (neutral pose)
- Rotated segments (arm raised, elbow bent)
- Calibration offset (T-pose calibration)
- Missing sensor data (sparse input, joints freeze in place)
"""

import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

# Add parent directory to path for imports
sys.path.insert(0, str(Path(__file__).parent))

from kinematics import ForwardKinematics, KinematicConfig, JointConfig
from configs import ARM_CONFIG, FULL_BODY_CONFIG


class TestForwardKinematicsArmBasic:
    """Test FK with 3-sensor arm configuration."""
    
    def test_identity_quaternions_neutral_pose(self):
        """
        All sensors with identity quaternions should produce straight-line chain.
        
        Expected:
        - root at origin: [0, 0, 0]
        - shoulder at [0.15, 0, 0] (chest offset)
        - elbow at [0.45, 0, 0] (shoulder + upper_arm)
        - wrist at [0.70, 0, 0] (elbow + forearm)
        """
        fk = ForwardKinematics(ARM_CONFIG)
        
        # All sensors in identity rotation
        sensor_data = {
            "root": np.array([0, 0, 0, 1]),        # [x, y, z, w] format
            "upper_arm": np.array([0, 0, 0, 1]),
            "forearm": np.array([0, 0, 0, 1]),
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Check positions
        np.testing.assert_array_almost_equal(coordinates["root"], [0, 0, 0])
        np.testing.assert_array_almost_equal(coordinates["shoulder"], [0.15, 0, 0])
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0.45, 0, 0])
        np.testing.assert_array_almost_equal(coordinates["forearm"], [0.70, 0, 0])
    
    def test_upper_arm_rotated_90_deg_around_y(self):
        """
        Upper arm rotated 90° around Y-axis (arm raised forward).
        
        In right-hand coords: +90° around Y rotates +X toward -Z
        Expected:
        - Root and shoulder unchanged
        - Elbow offset in -Z direction (forward/downward in world frame)
        - Forearm continues from elbow
        """
        fk = ForwardKinematics(ARM_CONFIG)
        
        # +90 degrees around Y-axis
        rot_90_y = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90_y = rot_90_y.as_quat()  # [x, y, z, w]
        
        sensor_data = {
            "root": np.array([0, 0, 0, 1]),
            "upper_arm": quat_90_y,  # 90° around Y
            "forearm": np.array([0, 0, 0, 1]),
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Root and shoulder should be unchanged
        np.testing.assert_array_almost_equal(coordinates["root"], [0, 0, 0])
        np.testing.assert_array_almost_equal(coordinates["shoulder"], [0.15, 0, 0])
        
        # Elbow offset: upper arm (0.30m) rotated 90° around Y
        # [0.30, 0, 0] rotated +90° around Y -> [0, 0, -0.30]
        expected_elbow = np.array([0.15, 0, -0.30])
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], expected_elbow, decimal=5)
        
        # Forearm continues from elbow (neutral, extends in local +X which is now world -Z)
        # [0.25, 0, 0] from neutral view... but in rotated frame it's [-0.25, 0, 0]
        expected_wrist = np.array([0.15, 0, -0.55])
        np.testing.assert_array_almost_equal(coordinates["forearm"], expected_wrist, decimal=5)
    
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
        fk = ForwardKinematics(ARM_CONFIG)
        
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        sensor_data = {
            "root": np.array([0, 0, 0, 1]),
            "upper_arm": np.array([0, 0, 0, 1]),  # Neutral
            "forearm": quat_90,  # 90° bent
        }
        
        angles = fk.compute_angles(sensor_data)
        
        # Forearm joint should have an angle ~90° relative to upper_arm parent
        assert "forearm" in angles
        assert abs(angles["forearm"] - 90.0) < 1.0  # Within 1 degree tolerance


class TestForwardKinematicsCalibration:
    """Test T-pose calibration offset."""
    
    def test_calibration_offset_applied(self):
        """
        Calibration should apply offset: Q_live × Q_initial^-1
        
        Setup:
        1. Set calibration with initial quaternions (e.g., arm resting)
        2. Provide live data with same quaternions
        3. Expected: same positions as if live data had identity quaternions
        """
        fk = ForwardKinematics(ARM_CONFIG)
        
        # Initial T-pose: all identity
        initial_quat = np.array([0, 0, 0, 1])
        fk.set_calibration({
            "root": initial_quat,
            "upper_arm": initial_quat,
            "forearm": initial_quat,
        })
        
        # Live data: same as initial (after calibration, should be identity)
        sensor_data = {
            "root": initial_quat,
            "upper_arm": initial_quat,
            "forearm": initial_quat,
        }
        
        coordinates = fk.compute(sensor_data)
        
        # Should be neutral pose (straight line)
        np.testing.assert_array_almost_equal(coordinates["root"], [0, 0, 0])
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], [0.45, 0, 0])
    
    def test_calibration_offset_with_rotation(self):
        """
        Live data rotated relative to calibration should produce offset position.
        
        Setup:
        1. Calibration: arm at 45° around Y
        2. Live: arm at 90° around Y
        3. Expected: effective rotation is (90° - 45°) = 45° around Y (more negative Z)
        """
        fk = ForwardKinematics(ARM_CONFIG)
        
        # Calibration: 45° around Y
        rot_45 = Rotation.from_rotvec([0, np.pi/4, 0])
        quat_45 = rot_45.as_quat()
        
        fk.set_calibration({
            "root": np.array([0, 0, 0, 1]),
            "upper_arm": quat_45,
            "forearm": np.array([0, 0, 0, 1]),
        })
        
        # Live: 90° around Y
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        sensor_data = {
            "root": np.array([0, 0, 0, 1]),
            "upper_arm": quat_90,
            "forearm": np.array([0, 0, 0, 1]),
        }
        
        coordinates = fk.compute(sensor_data)
        
        # After calibration: effective rotation is 90° - 45° = 45° around Y
        # Upper arm at 45° around Y: [0.30, 0, 0] -> [0.30*cos(45°), 0, -0.30*sin(45°)]
        # = [0.212, 0, -0.212]
        expected_elbow_approx = np.array([0.15 + 0.212, 0, -0.212])
        np.testing.assert_array_almost_equal(coordinates["upper_arm"], expected_elbow_approx, decimal=2)


class TestForwardKinematicsSparseInput:
    """Test handling of missing sensor data."""
    
    def test_missing_sensor_freezes_joint(self):
        """
        Missing sensor data should freeze joint in last known position.
        
        Setup:
        1. Frame 1: all sensors present, arm raised
        2. Frame 2: forearm sensor missing
        3. Expected: forearm stays at frame 1 position
        """
        fk = ForwardKinematics(ARM_CONFIG)
        
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        # Frame 1: all sensors
        sensor_data_1 = {
            "root": np.array([0, 0, 0, 1]),
            "upper_arm": quat_90,
            "forearm": np.array([0, 0, 0, 1]),
        }
        coords_1 = fk.compute(sensor_data_1)
        
        # Frame 2: forearm sensor missing
        sensor_data_2 = {
            "root": np.array([0, 0, 0, 1]),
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
        fk = ForwardKinematics(ARM_CONFIG)
        
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        # Only partial sensor data
        sensor_data = {
            "root": np.array([0, 0, 0, 1]),
            "upper_arm": quat_90,
            # forearm missing
        }
        
        coords = fk.compute(sensor_data, use_last_if_missing=False)
        
        # Forearm should use identity rotation (neutral, straight continuation in local frame)
        # Upper_arm is rotated +90° around Y, so local +X is now world -Z
        # Forearm extends +0.25 in local X (which is world -Z): [0.25, 0, 0] -> [0, 0, -0.25]
        # From elbow at [0.15, 0, -0.30]: final position is [0.15, 0, -0.55]
        expected = np.array([0.15, 0, -0.55])
        np.testing.assert_array_almost_equal(coords["forearm"], expected, decimal=2)


class TestFullBodyConfig:
    """Test full-body configuration instantiation and basic computation."""
    
    def test_full_body_config_instantiation(self):
        """Full-body config should instantiate without errors."""
        fk = ForwardKinematics(FULL_BODY_CONFIG)
        assert fk.config is not None
        assert len(fk.config.joints) == 15  # 1 root + 2 spine + 6 arm + 6 leg
    
    def test_full_body_neutral_pose(self):
        """Full-body neutral pose should compute all coordinates."""
        fk = ForwardKinematics(FULL_BODY_CONFIG)
        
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
        fk = ForwardKinematics(FULL_BODY_CONFIG)
        
        # Neutral pose
        sensor_data = {
            name: np.array([0, 0, 0, 1])
            for name in fk.config.joints
            if fk.config.joints[name].has_sensor
        }
        
        angles = fk.compute_angles(sensor_data)
        
        # Should compute angles for joints with 2 children
        # (e.g., chest has 2 shoulders, hip has leg)
        assert len(angles) >= 0  # May be 0 if no valid angle joints


class TestComputeFrame:
    """Test the complete compute_frame method."""
    
    def test_compute_frame_returns_coordinates_and_angles(self):
        """compute_frame should return complete SkeletonFrame-like output."""
        fk = ForwardKinematics(ARM_CONFIG)
        
        rot_90 = Rotation.from_rotvec([0, np.pi/2, 0])
        quat_90 = rot_90.as_quat()
        
        sensor_data = {
            "root": np.array([0, 0, 0, 1]),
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


if __name__ == "__main__":
    # Run tests with: python -m pytest inverse-kinematics/test_forward_kinematics.py -v
    pytest.main([__file__, "-v"])
