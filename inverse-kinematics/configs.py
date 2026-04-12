"""
Preset kinematic configurations for common pose estimation scenarios.

Supports:
- ARM_CONFIG: 3 sensors (chest, upper_arm, forearm) - primary use case
- FULL_BODY_CONFIG: ~12 sensors (chest, back, shoulders, both arms, both legs)
"""

import numpy as np
from kinematics import KinematicConfig, JointConfig, JointAxisConfig


def create_arm_config() -> KinematicConfig:
    """
    3-sensor arm configuration: chest, upper_arm, forearm.
    
    Hierarchy:
        root (chest)
        └── shoulder
            └── upper_arm
                └── forearm
    
    Rest pose is T-POSE: arms extended horizontally to the right.
    Each segment should have 1 IMU sensor.
    """
    config = KinematicConfig()
    
    # Reasonable bone lengths (meters) for human arm
    config.joints = {
        "root": JointConfig(
            name="root",
            parent=None,
            bone_length=0.0,
            has_sensor=False  # Fixed hip anchor
        ),
        "chest": JointConfig(
            name="chest",
            parent="root",
            bone_length=0.28,  # Hip to chest
            has_sensor=True,  # IMU_1 — chest sensor
            rest_direction=[0.0, 1.0, 0.0]  # Upward (torso stick)
        ),
        "shoulder": JointConfig(
            name="shoulder",
            parent="chest",
            bone_length=0.15,  # Chest to shoulder
            has_sensor=False,
            rest_direction=[1.0, 0.0, 0.0]  # Lateral (right)
        ),
        "upper_arm": JointConfig(
            name="upper_arm",
            parent="shoulder",
            bone_length=0.30,  # Shoulder to elbow
            has_sensor=True,  # IMU_2 — upper arm sensor
            rest_direction=[1.0, 0.0, 0.0],  # Horizontal right (T-pose)
            axis_config=JointAxisConfig(
                twist_axis=[1.0, 0.0, 0.0],    # Humerus long axis
                flexion_axis=[0.0, 0.0, 1.0],  # Useful for decomposition readout
                is_hinge=False,
                constraint_strength=1.0,
            ),
        ),
        "forearm": JointConfig(
            name="forearm",
            parent="upper_arm",
            bone_length=0.25,  # Elbow to wrist
            has_sensor=True,  # IMU_3 — forearm sensor
            rest_direction=[1.0, 0.0, 0.0],  # Horizontal right (T-pose)
            axis_config=JointAxisConfig(
                twist_axis=[1.0, 0.0, 0.0],    # Roll: bone axis (pronation/supination)
                flexion_axis=[0.0, 0.0, 1.0],   # Pitch: elbow flexion/extension
                is_hinge=False,
                constraint_strength=1.0,         # No constraint (readout only)
            ),
        ),
    }
    
    config.root_position = np.array([0.0, 0.0, 0.0])
    config.validate()
    
    return config


def create_full_body_config() -> KinematicConfig:
    """
    Full-body configuration: ~12 sensors covering spine, both arms, both legs.
    
    Hierarchy:
        root (pelvis)
        ├── lower_back
        │   └── chest
        │       ├── shoulder_l
        │       │   └── upper_arm_l
        │       │       └── forearm_l
        │       └── shoulder_r
        │           └── upper_arm_r
        │               └── forearm_r
        └── hip_l
            └── upper_leg_l
                └── lower_leg_l
        └── hip_r
            └── upper_leg_r
                └── lower_leg_r
    
    Each segment can have an optional IMU sensor.
    """
    config = KinematicConfig()
    
    # Reasonable human proportions (meters)
    config.joints = {
        # Spine chain
        "root": JointConfig(
            name="root",
            parent=None,
            bone_length=0.0,
            has_sensor=True  # Pelvis/base sensor
        ),
        "lower_back": JointConfig(
            name="lower_back",
            parent="root",
            bone_length=0.20,
            has_sensor=False
        ),
        "chest": JointConfig(
            name="chest",
            parent="lower_back",
            bone_length=0.25,
            has_sensor=True  # Chest sensor
        ),
        
        # Left arm
        "shoulder_l": JointConfig(
            name="shoulder_l",
            parent="chest",
            bone_length=0.15,
            has_sensor=False
        ),
        "upper_arm_l": JointConfig(
            name="upper_arm_l",
            parent="shoulder_l",
            bone_length=0.30,
            has_sensor=True,  # Left upper arm sensor
            axis_config=JointAxisConfig(
                twist_axis=[1.0, 0.0, 0.0],
                flexion_axis=[0.0, 0.0, 1.0],
                is_hinge=False,
                constraint_strength=1.0,
            ),
        ),
        "forearm_l": JointConfig(
            name="forearm_l",
            parent="upper_arm_l",
            bone_length=0.25,
            has_sensor=True  # Left forearm sensor
        ),
        
        # Right arm
        "shoulder_r": JointConfig(
            name="shoulder_r",
            parent="chest",
            bone_length=0.15,
            has_sensor=False
        ),
        "upper_arm_r": JointConfig(
            name="upper_arm_r",
            parent="shoulder_r",
            bone_length=0.30,
            has_sensor=True,  # Right upper arm sensor
            axis_config=JointAxisConfig(
                twist_axis=[1.0, 0.0, 0.0],
                flexion_axis=[0.0, 0.0, 1.0],
                is_hinge=False,
                constraint_strength=1.0,
            ),
        ),
        "forearm_r": JointConfig(
            name="forearm_r",
            parent="upper_arm_r",
            bone_length=0.25,
            has_sensor=True  # Right forearm sensor
        ),
        
        # Left leg
        "hip_l": JointConfig(
            name="hip_l",
            parent="root",
            bone_length=0.10,
            has_sensor=False
        ),
        "upper_leg_l": JointConfig(
            name="upper_leg_l",
            parent="hip_l",
            bone_length=0.45,
            has_sensor=True  # Left thigh sensor
        ),
        "lower_leg_l": JointConfig(
            name="lower_leg_l",
            parent="upper_leg_l",
            bone_length=0.45,
            has_sensor=True  # Left shin sensor
        ),
        
        # Right leg
        "hip_r": JointConfig(
            name="hip_r",
            parent="root",
            bone_length=0.10,
            has_sensor=False
        ),
        "upper_leg_r": JointConfig(
            name="upper_leg_r",
            parent="hip_r",
            bone_length=0.45,
            has_sensor=True  # Right thigh sensor
        ),
        "lower_leg_r": JointConfig(
            name="lower_leg_r",
            parent="upper_leg_r",
            bone_length=0.45,
            has_sensor=True  # Right shin sensor
        ),
    }
    
    config.root_position = np.array([0.0, 0.0, 0.0])
    config.validate()
    
    return config


def create_leg_config() -> KinematicConfig:
    """
    3-sensor leg configuration: chest, upper_leg (thigh), lower_leg (shin).
    
    Hierarchy:
        root (hip)
        ├── chest
        └── left_hip
            └── upper_leg
                └── lower_leg
    
    Rest pose is STANDING UPRIGHT: legs straight down.
    Calibration pose: stand straight with legs together.
    Each segment should have 1 IMU sensor.
    """
    config = KinematicConfig()
    
    config.joints = {
        "root": JointConfig(
            name="root",
            parent=None,
            bone_length=0.0,
            has_sensor=False  # Fixed hip anchor
        ),
        "chest": JointConfig(
            name="chest",
            parent="root",
            bone_length=0.28,  # Hip to chest
            has_sensor=True,  # IMU_1 — chest sensor
            rest_direction=[0.0, 1.0, 0.0]  # Upward (torso)
        ),
        "left_hip": JointConfig(
            name="left_hip",
            parent="root",
            bone_length=0.10,  # Hip center to hip joint
            has_sensor=False,
            rest_direction=[-1.0, 0.0, 0.0]  # Lateral left
        ),
        "upper_leg": JointConfig(
            name="upper_leg",
            parent="left_hip",
            bone_length=0.45,  # Hip to knee
            has_sensor=True,  # IMU_2 — thigh sensor
            rest_direction=[0.0, -1.0, 0.0]  # Straight down (standing)
        ),
        "lower_leg": JointConfig(
            name="lower_leg",
            parent="upper_leg",
            bone_length=0.45,  # Knee to ankle
            has_sensor=True,  # IMU_3 — shin sensor
            rest_direction=[0.0, -1.0, 0.0],  # Straight down (standing)
            axis_config=JointAxisConfig(
                twist_axis=[0.0, -1.0, 0.0],   # Roll: bone axis (tibial rotation)
                flexion_axis=[1.0, 0.0, 0.0],   # Pitch: knee flexion/extension
                is_hinge=False,
                constraint_strength=1.0,         # No constraint (readout only)
            ),
        ),
    }
    
    config.root_position = np.array([0.0, 0.0, 0.0])
    config.validate()
    
    return config


# Singleton instances for convenience
ARM_CONFIG = create_arm_config()
LEG_CONFIG = create_leg_config()
FULL_BODY_CONFIG = create_full_body_config()
