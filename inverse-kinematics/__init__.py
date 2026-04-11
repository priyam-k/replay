"""
Forward Kinematics Engine for 3D Pose Reconstruction from IMU Quaternions.

Main classes:
- ForwardKinematics: Core FK computation engine
- KinematicConfig: Joint hierarchy configuration

Preset configs:
- ARM_CONFIG: 3-sensor arm (chest, upper_arm, forearm)
- FULL_BODY_CONFIG: Full-body (~12 sensors)

Usage:
    from inverse_kinematics import ForwardKinematics, ARM_CONFIG
    
    fk = ForwardKinematics(ARM_CONFIG)
    
    # Set T-pose calibration
    fk.set_calibration({
        "root": [0, 0, 0, 1],
        "upper_arm": [0, 0, 0, 1],
        "forearm": [0, 0, 0, 1],
    })
    
    # Compute frame from live sensor quaternions
    frame = fk.compute_frame({
        "root": [0, 0, 0, 1],
        "upper_arm": [0.707, 0, 0, 0.707],  # 90° rotation
        "forearm": [0, 0, 0, 1],
    })
    
    print(frame)
    # Output:
    # {
    #   "coordinates": {
    #     "root": [0, 0, 0],
    #     "shoulder": [0.15, 0, 0],
    #     ...
    #   },
    #   "angles": {
    #     "shoulder": 45.2,
    #     ...
    #   }
    # }
"""

from kinematics import ForwardKinematics, KinematicConfig, JointConfig
from configs import ARM_CONFIG, FULL_BODY_CONFIG, create_arm_config, create_full_body_config

__all__ = [
    "ForwardKinematics",
    "KinematicConfig",
    "JointConfig",
    "ARM_CONFIG",
    "FULL_BODY_CONFIG",
    "create_arm_config",
    "create_full_body_config",
]
