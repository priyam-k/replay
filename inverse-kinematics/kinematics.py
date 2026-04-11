"""
Forward Kinematics Engine for Pose Reconstruction

Transforms IMU quaternions -> joint coordinates and relative joint angles.
Supports flexible sensor configurations: sparse input (missing sensors freeze in place),
config-based joint hierarchy, and T-pose calibration.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import numpy as np
from scipy.spatial.transform import Rotation


@dataclass
class JointConfig:
    """Configuration for a single joint in the kinematic chain."""
    name: str
    parent: Optional[str] = None  # None for root joint
    bone_length: float = 0.0  # Distance from parent to this joint (meters)
    has_sensor: bool = False  # Whether this joint has an IMU sensor
    rest_direction: Optional[List[float]] = None  # Unit direction of bone at identity rotation (default: [1,0,0])


@dataclass
class KinematicConfig:
    """Configuration for the entire kinematic hierarchy."""
    joints: Dict[str, JointConfig] = field(default_factory=dict)
    root_position: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))
    
    def validate(self) -> None:
        """Validate hierarchy: no cycles, all parents exist, root exists."""
        if "root" not in self.joints:
            raise ValueError("Must have a 'root' joint")
        
        # Check for cycles: traverse each joint's parent chain
        for joint_name in self.joints:
            visited = set()
            current = joint_name
            
            while current is not None:
                if current in visited:
                    raise ValueError(f"Cycle detected in kinematic hierarchy at {current}")
                visited.add(current)
                
                if current == "root":
                    break
                
                joint_cfg = self.joints.get(current)
                if joint_cfg is None:
                    raise ValueError(f"Joint {current} not found in hierarchy")
                
                parent = joint_cfg.parent
                if parent is not None and parent not in self.joints:
                    raise ValueError(f"Parent joint {parent} of {current} not found in hierarchy")
                
                current = parent
    
    def get_joint_children(self, parent_name: str) -> List[str]:
        """Get all direct children of a joint."""
        return [j for j, config in self.joints.items() if config.parent == parent_name]
    
    def get_sensor_joints(self) -> Dict[str, str]:
        """Returns {sensor_id: joint_name} for all joints with sensors."""
        return {name: config.name for name, config in self.joints.items() if config.has_sensor}


class ForwardKinematics:
    """
    Forward kinematics engine for multi-segment pose estimation.
    
    Computes global joint positions and relative joint angles from quaternion inputs.
    Supports:
    - Sparse sensor input (missing sensors freeze in place)
    - T-pose calibration (Q_live × Q_initial^-1)
    - Config-based hierarchy (flexible joint structure)
    - Angle computation for multi-segment joints
    """
    
    def __init__(self, config: KinematicConfig):
        """
        Initialize FK engine.
        
        Args:
            config: KinematicConfig defining joint hierarchy and sensor placements
        """
        config.validate()
        self.config = config
        self.calibration_quats: Optional[Dict[str, Rotation]] = None
        
        # Cache: joint_name -> (accumulated_position, accumulated_rotation)
        self._last_positions: Dict[str, np.ndarray] = {}
        self._last_rotations: Dict[str, Rotation] = {}
        
    def set_calibration(self, initial_quaternions: Dict[str, np.ndarray]) -> None:
        """
        Set T-pose calibration baseline.
        
        Args:
            initial_quaternions: Dict mapping joint names to quaternion arrays [x, y, z, w]
        """
        self.calibration_quats = {}
        for joint_name, quat in initial_quaternions.items():
            if joint_name in self.config.joints:
                self.calibration_quats[joint_name] = Rotation.from_quat(quat)
    
    def compute(
        self, 
        sensor_quaternions: Dict[str, np.ndarray],
        use_last_if_missing: bool = True
    ) -> Dict[str, np.ndarray]:
        """
        Compute global joint positions from sensor quaternions.
        
        Args:
            sensor_quaternions: Dict mapping joint names to quaternion arrays [x, y, z, w]
            use_last_if_missing: If True, use last known rotation for missing sensors; 
                                if False, use identity rotation
        
        Returns:
            Dict mapping joint names to [x, y, z] positions in world space (meters)
        """
        positions = {}
        rotations = {}
        
        # Initialize root joint — apply sensor rotation if available
        positions["root"] = self.config.root_position.copy()
        if "root" in sensor_quaternions:
            root_rot = Rotation.from_quat(sensor_quaternions["root"])
            if self.calibration_quats and "root" in self.calibration_quats:
                root_rot = root_rot * self.calibration_quats["root"].inv()
            rotations["root"] = root_rot
        elif use_last_if_missing and "root" in self._last_rotations:
            rotations["root"] = self._last_rotations["root"]
        else:
            rotations["root"] = Rotation.identity()
        
        # Traverse hierarchy: process all joints in order (parent before child)
        processed = {"root"}
        while len(processed) < len(self.config.joints):
            for joint_name, joint_cfg in self.config.joints.items():
                if joint_name in processed or joint_name == "root":
                    continue
                
                parent_name = joint_cfg.parent
                if parent_name not in processed:
                    continue  # Parent not processed yet
                
                # Get the rotation for this joint
                if joint_name in sensor_quaternions:
                    # Sensor data provided
                    quat = sensor_quaternions[joint_name]
                    rotation = Rotation.from_quat(quat)
                    
                    # Apply calibration offset if available
                    if self.calibration_quats and joint_name in self.calibration_quats:
                        initial = self.calibration_quats[joint_name]
                        rotation = rotation * initial.inv()
                else:
                    # No sensor data: use last known or identity
                    if use_last_if_missing and joint_name in self._last_rotations:
                        rotation = self._last_rotations[joint_name]
                    else:
                        rotation = Rotation.identity()
                
                rotations[joint_name] = rotation
                
                # Calculate global rotation (parent's rotation × this joint's local rotation)
                parent_rotation = rotations[parent_name]
                global_rotation = parent_rotation * rotation
                
                # Calculate global position: parent_pos + rotated_bone_vector
                parent_pos = positions[parent_name]
                rest_dir = np.array(joint_cfg.rest_direction) if joint_cfg.rest_direction else np.array([1.0, 0.0, 0.0])
                bone_vector = rest_dir * joint_cfg.bone_length
                rotated_bone = global_rotation.apply(bone_vector)
                positions[joint_name] = parent_pos + rotated_bone
                
                processed.add(joint_name)
        
        # Cache for missing sensors in next frame
        self._last_positions = positions.copy()
        self._last_rotations = rotations.copy()
        
        return positions
    
    def compute_angles(
        self,
        sensor_quaternions: Dict[str, np.ndarray],
        use_last_if_missing: bool = True
    ) -> Dict[str, float]:
        """
        Compute relative joint angles (degrees) for multi-segment joints.
        
        For each joint that has a sensor, compute its angle relative to its parent 
        (if parent also has a sensor). This represents the relative bend/rotation 
        at that joint.
        
        Args:
            sensor_quaternions: Dict mapping joint names to quaternion arrays [x, y, z, w]
            use_last_if_missing: If True, use last known rotation for missing sensors
        
        Returns:
            Dict mapping joint names to relative angles in degrees
        """
        angles = {}
        
        # Build local rotation cache (uncalibrated, just local rotations)
        local_rotations = {}
        for joint_name, joint_cfg in self.config.joints.items():
            if joint_name in sensor_quaternions:
                quat = sensor_quaternions[joint_name]
                local_rotations[joint_name] = Rotation.from_quat(quat)
            elif use_last_if_missing and joint_name in self._last_rotations:
                local_rotations[joint_name] = self._last_rotations[joint_name]
            else:
                local_rotations[joint_name] = Rotation.identity()
        
        # For each joint with a sensor, compute angle relative to parent (if parent has sensor)
        for joint_name, joint_cfg in self.config.joints.items():
            if joint_name == "root":
                continue
            
            parent_name = joint_cfg.parent
            if parent_name is None:
                continue
            
            # Only compute angle if both this joint and parent have sensors
            if joint_name not in local_rotations or parent_name not in local_rotations:
                continue
            
            # Relative rotation: R_rel = R_parent^-1 × R_child
            rot_parent = local_rotations[parent_name]
            rot_child = local_rotations[joint_name]
            rel_rotation = rot_parent.inv() * rot_child
            
            # Angle magnitude: norm of rotation vector (radians) -> degrees
            angle_rad = np.linalg.norm(rel_rotation.as_rotvec())
            angle_deg = np.degrees(angle_rad)
            
            angles[joint_name] = angle_deg
        
        return angles
    
    def compute_frame(
        self,
        sensor_quaternions: Dict[str, np.ndarray],
        use_last_if_missing: bool = True
    ) -> Dict:
        """
        Compute complete frame: both coordinates and angles.
        
        Returns:
            {
                "coordinates": {joint_name: [x, y, z], ...},
                "angles": {joint_name: degrees, ...}
            }
        """
        coordinates = self.compute(sensor_quaternions, use_last_if_missing)
        angles = self.compute_angles(sensor_quaternions, use_last_if_missing)
        
        # Convert coordinates to lists (JSON-serializable)
        coords_list = {name: pos.tolist() for name, pos in coordinates.items()}
        
        return {
            "coordinates": coords_list,
            "angles": angles
        }
