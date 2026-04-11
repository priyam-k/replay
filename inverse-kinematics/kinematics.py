"""
Forward Kinematics Engine for Pose Reconstruction

Transforms IMU quaternions -> joint coordinates and relative joint angles.
Supports flexible sensor configurations: sparse input (missing sensors freeze in place),
config-based joint hierarchy, T-pose calibration, hierarchical rotation chain,
and SLERP quaternion smoothing.

IMU Orientation Convention:
    Each IMU outputs GLOBAL orientation quaternions (e.g. from a Madgwick filter).
    Calibration captures the T-pose orientation and computes an inverse offset so
    that the T-pose maps to the rest-pose identity.  At runtime the pipeline is:

    1.  q_calibrated  = q_cal_inv * q_raw          (pre-multiply: remove sensor mount offset)
    2.  q_relative    = q_parent_calibrated^-1 * q_calibrated   (extract rotation relative to parent)
    3.  q_global      = q_parent_global * q_relative            (chain through hierarchy)
    4.  position      = parent_pos + q_global.apply(bone_vector)
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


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


# ---------------------------------------------------------------------------
# Quaternion utilities
# ---------------------------------------------------------------------------

def slerp_quat(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    """
    Spherical linear interpolation between two quaternions.

    Args:
        q0: Start quaternion [x, y, z, w]
        q1: End quaternion [x, y, z, w]
        alpha: Interpolation factor (0 = q0, 1 = q1)

    Returns:
        Interpolated quaternion [x, y, z, w]
    """
    # Ensure shortest path (flip q1 if dot product is negative)
    dot = np.dot(q0, q1)
    if dot < 0:
        q1 = -q1
        dot = -dot

    # Clamp dot to prevent numerical issues with acos
    dot = min(dot, 1.0)

    if dot > 0.9995:
        # Quaternions are very close — use normalized lerp
        result = q0 + alpha * (q1 - q0)
        return result / np.linalg.norm(result)

    theta_0 = np.arccos(dot)
    theta = theta_0 * alpha
    sin_theta = np.sin(theta)
    sin_theta_0 = np.sin(theta_0)

    s0 = np.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0

    result = s0 * q0 + s1 * q1
    return result / np.linalg.norm(result)


def average_quaternions(quats: List[np.ndarray]) -> np.ndarray:
    """
    Average multiple quaternions using the eigenvalue method.

    Finds the quaternion that minimizes the sum of squared geodesic distances
    to all input quaternions.  This is the eigenvector of the largest eigenvalue
    of Q^T Q, where Q is the N×4 matrix of input quaternions.

    Args:
        quats: List of quaternion arrays [x, y, z, w]

    Returns:
        Averaged quaternion [x, y, z, w]
    """
    if len(quats) == 0:
        return np.array([0.0, 0.0, 0.0, 1.0])
    if len(quats) == 1:
        return quats[0].copy()

    Q = np.array(quats)  # N×4
    M = Q.T @ Q          # 4×4
    eigenvalues, eigenvectors = np.linalg.eigh(M)
    # Largest eigenvalue is last (eigh returns ascending order)
    avg = eigenvectors[:, -1]
    # Ensure w > 0 for canonical form
    if avg[3] < 0:
        avg = -avg
    return avg


class ForwardKinematics:
    """
    Forward kinematics engine for multi-segment pose estimation.
    
    Computes global joint positions and relative joint angles from quaternion inputs.
    Supports:
    - Sparse sensor input (missing sensors freeze in place)
    - T-pose calibration (q_cal_inv × q_raw — pre-multiply offset removal)
    - Hierarchical rotation chain (global sensor quats → relative → chained)
    - SLERP quaternion smoothing to reduce jitter
    - Angle computation for multi-segment joints
    """
    
    def __init__(self, config: KinematicConfig, smooth_alpha: float = 0.3):
        """
        Initialize FK engine.
        
        Args:
            config: KinematicConfig defining joint hierarchy and sensor placements
            smooth_alpha: SLERP interpolation factor for smoothing (0 = max smooth, 1 = no smooth)
        """
        config.validate()
        self.config = config
        self.smooth_alpha = smooth_alpha
        self.calibration_quats: Optional[Dict[str, Rotation]] = None
        
        # Cache: joint_name → last known calibrated rotation (for smoothing + missing sensors)
        self._last_calibrated: Dict[str, Rotation] = {}
        # Cache: joint_name → last known global rotation (for position computation)
        self._last_global: Dict[str, Rotation] = {}
        # Cache: joint_name → last known position
        self._last_positions: Dict[str, np.ndarray] = {}
        # Legacy alias used by server.py
        self._last_rotations: Dict[str, Rotation] = {}
        
    def set_calibration(self, initial_quaternions: Dict[str, np.ndarray]) -> None:
        """
        Set T-pose calibration baseline.
        
        Stores the INVERSE of each sensor's T-pose orientation.  At runtime,
        pre-multiplying by this inverse removes the sensor mount offset so that
        the T-pose maps to identity (rest pose).
        
        Args:
            initial_quaternions: Dict mapping joint names to quaternion arrays [x, y, z, w]
        """
        self.calibration_quats = {}
        for joint_name, quat in initial_quaternions.items():
            if joint_name in self.config.joints:
                # Store the INVERSE so we can pre-multiply at runtime:
                # q_calibrated = q_cal_inv * q_raw
                self.calibration_quats[joint_name] = Rotation.from_quat(quat).inv()
        # Clear smoothing caches so the first post-calibration frame starts clean
        self._last_calibrated.clear()
        self._last_global.clear()
    
    def _apply_calibration(self, joint_name: str, raw_rotation: Rotation) -> Rotation:
        """Apply calibration offset: q_calibrated = q_cal_inv * q_raw."""
        if self.calibration_quats and joint_name in self.calibration_quats:
            return self.calibration_quats[joint_name] * raw_rotation
        return raw_rotation

    def _smooth(self, joint_name: str, q_new: Rotation) -> Rotation:
        """Apply SLERP smoothing between last calibrated rotation and new one."""
        if joint_name in self._last_calibrated and self.smooth_alpha < 1.0:
            q_old = self._last_calibrated[joint_name]
            blended = slerp_quat(
                q_old.as_quat(), q_new.as_quat(), self.smooth_alpha
            )
            return Rotation.from_quat(blended)
        return q_new
    
    def compute(
        self, 
        sensor_quaternions: Dict[str, np.ndarray],
        use_last_if_missing: bool = True
    ) -> Dict[str, np.ndarray]:
        """
        Compute global joint positions from sensor quaternions.
        
        Pipeline per joint with a sensor:
            1.  q_calibrated = q_cal_inv * q_raw
            2.  q_calibrated = slerp(q_prev, q_calibrated, alpha)
            3.  q_relative   = q_parent_calibrated^-1 * q_calibrated
            4.  q_global     = q_parent_global * q_relative
            5.  position     = parent_pos + q_global.apply(bone_vector)

        For joints WITHOUT a sensor (e.g. shoulder), their global rotation is
        inherited from the nearest sensor-equipped ancestor.
        
        Args:
            sensor_quaternions: Dict mapping joint names to quaternion arrays [x, y, z, w]
            use_last_if_missing: If True, use last known rotation for missing sensors; 
                                 if False, use identity rotation
        
        Returns:
            Dict mapping joint names to [x, y, z] positions in world space (meters)
        """
        positions: Dict[str, np.ndarray] = {}
        global_rotations: Dict[str, Rotation] = {}
        calibrated_rotations: Dict[str, Rotation] = {}
        
        # --- Root joint ---
        positions["root"] = self.config.root_position.copy()
        if "root" in sensor_quaternions:
            raw = Rotation.from_quat(sensor_quaternions["root"])
            cal = self._apply_calibration("root", raw)
            cal = self._smooth("root", cal)
            calibrated_rotations["root"] = cal
            global_rotations["root"] = cal
        elif use_last_if_missing and "root" in self._last_calibrated:
            calibrated_rotations["root"] = self._last_calibrated["root"]
            global_rotations["root"] = self._last_global.get("root", Rotation.identity())
        else:
            calibrated_rotations["root"] = Rotation.identity()
            global_rotations["root"] = Rotation.identity()
        
        # --- Traverse hierarchy (parent before child) ---
        processed = {"root"}
        while len(processed) < len(self.config.joints):
            progress = False
            for joint_name, joint_cfg in self.config.joints.items():
                if joint_name in processed or joint_name == "root":
                    continue
                
                parent_name = joint_cfg.parent
                if parent_name not in processed:
                    continue  # Parent not processed yet
                
                # ---- Get calibrated rotation for this joint ----
                if joint_name in sensor_quaternions:
                    raw = Rotation.from_quat(sensor_quaternions[joint_name])
                    cal = self._apply_calibration(joint_name, raw)
                    cal = self._smooth(joint_name, cal)
                    calibrated_rotations[joint_name] = cal
                elif use_last_if_missing and joint_name in self._last_calibrated:
                    calibrated_rotations[joint_name] = self._last_calibrated[joint_name]
                else:
                    calibrated_rotations[joint_name] = Rotation.identity()
                
                # ---- Compute relative rotation (to nearest sensor ancestor) ----
                child_cal = calibrated_rotations[joint_name]
                
                if joint_cfg.has_sensor:
                    # Walk up to find nearest sensor-equipped ancestor
                    # This is the joint whose calibrated rotation we compare against
                    ancestor_cal = Rotation.identity()
                    ancestor = parent_name
                    while ancestor is not None:
                        ancestor_cfg = self.config.joints.get(ancestor)
                        if ancestor_cfg and ancestor_cfg.has_sensor and ancestor in calibrated_rotations:
                            ancestor_cal = calibrated_rotations[ancestor]
                            break
                        ancestor = ancestor_cfg.parent if ancestor_cfg else None
                    
                    # q_relative = q_ancestor_calibrated^-1 * q_child_calibrated
                    q_relative = ancestor_cal.inv() * child_cal
                else:
                    # No sensor on this joint (e.g. shoulder): identity relative rotation
                    # It inherits its parent's global rotation
                    q_relative = Rotation.identity()
                
                # ---- Chain global rotation ----
                parent_global = global_rotations.get(parent_name, Rotation.identity())
                q_global = parent_global * q_relative
                global_rotations[joint_name] = q_global
                
                # ---- Compute position ----
                parent_pos = positions[parent_name]
                rest_dir = np.array(joint_cfg.rest_direction) if joint_cfg.rest_direction else np.array([1.0, 0.0, 0.0])
                bone_vector = rest_dir * joint_cfg.bone_length
                rotated_bone = q_global.apply(bone_vector)
                positions[joint_name] = parent_pos + rotated_bone
                
                processed.add(joint_name)
                progress = True
            
            if not progress:
                # Safety: break if no progress (shouldn't happen with valid config)
                break
        
        # ---- Update caches ----
        self._last_calibrated = calibrated_rotations.copy()
        self._last_global = global_rotations.copy()
        self._last_positions = positions.copy()
        self._last_rotations = global_rotations.copy()  # Legacy alias
        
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
        
        Uses CALIBRATED rotations (after offset removal) so that angles are measured
        from the T-pose baseline.
        
        Args:
            sensor_quaternions: Dict mapping joint names to quaternion arrays [x, y, z, w]
            use_last_if_missing: If True, use last known rotation for missing sensors
        
        Returns:
            Dict mapping joint names to relative angles in degrees
        """
        angles: Dict[str, float] = {}
        
        # Build calibrated rotation cache
        calibrated: Dict[str, Rotation] = {}
        for joint_name, joint_cfg in self.config.joints.items():
            if joint_name in sensor_quaternions:
                raw = Rotation.from_quat(sensor_quaternions[joint_name])
                calibrated[joint_name] = self._apply_calibration(joint_name, raw)
            elif use_last_if_missing and joint_name in self._last_calibrated:
                calibrated[joint_name] = self._last_calibrated[joint_name]
            else:
                calibrated[joint_name] = Rotation.identity()
        
        # For each joint with a sensor, compute angle relative to parent (if parent has sensor)
        for joint_name, joint_cfg in self.config.joints.items():
            if joint_name == "root":
                continue
            
            parent_name = joint_cfg.parent
            if parent_name is None:
                continue
            
            # Only compute angle if both this joint and parent have calibrated data
            if joint_name not in calibrated or parent_name not in calibrated:
                continue
            
            # Relative rotation: R_rel = R_parent^-1 × R_child
            rot_parent = calibrated[parent_name]
            rot_child = calibrated[joint_name]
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
