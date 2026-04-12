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
class JointAxisConfig:
    """
    Per-joint axis semantics for swing-twist decomposition and hinge constraints.

    twist_axis: The bone's longitudinal axis in rest pose (rotation around this
                axis = pronation/supination or internal/external rotation).
                Should match the joint's rest_direction.
    flexion_axis: The hinge axis for constrained joints (e.g. elbow flexion).
    is_hinge: If True, apply hinge constraint to limit swing to 1 DOF.
    constraint_strength: 0.0 = hard hinge, 1.0 = no constraint (soft blend).
    """
    twist_axis: List[float] = field(default_factory=lambda: [1.0, 0.0, 0.0])
    flexion_axis: List[float] = field(default_factory=lambda: [0.0, 0.0, 1.0])
    is_hinge: bool = False
    constraint_strength: float = 0.0

    def to_dict(self) -> dict:
        return {
            "twist_axis": self.twist_axis,
            "flexion_axis": self.flexion_axis,
            "is_hinge": self.is_hinge,
            "constraint_strength": self.constraint_strength,
        }

    @classmethod
    def from_dict(cls, d: dict) -> "JointAxisConfig":
        return cls(**d)


@dataclass
class JointConfig:
    """Configuration for a single joint in the kinematic chain."""
    name: str
    parent: Optional[str] = None  # None for root joint
    bone_length: float = 0.0  # Distance from parent to this joint (meters)
    has_sensor: bool = False  # Whether this joint has an IMU sensor
    rest_direction: Optional[List[float]] = None  # Unit direction of bone at identity rotation (default: [1,0,0])
    axis_config: Optional[JointAxisConfig] = None  # Swing-twist / hinge config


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


def swing_twist_decompose(
    q: Rotation, twist_axis: np.ndarray
) -> Tuple[Rotation, Rotation]:
    """
    Decompose a rotation into swing and twist components.

    Swing changes the bone's pointing direction (flexion/extension).
    Twist rotates around the bone's own longitudinal axis (pronation/supination).

    The decomposition satisfies: q = q_swing * q_twist

    Args:
        q: The rotation to decompose.
        twist_axis: Unit vector defining the bone's longitudinal axis
                    (e.g. [1,0,0] if the bone points along +X in rest pose).

    Returns:
        (q_swing, q_twist) as Rotation objects.
    """
    twist_axis = twist_axis / np.linalg.norm(twist_axis)
    quat = q.as_quat()  # [x, y, z, w]
    vec = quat[:3]
    w = quat[3]

    # Project the vector part onto the twist axis
    projection = np.dot(vec, twist_axis) * twist_axis

    # Build the twist quaternion [proj_x, proj_y, proj_z, w] and normalize
    twist_raw = np.array([projection[0], projection[1], projection[2], w])
    norm = np.linalg.norm(twist_raw)

    if norm < 1e-10:
        # No twist component — rotation is pure swing
        q_twist = Rotation.identity()
    else:
        twist_raw /= norm
        q_twist = Rotation.from_quat(twist_raw)

    # Swing is the remainder: q_swing = q * q_twist^-1
    q_swing = q * q_twist.inv()

    return q_swing, q_twist


def extract_swing_twist_angles(
    q_swing: Rotation,
    q_twist: Rotation,
    twist_axis: np.ndarray,
) -> Dict[str, float]:
    """
    Extract scalar angles (degrees) from swing and twist quaternion components.

    Args:
        q_swing: Swing component from swing_twist_decompose().
        q_twist: Twist component from swing_twist_decompose().
        twist_axis: Unit vector defining the twist/bone axis.

    Returns:
        {"swing_deg": unsigned flexion angle, "twist_deg": signed twist angle}
    """
    twist_axis = twist_axis / np.linalg.norm(twist_axis)

    # Swing angle: magnitude of the rotation (always >= 0)
    swing_rotvec = q_swing.as_rotvec()
    swing_deg = float(np.degrees(np.linalg.norm(swing_rotvec)))

    # Twist angle: signed rotation around the twist axis
    twist_rotvec = q_twist.as_rotvec()
    twist_rad = np.dot(twist_rotvec, twist_axis)
    twist_deg = float(np.degrees(twist_rad))

    return {"swing_deg": swing_deg, "twist_deg": twist_deg}


def apply_hinge_constraint(
    q_rel: Rotation,
    twist_axis: np.ndarray,
    hinge_axis: np.ndarray,
    constraint_strength: float = 0.0,
) -> Rotation:
    """
    Constrain a relative rotation to act as a hinge joint.

    Decomposes into swing + twist, then projects the swing onto the hinge
    (flexion) axis. Twist (pronation/supination) is preserved.

    Args:
        q_rel: Relative rotation between parent and child joint.
        twist_axis: Unit vector along the bone's longitudinal axis.
        hinge_axis: Unit vector of the hinge's rotation axis (flexion axis).
        constraint_strength: 0.0 = hard hinge (remove all off-axis swing),
                             1.0 = no constraint (pass through unchanged).

    Returns:
        Constrained rotation.
    """
    if constraint_strength >= 1.0:
        return q_rel

    twist_axis = twist_axis / np.linalg.norm(twist_axis)
    hinge_axis = hinge_axis / np.linalg.norm(hinge_axis)

    q_swing, q_twist = swing_twist_decompose(q_rel, twist_axis)

    swing_rotvec = q_swing.as_rotvec()
    swing_norm = np.linalg.norm(swing_rotvec)

    if swing_norm < 1e-10:
        return q_rel  # No swing to constrain

    # Project swing rotation vector onto the hinge axis
    on_axis = np.dot(swing_rotvec, hinge_axis) * hinge_axis

    if constraint_strength > 0.0:
        # Soft constraint: blend between projected and original
        off_axis = swing_rotvec - on_axis
        constrained_rotvec = on_axis + off_axis * constraint_strength
    else:
        constrained_rotvec = on_axis

    q_swing_constrained = Rotation.from_rotvec(constrained_rotvec)

    return q_swing_constrained * q_twist


class AngleLowPassFilter:
    """Simple exponential moving average for scalar angle outputs."""

    def __init__(self, alpha: float = 0.3):
        self._alpha = alpha
        self._state: Dict[str, float] = {}

    def filter(self, name: str, value: float) -> float:
        if name in self._state:
            self._state[name] = self._state[name] + self._alpha * (value - self._state[name])
        else:
            self._state[name] = value
        return self._state[name]

    def reset(self):
        self._state.clear()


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

        # Axis configs for swing-twist decomposition / hinge constraints
        self._joint_axis_configs: Dict[str, JointAxisConfig] = {}
        for name, jcfg in config.joints.items():
            if jcfg.axis_config:
                self._joint_axis_configs[name] = jcfg.axis_config

        # Low-pass filter for decomposed angle output
        self._angle_filter = AngleLowPassFilter(alpha=smooth_alpha)
        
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
        self._last_positions.clear()
        self._angle_filter.reset()
    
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

    def _find_nearest_sensor_ancestor(
        self,
        joint_name: str,
        calibrated_rotations: Dict[str, Rotation],
    ) -> Rotation:
        """Return the calibrated rotation of the nearest sensor-equipped ancestor."""
        ancestor = self.config.joints[joint_name].parent
        while ancestor is not None:
            ancestor_cfg = self.config.joints.get(ancestor)
            if ancestor_cfg and ancestor_cfg.has_sensor and ancestor in calibrated_rotations:
                return calibrated_rotations[ancestor]
            ancestor = ancestor_cfg.parent if ancestor_cfg else None
        return Rotation.identity()

    def _direction_rotation(
        self,
        joint_name: str,
        parent_direction: Rotation,
        q_relative: Rotation,
    ) -> Rotation:
        """Rotation used for bone placement, with optional twist stripped out."""
        axis_cfg = self._joint_axis_configs.get(joint_name)
        if axis_cfg:
            twist_axis = np.array(axis_cfg.twist_axis, dtype=float)
            if np.linalg.norm(twist_axis) > 1e-8:
                q_swing, _ = swing_twist_decompose(q_relative, twist_axis)
                return parent_direction * q_swing
        return parent_direction * q_relative

    def set_joint_axis_config(self, joint_name: str, config: JointAxisConfig) -> None:
        """Set or update axis semantics for a joint at runtime."""
        if joint_name in self.config.joints:
            self._joint_axis_configs[joint_name] = config
            self.config.joints[joint_name].axis_config = config

    def get_joint_axis_configs(self) -> Dict[str, JointAxisConfig]:
        """Return current axis configs for all configured joints."""
        return self._joint_axis_configs.copy()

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
        direction_rotations: Dict[str, Rotation] = {}
        
        # --- Root joint ---
        positions["root"] = self.config.root_position.copy()
        if "root" in sensor_quaternions:
            raw = Rotation.from_quat(sensor_quaternions["root"])
            cal = self._apply_calibration("root", raw)
            cal = self._smooth("root", cal)
            calibrated_rotations["root"] = cal
            global_rotations["root"] = cal
            direction_rotations["root"] = cal
        elif use_last_if_missing and "root" in self._last_calibrated:
            calibrated_rotations["root"] = self._last_calibrated["root"]
            global_rotations["root"] = self._last_global.get("root", Rotation.identity())
            direction_rotations["root"] = global_rotations["root"]
        else:
            calibrated_rotations["root"] = Rotation.identity()
            global_rotations["root"] = Rotation.identity()
            direction_rotations["root"] = Rotation.identity()
        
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
                    # Compare against the nearest sensor-equipped ancestor so
                    # intermediate anatomical joints without sensors (for
                    # example the shoulder) do not break the relative frame.
                    ancestor_cal = self._find_nearest_sensor_ancestor(
                        joint_name, calibrated_rotations
                    )

                    # q_relative = q_ancestor_calibrated^-1 * q_child_calibrated
                    q_relative = ancestor_cal.inv() * child_cal

                    # Apply hinge constraint if configured
                    axis_cfg = self._joint_axis_configs.get(joint_name)
                    if axis_cfg and axis_cfg.is_hinge:
                        q_relative = apply_hinge_constraint(
                            q_relative,
                            twist_axis=np.array(axis_cfg.twist_axis),
                            hinge_axis=np.array(axis_cfg.flexion_axis),
                            constraint_strength=axis_cfg.constraint_strength,
                        )
                else:
                    # No sensor on this joint (e.g. shoulder): identity relative rotation
                    # It inherits its parent's global rotation
                    q_relative = Rotation.identity()

                # ---- Chain global rotation ----
                parent_global = global_rotations.get(parent_name, Rotation.identity())
                q_global = parent_global * q_relative
                global_rotations[joint_name] = q_global
                parent_direction = direction_rotations.get(parent_name, Rotation.identity())
                direction_rotations[joint_name] = self._direction_rotation(
                    joint_name, parent_direction, q_relative
                )
                
                # ---- Compute position ----
                parent_pos = positions[parent_name]
                rest_dir = np.array(joint_cfg.rest_direction) if joint_cfg.rest_direction else np.array([1.0, 0.0, 0.0])
                bone_vector = rest_dir * joint_cfg.bone_length
                rotated_bone = direction_rotations[joint_name].apply(bone_vector)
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
        
        # For each joint with a sensor, compute angle relative to the nearest
        # sensor ancestor so non-sensor anatomical joints do not distort the
        # reported value.
        for joint_name, joint_cfg in self.config.joints.items():
            if joint_name == "root" or not joint_cfg.has_sensor:
                continue

            if joint_name not in calibrated:
                continue

            ancestor_cal = self._find_nearest_sensor_ancestor(joint_name, calibrated)

            # Relative rotation: R_rel = R_parent^-1 × R_child
            rot_child = calibrated[joint_name]
            rel_rotation = ancestor_cal.inv() * rot_child
            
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
        Compute complete frame: coordinates, scalar angles, and decomposed angles.

        Returns:
            {
                "coordinates": {joint_name: [x, y, z], ...},
                "angles": {joint_name: degrees, ...},
                "decomposed_angles": {
                    joint_name: {"swing_deg": float, "twist_deg": float}, ...
                }
            }
        """
        coordinates = self.compute(sensor_quaternions, use_last_if_missing)
        angles = self.compute_angles(sensor_quaternions, use_last_if_missing)

        # Compute swing-twist decomposed angles for joints with axis config
        decomposed: Dict[str, Dict[str, float]] = {}
        for joint_name, axis_cfg in self._joint_axis_configs.items():
            joint_cfg = self.config.joints.get(joint_name)
            if not joint_cfg or joint_name == "root":
                continue

            ancestor_cal = self._find_nearest_sensor_ancestor(
                joint_name, self._last_calibrated
            )
            child_cal = self._last_calibrated.get(joint_name, Rotation.identity())
            q_rel = ancestor_cal.inv() * child_cal

            twist_axis = np.array(axis_cfg.twist_axis)
            q_swing, q_twist = swing_twist_decompose(q_rel, twist_axis)
            raw_angles = extract_swing_twist_angles(q_swing, q_twist, twist_axis)

            # Apply low-pass filter to the output angles
            decomposed[joint_name] = {
                "swing_deg": round(self._angle_filter.filter(
                    f"{joint_name}_swing", raw_angles["swing_deg"]
                ), 1),
                "twist_deg": round(self._angle_filter.filter(
                    f"{joint_name}_twist", raw_angles["twist_deg"]
                ), 1),
            }

        # Convert coordinates to lists (JSON-serializable)
        coords_list = {name: pos.tolist() for name, pos in coordinates.items()}

        return {
            "coordinates": coords_list,
            "angles": angles,
            "decomposed_angles": decomposed,
        }


@dataclass
class IKAxesConfig:
    """
    Maps semantic rotation axes to physical axes for forearm IMU decomposition.

    In T-pose the forearm bone lies along `roll_axis` (default +X).

        roll  = wrist rotation (pronation / supination) — around the bone
        pitch = forearm up / down
        yaw   = forearm side to side

    Euler decomposition order is INTRINSIC: pitch → yaw → roll.
    Because roll is the LAST intrinsic rotation it is always around the
    bone's OWN axis, so it never changes the wrist position.

    When the wrist rolls 90°, pitch and yaw physically swap roles —
    intrinsic Euler handles this automatically.  To reverse which
    physical direction is "up/down" vs "side to side", swap
    pitch_axis and yaw_axis.

    rest_direction: unit vector the bone points along in T-pose.
    Must lie on the roll axis.
    """
    roll_axis: str = "x"
    pitch_axis: str = "y"
    yaw_axis: str = "z"
    rest_direction: List[float] = field(default_factory=lambda: [1.0, 0.0, 0.0])

    @property
    def euler_sequence(self) -> str:
        """Intrinsic Euler sequence: pitch, yaw, roll (uppercase = intrinsic)."""
        return (self.pitch_axis + self.yaw_axis + self.roll_axis).upper()

    def reversed(self) -> "IKAxesConfig":
        """Return a copy with pitch and yaw swapped."""
        return IKAxesConfig(
            roll_axis=self.roll_axis,
            pitch_axis=self.yaw_axis,
            yaw_axis=self.pitch_axis,
            rest_direction=self.rest_direction.copy(),
        )


# Preset axes configs
IK_AXES_DEFAULT = IKAxesConfig()                                  # roll=X, pitch=Y, yaw=Z
IK_AXES_REVERSED = IKAxesConfig().reversed()                      # roll=X, pitch=Z, yaw=Y


class InverseKinematics:
    """
    Inverse kinematics for a 2-link arm with forearm roll.

    The arm is modelled as:
        shoulder_pos  ──(upper_arm_len)──  elbow  ──(forearm_len)──  wrist

    Degrees of freedom decomposed from the forearm IMU:
        - Roll  (around the bone axis)  → wrist rotation, doesn't move the wrist
        - Pitch (up / down)             → determines wrist position
        - Yaw   (side to side)          → determines wrist position

    Euler order is intrinsic pitch → yaw → roll, so when the wrist rolls
    the pitch/yaw axes rotate with the forearm (they swap roles at 90° roll).

    The axes mapping is configured via IKAxesConfig and can be reversed.
    """

    def __init__(
        self,
        upper_arm_length: float,
        forearm_length: float,
        axes: Optional[IKAxesConfig] = None,
    ):
        self.L1 = upper_arm_length
        self.L2 = forearm_length
        self.axes = axes or IKAxesConfig()

    def solve(
        self,
        shoulder_pos: np.ndarray,
        target_pos: np.ndarray,
        forearm_roll_deg: float = 0.0,
        elbow_up: bool = True,
    ) -> Optional[Dict]:
        """
        Geometric IK: place the wrist at *target_pos* with the given roll.

        Returns dict with:
            elbow_pos, wrist_pos, shoulder_rot, elbow_angle_deg,
            forearm_roll_deg, forearm_rot
        Or None if unreachable.
        """
        d_vec = target_pos - shoulder_pos
        d = np.linalg.norm(d_vec)

        if d > self.L1 + self.L2 or d < abs(self.L1 - self.L2):
            return None

        # --- Law of cosines ---
        cos_elbow = (self.L1**2 + self.L2**2 - d**2) / (2 * self.L1 * self.L2)
        cos_elbow = np.clip(cos_elbow, -1.0, 1.0)
        elbow_bend = np.pi - np.arccos(cos_elbow)

        cos_shoulder = (self.L1**2 + d**2 - self.L2**2) / (2 * self.L1 * d)
        cos_shoulder = np.clip(cos_shoulder, -1.0, 1.0)
        shoulder_offset_angle = np.arccos(cos_shoulder)

        # --- Frame aligned with shoulder → target ---
        d_hat = d_vec / d

        world_up = np.array([0.0, 1.0, 0.0])
        if abs(np.dot(d_hat, world_up)) > 0.99:
            world_up = np.array([0.0, 0.0, 1.0])

        right = np.cross(d_hat, world_up)
        right /= np.linalg.norm(right)
        up = np.cross(right, d_hat)
        up /= np.linalg.norm(up)

        bend_dir = up if elbow_up else -up

        upper_arm_dir = (
            d_hat * np.cos(shoulder_offset_angle)
            + bend_dir * np.sin(shoulder_offset_angle)
        )
        upper_arm_dir /= np.linalg.norm(upper_arm_dir)

        elbow_pos = shoulder_pos + upper_arm_dir * self.L1

        forearm_dir = target_pos - elbow_pos
        forearm_len_actual = np.linalg.norm(forearm_dir)
        if forearm_len_actual < 1e-9:
            forearm_dir = upper_arm_dir
        else:
            forearm_dir /= forearm_len_actual

        shoulder_rot = self._rotation_between(
            np.array([1.0, 0.0, 0.0]), upper_arm_dir
        )

        bend_rot = self._rotation_between(upper_arm_dir, forearm_dir)
        roll_rot = Rotation.from_rotvec(
            forearm_dir * np.radians(forearm_roll_deg)
        )
        forearm_rot = roll_rot * bend_rot

        wrist_pos = elbow_pos + forearm_dir * self.L2

        return {
            "elbow_pos": elbow_pos,
            "wrist_pos": wrist_pos,
            "shoulder_rot": shoulder_rot,
            "elbow_angle_deg": np.degrees(elbow_bend),
            "forearm_roll_deg": forearm_roll_deg,
            "forearm_rot": forearm_rot,
        }

    @staticmethod
    def _rotation_between(v_from: np.ndarray, v_to: np.ndarray) -> Rotation:
        """Shortest-arc rotation that maps *v_from* onto *v_to*."""
        v_from = v_from / np.linalg.norm(v_from)
        v_to = v_to / np.linalg.norm(v_to)
        cross = np.cross(v_from, v_to)
        dot = np.dot(v_from, v_to)
        if np.linalg.norm(cross) < 1e-9:
            if dot > 0:
                return Rotation.identity()
            perp = np.array([1, 0, 0]) if abs(v_from[0]) < 0.9 else np.array([0, 1, 0])
            axis = np.cross(v_from, perp)
            axis /= np.linalg.norm(axis)
            return Rotation.from_rotvec(axis * np.pi)
        axis = cross / np.linalg.norm(cross)
        angle = np.arccos(np.clip(dot, -1.0, 1.0))
        return Rotation.from_rotvec(axis * angle)

    def decompose_imu(
        self,
        forearm_quat: np.ndarray,
        calibration_quat: Optional[np.ndarray] = None,
    ) -> Tuple[float, float, float]:
        """
        Decompose a forearm IMU quaternion into (pitch, yaw, roll) in degrees.

        Intrinsic Euler order: pitch → yaw → roll.
        Roll is last, so it's always around the bone's own axis and
        never changes where the bone points.

        When roll is ~90° the physical meaning of pitch and yaw swap —
        this is handled automatically by the intrinsic decomposition.
        To reverse which physical direction is pitch vs yaw, use
        axes.reversed() or swap pitch_axis / yaw_axis in the config.

        Returns:
            (pitch_deg, yaw_deg, roll_deg)
        """
        rot = Rotation.from_quat(forearm_quat)

        if calibration_quat is not None:
            cal_inv = Rotation.from_quat(calibration_quat).inv()
            rot = cal_inv * rot

        # Intrinsic (pitch)(yaw)(roll) — roll is last = around bone axis
        angles = rot.as_euler(self.axes.euler_sequence, degrees=True)
        pitch_deg, yaw_deg, roll_deg = angles[0], angles[1], angles[2]
        return pitch_deg, yaw_deg, roll_deg

    def solve_from_imu(
        self,
        shoulder_pos: np.ndarray,
        forearm_quat: np.ndarray,
        calibration_quat: Optional[np.ndarray] = None,
        elbow_up: bool = True,
    ) -> Optional[Dict]:
        """
        Solve IK from a forearm IMU quaternion.

        Decomposes the orientation into intrinsic (pitch → yaw → roll):
            - pitch + yaw determine the bone direction → wrist target position
            - roll is passed through as forearm axial rotation

        The axes config controls which physical axis is pitch / yaw / roll.
        Call axes.reversed() to swap pitch and yaw.
        """
        rot = Rotation.from_quat(forearm_quat)

        if calibration_quat is not None:
            cal_inv = Rotation.from_quat(calibration_quat).inv()
            rot = cal_inv * rot

        seq = self.axes.euler_sequence  # e.g. "YZX"
        angles = rot.as_euler(seq, degrees=False)
        pitch, yaw, roll = angles[0], angles[1], angles[2]

        # Reconstruct direction rotation (pitch + yaw only, roll zeroed)
        direction_rot = Rotation.from_euler(seq, [pitch, yaw, 0.0])

        rest_dir = np.array(self.axes.rest_direction, dtype=float)
        forearm_dir = direction_rot.apply(rest_dir)
        forearm_dir /= np.linalg.norm(forearm_dir)

        # Wrist target: the IMU tells us the forearm direction.
        # Place the wrist at L2 along that direction from an estimated elbow.
        wrist_target = shoulder_pos + forearm_dir * (self.L1 + self.L2)

        return self.solve(
            shoulder_pos=shoulder_pos,
            target_pos=wrist_target,
            forearm_roll_deg=np.degrees(roll),
            elbow_up=elbow_up,
        )
