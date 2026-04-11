"""
Yaw drift correction for 6-axis IMUs using a co-located ARKit phone pose.

6-axis IMUs (accel + gyro, no magnetometer) produce orientations that are
drift-free in roll and pitch (gravity anchors them) but drift in yaw around
the gravity axis. This module uses a phone strapped to one body segment as
an absolute reference: ARKit's visual-inertial odometry gives a drift-free
world pose for that segment, which we use to estimate and subtract the
common-mode yaw drift from every IMU.

Assumptions:
    - The phone is physically mounted on the same body segment as one IMU
      (the "reference" joint, e.g. torso/chest).
    - ARKit's world frame is gravity-aligned and Y-up (ARKit convention).
      The IMU world frame is also gravity-aligned after fusion; its yaw
      origin is arbitrary.
    - All three IMUs share a common gravity-aligned world frame at startup
      (true if they are powered up stationary and their filters converge
      on the same gravity vector).

Pipeline applied to every IMU quaternion q each frame:

        q_corrected = R_yaw(t) * R_frame * q

where:
    R_frame  : one-time rotation mapping the IMU world frame into the
               ARKit world frame. Captured at calibrate().
    R_yaw(t) : low-pass-filtered yaw-only correction about ARKit up,
               updated each frame from the residual between the corrected
               reference IMU and the live ARKit pose.

Only the reference joint provides a drift observation; the resulting yaw
correction is broadcast to every IMU. That is valid because all IMUs share
a gravity-aligned world frame and the dominant drift mode is common-mode
gyro-integration error around gravity.

Typical usage:

    corrector = YawDriftCorrector(reference_joint="root")

    # At T-pose calibration (user still, ARKit tracking normal):
    corrector.calibrate(imu_quats["root"], arkit_quat)

    # Every frame thereafter:
    corrector.update(imu_quats["root"], arkit_quat)
    corrected = corrector.correct(imu_quats)
    frame = fk.compute_frame(corrected)

Note on ARKit inputs: callers receiving `frame.camera.transform` as a
column-major 4x4 matrix must extract the 3x3 rotation block and convert to
an [x,y,z,w] quaternion (e.g. via scipy Rotation.from_matrix). This module
takes quaternions directly.
"""

from typing import Dict, Optional

import numpy as np
from scipy.spatial.transform import Rotation


# ARKit world frame is Y-up, right-handed. Yaw is rotation about +Y.
_ARKIT_UP = np.array([0.0, 1.0, 0.0])
# Horizontal reference axis used to read yaw off a rotation.
_HORIZONTAL_REF = np.array([1.0, 0.0, 0.0])


def _wrap_to_pi(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)


def _extract_yaw(rotation: Rotation) -> float:
    """
    Extract yaw about ARKit up (+Y) from a rotation.

    Applies the rotation to a horizontal reference axis, projects the result
    onto the XZ plane, and reads the angle with atan2. Avoids Euler-angle
    gimbal issues and is stable unless the rotated reference is nearly
    vertical (which only happens if the segment is looking straight up or
    down, in which case yaw is genuinely ill-defined).
    """
    v = rotation.apply(_HORIZONTAL_REF)
    horiz = np.array([v[0], 0.0, v[2]])
    norm = np.linalg.norm(horiz)
    if norm < 1e-9:
        return 0.0
    horiz /= norm
    # Right-handed rotation about +Y sweeps +X toward -Z.
    return float(np.arctan2(-horiz[2], horiz[0]))


def _yaw_rotation(angle_rad: float) -> Rotation:
    """Build a rotation of angle_rad about ARKit up (+Y)."""
    return Rotation.from_rotvec(_ARKIT_UP * angle_rad)


class YawDriftCorrector:
    """
    Estimates and compensates common-mode yaw drift across a set of
    gravity-aligned 6-axis IMUs using one ARKit reference pose.

    Args:
        reference_joint: Dict key for the IMU co-located with the phone.
        alpha: Low-pass smoothing factor applied to the residual yaw error
            each update. Smaller = smoother and more robust to transient
            disagreement during fast motion; larger = tracks drift faster.
            Good range at ~10 Hz update rate: 0.02 - 0.1.
        max_step_rad: Safety cap on the per-update change in yaw offset.
            Rejects spikes from brief ARKit tracking glitches or large
            momentary IMU/ARKit disagreement during sharp motion.
    """

    def __init__(
        self,
        reference_joint: str = "root",
        alpha: float = 0.05,
        max_step_rad: float = 0.02,
    ):
        self.reference_joint = reference_joint
        self.alpha = float(alpha)
        self.max_step_rad = float(max_step_rad)

        self._R_frame: Optional[Rotation] = None
        self._yaw_offset_rad: float = 0.0
        self._calibrated: bool = False

    # ── State ────────────────────────────────────────────────────────────

    @property
    def is_calibrated(self) -> bool:
        return self._calibrated

    @property
    def yaw_offset_rad(self) -> float:
        return self._yaw_offset_rad

    @property
    def yaw_offset_deg(self) -> float:
        return float(np.degrees(self._yaw_offset_rad))

    def reset(self) -> None:
        """Clear calibration and drift state. Next calibrate() restarts."""
        self._R_frame = None
        self._yaw_offset_rad = 0.0
        self._calibrated = False

    # ── Calibration ──────────────────────────────────────────────────────

    def calibrate(
        self,
        imu_ref_quat: np.ndarray,
        arkit_quat: np.ndarray,
    ) -> None:
        """
        Lock the IMU world frame to the ARKit world frame.

        Call once while the user holds the calibration pose and ARKit
        reports normal tracking. Computes R_frame such that
        R_frame * Q_imu_ref == Q_arkit, resets the yaw offset to zero, and
        marks the corrector as calibrated.

        Args:
            imu_ref_quat: [x, y, z, w] from the reference joint's IMU.
            arkit_quat: [x, y, z, w] from ARKit's camera transform.
        """
        q_imu = Rotation.from_quat(imu_ref_quat)
        q_ark = Rotation.from_quat(arkit_quat)
        self._R_frame = q_ark * q_imu.inv()
        self._yaw_offset_rad = 0.0
        self._calibrated = True

    # ── Online update ────────────────────────────────────────────────────

    def update(
        self,
        imu_ref_quat: np.ndarray,
        arkit_quat: np.ndarray,
    ) -> float:
        """
        Pull one drift observation and nudge the yaw offset toward it.

        Args:
            imu_ref_quat: Current raw IMU quaternion at the reference joint.
            arkit_quat: Current ARKit world orientation of the phone.

        Returns:
            The raw (unfiltered) yaw residual in radians for this update.
            Positive means the corrected IMU yaw lags ARKit. Useful for
            logging and for detecting ARKit tracking loss (very large
            residuals).
        """
        if not self._calibrated:
            return 0.0

        q_imu_world = self._R_frame * Rotation.from_quat(imu_ref_quat)
        q_imu_corrected = _yaw_rotation(self._yaw_offset_rad) * q_imu_world
        q_ark = Rotation.from_quat(arkit_quat)

        residual = _wrap_to_pi(_extract_yaw(q_ark) - _extract_yaw(q_imu_corrected))

        step = float(
            np.clip(self.alpha * residual, -self.max_step_rad, self.max_step_rad)
        )
        self._yaw_offset_rad = _wrap_to_pi(self._yaw_offset_rad + step)

        return residual

    # ── Correction ───────────────────────────────────────────────────────

    def correct(
        self,
        imu_quats: Dict[str, np.ndarray],
    ) -> Dict[str, np.ndarray]:
        """
        Apply R_frame and the current yaw correction to every IMU quat.

        Before calibration, returns the input unchanged so the pipeline can
        run safely from the moment the first packets arrive.

        Args:
            imu_quats: {joint_name: [x, y, z, w]} raw IMU quaternions.

        Returns:
            {joint_name: [x, y, z, w]} corrected quaternions expressed in
            the ARKit world frame with yaw drift compensated.
        """
        if not self._calibrated:
            return {k: np.asarray(v, dtype=float) for k, v in imu_quats.items()}

        R_pre = _yaw_rotation(self._yaw_offset_rad) * self._R_frame

        out: Dict[str, np.ndarray] = {}
        for name, q in imu_quats.items():
            out[name] = (R_pre * Rotation.from_quat(q)).as_quat()
        return out
