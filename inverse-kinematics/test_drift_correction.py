"""
Unit tests for YawDriftCorrector.

Covers:
- Calibration aligns the IMU frame to the ARKit frame at t=0.
- Stationary IMU with matching ARKit stays quiet (no drift injected,
  corrector should not wander).
- Simulated linear yaw drift in the IMU is tracked and cancelled.
- Drift correction applied to the reference joint also fixes off-reference
  joints that share the same world frame.
- Roll and pitch are left alone (yaw-only correction).
"""

import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).parent))

from drift_correction import YawDriftCorrector, _extract_yaw, _yaw_rotation


# ── Helpers ──────────────────────────────────────────────────────────────

def q(rotation: Rotation) -> np.ndarray:
    return rotation.as_quat()


def yaw(angle_rad: float) -> Rotation:
    """Rotation about ARKit up (+Y) of angle_rad."""
    return Rotation.from_rotvec(np.array([0.0, 1.0, 0.0]) * angle_rad)


def angle_between(r1: Rotation, r2: Rotation) -> float:
    """Magnitude of the relative rotation between r1 and r2, in radians."""
    return float(np.linalg.norm((r1 * r2.inv()).as_rotvec()))


# ── Yaw extraction sanity ────────────────────────────────────────────────

class TestYawExtraction:

    def test_identity_is_zero(self):
        assert _extract_yaw(Rotation.identity()) == pytest.approx(0.0)

    def test_quarter_turn_positive(self):
        assert _extract_yaw(yaw(np.pi / 2)) == pytest.approx(np.pi / 2)

    def test_quarter_turn_negative(self):
        assert _extract_yaw(yaw(-np.pi / 2)) == pytest.approx(-np.pi / 2)

    def test_pure_roll_has_zero_yaw(self):
        # Roll about +X should not register as yaw.
        r = Rotation.from_rotvec(np.array([1.0, 0.0, 0.0]) * 0.4)
        assert abs(_extract_yaw(r)) < 1e-9


# ── Corrector behaviour ──────────────────────────────────────────────────

class TestCalibration:

    def test_calibration_makes_correction_match_arkit(self):
        """After calibration with yaw_offset=0, corrected reference quat
        equals the ARKit quat."""
        c = YawDriftCorrector(reference_joint="torso")

        # Arbitrary IMU frame offset: 30° roll + 15° yaw.
        imu_frame_offset = Rotation.from_rotvec([0.5, 0.0, 0.0]) * yaw(0.25)
        # IMU's raw reading for "I'm pointing straight ahead in ARKit".
        imu_raw = imu_frame_offset.inv() * Rotation.identity()
        arkit = Rotation.identity()

        c.calibrate(q(imu_raw), q(arkit))
        out = c.correct({"torso": q(imu_raw)})
        corrected = Rotation.from_quat(out["torso"])

        assert angle_between(corrected, arkit) < 1e-6

    def test_before_calibration_correct_is_identity(self):
        c = YawDriftCorrector()
        raw = {"a": np.array([0.1, 0.2, 0.3, 0.9273])}
        out = c.correct(raw)
        np.testing.assert_allclose(out["a"], raw["a"])


class TestDriftTracking:

    def test_stationary_match_stays_quiet(self):
        """If IMU and ARKit agree perfectly, yaw offset should not drift."""
        c = YawDriftCorrector(reference_joint="torso", alpha=0.1)
        imu = Rotation.identity()
        ark = Rotation.identity()
        c.calibrate(q(imu), q(ark))
        for _ in range(100):
            c.update(q(imu), q(ark))
        assert abs(c.yaw_offset_rad) < 1e-6

    def test_converges_on_constant_yaw_offset(self):
        """If the IMU is mis-yawed by a constant amount relative to ARKit,
        the corrector should converge to the inverse of that yaw."""
        c = YawDriftCorrector(reference_joint="torso", alpha=0.2, max_step_rad=1.0)

        drift = 0.3  # ~17 degrees
        # ARKit stays identity; IMU reports a yawed orientation.
        ark = Rotation.identity()
        imu = yaw(-drift)  # raw IMU yaw is "behind" the true world by `drift`

        c.calibrate(q(Rotation.identity()), q(ark))  # calibrate with no offset
        # Now feed drifted readings:
        for _ in range(200):
            c.update(q(imu), q(ark))

        assert c.yaw_offset_rad == pytest.approx(drift, abs=5e-3)

    def test_tracks_linear_drift(self):
        """Simulated constant-rate yaw drift: corrector should keep the
        corrected reference within a small angular error of truth."""
        c = YawDriftCorrector(reference_joint="torso", alpha=0.1, max_step_rad=0.05)

        # True torso orientation: identity throughout.
        ark = Rotation.identity()
        c.calibrate(q(Rotation.identity()), q(ark))

        # Drift injected: 0.002 rad per step (~0.115 deg / step).
        drift_rate = 0.002
        max_error_after_warmup = 0.0
        for step in range(500):
            imu_drift = -drift_rate * step  # IMU reports falling behind
            imu_raw = yaw(imu_drift)
            c.update(q(imu_raw), q(ark))

            corrected = c.correct({"torso": q(imu_raw)})["torso"]
            err = angle_between(Rotation.from_quat(corrected), ark)
            if step > 100:
                max_error_after_warmup = max(max_error_after_warmup, err)

        # After warm-up the tracker should keep us within a few degrees.
        assert max_error_after_warmup < np.radians(3.0)


class TestBroadcastToOtherJoints:

    def test_yaw_correction_applies_to_all_joints(self):
        """A single reference drift observation should also correct other
        joints that share the same (drifted) world frame."""
        c = YawDriftCorrector(reference_joint="torso", alpha=0.2, max_step_rad=1.0)

        drift = 0.25
        ark = Rotation.identity()
        c.calibrate(q(Rotation.identity()), q(ark))

        # All IMUs drifted by the same yaw offset (common-mode).
        torso_raw = yaw(-drift)
        arm_raw = yaw(-drift) * Rotation.from_rotvec([0.0, 0.0, 0.6])  # raised arm
        leg_raw = yaw(-drift) * Rotation.from_rotvec([0.2, 0.0, 0.0])  # leg tilt

        for _ in range(200):
            c.update(q(torso_raw), q(ark))

        out = c.correct({
            "torso": q(torso_raw),
            "arm": q(arm_raw),
            "leg": q(leg_raw),
        })

        # Reference joint lines up with ARKit.
        assert angle_between(Rotation.from_quat(out["torso"]), ark) < np.radians(1.0)

        # Off-reference joints: their raw reading (with drift removed) should
        # match what they "should" have been without drift.
        expected_arm = Rotation.from_rotvec([0.0, 0.0, 0.6])
        expected_leg = Rotation.from_rotvec([0.2, 0.0, 0.0])
        assert angle_between(Rotation.from_quat(out["arm"]), expected_arm) < np.radians(1.0)
        assert angle_between(Rotation.from_quat(out["leg"]), expected_leg) < np.radians(1.0)


class TestDoesNotTouchRollPitch:

    def test_roll_pitch_preserved_through_correction(self):
        """The correction is yaw-only; roll/pitch of the IMU should pass
        through unchanged (modulo R_frame alignment)."""
        c = YawDriftCorrector(reference_joint="torso", alpha=0.2, max_step_rad=1.0)

        ark = Rotation.identity()
        c.calibrate(q(Rotation.identity()), q(ark))

        # Feed ARKit a pure roll — corrector should NOT chase it.
        rolled = Rotation.from_rotvec([0.7, 0.0, 0.0])
        for _ in range(200):
            c.update(q(Rotation.identity()), q(rolled))

        # Yaw offset should remain near zero (the disagreement is not yaw).
        assert abs(c.yaw_offset_rad) < np.radians(1.0)
