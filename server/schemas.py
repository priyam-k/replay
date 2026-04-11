"""
Data models for the IRONFORM pipeline boundaries.

Stage 1 (ble_receiver + imu_fusion) produces CleanFrame messages.
Stage 2 (kinematics + form_analyzer) consumes CleanFrame + Calibration and
produces PoseFrame messages.
Stage 3 (ws_server + frontend) consumes PoseFrame over WebSocket.

All cross-stage communication should use these types. Fields are snake_case
to match the wire format the frontend will receive.
"""
from __future__ import annotations

from dataclasses import dataclass, field, asdict
from typing import Literal

Quat = tuple[float, float, float, float]  # (w, x, y, z)
Vec3 = tuple[float, float, float]

SensorStatus = Literal["ok", "stale", "uncalibrated", "disconnected"]

# Canonical placement slot names. Stage 1 assigns a placement string to each
# sensor at BLE pairing time; stage 2 indexes everything by placement.
PLACEMENT_CHEST = "chest"
PLACEMENT_LEFT_UPPER_ARM = "leftUpperArm"
PLACEMENT_LEFT_FOREARM = "leftForearm"
PLACEMENT_RIGHT_UPPER_ARM = "rightUpperArm"
PLACEMENT_RIGHT_FOREARM = "rightForearm"
PLACEMENT_LEFT_THIGH = "leftThigh"
PLACEMENT_LEFT_SHIN = "leftShin"
PLACEMENT_RIGHT_THIGH = "rightThigh"
PLACEMENT_RIGHT_SHIN = "rightShin"


# --------------------------------------------------------------------------- #
# Stage 1 output
# --------------------------------------------------------------------------- #

@dataclass(slots=True)
class SensorReading:
    """One sensor's fused state for a single frame."""
    placement: str
    orientation: Quat                       # body-frame quaternion, already calibrated
    status: SensorStatus
    t_ms: int                               # per-sensor sample timestamp
    angular_vel: Vec3 | None = None         # rad/s, body frame — for jerk/rep-rate analysis
    linear_accel: Vec3 | None = None        # m/s², world frame, gravity removed — NOT for position


@dataclass(slots=True)
class CleanFrame:
    """
    Everything stage 2 needs to know about the body this tick.
    One message per frame, ~50 Hz.
    """
    frame_id: int
    t_ms: int                               # common frame timestamp
    sensors: dict[str, SensorReading]       # keyed by placement

    def to_dict(self) -> dict:
        return {
            "frame_id": self.frame_id,
            "t_ms": self.t_ms,
            "sensors": {k: asdict(v) for k, v in self.sensors.items()},
        }


# --------------------------------------------------------------------------- #
# One-shot calibration
# --------------------------------------------------------------------------- #

@dataclass(slots=True)
class Calibration:
    """
    Captured once per session after the T-pose + tape-measure step.
    Held by stage 2; not re-sent per frame.
    """
    bone_lengths: dict[str, float]          # meters, keys e.g. "torso", "thigh", "shin", "upper_arm", "forearm"
    sensor_placements: list[str]            # which slots stage 1 is populating this session
    tpose_sensor_to_body: dict[str, Quat] = field(default_factory=dict)
    root_anchor: str = "leftAnkle"          # joint name pinned to world origin
    world_up: Vec3 = (0.0, 1.0, 0.0)


# --------------------------------------------------------------------------- #
# Stage 2 output
# --------------------------------------------------------------------------- #

@dataclass(slots=True)
class FormReport:
    """Form analysis result for a frame. Stage 2's form_analyzer populates this."""
    score: int                              # 0-100
    errors: list[str]
    rep_count: int
    # Free-form phase label; each exercise picks its own vocabulary.
    # Bicep curl:  "rest" | "ascending" | "top" | "descending"
    # Squat:       "standing" | "descending" | "bottom" | "ascending"
    phase: str | None = None
    metrics: dict[str, float] = field(default_factory=dict)   # raw joint angles in degrees


@dataclass(slots=True)
class PoseFrame:
    """Final pose + form payload sent to the frontend over WebSocket."""
    frame_id: int
    t_ms: int
    joints: dict[str, Vec3]                 # world positions, meters, Y-up, facing +Z
    active_joints: list[str]                # joints whose position is directly sensor-driven
    root: Vec3                              # anchor world position (typically the ankle)
    form: FormReport

    def to_dict(self) -> dict:
        return {
            "frame_id": self.frame_id,
            "t_ms": self.t_ms,
            "joints": {k: list(v) for k, v in self.joints.items()},
            "active_joints": list(self.active_joints),
            "root": list(self.root),
            "form": asdict(self.form),
        }


def empty_form() -> FormReport:
    """Placeholder form report used until form_analyzer is wired up."""
    return FormReport(score=0, errors=[], rep_count=0)
