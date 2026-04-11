"""
Forward kinematics: CleanFrame + Calibration -> PoseFrame.

Anchored at the left ankle (per the demo setup — sensors mounted on chest
and arms, legs barely move). Walks a parent-chained skeleton from the anchor
outward; each segment's world rotation comes from its sensor if one is
mounted, otherwise the segment inherits its parent's world rotation (rigid
attachment — no articulation at that joint).

Coordinate frame: Y-up, facing +Z, meters. Matches the frontend.

A joint is marked "active" iff its own segment carries a sensor this frame.
Joints whose motion is only inferred via rigid attachment to an active parent
(e.g. the head moving with the chest) are left out of `active_joints`, so the
frontend can ghost them to signal "not directly tracked".
"""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation as R

from .schemas import (
    Calibration,
    CleanFrame,
    FormReport,
    PoseFrame,
    Quat,
    empty_form,
)

# --------------------------------------------------------------------------- #
# Skeleton topology
# --------------------------------------------------------------------------- #

# Canonical joint names. Must match frontend/src/types.ts JointName exactly.
JOINTS: list[str] = [
    "leftAnkle", "leftKnee", "leftHip", "hip",
    "rightHip", "rightKnee", "rightAnkle",
    "chest", "neck", "head",
    "leftShoulder", "leftElbow", "leftWrist",
    "rightShoulder", "rightElbow", "rightWrist",
]

# Parent of each joint. Tree is rooted at leftAnkle.
PARENT: dict[str, str | None] = {
    "leftAnkle":     None,
    "leftKnee":      "leftAnkle",
    "leftHip":       "leftKnee",
    "hip":           "leftHip",
    "rightHip":      "hip",
    "rightKnee":     "rightHip",
    "rightAnkle":    "rightKnee",
    "chest":         "hip",
    "neck":          "chest",
    "head":          "neck",
    "leftShoulder":  "chest",
    "leftElbow":     "leftShoulder",
    "leftWrist":     "leftElbow",
    "rightShoulder": "chest",
    "rightElbow":    "rightShoulder",
    "rightWrist":    "rightElbow",
}

# Child position relative to parent in the T-pose (body frame, Y-up).
# These get rotated by the segment's world rotation at runtime.
#
# Hardcoded defaults match average adult proportions (~1.75 m). At runtime
# solve_pose() will override any key present in calibration.bone_lengths
# with the measured value.
REST_OFFSET: dict[str, np.ndarray] = {
    "leftAnkle":     np.array([0.0,  0.0,  0.0]),   # anchor
    "leftKnee":      np.array([0.0,  0.45, 0.0]),   # shin up (ankle -> knee)
    "leftHip":       np.array([0.0,  0.45, 0.0]),   # thigh up (knee -> hip)
    "hip":           np.array([0.1,  0.0,  0.0]),   # pelvis centerline offset
    "rightHip":      np.array([0.1,  0.0,  0.0]),
    "rightKnee":     np.array([0.0, -0.45, 0.0]),   # down to right knee
    "rightAnkle":    np.array([0.0, -0.45, 0.0]),
    "chest":         np.array([0.0,  0.55, 0.0]),   # torso up (hip -> chest)
    "neck":          np.array([0.0,  0.15, 0.0]),
    "head":          np.array([0.0,  0.13, 0.0]),
    "leftShoulder":  np.array([-0.2, 0.1,  0.0]),
    "leftElbow":     np.array([0.0, -0.28, 0.0]),   # arm hangs down
    "leftWrist":     np.array([0.0, -0.26, 0.0]),
    "rightShoulder": np.array([0.2,  0.1,  0.0]),
    "rightElbow":    np.array([0.0, -0.28, 0.0]),
    "rightWrist":    np.array([0.0, -0.26, 0.0]),
}

# Map from joint -> sensor placement that drives the bone ending at that joint.
# Only joints listed here can be "directly driven"; everything else inherits.
SEGMENT_PLACEMENT: dict[str, str] = {
    "leftKnee":   "leftShin",
    "leftHip":    "leftThigh",
    "rightKnee":  "rightShin",
    "rightHip":   "rightThigh",
    "chest":      "chest",
    "leftElbow":  "leftUpperArm",
    "leftWrist":  "leftForearm",
    "rightElbow": "rightUpperArm",
    "rightWrist": "rightForearm",
}

# How calibrated bone lengths map onto REST_OFFSET keys. If a key is present in
# Calibration.bone_lengths, the rest offset's magnitude is rescaled to that
# length (direction preserved).
BONE_LENGTH_KEYS: dict[str, str] = {
    "leftKnee":      "shin",          # ankle->knee bone
    "leftHip":       "thigh",         # knee->hip bone
    "rightKnee":     "thigh",         # hip->rightKnee (down)
    "rightAnkle":    "shin",
    "chest":         "torso",
    "neck":          "neck",
    "head":          "head",
    "leftElbow":     "upper_arm",
    "leftWrist":     "forearm",
    "rightElbow":    "upper_arm",
    "rightWrist":    "forearm",
}

IDENTITY = R.identity()


def _quat_to_rotation(q: Quat) -> R:
    # scipy quats are (x, y, z, w); our schema uses (w, x, y, z).
    w, x, y, z = q
    return R.from_quat([x, y, z, w])


def _topo_order(anchor: str) -> list[str]:
    """Parent-before-child ordering, BFS from the anchor."""
    children: dict[str, list[str]] = {j: [] for j in JOINTS}
    for joint, parent in PARENT.items():
        if parent is not None:
            children[parent].append(joint)

    order: list[str] = []
    queue: list[str] = [anchor]
    while queue:
        node = queue.pop(0)
        order.append(node)
        queue.extend(children[node])
    return order


def _apply_bone_lengths(calib: Calibration) -> dict[str, np.ndarray]:
    """Return REST_OFFSET with magnitudes rescaled from calibration measurements."""
    out: dict[str, np.ndarray] = {}
    for joint, default in REST_OFFSET.items():
        key = BONE_LENGTH_KEYS.get(joint)
        if key is None or key not in calib.bone_lengths:
            out[joint] = default
            continue
        length = float(calib.bone_lengths[key])
        norm = float(np.linalg.norm(default))
        if norm == 0.0:
            out[joint] = default
            continue
        out[joint] = default * (length / norm)
    return out


def solve_pose(
    clean: CleanFrame,
    calib: Calibration,
    form: FormReport | None = None,
) -> PoseFrame:
    """
    Compute world positions of every joint from sensor orientations.

    Walks the skeleton from the anchor outward. For each joint, the "segment
    rotation" (rotation of the bone ending at this joint) is:
        - the sensor orientation, if a sensor is mounted on this segment and
          its status is "ok"
        - otherwise inherited from the parent joint's segment rotation
          (rigid attachment)

    The world position is then parent_position + segment_rotation @ rest_offset.
    """
    if calib.root_anchor not in JOINTS:
        raise ValueError(f"unknown anchor joint: {calib.root_anchor}")

    rest_offsets = _apply_bone_lengths(calib)

    positions: dict[str, np.ndarray] = {}
    seg_rotations: dict[str, R] = {}
    active: list[str] = []

    for joint in _topo_order(calib.root_anchor):
        parent = PARENT[joint]
        if parent is None or parent not in positions:
            # Anchor root.
            positions[joint] = np.zeros(3)
            seg_rotations[joint] = IDENTITY
            continue

        placement = SEGMENT_PLACEMENT.get(joint)
        sensor = clean.sensors.get(placement) if placement else None
        if sensor is not None and sensor.status == "ok":
            seg_rot = _quat_to_rotation(sensor.orientation)
            active.append(joint)
        else:
            # Inherit parent's rotation — rigid bone extending the parent segment.
            seg_rot = seg_rotations[parent]

        offset_world = seg_rot.apply(rest_offsets[joint])
        positions[joint] = positions[parent] + offset_world
        seg_rotations[joint] = seg_rot

    return PoseFrame(
        frame_id=clean.frame_id,
        t_ms=clean.t_ms,
        joints={j: _vec3(positions[j]) for j in JOINTS},
        active_joints=active,
        root=_vec3(positions[calib.root_anchor]),
        form=form if form is not None else empty_form(),
    )


def _vec3(a: np.ndarray) -> tuple[float, float, float]:
    return (float(a[0]), float(a[1]), float(a[2]))
