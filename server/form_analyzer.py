"""
Form analysis: PoseFrame stream -> FormReport stream.

Hardware reality — we only have 3 IMUs per demo, and the placement changes
per exercise:

  Bicep curl  : chest + leftForearm + rightForearm
  Squat       : chest + thigh + shin  (one leg, the other mirrored)

Each analyzer in this module is written against ONLY the metrics that its
exercise's sensor set can actually observe. For example, the curl analyzer
does NOT try to detect upper-arm drift — there's no sensor on the upper
arm, and the kinematics module places the elbow via a rigid upper-arm
assumption, so any "drift" number would be noise. Likewise the squat
analyzer doesn't try to score knee valgus, because the single-leg sensor
rig plus symmetry assumption makes medial/lateral knee travel unobservable.

All analyzers are stateful across frames. Instantiate once per session,
call `.update(pose)` in order, call `.reset()` between sets.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal, Protocol

import numpy as np

from .schemas import FormReport, PoseFrame, Vec3

# --------------------------------------------------------------------------- #
# Geometry helpers
# --------------------------------------------------------------------------- #

_UP = np.array([0.0, 1.0, 0.0])
_DOWN = np.array([0.0, -1.0, 0.0])


def _vec(p: Vec3) -> np.ndarray:
    return np.asarray(p, dtype=float)


def _angle_between(u: np.ndarray, v: np.ndarray) -> float:
    """Interior angle between two vectors, in degrees. Returns 0 for zero vectors."""
    nu = float(np.linalg.norm(u))
    nv = float(np.linalg.norm(v))
    if nu < 1e-9 or nv < 1e-9:
        return 0.0
    cos = float(np.dot(u, v) / (nu * nv))
    return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def _hinge_angle(a: Vec3, b: Vec3, c: Vec3) -> float:
    """Interior angle at vertex `b` of the polyline a-b-c, in degrees.
    For an elbow: a=shoulder, b=elbow, c=wrist → 180° extended, ~30° fully curled."""
    return _angle_between(_vec(a) - _vec(b), _vec(c) - _vec(b))


def _angle_from_axis(u: np.ndarray, axis: np.ndarray) -> float:
    """Angle between `u` and a fixed axis, in degrees."""
    return _angle_between(u, axis)


# --------------------------------------------------------------------------- #
# Analyzer protocol
# --------------------------------------------------------------------------- #

class FormAnalyzer(Protocol):
    """Stateful per-session form analyzer interface."""

    def update(self, pose: PoseFrame) -> FormReport: ...
    def reset(self) -> None: ...


# =========================================================================== #
# Bicep curl
# =========================================================================== #
#
# Sensor set: chest + leftForearm + rightForearm.
#
# Observable metrics:
#   - Torso lean (hip→chest vs vertical)        ← chest IMU
#   - Left elbow flexion                        ← left forearm IMU + kinematics
#   - Right elbow flexion                       ← right forearm IMU + kinematics
#
# NOT observable (no sensor to support it):
#   - Upper-arm drift ("elbow flying forward")
#   - Wrist/grip deviation
#
# Default behavior is to track BOTH arms with independent rep state machines,
# which is correct for bilateral dumbbell curls. Use `track="left"` or
# `track="right"` for strict isolation work.

# Rep-phase thresholds on elbow flexion angle (degrees), with hysteresis.
_CURL_REST_ENTER_DEG = 155.0     # "arm extended" threshold
_CURL_REST_EXIT_DEG = 140.0      # leaving rest requires dropping below this
_CURL_TOP_ENTER_DEG = 55.0       # "fully curled" threshold
_CURL_TOP_EXIT_DEG = 75.0        # leaving peak requires rising above this

# Per-rep form thresholds.
_CURL_FULL_EXTENSION_DEG = 150.0  # max_elbow across rep must reach this
_CURL_FULL_FLEXION_DEG = 65.0     # min_elbow across rep must drop to this
_CURL_TORSO_SWING_DEG = 18.0      # chest lean from vertical — above = swinging
_CURL_MIN_REP_DURATION_S = 0.7    # faster = momentum cheat
_CURL_MIN_REP_RANGE_DEG = 40.0    # below this ROM, it's noise, not a rep
_CURL_ASYMMETRY_DEG = 25.0        # max allowed L/R elbow-angle mismatch mid-rep

# The widest elbow span we can actually observe each rep. Recording only
# happens while the rep is in progress (phase != "rest"), so the analyzer
# never sees elbow angles above _CURL_REST_ENTER_DEG. Use this as the
# denominator in range scoring so a clean rep scores full marks instead
# of being penalized for a gap we can't measure.
_CURL_OBSERVABLE_RANGE_DEG = _CURL_REST_ENTER_DEG - _CURL_TOP_ENTER_DEG  # 100°

# Rep score weights (sum to 100).
_CURL_W_RANGE = 60   # elbow range of motion
_CURL_W_TORSO = 40   # stillness of the torso

_CurlPhase = Literal["rest", "ascending", "top", "descending"]


@dataclass(slots=True)
class _CurlRepAcc:
    """Extrema accumulated across one in-progress curl rep."""
    min_elbow: float = 180.0
    max_elbow: float = 0.0
    max_torso_lean: float = 0.0
    start_t_ms: int | None = None

    def record(self, elbow_deg: float, torso_lean_deg: float) -> None:
        if elbow_deg < self.min_elbow:
            self.min_elbow = elbow_deg
        if elbow_deg > self.max_elbow:
            self.max_elbow = elbow_deg
        if torso_lean_deg > self.max_torso_lean:
            self.max_torso_lean = torso_lean_deg


class _ArmCurlTracker:
    """Single-arm rep state machine + accumulator + grader.

    Owned by BicepCurlAnalyzer; one instance per tracked arm. Kept as an
    inner helper so bilateral curls just run two of these in lockstep.
    """

    __slots__ = ("label", "phase", "rep_count", "score",
                 "last_errors", "last_rep_t_ms", "rep")

    def __init__(self, label: Literal["left", "right"]) -> None:
        self.label = label
        self.phase: _CurlPhase = "rest"
        self.rep_count: int = 0
        self.score: int = 0
        self.last_errors: list[str] = []
        self.last_rep_t_ms: int | None = None
        self.rep = _CurlRepAcc()

    def reset(self) -> None:
        self.phase = "rest"
        self.rep_count = 0
        self.score = 0
        self.last_errors = []
        self.last_rep_t_ms = None
        self.rep = _CurlRepAcc()

    def update(self, elbow_deg: float, torso_lean_deg: float, t_ms: int) -> None:
        if self.phase != "rest":
            if self.rep.start_t_ms is None:
                self.rep.start_t_ms = t_ms
            self.rep.record(elbow_deg, torso_lean_deg)
        self._advance(elbow_deg, t_ms)

    def _advance(self, elbow_deg: float, t_ms: int) -> None:
        """4-state hysteretic rep tracker on elbow flexion."""
        ph = self.phase
        if ph == "rest":
            if elbow_deg < _CURL_REST_EXIT_DEG:
                self.phase = "ascending"
                self.rep.start_t_ms = t_ms

        elif ph == "ascending":
            if elbow_deg < _CURL_TOP_ENTER_DEG:
                self.phase = "top"
            elif elbow_deg > _CURL_REST_ENTER_DEG:
                # Partial rep — they went part-way and came back. Still count
                # it so the "curl higher" callout lands.
                self._complete(t_ms)

        elif ph == "top":
            if elbow_deg > _CURL_TOP_EXIT_DEG:
                self.phase = "descending"

        elif ph == "descending":
            if elbow_deg > _CURL_REST_ENTER_DEG:
                self._complete(t_ms)
            elif elbow_deg < _CURL_TOP_ENTER_DEG:
                # Oscillation back into the peak — hold at "top".
                self.phase = "top"

    def _complete(self, t_ms: int) -> None:
        rom = self.rep.max_elbow - self.rep.min_elbow
        if rom < _CURL_MIN_REP_RANGE_DEG:
            # Twitch / sensor bump, not a real rep.
            self.rep = _CurlRepAcc()
            self.phase = "rest"
            return

        self.rep_count += 1
        self.last_rep_t_ms = t_ms
        self.score = self._score()
        self.last_errors = self._errors(t_ms)
        self.rep = _CurlRepAcc()
        self.phase = "rest"

    def _score(self) -> int:
        """Continuous 0-100 score. Range-of-motion + torso stillness."""
        rom = max(0.0, self.rep.max_elbow - self.rep.min_elbow)
        range_score = _CURL_W_RANGE * min(1.0, rom / _CURL_OBSERVABLE_RANGE_DEG)
        torso_score = _CURL_W_TORSO * max(
            0.0, 1.0 - self.rep.max_torso_lean / (_CURL_TORSO_SWING_DEG * 2)
        )
        return int(round(range_score + torso_score))

    def _errors(self, t_ms: int) -> list[str]:
        """Human-readable rep-level coaching cues."""
        errs: list[str] = []
        if self.rep.max_elbow < _CURL_FULL_EXTENSION_DEG:
            errs.append(f"extend your {self.label} arm fully at the bottom")
        if self.rep.min_elbow > _CURL_FULL_FLEXION_DEG:
            errs.append(f"curl your {self.label} arm higher")
        if self.rep.max_torso_lean > _CURL_TORSO_SWING_DEG:
            errs.append("stop swinging your back — use your biceps")
        if (
            self.rep.start_t_ms is not None
            and (t_ms - self.rep.start_t_ms) / 1000.0 < _CURL_MIN_REP_DURATION_S
        ):
            errs.append("slow down — you're using momentum")
        return errs


class BicepCurlAnalyzer:
    """Form grading for the 3-sensor curl rig (chest + both forearms).

    Per frame:
      1. Extract elbow flexion on both arms + torso lean from the chest.
      2. Feed the configured arm trackers their own elbow angle (plus the
         shared torso lean, which any rep-in-progress will accumulate).
      3. Merge tracker outputs — the rep count is the max across arms, the
         reported score is the most recently completed rep's score, the
         error list is the union plus a live torso-swing cue plus a
         bilateral asymmetry cue when both arms are being tracked.
    """

    def __init__(self, track: Literal["both", "left", "right"] = "both") -> None:
        self.track = track
        self._left = _ArmCurlTracker("left") if track in ("both", "left") else None
        self._right = _ArmCurlTracker("right") if track in ("both", "right") else None

    def reset(self) -> None:
        if self._left is not None:
            self._left.reset()
        if self._right is not None:
            self._right.reset()

    def update(self, pose: PoseFrame) -> FormReport:
        metrics = self._compute_metrics(pose)
        torso_lean = metrics["torso_lean_deg"]

        if self._left is not None:
            self._left.update(metrics["left_elbow_deg"], torso_lean, pose.t_ms)
        if self._right is not None:
            self._right.update(metrics["right_elbow_deg"], torso_lean, pose.t_ms)

        trackers = [t for t in (self._left, self._right) if t is not None]

        # Rep count = max across tracked arms. For bilateral curls both
        # arms increment together; for an isolation curl the dormant arm
        # stays at 0 and doesn't pull the count down.
        rep_count = max(t.rep_count for t in trackers)

        # Score = the score of the most recently completed rep from any arm.
        # Gives the user feedback tied to the rep they just finished rather
        # than stale/averaged numbers.
        recent = max(
            (t for t in trackers if t.last_rep_t_ms is not None),
            key=lambda t: t.last_rep_t_ms,  # type: ignore[return-value,arg-type]
            default=None,
        )
        score = recent.score if recent is not None else 0

        # Pick the most-informative phase to report: prefer any non-rest arm,
        # fall back to "rest".
        active = [t.phase for t in trackers if t.phase != "rest"]
        phase: str = active[0] if active else "rest"

        errors = self._collect_errors(metrics, trackers, torso_lean)

        return FormReport(
            score=score,
            errors=errors,
            rep_count=rep_count,
            phase=phase,
            metrics={k: round(v, 1) for k, v in metrics.items()},
        )

    def _collect_errors(
        self,
        metrics: dict[str, float],
        trackers: list[_ArmCurlTracker],
        torso_lean: float,
    ) -> list[str]:
        """Merge rep-level errors from each tracker with live-frame cues."""
        errors: list[str] = []

        # Rep-completion errors from each arm (persist until that arm's
        # next rep completes). dict.fromkeys dedupes while preserving order.
        for t in trackers:
            for e in t.last_errors:
                if e not in errors:
                    errors.append(e)

        any_active = any(t.phase != "rest" for t in trackers)

        # Live torso swing cue — fires immediately, not after the rep.
        if any_active and torso_lean > _CURL_TORSO_SWING_DEG:
            msg = "stop swinging your back — use your biceps"
            if msg not in errors:
                errors.append(msg)

        # Bilateral asymmetry: only relevant when BOTH arms are being
        # tracked AND at least one is actively repping.
        if (
            self._left is not None
            and self._right is not None
            and any_active
            and abs(metrics["left_elbow_deg"] - metrics["right_elbow_deg"])
                > _CURL_ASYMMETRY_DEG
        ):
            msg = "keep both arms in sync"
            if msg not in errors:
                errors.append(msg)

        return errors

    def _compute_metrics(self, pose: PoseFrame) -> dict[str, float]:
        """Extract per-frame angles observable from the curl sensor set.

        Both arms are always measured so the dashboard can show them
        side-by-side even when only one is configured for rep tracking.
        """
        j = pose.joints
        left_elbow = _hinge_angle(j["leftShoulder"], j["leftElbow"], j["leftWrist"])
        right_elbow = _hinge_angle(j["rightShoulder"], j["rightElbow"], j["rightWrist"])

        torso = _vec(j["chest"]) - _vec(j["hip"])
        torso_lean = _angle_from_axis(torso, _UP)

        return {
            "left_elbow_deg": left_elbow,
            "right_elbow_deg": right_elbow,
            "torso_lean_deg": torso_lean,
        }


# =========================================================================== #
# Squat
# =========================================================================== #
#
# Sensor set: chest + thigh + shin (one leg; the kinematics module mirrors
# the tracked side's joint data to the other side under the symmetry
# assumption, so we can read joint positions from either leg).
#
# Observable metrics:
#   - Torso lean (hip→chest vs vertical)        ← chest IMU
#   - Knee flexion (hip-knee-ankle)             ← thigh + shin IMUs
#   - Hip flexion (chest-hip-knee)              ← chest + thigh IMUs
#   - Squat depth (hip.y - knee.y, signed)      ← derived from the above
#
# NOT observable:
#   - Knee valgus (medial/lateral travel) — one IMU per segment gives us
#     sagittal-plane info only; can't distinguish knee caving from a clean
#     descent.
#   - Asymmetry between legs — we only have one leg instrumented.

# Rep-phase thresholds on knee flexion (degrees), with hysteresis.
# Standing leg has an interior knee angle near 180°; deep squat is near 80°.
_SQUAT_STAND_ENTER_DEG = 160.0   # "standing" threshold
_SQUAT_STAND_EXIT_DEG = 150.0    # leaving standing
_SQUAT_BOTTOM_ENTER_DEG = 100.0  # "bottom of squat" threshold
_SQUAT_BOTTOM_EXIT_DEG = 115.0   # leaving bottom

_SQUAT_MIN_REP_RANGE_DEG = 40.0   # noise filter on the rep counter
_SQUAT_MIN_REP_DURATION_S = 1.0   # strict squats shouldn't bounce

# Form thresholds.
_SQUAT_PARALLEL_DEPTH_M = 0.02    # hip.y - knee.y; ≤ this = parallel-or-deeper
_SQUAT_SHALLOW_DEPTH_M = 0.20     # full-penalty depth threshold
_SQUAT_MAX_TORSO_LEAN_DEG = 50.0  # upright-enough threshold
# Note: "full lockout at the top" is not directly observable with this rig.
# The state machine transitions out of "ascending" at _SQUAT_STAND_ENTER_DEG
# and stops recording immediately, so max_knee caps at that value regardless
# of how fully the user actually extended. We rely on the state machine
# itself to enforce that the user stands back up before a rep counts.

# Rep score weights (sum to 100).
_SQUAT_W_DEPTH = 60
_SQUAT_W_TORSO = 40

_SquatPhase = Literal["standing", "descending", "bottom", "ascending"]


@dataclass(slots=True)
class _SquatRepAcc:
    """Extrema accumulated across one in-progress squat rep."""
    min_knee: float = 180.0
    max_knee: float = 0.0
    min_depth_delta: float = math.inf  # lowest hip.y - knee.y seen this rep
    max_torso_lean: float = 0.0
    start_t_ms: int | None = None

    def record(
        self,
        knee_deg: float,
        depth_delta_m: float,
        torso_lean_deg: float,
    ) -> None:
        if knee_deg < self.min_knee:
            self.min_knee = knee_deg
        if knee_deg > self.max_knee:
            self.max_knee = knee_deg
        if depth_delta_m < self.min_depth_delta:
            self.min_depth_delta = depth_delta_m
        if torso_lean_deg > self.max_torso_lean:
            self.max_torso_lean = torso_lean_deg


class SquatAnalyzer:
    """Form grading for the 3-sensor single-leg squat rig.

    Uses knee flexion on the tracked leg as the rep-state signal, torso
    lean from the chest for upright-posture checking, and the hip-vs-knee
    Y coordinate for the "hit parallel" depth check.
    """

    def __init__(self, leg: Literal["left", "right"] = "left") -> None:
        self.leg = leg
        self.phase: _SquatPhase = "standing"
        self.rep_count: int = 0
        self.score: int = 0
        self._last_errors: list[str] = []
        self._rep = _SquatRepAcc()

    def reset(self) -> None:
        self.phase = "standing"
        self.rep_count = 0
        self.score = 0
        self._last_errors = []
        self._rep = _SquatRepAcc()

    # ------------------------------------------------------------------ #
    # Main entry
    # ------------------------------------------------------------------ #

    def update(self, pose: PoseFrame) -> FormReport:
        metrics = self._compute_metrics(pose)
        knee = metrics[f"{self.leg}_knee_flex_deg"]
        depth = metrics[f"{self.leg}_depth_delta_m"]
        lean = metrics["torso_lean_deg"]

        if self.phase != "standing":
            if self._rep.start_t_ms is None:
                self._rep.start_t_ms = pose.t_ms
            self._rep.record(knee, depth, lean)

        self._advance(knee, pose.t_ms)
        errors = self._merge_errors(lean)

        return FormReport(
            score=self.score,
            errors=errors,
            rep_count=self.rep_count,
            phase=self.phase,
            metrics={k: round(v, 2) for k, v in metrics.items()},
        )

    # ------------------------------------------------------------------ #
    # State machine
    # ------------------------------------------------------------------ #

    def _advance(self, knee_deg: float, t_ms: int) -> None:
        """4-state hysteretic rep tracker on knee flexion."""
        ph = self.phase
        if ph == "standing":
            if knee_deg < _SQUAT_STAND_EXIT_DEG:
                self.phase = "descending"
                self._rep.start_t_ms = t_ms

        elif ph == "descending":
            if knee_deg < _SQUAT_BOTTOM_ENTER_DEG:
                self.phase = "bottom"
            elif knee_deg > _SQUAT_STAND_ENTER_DEG:
                # Aborted descent — user started to squat, changed their
                # mind, stood back up. Still flag it as a rep so the
                # "go deeper" callout lands.
                self._complete(t_ms)

        elif ph == "bottom":
            if knee_deg > _SQUAT_BOTTOM_EXIT_DEG:
                self.phase = "ascending"

        elif ph == "ascending":
            if knee_deg > _SQUAT_STAND_ENTER_DEG:
                self._complete(t_ms)
            elif knee_deg < _SQUAT_BOTTOM_ENTER_DEG:
                # Bounced back to the bottom — treat as oscillation, stay
                # at "bottom".
                self.phase = "bottom"

    def _complete(self, t_ms: int) -> None:
        rom = self._rep.max_knee - self._rep.min_knee
        if rom < _SQUAT_MIN_REP_RANGE_DEG:
            # Bobble / sensor jitter, not a real rep.
            self._rep = _SquatRepAcc()
            self.phase = "standing"
            return

        self.rep_count += 1
        self.score = self._score_rep()
        self._last_errors = self._rep_errors(t_ms)
        self._rep = _SquatRepAcc()
        self.phase = "standing"

    # ------------------------------------------------------------------ #
    # Scoring & feedback
    # ------------------------------------------------------------------ #

    def _score_rep(self) -> int:
        """Continuous 0-100 score: depth + torso uprightness."""
        # Depth: full credit if hip dropped to/below parallel, linearly
        # decaying to zero by _SQUAT_SHALLOW_DEPTH_M above the knee.
        depth = self._rep.min_depth_delta
        if depth <= _SQUAT_PARALLEL_DEPTH_M:
            depth_score = float(_SQUAT_W_DEPTH)
        elif depth >= _SQUAT_SHALLOW_DEPTH_M:
            depth_score = 0.0
        else:
            span = _SQUAT_SHALLOW_DEPTH_M - _SQUAT_PARALLEL_DEPTH_M
            depth_score = _SQUAT_W_DEPTH * (1.0 - (depth - _SQUAT_PARALLEL_DEPTH_M) / span)

        # Torso: zero penalty until the threshold, full penalty at 2x.
        torso_score = _SQUAT_W_TORSO * max(
            0.0,
            1.0 - self._rep.max_torso_lean / (_SQUAT_MAX_TORSO_LEAN_DEG * 2),
        )

        return int(round(depth_score + torso_score))

    def _rep_errors(self, t_ms: int) -> list[str]:
        """Rep-level coaching cues for the rep that just finished."""
        errs: list[str] = []
        if self._rep.min_depth_delta > _SQUAT_PARALLEL_DEPTH_M:
            errs.append("squat deeper — hit parallel")
        if self._rep.max_torso_lean > _SQUAT_MAX_TORSO_LEAN_DEG:
            errs.append("keep your chest up")
        if (
            self._rep.start_t_ms is not None
            and (t_ms - self._rep.start_t_ms) / 1000.0 < _SQUAT_MIN_REP_DURATION_S
        ):
            errs.append("slow down — control the descent")
        return errs

    def _merge_errors(self, torso_lean_deg: float) -> list[str]:
        """Fuse last-rep errors with live current-frame cues."""
        errors = list(self._last_errors)
        # Live torso-lean cue so the user can straighten up mid-rep.
        if self.phase != "standing" and torso_lean_deg > _SQUAT_MAX_TORSO_LEAN_DEG:
            msg = "keep your chest up"
            if msg not in errors:
                errors.append(msg)
        return errors

    # ------------------------------------------------------------------ #
    # Per-frame metrics
    # ------------------------------------------------------------------ #

    def _compute_metrics(self, pose: PoseFrame) -> dict[str, float]:
        """Extract per-frame angles observable from the squat sensor set.

        Both legs are measured so the dashboard can show them side-by-side,
        but under the symmetry assumption the two sides will match.
        """
        j = pose.joints

        left_knee = _hinge_angle(j["leftHip"], j["leftKnee"], j["leftAnkle"])
        right_knee = _hinge_angle(j["rightHip"], j["rightKnee"], j["rightAnkle"])

        # Hip flexion: interior angle between torso and thigh at the hip.
        # ~180° standing, closes as the user folds forward at the hip.
        left_hip_flex = _hinge_angle(j["chest"], j["leftHip"], j["leftKnee"])
        right_hip_flex = _hinge_angle(j["chest"], j["rightHip"], j["rightKnee"])

        # Torso lean from vertical.
        torso = _vec(j["chest"]) - _vec(j["hip"])
        torso_lean = _angle_from_axis(torso, _UP)

        # Signed depth: hip.y above knee.y is positive. Parallel = 0-ish,
        # below parallel = negative.
        left_depth = float(j["leftHip"][1] - j["leftKnee"][1])
        right_depth = float(j["rightHip"][1] - j["rightKnee"][1])

        return {
            "left_knee_flex_deg": left_knee,
            "right_knee_flex_deg": right_knee,
            "left_hip_flex_deg": left_hip_flex,
            "right_hip_flex_deg": right_hip_flex,
            "torso_lean_deg": torso_lean,
            "left_depth_delta_m": left_depth,
            "right_depth_delta_m": right_depth,
        }
