"""Shared SO-101 joint contract and per-step safety clamping (real arm and simulation)."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from pathlib import Path

from lerobot.robots.utils import ensure_safe_goal_position
from pydantic import BaseModel, ConfigDict, FiniteFloat, TypeAdapter, model_validator

# Explicit unit setting: LeRobot uses degrees for the 5 arm joints and [0, 100]
# percent for the gripper. Keeping this explicit prevents silent unit drift
# across LeRobot upgrades or normalized [-100, 100] datasets.
USE_DEGREES: bool = True

# Canonical joint order matching the SO-101 kinematic chain and MuJoCo XML.
ARM_JOINT_NAMES: tuple[str, ...] = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
)
GRIPPER_JOINT_NAME: str = "gripper"
JOINT_NAMES: tuple[str, ...] = (*ARM_JOINT_NAMES, GRIPPER_JOINT_NAME)

# Conservative initial per-step jump limits (deg/step for arm joints, %/step for
# the [0, 100] gripper). Update once real manual teleop deltas are measured.
PROVISIONAL_MAX_RELATIVE_TARGET: dict[str, float] = {
    **{joint: 10.0 for joint in ARM_JOINT_NAMES},
    GRIPPER_JOINT_NAME: 15.0,
}

_FINITE_FLOAT = TypeAdapter(FiniteFloat)


class JointState(BaseModel):
    """Strict 6-DOF joint mapping with finite numeric values (rejects bool/str/NaN/Inf)."""

    model_config = ConfigDict(strict=True, extra="forbid", frozen=True)

    shoulder_pan: FiniteFloat
    shoulder_lift: FiniteFloat
    elbow_flex: FiniteFloat
    wrist_flex: FiniteFloat
    wrist_roll: FiniteFloat
    gripper: FiniteFloat

    def as_dict(self) -> dict[str, float]:
        return {joint: float(getattr(self, joint)) for joint in JOINT_NAMES}


def validate_joint_mapping(values: Mapping[str, float], name: str = "joints") -> dict[str, float]:
    """Verify exact SO-101 joint keys and finite numeric values via Pydantic."""
    try:
        return JointState.model_validate(dict(values)).as_dict()
    except ValueError as exc:
        raise ValueError(f"Invalid {name} joint mapping: {exc}") from exc


def clamp_goal_position(
    goal_pos: Mapping[str, float],
    present_pos: Mapping[str, float],
    max_relative_target: float | Mapping[str, float] = PROVISIONAL_MAX_RELATIVE_TARGET,
) -> dict[str, float]:
    """Clamp per-step joint deltas relative to present_pos using LeRobot's safety helper."""
    goal_checked = validate_joint_mapping(goal_pos, "goal_pos")
    present_checked = validate_joint_mapping(present_pos, "present_pos")

    if isinstance(max_relative_target, Mapping):
        target_cap: float | dict[str, float] = validate_joint_mapping(
            max_relative_target, "max_relative_target"
        )
        if any(limit < 0.0 for limit in target_cap.values()):
            raise ValueError(f"max_relative_target values must be >= 0, got {target_cap}")
    else:
        scalar_limit = float(_FINITE_FLOAT.validate_python(max_relative_target, strict=True))
        if scalar_limit < 0.0:
            raise ValueError(f"max_relative_target must be >= 0, got {scalar_limit}")
        target_cap = scalar_limit

    goal_present_pairs = {
        joint: (goal_checked[joint], present_checked[joint]) for joint in JOINT_NAMES
    }
    return ensure_safe_goal_position(goal_present_pairs, target_cap)


class SafetyConfig(BaseModel):
    """Measured per-step teleop delta statistics and active safety caps for one physical arm."""

    model_config = ConfigDict(strict=True, extra="forbid", frozen=True)

    max_relative_target: JointState
    measured_p99_delta: JointState
    measured_max_delta: JointState
    margin_factor: FiniteFloat

    @model_validator(mode="after")
    def _validate_bounds(self) -> SafetyConfig:
        if self.margin_factor < 1.0:
            raise ValueError(f"margin_factor must be >= 1.0, got {self.margin_factor}")
        for field_name in ("max_relative_target", "measured_p99_delta", "measured_max_delta"):
            values = getattr(self, field_name).as_dict()
            if any(v < 0.0 for v in values.values()):
                raise ValueError(f"{field_name} values must be >= 0, got {values}")
        return self


def save_safety_config(config: SafetyConfig, path: Path) -> None:
    """Persist validated safety limits to JSON."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(config.model_dump_json(indent=2) + "\n", encoding="utf-8")


def load_safety_config(path: Path) -> SafetyConfig:
    """Load and strictly validate safety limits from JSON."""
    return SafetyConfig.model_validate_json(path.read_text(encoding="utf-8"))


def strip_pos_suffix(mapping: Mapping[str, object]) -> dict[str, float]:
    """Extract the 6 '<joint>.pos' keys from a LeRobot observation dict, ignoring extra keys."""
    missing = [f"{joint}.pos" for joint in JOINT_NAMES if f"{joint}.pos" not in mapping]
    if missing:
        raise ValueError(f"Missing required joint observation keys: {missing}")
    raw = {joint: mapping[f"{joint}.pos"] for joint in JOINT_NAMES}
    return validate_joint_mapping(raw, "observation")  # type: ignore[arg-type]


def add_pos_suffix(mapping: Mapping[str, float]) -> dict[str, float]:
    """Convert a clean 6-joint mapping into LeRobot's '<joint>.pos' action dict format."""
    checked = validate_joint_mapping(mapping, "action")
    return {f"{joint}.pos": value for joint, value in checked.items()}


def _percentile(values: Sequence[float], q: float) -> float:
    """Linear-interpolated percentile in [0, 100] over a non-empty sequence."""
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    pos = (q / 100.0) * (len(ordered) - 1)
    low = int(pos)
    high = min(low + 1, len(ordered) - 1)
    frac = pos - low
    return ordered[low] + frac * (ordered[high] - ordered[low])


def compute_teleop_deltas(
    trajectory: Sequence[Mapping[str, float]],
    margin_factor: float = 1.25,
    min_cap_deg: float = 5.0,
) -> SafetyConfig:
    """Compute per-joint step deltas from a teleop trajectory and derive max_relative_target."""
    if len(trajectory) < 2:
        raise ValueError(f"trajectory must contain at least 2 frames, got {len(trajectory)}")
    margin = float(_FINITE_FLOAT.validate_python(margin_factor, strict=True))
    if margin < 1.0:
        raise ValueError(f"margin_factor must be >= 1.0, got {margin}")
    min_cap = float(_FINITE_FLOAT.validate_python(min_cap_deg, strict=True))
    if min_cap <= 0.0:
        raise ValueError(f"min_cap_deg must be > 0.0, got {min_cap}")

    frames = [validate_joint_mapping(frame, f"trajectory[{idx}]") for idx, frame in enumerate(trajectory)]

    p99_map: dict[str, float] = {}
    max_map: dict[str, float] = {}
    cap_map: dict[str, float] = {}
    for joint in JOINT_NAMES:
        deltas = [abs(frames[i][joint] - frames[i - 1][joint]) for i in range(1, len(frames))]
        joint_p99 = _percentile(deltas, 99.0)
        joint_max = max(deltas)
        p99_map[joint] = round(joint_p99, 4)
        max_map[joint] = round(joint_max, 4)
        cap_map[joint] = max(min_cap, round(joint_max * margin, 2))

    return SafetyConfig(
        max_relative_target=JointState.model_validate(cap_map),
        measured_p99_delta=JointState.model_validate(p99_map),
        measured_max_delta=JointState.model_validate(max_map),
        margin_factor=margin,
    )
