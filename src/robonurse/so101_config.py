"""Shared SO-101 joint contract and per-step safety clamping (real arm and simulation)."""

from __future__ import annotations

from collections.abc import Mapping

from lerobot.robots.utils import ensure_safe_goal_position
from pydantic import BaseModel, ConfigDict, FiniteFloat, TypeAdapter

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

_NON_NEGATIVE_FLOAT = TypeAdapter(FiniteFloat)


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
        scalar_limit = float(_NON_NEGATIVE_FLOAT.validate_python(max_relative_target, strict=True))
        if scalar_limit < 0.0:
            raise ValueError(f"max_relative_target must be >= 0, got {scalar_limit}")
        target_cap = scalar_limit

    goal_present_pairs = {
        joint: (goal_checked[joint], present_checked[joint]) for joint in JOINT_NAMES
    }
    return ensure_safe_goal_position(goal_present_pairs, target_cap)
