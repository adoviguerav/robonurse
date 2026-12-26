"""Simulation-only bridge between LeRobot units (deg / [0, 100]) and MuJoCo radians."""

from __future__ import annotations

import math
from collections.abc import Mapping
from pathlib import Path
from typing import Literal

from pydantic import (
    BaseModel,
    ConfigDict,
    Field,
    FiniteFloat,
    TypeAdapter,
    field_validator,
    model_validator,
)

from robonurse.so101_config import (
    ARM_JOINT_NAMES,
    GRIPPER_JOINT_NAME,
    JOINT_NAMES,
    validate_joint_mapping,
)

# Exact <actuator><position ctrlrange="..."/> bounds from assets/robotstudio_so101/so101.xml.
MUJOCO_CTRL_LIMITS_RAD: dict[str, tuple[float, float]] = {
    "shoulder_pan": (-1.91986, 1.91986),
    "shoulder_lift": (-1.74533, 1.74533),
    "elbow_flex": (-1.69, 1.69),
    "wrist_flex": (-1.65806, 1.65806),
    "wrist_roll": (-2.74385, 2.84121),
    "gripper": (-0.17453, 1.74533),
}

_FINITE_FLOAT = TypeAdapter(FiniteFloat)
_LIMIT_PAIR_ADAPTER = TypeAdapter(tuple[FiniteFloat, FiniteFloat])


class JointSimCalibration(BaseModel):
    """Affine alignment between calibrated LeRobot degrees and MuJoCo radians for one arm joint."""

    model_config = ConfigDict(strict=True, extra="forbid", frozen=True)

    sign: Literal[-1, 1] = 1
    offset_deg: FiniteFloat = 0.0

    @field_validator("sign", mode="before")
    @classmethod
    def _require_strict_int_sign(cls, value: object) -> object:
        # In Python True == 1 and 1.0 == 1, so Literal[-1, 1] alone accepts bool/float.
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"sign must be int -1 or 1, got {value!r}")
        return value


class SimCalibrationMap(BaseModel):
    """Per-joint mapping between LeRobot units (deg / [0, 100]) and MuJoCo radians."""

    model_config = ConfigDict(strict=True, extra="forbid", frozen=True)

    arm: dict[str, JointSimCalibration] = Field(
        default_factory=lambda: {joint: JointSimCalibration() for joint in ARM_JOINT_NAMES}
    )
    gripper_min_rad: FiniteFloat = MUJOCO_CTRL_LIMITS_RAD[GRIPPER_JOINT_NAME][0]
    gripper_max_rad: FiniteFloat = MUJOCO_CTRL_LIMITS_RAD[GRIPPER_JOINT_NAME][1]

    @model_validator(mode="after")
    def _validate_structure(self) -> SimCalibrationMap:
        if set(self.arm) != set(ARM_JOINT_NAMES):
            raise ValueError(f"SimCalibrationMap.arm must have exact keys {ARM_JOINT_NAMES}")
        if self.gripper_max_rad <= self.gripper_min_rad:
            raise ValueError(
                f"gripper_max_rad ({self.gripper_max_rad}) must exceed gripper_min_rad ({self.gripper_min_rad})"
            )
        return self


DEFAULT_SIM_CALIBRATION = SimCalibrationMap()


def save_sim_calibration(calibration: SimCalibrationMap, path: Path) -> None:
    """Persist a validated SimCalibrationMap to JSON."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(calibration.model_dump_json(indent=2) + "\n", encoding="utf-8")


def load_sim_calibration(path: Path) -> SimCalibrationMap:
    """Load and strictly validate a SimCalibrationMap from JSON."""
    return SimCalibrationMap.model_validate_json(path.read_text(encoding="utf-8"))


def lerobot_to_mujoco_rad(
    pose_lerobot: Mapping[str, float],
    calibration: SimCalibrationMap = DEFAULT_SIM_CALIBRATION,
) -> dict[str, float]:
    """Convert LeRobot joint targets (arm deg, gripper [0, 100]) to MuJoCo radians."""
    checked = validate_joint_mapping(pose_lerobot, "pose_lerobot")
    gripper_pct = checked[GRIPPER_JOINT_NAME]
    if gripper_pct < 0.0 or gripper_pct > 100.0:
        raise ValueError(f"Gripper target {gripper_pct} is outside [0.0, 100.0]")

    q_rad: dict[str, float] = {}
    for joint in ARM_JOINT_NAMES:
        cal = calibration.arm[joint]
        q_rad[joint] = math.radians(cal.sign * checked[joint] + cal.offset_deg)

    # Return exact endpoints at 0% and 100% to avoid floating-point overshoot past ctrlrange.
    if gripper_pct == 0.0:
        q_rad[GRIPPER_JOINT_NAME] = float(calibration.gripper_min_rad)
    elif gripper_pct == 100.0:
        q_rad[GRIPPER_JOINT_NAME] = float(calibration.gripper_max_rad)
    else:
        gripper_span = calibration.gripper_max_rad - calibration.gripper_min_rad
        q_rad[GRIPPER_JOINT_NAME] = float(
            calibration.gripper_min_rad + (gripper_pct / 100.0) * gripper_span
        )
    return q_rad


def mujoco_rad_to_lerobot(
    q_rad: Mapping[str, float],
    calibration: SimCalibrationMap = DEFAULT_SIM_CALIBRATION,
) -> dict[str, float]:
    """Convert MuJoCo joint angles (rad) back to LeRobot units (arm deg, gripper [0, 100])."""
    checked = validate_joint_mapping(q_rad, "q_rad")
    pose_lerobot: dict[str, float] = {}

    for joint in ARM_JOINT_NAMES:
        cal = calibration.arm[joint]
        # sign is +/-1 so sign == 1/sign, avoiding division.
        pose_lerobot[joint] = cal.sign * (math.degrees(checked[joint]) - cal.offset_deg)

    gripper_span = calibration.gripper_max_rad - calibration.gripper_min_rad
    pose_lerobot[GRIPPER_JOINT_NAME] = (
        100.0 * (checked[GRIPPER_JOINT_NAME] - calibration.gripper_min_rad) / gripper_span
    )
    return pose_lerobot


def validate_mujoco_targets(
    q_rad: Mapping[str, float],
    limits_rad: Mapping[str, tuple[float, float]] = MUJOCO_CTRL_LIMITS_RAD,
    tolerance_rad: float = 0.0,
) -> None:
    """Ensure every joint radian value lies within [low - tolerance_rad, high + tolerance_rad]."""
    tol = float(_FINITE_FLOAT.validate_python(tolerance_rad, strict=True))
    if tol < 0.0:
        raise ValueError(f"tolerance_rad must be >= 0, got {tol}")

    checked = validate_joint_mapping(q_rad, "q_rad")
    if set(limits_rad) != set(JOINT_NAMES):
        raise ValueError(f"limits_rad must have exact keys {JOINT_NAMES}")

    for joint in JOINT_NAMES:
        low, high = _LIMIT_PAIR_ADAPTER.validate_python(limits_rad[joint], strict=True)
        if low > high:
            raise ValueError(f"limits_rad['{joint}'] must satisfy low <= high, got {(low, high)}")
        val = checked[joint]
        if val < low - tol or val > high + tol:
            raise ValueError(
                f"Joint '{joint}' target {val:.6f} rad outside limits [{low}, {high}] "
                f"(tolerance={tol})"
            )


def ordered_vector(values: Mapping[str, float]) -> list[float]:
    """Pack a joint-name mapping into a list ordered by JOINT_NAMES for MuJoCo qpos/ctrl."""
    checked = validate_joint_mapping(values, "values")
    return [checked[joint] for joint in JOINT_NAMES]
