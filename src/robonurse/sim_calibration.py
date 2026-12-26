"""Pure-math affine sim-to-real calibration fitting and held-out pose verification."""

from __future__ import annotations

import math
from collections.abc import Collection, Mapping, Sequence

from pydantic import BaseModel, ConfigDict, FiniteFloat, TypeAdapter

from robonurse.sim_bridge import (
    MUJOCO_CTRL_LIMITS_RAD,
    JointSimCalibration,
    SimCalibrationMap,
    mujoco_rad_to_lerobot,
)
from robonurse.so101_config import (
    ARM_JOINT_NAMES,
    GRIPPER_JOINT_NAME,
    JointState,
    validate_joint_mapping,
)

_FINITE_FLOAT = TypeAdapter(FiniteFloat)


class CalibrationSample(BaseModel):
    """Paired real-arm degrees and simulated MuJoCo radians for one calibration pose."""

    model_config = ConfigDict(strict=True, extra="forbid", frozen=True)

    name: str
    real_deg: JointState
    sim_rad: JointState


class PoseComparison(BaseModel):
    """Per-joint absolute error between real and simulated arm angles on one held-out pose."""

    model_config = ConfigDict(strict=True, extra="forbid", frozen=True)

    name: str
    per_joint_error_deg: dict[str, FiniteFloat]
    max_error_deg: FiniteFloat


class SimRealReport(BaseModel):
    """Aggregate sim-vs-real verification result across disjoint held-out poses."""

    model_config = ConfigDict(strict=True, extra="forbid", frozen=True)

    poses: list[PoseComparison]
    per_joint_max_error_deg: dict[str, FiniteFloat]
    max_error_deg: FiniteFloat
    threshold_deg: FiniteFloat
    passed: bool


def fit_sim_calibration(
    samples: Sequence[CalibrationSample],
    min_span_deg: float = 15.0,
) -> SimCalibrationMap:
    """Fit per-joint sign in {-1, +1} and offset_deg from paired real/sim calibration poses."""
    if len(samples) < 2:
        raise ValueError(f"At least 2 calibration samples are required, got {len(samples)}")
    span_floor = float(_FINITE_FLOAT.validate_python(min_span_deg, strict=True))
    if span_floor <= 0.0:
        raise ValueError(f"min_span_deg must be > 0.0, got {span_floor}")

    arm_cal: dict[str, JointSimCalibration] = {}
    for joint in ARM_JOINT_NAMES:
        real_vals = [float(getattr(sample.real_deg, joint)) for sample in samples]
        sim_deg_vals = [math.degrees(float(getattr(sample.sim_rad, joint))) for sample in samples]

        span = max(real_vals) - min(real_vals)
        if span < span_floor:
            raise ValueError(
                f"Calibration span for '{joint}' is {span:.2f} deg, below required {span_floor:.2f} deg"
            )

        best_sign = 1
        best_offset = 0.0
        best_mse = math.inf
        for candidate_sign in (1, -1):
            offset = sum(s - candidate_sign * r for r, s in zip(real_vals, sim_deg_vals, strict=True)) / len(
                samples
            )
            mse = sum(
                (s - (candidate_sign * r + offset)) ** 2
                for r, s in zip(real_vals, sim_deg_vals, strict=True)
            ) / len(samples)
            if mse < best_mse:
                best_mse = mse
                best_sign = candidate_sign
                best_offset = offset

        arm_cal[joint] = JointSimCalibration(sign=best_sign, offset_deg=round(best_offset, 6))

    gripper_min, gripper_max = MUJOCO_CTRL_LIMITS_RAD[GRIPPER_JOINT_NAME]
    return SimCalibrationMap(
        arm=arm_cal,
        gripper_min_rad=gripper_min,
        gripper_max_rad=gripper_max,
    )


def evaluate_heldout_poses(
    heldout_real: Sequence[tuple[str, Mapping[str, float]]],
    heldout_sim_rad: Sequence[tuple[str, Mapping[str, float]]],
    calibration: SimCalibrationMap,
    calibration_pose_names: Collection[str],
    threshold_deg: float = 3.0,
) -> SimRealReport:
    """Compare real vs simulated arm angles on >= 3 disjoint held-out poses."""
    if len(heldout_real) < 3:
        raise ValueError(f"At least 3 held-out poses are required, got {len(heldout_real)}")
    if len(heldout_real) != len(heldout_sim_rad):
        raise ValueError(
            f"heldout_real ({len(heldout_real)}) and heldout_sim_rad ({len(heldout_sim_rad)}) "
            "must have the same length"
        )
    limit = float(_FINITE_FLOAT.validate_python(threshold_deg, strict=True))
    if limit <= 0.0:
        raise ValueError(f"threshold_deg must be > 0.0, got {limit}")

    cal_names = set(calibration_pose_names)
    seen_names: set[str] = set()
    pose_comparisons: list[PoseComparison] = []
    per_joint_max: dict[str, float] = {joint: 0.0 for joint in ARM_JOINT_NAMES}

    for (real_name, real_map), (sim_name, sim_map) in zip(heldout_real, heldout_sim_rad, strict=True):
        if real_name != sim_name:
            raise ValueError(f"Mismatched held-out pose names: real={real_name!r}, sim={sim_name!r}")
        if real_name in cal_names:
            raise ValueError(f"Held-out pose {real_name!r} overlaps with calibration poses")
        if real_name in seen_names:
            raise ValueError(f"Duplicate held-out pose name: {real_name!r}")
        seen_names.add(real_name)

        real_checked = validate_joint_mapping(real_map, f"heldout_real[{real_name}]")
        sim_checked = validate_joint_mapping(sim_map, f"heldout_sim_rad[{sim_name}]")
        sim_in_lerobot_deg = mujoco_rad_to_lerobot(sim_checked, calibration)

        errors: dict[str, float] = {}
        for joint in ARM_JOINT_NAMES:
            err = abs(real_checked[joint] - sim_in_lerobot_deg[joint])
            errors[joint] = round(err, 4)
            per_joint_max[joint] = max(per_joint_max[joint], err)

        pose_comparisons.append(
            PoseComparison(
                name=real_name,
                per_joint_error_deg=errors,
                max_error_deg=round(max(errors.values()), 4),
            )
        )

    overall_max = max(per_joint_max.values())
    return SimRealReport(
        poses=pose_comparisons,
        per_joint_max_error_deg={joint: round(val, 4) for joint, val in per_joint_max.items()},
        max_error_deg=round(overall_max, 4),
        threshold_deg=limit,
        passed=overall_max < limit,
    )
