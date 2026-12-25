"""Verify SO-101 config, unit/offset conversions, and safety clamping against MuJoCo."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from robonurse.sim_bridge import (
    DEFAULT_SIM_CALIBRATION,
    MUJOCO_CTRL_LIMITS_RAD,
    SimCalibrationMap,
    lerobot_to_mujoco_rad,
    mujoco_rad_to_lerobot,
    ordered_vector,
    validate_mujoco_targets,
)
from robonurse.so101_config import (
    ARM_JOINT_NAMES,
    GRIPPER_JOINT_NAME,
    JOINT_NAMES,
    PROVISIONAL_MAX_RELATIVE_TARGET,
    clamp_goal_position,
)

DEFAULT_SCENE_PATH = Path("assets/robotstudio_so101/scene.xml")
EXPECTED_TIMESTEP_S = 0.005

TEST_POSES: dict[str, dict[str, float]] = {
    "home_zero_closed": {
        "shoulder_pan": 0.0,
        "shoulder_lift": 0.0,
        "elbow_flex": 0.0,
        "wrist_flex": 0.0,
        "wrist_roll": 0.0,
        "gripper": 0.0,
    },
    "reach_ready_half_open": {
        "shoulder_pan": 0.0,
        "shoulder_lift": -15.0,
        "elbow_flex": 30.0,
        "wrist_flex": 20.0,
        "wrist_roll": 0.0,
        "gripper": 50.0,
    },
    "pan_left_open": {
        "shoulder_pan": 35.0,
        "shoulder_lift": -10.0,
        "elbow_flex": 25.0,
        "wrist_flex": 15.0,
        "wrist_roll": -20.0,
        "gripper": 100.0,
    },
}


@dataclass(frozen=True)
class PoseCheckSummary:
    """Verification metrics returned by run_pose_check."""

    poses_checked: int
    max_roundtrip_error_deg: float
    max_tracking_error_deg: float
    clamped_unsafe_lift_deg: float


def _verify_xml_contract(model: mujoco.MjModel) -> None:
    """Verify XML timestep, joint count, and joint/actuator ordering match JOINT_NAMES."""
    if not math.isclose(float(model.opt.timestep), EXPECTED_TIMESTEP_S, rel_tol=0.0, abs_tol=1e-9):
        raise RuntimeError(
            f"Expected MuJoCo timestep {EXPECTED_TIMESTEP_S} s, got {model.opt.timestep} s"
        )

    xml_joints = tuple(
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(model.njnt)
    )
    xml_actuators = tuple(
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(model.nu)
    )
    if xml_joints != JOINT_NAMES:
        raise RuntimeError(f"XML joint order {xml_joints} does not match {JOINT_NAMES}")
    if xml_actuators != JOINT_NAMES:
        raise RuntimeError(f"XML actuator order {xml_actuators} does not match {JOINT_NAMES}")
    if model.nq != len(JOINT_NAMES) or model.nu != len(JOINT_NAMES):
        raise RuntimeError(
            f"Expected nq=nu={len(JOINT_NAMES)}, got nq={model.nq}, nu={model.nu}"
        )
    for idx, joint in enumerate(JOINT_NAMES):
        xml_low = float(model.actuator_ctrlrange[idx, 0])
        xml_high = float(model.actuator_ctrlrange[idx, 1])
        cfg_low, cfg_high = MUJOCO_CTRL_LIMITS_RAD[joint]
        if not (
            math.isclose(xml_low, cfg_low, rel_tol=0.0, abs_tol=1e-5)
            and math.isclose(xml_high, cfg_high, rel_tol=0.0, abs_tol=1e-5)
        ):
            raise RuntimeError(
                f"XML ctrlrange for '{joint}' {(xml_low, xml_high)} does not match "
                f"MUJOCO_CTRL_LIMITS_RAD {(cfg_low, cfg_high)}"
            )


def _step_and_assert_finite(model: mujoco.MjModel, data: mujoco.MjData, steps: int) -> None:
    """Advance simulation by `steps` ticks while asserting finite state on every tick."""
    for step in range(steps):
        mujoco.mj_step(model, data)
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            raise RuntimeError(f"Non-finite MuJoCo state at step {step}")


def run_pose_check(
    scene_path: Path = DEFAULT_SCENE_PATH,
    calibration: SimCalibrationMap = DEFAULT_SIM_CALIBRATION,
    settle_steps: int = 300,
) -> PoseCheckSummary:
    """Load SO-101 scene, command 3 test poses, verify round-trip/tracking, and check safety clamp."""
    if not scene_path.exists():
        raise FileNotFoundError(f"MuJoCo scene XML not found: {scene_path}")
    if settle_steps <= 0:
        raise ValueError(f"settle_steps must be positive, got {settle_steps}")

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    _verify_xml_contract(model)
    data = mujoco.MjData(model)

    # Explicitly zero joint positions and actuator targets before stepping so physics
    # starts from a deterministic state regardless of XML or allocator defaults.
    data.qpos[:] = 0.0
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)

    max_roundtrip_error_deg = 0.0
    max_tracking_error_deg = 0.0

    for pose_name, target_lerobot in TEST_POSES.items():
        target_rad = lerobot_to_mujoco_rad(target_lerobot, calibration)
        # Strict 0.0 rad tolerance on commanded ctrl targets; we never command outside XML bounds.
        validate_mujoco_targets(target_rad, tolerance_rad=0.0)

        roundtrip_lerobot = mujoco_rad_to_lerobot(target_rad, calibration)
        for joint in ARM_JOINT_NAMES:
            max_roundtrip_error_deg = max(
                max_roundtrip_error_deg, abs(roundtrip_lerobot[joint] - target_lerobot[joint])
            )
        # Convert gripper [0, 100] mismatch into equivalent degrees for a common bound check.
        gripper_span_deg = math.degrees(calibration.gripper_max_rad - calibration.gripper_min_rad)
        gripper_rt_deg = (
            abs(roundtrip_lerobot[GRIPPER_JOINT_NAME] - target_lerobot[GRIPPER_JOINT_NAME])
            / 100.0
        ) * gripper_span_deg
        max_roundtrip_error_deg = max(max_roundtrip_error_deg, gripper_rt_deg)

        data.ctrl[:] = ordered_vector(target_rad)
        _step_and_assert_finite(model, data, settle_steps)

        reached_rad = {joint: float(data.qpos[idx]) for idx, joint in enumerate(JOINT_NAMES)}
        # Allow 1e-3 rad (~0.06 deg) on settled qpos for MuJoCo's soft constraint solver at ctrlrange edges.
        validate_mujoco_targets(reached_rad, tolerance_rad=1e-3)

        for joint in JOINT_NAMES:
            err_deg = abs(math.degrees(reached_rad[joint] - target_rad[joint]))
            max_tracking_error_deg = max(max_tracking_error_deg, err_deg)

    # Unsafe-jump check: reset MuJoCo state (including velocities) cleanly to present_pos
    # in calibration space, command an unsafe 0 -> 90 deg shoulder_lift jump, clamp it
    # with the per-step safety limit, validate bounds, and step 50 ticks cleanly.
    mujoco.mj_resetData(model, data)
    present_pos = {joint: 0.0 for joint in JOINT_NAMES}
    present_rad = lerobot_to_mujoco_rad(present_pos, calibration)
    present_vec = ordered_vector(present_rad)
    data.qpos[:] = present_vec
    data.ctrl[:] = present_vec
    mujoco.mj_forward(model, data)

    unsafe_goal = {**present_pos, "shoulder_lift": 90.0}
    clamped_goal = clamp_goal_position(unsafe_goal, present_pos, PROVISIONAL_MAX_RELATIVE_TARGET)
    clamped_rad = lerobot_to_mujoco_rad(clamped_goal, calibration)
    validate_mujoco_targets(clamped_rad, tolerance_rad=0.0)

    data.ctrl[:] = ordered_vector(clamped_rad)
    _step_and_assert_finite(model, data, 50)

    settled_unsafe_rad = {joint: float(data.qpos[idx]) for idx, joint in enumerate(JOINT_NAMES)}
    validate_mujoco_targets(settled_unsafe_rad, tolerance_rad=1e-3)

    return PoseCheckSummary(
        poses_checked=len(TEST_POSES),
        max_roundtrip_error_deg=max_roundtrip_error_deg,
        max_tracking_error_deg=max_tracking_error_deg,
        clamped_unsafe_lift_deg=clamped_goal["shoulder_lift"],
    )


def main() -> None:
    summary = run_pose_check(DEFAULT_SCENE_PATH, settle_steps=300)
    print(f"Checked {summary.poses_checked} poses on {DEFAULT_SCENE_PATH}.")
    print(f"Max round-trip error: {summary.max_roundtrip_error_deg:.6e} deg")
    print(f"Max settled tracking error: {summary.max_tracking_error_deg:.4f} deg")
    print(f"Clamped unsafe shoulder_lift (0 -> 90 deg): {summary.clamped_unsafe_lift_deg:.2f} deg")


if __name__ == "__main__":
    main()
