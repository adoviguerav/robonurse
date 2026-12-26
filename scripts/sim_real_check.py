"""Fit SO-101 sim-vs-real calibration and verify held-out poses against MuJoCo."""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

from robonurse.sim_bridge import (
    SimCalibrationMap,
    lerobot_to_mujoco_rad,
    load_sim_calibration,
    ordered_vector,
    save_sim_calibration,
    validate_mujoco_targets,
)
from robonurse.sim_calibration import (
    CalibrationSample,
    evaluate_heldout_poses,
    fit_sim_calibration,
)
from robonurse.so101_config import (
    ARM_JOINT_NAMES,
    JOINT_NAMES,
    USE_DEGREES,
    JointState,
    add_pos_suffix,
    load_safety_config,
    strip_pos_suffix,
)

DEFAULT_SCENE_PATH = Path("assets/robotstudio_so101/scene.xml")
DEFAULT_CALIBRATION_PATH = Path("configs/so101_sim_calibration.json")
DEFAULT_SAFETY_PATH = Path("configs/so101_safety.json")

# Calibration poses defined in MuJoCo radians (each arm joint spans >= 25 deg across the pair).
CALIBRATION_SIM_POSES_RAD: tuple[tuple[str, dict[str, float], str], ...] = (
    (
        "cal_neutral",
        {
            "shoulder_pan": 0.0,
            "shoulder_lift": 0.0,
            "elbow_flex": 0.0,
            "wrist_flex": 0.0,
            "wrist_roll": 0.0,
            "gripper": 0.0,
        },
        "Neutral pose: base centered, shoulder vertical, elbow ~90 deg forward, wrist straight, gripper closed.",
    ),
    (
        "cal_shifted",
        {
            "shoulder_pan": math.radians(25.0),
            "shoulder_lift": math.radians(25.0),
            "elbow_flex": math.radians(25.0),
            "wrist_flex": math.radians(25.0),
            "wrist_roll": math.radians(25.0),
            "gripper": 0.5,
        },
        "Shifted pose (+25 deg on every arm joint in MuJoCo positive direction, gripper half open).",
    ),
)

# Three disjoint held-out poses in calibrated LeRobot degrees (arm) and [0, 100] (gripper).
HELDOUT_VERIFY_POSES_LEROBOT: tuple[tuple[str, dict[str, float]], ...] = (
    (
        "verify_center_ready",
        {
            "shoulder_pan": 0.0,
            "shoulder_lift": -15.0,
            "elbow_flex": 25.0,
            "wrist_flex": 15.0,
            "wrist_roll": 0.0,
            "gripper": 40.0,
        },
    ),
    (
        "verify_left_reach",
        {
            "shoulder_pan": 20.0,
            "shoulder_lift": -10.0,
            "elbow_flex": 15.0,
            "wrist_flex": -10.0,
            "wrist_roll": -15.0,
            "gripper": 70.0,
        },
    ),
    (
        "verify_right_tuck",
        {
            "shoulder_pan": -20.0,
            "shoulder_lift": -20.0,
            "elbow_flex": 30.0,
            "wrist_flex": 10.0,
            "wrist_roll": 15.0,
            "gripper": 20.0,
        },
    ),
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Fit or verify SO-101 real-vs-MuJoCo joint angle calibration."
    )
    parser.add_argument("--follower-port", required=True, help="Serial port for SO-101 follower arm.")
    parser.add_argument("--follower-id", default="robonurse_follower", help="LeRobot follower calibration ID.")
    parser.add_argument(
        "--calibration-path",
        type=Path,
        default=DEFAULT_CALIBRATION_PATH,
        help="Path to save or load configs/so101_sim_calibration.json.",
    )
    parser.add_argument(
        "--safety-path",
        type=Path,
        default=DEFAULT_SAFETY_PATH,
        help="Path to measured configs/so101_safety.json.",
    )
    parser.add_argument(
        "--scene-path",
        type=Path,
        default=DEFAULT_SCENE_PATH,
        help="Path to MuJoCo SO-101 scene XML.",
    )
    parser.add_argument(
        "--mode",
        required=True,
        choices=("fit", "verify"),
        help="'fit' captures calibration poses; 'verify' checks 3 disjoint held-out poses.",
    )
    parser.add_argument(
        "--threshold-deg",
        type=float,
        default=3.0,
        help="Maximum allowed per-joint error in degrees during verify.",
    )
    parser.add_argument(
        "--settle-steps",
        type=int,
        default=300,
        help="MuJoCo simulation ticks to settle each target pose.",
    )
    parser.add_argument(
        "--ramp-hz",
        type=float,
        default=30.0,
        help="Command rate in Hz when ramping the real follower to a held-out pose.",
    )
    return parser.parse_args()


def _step_mujoco_to_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    target_rad: dict[str, float],
    settle_steps: int,
) -> dict[str, float]:
    """Validate MuJoCo targets, step simulation to settle, and return settled qpos in radians."""
    validate_mujoco_targets(target_rad, tolerance_rad=0.0)
    data.ctrl[:] = ordered_vector(target_rad)
    for step in range(settle_steps):
        mujoco.mj_step(model, data)
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            raise RuntimeError(f"Non-finite MuJoCo state at step {step}")
    return {joint: float(data.qpos[idx]) for idx, joint in enumerate(JOINT_NAMES)}


def _ramp_follower_to_pose(
    follower: SO101Follower,
    target_lerobot: dict[str, float],
    ramp_hz: float,
    max_ticks: int = 120,
    tolerance_deg: float = 1.0,
) -> dict[str, float]:
    """Command target_lerobot repeatedly under active safety clamping until the follower settles."""
    period_s = 1.0 / ramp_hz
    action = add_pos_suffix(target_lerobot)
    for _ in range(max_ticks):
        tick_start = time.perf_counter()
        follower.send_action(action)
        present = strip_pos_suffix(follower.get_observation())
        if all(abs(present[j] - target_lerobot[j]) <= tolerance_deg for j in ARM_JOINT_NAMES):
            break
        remaining = period_s - (time.perf_counter() - tick_start)
        if remaining > 0.0:
            time.sleep(remaining)
    # Brief pause so servo internal PID finishes settling before reading final angle.
    time.sleep(0.25)
    return strip_pos_suffix(follower.get_observation())


def _run_fit(follower: SO101Follower, calibration_path: Path) -> None:
    """Capture calibration poses with torque disabled and save fitted SimCalibrationMap."""
    follower.bus.disable_torque()
    samples: list[CalibrationSample] = []

    for pose_name, sim_rad, description in CALIBRATION_SIM_POSES_RAD:
        print(f"\n[{pose_name}] {description}")
        input("Move the follower arm by hand to match this pose, then press Enter to record...")
        real_deg = strip_pos_suffix(follower.get_observation())
        print("  Recorded real (deg):", {j: round(real_deg[j], 2) for j in ARM_JOINT_NAMES})
        samples.append(
            CalibrationSample(
                name=pose_name,
                real_deg=JointState.model_validate(real_deg),
                sim_rad=JointState.model_validate(sim_rad),
            )
        )

    calibration = fit_sim_calibration(samples)
    save_sim_calibration(calibration, calibration_path)
    print(f"\nSaved sim-vs-real calibration to {calibration_path}:")
    for joint in ARM_JOINT_NAMES:
        cal = calibration.arm[joint]
        print(f"  {joint:14s} | sign: {cal.sign:+d} | offset_deg: {cal.offset_deg:+7.3f}")


def _run_verify(
    follower: SO101Follower,
    calibration: SimCalibrationMap,
    scene_path: Path,
    threshold_deg: float,
    settle_steps: int,
    ramp_hz: float,
) -> bool:
    """Command 3 disjoint held-out poses to both real follower and MuJoCo and evaluate error."""
    if not scene_path.exists():
        raise FileNotFoundError(f"MuJoCo scene XML not found: {scene_path}")

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    # Explicitly zero state before stepping so simulation starts deterministically.
    data.qpos[:] = 0.0
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)

    heldout_real: list[tuple[str, dict[str, float]]] = []
    heldout_sim_rad: list[tuple[str, dict[str, float]]] = []

    input(
        "\nKeep the workspace clear. Press Enter to move the real follower through "
        f"{len(HELDOUT_VERIFY_POSES_LEROBOT)} safe held-out poses under safety clamping..."
    )
    for pose_name, target_lerobot in HELDOUT_VERIFY_POSES_LEROBOT:
        target_rad = lerobot_to_mujoco_rad(target_lerobot, calibration)
        validate_mujoco_targets(target_rad, tolerance_rad=0.0)

        print(f"\nExecuting held-out pose '{pose_name}'...")
        real_settled = _ramp_follower_to_pose(follower, target_lerobot, ramp_hz=ramp_hz)
        sim_settled = _step_mujoco_to_pose(model, data, target_rad, settle_steps=settle_steps)

        heldout_real.append((pose_name, real_settled))
        heldout_sim_rad.append((pose_name, sim_settled))

    cal_pose_names = [name for name, _, _ in CALIBRATION_SIM_POSES_RAD]
    report = evaluate_heldout_poses(
        heldout_real=heldout_real,
        heldout_sim_rad=heldout_sim_rad,
        calibration=calibration,
        calibration_pose_names=cal_pose_names,
        threshold_deg=threshold_deg,
    )

    print("\nSim-vs-real held-out verification report:")
    for pose in report.poses:
        errs = ", ".join(f"{j}: {pose.per_joint_error_deg[j]:.2f} deg" for j in ARM_JOINT_NAMES)
        print(f"  {pose.name:20s} | max: {pose.max_error_deg:5.2f} deg | {errs}")
    status = "PASSED" if report.passed else "FAILED"
    print(
        f"\nOverall max error: {report.max_error_deg:.2f} deg "
        f"(threshold < {report.threshold_deg:.2f} deg) -> {status}"
    )
    return report.passed


def main() -> None:
    args = parse_args()
    max_relative_target = (
        load_safety_config(args.safety_path).max_relative_target.as_dict()
        if args.mode == "verify"
        else None
    )

    # Explicit unit, safety cap, and disconnect settings keep hardware behavior safe and visible.
    follower_cfg = SO101FollowerConfig(
        port=args.follower_port,
        id=args.follower_id,
        use_degrees=USE_DEGREES,
        max_relative_target=max_relative_target,
        disable_torque_on_disconnect=True,
    )
    follower = SO101Follower(follower_cfg)

    print(f"Connecting to SO-101 follower on {args.follower_port} (use_degrees={USE_DEGREES})...")
    follower.connect(calibrate=False)

    passed = True
    try:
        if args.mode == "fit":
            _run_fit(follower, args.calibration_path)
        else:
            calibration = load_sim_calibration(args.calibration_path)
            passed = _run_verify(
                follower=follower,
                calibration=calibration,
                scene_path=args.scene_path,
                threshold_deg=args.threshold_deg,
                settle_steps=args.settle_steps,
                ramp_hz=args.ramp_hz,
            )
    finally:
        input("\nHold the follower arm with one hand (torque will disable on disconnect), then press Enter...")
        follower.disconnect()

    if not passed:
        sys.exit(1)


if __name__ == "__main__":
    main()
