"""Unit tests for sim-vs-real calibration fitting and held-out pose verification."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from robonurse.sim_bridge import (
    JointSimCalibration,
    SimCalibrationMap,
    lerobot_to_mujoco_rad,
    load_sim_calibration,
    save_sim_calibration,
)
from robonurse.sim_calibration import (
    CalibrationSample,
    evaluate_heldout_poses,
    fit_sim_calibration,
)
from robonurse.so101_config import ARM_JOINT_NAMES, JointState


def _make_pose(values: dict[str, float]) -> dict[str, float]:
    return {
        "shoulder_pan": 0.0,
        "shoulder_lift": 0.0,
        "elbow_flex": 0.0,
        "wrist_flex": 0.0,
        "wrist_roll": 0.0,
        "gripper": 50.0,
        **values,
    }


def test_fit_sim_calibration_recovers_sign_and_offset(tmp_path: Path) -> None:
    true_cal = SimCalibrationMap(
        arm={
            "shoulder_pan": JointSimCalibration(sign=1, offset_deg=-5.25),
            "shoulder_lift": JointSimCalibration(sign=-1, offset_deg=22.5),
            "elbow_flex": JointSimCalibration(sign=1, offset_deg=12.0),
            "wrist_flex": JointSimCalibration(sign=-1, offset_deg=-8.75),
            "wrist_roll": JointSimCalibration(sign=1, offset_deg=3.5),
        }
    )

    real_poses = [
        ("cal_a", _make_pose({"shoulder_pan": -15.0, "shoulder_lift": -10.0, "elbow_flex": 0.0, "wrist_flex": -12.0, "wrist_roll": -20.0})),
        ("cal_b", _make_pose({"shoulder_pan": 15.0, "shoulder_lift": 20.0, "elbow_flex": 25.0, "wrist_flex": 18.0, "wrist_roll": 15.0})),
        ("cal_c", _make_pose({"shoulder_pan": 5.0, "shoulder_lift": 5.0, "elbow_flex": 12.0, "wrist_flex": 4.0, "wrist_roll": 0.0})),
    ]
    samples = [
        CalibrationSample(
            name=name,
            real_deg=JointState.model_validate(pose),
            sim_rad=JointState.model_validate(lerobot_to_mujoco_rad(pose, true_cal)),
        )
        for name, pose in real_poses
    ]

    fitted = fit_sim_calibration(samples)
    for joint in ARM_JOINT_NAMES:
        assert fitted.arm[joint].sign == true_cal.arm[joint].sign
        assert abs(fitted.arm[joint].offset_deg - true_cal.arm[joint].offset_deg) < 1e-6

    out_path = tmp_path / "configs" / "so101_sim_calibration.json"
    save_sim_calibration(fitted, out_path)
    reloaded = load_sim_calibration(out_path)
    assert reloaded == fitted


def test_fit_sim_calibration_rejects_degenerate_span() -> None:
    base_pose = _make_pose({})
    almost_same_pose = _make_pose(
        {
            "shoulder_pan": 20.0,
            "shoulder_lift": 20.0,
            "elbow_flex": 5.0,  # Below default 15 deg span.
            "wrist_flex": 20.0,
            "wrist_roll": 20.0,
        }
    )
    samples = [
        CalibrationSample(
            name="cal_1",
            real_deg=JointState.model_validate(base_pose),
            sim_rad=JointState.model_validate(lerobot_to_mujoco_rad(base_pose)),
        ),
        CalibrationSample(
            name="cal_2",
            real_deg=JointState.model_validate(almost_same_pose),
            sim_rad=JointState.model_validate(lerobot_to_mujoco_rad(almost_same_pose)),
        ),
    ]
    with pytest.raises(ValueError, match="elbow_flex"):
        fit_sim_calibration(samples)


def test_evaluate_heldout_poses_pass_fail_and_circular_guard() -> None:
    cal = SimCalibrationMap(
        arm={
            "shoulder_pan": JointSimCalibration(sign=1, offset_deg=2.0),
            "shoulder_lift": JointSimCalibration(sign=-1, offset_deg=10.0),
            "elbow_flex": JointSimCalibration(sign=1, offset_deg=-4.0),
            "wrist_flex": JointSimCalibration(sign=1, offset_deg=0.0),
            "wrist_roll": JointSimCalibration(sign=-1, offset_deg=5.0),
        }
    )

    real_poses = [
        ("verify_1", _make_pose({"shoulder_pan": 10.0, "shoulder_lift": -5.0, "elbow_flex": 15.0})),
        ("verify_2", _make_pose({"shoulder_pan": -15.0, "shoulder_lift": 10.0, "wrist_flex": 20.0})),
        ("verify_3", _make_pose({"elbow_flex": -10.0, "wrist_roll": 18.0})),
    ]

    # Add 1.5 deg realistic error -> must PASS (< 3.0 deg).
    sim_pass = [
        (name, lerobot_to_mujoco_rad({**pose, "elbow_flex": pose["elbow_flex"] + 1.5}, cal))
        for name, pose in real_poses
    ]
    report_pass = evaluate_heldout_poses(
        heldout_real=real_poses,
        heldout_sim_rad=sim_pass,
        calibration=cal,
        calibration_pose_names=("cal_neutral", "cal_shifted"),
        threshold_deg=3.0,
    )
    assert report_pass.passed is True
    assert math.isclose(report_pass.max_error_deg, 1.5, abs_tol=1e-3)

    # Inject 3.2 deg error on one joint -> must FAIL (>= 3.0 deg).
    sim_fail = list(sim_pass)
    name_2, pose_2 = real_poses[1]
    sim_fail[1] = (
        name_2,
        lerobot_to_mujoco_rad({**pose_2, "wrist_flex": pose_2["wrist_flex"] + 3.2}, cal),
    )
    report_fail = evaluate_heldout_poses(
        heldout_real=real_poses,
        heldout_sim_rad=sim_fail,
        calibration=cal,
        calibration_pose_names=("cal_neutral", "cal_shifted"),
        threshold_deg=3.0,
    )
    assert report_fail.passed is False
    assert math.isclose(report_fail.max_error_deg, 3.2, abs_tol=1e-3)

    # Reusing a calibration pose name -> circular check raises ValueError.
    with pytest.raises(ValueError, match="overlaps"):
        evaluate_heldout_poses(
            heldout_real=[("cal_neutral", real_poses[0][1]), real_poses[1], real_poses[2]],
            heldout_sim_rad=[("cal_neutral", sim_pass[0][1]), sim_pass[1], sim_pass[2]],
            calibration=cal,
            calibration_pose_names=("cal_neutral", "cal_shifted"),
        )
