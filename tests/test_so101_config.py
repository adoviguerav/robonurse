import math

import mujoco
import pytest

from robonurse.sim_bridge import (
    MUJOCO_CTRL_LIMITS_RAD,
    JointSimCalibration,
    SimCalibrationMap,
    lerobot_to_mujoco_rad,
    mujoco_rad_to_lerobot,
    validate_mujoco_targets,
)
from robonurse.so101_config import (
    ARM_JOINT_NAMES,
    GRIPPER_JOINT_NAME,
    JOINT_NAMES,
    PROVISIONAL_MAX_RELATIVE_TARGET,
    USE_DEGREES,
    clamp_goal_position,
)
from scripts.sim_pose_check import DEFAULT_SCENE_PATH, run_pose_check


def test_config_uses_degrees_and_matches_so101_xml_limits() -> None:
    assert USE_DEGREES is True
    model = mujoco.MjModel.from_xml_path(str(DEFAULT_SCENE_PATH))
    xml_actuators = tuple(
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(model.nu)
    )
    assert xml_actuators == JOINT_NAMES

    for idx, name in enumerate(JOINT_NAMES):
        xml_low = float(model.actuator_ctrlrange[idx, 0])
        xml_high = float(model.actuator_ctrlrange[idx, 1])
        cfg_low, cfg_high = MUJOCO_CTRL_LIMITS_RAD[name]
        assert cfg_low == pytest.approx(xml_low, abs=1e-5)
        assert cfg_high == pytest.approx(xml_high, abs=1e-5)


def test_roundtrip_conversion_accuracy_with_sign_and_offset() -> None:
    calibration = SimCalibrationMap(
        arm={
            "shoulder_pan": JointSimCalibration(sign=-1, offset_deg=4.5),
            "shoulder_lift": JointSimCalibration(sign=1, offset_deg=-3.25),
            "elbow_flex": JointSimCalibration(sign=-1, offset_deg=1.75),
            "wrist_flex": JointSimCalibration(sign=1, offset_deg=0.0),
            "wrist_roll": JointSimCalibration(sign=-1, offset_deg=-12.0),
        }
    )
    pose = {
        "shoulder_pan": 22.5,
        "shoulder_lift": -31.2,
        "elbow_flex": 40.0,
        "wrist_flex": -18.75,
        "wrist_roll": 55.3,
        "gripper": 62.5,
    }

    q_rad = lerobot_to_mujoco_rad(pose, calibration)
    # Explicit forward checks ensure matching inverse bugs (e.g. sign*(deg+offset)) cannot pass.
    assert q_rad["shoulder_pan"] == pytest.approx(math.radians(-1 * 22.5 + 4.5), abs=1e-12)
    assert q_rad["gripper"] == pytest.approx(
        calibration.gripper_min_rad
        + 0.625 * (calibration.gripper_max_rad - calibration.gripper_min_rad),
        abs=1e-12,
    )
    roundtrip = mujoco_rad_to_lerobot(q_rad, calibration)

    for joint in ARM_JOINT_NAMES:
        assert abs(roundtrip[joint] - pose[joint]) < 0.01
    assert abs(roundtrip[GRIPPER_JOINT_NAME] - pose[GRIPPER_JOINT_NAME]) < 0.01


def test_invalid_inputs_rejected() -> None:
    valid_rad = {name: 0.0 for name in JOINT_NAMES}
    validate_mujoco_targets(valid_rad)

    with pytest.raises(ValueError, match="shoulder_pan"):
        validate_mujoco_targets({**valid_rad, "shoulder_pan": 3.0})

    valid_lerobot = {name: 0.0 for name in JOINT_NAMES}
    with pytest.raises(ValueError, match="Gripper"):
        lerobot_to_mujoco_rad({**valid_lerobot, "gripper": 105.0})

    with pytest.raises(ValueError, match="Gripper"):
        lerobot_to_mujoco_rad({**valid_lerobot, "gripper": -1.0})

    missing_key = {name: 0.0 for name in ARM_JOINT_NAMES}
    with pytest.raises(ValueError, match="missing"):
        lerobot_to_mujoco_rad(missing_key)

    with pytest.raises(ValueError, match="finite"):
        lerobot_to_mujoco_rad({**valid_lerobot, "elbow_flex": math.nan})

    # Verify exact float endpoints, strict numeric types, and finite ordered limit bounds.
    custom_cal = SimCalibrationMap(gripper_min_rad=-0.05, gripper_max_rad=0.1)
    custom_rad = lerobot_to_mujoco_rad({**valid_lerobot, "gripper": 100.0}, custom_cal)
    assert custom_rad["gripper"] == custom_cal.gripper_max_rad
    validate_mujoco_targets(
        custom_rad,
        limits_rad={**MUJOCO_CTRL_LIMITS_RAD, "gripper": (-0.05, 0.1)},
        tolerance_rad=0.0,
    )

    with pytest.raises(ValueError):
        validate_mujoco_targets(valid_rad, tolerance_rad=True)  # type: ignore[arg-type]

    with pytest.raises(ValueError):
        validate_mujoco_targets(
            valid_rad, limits_rad={j: (math.nan, math.nan) for j in JOINT_NAMES}
        )

    with pytest.raises(ValueError):
        JointSimCalibration(sign=True)  # type: ignore[arg-type]

    with pytest.raises(ValueError):
        JointSimCalibration(sign=1.0)  # type: ignore[arg-type]

    with pytest.raises(ValueError):
        lerobot_to_mujoco_rad({**valid_lerobot, "gripper": "10"})  # type: ignore[dict-item]


def test_clamp_goal_position_caps_unsafe_jumps() -> None:
    present = {name: 0.0 for name in JOINT_NAMES}
    unsafe_goal = {
        **present,
        "shoulder_lift": 90.0,
        "elbow_flex": -45.0,
        "gripper": 80.0,
    }

    clamped = clamp_goal_position(unsafe_goal, present, PROVISIONAL_MAX_RELATIVE_TARGET)

    assert clamped["shoulder_lift"] == pytest.approx(10.0)
    assert clamped["elbow_flex"] == pytest.approx(-10.0)
    assert clamped["gripper"] == pytest.approx(15.0)
    assert clamped["shoulder_pan"] == pytest.approx(0.0)


def test_sim_pose_check_end_to_end() -> None:
    summary = run_pose_check(DEFAULT_SCENE_PATH, settle_steps=300)
    assert summary.poses_checked == 3
    assert summary.max_roundtrip_error_deg < 0.01
    assert summary.max_tracking_error_deg < 2.0
    assert summary.clamped_unsafe_lift_deg == pytest.approx(
        PROVISIONAL_MAX_RELATIVE_TARGET["shoulder_lift"]
    )
