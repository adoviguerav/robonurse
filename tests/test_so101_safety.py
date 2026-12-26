"""Unit tests for SO-101 LeRobot key adapters and teleop safety delta computation."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from robonurse.so101_config import (
    JOINT_NAMES,
    SafetyConfig,
    add_pos_suffix,
    compute_teleop_deltas,
    load_safety_config,
    save_safety_config,
    strip_pos_suffix,
)


def _pose(base: float = 0.0, gripper: float = 50.0) -> dict[str, float]:
    return {
        "shoulder_pan": base,
        "shoulder_lift": base + 1.0,
        "elbow_flex": base - 2.0,
        "wrist_flex": base + 0.5,
        "wrist_roll": base - 0.5,
        "gripper": gripper,
    }


def test_pos_suffix_round_trip_and_ignores_extra_obs_keys() -> None:
    pose = _pose(base=12.5, gripper=35.0)
    prefixed = add_pos_suffix(pose)
    assert set(prefixed.keys()) == {f"{joint}.pos" for joint in JOINT_NAMES}

    obs_with_camera = {
        **prefixed,
        "front": [[0, 1], [2, 3]],
        "timestamp": 123.45,
    }
    recovered = strip_pos_suffix(obs_with_camera)
    assert recovered == pose

    missing_one = dict(prefixed)
    del missing_one["elbow_flex.pos"]
    with pytest.raises(ValueError, match="Missing"):
        strip_pos_suffix(missing_one)

    non_finite = dict(prefixed)
    non_finite["shoulder_pan.pos"] = math.nan
    with pytest.raises(ValueError):
        strip_pos_suffix(non_finite)


def test_compute_teleop_deltas_and_safety_json_round_trip(tmp_path: Path) -> None:
    # Step 0 -> 1: shoulder_pan moves 12.0 deg, gripper moves 20.0%, others move 1.0 deg.
    # Step 1 -> 2: all joints move 2.0 deg (tests max vs p99 and min_cap_deg floor).
    p0 = _pose(base=0.0, gripper=10.0)
    p1 = {
        "shoulder_pan": 12.0,
        "shoulder_lift": 2.0,
        "elbow_flex": -1.0,
        "wrist_flex": 1.5,
        "wrist_roll": 0.5,
        "gripper": 30.0,
    }
    p2 = {joint: val + 2.0 for joint, val in p1.items()}

    config = compute_teleop_deltas([p0, p1, p2], margin_factor=1.25, min_cap_deg=5.0)
    assert isinstance(config, SafetyConfig)
    assert config.margin_factor == 1.25
    assert config.measured_max_delta.shoulder_pan == pytest.approx(12.0)
    assert config.measured_max_delta.gripper == pytest.approx(20.0)
    assert config.max_relative_target.shoulder_pan == pytest.approx(15.0)
    assert config.max_relative_target.gripper == pytest.approx(25.0)
    # Joints whose scaled max delta falls below min_cap_deg are floored to min_cap_deg.
    assert config.max_relative_target.shoulder_lift == pytest.approx(5.0)

    out_path = tmp_path / "configs" / "so101_safety.json"
    save_safety_config(config, out_path)
    loaded = load_safety_config(out_path)
    assert loaded == config


def test_compute_teleop_deltas_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="at least 2"):
        compute_teleop_deltas([_pose()])

    with pytest.raises(ValueError, match="margin_factor"):
        compute_teleop_deltas([_pose(0.0), _pose(1.0)], margin_factor=0.9)

    with pytest.raises(ValueError, match="min_cap_deg"):
        compute_teleop_deltas([_pose(0.0), _pose(1.0)], min_cap_deg=0.0)

    bad_pose = _pose(0.0)
    bad_pose["wrist_roll"] = float("inf")
    with pytest.raises(ValueError):
        compute_teleop_deltas([_pose(0.0), bad_pose])
