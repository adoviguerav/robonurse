"""Measure real SO-101 teleop per-step deltas and verify safety clamping on hardware."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

from robonurse.so101_config import (
    ARM_JOINT_NAMES,
    JOINT_NAMES,
    PROVISIONAL_MAX_RELATIVE_TARGET,
    USE_DEGREES,
    add_pos_suffix,
    compute_teleop_deltas,
    save_safety_config,
    strip_pos_suffix,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Record normal SO-101 teleop deltas, save configs/so101_safety.json, and test clamping."
    )
    parser.add_argument("--follower-port", required=True, help="Serial port for SO-101 follower arm.")
    parser.add_argument("--leader-port", required=True, help="Serial port for SO-101 leader arm.")
    parser.add_argument("--follower-id", default="robonurse_follower", help="LeRobot follower calibration ID.")
    parser.add_argument("--leader-id", default="robonurse_leader", help="LeRobot leader calibration ID.")
    parser.add_argument("--duration-s", type=float, default=15.0, help="Seconds of normal teleop to record.")
    parser.add_argument("--fps", type=float, default=30.0, help="Control loop rate in Hz.")
    parser.add_argument("--margin-factor", type=float, default=1.25, help="Safety multiplier above max delta.")
    parser.add_argument("--min-cap-deg", type=float, default=5.0, help="Floor for per-step cap.")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("configs/so101_safety.json"),
        help="Destination path for measured safety config JSON.",
    )
    parser.add_argument(
        "--run-clamp-test",
        action="store_true",
        help="Command a deliberate unsafe jump after recording to verify clamping on the real follower.",
    )
    parser.add_argument(
        "--clamp-test-joint",
        default="shoulder_pan",
        choices=ARM_JOINT_NAMES,
        help="Arm joint used for the deliberate unsafe jump test.",
    )
    parser.add_argument(
        "--clamp-test-jump-deg",
        type=float,
        default=45.0,
        help="Deliberate jump size in degrees for the unsafe jump test.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.duration_s <= 0.0 or args.fps <= 0.0:
        raise ValueError("duration-s and fps must be strictly positive.")

    # Explicit unit and disconnect settings keep hardware behavior visible and safe.
    follower_cfg = SO101FollowerConfig(
        port=args.follower_port,
        id=args.follower_id,
        use_degrees=USE_DEGREES,
        max_relative_target=PROVISIONAL_MAX_RELATIVE_TARGET,
        disable_torque_on_disconnect=True,
    )
    leader_cfg = SO101LeaderConfig(
        port=args.leader_port,
        id=args.leader_id,
        use_degrees=USE_DEGREES,
    )

    follower = SO101Follower(follower_cfg)
    leader = SO101Leader(leader_cfg)

    print("Connecting to SO-101 leader and follower (use_degrees=True)...")
    leader.connect(calibrate=False)
    follower.connect(calibrate=False)

    try:
        input(
            f"Place leader and follower in a similar pose, then press Enter to record "
            f"{args.duration_s:.1f}s of normal teleop at {args.fps:.0f} Hz..."
        )
        period_s = 1.0 / args.fps
        trajectory: list[dict[str, float]] = []
        deadline = time.perf_counter() + args.duration_s

        while time.perf_counter() < deadline:
            tick_start = time.perf_counter()
            leader_action = leader.get_action()
            sent_action = follower.send_action(leader_action)
            trajectory.append(strip_pos_suffix(sent_action))
            remaining = period_s - (time.perf_counter() - tick_start)
            if remaining > 0.0:
                time.sleep(remaining)

        safety_cfg = compute_teleop_deltas(
            trajectory,
            margin_factor=args.margin_factor,
            min_cap_deg=args.min_cap_deg,
        )
        save_safety_config(safety_cfg, args.output)

        print(f"\nRecorded {len(trajectory)} frames. Saved safety config to {args.output}:")
        p99 = safety_cfg.measured_p99_delta.as_dict()
        max_d = safety_cfg.measured_max_delta.as_dict()
        caps = safety_cfg.max_relative_target.as_dict()
        for joint in JOINT_NAMES:
            print(f"  {joint:14s} | p99: {p99[joint]:6.2f} | max: {max_d[joint]:6.2f} | cap: {caps[joint]:6.2f}")

        if args.run_clamp_test:
            follower.config.max_relative_target = caps
            present = strip_pos_suffix(follower.get_observation())
            unsafe_goal = dict(present)
            unsafe_goal[args.clamp_test_joint] = present[args.clamp_test_joint] + args.clamp_test_jump_deg
            sent = strip_pos_suffix(follower.send_action(add_pos_suffix(unsafe_goal)))
            actual_delta = abs(sent[args.clamp_test_joint] - present[args.clamp_test_joint])
            expected_cap = caps[args.clamp_test_joint]
            if actual_delta > expected_cap + 1e-6:
                raise RuntimeError(
                    f"Clamp test FAILED on {args.clamp_test_joint}: "
                    f"sent delta {actual_delta:.3f} > cap {expected_cap:.3f}"
                )
            print(
                f"\nClamp test PASSED on {args.clamp_test_joint}: "
                f"requested +{args.clamp_test_jump_deg:.1f}, sent delta {actual_delta:.2f} <= cap {expected_cap:.2f}"
            )
    finally:
        input("\nHold the follower arm with one hand (torque will disable on disconnect), then press Enter...")
        follower.disconnect()
        leader.disconnect()


if __name__ == "__main__":
    main()
