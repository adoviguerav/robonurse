"""Fast 5-second macOS hardware pre-flight check for SO-101 servos and USB cameras."""

from __future__ import annotations

import argparse
import platform
import sys
import time
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import cv2
from lerobot.motors import Motor, MotorNormMode, SerialMotorsBus
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

from robonurse.so101_config import JOINT_NAMES, USE_DEGREES, strip_pos_suffix

EXPECTED_SERVO_IDS: tuple[int, ...] = (1, 2, 3, 4, 5, 6)


@dataclass(frozen=True)
class MotorCheckResult:
    """Observed motor bus health for the 6-DOF SO-101 follower."""

    port: str
    connected: bool
    found_ids: list[int]
    positions_deg: dict[str, float] | None = None
    error: str | None = None


@dataclass(frozen=True)
class CameraCheckResult:
    """Observed OpenCV stream health for one camera index."""

    index: int
    opened: bool
    frames_read: int
    width: int
    height: int
    measured_fps: float
    error: str | None = None


@dataclass(frozen=True)
class PreflightReport:
    """Aggregate hardware readiness report for motors and cameras."""

    motors: MotorCheckResult
    cameras: list[CameraCheckResult]
    failures: list[str]
    passed: bool


def evaluate_preflight(
    motors: MotorCheckResult,
    cameras: Sequence[CameraCheckResult],
    min_fps: float = 15.0,
) -> PreflightReport:
    """Evaluate motor and camera check results into an explicit pass/fail report."""
    if min_fps <= 0.0:
        raise ValueError(f"min_fps must be > 0.0, got {min_fps}")

    failures: list[str] = []

    if not motors.connected:
        detail = motors.error or f"Could not connect to serial port {motors.port}"
        failures.append(f"Motors disconnected on {motors.port}: {detail}")
    else:
        missing = sorted(set(EXPECTED_SERVO_IDS) - set(motors.found_ids))
        if missing:
            failures.append(f"Missing servo IDs on {motors.port}: {missing}")
        if motors.positions_deg is None:
            detail = f" ({motors.error})" if motors.error else ""
            failures.append(f"Failed to read joint positions on {motors.port}{detail}")
        elif set(motors.positions_deg) != set(JOINT_NAMES):
            failures.append(
                f"Incomplete joint positions on {motors.port}: got {sorted(motors.positions_deg)}"
            )

    if not cameras:
        failures.append("No camera indices were checked; pass at least one --camera-indices value")
    else:
        for cam in cameras:
            if not cam.opened:
                detail = cam.error or "failed to open video stream"
                failures.append(f"Camera index {cam.index} failed to open: {detail}")
            elif cam.frames_read <= 0 or cam.width <= 0 or cam.height <= 0:
                detail = cam.error or "no readable frames returned"
                failures.append(f"Camera index {cam.index} returned no valid frames: {detail}")
            elif cam.measured_fps < min_fps:
                failures.append(
                    f"Camera index {cam.index} FPS too low: {cam.measured_fps:.1f} < {min_fps:.1f}"
                )

    return PreflightReport(
        motors=motors,
        cameras=list(cameras),
        failures=failures,
        passed=len(failures) == 0,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Verify SO-101 servo IDs 1..6 and OpenCV camera streams before recording or eval."
    )
    parser.add_argument("--follower-port", required=True, help="Serial port for SO-101 follower arm.")
    parser.add_argument("--follower-id", default="robonurse_follower", help="LeRobot follower calibration ID.")
    parser.add_argument(
        "--camera-indices",
        type=int,
        nargs="+",
        required=True,
        help="One or more OpenCV camera indices to verify (e.g., --camera-indices 0 2).",
    )
    parser.add_argument("--width", type=int, default=640, help="Requested camera width in pixels.")
    parser.add_argument("--height", type=int, default=480, help="Requested camera height in pixels.")
    parser.add_argument("--fps", type=int, default=30, help="Requested camera FPS.")
    parser.add_argument("--min-fps", type=float, default=15.0, help="Minimum measured FPS to pass.")
    parser.add_argument(
        "--sample-frames",
        type=int,
        default=15,
        help="Number of frames to read per camera when measuring live FPS.",
    )
    parser.add_argument(
        "--save-preview-dir",
        type=Path,
        default=None,
        help="Optional directory to save one JPEG snapshot per verified camera.",
    )
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Show a quick OpenCV preview window for each camera (press any key to continue).",
    )
    return parser.parse_args()


def _check_motors(port: str, follower_id: str) -> MotorCheckResult:
    """Ping all 6 servo IDs and read calibrated positions without enabling motor torque."""
    if not Path(port).exists():
        return MotorCheckResult(
            port=port,
            connected=False,
            found_ids=[],
            error=f"Serial device does not exist: {port}",
        )

    probe_motors = {
        joint: Motor(idx, "sts3215", MotorNormMode.DEGREES)
        for idx, joint in enumerate(JOINT_NAMES, start=1)
    }
    bus = SerialMotorsBus(port=port, motors=probe_motors)
    found_ids: list[int] = []
    try:
        bus.connect(handshake=False)
        for motor_id in EXPECTED_SERVO_IDS:
            if bus.ping(motor_id) is not None:
                found_ids.append(motor_id)
    except Exception as exc:
        return MotorCheckResult(port=port, connected=False, found_ids=[], error=str(exc))
    finally:
        try:
            # Never toggle torque during a read-only pre-flight ping.
            bus.disconnect(disable_torque=False)
        except Exception:
            pass

    missing = sorted(set(EXPECTED_SERVO_IDS) - set(found_ids))
    if missing:
        return MotorCheckResult(
            port=port,
            connected=True,
            found_ids=found_ids,
            error=f"Servos did not respond to ping: {missing}",
        )

    # Read calibrated joint positions using explicit unit config without enabling torque.
    follower = SO101Follower(
        SO101FollowerConfig(
            port=port,
            id=follower_id,
            use_degrees=USE_DEGREES,
            disable_torque_on_disconnect=True,
        )
    )
    try:
        follower.connect(calibrate=False)
        follower.bus.disable_torque()
        positions = strip_pos_suffix(follower.get_observation())
        return MotorCheckResult(port=port, connected=True, found_ids=found_ids, positions_deg=positions)
    except Exception as exc:
        return MotorCheckResult(port=port, connected=True, found_ids=found_ids, error=str(exc))
    finally:
        try:
            follower.disconnect()
        except Exception:
            pass


def _check_camera(
    index: int,
    width: int,
    height: int,
    fps: int,
    sample_frames: int,
    save_preview_dir: Path | None,
    show_preview: bool,
) -> CameraCheckResult:
    """Open one OpenCV camera, measure live FPS, and optionally save or display a snapshot."""
    backend = cv2.CAP_AVFOUNDATION if platform.system() == "Darwin" else cv2.CAP_ANY
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        cap.release()
        return CameraCheckResult(
            index=index,
            opened=False,
            frames_read=0,
            width=0,
            height=0,
            measured_fps=0.0,
            error="VideoCapture.isOpened() returned False (check macOS Camera permission or USB connection)",
        )

    try:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)

        # Warm up a few frames so UVC cameras finish exposure/stream negotiation.
        first_frame = None
        for _ in range(10):
            ok, frame = cap.read()
            if ok and frame is not None:
                first_frame = frame
                break
            time.sleep(0.05)

        if first_frame is None:
            return CameraCheckResult(
                index=index,
                opened=True,
                frames_read=0,
                width=0,
                height=0,
                measured_fps=0.0,
                error="Camera opened but returned no frames during warm-up",
            )

        start = time.perf_counter()
        frames_read = 0
        last_frame = first_frame
        for _ in range(sample_frames):
            ok, frame = cap.read()
            if ok and frame is not None:
                frames_read += 1
                last_frame = frame
        elapsed = time.perf_counter() - start
        measured_fps = round(frames_read / elapsed, 2) if elapsed > 0.0 and frames_read > 0 else 0.0
        actual_height, actual_width = int(last_frame.shape[0]), int(last_frame.shape[1])

        if save_preview_dir is not None:
            save_preview_dir.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(save_preview_dir / f"camera_{index}.jpg"), last_frame)

        if show_preview:
            window_name = f"SO-101 Pre-flight Camera {index} (press any key)"
            cv2.imshow(window_name, last_frame)
            cv2.waitKey(0)
            cv2.destroyWindow(window_name)

        return CameraCheckResult(
            index=index,
            opened=True,
            frames_read=frames_read,
            width=actual_width,
            height=actual_height,
            measured_fps=measured_fps,
        )
    finally:
        cap.release()


def main() -> None:
    args = parse_args()
    t0 = time.perf_counter()

    motors = _check_motors(args.follower_port, args.follower_id)
    cameras = [
        _check_camera(
            index=idx,
            width=args.width,
            height=args.height,
            fps=args.fps,
            sample_frames=args.sample_frames,
            save_preview_dir=args.save_preview_dir,
            show_preview=args.preview,
        )
        for idx in args.camera_indices
    ]

    report = evaluate_preflight(motors=motors, cameras=cameras, min_fps=args.min_fps)
    elapsed = time.perf_counter() - t0

    print(f"Hardware pre-flight completed in {elapsed:.2f}s:")
    motors_ok = (
        motors.connected
        and set(EXPECTED_SERVO_IDS).issubset(motors.found_ids)
        and motors.positions_deg is not None
        and set(motors.positions_deg) == set(JOINT_NAMES)
    )
    if motors_ok and motors.positions_deg is not None:
        pos_str = ", ".join(f"{j}: {motors.positions_deg[j]:.1f}" for j in JOINT_NAMES)
        print(f"  Motors ({motors.port}): OK (IDs {motors.found_ids}) | {pos_str}")
    else:
        missing = sorted(set(EXPECTED_SERVO_IDS) - set(motors.found_ids))
        print(f"  Motors ({motors.port}): FAIL ({motors.error or f'missing {missing}'})")

    for cam in cameras:
        cam_ok = cam.opened and cam.frames_read > 0 and cam.measured_fps >= args.min_fps
        status = "OK" if cam_ok else "FAIL"
        detail = (
            f"{cam.width}x{cam.height}, {cam.measured_fps:.1f} fps, {cam.frames_read} frames"
            if cam.opened and cam.frames_read > 0
            else (cam.error or "no frames")
        )
        print(f"  Camera {cam.index}: {status} ({detail})")

    if report.passed:
        print("PRE-FLIGHT PASSED")
        return

    print("PRE-FLIGHT FAILED:")
    for failure in report.failures:
        print(f"  - {failure}")
    sys.exit(1)


if __name__ == "__main__":
    main()
