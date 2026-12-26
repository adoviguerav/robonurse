"""Unit tests for hardware pre-flight evaluation logic (no hardware required)."""

from __future__ import annotations

from robonurse.so101_config import JOINT_NAMES
from scripts.hardware_preflight import CameraCheckResult, MotorCheckResult, evaluate_preflight


def _healthy_positions() -> dict[str, float]:
    return {joint: 0.0 for joint in JOINT_NAMES}


def test_evaluate_preflight_passes_when_motors_and_cameras_healthy() -> None:
    motors = MotorCheckResult(
        port="/dev/tty.usbmodem5B3D0502261",
        connected=True,
        found_ids=[1, 2, 3, 4, 5, 6],
        positions_deg=_healthy_positions(),
    )
    cameras = [
        CameraCheckResult(
            index=0,
            opened=True,
            frames_read=15,
            width=640,
            height=480,
            measured_fps=29.8,
        )
    ]
    report = evaluate_preflight(motors=motors, cameras=cameras, min_fps=15.0)
    assert report.passed is True
    assert report.failures == []


def test_evaluate_preflight_fails_on_missing_servo_id() -> None:
    motors = MotorCheckResult(
        port="/dev/tty.usbmodem5B3D0502261",
        connected=True,
        found_ids=[1, 2, 3, 4, 6],
        positions_deg=None,
        error="Servo 5 timed out",
    )
    cameras = [
        CameraCheckResult(
            index=0,
            opened=True,
            frames_read=15,
            width=640,
            height=480,
            measured_fps=30.0,
        )
    ]
    report = evaluate_preflight(motors=motors, cameras=cameras, min_fps=15.0)
    assert report.passed is False
    assert any("Missing servo IDs" in msg and "5" in msg for msg in report.failures)


def test_evaluate_preflight_fails_on_unreadable_or_slow_camera() -> None:
    motors = MotorCheckResult(
        port="/dev/tty.usbmodem5B3D0502261",
        connected=True,
        found_ids=[1, 2, 3, 4, 5, 6],
        positions_deg=_healthy_positions(),
    )
    cameras = [
        CameraCheckResult(
            index=2,
            opened=False,
            frames_read=0,
            width=0,
            height=0,
            measured_fps=0.0,
            error="permission denied",
        ),
        CameraCheckResult(
            index=1,
            opened=True,
            frames_read=15,
            width=640,
            height=480,
            measured_fps=8.5,
        ),
    ]
    report = evaluate_preflight(motors=motors, cameras=cameras, min_fps=15.0)
    assert report.passed is False
    assert any("Camera index 2 failed to open" in msg for msg in report.failures)
    assert any("Camera index 1 FPS too low" in msg for msg in report.failures)
