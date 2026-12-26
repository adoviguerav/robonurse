# I4: 5-second macOS hardware pre-flight check (motors + camera)
Plan: [docs/3_build-plan.md](../3_build-plan.md) · Status: implemented

- **Flow:**
  ```text
  Boundary: Hardware readiness gate (before recording or eval sessions)

  USB serial port check -> SerialMotorsBus handshake (all 6 STS3215 IDs 1..6 + readable Present_Position)
    + OpenCV camera check (each configured index opens at target width x height @ fps & returns finite RGB frames)
    -> evaluate_preflight -> exit 0 (PASS) or exit 1 with actionable failure list (FAIL)
  ```
- **Files:**
  - `scripts/hardware_preflight.py` *(new)*: self-contained CLI (`--follower-port`, `--follower-id`, `--camera-indices`, `--width 640`, `--height 480`, `--fps 30`, `--min-fps 15`, `--preview`, `--save-preview-dir`) plus pure dataclasses (`MotorCheckResult`, `CameraCheckResult`, `PreflightReport`) and `evaluate_preflight(...)`, verifying all 6 servos (read-only, torque never enabled) and each camera stream, exiting 0 on pass and 1 on fail.
  - `tests/test_hardware_preflight.py` *(new)*: unit tests covering pass, missing servo ID, failed camera stream, and low-FPS camera failure (no hardware).
- **Reuse:**
  - `src/robonurse/so101_config.py`: `JOINT_NAMES`, `USE_DEGREES`, `strip_pos_suffix`.
  - `lerobot.robots.so_follower`: `SO101Follower`, `SO101FollowerConfig`.
  - `cv2` (`opencv-python-headless` / `opencv-python` bundled with `lerobot`).
  - `pydantic>=2.0`, `pathlib.Path`.
- **Behaviors:**
  - Never enables motor torque during pre-flight; reads `Present_Position` safely and disconnects cleanly.
  - Fails fast with explicit, actionable error messages if the serial port is missing, any of the 6 servo IDs fails to respond, any camera fails to open or read frames, or measured FPS is below `--min-fps`.
  - Optional `--preview` opens a live OpenCV preview window (press `q` or any key to close), and `--save-preview-dir` writes one JPEG snapshot per camera for quick visual framing verification.
- **Tests:**
  - `test_evaluate_preflight_passes_when_motors_and_cameras_healthy`
  - `test_evaluate_preflight_fails_on_missing_servo_id`
  - `test_evaluate_preflight_fails_on_unreadable_or_slow_camera`
- **Checks:**
  - `uv run pytest -v`
  - `uv run python scripts/hardware_preflight.py --follower-port <PORT> --camera-indices <IDX>`
- **Out:** Dataset recording, policy inference, or automatic port reassignment.
- **Done when:**
  - Unit tests pass (`uv run pytest -v`).
  - Running `scripts/hardware_preflight.py` with the real SO-101 follower and USB camera connected verifies all 6 servos and live camera stream and exits 0.
