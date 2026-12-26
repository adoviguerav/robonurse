# I3b: Sim-vs-real calibration & held-out angle check
Plan: [docs/3_build-plan.md](../3_build-plan.md) · Status: done

- **Flow:**
  ```text
  Boundary: LeRobot (calibrated real degrees) <-> MuJoCo (robotstudio_so101 radians)

  Fit:
    Calibration poses (>= 2 poses per joint, span >= 15 deg, matched to MuJoCo viewer)
      -> fit_sim_calibration (solve sign in {-1, 1} & offset_deg per arm joint)
      -> save configs/so101_sim_calibration.json

  Verify (disjoint held-out poses):
    3 held-out safe poses commanded to real follower (with configs/so101_safety.json) & MuJoCo
      -> evaluate_heldout_poses (real_deg vs mujoco_rad_to_lerobot(sim_rad, cal))
      -> PASS if max |real_deg - sim_deg| < 3.0 deg across all 5 arm joints
  ```
- **Files:**
  - `src/robonurse/sim_calibration.py` *(new)*: pure math + Pydantic I/O (zero hardware imports):
    - `CalibrationSample(BaseModel)` (`strict=True, extra="forbid", frozen=True`): `name: str`, `real_deg: JointState`, `sim_rad: JointState`.
    - `fit_sim_calibration(samples: Sequence[CalibrationSample], min_span_deg: float = 15.0) -> SimCalibrationMap`.
    - `save_sim_calibration(calibration: SimCalibrationMap, path: Path) -> None` and `load_sim_calibration(path: Path) -> SimCalibrationMap`.
    - `PoseComparison(BaseModel)` (`name: str`, `per_joint_error_deg: dict[str, float]`, `max_error_deg: float`).
    - `SimRealReport(BaseModel)` (`poses: list[PoseComparison]`, `per_joint_max_error_deg: dict[str, float]`, `max_error_deg: float`, `threshold_deg: float`, `passed: bool`).
    - `evaluate_heldout_poses(heldout_real: Sequence[tuple[str, Mapping[str, float]]], heldout_sim_rad: Sequence[tuple[str, Mapping[str, float]]], calibration: SimCalibrationMap, calibration_pose_names: Collection[str], threshold_deg: float = 3.0) -> SimRealReport`.
  - `scripts/sim_real_check.py` *(new)*: CLI (`--follower-port`, `--follower-id`, `--calibration-path`, `--safety-path`, `--mode fit|verify`, `--threshold-deg 3.0`) guiding calibration pose capture (`fit`) or executing 3 held-out safe poses on both real follower (clamped via `configs/so101_safety.json`) and MuJoCo `assets/robotstudio_so101/scene.xml` (`verify`).
  - `tests/test_sim_calibration.py` *(new)*: fast unit tests with synthetic poses and `tmp_path` (no hardware).
  - `configs/so101_sim_calibration.json` *(generated on real hardware during `fit`, committed once verified)*.
- **Reuse:**
  - `src/robonurse/so101_config.py`: `USE_DEGREES`, `ARM_JOINT_NAMES`, `JOINT_NAMES`, `JointState`, `load_safety_config`, `strip_pos_suffix`, `add_pos_suffix`.
  - `src/robonurse/sim_bridge.py:40-159`: `JointSimCalibration`, `SimCalibrationMap`, `MUJOCO_CTRL_LIMITS_RAD`, `lerobot_to_mujoco_rad`, `mujoco_rad_to_lerobot`, `validate_mujoco_targets`, `ordered_vector`.
  - `scripts/sim_pose_check.py`: `_step_and_assert_finite` pattern for settling MuJoCo targets.
  - `pydantic>=2.0` (`BaseModel`, `model_dump_json(indent=2)`, `model_validate_json`), `pathlib.Path`.
- **Behaviors:**
  - `fit_sim_calibration(samples, min_span_deg=15.0)` -> requires `len(samples) >= 2`; for each arm joint independently, requires `max(real_deg) - min(real_deg) >= min_span_deg` (raises `ValueError` otherwise so sign cannot be ambiguous); evaluates both `sign = +1` and `sign = -1` with optimal mean offset `offset_deg = mean(sim_deg - sign * real_deg)` and picks the `sign` with lower residual MSE; preserves default `MUJOCO_CTRL_LIMITS_RAD["gripper"]` bounds.
  - `save_sim_calibration` / `load_sim_calibration` -> creates parent directories if needed and round-trips `SimCalibrationMap` via Pydantic JSON (`strict=True`).
  - `evaluate_heldout_poses(...)` -> requires at least 3 held-out poses, matching pose names between real and sim lists, and zero overlap with `calibration_pose_names` (raises `ValueError` on circular overlap); converts `sim_rad` to LeRobot degrees via `mujoco_rad_to_lerobot`, computes `abs(real_deg[j] - sim_deg[j])` across the 5 arm joints, and sets `passed = max_error_deg < threshold_deg`.
  - `scripts/sim_real_check.py` loads `configs/so101_safety.json` before commanding the real follower, validates MuJoCo targets before stepping, prompts the operator to hold the arm before disconnecting, and exits non-zero if `not report.passed`.
- **Tests:**
  - `test_fit_sim_calibration_recovers_sign_and_offset` *(success test for fitting)*: synthetic samples with mixed `sign` (`+1` and `-1`) and non-zero `offset_deg` (e.g. `shoulder_lift` inverted with `+22.5 deg` offset) are recovered to `< 1e-9 deg` and round-trip via `save_sim_calibration` / `load_sim_calibration`.
  - `test_fit_sim_calibration_rejects_degenerate_span`: samples with `< 15 deg` span on any arm joint raise `ValueError`.
  - `test_evaluate_heldout_poses_pass_fail_and_circular_guard` *(success test for verification)*: 3 disjoint poses with `< 3.0 deg` error return `passed=True`; one joint at `3.2 deg` returns `passed=False`; reusing any name from `calibration_pose_names` raises `ValueError`.
- **Checks:**
  - `uv run pytest -v`
  - Hardware + MuJoCo verification (run interactively with calibrated SO-101 connected):
    - `uv run python scripts/sim_real_check.py --follower-port <PORT> --mode fit`
    - `uv run python scripts/sim_real_check.py --follower-port <PORT> --mode verify`
- **Load:** `AGENTS.md`
- **Out:** Physical motor setup, `lerobot-calibrate`, or teleop safety measurement (`I3a`); camera pre-flight (`I4`); dataset recording or policy training.
- **Decisions:**
  - Store unit-specific sim-vs-real alignment in `configs/so101_sim_calibration.json` validated via `SimCalibrationMap` rather than hardcoding offsets in Python (*user*, industry separation of unit config vs model contract).
  - Require `>= 15 deg` span per joint during `fit_sim_calibration` and disjoint pose names in `evaluate_heldout_poses` to prevent sign ambiguity and circular testing (*user*).
- **Done when:**
  - All unit tests pass (`uv run pytest -v`).
  - `configs/so101_sim_calibration.json` is fitted on real calibration poses and `scripts/sim_real_check.py --mode verify` passes `< 3.0 deg` across all 5 arm joints on 3 disjoint held-out poses.
- **Kind:** delicate (wrong sign or offset drives simulated or real joints in the opposite direction).
- **Learning:** `review` (review the affine fit + held-out verification logic and verify visually against MuJoCo).
- **To decide:**
- **Evidence:** `uv run pytest -v` (17/17 passed); `configs/so101_sim_calibration.json` fitted on real SO-101 follower and verified on 3 disjoint held-out poses (`Overall max error: 2.93 deg < 3.00 deg -> PASSED`).
