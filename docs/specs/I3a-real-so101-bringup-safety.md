# I3a: Real SO-101 bring-up, LeRobot calibration & teleop safety
Plan: [docs/3_build-plan.md](../3_build-plan.md) · Status: done

- **Flow:**
  ```text
  Boundary: Hardware <-> LeRobot (zero MuJoCo)

  Phase A · Physical bring-up (LeRobot CLIs, zero custom code):
    Voltage/wiring check -> lerobot-find-port -> lerobot-setup-motors (if needed)
      -> lerobot-calibrate (leader + follower, use_degrees=True -> homing_offset & stops)
      -> lerobot-teleoperate smoke

  Phase B · Teleop safety measurement (real hardware -> configs/so101_safety.json):
    Normal manual teleop at 30 Hz (10-15 s)
      -> strip_pos_suffix -> compute_teleop_deltas (per-joint |q[t] - q[t-1]| p99, max, margin)
      -> save configs/so101_safety.json
      -> deliberate +45 deg unsafe jump check on real follower (confirm sent delta <= cap)
  ```
- **Files:**
  - `pyproject.toml`: change `"lerobot==0.7.1"` to `"lerobot[feetech,hardware]==0.7.1"` and sync `uv.lock` so `scservo_sdk` (`feetech-servo-sdk`), `pyserial`, `pynput`, and `deepdiff` are installed.
  - `src/robonurse/so101_config.py`: add unit-specific safety config and LeRobot `.pos` key helpers (zero hardware imports):
    - `SafetyConfig(BaseModel)` (`strict=True, extra="forbid", frozen=True`): `max_relative_target: JointState`, `measured_p99_delta: JointState`, `measured_max_delta: JointState`, `margin_factor: FiniteFloat` (`>= 1.0`).
    - `load_safety_config(path: Path) -> SafetyConfig` and `save_safety_config(config: SafetyConfig, path: Path) -> None`.
    - `strip_pos_suffix(mapping: Mapping[str, object]) -> dict[str, float]` (extracts exact 6 `"{joint}.pos"` keys, ignores non-joint keys like camera frames, validates via `validate_joint_mapping`).
    - `add_pos_suffix(mapping: Mapping[str, float]) -> dict[str, float]` (validates via `validate_joint_mapping` and returns `"{joint}.pos"` keys).
    - `compute_teleop_deltas(trajectory: Sequence[Mapping[str, float]], margin_factor: float = 1.25, min_cap_deg: float = 5.0) -> SafetyConfig`.
  - `scripts/measure_teleop_deltas.py` *(new)*: CLI (`--follower-port`, `--leader-port`, `--follower-id`, `--leader-id`, `--duration-s`, `--fps`, `--output`, `--run-clamp-test`) recording teleop deltas via `SO101Leader` + `SO101Follower` (`use_degrees=True`), saving `configs/so101_safety.json`, and running the deliberate unsafe jump clamp test (`+45 deg` on one arm joint).
  - `tests/test_so101_safety.py` *(new)*: fast unit tests with synthetic trajectories and `tmp_path` (no hardware).
  - `configs/so101_safety.json` *(generated on real hardware during Phase B, committed once measured and verified)*.
- **Reuse:**
  - `lerobot[feetech]==0.7.1`: CLIs `lerobot-find-port`, `lerobot-setup-motors`, `lerobot-calibrate`, `lerobot-teleoperate`; classes `SO101Follower`, `SO101FollowerConfig`, `SO101Leader`, `SO101LeaderConfig` (`use_degrees=True`, `max_relative_target`, `"{joint}.pos"` keys).
  - `src/robonurse/so101_config.py:13-84`: `USE_DEGREES`, `JOINT_NAMES`, `PROVISIONAL_MAX_RELATIVE_TARGET`, `JointState`, `validate_joint_mapping`, `clamp_goal_position`.
  - `pydantic>=2.0` (`BaseModel`, `model_dump_json(indent=2)`, `model_validate_json`), `pathlib.Path`.
- **Behaviors:**
  - `strip_pos_suffix(obs)` -> returns clean 6-key dict; ignores non-`.pos` keys (e.g. camera frames); raises `ValueError` if any of the 6 `"{joint}.pos"` keys is missing or non-finite.
  - `add_pos_suffix(joints)` -> returns 6-key `"{joint}.pos"` dict; raises `ValueError` on missing/extra/non-finite keys.
  - `compute_teleop_deltas(trajectory, margin_factor=1.25, min_cap_deg=5.0)` -> requires `len(trajectory) >= 2`, `margin_factor >= 1.0`, and `min_cap_deg > 0.0`; computes per-joint `abs(q[t] - q[t-1])`, p99, max, and sets `max_relative_target[j] = max(min_cap_deg, round(max_delta[j] * margin_factor, 2))`.
  - `save_safety_config` / `load_safety_config` -> writes parent directory if needed and round-trips `SafetyConfig` via Pydantic JSON (`strict=True`).
  - `scripts/measure_teleop_deltas.py` sets `use_degrees=USE_DEGREES` explicitly, prompts the operator to hold the arm before disconnecting (`disable_torque_on_disconnect=True`), and when `--run-clamp-test` is passed commands a `+45 deg` jump on `shoulder_pan` (or configured joint) with the measured `max_relative_target` active, asserting the returned sent delta `<= cap + 1e-6`.
- **Tests:**
  - `test_pos_suffix_round_trip_and_ignores_extra_obs_keys`: `strip_pos_suffix` ignores camera keys and round-trips cleanly with `add_pos_suffix`; missing `.pos` key raises `ValueError`.
  - `test_compute_teleop_deltas_and_safety_json_round_trip` *(success test)*: synthetic trajectory with known step deltas produces expected p99, max, and `max_relative_target` (>= `min_cap_deg`), and round-trips through `save_safety_config` / `load_safety_config`.
  - `test_compute_teleop_deltas_rejects_invalid_inputs`: single-frame trajectory (`len < 2`), `margin_factor < 1.0`, or non-finite values raise `ValueError`.
- **Checks:**
  - `uv run python -c "import rustypot, serial; from lerobot.motors.feetech import FeetechMotorsBus; print('hardware deps ok')"`
  - `uv run pytest -v`
  - Hardware bring-up & verification (run interactively with physical SO-101 connected):
    - `uv run lerobot-find-port`
    - `uv run lerobot-calibrate ...` (leader & follower, `use_degrees=True`)
    - `uv run python scripts/measure_teleop_deltas.py --follower-port <PORT> --leader-port <PORT> --run-clamp-test`
- **Load:** `AGENTS.md`
- **Out:** MuJoCo sim-vs-real calibration (`I3b`), camera pre-flight (`I4`), dataset recording, or policy training.
- **Decisions:**
  - Add `"lerobot[feetech]==0.7.1"` extra to `pyproject.toml` so `scservo_sdk` is installed via `uv` instead of hand-writing serial servo drivers (*user*, *rule: build vs reuse*).
  - Store measured unit-specific safety caps in `configs/so101_safety.json` validated via Pydantic, keeping model constants and `PROVISIONAL_MAX_RELATIVE_TARGET` fallback in `so101_config.py` (*user*, industry separation of unit config vs model contract).
  - Split `I3` into `I3a` (`Hardware <-> LeRobot`) and `I3b` (`LeRobot <-> MuJoCo`) so physical bring-up and `homing_offset` calibration are completely isolated from MuJoCo alignment (*user*).
- **Done when:**
  - All unit tests pass (`uv run pytest -v`) and `scservo_sdk` imports cleanly.
  - Physical SO-101 leader and follower are calibrated with `lerobot-calibrate` (`use_degrees=True`) and move smoothly under manual teleop.
  - `configs/so101_safety.json` is recorded from real teleop deltas and blocks a deliberate unsafe jump on the real follower.
- **Kind:** delicate (physical hardware safety: wrong power supply voltage can burn servos, and `disable_torque_on_disconnect=True` drops the arm under gravity).
- **Learning:** `review` (review the safety delta logic and execute the physical bring-up step by step).
- **To decide:**
- **Evidence:** `uv run pytest -v` (17/17 passed); real SO-101 leader + follower calibrated (`use_degrees=True`), `configs/so101_safety.json` recorded at 30 Hz (`5.0–7.74 deg/tick`), and `--run-clamp-test` passed (`requested +45.0, sent delta 5.93 <= cap 6.02`).
