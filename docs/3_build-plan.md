# Plan: robonurse

Requirements: [1_interrogate.md](1_interrogate.md) · Design: [2_system-design/design.md](2_system-design/design.md) · Learning: private study repo `Study_like_a_pro/ia_study/robotics/` (`index.md` & `learning_plan.md`)

## v1 (MVP)

Status: approved
Order: M1 (sim + hardware bring-up foundation, sim first while arm is in transit) -> M2 (first end-to-end path: dataset -> ACT -> 30 Hz runtime + logged metric) -> M3 -> M4

### M1: Arm ready & sim-verified · build · done

- **Goal:** Have a reproducible Python environment, shared SO-101 config/unit helpers, verified MuJoCo `robotstudio_so101` simulation, and (once the arm arrives) a calibrated real SO-101 verified against MuJoCo plus a 5-second hardware pre-flight check.
- **Delivers:** Working `uv` repo (`lerobot` and `mujoco` pinned), shared `sim-and-robot` config (`use_degrees=True`, `deg <-> rad` + per-joint zero-offset/sign map, LeRobot `max_relative_target`), calibrated real SO-101 verified against MuJoCo on held-out poses, and 5-second motors + camera pre-flight check.
- **Covers:** Feature 1 (and clean-clone setup docs for Feature 7) in `1_interrogate.md`.
- **Touches:** `sim-and-robot` in `2_system-design/design.md` (`D1`, `D3`).
- **Learn before:** `5.1 · Simulators` (`passed`), `1.1 · Describing a robot` (`passed`), and `5.0 · Hardware bring-up & safety` (`pending`) in private `index.md`, including MuJoCo tutorial and private ETH HW2 exercises 1 & 2 (rigid transforms, damped least-squares Jacobian IK, closed-loop PID; solutions stay strictly in the private study repo).
- **Plan decisions:** Start with `I1` and `I2` in simulation while the SO-101 is in transit, and separate `I3` (arm calibration + sim-vs-real check) from `I4` (motors + camera pre-flight) so a missing camera on delivery never blocks arm bring-up.
- **Depends on:** none.
- **Size:** M.
- **Open questions:** Exact `lerobot` version to pin (`I1`); camera count included in SO-101 delivery (`I4`); empirical zero-offset/sign map and real teleop step deltas (`I3`).

#### I1: Bootstrap repo & MuJoCo `robotstudio_so101` smoke test · done · [spec](specs/I1-repo-mujoco-bootstrap.md)
- **What:** Initialize the `robonurse` Python project with `uv`, pin `lerobot` and `mujoco` in the lockfile, document the quickstart in the README, and add a minimal script that loads the official `robotstudio_so101` model (Apache-2.0, MuJoCo Menagerie) and steps simulation cleanly without hardware attached.
- **Why:** Establishes the reproducible environment and verifies the exact SO-101 simulation model today without waiting on shipping.
- **Depends on:** none.
- **Acceptance:**
  - Following the README setup instructions from a clean clone runs the smoke script, loads `robotstudio_so101`, steps 100 simulation ticks with zero NaNs/errors, and prints the 5 arm joint names + gripper.
  - `lerobot` and `mujoco` versions are pinned in the lockfile, and zero private course files exist in `robonurse`.
- **Out:** Real SO-101 USB drivers, leader-follower calibration, or policy training.

#### I2: Shared SO-101 config, unit/offset helper & MuJoCo pose check · ✅ · [spec](specs/I2-so101-config-sim-pose-check.md)
- **What:** Create the single shared `sim-and-robot` configuration module pinning `D1` (`use_degrees=True` for the 5 arm joints, `[0, 100]` for the gripper), the sim-only `deg <-> rad` + per-joint zero-offset/sign converter, and a provisional LeRobot `max_relative_target` config. Add a script that commands safe test poses in MuJoCo and checks joint limits and conversion accuracy.
- **Why:** Prevents silent unit/calibration mismatches (`Risk 2`) and establishes the shared robot config before powering real servos or recording datasets.
- **Depends on:** `I1`.
- **Acceptance:**
  - Commanding test poses in MuJoCo reaches targets within joint limits, and `deg -> rad -> deg` round-trips match within 0.01 deg across all 5 arm joints.
  - Provisional `max_relative_target` config clamps an unsafe jump cleanly in simulation (final value set from real teleop deltas in `I3`).
- **Out:** Connecting to physical servos, measuring real teleop deltas, or recording datasets.

#### I3a: Real SO-101 bring-up, LeRobot calibration & teleop safety · ✅ · [spec](specs/I3a-real-so101-bringup-safety.md)
- **What:** Install `lerobot[feetech]`, inspect the delivered SO-101 kit (power supply voltage, USB ports, unique motor IDs), calibrate leader and follower arms with LeRobot (`use_degrees=True`, `homing_offset` + mechanical stops), measure real manual teleop per-step deltas to write `configs/so101_safety.json`, and verify that clamping blocks a deliberate unsafe jump on the real follower.
- **Why:** Isolates the `Hardware <-> LeRobot` boundary so the physical SO-101 is alive, calibrated in physical degrees, and safety-clamped before introducing MuJoCo alignment.
- **Depends on:** `I2` (and physical SO-101 delivery).
- **Acceptance:**
  - Leader and follower arms are calibrated via `lerobot-calibrate` (`use_degrees=True`) and move smoothly under manual teleop.
  - `configs/so101_safety.json` is recorded from measured manual teleop deltas (slightly above normal motion) and blocks a deliberate unsafe jump on the real follower.
- **Out:** MuJoCo sim-vs-real alignment (`I3b`), camera setup/pre-flight (`I4`), dataset recording, or policy training.

#### I3b: Sim-vs-real calibration & held-out angle check · ✅ · [spec](specs/I3b-sim-real-calibration-check.md)
- **What:** Fit the per-joint `sign` and `offset_deg` map between the calibrated real SO-101 and MuJoCo `robotstudio_so101` on calibration poses (`>= 15 deg` span per joint), save `configs/so101_sim_calibration.json`, and verify physical vs simulated joint angles on 3 disjoint held-out poses.
- **Why:** Isolates the `LeRobot <-> MuJoCo` boundary and validates the sim-vs-real kinematic match without circular testing or camera dependency.
- **Depends on:** `I3a`.
- **Acceptance:**
  - On 3 held-out test poses disjoint from the calibration poses, real SO-101 arm angles match simulated `robotstudio_so101` within **< 3 deg** per joint across all 5 arm joints.
- **Out:** Physical motor setup or teleop safety measurement (`I3a`), camera pre-flight (`I4`), dataset recording, or policy training.

#### I4: 5-second macOS hardware pre-flight check (motors + camera) · ✅ · [spec](specs/I4-hardware-preflight-check.md)
- **What:** Add a fast pre-flight script for macOS that verifies stable USB serial connection, confirms all 6 servo IDs (5 arm joints + gripper) respond with readable positions, and opens the configured USB camera(s) at 30 fps with a quick visual preview (`Risk 3`).
- **Why:** Catches macOS port/camera swaps or dead servos in 5 seconds before wasting hours recording misaligned demos or invalid eval runs.
- **Depends on:** `I3a` (and camera availability).
- **Acceptance:**
  - Script verifies all 6 servo IDs respond with readable positions and confirms camera resolution/30 fps preview before exiting 0.
  - Fails fast with a clear error message if a servo ID is missing or the expected camera stream cannot open.
- **Out:** Dataset recording or policy inference.

---

### M2: Medical kit, ACT baseline & 30 Hz runtime · build · todo

- **Goal:** Verify the physical medical kit, record ~50 single-item demos into `LeRobotDataset` with `episode_layouts`, train ACT on cloud GPU, and run the first true end-to-end real-arm rollouts through the 30 Hz async runtime + raw latency logger (`D5`).
- **Delivers:** Validated medical kit + mat/tray setup, public single-item `LeRobotDataset` + `episode_layouts` on HF Hub, trained ACT checkpoint + bundled `norm_stats` on HF Hub, and working local Mac M5 30 Hz async runtime + raw tick/obs-to-action logger verified with real ACT rollouts.
- **Covers:** Features 2, 3, and runtime plumbing for Feature 6 in `1_interrogate.md`.
- **Touches:** `data-and-training`, `eval-and-runtime` in `2_system-design/design.md` (`D1`, `D4`, `D5`).
- **Learn before:** `3.1 · Demonstration data and teleoperation` (`pending`) and `3.2 · Imitation learning` (`pending`) in private `index.md` — focus on **Action Chunking, Flow Matching/Diffusion, and covariate shift/DAgger** (treat ACT as a fast ~20-min GPU baseline/smoke test, not a deep cVAE detour), plus private ETH HW1 and HW3 ex. 1 (**MSE vs cVAE vs Flow Matching**; solutions stay strictly in the private study repo).
- **Depends on:** `M1`.
- **Size:** M.

#### I5: Physical medical kit grasp check & single-item teleop dataset (~50 demos)
#### I6: Reproducible cloud GPU ACT training & checkpoint verification
#### I7: Local Mac M5 30 Hz async inference wrapper, raw latency logger & first real ACT rollouts

---

### M3: Multi-item language-conditioned VLA (SmolVLA) · build · todo

- **Goal:** Record ~100-150 multi-item text-prompted demos across 2-3 fixed training slot layouts (holding out 1-2 permutations for `swapped`), fine-tune SmolVLA on both the single-item dataset (fair head-to-head per `D2`) and the multi-item dataset, and verify both checkpoints on the real SO-101 using the `M2` 30 Hz runtime.
- **Delivers:** Public multi-item `LeRobotDataset` + `episode_layouts` on HF Hub, two versioned SmolVLA checkpoints (`single_item` and `multi_item`) with bundled `norm_stats`, and verified local Mac M5 30 Hz execution.
- **Covers:** Feature 4 (and `D2` fair-comparison setup for Feature 5) in `1_interrogate.md`.
- **Touches:** `data-and-training`, `eval-and-runtime` in `2_system-design/design.md` (`D1`, `D2`, `D3`, `D5`).
- **Learn before:** `3.3 · VLA (Vision-Language-Action)` (`pending`) in private `index.md`.
- **Depends on:** `M2`.
- **Size:** M.

#### I8: Multi-item medical kit dataset (~100-150 demos) with controlled slot layouts
#### I9: Cloud GPU SmolVLA fine-tuning (single-item fair run + multi-item run) & local 30 Hz check

---

### M4: Pre-registered eval, latency benchmark & public release · build · todo

- **Goal:** Freeze the evaluation protocol in Git, run >= 10 rollouts per condition comparing ACT vs SmolVLA (single-item) and SmolVLA vs `1/N` chance (multi-item across `seen`, `swapped`, `distractor`, `unseen_variant`, `unseen_category`, `lighting`), compute Wilson 95% CIs and pooled 30 Hz / obs-to-action latency, analyze failures, and publish the clean repo + video.
- **Delivers:** Git-tagged frozen eval protocol, full trial JSONL + MP4/raw-latency traces, statistical & failure-attribution report, clean-environment fresh-clone dry-run, and public GitHub + HF Hub release + demo video *(plus optional Stretch S1 ONNX check and S2 thin voice demo wrapper if time permits)*.
- **Covers:** Features 5, 6, 7 (and optional Stretch S1, S2) in `1_interrogate.md`.
- **Touches:** `eval-and-runtime` (and repo-wide release check) in `2_system-design/design.md` (`D2`, `D4`, `D5`).
- **Learn before:** `4.1 · Evaluating a robot policy` (`pending`) and `5.2 · Real-time and edge inference` (`pending`) in private `index.md`.
- **Depends on:** `M3`.
- **Size:** M.

#### I10: Freeze eval protocol & build eval runner + pooled CI/latency report script
#### I11: Execute pre-registered real-robot evals (ACT vs SmolVLA) & root-cause failure analysis
#### I12: Public portfolio release, fresh-clone dry-run, private-leak audit & demo video
#### I13: *(Stretch S1/S2, optional)* ONNX latency check & decoupled voice demo wrapper

---

## Later (`v2` research milestones, prioritized by 2026 real-robot impact)

- **R1 · Post-training with Residual RL / HIL-SERL on real SO-101 (Priority #1 · `question` milestone, `Learn before: 3.5, 3.6` + private ETH HW4):** Freeze the best base policy (`SmolVLA`) and train a lightweight residual policy from real-robot failures and human interventions (HIL-SERL / Res-HIL) vs adding more teleop demonstrations on the exact failure modes uncovered in M4, targeting >95% continuous success (`1_interrogate.md`, `learning_plan.md`).
- **R2 · Multi-frequency System 2 + System 1 & Code/VLA Router (Priority #2 · `question` milestone, `Learn before: 2.1` if camera-to-3D is needed):** Pair a slow VLM supervisor/planner (`S2`, ~1–2 Hz for subgoals and failure detection) with fast `SmolVLA` (`S1`, 30 Hz), and run the Code/VLA Router experiment (1-day throwaway gate check: SkipVLA overlap + zero-shot phase accuracy -> LIBERO sim -> real SO-101 free-space code vs contact VLA hybrid) (`1_interrogate.md`, `ideas_locas.md`).
- **R3 · World Action Model vs VLA (Optional · `question` milestone, `Learn before: 3.4`):** Fine-tune an open lightweight WAM (FastWAM, VLA-JEPA, Cosmos3 Edge, or GR00T) on the same multi-item dataset if feasible on rented GPU and run the exact M4 protocol against ACT and SmolVLA (`1_interrogate.md`, `learning_plan.md`).
- **C++ real-time control/inference loop (`Learn before: 5.3`):** Revisit only if M4 pooled latency measurements show Python cannot hold 30 Hz (`1_interrogate.md`, `D5`).
