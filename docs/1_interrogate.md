# robonurse

Mode: learning
Status: approved

## Objective

Build and publish a real-robot medical-supply assistant on an SO-101 desktop arm: given a mixed tabletop kit of graspable medical supplies (plus non-medical distractors) and a text command (*"pass me the gauze / syringe / vial"*), the arm picks the requested item and delivers it to a fixed handover tray.

**Motives and how they combine:**
1. **Signal for companies (drives `v1` alongside learning, `Mode: learning`):** Prove real-robot policy deployment, pre-registered evaluation with confidence intervals, measured closed-loop latency, and reproducible open-source engineering for robot learning engineer roles. *Finished when:* a robotics engineer or hiring manager grasps the project and results from the README and video in 30 seconds (spot-checked by 1-2 engineers), and every design choice and failure mode holds up under technical scrutiny.
2. **Master robotics fundamentals:** Build hands-on fluency across kinematics, simulation, imitation learning, VLAs, closed-loop evaluation, and real-time inference. *Finished when:* every underlying concept and trade-off can be explained and defended from first principles without notes.
3. **Open source:** Publish reproducible code, evaluation protocol, Hugging Face datasets, and trained checkpoints. *Finished when:* a fresh clone in a clean environment reproduces dataset loading and the eval/inference pipeline from the README alone.
4. **Applied research (`v2`, after `v1` ships):** Reuse the same arm, setup, and eval harness for three research tracks (World Action Model vs VLA, Code/VLA Router, RL from failures vs more demos). *Finished when:* reproducible experiments with defensible numbers answer each question. *(Literature review for `v2`, including SkipVLA overlap check, is deferred to `v2`.)*

**Why a project is needed (cheaper alternatives rejected):**
- Guided single-object tutorials (e.g., NVIDIA's identical-vials SO-101 course) will be duplicated by many candidates and do not test language-conditioned multi-object selection or unseen-item generalization.
- Simulation-only projects miss the #1 hiring requirement across target roles (physical robot deployment).

## Problem

1. **Experience gap:** Robot learning roles overwhelmingly require running learned policies on physical hardware with serious evaluation and latency measurement; simulation alone does not close that gap.
2. **Benchmark gap on accessible hardware:** Existing medical-handover VLA work ([RoboNurse-VLA](https://arxiv.org/abs/2409.19590)) has no public code or dataset, while accessible SO-101 tutorials focus on uniform single-object tasks.

Using a mixed medical-supply kit gives a concrete, verifiable task:
- Selecting a named supply genuinely requires language conditioning, making a single-task policy vs a language-conditioned VLA comparison meaningful.
- Heterogeneous items (soft gauze packet, bandage roll, capped plastic syringe, tape roll, capped plastic vial) stress a 2-finger gripper across varied geometries.
- Approaching a tabletop slot and placing into a fixed tray cleanly separates free-space motion from contact grasping for `v2`.

## Today

- Academic robotic scrub-nurse work ([RoboNurse-VLA](https://arxiv.org/abs/2409.19590), 2024) targets heavy 7B models on lab hardware and lists `Code(coming soon)` with no public dataset ([robonurse-vla.github.io](https://robonurse-vla.github.io)).
- Guided SO-101 courses ([NVIDIA SO-101 Sim-to-Real](https://docs.nvidia.com/learning/physical-ai/sim-to-real-so-101/latest/index.html)) pick uniform identical vials rather than language-conditioned heterogeneous kits with unseen items and distractors.
- If nothing is built, the physical-robot gap stays open and `v2` research questions have no real-robot testbed.

## Evidence

- **Hiring signal:** Across 24 European/international robotics postings reviewed manually plus a third-party 586-posting count ([@0x_meden](https://x.com/0x_meden/status/2128442076589113608), directional signal, not a formal survey), physical robot experience is the #1 requirement (65% of engineering/research roles), independent of robot morphology.
- **Closed prior work:** [RoboNurse-VLA](https://arxiv.org/abs/2409.19590) ([project page](https://robonurse-vla.github.io), verified 2026-12-12) still has `Code(coming soon)` and its dataset link commented out.

## Already exists

| Project / Source | What it covers | Decision |
|---|---|---|
| [LeRobot](https://github.com/huggingface/lerobot) + [lerobot/smolvla_base](https://huggingface.co/lerobot/smolvla_base) + [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) | SO-101 drivers, teleoperation, `LeRobotDataset`, imitation/VLA policies, async inference | **Reuse.** Build the medical kit benchmark, datasets, eval harness, and latency tooling on top. |
| [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) (`robotstudio_so101`) | Official MuJoCo physics model of the SO-101 arm | **Reuse** to verify simulated vs real SO-101 joint angles and kinematics. |
| [RoboNurse-VLA](https://arxiv.org/abs/2409.19590) ([web](https://robonurse-vla.github.io)) | Voice-driven surgical instrument handover (SAM 2 + OpenVLA 7B); no public code or data | **Build anyway.** Fully open code, data, and reproducible benchmark on a ~226 EUR SO-101. |
| [NVIDIA SO-101 Sim-to-Real](https://docs.nvidia.com/learning/physical-ai/sim-to-real-so-101/latest/index.html) | Guided sim-to-real tutorial picking identical vials | **Drop / do not copy.** Too uniform; plastic vials are just one item in a heterogeneous kit here. |

## Appetite

**Target: December 30, 2026.** Push full pace to finish the complete `v1` scope; if finished early, pull `v2` forward immediately. Start with MuJoCo simulation and kinematics while the SO-101 is in transit, and learn prerequisite fundamentals alongside building.

## MVP (in)

| Feature | Acceptance criteria |
|---|---|
| **1. Real SO-101 ready & sim-verified** | Physical SO-101 calibrated, commanded reliably from Python, and joint angles cross-checked against simulated `robotstudio_so101` in MuJoCo. |
| **2. Repeatable tabletop medical testbed** | Rigidly mounted camera(s), high-friction mat with numbered slots, fixed marked handover tray, 4-5 graspable medical training items (well under ~500 g third-party payload spec; verify on hardware; no glass or flat loose gauze), 2-3 held-out unseen medical variants, and >= 1 non-medical distractor (e.g., deodorant). Every training and held-out item passes a manual grasp check before recording demos. |
| **3. Small single-task policy baseline** | Own single-item teleoperated demonstration dataset recorded and inspected; small non-language policy trained and evaluated on the real SO-101 with per-trial logs. |
| **4. Multi-item language-conditioned VLA** | Own multi-item text-prompted demonstration dataset recorded across the medical kit; open VLA fine-tuned on the same setup and evaluated on text instructions (*"pass me the gauze / syringe / vial..."*) delivering the requested item into the fixed tray. |
| **5. Pre-registered real-robot evaluation & failure analysis** | Protocol frozen before final runs: **>= 10 rollouts per condition**, **Wilson 95% CI**, binary success = **correct requested item grasped and released inside the fixed tray within 30 s** (wrong item, drop, or timeout = fail). Tests: (a) **single-item picking** (small policy vs VLA head-to-head), (b) **multi-item selection** on seen items (VLA vs non-language/chance baseline), (c) **swapped positions**, (d) **non-medical distractor(s)** unseen during training (must be ignored when requesting a medical item), (e) **unseen medical items** (new physical variants of known supply types; any brand-new category reported separately), and (f) **lighting shift**. Concrete failures categorized by root cause (data, model, or hardware/setup). |
| **6. End-to-end latency benchmark** | End-to-end control-loop latency (camera capture + preprocessing + inference/network + motor command, p50 and p99) measured on real hardware for both policies against the **30 Hz** SO-101 control-loop target. |
| **7. Public portfolio release** | Public `robonurse` GitHub repo with reproduction docs, datasets and weights on Hugging Face Hub, real-robot demo video (including failures), passing a clean-environment fresh-clone dry-run of dataset loading and the inference/eval pipeline, with zero private course material leaked. |

## Stretch (`v1` if time permits)

| Feature | Acceptance criteria |
|---|---|
| **S1. Inference optimization check** | Export policy to ONNX (or TensorRT if NVIDIA GPU available) and compare end-to-end p50/p99 latency and real-robot task success before vs after. |
| **S2. Thin voice demo wrapper** | Decoupled speech-to-text wrapper feeds the same text prompt interface for live/video demos, kept strictly outside the text-prompted evaluation and latency benchmarks. |

## Out

- **Clinical sterility, medical safety, or hospital certification:** Desktop ~226 EUR manipulation prototype, not clinical hardware.
- **Hand-to-hand delivery to a human hand:** Fixed marked tray is used for reproducible benchmarking (hand-to-hand is at most an unbenchmarked demo clip).
- **Robot-level active refusal / no-op training** (*"pass me the deodorant"* -> stay still): Out of `v1`; non-medical items are tested as visual distractors on the table.
- **Advanced research tracks (`v2` after `v1` ships):** (1) World Action Model vs VLA, (2) Code/VLA Router (including its 1-day simulation feasibility check), and (3) RL from real-robot failures vs more demonstrations. Literature review for these tracks is deferred to `v2`.
- **C++ control/inference rewrite:** Deferred until Feature 6 latency numbers show whether Python misses the 30 Hz budget.
- **ROS 2, classical MPC/LQR, and mobile bases:** Outside `robonurse` scope.
- **Private course homework solutions:** Strictly excluded from this public repository.

## Rabbit holes

- **Hardware arrival or setup delays** (late SO-101 delivery, missing cameras, duplicate motor IDs, wrong power supply): Complete MuJoCo simulation and kinematics while waiting; inspect box contents, camera availability, servo voltage labels, and unique motor IDs before powering up.
- **Physical setup drift and ungraspable props:** Lock camera mount rigidly, use a high-friction mat with numbered slots and a fixed tray, and test physical graspability of every item via teleoperation before recording datasets.
- **Endless tweaking or weak evaluation:** Freeze the pre-registered eval protocol (>= 10 rollouts/condition, Wilson 95% CI, 30 s binary rule) before final runs and report honest numbers + failure modes rather than cherry-picked clips.
- **ASR contaminating policy metrics:** Keep any voice wrapper strictly outside the text-prompted benchmark and latency measurements.

## Failure

Top three ways `v1` could fail by December 30, and where each is handled:
1. **Time crunch + arm delivery/setup delay** (shipping slip or hardware issue leaves too little time for real-robot eval) -> handled in *Appetite*, *Stretch* separation, and *Rabbit holes*.
2. **Unrepeatable physical setup / noisy demos** (camera moves or props slip from the 2-finger jaw) -> blocked by *MVP Feature 2* and *Rabbit holes*.
3. **Unconvincing evaluation** (too few rollouts, bundled variables, or cherry-picked clips) -> blocked by *MVP Feature 5* and *Rabbit holes*.

## Success

- **Showcase / hiring signal:** A robotics engineer grasps the setup and results in 30 seconds; claims are backed by pre-registered real-robot numbers (>= 10 rollouts/condition, Wilson 95% CI), measured 30 Hz end-to-end p50/p99 latency, and honest root-cause failure analysis.
- **Fundamentals mastered:** All core robotics concepts used in `v1` (kinematics/MuJoCo, imitation learning, VLAs, closed-loop evaluation, real-time inference) can be explained and defended from first principles without notes.
- **Open-source reproducibility:** Clean-environment fresh clone reproduces README setup, Hugging Face dataset loading, and inference/eval pipeline, with zero private course material leaked.

## Decisions

- **2026-12-12:** Write all `robonurse/docs/` in English for the public international portfolio.
- **2026-12-12:** Set `Mode: learning` for `v1` (depth on understanding every core piece plus evaluation rigor, latency, failure analysis, and reproducibility).
- **2026-12-12:** Keep repository name `robonurse`, reuse LeRobot and MuJoCo Menagerie (`robotstudio_so101`), and cite `RoboNurse-VLA (2024)` factually in `Already exists`.
- **2026-12-12:** Exclude clinical sterility, medical safety, and certification explicitly in `Out`.
- **2026-12-12:** Set `v1` target to December 30, 2026; park WAM, Code/VLA Router, RL on failures, and C++ porting for `v2` (pulling `v2` forward if `v1` finishes early).
- **2026-12-12:** Keep text prompts as the core interface; move voice wrapper and ONNX/TensorRT into `Stretch`; include unseen non-medical distractors (e.g., deodorant) as a separate eval condition in `v1` and leave robot-level no-op refusal out of `v1`.
- **2026-12-12:** Lock minimum evaluation floor: >= 10 rollouts/condition, Wilson 95% CI, 30 s binary tray-delivery rule, unbundled conditions, and head-to-head single-item + multi-item-vs-chance comparison.

## Open questions

- **Camera hardware in delivery:** Does the SO-101 kit include 0, 1, or 2 USB cameras? *How to find out:* inspect box on arrival; order 1-2 USB webcams immediately if missing.
- **Exact physical prop list:** Which specific 4-5 medical training items, 2-3 held-out unseen variants, and non-medical distractor(s) pass the 2-finger grasp check? *How to find out:* manual leader-follower grasp check once calibrated.
- **Local vs remote inference host for VLA:** Can the local host hit 30 Hz synchronously, or does the VLA need async client-server inference on a GPU host? *How to find out:* benchmark during `system-design` and policy integration.
- **Whether C++ porting is warranted:** Does Python meet the 30 Hz budget? *How to find out:* decide from Feature 6 p50/p99 latency results.

## Design notes

- Build on `LeRobot` (`LeRobotDataset` v3, `ACT` as the small single-task baseline, `lerobot/smolvla_base` as the lightweight VLA, and async client-server gRPC inference if SmolVLA exceeds local 30 Hz latency; specific model names remain swappable).
- Use `MuJoCo` on CPU with `robotstudio_so101` from MuJoCo Menagerie for simulation practice and real-vs-sim joint-angle verification; verify servo voltage (7.4V vs 12V) and unique motor IDs during hardware bring-up.
- Arrange the tabletop workspace with a clear split between free-space transit and contact grasping so `v2`'s Code/VLA Router can reuse the exact same environment.
- Train policies on external GPU (Colab or rented GPU); measure full end-to-end loop latency (camera + preprocessing + network/inference + motor command, p50 and p99) rather than isolated forward pass.
- Keep optional Stretch items (`mic -> Whisper -> text` voice wrapper, ONNX/TensorRT export) strictly decoupled from the core text-prompted benchmark.
- In `docs/3_build-plan.md`, enforce mandatory `Learn before:` links to the personal robotics study map (kinematics/MuJoCo + Jacobian/PID before M1; imitation learning + MSE vs cVAE vs Flow Matching comparison before training ACT in M2), keeping all private course solutions strictly outside this public repo.
