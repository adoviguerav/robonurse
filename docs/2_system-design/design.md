# System design: robonurse

Mode: learning
Type: hardware-ml
Status: approved

Requirements: [1_interrogate.md](../1_interrogate.md)

## 1. Requirements and limits

- **Functions:** Features 1-7 and Stretch S1-S2 in [1_interrogate.md](../1_interrogate.md).
- **Hardware & where things run:**
  - **Robot:** 1 SO-101 arm pair (leader arm moved by hand for recording; follower arm with **5 arm joints + 1 gripper** controlled via USB serial) + 1-2 USB webcams (exact count confirmed on delivery).
  - **Local machine:** Apple M5 with 24 GB unified memory (macOS, MPS/CPU only, no local CUDA/TensorRT). Runs MuJoCo simulation (`robotstudio_so101`), teleop recording, and real-arm 30 Hz inference/eval.
  - **Cloud GPU:** Rented NVIDIA GPU (e.g., A100/L40S or Colab Pro) for training ACT and fine-tuning SmolVLA. Datasets and checkpoints sync via Hugging Face Hub.
- **Timing & compute targets:**
  - Control loop target: **30 Hz** (33.3 ms per motor step). Actual Mac M5 speed with SmolVLA will be measured on hardware first (no speculative backup architecture).
  - Demo/eval volume: 1 arm, 1 operator, roughly ~50 single-item demos (ACT) + ~100-150 multi-item demos (SmolVLA), and >= 10 rollouts per eval condition.

## 2. Flow and data

### Main flow: Running one evaluation trial (30 Hz closed loop)
1. **Trial start:** Operator places the medical kit (and any distractor) on the numbered mat slots, moves the follower arm to its home pose, and enters `(policy, condition, text_prompt)`. *(Stretch S2 voice wrapper runs upstream to turn speech into that exact text string before the loop starts.)*
2. **Synchronous 30 Hz control loop (`RobotClient` on Mac M5):** Every 33.3 ms, reads latest camera frame(s) + follower state (5 arm joints + 1 gripper), pops 1 target position vector from the local action queue, sends it to the follower servos (each servo's internal PID tracks its target), and logs per-tick timing (`motor_write_time`, source `chunk_id`, `obs_capture_time`).
3. **Asynchronous inference (`PolicyServer` on Mac M5):** When the action queue drops below half full, `RobotClient` sends `(camera frame(s), joint state, text prompt)` over local gRPC without freezing the arm; `PolicyServer` predicts the next action chunk, logs `chunk_receive_time`, drops actions for ticks that have already elapsed, and blends remaining future actions into the queue.
4. **Stop & trace saving:** Neither ACT nor SmolVLA emits a built-in "done" signal. The trial stops when (a) the operator presses stop once the item lands in the fixed tray, (b) emergency abort is triggered, or (c) the **30 s timeout** fires. Both the trial summary row and the rollout trace (camera video + raw per-tick latency timestamps) are saved for failure analysis.

### Offline flows
- **Demo recording:** Operator moves the **leader arm** (powered by its own servo supply with torque disabled) by hand; `lerobot-record` mirrors it to the **follower arm** at 30 Hz and records a `LeRobotDataset` (plus a per-episode layout sidecar recording `items_present` and `item_positions`), pushed to Hugging Face Hub. Training uses 2-3 fixed slot layouts so 1-2 held-out permutations remain genuinely unseen for eval condition `swapped`.
- **Cloud training:** Cloud GPU pulls the `LeRobotDataset` from Hugging Face Hub, trains the small baseline (ACT) or fine-tunes `smolvla_base`, and pushes the checkpoint + normalization stats back to Hugging Face Hub.

### Sequence diagram (Eval trial)
```mermaid
sequenceDiagram
    participant Op as Operator
    participant Runner as Eval Runner
    participant Client as "RobotClient (30 Hz)"
    participant HW as "SO-101 Follower + Cameras"
    participant Server as "PolicyServer (ACT / SmolVLA)"

    Op->>Runner: Start trial (policy, condition, prompt)
    Runner->>HW: Move arm to home pose
    Runner->>Client: Start episode (prompt, 30s timeout)

    loop Every 33.3 ms (30 Hz) until stop or 30s timeout
        Client->>HW: Read camera frame(s) + 5 arm joints + gripper
        HW-->>Client: observation (image, state)
        opt Action queue below threshold (async)
            Client-)Server: gRPC (image, state, prompt)
            Server--)Client: Next action chunk
            Client->>Client: Blend chunk into action queue
        end
        Client->>HW: Send next target positions
        Client->>Runner: Record tick + obs-to-action timestamps
    end

    Op->>Runner: Stop & label outcome
    Runner->>Runner: Save trial summary + rollout video/latency trace
```

### Data schema

**Training frame (`LeRobotDataset`, 30 Hz, hosted on HF Hub) + episode layout sidecar:**
| Field | Contents |
|---|---|
| `timestamp` | Frame time within episode |
| `observation.images.<cam>` | Synchronized RGB frame(s) stored as MP4 |
| `observation.state` | Current 5 arm joints + 1 gripper (`use_degrees=True`, gripper `[0, 100]`, see `D1`) |
| `action` | Target 5 arm joints + 1 gripper from leader arm |
| `task` | Text instruction (e.g., `"pass me the gauze"`) |
| `episode_layouts` *(sidecar)* | Per-episode `items_present` and `item_positions` (same keys as eval summary) |

**Eval trial log (local JSONL/CSV + saved video/raw-tick trace per rollout):**
- Summary row: `trial_id`, `policy` + checkpoint revision, `condition` (`single | seen | swapped | distractor | unseen_variant | unseen_category | lighting`), `prompt`, `requested_item`, `item_positions`, `success (0/1)`, `failure_mode` (`wrong_item | drop | timeout | none`), `failure_cause` (`data | model | setup | none`), `duration_s`, `trace_ref` (saved MP4 + raw latency timestamps).
- Per-tick raw log: `motor_write_time`, `chunk_id`, `obs_capture_time`, plus `chunk_receive_time` per chunk.
- Latency metrics computed from **pooled raw timestamps** across trials (never averaging per-trial p99s): (1) 30 Hz control-tick period/jitter (`p50`/`p99` vs 33.3 ms + empty-queue count), and (2) obs-to-action delay (`t_motor_write(first actually executed action of chunk k) - t_frame_capture(obs k)`).

### External dependencies & licences (verified 2026-12-12)
- [`huggingface/lerobot`](https://github.com/huggingface/lerobot): Apache-2.0
- [`lerobot/smolvla_base`](https://huggingface.co/lerobot/smolvla_base): Apache-2.0
- [`google-deepmind/mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie) (`robotstudio_so101`): Apache-2.0

## 3. Architecture

Three small repo areas (reusing LeRobot and MuJoCo Menagerie for drivers, recording, training, and inference):
- **`sim-and-robot`** *(Who: `AI, and I learn it first`)*: SO-101 bring-up, calibration/unit config, and Python script comparing real SO-101 vs simulated `robotstudio_so101` in MuJoCo.
- **`data-and-training`** *(Who: `AI, and I learn it first`)*: medical-kit recording configs (`lerobot-record`), dataset sanity checks, and reproducible cloud GPU training configs/scripts for ACT and SmolVLA.
- **`eval-and-runtime`** *(Who: `AI, and I learn it first`; Stretch S2 voice wrapper: `AI`)*: LeRobot 30 Hz runtime wrapper, pre-registered eval runner (30 s timer, operator labeling, video + raw latency trace saving, Wilson 95% CI & latency report), plus optional Stretch S1/S2 wrappers.

## 4. Decisions, trade-offs, and risks

### Decisions (Y-statements)
- **D1 · Joint units (`use_degrees=True`):** In the context of recording `LeRobotDataset` episodes and comparing real SO-101 angles against MuJoCo `robotstudio_so101`, we chose `use_degrees=True` for the 5 arm joints and `[0, 100]` for the gripper (over LeRobot's default normalized `[-100, 100]` arm range) to work in physical degrees and map cleanly to MuJoCo (`deg <-> rad` plus a per-joint zero-offset and sign map for the sim check only; datasets store raw calibrated degrees), accepting that every recording and inference command must pass the same unit config consistently. *(Revisit if: a target pretrained policy strictly requires normalized `[-100, 100]` inputs.)*
- **D2 · Fair ACT vs SmolVLA comparison (3 trainings):** In the context of comparing a non-language policy (ACT) against a language-conditioned VLA (SmolVLA) without confounding data volume, we chose 3 trainings: both ACT and SmolVLA trained on the exact same single-item dataset (~50 demos) for head-to-head picking, and SmolVLA alone trained on the multi-item dataset (~100-150 demos) evaluated against the analytic `1/N` chance baseline with unseen variants separated from unseen categories (over training non-language ACT on multi-item data or comparing models trained on different data sizes) to keep the single-item test apples-to-apples without wasting GPU time training a model that cannot read text prompts, accepting ~1-2 h extra cloud GPU time for the single-item SmolVLA run. *(Revisit if: we want a live video demo of non-language ACT failing on multi-item selection.)*
- **D3 · Plain LeRobot Python loop over ROS 2:** In the context of controlling one desktop USB SO-101 arm and 1-2 USB cameras from macOS Apple Silicon (where ROS 2 is not native), we chose LeRobot's native Python `RobotClient`/`PolicyServer` loop (over wrapping the arm in ROS 2) to move fast without Docker/USB passthrough friction, accepting that ROS 2 practice stays in later Linux/Jetson projects. *(Revisit if: moving to a Linux onboard computer with multiple independent sensors.)*
- **D4 · Operator stop, 30 s timeout, and full traces over a custom success detector:** In the context of evaluating ACT and SmolVLA (neither emits a built-in "done" signal), we chose operator keypress stop + hard 30 s timeout while saving both the summary row and full rollout video/raw latency timestamps (over building a custom vision success detector or saving only summary rows) to avoid detector bias in our benchmark and enable frame-by-frame failure analysis, accepting that a human must watch each trial. *(Revisit if: moving to autonomous real-robot RL in `v2`.)*
- **D5 · Cloud GPU training via Hugging Face Hub + measure real local Mac M5 inference first:** In the context of running on a Mac M5 24 GB with no local CUDA, we chose cloud GPU training (A100/L40S / Colab Pro) synced via Hugging Face Hub and local inference on Mac M5 measured directly on hardware (async gRPC client-server by default for both policies so the runtime interface is identical, with an optional sync timing check for ACT; over local Mac training or designing remote-inference fallback architectures before measuring) to keep inference simple and $0 while avoiding premature engineering, accepting localhost gRPC overhead in ACT's async measurement and modest cloud GPU rental cost for training. *(Revisit if: a local NVIDIA GPU is available or real Mac M5 measurements show queue starvation.)*

### Real risks and what we do today
1. **Physical arm safety:** A wild command could hit the table, and disconnecting LeRobot disables motor torque so the arm drops under gravity. *Today:* test in MuJoCo first, set LeRobot's per-step software jump cap (`max_relative_target`) slightly above normal recorded teleop step deltas so it blocks dangerous glitches without clipping real motion, and keep the power strip/plug within reach as a hardware cutoff if software freezes.
2. **Silent train-vs-run mismatch:** Mixing joint units (`deg` vs `[-100, 100]` or `deg` vs `rad`) or loading model weights with the wrong dataset normalization stats makes the arm miss silently with no runtime error. *Today:* centralize the `use_degrees=True` robot config (plus the sim-only `deg <-> rad`, zero-offset, and sign helper) in one place, and always save/load weights together with their `norm_stats` from the same Hugging Face Hub revision.
3. **Physical setup or macOS port drift:** Rebooting macOS can shift USB serial ports or camera indices, or a bumped camera / slippery prop can ruin a batch of demos. *Today:* keep the camera rigidly mounted, verify every prop is physically graspable by teleop before recording, and run a 5-second visual + motor check before each recording or eval session.

### Alignment with `1_interrogate.md`
No contradictions with [1_interrogate.md](../1_interrogate.md). (`1_interrogate.md` was updated to `Mode: learning` to match `dev-personal 0.3.9`, and its local-vs-remote inference open question is resolved provisionally to "measure local Mac M5 first" per `D5`.)

## 5. Open questions

- **Actual Mac M5 speed with SmolVLA:** measure real 30 Hz tick jitter and obs-to-action latency once SmolVLA runs locally.
- **Camera hardware in SO-101 delivery:** confirm whether the kit includes 0, 1, or 2 USB cameras on arrival.
- **Pinned LeRobot version:** pin exact `lerobot` version at repo setup so `RobotClient`/`PolicyServer` and `LeRobotDataset` v3 APIs stay stable.
