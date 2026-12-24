from pathlib import Path

import mujoco
import numpy as np


DEFAULT_SCENE_PATH = Path("assets/robotstudio_so101/scene.xml")


def run_smoke_test(scene_path: Path, n_steps: int = 100) -> list[str]:
    """Load a MuJoCo scene, step simulation, verify finite state, and return joint names."""
    if not scene_path.exists():
        raise FileNotFoundError(f"MuJoCo scene XML not found: {scene_path}")

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)

    for step in range(n_steps):
        mujoco.mj_step(model, data)
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            raise RuntimeError(f"Non-finite simulation state detected at step {step}")

    return [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        for joint_id in range(model.njnt)
    ]


def main() -> None:
    joint_names = run_smoke_test(DEFAULT_SCENE_PATH, n_steps=100)
    print(f"Loaded {DEFAULT_SCENE_PATH} and stepped 100 ticks cleanly.")
    print(f"Joints ({len(joint_names)}):")
    for idx, name in enumerate(joint_names):
        print(f"  [{idx}] {name}")


if __name__ == "__main__":
    main()
