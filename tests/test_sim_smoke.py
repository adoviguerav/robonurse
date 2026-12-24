from pathlib import Path

import pytest

from scripts.sim_smoke import DEFAULT_SCENE_PATH, run_smoke_test


def test_robotstudio_so101_smoke_steps_cleanly() -> None:
    joint_names = run_smoke_test(DEFAULT_SCENE_PATH, n_steps=100)
    assert len(joint_names) == 6
    assert all(isinstance(name, str) and len(name) > 0 for name in joint_names)


def test_missing_scene_raises_file_not_found() -> None:
    with pytest.raises(FileNotFoundError):
        run_smoke_test(Path("assets/nonexistent.xml"))


def test_core_dependencies_importable() -> None:
    import lerobot
    import mujoco

    assert lerobot.__version__
    assert mujoco.__version__
