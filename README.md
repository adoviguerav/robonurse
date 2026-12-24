# robonurse

Tabletop SO-101 robot arm acting as a medical-supply assistant: picks a requested item by text prompt from a mixed tabletop kit and delivers it to a fixed handover tray.

## Quickstart (clean clone)

Requires [`uv`](https://docs.astral.sh/uv/) and Python 3.12.

```bash
uv sync --frozen
uv run python scripts/sim_smoke.py
uv run pytest tests/test_sim_smoke.py -v
```

## Project docs

- Requirements: [docs/1_interrogate.md](docs/1_interrogate.md)
- System design: [docs/2_system-design/design.md](docs/2_system-design/design.md)
- Build plan: [docs/3_build-plan.md](docs/3_build-plan.md)

## Attribution

- `assets/robotstudio_so101/` is vendored from [`google-deepmind/mujoco_menagerie`](https://github.com/google-deepmind/mujoco_menagerie/tree/3abca2e302625cec9429c49806121ea2855cef81/robotstudio_so101) at commit `3abca2e302625cec9429c49806121ea2855cef81` (Apache-2.0, see `assets/robotstudio_so101/LICENSE`).
