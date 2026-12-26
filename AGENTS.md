# AGENTS.md

Repository engineering conventions for `robonurse`.

## Project Documents

- Requirements: `docs/1_interrogate.md`
- System design: `docs/2_system-design/design.md` (`D1-D5`)
- Build plan: `docs/3_build-plan.md` (`M1-M4`, `I1-I13`)
- Issue specs: `docs/specs/`

## Workflow

- For unfamiliar hardware or tools, run a quick hands-on test with official commands first before writing a spec or custom code.
- Once the workflow is clear, build issue by issue (`I2`, `I3`, `I4`, ...):
  1. Write a short spec in `docs/specs/<issue>.md` and confirm before coding.
  2. Implement cleanly, verify with real commands, and review diffs.
  3. Commit with a verified, scoped Conventional Commit.

## Code Conventions

- All code identifiers (modules, classes, functions, variables, fields) are in English.
- Make important library defaults explicit when they affect physics, control, units, or safety (for example, MuJoCo `data.ctrl` initialization or XML `timestep`). Add a short, concise engineering comment noting why the line is explicit.
- Keep comments concise and production-grade (explain *why* or non-obvious invariants, never tutorial clutter or giant `# ===` section banners).
- Prefer `pydantic` v2 (`BaseModel`, `strict=True`) for structured configs, schemas, and JSON I/O, and `pathlib.Path` over `os.path`.
- Never reference internal doc, issue, or chat IDs (`D1`, `I2`, `I3`, `Part A`, `cold review`) in code comments, docstrings, or test names; code must be completely self-explanatory to any engineer reading it on GitHub.
- Never commit private coursework, local scratch files, or credentials.

## Verification

- Run tests with `uv run pytest -v`.
- Run relevant scripts via `uv run python scripts/<script>.py`.
- Nothing is marked done without command output evidence.

## Git & Commit Discipline

- Commit directly to `main` for standard issue work (use a short-lived branch only for risky throwaway experiments).
- Use Conventional Commits: `feat(I2): ...`, `fix(I2): ...`, `docs(I2): ...`, `test(I2): ...`, `chore: ...`.
- Keep commits atomic and scoped to one logical change. No WIP commits or unrelated file edits.
- Subject line: imperative mood, <= 72 characters. Add a short body explaining *why* and what was verified when non-trivial.
- Pre-commit gate (required before every commit):
  1. Run `uv run pytest -v` (and any relevant verification script).
  2. Run `git status` and `git diff --stat` to confirm only intended files are included.
  3. Confirm the proposed commit message with the user before running `git commit`.
- Tag completed milestones (for example, `m1-arm-ready`, `m2-act-baseline`).
