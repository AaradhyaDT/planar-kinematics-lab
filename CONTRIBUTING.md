# Contributing — Autonomous Sumo Team Guide

This guide keeps our 4-person EPC × RBTC team moving fast without breaking CAD, firmware, or strategy.

## 1. Basic Git Flow (No Custom Scripts Needed)
```bash
git checkout main && git pull
git checkout -b feat/your-task-#12
# ... edit files, verify locally ...
git add -A
git commit -m "feat(scope): short summary (#12)"
git push -u origin feat/your-task-#12
```
Open a Pull Request linked to the issue (`Closes #12`) and request review from one teammate before merging (`Squash and merge`).

## 2. Using the Shared AI Skills (`.agents/skills/`)
Copy or point your AI coding tool (Antigravity, Claude Code, Codex, OpenCode, Cursor) to any skill in `.agents/skills/`:
- **Onboarding a new chat / agent:** Tell it to read `AGENTS.md` and `.agents/skills/autonomous-sumo-context/SKILL.md`.
- **Chassis / 3D prints:** `.agents/skills/freecad/SKILL.md` and `.agents/skills/print-forge-dfm/SKILL.md`.
- **ESP32-S3 wiring & firmware:** `.agents/skills/esp32-sumo-firmware/SKILL.md`.
- **Git & PRs:** `.agents/skills/github-workflow/SKILL.md` and `.agents/skills/pr-review-toolkit/SKILL.md`.
- **Planning a big feature:** `.agents/skills/feature-dev/SKILL.md`.
- **Writing the Yantra X PDF:** `.agents/skills/sec13-tech-doc/SKILL.md`.

## 3. Keeping Everything Rule-Safe
- Update `docs/chassis-mech.md` mass budget any time you add/swap hardware — weigh parts on a `0.1 g` scale.
- Never commit personal keys, phone numbers, tokens, `.gcode`, `.3mf`, or large build artifacts.
- Tag measurements honestly (`measured`, `spec sheet`, `calculated`, `estimated`).
