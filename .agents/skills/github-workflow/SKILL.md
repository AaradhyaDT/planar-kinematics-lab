---
name: github-workflow
description: Clean team Git & GitHub workflow for collaborative repositories (issue anchoring, branch isolation, conventional commits, PR peer review, zero AI attribution, zero secret leakage).
---

# Team GitHub Workflow

1. **Preflight:** Run `gh auth status` and `git status -sb` before branching or pushing.
2. **Issue first:** Track non-trivial tasks in a GitHub Issue with `- [ ]` acceptance tasks, owner assignee, and labels.
3. **Branch isolation:** Always branch off updated `main` as `<type>/<slug>-#<ID>` (`feat`, `fix`, `docs`, `cad`, `fw`, `sim`, `chore`). Never use `agent/`, `bot/`, or `tmp/` prefixes. Do not commit multi-step work directly to `main`.
4. **Conventional commits:** Keep messages clear and scoped (`feat(sim): ... (#12)`, `fix(fw): ... (#15)`, `docs(bom): ... (#18)`).
5. **No AI attribution:** Never add `Co-Authored-By`, "Generated with ...", or assistant trailers to commits, PRs, issues, or comments.
6. **Verify before push:** Check JS/Python syntax, firmware build (+ `nm` radio check), CAD bounds/manifold, and BOM/mass math before pushing.
7. **Pull Requests:** Open a PR linking `Closes #<ID>`, paste test/measurement proof (or screenshots/mass readings), and wait for **1 teammate review** before `Squash and merge` + delete merged branch.
8. **Safe Git hygiene:**
   - Never run bare `git push --force` (`--force-with-lease` only on your own feature branch if rebasing, never on `main`).
   - Pass multi-line Markdown bodies to `gh` using `--body-file <tmp.md>` (delete the temp file afterward) to prevent PowerShell/CMD truncation or `$` expansion.
   - Screen every commit for secrets, tokens, personal phone numbers/emails, local paths, and large binaries (`.gcode`, `.3mf`, `.elf`, `.bin`).
