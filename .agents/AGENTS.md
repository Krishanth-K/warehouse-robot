# Workspace Rules — `startover`
> These rules apply to **all contributors**: human developers and AI agents alike.

---

## Git Branching & Merge Policy

### One branch per feature

Every new feature, fix, or change — no matter how small — **must be developed on its own dedicated branch**.

```
# Branch naming convention
feature/<short-description>     # new functionality
fix/<short-description>         # bug fix
refactor/<short-description>    # code restructure, no behaviour change
docs/<short-description>        # documentation only
```

Examples:
```
feature/arm-xacro
feature/ontology-authorize-service
fix/inbound-waypoint-coordinates
docs/update-readme
```

### How to start a feature

```bash
git checkout main
git pull
git checkout -b feature/<your-feature-name>
```

Do all work on this branch. Commit regularly with clear messages.

### Merging — REQUIRES OWNER REVIEW

**No branch may be merged into `main` without explicit review and approval by the project owner (@krish).**

This means:
- Open a Pull Request (or present the diff for review) when the feature is complete.
- The owner must explicitly say **"approved"** or **"merge it"** before merging.
- AI agents must **stop and request review** rather than merging autonomously.
- If working locally, do not run `git merge` or `git rebase` into `main` without that confirmation.

### What an AI agent must do

1. Develop the feature on the correct branch.
2. When the feature is complete, **report a summary** of all changes made.
3. **Ask the owner to review** before taking any merge action.
4. Only merge (or assist with merging) after receiving explicit owner approval.

### What is never allowed

- Merging directly into `main` without review — even for "trivial" fixes.
- Force-pushing to `main`.
- Squashing or rebasing shared history without owner approval.
- Opening and self-merging a PR in the same session.

---

*Last updated: 2026-07-01*
