# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — simulation training loop**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`.

## Completed and pushed to `publish/main`

- `ddb4f9e` six-case isolated obstacle scenario runner (objective 1).
- `0347bc1` stop, replan and resume in one physics episode (objective 2).
- `1c50640` configurable level virtual LiDAR (objective 3).
- `1949587` reusable robot and episode interfaces (objective 4).
- `fe3439d` stance pose IK and feasibility preview (objective 5, first part).
- The commit after `fe3439d` adds supported stance execution (objective 5 complete). Ten declared stances settle within 0.41 mm and 0.31°, peak tilt 0.87°, with zero prohibited contacts in 25,000 audited substeps. All 68 `npm run test:robot` tests, TypeScript, the build and Edge passed.

## Next concrete action

Objective 6, a small simulation training loop. Start with supported standing recovery or stance reaching on `RobotEpisode`, reusing `SupportedStanceController` as the baseline. Define observation and action contracts, rewards, termination, seeded resets with a perturbation, and a frozen 100-episode held-out evaluation reporting success, falls, limit violations and effort. An external training process must produce checkpoints and ONNX export, and ONNX inference must agree with the training runtime. Check the available Python/ML tooling before choosing a trainer, and avoid unnecessary installs. Bound training runs.
