# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — later roadmap**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`.

## Completed and pushed to `publish/main`

- `ddb4f9e` obstacle scenario runner (1); `0347bc1` stop, replan and resume (2).
- `1c50640` configurable level virtual LiDAR (3); `1949587` robot and episode interfaces (4).
- `fe3439d` stance pose IK and preview; `f311595` supported stance execution (5).
- `7e4bfc5` push-recovery training loop (6): held-out success 27% to 50%, falls 73 to 50.
- The commit after `7e4bfc5` adds browser evaluation of that policy. Edge reproduces the Node outcomes on ten held-out pushes (baseline 1/10, policy 5/10). All 72 `npm run test:robot` tests, TypeScript, the build and Edge passed.

The six roadmap objectives are complete.

## Next concrete action

The roadmap's "Later" list comes next. Candidates:

- Improve recovery beyond 50%. A stepping response is likely needed for larger pushes.
- Loop closure and relocalization for mapping.
- Full-body clearance.
- A vetted Spot model and compatible controller, chosen only after checking licences and assets. Use `RobotEpisode` and the generic MuJoCo backend.

Ask the user which to start with, since each is a substantial direction.
