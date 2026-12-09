# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — coupled pose and IK experiments**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`.

## Completed and pushed to `publish/main`

- `ddb4f9e` six-case isolated obstacle scenario runner (objective 1).
- `0347bc1` stop, replan and resume in one physics episode (objective 2).
- `1c50640` configurable level virtual LiDAR (objective 3). 64 rays at 10 Hz with noise, dropout and latency passed the corner route; 5 Hz is asserted to stop with tracking loss.
- The commit after `1c50640` adds reusable robot and episode interfaces (objective 4): `RobotEpisode`, Microduck adapters with a bit-identical reference walk, and a synthetic two-skid MuJoCo sled. All 65 `npm run test:robot` tests, TypeScript, the build and Edge passed.

## Next concrete action

Objective 5, coupled pose and IK experiments: add foot position and orientation targets for stationary supported Microduck poses. Use Rumoca FK (`motion.ts` / `ik.ts`), extend the TypeScript IK to orientation, preview feasibility, and execute through `RobotEpisode` with a joint-target controller in MuJoCo. Declare ten reachable targets first and require 1 mm / 1 degree IK accuracy and 5 mm / 3 degree settled execution without falling or prohibited contact. Unreachable or colliding targets must be rejected without corrupting the episode.
