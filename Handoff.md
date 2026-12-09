# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — supported stance execution**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`.

## Completed and pushed to `publish/main`

- `ddb4f9e` six-case isolated obstacle scenario runner (objective 1).
- `0347bc1` stop, replan and resume in one physics episode (objective 2).
- `1c50640` configurable level virtual LiDAR (objective 3).
- `1949587` reusable robot and episode interfaces (objective 4).
- The commit after `1949587` adds stance pose IK and feasibility preview (objective 5, first part). Ten declared targets solve to 0.032 mm and 0.00006° in Rumoca and MuJoCo. Six declared unreachable, colliding or unsupported targets are rejected without disturbing a running episode. All 67 `npm run test:robot` tests, TypeScript, the build and Edge passed.

## Not achieved yet

Supported execution within 5 mm and 3°. Exploratory probes show pure joint-position hold falls from every tested stance, and the existing `balanceCommand` stabilizer leaves 7–65 mm foot-pose error relative to the trunk (10.6 mm, 3.5° at zero offset). The acceptance targets were not relaxed.

## Next concrete action

Prerequisite objective 5b, a supported stance controller. Design a controller adapter for `RobotEpisode` that holds IK foot poses relative to the trunk while balancing. Options include centre-of-mass placement over the support polygon by solving for a trunk offset, feedback on the leg-plane trunk offset rather than on raw joint angles, and gravity-load compensation of the position targets. Verify the ten declared targets from `tests/robot-stance.test.ts`, settling within 5 mm and 3° with no fall and no prohibited contact, using substep contact evidence. Then continue to objective 6, the training loop.
