# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — robot and episode interfaces**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`.

## Completed and pushed

- `ddb4f9e` six-case isolated obstacle scenario runner (objective 1).
- `0347bc1` stop, replan and resume in one physics episode (objective 2).
- The configurable level virtual LiDAR commit (objective 3) follows `de409e4` on `publish/main`. A 64-ray, 10 Hz profile with 1 mm noise, 2% dropout and 40 ms latency passed the corner replay route in Node WASM and Edge (1.27 cm true goal error, 2 s hold, 74 scans; two identical Edge reports). The same geometry at 5 Hz is asserted to stop with `tracking-lost`. All 62 `npm run test:robot` tests, TypeScript and the production build passed. Details are in the validation notes.

## Next concrete action

Objective 4, reusable robot and episode interfaces: extract the proven reset/step/observe/export contracts, robot metadata, joint ordering, sensor capabilities and controller adapters from `coupled.ts`, `walking.ts`, `navigation.ts` and `reach-environment.ts`. Add a small synthetic articulated model that supports reset, stepping, sensing and export through the shared orchestration without Microduck-specific branches, and make unsupported controller capabilities fail clearly. Microduck behaviour and all existing tests must stay unchanged.
