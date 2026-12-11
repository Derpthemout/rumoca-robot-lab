# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — roadmap objective B4**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`.

## Completed and pushed to `publish/main`

- `ddb4f9e` obstacle scenario runner (1); `0347bc1` stop, replan and resume (2).
- `1c50640` configurable level virtual LiDAR (3); `1949587` robot and episode interfaces (4).
- `fe3439d` stance pose IK and preview; `f311595` supported stance execution (5).
- `7e4bfc5` push-recovery training loop (6): held-out success 27% to 50%, falls 73 to 50.
- The commit after `7e4bfc5` adds browser evaluation of that policy. Edge reproduces the Node outcomes on ten held-out pushes (baseline 1/10, policy 5/10). All 72 `npm run test:robot` tests, TypeScript, the build and Edge passed.

- The commit after `529c144` adds stepping push recovery (first "Later" item). The VelStand gait takes over on an IMU trigger, and held-out success is 100/100 with 0 falls. Edge matches Node, and all 73 tests pass.
- The commit after `98b4284` measures the stepping push boundary: clean at all 16 headings up to 0.45 m/s, half up to 0.70 m/s, with backward pushes failing first; 74 tests pass.
- The commit after `3e88a40` adds hand-back to stance after stepping: 100/100 held-out and 64/64 grid pushes up to 0.45 m/s hand back and end within 0.0052 rad of the standing pose; 75 tests pass.
- Roadmap F1 (fidelity boundaries) and A1 (repeated pushes: 100/100 on frozen seeds 2,000,000–2,000,099) are done. Edge matches Node exactly on discrete two-push outcomes; continuous values differ by up to 3.3e-4 relative.

The six roadmap objectives are complete.

- A2a explored (open): VelStand v8 steps backward only past a command deadband (≤ −0.38); backward commands made the development grid worse; `alpha_walking` and current `velstand` (scratch downloads, not vendored) did no better. Record `docs/evidence/push-recovery/a2a-backward-command-dev.json`, hook `RecoveryEnvironment.steppingCommand` (off by default).
- D3 experiment manifests: `docs/evidence/manifests/*.json`, `npm run reproduce -- <manifest>|--all` (`scripts/reproduce-experiment.mjs`); all 15 reproduce. Run `npm run reproduce -- --update-hashes <manifest>` after a deliberate regeneration. Fast suite 217 s.
- B3b self-occlusion: `src/robotics/self-occlusion.ts`, `NavigationTrial` option `selfOcclusion`, lab option `#selfOcclusion`; reruns in `docs/evidence/self-occlusion/*.json` (no outcome changed). Fast suite passed but took 375 s under game load; remeasure.
- B3a IMU noise and latency: assumed model in `src/robotics/imu-model.ts`; held-out reruns recorded in `docs/evidence/push-recovery/imu-realism-*.json`. Fast suite 237 s.
- E3 robot selector: interactive Go1 in the lab (hash-checked, Rumoca-posed, play/steer/reset), Microduck restored exactly on switching back. Fast-suite budget not remeasured under normal load (a game was running).
- A5 frozen run (slopes and steps): 4 of 5 terrains pass; the 5° side slope recovers 99/100 but one backward-push fall has limit violations, a recorded miss. A5 stays open until A2a.
- Lab redesign with push testing: tabbed lab page with a HUD, Push Lab (any strategy, terrain and push, replayed in 3D), live push and route push in the page. Edge check extended; fast suite 229 s.

- A4 (model variation) and A4a (load-robust hand-back) are done: hand-back recovers 640/640 across the 32 frozen variants with stiffer ankle pitch balance after hand-back. The cause and the selection note are in the validation notes.

## Next concrete action

Follow [the robot lab roadmap](docs/plans/robot-lab-roadmap.md). F1 and A1 are done. A2 is blocked (VelStand cannot step backward; see the validation notes), and D2's trainer exists. C1 (swept-body clearance gate) is done. A4, A4a and D1 (parallel evaluation: `npm run eval:recovery -- --workers N`) are done. B1 (verified loop closure, `src/robotics/loop-closure.ts`) is done. B2 (relocalization, `src/robotics/relocalization.ts`) is done. F2 is done: `npm run test:robot` (223 s after A5, under its 4-minute budget) checks slices, and `npm run test:robot:full` (758 s after A5) runs every frozen sweep; run the full suite before changing frozen results. C2 (push recovery during navigation, with relocalization after tracking loss) is done. C3 (multi-goal missions) and A3 (return to start, `runReturnToStart`) are done. E1's record (`docs/plans/second-robot-decision.md`) recommends Unitree Go1 with the Playground ONNX joystick policy. E2 is done: Go1 with the Playground policy runs on `RobotEpisode` (`src/robotics/go1.ts`, `tests/robot-go1.test.ts`, the Go1 panel in the lab). One declared criterion failed and is recorded: the held-pose stand without the policy. E3 (robot selector) is open. Meanwhile: A5 has terrain groundwork (`src/robotics/terrain.ts`), and A5a's slope stance is done (`src/robotics/slope-stance.ts`, tested in `tests/robot-terrain.test.ts`). A5's frozen run is done (`tests/robot-terrain-recovery.test.ts`, full mode only; records in `docs/evidence/terrain/a5-*.json`): four terrains pass, and the side slope misses the 0-limit-violation bar on seed 1,000,006, kept as a named known miss. A5 is open until A2a (backward stepping), whose acceptance now includes rerunning A5's side-slope set unchanged. E3 (robot selector, `Go1LabSession`, worker `go1Open`/`go1Advance`) is done. B3a (IMU noise and latency, `RecoveryEnvironment.imuModel`) is done, and the fast suite is back at 237 s under normal load. B3b (self-occlusion) and D3 (experiment manifests; every robot-lab evidence file reproduces with `npm run reproduce`) are done, and the fast suite runs in 217 s under normal load. When an objective adds or changes evidence, add or refresh its manifest. A2a was explored on 2026-12-11 and stays open. Backward stepping exists past a command deadband, but no available gait catches strong backward pushes, so closing A2a needs a newly trained push-recovery gait (GPU RL, outside this lab). The roadmap was re-planned on 2026-12-11 (see its "Re-plan 2026-12-11" section): F4 (fast-suite headroom), then A2b (external gait-policy evaluation), B4 (loop closure and relocalization in the lab), C4 (heading-aware body clearance) and E4 (Go1 push testing). A2, A2a and A5's side slope are parked until a trained push-recovery gait exists. F4 is done: the robot suites run with 4 workers, so `npm run test:robot` takes 148 s and `test:robot:full` 519 s. A2b is done: `docs/plans/gait-policy-brief.md` and `npm run eval:gait -- <policy.onnx>` (v8 reproduces its records exactly; reference `docs/evidence/gait-eval/velstand-v8.json`). Next: B4 (loop closure and relocalization in the lab). Declare each objective's acceptance in the roadmap before running its frozen seeds; the user has authorized building and pushing roadmap objectives without asking.
