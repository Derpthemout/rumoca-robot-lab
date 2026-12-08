# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — LiDAR checkpoint**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`. The latest verified implementation commit
on `publish/main` is `0347bc16223e9497d9f2f42edb4a865b22fc6d74`. The
configurable LiDAR implementation remains local to the current checkout.

## Completed and pushed

- `ddb4f9e` adds the six-case isolated obstacle runner. Edge matched all six expected outcomes twice, produced identical exports and preserved the interactive trace. Across the four cases that placed a block, 4,470 checked MuJoCo substeps recorded zero robot-block contacts. The unsafe insertion was refused. All 30 targeted tests, TypeScript and the production build passed.
- `0347bc1` adds stop, replan and resume in one physics episode. In Edge all three detours completed the two-second hold with true final errors of 2.74, 2.12 and 2.13 cm. Zero block contacts occurred across 23,310 checked active substeps of those three detours. The blocked goal stayed stopped. All 32 targeted tests, TypeScript and the production build passed. Changelog and full results are in the repository.

## In progress and not published

The working tree contains the versioned level LiDAR config and its integration into automatic recording, replay, and coupled replay navigation. It includes seeded noise and dropout, separate capture and delivery timestamps, selectable 64/128/256 rays, and a pending live-navigation regression. Keep these changes and review `git status` before editing. The changelog has a draft entry for this work.

- The initial configured implementation passed 34 targeted tests and the production build. Edge verified a configured reference walk recording and replay before the navigation assertion, then lost tracking at the corner. The configuration was 64 rays, 5 Hz, 2.5 m range, 14 cm height, 1 mm noise, 2% dropout, 40 ms delay and seed 42. Exported live diagnostics confirmed it really consumed that configuration.
- The real WASM corner test timed out with a 0.425 yaw command and lost tracking at the corner with the current 0.65 yaw command after 15 delivered scans. No navigation pass is claimed for that configuration. The current `npx vitest run tests/robot-detour.test.ts` fails at the configured-route assertion. The last change was exercised by that test, but the final TypeScript build and Edge run have not been repeated. No more tests or builds were started after the user signalled low usage.

## Next concrete action

Verify the same configured noise, dropout, latency and 64-ray geometry at 10 Hz as a supported corner profile, keeping the 5 Hz loss as a separately reported limitation unless diagnosed and fixed. Do not widen the tracking bounds, deadline, goal tolerance or hold criteria. If the 10 Hz case also fails, instrument the scan matcher's yaw, motion and residual at failure and preserve explicit refusal or tracking loss for unsupported combinations. Run the targeted tests and `npm run build`, then `node scripts/check-robot-model-agreement.mjs dist` with the pinned Rumoca assets prepared (`node scripts/assets.mjs`). Record exact results, commit with sign-off and push the sensor objective only after verification. Then proceed to reusable robot and episode interfaces.
