import {replayLidarTrace, type LidarReplayReport} from './lidar-replay';
import {seededRandom} from './seeded-random';
import type {PlanarScan} from './mapping';

export const STRESS_CONDITIONS = [
  {name: 'As recorded', noiseHalfWidthMetres: 0, missedReturnProbability: 0},
  {name: 'Range noise', noiseHalfWidthMetres: .005, missedReturnProbability: 0},
  {name: 'Missed returns', noiseHalfWidthMetres: 0, missedReturnProbability: .2},
  {name: 'Noise + missed returns', noiseHalfWidthMetres: .005, missedReturnProbability: .2},
  {name: 'Severe return loss', noiseHalfWidthMetres: 0, missedReturnProbability: .95},
] as const;

function summarize(report: LidarReplayReport, baseline: LidarReplayReport) {
  const last = report.map.history.at(-1);
  const evidence = report.map.evidence;
  const sameEndTime = last?.time === baseline.map.history.at(-1)?.time;
  return {
    missingRaysIgnored: report.map.missingRaysIgnored,
    observedCells: evidence.filter(value => value !== 0).length,
    freeWhereBaselineOccupied: sameEndTime
      ? evidence.filter((value, index) => value < 0 && baseline.map.evidence[index] > 0).length
      : null,
    scansMapped: report.map.scans,
    scansSkipped: report.skipped.length,
    trackingLoss: report.loss,
    lastTrackedTimeSeconds: last?.time ?? null,
    lastPositionErrorMetres: last?.positionError ?? null,
    lastYawErrorRadians: last?.yawError ?? null,
  };
}

/** Seeded hit loss and range noise for one stress condition, applied to every scan it is given. */
export function stressPerturbation(condition: {noiseHalfWidthMetres: number; missedReturnProbability: number}, seed: number) {
  const {noiseHalfWidthMetres, missedReturnProbability} = condition;
  const counts = {tested: 0, removed: 0};
  const draw = seededRandom(seed);
  const perturb = (scan: PlanarScan): PlanarScan => {
    const missingRays = [...(scan.missingRays ?? [])];
    const ranges = scan.ranges.map((range, index) => {
      if (range === null) return null;
      counts.tested++;
      const dropout = draw();
      const error = (2 * draw() - 1) * noiseHalfWidthMetres;
      if (dropout < missedReturnProbability) {
        counts.removed++;
        missingRays.push(index);
        return null;
      }
      return noiseHalfWidthMetres ? Math.min(scan.maxRange, Math.max(.005, range + error)) : range;
    });
    return {...scan, ranges, missingRays};
  };
  return Object.assign(perturb, {counts});
}

/** Apply synthetic errors to existing hits after the known initial scan. */
export function stressLidarReplay(trace: unknown, seed: number) {
  if (!Number.isInteger(seed) || seed < 0 || seed > 0xffffffff) throw Error('Enter a whole-number seed from 0 to 4294967295.');
  const baseline = replayLidarTrace(trace);
  if (baseline.map.scans < 2) throw Error('Record at least two usable LiDAR scans with baseline tracking.');
  const trials = STRESS_CONDITIONS.map(condition => {
    const {noiseHalfWidthMetres, missedReturnProbability} = condition;
    if (noiseHalfWidthMetres === 0 && missedReturnProbability === 0) {
      return {...condition, returnsTested: 0, returnsRemoved: 0, ...summarize(baseline, baseline)};
    }
    const perturb = stressPerturbation(condition, seed);
    const result = replayLidarTrace(trace, perturb);
    return {...condition, returnsTested: perturb.counts.tested, returnsRemoved: perturb.counts.removed, ...summarize(result, baseline)};
  });
  return {
    format: 'microduck-lidar-replay-stress', version: 2, seed, observations: baseline.observations,
    assumptions: 'Independent uniform range error and independent hit loss after the first mapped scan. Shared seeded draws across conditions. Dropped hits supply no map evidence. Valid no-hit rays retain their max-range semantics. Map differences reference the as-recorded replay at the same final timestamp. Synthetic stress only.',
    trials,
  };
}

export type LidarReplayStressReport = ReturnType<typeof stressLidarReplay>;
