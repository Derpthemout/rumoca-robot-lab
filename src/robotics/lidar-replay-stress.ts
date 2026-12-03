import {replayLidarTrace, type LidarReplayReport} from './lidar-replay';
import {seededRandom} from './seeded-random';

const conditions = [
  {name: 'As recorded', noiseHalfWidthMetres: 0, missedReturnProbability: 0},
  {name: 'Range noise', noiseHalfWidthMetres: .005, missedReturnProbability: 0},
  {name: 'Missed returns', noiseHalfWidthMetres: 0, missedReturnProbability: .2},
  {name: 'Noise + missed returns', noiseHalfWidthMetres: .005, missedReturnProbability: .2},
  {name: 'Severe return loss', noiseHalfWidthMetres: 0, missedReturnProbability: .95},
] as const;

function summarize(report: LidarReplayReport) {
  const last = report.map.history.at(-1);
  return {
    scansMapped: report.map.scans,
    scansSkipped: report.skipped.length,
    trackingLoss: report.loss,
    lastTrackedTimeSeconds: last?.time ?? null,
    lastPositionErrorMetres: last?.positionError ?? null,
    lastYawErrorRadians: last?.yawError ?? null,
  };
}

/** Apply synthetic errors to existing hits after the known initial scan. */
export function stressLidarReplay(trace: unknown, seed: number) {
  if (!Number.isInteger(seed) || seed < 0 || seed > 0xffffffff) throw Error('Enter a whole-number seed from 0 to 4294967295.');
  const baseline = replayLidarTrace(trace);
  if (baseline.map.scans < 2) throw Error('Record at least two usable LiDAR scans with baseline tracking.');
  const trials = conditions.map(condition => {
    const {noiseHalfWidthMetres, missedReturnProbability} = condition;
    if (noiseHalfWidthMetres === 0 && missedReturnProbability === 0) {
      return {...condition, returnsTested: 0, returnsRemoved: 0, ...summarize(baseline)};
    }
    let returnsTested = 0, returnsRemoved = 0;
    const draw = seededRandom(seed);
    const result = replayLidarTrace(trace, (ranges, maxRange) => ranges.map(range => {
      if (range === null) return null;
      returnsTested++;
      const dropout = draw();
      const error = (2 * draw() - 1) * noiseHalfWidthMetres;
      if (dropout < missedReturnProbability) {
        returnsRemoved++;
        return null;
      }
      return noiseHalfWidthMetres ? Math.min(maxRange, Math.max(.005, range + error)) : range;
    }));
    return {...condition, returnsTested, returnsRemoved, ...summarize(result)};
  });
  return {
    format: 'microduck-lidar-replay-stress', version: 1, seed, observations: baseline.observations,
    assumptions: 'Independent uniform range error and independent hit loss after the first mapped scan. Shared seeded draws across conditions. Misses assume no return to max range in the mapper. Synthetic stress only.',
    trials,
  };
}

export type LidarReplayStressReport = ReturnType<typeof stressLidarReplay>;
