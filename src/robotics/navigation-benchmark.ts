import type {CoupledMicroduck} from './coupled';
import type {RobotProfile} from './model';
import {NavigationPlanError, NavigationTrial, WAYPOINT_TOLERANCE} from './navigation';
import {REFERENCE_POLICY_PATH, type GaitInference} from './walking';

export const NAVIGATION_BENCHMARK_CASES = 20;
const NAVIGATION_POLICY_SHA = '2fc7f8ee6acd7d0d3f66a99927b5d5a56589aeed02ec714de329b252d5ccf492';

function random(seed: number) {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = Math.imul(state ^ (state >>> 15), state | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function navigationCases(seed: number) {
  if (!Number.isInteger(seed) || seed < 0 || seed > 0xffffffff) throw Error('Use a whole-number seed from 0 to 4294967295.');
  return Array.from({length: NAVIGATION_BENCHMARK_CASES}, (_, index) => {
    const caseSeed = (seed + index) >>> 0;
    const draw = random(caseSeed);
    const radians = Math.PI / 180;
    return {
      seed: caseSeed,
      initial: {
        x: .03 * (draw() - .5),
        y: .03 * (draw() - .5),
        yaw: 8 * radians * (draw() - .5),
        roll: 6 * radians * (draw() - .5),
      },
      slidingFriction: .65 + .6 * draw(),
      rangeNoiseHalfWidthMetres: .0005 + .0035 * draw(),
      rangeNoiseSeed: (caseSeed ^ 0x9e3779b9) >>> 0,
    };
  });
}

type Scenario = ReturnType<typeof navigationCases>[number];
type ActivePhase = 'settling' | 'walking' | 'turning' | 'holding';
type Outcome = 'passed' | 'fallen' | 'tracking-lost' | 'timed-out' | 'plan-failed' | 'goal-miss';
interface NavigationCaseResult {
  scenario: Scenario;
  outcome: Outcome;
  simulatedSeconds: number;
  visitedWaypoints: number;
  lastActivePhase: ActivePhase | null;
  secondsByPhase: Record<ActivePhase, number>;
  estimatedGoalErrorMetres: number | null;
  trueGoalErrorMetres: number | null;
  finalLocalizationErrorMetres: number | null;
  detail?: string;
}

async function runCase(sim: CoupledMicroduck, profile: RobotProfile, infer: GaitInference, scenario: Scenario): Promise<NavigationCaseResult> {
  const secondsByPhase: Record<ActivePhase, number> = {settling: 0, walking: 0, turning: 0, holding: 0};
  sim.setSoleFloorFriction(scenario.slidingFriction);
  const draw = random(scenario.rangeNoiseSeed);
  let trial: NavigationTrial;
  try {
    trial = new NavigationTrial(sim, profile, infer, {
      initial: scenario.initial,
      rangeError: () => (2 * draw() - 1) * scenario.rangeNoiseHalfWidthMetres,
    });
  } catch (error) {
    if (!(error instanceof NavigationPlanError)) throw error;
    return {
      scenario, outcome: 'plan-failed', simulatedSeconds: 0, visitedWaypoints: 0, lastActivePhase: null, secondsByPhase,
      estimatedGoalErrorMetres: null, trueGoalErrorMetres: null, finalLocalizationErrorMetres: null, detail: error.message,
    };
  }
  let state = trial.snapshot();
  let lastActivePhase: ActivePhase = 'settling';
  while (!state.navigation.done) {
    const previousTime = state.time;
    state = await trial.step();
    if (!state.navigation.done) lastActivePhase = state.navigation.phase as ActivePhase;
    secondsByPhase[lastActivePhase] += state.time - previousTime;
  }
  const nav = state.navigation;
  const [gx, gy] = nav.waypoints.at(-1)!;
  const [x, y] = state.root.position;
  const trueError = Math.hypot(gx - x, gy - y);
  let outcome: Outcome;
  switch (nav.phase) {
    case 'passed': outcome = trueError <= WAYPOINT_TOLERANCE ? 'passed' : 'goal-miss'; break;
    case 'fallen': case 'tracking-lost': case 'timed-out': outcome = nav.phase; break;
    default: throw Error('Unexpected navigation outcome: ' + nav.phase);
  }
  return {scenario, outcome, simulatedSeconds: state.time, visitedWaypoints: nav.visited, lastActivePhase, secondsByPhase,
    estimatedGoalErrorMetres: nav.goalError, trueGoalErrorMetres: trueError,
    finalLocalizationErrorMetres: Math.hypot(x - nav.estimate.x, y - nav.estimate.y), detail: nav.detail};
}

/** A batch owns its own MuJoCo model, so scenario changes never reach the interactive simulator. */
export class NavigationBenchmark {
  private readonly cases: Scenario[];
  private readonly results: NavigationCaseResult[] = [];

  constructor(private readonly sim: CoupledMicroduck, private readonly profile: RobotProfile,
    private readonly infer: GaitInference, private readonly seed: number) {
    this.cases = navigationCases(seed);
  }

  async next() {
    const scenario = this.cases[this.results.length];
    if (scenario) this.results.push(await runCase(this.sim, this.profile, this.infer, scenario));
    return this.report();
  }

  report() {
    const counts: Record<Outcome, number> = {passed: 0, fallen: 0, 'tracking-lost': 0, 'timed-out': 0, 'plan-failed': 0, 'goal-miss': 0};
    for (const result of this.results) counts[result.outcome]++;
    const errors = this.results.flatMap(({trueGoalErrorMetres}) => trueGoalErrorMetres === null ? [] : [trueGoalErrorMetres]);
    const casesCompleted = this.results.length;
    return {
      format: 'microduck-navigation-benchmark', version: 1, seed: this.seed, model: this.sim.info,
      policy: {asset: REFERENCE_POLICY_PATH, sha256: NAVIGATION_POLICY_SHA},
      casesRequested: this.cases.length, casesCompleted,
      summary: {
        counts,
        completionRate: casesCompleted ? counts.passed / casesCompleted : null,
        meanTrueGoalErrorMetres: errors.length ? errors.reduce((sum, v) => sum + v, 0) / errors.length : null,
      },
      results: this.results.slice(),
    };
  }

  free() { this.sim.free(); }
}

export type NavigationBenchmarkReport = ReturnType<NavigationBenchmark['report']>;
