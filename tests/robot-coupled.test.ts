import initRumoca,* as rumoca from '@cognipilot/rumoca';
import {RobotRuntime} from '../src/robotics/motion';
import {compareModelFrames,verifyCoupledModel} from '../src/robotics/model-agreement';
import {NavigationBenchmark,navigationCases} from '../src/robotics/navigation-benchmark';
import {NavigationTrial} from '../src/robotics/navigation';
import {env, InferenceSession, Tensor} from 'onnxruntime-web';
import {createHash} from 'node:crypto';
import {WalkingTrial, REFERENCE_POLICY_PATH} from '../src/robotics/walking';
import {StandingTrial} from '../src/robotics/standing';
import {readFileSync} from 'node:fs';
import {afterAll, beforeAll, expect, it} from 'vitest';
import createMuJoCo from '@mujoco/mujoco';
import {CoupledMicroduck, meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';

const profile = validateProfile(JSON.parse(readFileSync('public/robots/microduck.json', 'utf8').replace(/^\uFEFF/, '')));
const xml = readFileSync('public/robots/microduck-walk.xml', 'utf8');
let sim: CoupledMicroduck;
let engine:Awaited<ReturnType<typeof createMuJoCo>>;
const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));

beforeAll(async () => {
  engine = await createMuJoCo();
  sim = CoupledMicroduck.create(engine, profile, xml, meshes);
}, 60000);
afterAll(() => sim?.free());

it('compiles the complete floating MJCF and lets the robot fall onto the scene', () => {
  const initial = sim.reset({height: .22, roll: .2});
  expect(sim.info.joints).toBe(14);
  expect(sim.info.massKg).toBeGreaterThan(.5);
  expect(initial.frames).toHaveLength(profile.links.length + profile.sites.length);
  let state = sim.step();
  expect(state.contacts).toBe(0);
  expect(state.root.linearVelocity[2]).toBeLessThan(-.15);
  let touched = false;
  for (let i = 0; i < 60; i++) {
    state = sim.step();
    touched ||= state.sceneContacts > 0;
  }
  expect(touched).toBe(true);
  expect(Math.abs(state.root.quaternion[1] - initial.root.quaternion[1])).toBeGreaterThan(.05);
  expect(state.root.position[2]).toBeGreaterThan(.02);
});

it('uses a real collidable replay obstacle and parks it on reset',()=>{
  const candidate=CoupledMicroduck.create(engine,profile,xml,meshes,true);
  try {
    expect(candidate.info.massKg).toBeCloseTo(sim.info.massKg,10);
    expect(candidate.reset({height:.22,roll:0}).testObstacle).toBeUndefined();
    const blocked=candidate.placeReplayObstacle(0,0);
    expect(blocked.testObstacle?.robotContacts).toBeGreaterThan(0);
    candidate.step();
    expect(candidate.obstacleSubstepEvidence().checkedSubsteps).toBe(10);
    expect(candidate.obstacleSubstepEvidence().contactSubsteps).toBeGreaterThan(0);
    expect(candidate.reset({height:.22,roll:0}).testObstacle).toBeUndefined();
    expect(candidate.obstacleSubstepEvidence()).toEqual({checkedSubsteps:0,contactSubsteps:0});
  } finally {candidate.free();}
},60000);

it('couples actuator motion back into the root in flight and repeats exactly after reset', () => {
  const initial = {height: .5, roll: 0};
  sim.reset(initial);
  const passive = sim.step();
  const drive = () => {
    const reset = sim.reset(initial);
    const head = profile.joints.findIndex(joint => joint.name === 'head_yaw');
    const target = reset.q.slice();
    target[head] = .9;
    sim.setCommand(target);
    return sim.step();
  };
  const actuated = drive();
  expect(actuated.contacts).toBe(0);
  expect(Math.hypot(...actuated.root.angularVelocity.map((value, i) => value - passive.root.angularVelocity[i]))).toBeGreaterThan(.01);
  expect(drive()).toEqual(actuated);
});

it.each([0, 5, -5])('holds the coupled stance for five seconds from %i° initial roll', (degrees) => {
  const trial = new StandingTrial(sim, profile, degrees * Math.PI / 180);
  const initial = trial.snapshot();
  let state = initial;
  for (let i = 0; i < 280 && !state.standing.done; i++) state = trial.step();
  expect(state.standing.phase).toBe('passed');
  expect(state.standing.holdTime).toBeCloseTo(5, 8);
  expect(state.support).toEqual([true, true]);
  expect(state.standing.twoFootSupport).toBeGreaterThanOrEqual(.95);
  expect(Math.hypot(state.root.position[0], state.root.position[1])).toBeLessThan(.025);
  if (degrees) expect(state.standing.tilt).toBeLessThan(initial.standing.tilt);
  expect(trial.step()).toBe(state);
});

it('reports a fall and stops the trial when a larger initial tilt exceeds recovery', () => {
  const trial = new StandingTrial(sim, profile, 30 * Math.PI / 180);
  let state = trial.snapshot();
  for (let i = 0; i < 280 && !state.standing.done; i++) state = trial.step();
  expect(state.standing.phase).toBe('fallen');
  expect(state.time).toBeLessThan(5.5);
  expect(trial.step()).toBe(state);
});

it('runs the pinned walking policy end to end for walking, turning and following a mapped corner', async () => {
  const bytes = readFileSync('public/' + REFERENCE_POLICY_PATH);
  expect(createHash('sha256').update(bytes).digest('hex')).toBe('2fc7f8ee6acd7d0d3f66a99927b5d5a56589aeed02ec714de329b252d5ccf492');
  env.wasm.numThreads = 1;
  const policy = await InferenceSession.create(new Uint8Array(bytes), {executionProviders: ['wasm']});
  const infer = async (observation: Float32Array) => {
    const result = await policy.run({[policy.inputNames[0]]: new Tensor('float32', observation, [1, 61])});
    return result[policy.outputNames[0]].data as Float32Array;
  };
  try {
    for (const kind of ['walk', 'turn'] as const) {
      const trial = new WalkingTrial(sim, profile, infer, kind);
      let state = trial.snapshot();
      while (!state.walking.done) state = await trial.step();
      expect(state.walking.phase).toBe('passed');
      expect(state.walking.holdTime).toBe(2);
      const feet = state.walking.landings.map(step => step.foot);
      expect(feet.every((foot, i) => i === 0 || foot !== feet[i - 1])).toBe(true);
      if (kind === 'walk') {
        expect(feet.length).toBeGreaterThanOrEqual(4);
        expect(state.walking.forward).toBeGreaterThanOrEqual(.05);
      } else {
        expect(feet.length).toBeGreaterThanOrEqual(2);
        expect(Math.abs(state.walking.heading * 180 / Math.PI - 90)).toBeLessThan(10);
        expect(state.walking.peakDrift).toBeLessThanOrEqual(.05);
      }
    }
    const navigation = new NavigationTrial(sim, profile, infer);
    let state = navigation.snapshot();
    while (!state.navigation.done) state = await navigation.step();
    expect(state.navigation.phase).toBe('passed');
    expect(state.navigation.visited).toBe(2);
    expect(state.navigation.holdTime).toBe(2);
    expect(state.navigation.localizationError).toBeLessThan(.01);
    const [x, y] = state.navigation.waypoints.at(-1)!;
    expect(Math.hypot(x - state.root.position[0], y - state.root.position[1])).toBeLessThan(.04);

    const first = await new NavigationBenchmark(sim, profile, infer, 42).next();
    const replay = await new NavigationBenchmark(sim, profile, infer, 42).next();
    expect(first).toEqual(replay);
    expect(first.casesRequested).toBe(20);
    expect(first.casesCompleted).toBe(1);
    expect(Object.values(first.summary.counts).reduce((sum, value) => sum + value, 0)).toBe(1);
    expect(first.results[0].scenario).toEqual(navigationCases(42)[0]);
    expect(first.results[0].trueGoalErrorMetres).not.toBeNull();
  } finally {
    await policy.release();
  }
}, 30000);

it('generates distinct reproducible scenarios, including around the seed wrap boundary', () => {
  const cases = navigationCases(0xffffffff);
  expect(cases).toEqual(navigationCases(0xffffffff));
  expect(cases.map(s => s.seed).slice(0, 3)).toEqual([0xffffffff, 0, 1]);
  expect(new Set(cases.map(s => s.rangeNoiseSeed)).size).toBe(20);
  expect(cases.every(({initial, slidingFriction, rangeNoiseHalfWidthMetres}) =>
    Math.abs(initial.x) <= .015 && Math.abs(initial.y) <= .015 &&
    slidingFriction >= .65 && slidingFriction <= 1.25 &&
    rangeNoiseHalfWidthMetres >= .0005 && rangeNoiseHalfWidthMetres <= .004)).toBe(true);
  expect(() => navigationCases(-1)).toThrow(/seed/);
});


it('checks Rumoca geometry against the coupled model and rejects a changed sensor mount', async () => {
  await initRumoca({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  const runtime = new RobotRuntime(rumoca, profile);
  try {
    const before = runtime.snapshot();
    const report = verifyCoupledModel(runtime, sim);
    expect(report.poses).toBe(3);
    expect(report.framesPerPose).toBe(profile.links.length + profile.sites.length);
    expect(report.maxPositionErrorMetres).toBeLessThan(1e-6);
    expect(report.maxRotationElementError).toBeLessThan(1e-6);
    expect(runtime.snapshot()).toEqual(before);
    console.log('Rumoca/MuJoCo geometry:', JSON.stringify(report));
    const snapshot = sim.snapshot();
    const frames = runtime.framesFor(snapshot.q);
    const root = profile.links.findIndex(link => link.parent === null);
    const changed = structuredClone(snapshot.frames);
    changed[profile.links.length].position[0] += .001;
    expect(compareModelFrames(frames, changed, root).maxPositionErrorMetres).toBeGreaterThan(.0009);
    changed[profile.links.length].rotation[0] = NaN;
    expect(() => compareModelFrames(frames, changed, root)).toThrow(/Nonfinite/);
    const altered = structuredClone(profile);
    altered.sites[0].position[0] += .001;
    const wrong = new RobotRuntime(rumoca, altered);
    try {expect(() => verifyCoupledModel(wrong, sim)).toThrow(/geometry mismatch/);}
    finally {wrong.free();}
  } finally {runtime.free();}
}, 120000);
