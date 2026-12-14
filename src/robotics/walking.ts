import type {ImuErrorModel} from './imu-model';
import {COUPLED_STEP, type CoupledMicroduck, type CoupledSnapshot, type StandingPlacement} from './coupled';
import type {RobotProfile} from './model';
import {readOrientation} from './standing';

export type GaitInference = (observation: Float32Array) => Promise<Float32Array>;
type Foot = 0 | 1;

const jointNames = [
  'left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle',
  'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll',
  'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle',
];
// Pollen's reference pose for the 61-element policy observation.
const reference = [0, -.0873, -.4579, -.0049, .453, .3491, .3491, 0, 0, 0, .0873, .4579, .0049, -.453];
const WARMUP_TIME = .45;
const WALK_LIMIT = 8;
const STOP_LIMIT = 4;
const HOLD_SECONDS = 2;
const STEP_GOAL = 4;
const MIN_TRAVEL = .05;
const FORWARD_COMMAND = .35;
const ACTION_SCALE = .8;
const TURN_TARGET = Math.PI / 2;
const TURN_TOLERANCE = Math.PI / 18;
const TURN_DRIFT_LIMIT = .05;
export const REFERENCE_POLICY_PATH = 'robots/velstand-v8.onnx';

export type WalkPhase = 'settling' | 'walking' | 'stopping' | 'passed' | 'fallen' | 'timed-out';
export type TrialKind = 'walk' | 'turn';
export interface WalkStatus {
  kind: TrialKind;
  heading: number;
  peakDrift: number;
  phase: WalkPhase;
  done: boolean;
  landings: {foot: 'left' | 'right'; time: number; forward: number}[];
  forward: number;
  lateral: number;
  holdTime: number;
}
export type WalkingSnapshot = CoupledSnapshot & {walking: WalkStatus};

/** The same published policy drives the walk, turn and waypoint trials. */
export class ReferenceGait {
  private state: CoupledSnapshot;
  private readonly joints: number[];
  private previousAction = new Float32Array(14);

  constructor(
    private readonly sim: CoupledMicroduck,
    private readonly profile: RobotProfile,
    private readonly infer: GaitInference,
    initial?: StandingPlacement & {roll: number},
    reset = true,
  ) {
    this.joints = jointNames.map(name => profile.joints.findIndex(joint => joint.name === name));
    if (this.joints.includes(-1) || profile.joints.length !== jointNames.length) {
      throw Error('The reference gait requires the bundled Microduck model');
    }
    this.state = reset ? sim.resetStanding(ReferenceGait.pose(profile), initial?.roll ?? 0, initial) : sim.snapshot();
  }

  /** The policy's reference joint pose in the profile's joint order. */
  static pose(profile: RobotProfile) {
    const joints = jointNames.map(name => profile.joints.findIndex(joint => joint.name === name));
    if (joints.includes(-1) || profile.joints.length !== jointNames.length) {
      throw Error('The reference gait requires the bundled Microduck model');
    }
    return profile.joints.map((_, i) => reference[joints.indexOf(i)]);
  }

  snapshot() { return this.state; }

  /** Adopt a state changed outside the gait, such as an applied push, before the next command. */
  sync(state: CoupledSnapshot) { this.state = state; }

  private observation(forward: number, yaw: number) {
    const state = this.state;
    const [w, x, y, z] = state.imu.orientation;
    const gravity = [2 * (w * y - z * x), -2 * (w * x + z * y), 2 * (x * x + y * y) - 1];
    // 3 gyro + 3 gravity + 14 relative positions + 14 velocities + 14 last actions + 13 commands.
    const obs = new Float32Array(61);
    obs.set(state.imu.angularVelocity);
    obs.set(gravity, 3);
    obs.set(this.joints.map((id, i) => state.q[id] - reference[i]), 6);
    obs.set(this.joints.map(id => state.velocity[id]), 20);
    obs.set(this.previousAction, 34);
    obs[48] = forward;
    obs[50] = yaw;
    return obs;
  }

  /** Joint targets for the given velocity command from an externally stepped state. */
  async command(forward: number, yaw: number, state: CoupledSnapshot = this.state) {
    this.state = state;
    const action = await this.infer(this.observation(forward, yaw));
    if (action.length !== reference.length || !action.every(Number.isFinite)) throw Error('Invalid gait policy output');
    const targets = this.state.command.slice();
    this.joints.forEach((id, i) => {
      const [min, max] = this.profile.joints[id].limits;
      targets[id] = Math.max(min, Math.min(max, reference[i] + ACTION_SCALE * action[i]));
    });
    this.previousAction.set(action);
    return targets;
  }

  async step(forward: number, yaw: number) {
    this.sim.setCommand(await this.command(forward, yaw));
    this.state = this.sim.step();
    return this.state;
  }
}

export class WalkingTrial {
  private current: WalkingSnapshot;
  private readonly gait: ReferenceGait;
  private readonly feet: number[];
  private readonly origin: [number, number];
  private readonly airborneTicks = [0, 0];
  private stoppingSince: number | undefined;
  private stableTicks = 0;
  private readonly trueTilt: (() => number) | undefined;

  constructor(
    sim: CoupledMicroduck,
    profile: RobotProfile,
    infer: GaitInference,
    private readonly kind: TrialKind = 'walk',
    /** Roadmap B5: a seeded IMU error model the gait reads; the fall test keeps the true sensor. */
    imu?: {model: ImuErrorModel; seed: number},
  ) {
    this.feet = ['left_foot', 'right_foot'].map(name => profile.sites.findIndex(site => site.name === name));
    if (this.feet.includes(-1)) {
      throw Error('The reference walk requires the bundled Microduck model');
    }
    this.feet = this.feet.map(id => id + profile.links.length);
    this.gait = new ReferenceGait(sim, profile, infer);
    if (imu) this.gait.sync(sim.configureImu(imu.model, imu.seed));
    this.trueTilt = imu ? () => readOrientation({...this.gait.snapshot(), imu: sim.trueImu()}).tilt : undefined;
    const initial = this.gait.snapshot();
    this.origin = [initial.root.position[0], initial.root.position[1]];
    this.current = {...initial, walking: {kind, heading: 0, peakDrift: 0, phase: 'settling', done: false, landings: [], forward: 0, lateral: 0, holdTime: 0}};
  }

  snapshot() { return this.current; }

  async step(): Promise<WalkingSnapshot> {
    if (this.current.walking.done) return this.current;
    const walking = this.current.time >= WARMUP_TIME && this.stoppingSince === undefined;
    const turn = this.kind === 'turn';
    const remaining = TURN_TARGET - this.current.walking.heading;
    const yaw = walking && turn ? Math.min(.85, Math.max(.14, 2 * remaining)) : 0;
    const next = await this.gait.step(walking && !turn ? FORWARD_COMMAND : 0, yaw);
    const forward = next.root.position[0] - this.origin[0];
    const lateral = next.root.position[1] - this.origin[1];
    const {tilt} = readOrientation(next);
    const [w, x, y, z] = next.imu.orientation;
    const heading = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    const peakDrift = Math.max(this.current.walking.peakDrift, Math.hypot(forward, lateral));
    const landings = this.current.walking.landings.slice();
    if (walking) {
      for (const i of [0, 1] as const) this.trackLanding(i, next, forward, landings);
      const reached = turn ? heading >= TURN_TARGET - .08 && landings.length >= 2 : landings.length >= STEP_GOAL && forward >= MIN_TRAVEL;
      if (reached) this.stoppingSince = next.time;
    }
    let phase: WalkPhase = walking ? 'walking' : 'settling';
    if (this.stoppingSince !== undefined) {
      phase = 'stopping';
      const goal = turn ? Math.abs(heading - TURN_TARGET) <= TURN_TOLERANCE && peakDrift <= TURN_DRIFT_LIMIT : forward >= MIN_TRAVEL;
      const stable = goal && next.support.every(Boolean) && tilt < .15 && Math.hypot(...next.root.linearVelocity) < .04;
      this.stableTicks = stable ? this.stableTicks + 1 : 0;
      if (this.stableTicks * COUPLED_STEP >= HOLD_SECONDS) phase = 'passed';
      else if (next.time - this.stoppingSince >= STOP_LIMIT) phase = 'timed-out';
    } else if (next.time >= WARMUP_TIME + WALK_LIMIT) {
      phase = 'timed-out';
    }
    if ((this.trueTilt?.() ?? tilt) >= Math.PI / 4 || next.root.position[2] < .06) phase = 'fallen';
    const done = phase === 'passed' || phase === 'timed-out' || phase === 'fallen';
    this.current = {...next, walking: {kind: this.kind, heading, peakDrift, phase, done, landings, forward, lateral, holdTime: this.stableTicks * COUPLED_STEP}};
    return this.current;
  }

  private trackLanding(foot: Foot, next: CoupledSnapshot, forward: number, landings: WalkStatus['landings']) {
    const other = 1 - foot;
    if (!next.support[other]) {
      this.airborneTicks[foot] = 0;
    } else if (!next.support[foot]) {
      if (next.frames[this.feet[foot]].position[2] > .002) this.airborneTicks[foot]++;
    } else {
      const name = foot === 0 ? 'left' : 'right';
      if (this.airborneTicks[foot] >= 2 && landings.at(-1)?.foot !== name) {
        landings.push({foot: name, time: next.time, forward});
      }
      this.airborneTicks[foot] = 0;
    }
  }
}
