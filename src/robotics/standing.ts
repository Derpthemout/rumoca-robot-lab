import {COUPLED_STEP, type CoupledMicroduck, type CoupledSnapshot} from './coupled';
import type {RobotProfile} from './model';

const SETTLE_SECONDS = .5;
const HOLD_SECONDS = 5;
const MAX_TILT = Math.PI / 4;
const PASS_TILT = 5 * Math.PI / 180;
const MIN_SUPPORT_FRACTION = .95;

// Adapted from Pollen's HOME_FRAME with more knee flexion and feet placed forward.
// https://github.com/pollen-robotics/microduck_rl/blob/develop/src/mjlab_microduck/robot/microduck_constants.py
const stance: Record<string, number> = {
  left_hip_roll: -.0873, right_hip_roll: .0873,
  left_hip_pitch: -.5129, right_hip_pitch: .5129,
  left_knee: .0951, right_knee: -.0951,
  left_ankle: .608, right_ankle: -.608,
  neck_pitch: .3491, head_pitch: .3491,
};

export type StandPhase = 'settling' | 'holding' | 'passed' | 'fallen' | 'unstable';
export interface StandStatus {
  phase: StandPhase;
  done: boolean;
  tilt: number;
  peakHoldTilt: number;
  twoFootSupport: number;
  holdTime: number;
  holdDuration: number;
}

export type StandingSnapshot = CoupledSnapshot & {standing: StandStatus};

export function readOrientation(state: CoupledSnapshot) {
  const [w, x, y, z] = state.imu.orientation;
  return {
    roll: Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
    pitch: Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))),
    tilt: Math.acos(Math.max(-1, Math.min(1, 1 - 2 * (x * x + y * y)))),
  };
}

export function standingPose(profile: RobotProfile) {
  return profile.joints.map(({name}) => stance[name] ?? 0);
}

function bounded(value: number, limit: number) {
  return Math.max(-limit, Math.min(limit, value));
}

export function balanceCommand(profile: RobotProfile, state: CoupledSnapshot, base: number[]) {
  const {roll, pitch} = readOrientation(state);
  const [wx, wy] = state.imu.angularVelocity;
  const onFloor = state.support.some(Boolean);
  const pitchCorrection = onFloor ? bounded(1.6 * pitch + .14 * wy, .6) : 0;
  const rollCorrection = onFloor ? bounded(.5 * roll + .1 * wx, .23) : 0;
  const corrections: Record<string, number> = {
    left_hip_pitch: -pitchCorrection, right_hip_pitch: pitchCorrection,
    left_ankle: pitchCorrection, right_ankle: -pitchCorrection,
    left_hip_roll: rollCorrection, right_hip_roll: rollCorrection,
  };
  return profile.joints.map(({name, limits: [min, max]}, i) =>
    Math.max(min, Math.min(max, base[i] + (corrections[name] ?? 0))),
  );
}

/** Reset to a crouch once, then command only the published position actuators at 50 Hz. */
export class StandingTrial {
  private readonly baseCommand: number[];
  private current: StandingSnapshot;
  private unsupportedTime = 0;
  private holdSamples = 0;
  private supportedSamples = 0;

  constructor(private readonly sim: CoupledMicroduck, private readonly profile: RobotProfile, initialRoll: number) {
    this.baseCommand = standingPose(profile);
    const state = sim.resetStanding(this.baseCommand, initialRoll);
    this.current = {...state, standing: {
      phase: 'settling', done: false, tilt: readOrientation(state).tilt,
      peakHoldTilt: 0, twoFootSupport: 0, holdTime: 0, holdDuration: HOLD_SECONDS,
    }};
  }

  snapshot(): StandingSnapshot {
    return this.current;
  }

  step(): StandingSnapshot {
    if (this.current.standing.done) return this.current;
    this.sim.setCommand(balanceCommand(this.profile, this.current, this.baseCommand));
    const next = this.sim.step();
    const {tilt} = readOrientation(next);
    this.unsupportedTime = next.support.some(Boolean) ? 0 : this.unsupportedTime + COUPLED_STEP;
    const holdTime = Math.max(0, Math.min(HOLD_SECONDS, next.time - SETTLE_SECONDS));
    const holding = next.time > SETTLE_SECONDS + 1e-9;
    let peakHoldTilt = this.current.standing.peakHoldTilt;
    if (holding) {
      this.holdSamples++;
      if (next.support.every(Boolean)) this.supportedSamples++;
      peakHoldTilt = Math.max(peakHoldTilt, tilt);
    }
    const twoFootSupport = this.holdSamples ? this.supportedSamples / this.holdSamples : 0;
    let phase: StandPhase = holding ? 'holding' : 'settling';
    if (tilt >= MAX_TILT || this.unsupportedTime >= .35) {
      phase = 'fallen';
    } else if (next.time >= SETTLE_SECONDS + HOLD_SECONDS - 1e-9) {
      phase = next.support.every(Boolean) && tilt <= PASS_TILT &&
        peakHoldTilt <= 2 * PASS_TILT && twoFootSupport >= MIN_SUPPORT_FRACTION ? 'passed' : 'unstable';
    }
    const done = phase === 'passed' || phase === 'fallen' || phase === 'unstable';
    this.current = {...next, standing: {phase, done, tilt, peakHoldTilt, twoFootSupport, holdTime, holdDuration: HOLD_SECONDS}};
    return this.current;
  }
}
