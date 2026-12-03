import type {Frame} from './model';
import type {RobotRuntime} from './motion';
import type {CoupledMicroduck} from './coupled';

export interface ModelAgreement {
  poses: number;
  framesPerPose: number;
  maxPositionErrorMetres: number;
  maxRotationElementError: number;
}

/** Compare relative geometry, removing each engine's free-root placement. */
export function compareModelFrames(expected: Frame[], actual: Frame[], rootIndex: number) {
  if (!expected.length || expected.length !== actual.length || !expected[rootIndex] || !actual[rootIndex]) {
    throw Error('Model frame count or root mismatch');
  }
  const local = (frames: Frame[]) => {
    const root = frames[rootIndex];
    return frames.map(frame => {
      if (frame.position.length !== 3 || frame.rotation.length !== 9 ||
          ![...frame.position, ...frame.rotation].every(Number.isFinite)) throw Error('Nonfinite model frame');
      const delta = frame.position.map((v, i) => v - root.position[i]);
      return {
        position: [0, 1, 2].map(i => delta.reduce((sum, v, k) => sum + root.rotation[k * 3 + i] * v, 0)),
        rotation: Array.from({length: 9}, (_, i) => [0, 1, 2].reduce((sum, k) =>
          sum + root.rotation[k * 3 + Math.floor(i / 3)] * frame.rotation[k * 3 + i % 3], 0)),
      };
    });
  };
  const a = local(expected), b = local(actual);
  return {
    maxPositionErrorMetres: Math.max(...a.map((frame, i) => Math.hypot(...frame.position.map((v, j) => v - b[i].position[j])))),
    maxRotationElementError: Math.max(...a.flatMap((frame, i) => frame.rotation.map((v, j) => Math.abs(v - b[i].rotation[j])))),
  };
}

/** Startup geometry gate, not a dynamics or hardware-calibration claim.
 * Uses the already compiled Rumoca tree and an as-yet unused MuJoCo instance. */
export function verifyCoupledModel(runtime: RobotRuntime, sim: CoupledMicroduck): ModelAgreement {
  const profile = runtime.profile;
  const rootIndex = profile.links.findIndex(link => link.parent === null);
  const report: ModelAgreement = {poses: 0, framesPerPose: profile.links.length + profile.sites.length,
    maxPositionErrorMetres: 0, maxRotationElementError: 0};
  for (const fraction of [.35, .5, .65]) {
    const q = profile.joints.map(joint => joint.limits[0] + fraction * (joint.limits[1] - joint.limits[0]));
    const snapshot = sim.resetStanding(q, .17, {x: .03, y: -.02, yaw: -.4});
    const errors = compareModelFrames(runtime.framesFor(q), snapshot.frames, rootIndex);
    report.poses++;
    report.maxPositionErrorMetres = Math.max(report.maxPositionErrorMetres, errors.maxPositionErrorMetres);
    report.maxRotationElementError = Math.max(report.maxRotationElementError, errors.maxRotationElementError);
  }
  if (report.maxPositionErrorMetres > 1e-6 || report.maxRotationElementError > 1e-6) {
    throw Error('Rumoca/MuJoCo geometry mismatch: ' + JSON.stringify(report));
  }
  return report;
}
