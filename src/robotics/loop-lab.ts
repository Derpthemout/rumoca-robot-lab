import {closeReplayLoops} from './loop-closure';
import {lossPoint,LOSS_POINTS,relocalizeAfterLoss} from './relocalization';

/**
 * Roadmap B4: the loop-closure and relocalization results the lab shows for a replayed trace. The lab's worker
 * and tests/robot-loop-lab.test.ts call these same functions, so the browser can be checked against the Node
 * reference exactly. Wall-clock timings are left out because they differ between runs.
 */
export function labLoopClosure(trace:unknown){
  const r=closeReplayLoops(trace);
  return {format:'microduck-lab-loop-closure',version:1,scans:r.scans,keyframes:r.keyframes,keyframeScans:r.keyframeScans,
    trackingLoss:r.trackingLoss,attempts:r.attempts,accepted:r.accepted,falseClosures:r.falseClosures,final:r.final,
    meanPositionErrorMetres:r.meanPositionErrorMetres,poses:r.poses};
}
export type LabLoopClosure=ReturnType<typeof labLoopClosure>;

export const DEFAULT_LOSS_SEED=LOSS_POINTS.seedBase;

export function labRelocalization(trace:{sensors:unknown[]},seed:number){
  const {lostAt,gap}=lossPoint(seed,trace.sensors.length);
  const r=relocalizeAfterLoss(trace,lostAt,gap);
  return {format:'microduck-lab-relocalization',version:1,seed,lostAt,gap,keyframes:r.keyframes,status:r.status,
    attempts:r.attempts.map(({locateSeconds:_,...a})=>a),pose:r.pose,error:r.error,resumed:r.resumed,resumeLoss:r.resumeLoss};
}
export type LabRelocalization=ReturnType<typeof labRelocalization>;
