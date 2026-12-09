import type {CoupledMicroduck} from './coupled';
import type {Frame,RobotProfile} from './model';
import {IK_ANGLE_TOLERANCE,IK_POSITION_TOLERANCE,rotationError,type FramePose} from './pose-ik';
import {footPoses,solveStance,type StanceTarget} from './stance';

/** Placement puts the lowest sole vertex 1 mm above the floor; the other sole must be within this height to count as supported. */
const SUPPORT_HEIGHT=.003;
/** Sole normal (foot z axis) tilt from vertical. The verified standing stance rests at 5.0°. */
export const MAX_SOLE_TILT_DEGREES=6;
/** Minimum distance from the centre of mass to the sole support polygon edge. */
export const MIN_SUPPORT_MARGIN=.005;
/** Holding torque must stay within this fraction of each actuator's force limit. */
const TORQUE_FRACTION=.5;
const deg=180/Math.PI;

export type StanceVerdict='feasible'|'unreachable'|'colliding'|'unsupported';
export interface FootErrors {positionMetres:number;angleDegrees:number}
export interface StancePreview {
  format:'stance-preview';version:1;
  target:StanceTarget;verdict:StanceVerdict;reason:string;
  q:number[];
  /** Rumoca FK pose errors of the IK solution. */
  ik:{left:FootErrors&{iterations:number};right:FootErrors&{iterations:number}};
  /** The same joint pose placed in MuJoCo: foot errors against the target, sole heights and contacts. */
  mujoco?:{left:FootErrors;right:FootErrors;soleHeightsMetres:[number,number];soleTiltDegrees:[number,number];selfContacts:number;nonSoleSceneContacts:number;
    centreOfMass:[number,number];supportMarginMetres:number|null;holdTorques?:number[];peakTorqueFraction?:number};
}

const errors=(actual:FramePose,target:FramePose):FootErrors=>({
  positionMetres:Math.hypot(...actual.position.map((v,i)=>v-target.position[i])),
  angleDegrees:rotationError(actual.rotation,target.rotation).angle*deg,
});

/**
 * Solve a two-foot stance with Rumoca FK, then place the pose statically in a dedicated MuJoCo
 * instance (never the episode's) to check collisions and two-foot support.
 */
export function previewStance(previewSim:CoupledMicroduck,profile:RobotProfile,fk:(q:number[])=>Frame[],start:number[],target:StanceTarget):StancePreview{
  const solution=solveStance(profile,fk,start,target);
  const ik={left:{positionMetres:solution.left.positionError,angleDegrees:solution.left.angleError*deg,iterations:solution.left.iterations},
    right:{positionMetres:solution.right.positionError,angleDegrees:solution.right.angleError*deg,iterations:solution.right.iterations}};
  const base={format:'stance-preview' as const,version:1 as const,target,q:solution.q,ik};
  if(!solution.converged){
    const worst=[ik.left,ik.right].reduce((a,b)=>a.positionMetres+a.angleDegrees/1000>b.positionMetres+b.angleDegrees/1000?a:b);
    return {...base,verdict:'unreachable',reason:`IK residual ${(worst.positionMetres*1000).toFixed(1)} mm, ${worst.angleDegrees.toFixed(1)}° exceeds ${IK_POSITION_TOLERANCE*1000} mm / ${(IK_ANGLE_TOLERANCE*deg).toFixed(0)}°`};
  }
  const placed=previewSim.resetStanding(solution.q,0);
  const feet=footPoses(profile,placed.frames);
  const evidence=previewSim.supportEvidence();
  const tilt=(name:'left_foot'|'right_foot')=>{
    const r=placed.frames[profile.links.length+profile.sites.findIndex(site=>site.name===name)].rotation;
    return Math.acos(Math.max(-1,Math.min(1,r[8])))*deg;
  };
  const mujoco={left:errors(feet.left,target.left),right:errors(feet.right,target.right),
    soleHeightsMetres:evidence.soleHeights,soleTiltDegrees:[tilt('left_foot'),tilt('right_foot')] as [number,number],
    selfContacts:evidence.selfContacts,nonSoleSceneContacts:evidence.nonSoleSceneContacts,
    centreOfMass:evidence.centreOfMass,supportMarginMetres:evidence.supportMarginMetres};
  if(evidence.selfContacts||evidence.nonSoleSceneContacts){
    return {...base,mujoco,verdict:'colliding',reason:`${evidence.selfContacts} self and ${evidence.nonSoleSceneContacts} non-sole scene contacts at the placed pose`};
  }
  const high=Math.max(...evidence.soleHeights);
  if(high>SUPPORT_HEIGHT){
    const side=evidence.soleHeights[0]>evidence.soleHeights[1]?'left':'right';
    return {...base,mujoco,verdict:'unsupported',reason:`${side} sole ${(high*1000).toFixed(1)} mm above the floor; stationary tasks need two-foot support`};
  }
  const steep=Math.max(...mujoco.soleTiltDegrees);
  if(steep>MAX_SOLE_TILT_DEGREES){
    return {...base,mujoco,verdict:'unsupported',reason:`sole tilted ${steep.toFixed(1)}° from the floor exceeds ${MAX_SOLE_TILT_DEGREES}°`};
  }
  const margin=evidence.supportMarginMetres;
  if(margin===null||margin<MIN_SUPPORT_MARGIN){
    return {...base,mujoco,verdict:'unsupported',reason:`centre of mass ${margin===null?'has no support polygon':`${(margin*1000).toFixed(1)} mm from the support edge`}; at least ${MIN_SUPPORT_MARGIN*1000} mm is required`};
  }
  const hold=previewSim.staticHoldTorques(solution.q);
  const limits=previewSim.actuatorLimits();
  const fraction=Math.max(...hold.torques.map((t,i)=>Math.abs(t)/limits[i].forceLimit));
  const loaded={...mujoco,holdTorques:hold.torques,peakTorqueFraction:fraction};
  if(!hold.support.every(Boolean)||hold.tilt>MAX_SOLE_TILT_DEGREES/deg){
    return {...base,mujoco:loaded,verdict:'unsupported',reason:'the pose does not settle on both feet even with stiff actuators'};
  }
  if(fraction>TORQUE_FRACTION){
    return {...base,mujoco:loaded,verdict:'unsupported',reason:`holding torque reaches ${(fraction*100).toFixed(0)}% of an actuator limit; at most ${TORQUE_FRACTION*100}% is allowed`};
  }
  return {...base,mujoco:loaded,verdict:'feasible',reason:'IK within tolerance, no prohibited contact, level two-foot support with centre-of-mass margin, holding torque within limits'};
}
