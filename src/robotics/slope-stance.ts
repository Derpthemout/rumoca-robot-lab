import type {Frame,RobotProfile,Vec3} from './model';
import {compose,rotate,type FramePose} from './pose-ik';
import {footPoses,solveStance,type StanceFeet,type StanceSolution,type StanceTarget} from './stance';
import {standingPose} from './standing';
import {slopeQuaternion,type Terrain} from './terrain';

/**
 * Roadmap A5a: a standing pose for a declared slope with the trunk level and both feet flat on the surface.
 * The flat standing feet are rotated rigidly with the slope about their midpoint, so each sole keeps its flat-ground
 * attitude relative to the surface. Microduck has no ankle roll, so on a sideways slope the trunk may need to shift
 * sideways and crouch for the legs to reach; `offset` gives that shift in the level trunk frame.
 */
export interface SlopeOffset {lateral:number;down:number}

function quaternionMatrix([w,x,y,z]:[number,number,number,number]){
  return [1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
}

/** Foot targets in the level trunk frame. With a flat terrain and zero offset this returns the flat feet unchanged. */
export function slopeFeet(flat:StanceFeet,terrain:Terrain,offset:SlopeOffset={lateral:0,down:0}):StanceFeet{
  const r=quaternionMatrix(slopeQuaternion(terrain));
  const mid=[0,1,2].map(i=>(flat.left.position[i]+flat.right.position[i])/2) as Vec3;
  // Moving the trunk by (0, lateral, -down) moves the feet by the opposite amount in the trunk frame.
  const shift:Vec3=[0,-offset.lateral,offset.down];
  const move=(pose:FramePose):FramePose=>{
    const p=rotate(r,pose.position.map((v,i)=>v-mid[i]) as Vec3);
    return {position:p.map((v,i)=>v+mid[i]+shift[i]) as Vec3,rotation:compose(r,pose.rotation)};
  };
  return {left:move(flat.left),right:move(flat.right)};
}

export interface SlopeStance {terrain:Terrain;offset:SlopeOffset;target:StanceTarget;solution:StanceSolution;
  /** Worst foot residuals of the Rumoca IK solution. */
  positionErrorMetres:number;angleErrorRad:number}

/** Offsets searched when the level-trunk target with no offset is out of reach: lateral every 5 mm in ±2 cm, crouch −5/0/+5 mm,
 * then lateral every 1 mm within ±4 mm of the best. The pick is the smallest IK residual (1° weighs 0.87 mm, as in the IK). */
export const SLOPE_OFFSET_SEARCH={coarseLateral:{range:.02,step:.005},down:[-.005,0,.005],fineLateral:{range:.004,step:.001}} as const;

const residual=(s:SlopeStance)=>s.positionErrorMetres+.05*s.angleErrorRad;

/** Solves the slope stance with Rumoca FK: no offset if that converges, otherwise the best offset from SLOPE_OFFSET_SEARCH. */
export function solveSlopeStance(profile:RobotProfile,fk:(q:number[])=>Frame[],terrain:Terrain):SlopeStance{
  const start=standingPose(profile),flat=footPoses(profile,fk(start));
  const attempt=(offset:SlopeOffset):SlopeStance=>{
    const target={name:`${terrain.kind}:${JSON.stringify(offset)}`,...slopeFeet(flat,terrain,offset)};
    const solution=solveStance(profile,fk,start,target);
    return {terrain,offset,target,solution,
      positionErrorMetres:Math.max(solution.left.positionError,solution.right.positionError),
      angleErrorRad:Math.max(solution.left.angleError,solution.right.angleError)};
  };
  const level=attempt({lateral:0,down:0});
  if(level.solution.converged)return level;
  const grid=(range:number,step:number,centre=0)=>Array.from({length:Math.round(2*range/step)+1},(_,i)=>Math.round((centre-range+i*step)*1e6)/1e6);
  const {coarseLateral,down,fineLateral}=SLOPE_OFFSET_SEARCH;
  let best=level;
  for(const d of down)for(const lateral of grid(coarseLateral.range,coarseLateral.step)){
    const candidate=attempt({lateral,down:d});if(residual(candidate)<residual(best))best=candidate;
  }
  const coarse=best.offset;
  for(const lateral of grid(fineLateral.range,fineLateral.step,coarse.lateral)){
    const candidate=attempt({lateral,down:coarse.down});if(residual(candidate)<residual(best))best=candidate;
  }
  return best;
}
