import {chain,type Frame,type RobotProfile,type Vec3} from './model';
import {axisAngle,compose,relativePose,rotate,solvePoseIK,type FramePose,type PoseIKResult} from './pose-ik';

export interface StanceFeet {left:FramePose;right:FramePose}
export interface StanceTarget extends StanceFeet {name:string}
/** Trunk displacement relative to fixed feet, in a floor-aligned trunk frame (metres, degrees). */
export interface StanceOffset {forward:number;lateral:number;down:number;yawDegrees:number;leftLift?:number}

const FEET=['left_foot','right_foot'] as const;

function siteIndex(profile:RobotProfile,name:string){
  const index=profile.sites.findIndex(site=>site.name===name);
  if(index<0)throw Error(`Stance tasks need the ${name} site`);
  return profile.links.length+index;
}

/** Foot site poses in the root link frame. Works for Rumoca (root-relative) and MuJoCo (world) frames alike. */
export function footPoses(profile:RobotProfile,frames:Frame[]):StanceFeet{
  const [left,right]=FEET.map(name=>relativePose(frames[0],frames[siteIndex(profile,name)]));
  return {left,right};
}

/**
 * Rigidly moves both feet so the trunk is displaced by `offset` relative to them.
 * `up` is the floor normal in the trunk frame. Rotation is about `up`, through the feet midpoint,
 * so feet that were flat on the floor stay flat. `leftLift` raises only the left foot (an unsupported target).
 */
export function offsetStance(base:StanceFeet,up:Vec3,offset:StanceOffset,name:string):StanceTarget{
  const n=Math.hypot(...up),u=up.map(v=>v/n) as Vec3;
  const xDot=u[0],fx:Vec3=[1-u[0]*xDot,-u[1]*xDot,-u[2]*xDot],fn=Math.hypot(...fx),f=fx.map(v=>v/fn) as Vec3;
  const l:Vec3=[u[1]*f[2]-u[2]*f[1],u[2]*f[0]-u[0]*f[2],u[0]*f[1]-u[1]*f[0]];
  const shift=[0,1,2].map(i=>-offset.forward*f[i]-offset.lateral*l[i]) as Vec3;
  const r=axisAngle(u,-offset.yawDegrees*Math.PI/180);
  const mid=[0,1,2].map(i=>(base.left.position[i]+base.right.position[i])/2) as Vec3;
  const move=(pose:FramePose,lift=0):FramePose=>{
    // Microduck's legs have no ankle roll: a foot holding its orientation moves only within its leg plane,
    // whose normal is the foot's y axis. Crouch along that plane, scaled so both feet rise equally.
    const normal:Vec3=[pose.rotation[1],pose.rotation[4],pose.rotation[7]],dot=u.reduce((sum,v,i)=>sum+v*normal[i],0);
    const inPlane=u.map((v,i)=>v-dot*normal[i]) as Vec3,vertical=inPlane.reduce((sum,v,i)=>sum+v*u[i],0);
    const crouch=inPlane.map(v=>offset.down*v/vertical) as Vec3;
    const p=rotate(r,pose.position.map((v,i)=>v-mid[i]) as Vec3);
    return {position:p.map((v,i)=>v+mid[i]+shift[i]+crouch[i]+lift*u[i]) as Vec3,rotation:compose(r,pose.rotation)};
  };
  return {name,left:move(base.left,offset.leftLift??0),right:move(base.right)};
}

export interface StanceSolution {q:number[];left:PoseIKResult;right:PoseIKResult;converged:boolean}

/** Solves each leg chain independently. Non-leg joints keep their starting values. */
export function solveStance(profile:RobotProfile,fk:(q:number[])=>Frame[],start:number[],target:StanceFeet):StanceSolution{
  const limits=profile.joints.map(joint=>joint.limits);
  let q=start.slice();
  const results=FEET.map(name=>{
    const index=siteIndex(profile,name),side=name==='left_foot'?target.left:target.right;
    const result=solvePoseIK(x=>{const frames=fk(x);return relativePose(frames[0],frames[index]);},q,limits,chain(profile,name),side);
    q=result.q;
    return result;
  }) as [PoseIKResult,PoseIKResult];
  return {q,left:results[0],right:results[1],converged:results.every(result=>result.converged)};
}
