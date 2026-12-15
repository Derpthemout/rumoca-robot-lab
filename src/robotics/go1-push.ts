import {RobotEpisode} from './episode';
import type {MujocoArticulatedRobot,MujocoRobotState} from './episode-robots';
import {Go1JoystickController,type Go1Inference} from './go1';
import {seededRandom} from './seeded-random';
import {groundHeight,groundNormal,type Terrain} from './terrain';

/**
 * Roadmap E4: seeded pushes on Go1 under Playground's joystick policy with a zero command, run through RobotEpisode.
 * A push adds a horizontal velocity to the trunk at `pushAtSeconds`, as the Push Lab does for Microduck.
 * Criteria and the frozen speed range: docs/plans/robot-lab-roadmap.md, "E4 thresholds".
 */
export const GO1_PUSH={
  format:'go1-push',version:1,
  episodeSeconds:4,pushAtSeconds:1,
  command:[0,0,0] as const,
  contractRange:[.5,2.5] as const,stressRange:[2.5,4] as const,
  developmentSeeds:{first:8_000_000,count:100},
  heldOutSeeds:{first:9_000_000,count:100},
  success:'not fallen; final 0.5 s: trunk tilt below 5 degrees and horizontal root speed below 0.05 m/s',
  fall:'trunk tilt at least 45 degrees or root height below 0.15 m (terminates)',
  settle:'the first time after the push from which tilt stays below 5 degrees and horizontal root speed below 0.05 m/s to the end',
  limitViolation:'a step where any measured joint exceeds its limit by more than 0.001 rad',
} as const;

export interface Go1Push {speed:number;headingRad:number}
export function go1PushForSeed(seed:number,[lo,hi]:readonly [number,number]):Go1Push{
  if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Seeds are whole numbers from 0 to 4294967295');
  const random=seededRandom(seed^0x1f0e4b6d);
  return {speed:lo+(hi-lo)*random(),headingRad:2*Math.PI*random()};
}

export interface Go1PushOutcome {
  seed:number;push:Go1Push;success:boolean;fallen:boolean;fellAtSeconds:number|null;settledAtSeconds:number|null;
  steps:number;limitViolationSteps:number;peakTiltDeg:number;minHeightMetres:number;driftMetres:number;finalTiltDeg:number;finalSpeed:number;
}

const flatTilt=(s:MujocoRobotState)=>{const [,x,y]=s.root.quaternion;return Math.acos(Math.min(1,1-2*(x*x+y*y)))*180/Math.PI;};
/**
 * Roadmap E5 measures: tilt from the starting surface's normal, and root height above the ground beneath it. On flat ground
 * they are E2's and E4's measures, computed the same way.
 */
export function go1Measures(terrain:Terrain){
  if(terrain.kind==='flat')return {tiltDeg:flatTilt,height:(s:MujocoRobotState)=>s.root.position[2]};
  const n=groundNormal(terrain);
  return {tiltDeg:(s:MujocoRobotState)=>{const [w,x,y,z]=s.root.quaternion;
      const up=[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)];
      return Math.acos(Math.max(-1,Math.min(1,up[0]*n[0]+up[1]*n[1]+up[2]*n[2])))*180/Math.PI;},
    height:(s:MujocoRobotState)=>s.root.position[2]-groundHeight(terrain,s.root.position[0],s.root.position[1])};
}
const speedOf=(s:MujocoRobotState)=>Math.hypot(s.root.linearVelocity[0],s.root.linearVelocity[1]);

/** One push episode on a fresh reset. `push` overrides the seed's push (the seed still names the episode). */
export async function runGo1Push(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference,seed:number,push:Go1Push,
  record?:(state:MujocoRobotState)=>void):Promise<Go1PushOutcome>{
  if(!(Number.isFinite(push.speed)&&push.speed>=0&&push.speed<=5&&Number.isFinite(push.headingRad)))throw Error('Push speed must be 0 to 5 m/s');
  const steps=Math.round(GO1_PUSH.episodeSeconds/.02),pushStep=Math.round(GO1_PUSH.pushAtSeconds/.02);
  const episode=new RobotEpisode(robot,new Go1JoystickController(home,infer,()=>GO1_PUSH.command),{seed,maxSteps:steps});
  episode.reset();
  const limits=robot.description.jointLimits,{tiltDeg:tiltOf,height}=go1Measures(robot.terrain);
  let state=robot.snapshot();record?.(state);
  const start=state.root.position;
  let limitViolationSteps=0,peakTiltDeg=tiltOf(state),minHeightMetres=height(state),fellAtSeconds:number|null=null,settledAtSeconds:number|null=null;
  for(let step=0;!episode.done;step++){
    // The push lands between control steps, after the state the policy saw at pushAtSeconds was recorded.
    if(step===pushStep)robot.pushRoot(push.speed*Math.cos(push.headingRad),push.speed*Math.sin(push.headingRad));
    await episode.step();
    state=robot.snapshot();record?.(state);
    if(state.q.some((q,i)=>q<limits[i][0]-.001||q>limits[i][1]+.001))limitViolationSteps++;
    const tilt=tiltOf(state);
    peakTiltDeg=Math.max(peakTiltDeg,tilt);minHeightMetres=Math.min(minHeightMetres,height(state));
    if(state.time>GO1_PUSH.pushAtSeconds){
      const quiet=tilt<5&&speedOf(state)<.05;
      if(!quiet)settledAtSeconds=null;else if(settledAtSeconds===null)settledAtSeconds=state.time;
    }
    if(tilt>=45||height(state)<.15){fellAtSeconds=state.time;break;}
  }
  const fallen=fellAtSeconds!==null,end=state.root.position;
  const success=!fallen&&settledAtSeconds!==null&&settledAtSeconds<=GO1_PUSH.episodeSeconds-.5+1e-9;
  return {seed,push,success,fallen,fellAtSeconds,settledAtSeconds:fallen?null:settledAtSeconds,steps:Math.round(state.time/.02),limitViolationSteps,
    peakTiltDeg,minHeightMetres,driftMetres:Math.hypot(end[0]-start[0],end[1]-start[1]),finalTiltDeg:tiltOf(state),finalSpeed:speedOf(state)};
}

export type Go1PushRange='contract'|'stress';
const rangeOf=(range:Go1PushRange)=>range==='contract'?GO1_PUSH.contractRange:GO1_PUSH.stressRange;

/** A seeded push record over consecutive seeds (roadmap E4), with the outcome of every episode. */
export async function go1PushRecord(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference,first:number,count:number,range:Go1PushRange){
  const episodes:Go1PushOutcome[]=[];
  for(let seed=first;seed<first+count;seed++)episodes.push(await runGo1Push(robot,home,infer,seed,go1PushForSeed(seed,rangeOf(range))));
  const settled=episodes.filter(e=>e.success).map(e=>e.settledAtSeconds!-GO1_PUSH.pushAtSeconds).sort((a,b)=>a-b);
  return {format:'go1-push-record',version:1,contract:GO1_PUSH,...(robot.terrain.kind==='flat'?{}:{terrain:robot.terrain}),range,speedRange:rangeOf(range),seeds:{first,count},
    summary:{successes:episodes.filter(e=>e.success).length,falls:episodes.filter(e=>e.fallen).length,
      unsettled:episodes.filter(e=>!e.success&&!e.fallen).length,limitViolationSteps:episodes.reduce((n,e)=>n+e.limitViolationSteps,0),
      medianSettleSecondsAfterPush:settled.length?settled[Math.floor(settled.length/2)]:null,
      fastestRecoveredPush:Math.max(0,...episodes.filter(e=>e.success).map(e=>e.push.speed)),
      slowestFallingPush:episodes.some(e=>e.fallen)?Math.min(...episodes.filter(e=>e.fallen).map(e=>e.push.speed)):null},
    episodes};
}
