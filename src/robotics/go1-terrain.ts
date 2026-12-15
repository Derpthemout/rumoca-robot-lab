import {RobotEpisode} from './episode';
import type {MujocoArticulatedRobot,MujocoRobotState} from './episode-robots';
import {Go1JoystickController,type Go1Inference} from './go1';
import {go1Measures,go1PushRecord} from './go1-push';
import {TERRAINS,type Terrain} from './terrain';

/**
 * Roadmap E5: Go1 under Playground's joystick policy on the lab's slopes and on Go1-sized steps.
 * Criteria: docs/plans/robot-lab-roadmap.md, "E5 thresholds".
 */
export const GO1_TERRAINS:Readonly<Record<string,Terrain>>={
  'slope-up-5':TERRAINS['slope-up-5'],'slope-down-5':TERRAINS['slope-down-5'],'slope-side-5':TERRAINS['slope-side-5'],
  'step-up-3cm':{kind:'step',heightMetres:.03,edgeMetres:.25,headingDeg:0,robotOn:'lower'},
  'step-down-3cm':{kind:'step',heightMetres:.03,edgeMetres:.25,headingDeg:0,robotOn:'upper'},
};
/** E2's policy standing and walking bars, applied on every terrain. */
export const GO1_TERRAIN_BARS={
  stand:{seconds:10,maxTiltDeg:5,maxHeightChangeMetres:.03,maxDriftMetres:.05},
  walk:{restSeconds:1,walkSeconds:5,command:[.5,0,0] as const,forwardMetres:[1.25,3.75] as const,maxLateralMetres:.5,maxHeadingChangeDeg:20,
    maxTiltDeg:15,minHeightMetres:.18},
  push:{minSuccesses:95,maxLimitViolationSteps:0},
} as const;

const heading=(s:MujocoRobotState)=>{const [w,x,y,z]=s.root.quaternion;return Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));};
const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a));

async function run(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference,command:(t:number)=>[number,number,number],seconds:number){
  const episode=new RobotEpisode(robot,new Go1JoystickController(home,infer,command),{seed:0,maxSteps:Math.round(seconds/.02)});
  episode.reset();
  const states=[robot.snapshot()];
  while(!episode.done){await episode.step();states.push(robot.snapshot());}
  return states;
}

/** Standing with a zero command for 10 s, against E2's bar. */
export async function go1TerrainStand(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference){
  const B=GO1_TERRAIN_BARS.stand,{tiltDeg,height}=go1Measures(robot.terrain);
  const states=await run(robot,home,infer,()=>[0,0,0],B.seconds),settled=states.find(s=>s.time>=.5-1e-9)!;
  const report={maxTiltDeg:Math.max(...states.map(tiltDeg)),
    maxHeightChangeMetres:Math.max(...states.filter(s=>s.time>=.5-1e-9).map(s=>Math.abs(height(s)-height(settled)))),
    driftMetres:Math.hypot(states.at(-1)!.root.position[0]-states[0].root.position[0],states.at(-1)!.root.position[1]-states[0].root.position[1])};
  return {...report,meetsBar:report.maxTiltDeg<=B.maxTiltDeg&&report.maxHeightChangeMetres<=B.maxHeightChangeMetres&&report.driftMetres<=B.maxDriftMetres};
}

/** At rest for 1 s, then 0.5 m/s forward for 5 s, against E2's bar. */
export async function go1TerrainWalk(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference){
  const B=GO1_TERRAIN_BARS.walk,{tiltDeg,height}=go1Measures(robot.terrain);
  const states=await run(robot,home,infer,t=>t<B.restSeconds?[0,0,0]:[...B.command] as [number,number,number],B.restSeconds+B.walkSeconds);
  const start=states.find(s=>s.time>=B.restSeconds-1e-9)!,end=states.at(-1)!,h=heading(start);
  const dx=end.root.position[0]-start.root.position[0],dy=end.root.position[1]-start.root.position[1];
  let turn=0,peak=0;
  for(const [i,s] of states.entries())if(s.time>=B.restSeconds-1e-9&&i){turn+=wrap(heading(s)-heading(states[i-1]));peak=Math.max(peak,Math.abs(turn));}
  const report={forwardMetres:dx*Math.cos(h)+dy*Math.sin(h),lateralMetres:-dx*Math.sin(h)+dy*Math.cos(h),headingChangeDeg:Math.abs(turn)*180/Math.PI,
    maxTiltDeg:Math.max(...states.map(tiltDeg)),minHeightMetres:Math.min(...states.map(height)),endRoot:[...end.root.position]};
  return {...report,meetsBar:report.forwardMetres>=B.forwardMetres[0]&&report.forwardMetres<=B.forwardMetres[1]&&
    Math.abs(report.lateralMetres)<=B.maxLateralMetres&&report.headingChangeDeg<=B.maxHeadingChangeDeg&&
    report.maxTiltDeg<=B.maxTiltDeg&&report.minHeightMetres>=B.minHeightMetres};
}

/** E4's contract-range pushes on this robot's terrain, against E4's bar. */
export async function go1TerrainPushes(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference,first:number,count:number){
  const record=await go1PushRecord(robot,home,infer,first,count,'contract'),B=GO1_TERRAIN_BARS.push;
  return {...record,meetsBar:record.summary.successes>=B.minSuccesses&&record.summary.limitViolationSteps<=B.maxLimitViolationSteps};
}
