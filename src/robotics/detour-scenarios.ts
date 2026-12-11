import type {SelfOcclusion} from './self-occlusion';
import type {BodyOutline} from './body-outline';
import type {CoupledMicroduck} from './coupled';
import {prepareReplayNavigation,type LidarReplayReport} from './lidar-replay';
import type {Point2} from './mapping';
import type {RobotProfile} from './model';
import {BRAKE_HOLD_SECONDS,BRAKE_TIMEOUT,HOLD_SECONDS,NavigationTrial,WAYPOINT_TOLERANCE,type ScheduledObstacle} from './navigation';
import type {GaitInference} from './walking';

interface DetourCase {id:string; expected:'passed'|'replan-refused'; obstacle:ScheduledObstacle}
const cases:readonly DetourCase[]=[
  {id:'center-segment',expected:'passed',obstacle:{position:[.05,-.175],appearAtSeconds:.5}},
  {id:'west-segment',expected:'passed',obstacle:{position:[-.045,-.21],appearAtSeconds:.7}},
  {id:'east-early-segment',expected:'passed',obstacle:{position:[.10,-.205],appearAtSeconds:.8}},
  {id:'blocked-goal',expected:'replan-refused',obstacle:{position:[.025,-.425],appearAtSeconds:.7}},
];

export function prepareDetourScenarios(replay:LidarReplayReport){
  const goal:Point2=[.025,-.426];
  const setup=prepareReplayNavigation(replay,goal,.1,.5);
  if(Math.hypot(setup.initial.x,setup.initial.y,setup.initial.yaw)>1e-6){
    throw Error('Replay the bundled reference walk from its default start to run the detour cases.');
  }
  return setup;
}

export async function runDetourScenarios(sim:CoupledMicroduck,profile:RobotProfile,infer:GaitInference,
    setup:ReturnType<typeof prepareDetourScenarios>,bodyOutline?:BodyOutline,selfOcclusion?:SelfOcclusion){
  const results=[];
  for(const scenario of cases){
    const trial=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,
      obstacle:scenario.obstacle,resumeAfterObstacle:true,bodyOutline,selfOcclusion});
    let state=trial.snapshot(),stepCount=0;
    while(!state.navigation.done){
      const next=await trial.step();
      if(next.time<state.time||next.time-state.time>.020001)throw Error('Detour trial broke simulation clock continuity.');
      if(next.time>state.time)stepCount++;
      state=next;
    }
    const nav=state.navigation,replay=nav.replay!;
    const detour=replay.detour??null,obstacle=replay.obstacleTrial;
    const contactEvidence={...sim.obstacleSubstepEvidence(),boundaryContactFrames:obstacle?.robotContactFrames??0};
    const expectedSubsteps=obstacle?Math.round((state.time-obstacle.appearedAtSeconds)/sim.info.timestep):0;
    const contactFree=contactEvidence.contactSubsteps===0&&contactEvidence.boundaryContactFrames===0&&
      expectedSubsteps>0&&contactEvidence.checkedSubsteps===expectedSubsteps;
    const goalHold=nav.holdTime>=HOLD_SECONDS&&replay.trueGoalErrorMetres<=WAYPOINT_TOLERANCE;
    const matches=nav.phase===scenario.expected&&contactFree&&replay.brakingHoldSeconds>=BRAKE_HOLD_SECONDS&&
      (scenario.expected==='passed' ? Boolean(detour&&detour.newScansDuringBrake>0&&
        detour.stoppedAtSeconds-detour.detectedAtSeconds<=BRAKE_TIMEOUT+1e-9&&goalHold):
        detour===null&&(replay.liveScansDuringBrake??0)>0&&nav.detail==='Original goal is blocked or lacks observed clearance.');
    results.push({scenario,actual:nav.phase,matches,detail:nav.detail??null,elapsedSeconds:state.time,stepCount,detour,
      trueGoalErrorMetres:replay.trueGoalErrorMetres,goalHoldSeconds:nav.holdTime,brakingHoldSeconds:replay.brakingHoldSeconds,
      contactEvidence:{...contactEvidence,expectedSubsteps},...(selfOcclusion?{selfOcclusion:trial.selfOcclusionStats}:{})});
  }
  return {format:'microduck-detour-scenarios',version:1,route:setup.route,model:sim.info,results,passed:results.every(r=>r.matches)};
}

export type DetourScenariosReport=Awaited<ReturnType<typeof runDetourScenarios>>;
