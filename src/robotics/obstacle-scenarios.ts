import type {SelfOcclusion} from './self-occlusion';
import type {BodyOutline} from './body-outline';
import type {CoupledMicroduck} from './coupled';
import {prepareReplayNavigation, type LidarReplayReport} from './lidar-replay';
import type {Point2} from './mapping';
import type {RobotProfile} from './model';
import {BRAKE_HOLD_SECONDS,BRAKE_TIMEOUT,HOLD_SECONDS,NavigationTrial,WAYPOINT_TOLERANCE,type ScheduledObstacle} from './navigation';
import type {GaitInference} from './walking';

interface Scenario {
  id:string;
  expected:'passed'|'blocked'|'insertion-rejected';
  obstacle?:ScheduledObstacle;
}

// Declared before evaluation. The path and scanner are the standard reference-walk replay fixture.
const cases: readonly Scenario[] = [
  {id:'unobstructed',expected:'passed'},
  {id:'outside-corridor',expected:'passed',obstacle:{position:[0,.32],appearAtSeconds:.6}},
  {id:'goal-at-0.8',expected:'blocked',obstacle:{position:[.125,-.125],appearAtSeconds:.8}},
  {id:'south-goal-at-0.7',expected:'blocked',obstacle:{position:[.125,-.15],appearAtSeconds:.7}},
  {id:'east-goal-at-0.9',expected:'blocked',obstacle:{position:[.17,-.15],appearAtSeconds:.9}},
  {id:'unsafe-insertion',expected:'insertion-rejected',obstacle:{position:[.025,0],appearAtSeconds:.6}},
];

const goal:Point2=[.128,-.126];
const referenceCells:Point2[]=[[.025,.025],[.075,.025],[.125,.025],[.125,-.025],[.125,-.075],[.125,-.125]];

export function prepareObstacleScenarios(replay:LidarReplayReport){
  const setup=prepareReplayNavigation(replay,goal,.1);
  const {route,initial}=setup;
  if(Math.hypot(initial.x,initial.y,initial.yaw)>1e-6 || route.points.length!==referenceCells.length ||
      route.points.some(([x,y],i)=>Math.hypot(x-referenceCells[i][0],y-referenceCells[i][1])>1e-6)){
    throw Error('Record and replay the bundled reference walk from its default starting pose before running these scenarios.');
  }
  return setup;
}

/** The caller owns the isolated simulation. Each trial resets it before using the shared policy. */
export async function runObstacleScenarios(sim:CoupledMicroduck, profile:RobotProfile, infer:GaitInference,
    setup:ReturnType<typeof prepareObstacleScenarios>,bodyOutline?:BodyOutline,selfOcclusion?:SelfOcclusion){
  const results=[];
  for(const scenario of cases){
    const trial=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,obstacle:scenario.obstacle,bodyOutline,selfOcclusion});
    let state=trial.snapshot();
    while(!state.navigation.done)state=await trial.step();
    const nav=state.navigation,replay=nav.replay!;
    const obstacle=replay.obstacleTrial,obstruction=replay.obstruction;
    const substeps=sim.obstacleSubstepEvidence();
    const expectedSubsteps=obstacle?Math.round((state.time-obstacle.appearedAtSeconds)/sim.info.timestep):0;
    const contactEvidence={...substeps,expectedSubsteps,contactFrames:obstacle?.robotContactFrames??0};
    const contactFree=substeps.contactSubsteps===0&&contactEvidence.contactFrames===0&&
      substeps.checkedSubsteps===expectedSubsteps;
    const brakingSeconds=obstruction?state.time-obstruction.detectedAtSeconds:null;
    const meetsStop=brakingSeconds!==null&&brakingSeconds<=BRAKE_TIMEOUT+1e-9&&replay.brakingHoldSeconds>=BRAKE_HOLD_SECONDS;
    const meetsGoal=nav.holdTime>=HOLD_SECONDS&&replay.trueGoalErrorMetres<=WAYPOINT_TOLERANCE;
    const matches=nav.phase===scenario.expected&&contactFree&&
      (scenario.expected==='passed'?meetsGoal&&(scenario.obstacle===undefined||expectedSubsteps>0):
        scenario.expected==='blocked'?meetsStop&&expectedSubsteps>0:obstacle===undefined&&replay.insertionClearanceMetres!==undefined);
    results.push({scenario,actual:nav.phase,matches,detail:nav.detail??null,elapsedSeconds:state.time,
      appearedAtSeconds:obstacle?.appearedAtSeconds??null,detectedAtSeconds:obstruction?.detectedAtSeconds??null,
      detectionLatencySeconds:obstacle&&obstruction?obstruction.detectedAtSeconds-obstacle.appearedAtSeconds:null,
      brakingSeconds,brakingHoldSeconds:replay.brakingHoldSeconds,goalHoldSeconds:nav.holdTime,
      trueGoalErrorMetres:replay.trueGoalErrorMetres,estimatedGoalErrorMetres:nav.goalError,
      minimumRootClearanceMetres:obstacle?.minimumRootClearanceMetres??null,
      insertionClearanceMetres:replay.insertionClearanceMetres??null,contactEvidence,...(selfOcclusion?{selfOcclusion:trial.selfOcclusionStats}:{})});
  }
  return {format:'microduck-obstacle-scenarios',version:1,model:sim.info,route:setup.route,
    limits:{goalToleranceMetres:WAYPOINT_TOLERANCE,goalHoldSeconds:HOLD_SECONDS,brakeHoldSeconds:BRAKE_HOLD_SECONDS,
      brakingDeadlineSeconds:BRAKE_TIMEOUT,physicsSubstepSeconds:sim.info.timestep},results,
    passed:results.every(result=>result.matches)};
}

export type ObstacleScenariosReport=Awaited<ReturnType<typeof runObstacleScenarios>>;
