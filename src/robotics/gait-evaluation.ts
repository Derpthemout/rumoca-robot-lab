import {COUPLED_STEP,type CoupledSnapshot} from './coupled';
import {HELD_OUT_SEEDS} from './recovery-jobs';
import {summarize,type RecoveryEnvironment,type RecoveryOutcome} from './recovery-environment';
import type {RobotProfile} from './model';
import {ReferenceGait,type GaitInference} from './walking';

/**
 * Roadmap A2b: evaluate a gait policy trained elsewhere on the sets that A2 and A5 depend on, against plain
 * VelStand v8, without touching A2's frozen PUSH_SWEEP grid or A5's frozen side-slope seeds.
 */
export const GAIT_OBSERVATION_SIZE=61;
export const GAIT_ACTION_SIZE=14;

/** A2a's development push grid: A2's 16 headings offset by 11.25 degrees, speeds 0.475-0.775 m/s. */
export const DEV_PUSH_GRID={
  speeds:Array.from({length:7},(_,i)=>Math.round((.475+.05*i)*1000)/1000),
  headingsDeg:Array.from({length:16},(_,k)=>k*22.5+11.25),
} as const;

/** Side-slope development seeds; A5's frozen terrain seeds are the held-out 1,000,000-1,000,099. */
export const SIDE_SLOPE_DEV_SEEDS=Array.from({length:100},(_,i)=>7_000_000+i);
export const SIDE_SLOPE_TERRAIN='slope-side-5';

/** Forward travel probe: 0.5 s standing, then 3 s at each command. */
export const PROBE={standSeconds:.5,commandSeconds:3,commands:[0,.5,-.5]} as const;

export type GaitJob=
  |{set:'stepping'|'handBack';seed:number}
  |{set:'devGrid';speed:number;headingDeg:number}
  |{set:'sideSlope';seed:number}
  |{set:'probe';forward:number};

export function gaitJobs():GaitJob[]{
  return [
    ...PROBE.commands.map(forward=>({set:'probe' as const,forward})),
    ...HELD_OUT_SEEDS.map(seed=>({set:'stepping' as const,seed})),
    ...HELD_OUT_SEEDS.map(seed=>({set:'handBack' as const,seed})),
    ...DEV_PUSH_GRID.headingsDeg.flatMap(headingDeg=>DEV_PUSH_GRID.speeds.map(speed=>({set:'devGrid' as const,speed,headingDeg}))),
    ...SIDE_SLOPE_DEV_SEEDS.map(seed=>({set:'sideSlope' as const,seed})),
  ];
}

/** Refuses a policy whose interface differs from VelStand's before any episode runs. */
export async function checkGaitInterface(infer:GaitInference,inputs:readonly string[],outputs:readonly string[]){
  if(inputs.length!==1||outputs.length!==1)throw Error(`A gait policy needs exactly one input and one output (has ${inputs.length} and ${outputs.length})`);
  const probe=new Float32Array(GAIT_OBSERVATION_SIZE);probe[2]=.1;probe[5]=-1;
  let action:Float32Array;
  try {action=await infer(probe);} catch(error){throw Error(`The policy does not accept a 1x${GAIT_OBSERVATION_SIZE} float32 observation: ${(error as Error).message}`);}
  if(action.length!==GAIT_ACTION_SIZE)throw Error(`A gait policy must return ${GAIT_ACTION_SIZE} actions (returned ${action.length})`);
  if(!Array.from(action).every(Number.isFinite))throw Error('The policy returned a non-finite action');
  return {input:inputs[0],output:outputs[0],observation:GAIT_OBSERVATION_SIZE,action:GAIT_ACTION_SIZE};
}

const round=(v:number,d=6)=>+v.toFixed(d);

export interface GaitEnvironments {profile:RobotProfile;flat:RecoveryEnvironment;sideSlope:RecoveryEnvironment}

export async function runGaitJob(job:GaitJob,{profile,flat,sideSlope}:GaitEnvironments,gait:GaitInference):Promise<unknown>{
  switch(job.set){
    case 'stepping':return flat.runStepping(job.seed,gait);
    case 'handBack':return flat.runSteppingHandBack(job.seed,gait);
    case 'devGrid':{
      const o=await flat.runStepping(0,gait,{speed:job.speed,headingRad:job.headingDeg*Math.PI/180});
      return {success:o.success,fallen:o.fallen,limitViolationSteps:o.limitViolationSteps};
    }
    case 'sideSlope':{
      const h=await sideSlope.runSteppingHandBack(job.seed,gait);
      return {seed:job.seed,push:{speed:round(h.push.speed),headingDeg:round(h.push.headingRad*180/Math.PI,3)},success:h.success,fallen:h.fallen,
        limitViolationSteps:h.limitViolationSteps,finalTiltDeg:round(h.finalTiltDeg,4),switchedAtSeconds:h.stepping.switchedAtSeconds,
        handedBackAtSeconds:h.handBack!.handedBackAtSeconds,driftMetres:round(h.handBack!.driftMetres)};
    }
    case 'probe':{
      const g=new ReferenceGait(flat.sim,profile,gait);
      const x0=g.snapshot().root.position[0];let s:CoupledSnapshot=g.snapshot();
      const stand=Math.round(PROBE.standSeconds/COUPLED_STEP),total=stand+Math.round(PROBE.commandSeconds/COUPLED_STEP);
      for(let i=0;i<total;i++)s=await g.step(i<stand?0:job.forward,0);
      const [,x,y]=s.imu.orientation,tilt=Math.acos(Math.max(-1,Math.min(1,1-2*(x*x+y*y))))*180/Math.PI;
      return {forward:job.forward,travelMetres:round(s.root.position[0]-x0,4),finalTiltDeg:round(tilt,2)};
    }
  }
}

type DevOutcome={success:boolean;fallen:boolean;limitViolationSteps:number};
type SideOutcome={success:boolean;fallen:boolean;limitViolationSteps:number;switchedAtSeconds:number|null;handedBackAtSeconds:number|null;driftMetres:number};

/** Highest grid speed at each heading such that it and every lower speed recovered cleanly (null if the lowest did not). */
export function devGridSummary(outcomes:DevOutcome[]){
  const boundary:Record<string,number|null>={};let k=0,clean=0,falls=0,limit=0;
  for(const h of DEV_PUSH_GRID.headingsDeg){
    let up:number|null=null;
    for(const speed of DEV_PUSH_GRID.speeds){
      const o=outcomes[k++];const ok=o.success&&o.limitViolationSteps===0;
      clean+=+ok;falls+=+o.fallen;limit+=+(o.limitViolationSteps>0);
      if(ok&&up===(speed===DEV_PUSH_GRID.speeds[0]?null:Math.round((speed-.05)*1000)/1000))up=speed;
    }
    boundary[h.toFixed(2)]=up;
  }
  return {clean,episodes:outcomes.length,falls,limitViolationEpisodes:limit,cleanBoundaryByHeading:boundary};
}

/** Groups outcomes (in gaitJobs order) into the report's sets. */
export function assembleGaitEvaluation(jobs:GaitJob[],outcomes:unknown[]){
  const of=<T,>(set:GaitJob['set'])=>outcomes.filter((_,i)=>jobs[i].set===set) as T[];
  const stepping=of<RecoveryOutcome>('stepping'),handBack=of<RecoveryOutcome&{handBack?:{handedBackAtSeconds:number|null;driftMetres:number}}>('handBack');
  const side=of<SideOutcome>('sideSlope');
  const failed=(l:{success:boolean;seed:number}[])=>l.filter(o=>!o.success).map(o=>o.seed);
  const count=<T,>(l:T[],f:(o:T)=>boolean)=>l.filter(f).length;
  return {
    probe:of<unknown>('probe'),
    stepping:{summary:summarize(stepping),failedSeeds:failed(stepping)},
    handBack:{summary:summarize(handBack),failedSeeds:failed(handBack),handedBack:count(handBack,o=>o.handBack?.handedBackAtSeconds!=null),
      maxDriftMetres:round(Math.max(...handBack.map(o=>o.handBack?.driftMetres??0)))},
    devGrid:devGridSummary(of<DevOutcome>('devGrid')),
    sideSlope:{terrain:SIDE_SLOPE_TERRAIN,seeds:[SIDE_SLOPE_DEV_SEEDS[0],SIDE_SLOPE_DEV_SEEDS.length],
      summary:{success:count(side,o=>o.success),falls:count(side,o=>o.fallen),limitViolationEpisodes:count(side,o=>o.limitViolationSteps>0),
        stepped:count(side,o=>o.switchedAtSeconds!==null),handedBack:count(side,o=>o.handedBackAtSeconds!==null),
        maxDriftMetres:Math.max(...side.map(o=>o.driftMetres))},outcomes:side},
  };
}
