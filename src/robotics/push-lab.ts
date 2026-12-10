import type {CoupledMicroduck,CoupledSnapshot} from './coupled';
import type {Frame,RobotProfile,Vec3} from './model';
import {RECOVERY_CONTRACT,RecoveryEnvironment,pushForSeed,secondPushForSeed,type Push,type RecoveryOutcome,type ResidualPolicy} from './recovery-environment';
import {solveSlopeStance} from './slope-stance';
import {readOrientation,standingPose} from './standing';
import {FLAT,LAB_TERRAINS,type Terrain} from './terrain';
import type {GaitInference} from './walking';

/**
 * Push Lab: one push-recovery episode, recorded for playback in the lab. It runs the same RecoveryEnvironment
 * episodes as the evaluations, so a seed's outcome here equals its outcome in the committed evidence on flat ground.
 */
export const PUSH_CONTROLLERS={
  stance:'Stance controller only',
  residual:'Stance + trained residual policy',
  stepping:'Stepping recovery (gait takes over)',
  handBack:'Stepping, then back to stance',
  returnToStart:'Stepping, walk back to the start, then stance',
  repeated:'Two pushes (second after hand-back)',
} as const;
export type PushController=keyof typeof PUSH_CONTROLLERS;
export const PUSH_TERRAINS=['flat',...Object.keys(LAB_TERRAINS)] as const;
export type PushTerrain=(typeof PUSH_TERRAINS)[number];
/** Custom pushes may go beyond the contract's 0.10–0.35 m/s range, up to the strong-push range's 0.8 m/s. */
export const MAX_CUSTOM_PUSH=.8;

export type PushSource={mode:'seed';seed:number}|{mode:'custom';speed:number;headingDeg:number};
export interface PushLabRequest {controller:PushController;terrain:PushTerrain;push:PushSource}

export interface PushLabSample {time:number;frames:Frame[];root:Vec3;tiltDeg:number;support:[boolean,boolean];pushes:Push[]}
export interface PushLabResult {
  format:'push-lab-episode';version:1;request:PushLabRequest;
  terrain:Terrain;stance:{attitude:'surface'|'level';lateralOffsetMetres:number;downOffsetMetres:number};
  push:Push;contractRange:readonly [number,number];
  outcome:RecoveryOutcome&Record<string,unknown>;
  summary:{peakTiltDeg:number;driftMetres:number;durationSeconds:number;switchedAtSeconds:number|null;touchdowns:number|null;handedBackAtSeconds:number|null};
  samples:PushLabSample[];
}

export function validatePushRequest(request:PushLabRequest):PushLabRequest{
  if(!request||!(request.controller in PUSH_CONTROLLERS))throw Error('Choose a recovery controller');
  if(!(PUSH_TERRAINS as readonly string[]).includes(request.terrain))throw Error('Choose a declared terrain');
  const p=request.push;
  if(p?.mode==='seed'){if(!Number.isInteger(p.seed)||p.seed<0||p.seed>0xffffffff)throw Error('Seeds are whole numbers from 0 to 4294967295');}
  else if(p?.mode==='custom'){
    if(!(Number.isFinite(p.speed)&&p.speed>=0&&p.speed<=MAX_CUSTOM_PUSH))throw Error(`Push speed must be 0 to ${MAX_CUSTOM_PUSH} m/s`);
    if(!Number.isFinite(p.headingDeg))throw Error('Push direction must be a number of degrees');
  } else throw Error('Choose a seeded or custom push');
  return request;
}

export interface PushLabDependencies {
  /** Two simulators on the request's terrain: one for the episode, one for static hold torques. */
  sim:CoupledMicroduck;preview:CoupledMicroduck;profile:RobotProfile;
  /** Rumoca forward kinematics, for the slope stance. */
  fk:(q:number[])=>Frame[];
  gait:()=>Promise<GaitInference>;residual:()=>Promise<ResidualPolicy>;
}

export async function runPushLab(request:PushLabRequest,deps:PushLabDependencies):Promise<PushLabResult>{
  const {controller,terrain:terrainName,push:source}=validatePushRequest(request);
  const terrain=terrainName==='flat'?FLAT:LAB_TERRAINS[terrainName];
  if(deps.sim.terrain!==terrain&&JSON.stringify(deps.sim.terrain)!==JSON.stringify(terrain))throw Error('Simulator terrain does not match the request');
  // On slopes, the A5a stance keeps the trunk level with both feet flat on the surface.
  const slope=terrain.kind==='slope'?solveSlopeStance(deps.profile,deps.fk,terrain):undefined;
  if(slope&&!slope.solution.converged)throw Error('No slope stance found for this terrain');
  const pose=slope?slope.solution.q:standingPose(deps.profile),attitude=slope?'level' as const:'surface' as const;
  const hold=deps.preview.staticHoldTorques(pose,1,attitude);
  const environment=new RecoveryEnvironment(deps.sim,deps.profile,hold.torques,{pose,attitude});
  const seed=source.mode==='seed'?source.seed:0;
  const push:Push=source.mode==='seed'?pushForSeed(source.seed):{speed:source.speed,headingRad:source.headingDeg*Math.PI/180};
  const override=source.mode==='custom'?push:undefined;
  const samples:PushLabSample[]=[];
  environment.recorder=(state:CoupledSnapshot,pushes:Push[])=>{
    samples.push({time:state.time,frames:state.frames,root:[...state.root.position] as Vec3,
      tiltDeg:readOrientation(state).tilt*180/Math.PI,support:[...state.support] as [boolean,boolean],pushes:pushes.map(p=>({...p}))});
  };
  let outcome;
  if(controller==='stance')outcome=await environment.run(seed,undefined,override);
  else if(controller==='residual')outcome=await environment.run(seed,await deps.residual(),override);
  else if(controller==='stepping')outcome=await environment.runStepping(seed,await deps.gait(),override);
  else if(controller==='handBack')outcome=await environment.runSteppingHandBack(seed,await deps.gait(),override);
  else if(controller==='returnToStart')outcome=await environment.runReturnToStart(seed,await deps.gait(),override);
  else outcome=await environment.runRepeatedPushes(seed,await deps.gait(),override?[override,override]:[push,secondPushForSeed(seed)]);
  const o=outcome as typeof outcome&{stepping?:{switchedAtSeconds:number|null;touchdowns:number};handBack?:{handedBackAtSeconds:number|null}|null;
    repeated?:{switchesAtSeconds:number[];touchdowns:number;handBacksAtSeconds:number[]}};
  const first=samples[0].root,last=samples.at(-1)!.root;
  return {format:'push-lab-episode',version:1,request,terrain,
    stance:{attitude,lateralOffsetMetres:slope?.offset.lateral??0,downOffsetMetres:slope?.offset.down??0},
    push,contractRange:RECOVERY_CONTRACT.pushSpeedMetresPerSecond,outcome:outcome as RecoveryOutcome&Record<string,unknown>,
    summary:{peakTiltDeg:Math.max(...samples.map(s=>s.tiltDeg)),driftMetres:Math.hypot(last[0]-first[0],last[1]-first[1]),
      durationSeconds:samples.at(-1)!.time,
      switchedAtSeconds:o.stepping?.switchedAtSeconds??o.repeated?.switchesAtSeconds[0]??null,
      touchdowns:o.stepping?.touchdowns??o.repeated?.touchdowns??null,
      handedBackAtSeconds:o.handBack?.handedBackAtSeconds??o.repeated?.handBacksAtSeconds[0]??null},
    samples};
}
