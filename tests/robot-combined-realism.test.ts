// Roadmap B5: the route-plus-push (C2) and mission (C3) suites rerun with the assumed IMU model (B3a) and LiDAR
// self-occlusion (B3b) together. Criteria: docs/plans/robot-lab-roadmap.md, "B5 thresholds". Full mode only.
// UPDATE_COMBINED_FIXTURE=1 rewrites docs/evidence/combined-realism/<set>.json; COMBINED_SET=<set> limits a run to one set.
import {mkdirSync,readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {ASSUMED_IMU} from '../src/robotics/imu-model';
import {labBoxes} from '../src/robotics/lab-scene';
import {prepareReplayNavigation,replayLidarTrace} from '../src/robotics/lidar-replay';
import {validateProfile} from '../src/robotics/model';
import {NavigationTrial,type NavigationOptions} from '../src/robotics/navigation';
import {ROUTE_PUSH,routePushForSeed} from '../src/robotics/route-push';
import {SelfOcclusion} from '../src/robotics/self-occlusion';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {REFERENCE_POLICY_PATH,WalkingTrial} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_COMBINED_FIXTURE;
const dir='docs/evidence/combined-realism/';
/** Declared before the runs: mission i uses IMU seed 12,000,000 + i; the replay trace walk uses 12,000,100. */
export const COMBINED_REALISM={missionSeedBase:12_000_000,traceSeed:12_000_100} as const;
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,new Uint8Array(readFileSync('public/robots/microduck-meshes/'+name))]));
const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
const MISSIONS=JSON.parse(readFileSync('docs/evidence/missions/evaluation.json','utf8')).missions as {name:string;goals:[number,number][]}[];
let engine:Awaited<ReturnType<typeof createMuJoCo>>,session:InferenceSession,occlusion:SelfOcclusion;
const infer=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,61])}))[session.outputNames[0]].data as Float32Array;

beforeAll(async()=>{
  if(!FULL)return;
  engine=await createMuJoCo();env.wasm.numThreads=1;
  session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  occlusion=new SelfOcclusion(profile,meshes);
},120000);
afterAll(async()=>{await session?.release();});

type Mode={occlusion:boolean;imu:boolean};
/** The replay trace: the reference walk scanned every 0.2 s, with the models of this mode. */
async function recordTrace(sim:CoupledMicroduck,mode:Mode){
  const walk=new WalkingTrial(sim,profile,infer,'walk',mode.imu?{model:ASSUMED_IMU,seed:COMBINED_REALISM.traceSeed}:undefined);
  let s=walk.snapshot(),last=-Infinity;const sensors=[];let blocked=0,scans=0;
  while(true){
    if(s.time-last>=.2-1e-9){
      let scan=sampleSensor(levelLidarFrame(s.root.position,s.imu.orientation),'lidar',scene);
      if(mode.occlusion){const r=occlusion.apply(scan,s.frames);scan=r.scan;blocked+=r.occludedRays;scans++;}
      sensors.push({...scan,simulationTime:s.time,placement:'level-root',mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});last=s.time;
    }
    if(s.walking.done)break;s=await walk.step();
  }
  expect(s.walking.phase).toBe('passed');
  const replay=replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors,samples:sensors.map(x=>({time:x.simulationTime}))});
  return {setup:prepareReplayNavigation(replay,[.128,-.126],.1),trace:{scans:sensors.length,occludedRays:mode.occlusion?blocked:null,
    finalLocalizationErrorMetres:+replay.map.history.at(-1)!.positionError.toFixed(4)}};
}
async function finish(nav:NavigationTrial){let m=nav.snapshot();while(!m.navigation.done)m=await nav.step();return m;}

type Case={name:string;phase:string;[k:string]:unknown};
const SETS={
  async routePush(sim:CoupledMicroduck,mode:Mode,only?:Set<string>){
    const {setup,trace}=await recordTrace(sim,mode);const cases:Case[]=[];
    for(let i=0;i<ROUTE_PUSH.count;i++){
      const seed=ROUTE_PUSH.seedBase+i,name=`seed-${seed}`;if(only&&!only.has(name))continue;
      const nav=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,push:routePushForSeed(seed),...options(mode,seed)});
      const m=await finish(nav),r=m.navigation.replay!.recovery!;
      cases.push({name,phase:m.navigation.phase,detail:m.navigation.detail??null,endSeconds:+m.time.toFixed(3),
        trueGoalErrorMetres:+m.navigation.replay!.trueGoalErrorMetres.toFixed(4),triggeredAtSeconds:r.triggeredAtSeconds===null?null:+r.triggeredAtSeconds.toFixed(3),
        resumedAtSeconds:r.resumedAtSeconds===null?null:+r.resumedAtSeconds.toFixed(3),relocalization:r.relocalization?.status??null,
        selfOcclusion:nav.selfOcclusionStats??null});
    }
    return {trace,cases};
  },
  async missions(sim:CoupledMicroduck,mode:Mode,only?:Set<string>){
    const {setup,trace}=await recordTrace(sim,mode);const cases:Case[]=[];
    for(const [i,mission] of MISSIONS.entries()){
      if(only&&!only.has(mission.name))continue;
      const nav=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,missionGoals:mission.goals,
        ...options(mode,COMBINED_REALISM.missionSeedBase+i)});
      const m=await finish(nav),record=m.navigation.replay!.mission!;
      cases.push({name:mission.name,phase:m.navigation.phase,detail:m.navigation.detail??null,endSeconds:+m.time.toFixed(3),
        trueGoalErrorMetres:+m.navigation.replay!.trueGoalErrorMetres.toFixed(4),blockedLeg:record.blockedLeg?record.blockedLeg.index+1:null,
        selfOcclusion:nav.selfOcclusionStats??null});
    }
    return {trace,cases};
  },
};
const options=(mode:Mode,seed:number):Partial<NavigationOptions>=>({...(mode.occlusion?{selfOcclusion:occlusion}:{}),...(mode.imu?{imu:{model:ASSUMED_IMU,seed}}:{})});

/** The committed nominal and B3b occlusion-only outcomes, by case name. */
function committed(set:keyof typeof SETS){
  const b3b=JSON.parse(readFileSync(`docs/evidence/self-occlusion/${set}.json`,'utf8'));
  const pick=(c:Case)=>({phase:c.phase,detail:c.detail??null,endSeconds:c.endSeconds});
  return {nominal:new Map<string,ReturnType<typeof pick>>(b3b.nominal.cases.filter((c:Case)=>c.phase!=='recorded').map((c:Case)=>[c.name,pick(c)])),
    occlusionOnly:new Map<string,ReturnType<typeof pick>>(b3b.withSelfOcclusion.cases.filter((c:Case)=>c.phase!=='recorded').map((c:Case)=>[c.name,pick(c)]))};
}
const phases=(cases:Case[])=>{const out:Record<string,number>={};for(const c of cases)out[c.phase]=(out[c.phase]??0)+1;return out;};

for(const set of Object.keys(SETS) as (keyof typeof SETS)[]){
  const skip=!FULL||(!!process.env.COMBINED_SET&&process.env.COMBINED_SET!==set);
  it.skipIf(skip)(`reruns the ${set} suite with the IMU model and LiDAR self-occlusion together`,async()=>{
    const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
    try {
      const both=await SETS[set](sim,{occlusion:true,imu:true});
      if(set==='missions')expect(await SETS[set](sim,{occlusion:true,imu:true})).toEqual(both);
      const {nominal,occlusionOnly}=committed(set);
      expect(both.cases.map(c=>c.name)).toEqual([...nominal.keys()]);
      const changedNames=both.cases.filter(c=>c.phase!==nominal.get(c.name)!.phase||c.phase!==occlusionOnly.get(c.name)!.phase).map(c=>c.name);
      // Attribution: an IMU-only rerun of every changed case.
      const imuOnly=changedNames.length?await SETS[set](sim,{occlusion:false,imu:true},new Set(changedNames)):{trace:null,cases:[]};
      const changed=changedNames.map(name=>({name,nominal:nominal.get(name),occlusionOnly:occlusionOnly.get(name),
        imuOnly:imuOnly.cases.find(c=>c.name===name),both:both.cases.find(c=>c.name===name)}));
      const record={format:'microduck-combined-realism-rerun',version:1,set,imuModel:ASSUMED_IMU,seeds:COMBINED_REALISM,mountLink:occlusion.mountLink,
        phases:{nominal:phases([...nominal.entries()].map(([name,c])=>({name,...c}))),occlusionOnly:phases([...occlusionOnly.entries()].map(([name,c])=>({name,...c}))),
          both:phases(both.cases)},
        trace:{both:both.trace,imuOnly:imuOnly.trace},cases:both.cases,changed};
      const file=dir+`${set}.json`;
      if(process.env.UPDATE_COMBINED_FIXTURE){mkdirSync(dir,{recursive:true});writeFileSync(file,JSON.stringify(record,null,1)+'\n');}
      expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(file,'utf8')));
    } finally {sim.free();}
  },3600000);
}
