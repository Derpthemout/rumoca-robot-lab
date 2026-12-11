// Roadmap B3b: the navigation suites rerun with LiDAR self-occlusion (criteria declared in docs/plans/robot-lab-roadmap.md
// before implementation). Full mode only. UPDATE_OCCLUSION_FIXTURE=1 rewrites docs/evidence/self-occlusion/<set>.json;
// OCCLUSION_SET=<set> limits a run to one set.
import {mkdirSync,readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import initRumoca,* as rumoca from '@cognipilot/rumoca';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {bodyOutline,type BodyOutline} from '../src/robotics/body-outline';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {prepareDetourScenarios,runDetourScenarios} from '../src/robotics/detour-scenarios';
import {labBoxes} from '../src/robotics/lab-scene';
import {prepareReplayNavigation,replayLidarTrace} from '../src/robotics/lidar-replay';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {NavigationTrial} from '../src/robotics/navigation';
import {prepareObstacleScenarios,runObstacleScenarios} from '../src/robotics/obstacle-scenarios';
import {ROUTE_PUSH,routePushForSeed} from '../src/robotics/route-push';
import {SelfOcclusion} from '../src/robotics/self-occlusion';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {VirtualLidar,defaultVirtualLidar} from '../src/robotics/virtual-lidar';
import {REFERENCE_POLICY_PATH,ReferenceGait,WalkingTrial} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_OCCLUSION_FIXTURE;
const dir='docs/evidence/self-occlusion/';
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,new Uint8Array(readFileSync('public/robots/microduck-meshes/'+name))]));
const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
/** Declared before the runs in tests/robot-mission.test.ts. */
const MISSIONS=JSON.parse(readFileSync('docs/evidence/missions/evaluation.json','utf8')).missions as {name:string;goals:[number,number][]}[];
let engine:Awaited<ReturnType<typeof createMuJoCo>>,session:InferenceSession,occlusion:SelfOcclusion,outline:BodyOutline;
const infer=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,61])}))[session.outputNames[0]].data as Float32Array;

beforeAll(async()=>{
  if(!FULL)return;
  engine=await createMuJoCo();env.wasm.numThreads=1;
  session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  occlusion=new SelfOcclusion(profile,meshes);
  await initRumoca({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  const runtime=new RobotRuntime(rumoca,profile);outline=bodyOutline(profile,runtime.framesFor(ReferenceGait.pose(profile)),meshes);runtime.free();
},120000);
afterAll(async()=>{await session?.release();});

/** The replay trace: a recorded walk scanned every 0.2 s, optionally with self-occlusion. */
async function recordTrace(sim:CoupledMicroduck,occluded:boolean){
  const walk=new WalkingTrial(sim,profile,infer,'walk');let s=walk.snapshot(),last=-Infinity;const sensors=[];let blocked=0,scans=0;
  while(true){
    if(s.time-last>=.2-1e-9){
      let scan=sampleSensor(levelLidarFrame(s.root.position,s.imu.orientation),'lidar',scene);
      if(occluded){const r=occlusion.apply(scan,s.frames);scan=r.scan;blocked+=r.occludedRays;scans++;}
      sensors.push({...scan,simulationTime:s.time,placement:'level-root',mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});last=s.time;
    }
    if(s.walking.done)break;s=await walk.step();
  }
  const replay=replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors,samples:sensors.map(x=>({time:x.simulationTime}))});
  return {replay,setup:prepareReplayNavigation(replay,[.128,-.126],.1),traceOcclusion:occluded?{scans,occludedRays:blocked}:null};
}

async function finish(nav:NavigationTrial){let m=nav.snapshot();while(!m.navigation.done)m=await nav.step();return m;}
const brief=(m:Awaited<ReturnType<typeof finish>>,nav:NavigationTrial)=>({phase:m.navigation.phase,detail:m.navigation.detail??null,endSeconds:+m.time.toFixed(3),
  trueGoalErrorMetres:m.navigation.replay?+m.navigation.replay.trueGoalErrorMetres.toFixed(4):null,selfOcclusion:nav.selfOcclusionStats??null});

type Case={name:string;phase:string;matches?:boolean;[k:string]:unknown};
const SETS={
  async trial(sim:CoupledMicroduck,on:boolean):Promise<Case[]>{
    const nav=new NavigationTrial(sim,profile,infer,on?{selfOcclusion:occlusion}:{});const m=await finish(nav);
    return [{name:'default-route',...brief(m,nav),localizationErrorMetres:+m.navigation.localizationError.toFixed(4)}];
  },
  async scenarios(sim:CoupledMicroduck,on:boolean):Promise<Case[]>{
    const {replay,traceOcclusion}=await recordTrace(sim,on);const occ=on?occlusion:undefined,out:Case[]=[];
    const pick=(kind:string,r:{scenario:{id:string};actual:string;matches:boolean;detail:string|null;elapsedSeconds:number;selfOcclusion?:unknown})=>
      ({name:`${kind}/${r.scenario.id}`,phase:r.actual,matches:r.matches,detail:r.detail,endSeconds:+r.elapsedSeconds.toFixed(3),selfOcclusion:r.selfOcclusion??null});
    for(const r of (await runDetourScenarios(sim,profile,infer,prepareDetourScenarios(replay),undefined,occ)).results)out.push(pick('detour',r));
    for(const r of (await runDetourScenarios(sim,profile,infer,prepareDetourScenarios(replay),outline,occ)).results)out.push(pick('detour-gated',r));
    for(const r of (await runObstacleScenarios(sim,profile,infer,prepareObstacleScenarios(replay),undefined,occ)).results)out.push(pick('obstacle',r));
    for(const r of (await runObstacleScenarios(sim,profile,infer,prepareObstacleScenarios(replay),outline,occ)).results)out.push(pick('obstacle-gated',r));
    return [{name:'trace',phase:'recorded',traceOcclusion},...out];
  },
  async configured(sim:CoupledMicroduck,on:boolean):Promise<Case[]>{
    const out:Case[]=[];
    for(const rateHz of [10,5] as const){
      const config={...defaultVirtualLidar,heightMetres:.14,rateHz,rays:64 as const,rangeMetres:2.5,noiseHalfWidthMetres:.001,dropoutProbability:.02,latencySeconds:.04};
      const lidar=new VirtualLidar<ReturnType<typeof sampleSensor>>(config);const walk=new WalkingTrial(sim,profile,infer,'walk');
      let s=walk.snapshot();const observations=[],samples=[];let blocked=0,scans=0;
      while(true){
        samples.push({time:s.time});const frame=levelLidarFrame(s.root.position,s.imu.orientation,config.heightMetres),frames=s.frames;
        for(const shot of lidar.advance(s.time,()=>{const scan=sampleSensor(frame,'lidar',scene,config.rangeMetres,config.rays);
          if(!on)return scan;const r=occlusion.apply(scan,frames);blocked+=r.occludedRays;scans++;return r.scan;}))
          observations.push({...shot,simulationTime:shot.captureTimeSeconds,placement:'level-root',mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});
        if(s.walking.done)break;s=await walk.step();
      }
      const setup=prepareReplayNavigation(replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors:observations,samples}),[.128,-.126],.1);
      const nav=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,lidarConfig:setup.lidarConfig,...(on?{selfOcclusion:occlusion}:{})});
      out.push({name:`configured-${rateHz}hz`,...brief(await finish(nav),nav),traceOcclusion:on?{scans,occludedRays:blocked}:null});
    }
    return out;
  },
  async routePush(sim:CoupledMicroduck,on:boolean):Promise<Case[]>{
    if(!on)return JSON.parse(readFileSync('docs/evidence/route-push/evaluation.json','utf8')).cases.map((c:{seed:number;phase:string;detail:string|null;endSeconds:number;trueGoalErrorMetres:number})=>
      ({name:`seed-${c.seed}`,phase:c.phase,detail:c.detail,endSeconds:+c.endSeconds.toFixed(3),trueGoalErrorMetres:+c.trueGoalErrorMetres.toFixed(4),selfOcclusion:null}));
    const {setup,traceOcclusion}=await recordTrace(sim,true);const out:Case[]=[{name:'trace',phase:'recorded',traceOcclusion}];
    for(let i=0;i<ROUTE_PUSH.count;i++){const seed=ROUTE_PUSH.seedBase+i;
      const nav=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,push:routePushForSeed(seed),selfOcclusion:occlusion});
      const m=await finish(nav);out.push({name:`seed-${seed}`,...brief(m,nav),resumedAtSeconds:m.navigation.replay!.recovery!.resumedAtSeconds,
        relocalization:m.navigation.replay!.recovery!.relocalization?.status??null});}
    return out;
  },
  async missions(sim:CoupledMicroduck,on:boolean):Promise<Case[]>{
    if(!on)return JSON.parse(readFileSync('docs/evidence/missions/evaluation.json','utf8')).results.map((r:{name:string;phase:string;detail:string|null;endSeconds:number;blockedLeg:{index:number}|null})=>
      ({name:r.name,phase:r.phase,detail:r.detail,endSeconds:+r.endSeconds.toFixed(3),blockedLeg:r.blockedLeg?r.blockedLeg.index+1:null,selfOcclusion:null}));
    const {setup,traceOcclusion}=await recordTrace(sim,true);const out:Case[]=[{name:'trace',phase:'recorded',traceOcclusion}];
    for(const mission of MISSIONS){
      const nav=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,missionGoals:mission.goals,selfOcclusion:occlusion});
      const m=await finish(nav),record=m.navigation.replay!.mission!;
      out.push({name:mission.name,...brief(m,nav),blockedLeg:record.blockedLeg?record.blockedLeg.index+1:null});
    }
    return out;
  },
};

for(const set of Object.keys(SETS) as (keyof typeof SETS)[]){
  const skip=!FULL||(!!process.env.OCCLUSION_SET&&process.env.OCCLUSION_SET!==set);
  it.skipIf(skip)(`reruns the ${set} navigation suite with LiDAR self-occlusion`,async()=>{
    const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
    try {
      const nominal=await SETS[set](sim,false),occluded=await SETS[set](sim,true);
      // Repeatable: the cheap sets run twice.
      if(set==='trial'||set==='configured')expect(await SETS[set](sim,true)).toEqual(occluded);
      const byName=new Map(nominal.map(c=>[c.name,c]));
      const changed=occluded.filter(c=>{const n=byName.get(c.name);return n&&(n.phase!==c.phase||n.matches!==c.matches);})
        .map(c=>({name:c.name,nominal:byName.get(c.name),withSelfOcclusion:c}));
      const count=(l:Case[])=>{const phases:Record<string,number>={};for(const c of l)if(c.phase!=='recorded')phases[c.phase]=(phases[c.phase]??0)+1;return phases;};
      const record={format:'microduck-self-occlusion-rerun',version:1,set,mountLink:occlusion.mountLink,
        nominal:{phases:count(nominal),cases:nominal},withSelfOcclusion:{phases:count(occluded),cases:occluded},changed};
      const file=dir+`${set}.json`;
      if(process.env.UPDATE_OCCLUSION_FIXTURE){mkdirSync(dir,{recursive:true});writeFileSync(file,JSON.stringify(record,null,1)+'\n');}
      expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(file,'utf8')));
    } finally {sim.free();}
  },3600000);
}
