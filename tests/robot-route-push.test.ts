// Roadmap C2: push recovery during replay-route navigation. `npm run test:robot` checks three frozen cases
// against the record; `npm run test:robot:full` runs all fifty. UPDATE_ROUTE_PUSH_FIXTURE=1 rewrites it.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {labBoxes} from '../src/robotics/lab-scene';
import {prepareReplayNavigation,replayLidarTrace} from '../src/robotics/lidar-replay';
import {NavigationTrial,ROUTE_RECOVERY,WAYPOINT_TOLERANCE} from '../src/robotics/navigation';
import {validateProfile} from '../src/robotics/model';
import {ROUTE_PUSH,routePushForSeed} from '../src/robotics/route-push';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {REFERENCE_POLICY_PATH,WalkingTrial} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_ROUTE_PUSH_FIXTURE;
const fixture='docs/evidence/route-push/evaluation.json';
/** Declared before the frozen seeds were run (development used seeds 8,000,000 onward). */
const ACCEPTANCE={minPassRate:.9,unsafeResumes:0,goalToleranceMetres:WAYPOINT_TOLERANCE} as const;

it('pushes Microduck mid-route, recovers with the gait and resumes to the goal on frozen seeds',async()=>{
  expect(()=>routePushForSeed(-1)).toThrow(/uint32/);
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const policy=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(o:Float32Array)=>(await policy.run({[policy.inputNames[0]]:new Tensor('float32',o,[1,61])}))[policy.outputNames[0]].data as Float32Array;
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
  try {
    // The replay route of the detour and obstacle scenarios: a recorded walk, replayed, then a 0.25 m route.
    const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
    const walk=new WalkingTrial(sim,profile,infer,'walk');let s=walk.snapshot(),last=-Infinity;const sensors=[];
    while(true){
      if(s.time-last>=.2-1e-9){sensors.push({...sampleSensor(levelLidarFrame(s.root.position,s.imu.orientation),'lidar',scene),simulationTime:s.time,placement:'level-root',
        mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});last=s.time;}
      if(s.walking.done)break;s=await walk.step();
    }
    const setup=prepareReplayNavigation(replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors,
      samples:sensors.map(x=>({time:x.simulationTime}))}),[.128,-.126],.1);
    expect(()=>new NavigationTrial(sim,profile,infer,{push:{atSeconds:1,speed:.2,headingRad:0}})).toThrow(/push schedule/);
    const seeds=Array.from({length:FULL?ROUTE_PUSH.count:3},(_,i)=>ROUTE_PUSH.seedBase+i);
    const cases=[];
    for(const seed of seeds){
      const push=routePushForSeed(seed);
      const nav=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,push});
      let m=nav.snapshot();while(!m.navigation.done)m=await nav.step();
      const recovery=m.navigation.replay!.recovery!;
      const resumed=recovery.resumedAtSeconds!==null;
      cases.push({seed,push,phase:m.navigation.phase,detail:m.navigation.detail??null,endSeconds:m.time,
        trueGoalErrorMetres:m.navigation.replay!.trueGoalErrorMetres,triggeredAtSeconds:recovery.triggeredAtSeconds,
        resumedAtSeconds:recovery.resumedAtSeconds,resumeFootprintRadiusMetres:recovery.resumeFootprintRadiusMetres??null,
        trackingLostAtSeconds:recovery.trackingLostAtSeconds,relocalization:recovery.relocalization??null,
        sceneContactSubstepsAfterResume:recovery.sceneContactSubstepsAfterResume,fellAfterResume:recovery.fellAfterResume,
        unsafeResume:resumed&&(recovery.fellAfterResume||recovery.sceneContactSubstepsAfterResume>0)});
    }
    const phases:Record<string,number>={};for(const c of cases)phases[c.phase]=(phases[c.phase]??0)+1;
    const summary={cases:cases.length,passed:phases.passed??0,passRate:(phases.passed??0)/cases.length,phases,
      triggered:cases.filter(c=>c.triggeredAtSeconds!==null).length,resumed:cases.filter(c=>c.resumedAtSeconds!==null).length,
      relocalized:cases.filter(c=>c.relocalization?.status==='relocalized').length,unsafeResumes:cases.filter(c=>c.unsafeResume).length,
      maxPassedGoalErrorMetres:Math.max(0,...cases.filter(c=>c.phase==='passed').map(c=>c.trueGoalErrorMetres))};
    const record={format:'microduck-route-push-evaluation',version:1,pushes:ROUTE_PUSH,recovery:ROUTE_RECOVERY,acceptance:ACCEPTANCE,
      route:{initial:setup.initial,points:setup.route.points,footprintRadiusMetres:setup.route.footprintRadiusMetres},summary,cases};
    if(process.env.UPDATE_ROUTE_PUSH_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
    const stored=JSON.parse(readFileSync(fixture,'utf8'));
    if(FULL){
      expect(JSON.parse(JSON.stringify(record))).toEqual(stored);
      expect(summary.passRate).toBeGreaterThanOrEqual(ACCEPTANCE.minPassRate);
    } else expect(JSON.parse(JSON.stringify(cases))).toEqual(stored.cases.slice(0,cases.length));
    expect(summary.unsafeResumes).toBe(ACCEPTANCE.unsafeResumes);
  } finally {sim.free();await policy.release();}
},1800000);
