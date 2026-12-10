// Roadmap C3: multi-goal missions on a replay map with replanning between legs.
// `npm run test:robot` runs the two blocked missions against the record; `npm run test:robot:full` adds the
// completing missions. UPDATE_MISSION_FIXTURE=1 rewrites the record.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {labBoxes} from '../src/robotics/lab-scene';
import {prepareReplayNavigation,replayLidarTrace} from '../src/robotics/lidar-replay';
import type {Point2} from '../src/robotics/mapping';
import {NavigationTrial,WAYPOINT_TOLERANCE} from '../src/robotics/navigation';
import {validateProfile} from '../src/robotics/model';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {REFERENCE_POLICY_PATH,WalkingTrial} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_MISSION_FIXTURE;
const fixture='docs/evidence/missions/evaluation.json';
/** Declared before the runs. Each starts with the replay route to (0.128, -0.126). */
const MISSIONS:{name:string;goals:Point2[];expect:'passed'|{blockedLeg:number}}[]=[
  {name:'out-and-back',goals:[[-.15,-.25],[0,0]],expect:'passed'},
  {name:'across-the-room',goals:[[-.3,.2],[.05,.15]],expect:'passed'},
  {name:'goal-inside-block-a',goals:[[.4,0],[0,0]],expect:{blockedLeg:2}},
  {name:'goal-inside-block-b',goals:[[-.15,-.25],[.25,.35]],expect:{blockedLeg:3}},
];

it('runs declared three-goal missions and reports blocked legs explicitly',async()=>{
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const policy=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(o:Float32Array)=>(await policy.run({[policy.inputNames[0]]:new Tensor('float32',o,[1,61])}))[policy.outputNames[0]].data as Float32Array;
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
  try {
    const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
    const walk=new WalkingTrial(sim,profile,infer,'walk');let s=walk.snapshot(),last=-Infinity;const sensors=[];
    while(true){
      if(s.time-last>=.2-1e-9){sensors.push({...sampleSensor(levelLidarFrame(s.root.position,s.imu.orientation),'lidar',scene),simulationTime:s.time,placement:'level-root',
        mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});last=s.time;}
      if(s.walking.done)break;s=await walk.step();
    }
    const setup=prepareReplayNavigation(replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors,
      samples:sensors.map(x=>({time:x.simulationTime}))}),[.128,-.126],.1);
    expect(()=>new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,missionGoals:[[0,0],[0,0],[0,0]]})).toThrow(/one or two further goals/);
    const results=[];
    for(const mission of MISSIONS.filter(m=>FULL||m.expect!=='passed')){
      const nav=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,missionGoals:mission.goals});
      let m=nav.snapshot();while(!m.navigation.done)m=await nav.step();
      const record=m.navigation.replay!.mission!;
      results.push({name:mission.name,goals:record.goals,phase:m.navigation.phase,detail:m.navigation.detail??null,endSeconds:m.time,
        legs:record.legs,blockedLeg:record.blockedLeg??null});
      // Acceptance: the mission completes with every leg inside the goal tolerance, or names the blocked leg.
      if(mission.expect==='passed'){
        expect(m.navigation.phase,m.navigation.detail).toBe('passed');
        expect(record.legs).toHaveLength(3);
        for(const leg of record.legs)expect(leg.trueGoalErrorMetres!).toBeLessThanOrEqual(WAYPOINT_TOLERANCE);
      } else {
        expect(m.navigation.phase).toBe('leg-blocked');
        expect(record.blockedLeg!.index+1).toBe(mission.expect.blockedLeg);
        expect(m.navigation.detail).toMatch(new RegExp(`^Leg ${mission.expect.blockedLeg} to`));
        // Every leg before the blocked one reached its goal.
        expect(record.legs.every(l=>l.passedAtSeconds!==null&&l.trueGoalErrorMetres!<=WAYPOINT_TOLERANCE)).toBe(true);
      }
    }
    const record={format:'microduck-mission-evaluation',version:1,route:{initial:setup.initial,points:setup.route.points},missions:MISSIONS,results};
    if(process.env.UPDATE_MISSION_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
    const stored=JSON.parse(readFileSync(fixture,'utf8'));
    const fresh=JSON.parse(JSON.stringify(record));
    if(FULL)expect(fresh).toEqual(stored);
    else expect(fresh.results).toEqual(stored.results.filter((r:{name:string})=>fresh.results.some((f:{name:string})=>f.name===r.name)));
  } finally {sim.free();await policy.release();}
},1800000);
