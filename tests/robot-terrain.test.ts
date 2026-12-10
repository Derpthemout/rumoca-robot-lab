// Roadmap A5 groundwork: terrain geometry for the coupled Microduck, and a development baseline of the
// existing stance and stepping controllers on each declared terrain (development seeds 7,000,000 onward;
// no acceptance is claimed). `npm run test:robot:full` reruns the baseline; UPDATE_TERRAIN_FIXTURE=1 rewrites it.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {RecoveryEnvironment,type RecoveryOutcome} from '../src/robotics/recovery-environment';
import {readOrientation,standingPose} from '../src/robotics/standing';
import {FLAT,TERRAINS,groundHeight,groundNormal,validateTerrain} from '../src/robotics/terrain';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_TERRAIN_FIXTURE;
const fixture='docs/evidence/terrain/baseline-dev.json';
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));

it('builds each declared terrain and starts the robot flat-footed on it',async()=>{
  expect(()=>validateTerrain({kind:'slope',pitchDeg:12,rollDeg:0})).toThrow(/±10°/);
  expect(()=>validateTerrain({kind:'step',heightMetres:.05,edgeMetres:.06,headingDeg:0,robotOn:'lower'})).toThrow(/3 cm/);
  const up=TERRAINS['slope-up-5'];
  expect(groundHeight(up,.1,0)).toBeCloseTo(.1*Math.tan(5*Math.PI/180),12);
  expect(groundNormal(up)[0]).toBeCloseTo(-Math.sin(5*Math.PI/180),12);
  expect(groundHeight(TERRAINS['step-up-1cm'],.07,0)).toBe(.01);
  expect(groundHeight(TERRAINS['step-down-1cm'],0,0)).toBe(.01);
  const engine=await createMuJoCo();
  const flat=CoupledMicroduck.create(engine,profile,xml,meshes);
  const reference=flat.resetStanding(standingPose(profile),0);flat.free();
  const explicit=CoupledMicroduck.create(engine,profile,xml,meshes,false,FLAT);
  expect(explicit.resetStanding(standingPose(profile),0)).toEqual(reference);explicit.free();
  for(const [name,terrain] of Object.entries(TERRAINS)){
    const sim=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
    try {
      const s=sim.resetStanding(standingPose(profile),0);
      const tilt=readOrientation(s).tilt*180/Math.PI;
      if(terrain.kind==='slope')expect(tilt,name).toBeCloseTo(5,9);
      else {
        expect(tilt,name).toBeCloseTo(0,9);
        expect(s.root.position[2]-reference.root.position[2],name).toBeCloseTo(groundHeight(terrain,0,0),9);
      }
      // Within 0.1 s under the published servo targets both soles touch the terrain (placement, not balance).
      for(let i=0;i<5;i++){sim.setCommand(standingPose(profile));sim.step();}
      expect(sim.snapshot().support,name).toEqual([true,true]);
    } finally {sim.free();}
  }
},120000);

it.runIf(FULL)('records the development baseline of the existing controllers on each terrain',async()=>{
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const preview=CoupledMicroduck.create(engine,profile,xml,meshes);const hold=preview.staticHoldTorques(standingPose(profile));preview.free();
  const session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const gait=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,61])}))[session.outputNames[0]].data as Float32Array;
  const seeds=Array.from({length:20},(_,i)=>7_000_000+i);
  const brief=(l:RecoveryOutcome[])=>({success:l.filter(o=>o.success).length,falls:l.filter(o=>o.fallen).length,
    maxFinalTiltDeg:Math.max(...l.filter(o=>!o.fallen).map(o=>o.finalTiltDeg),0)});
  const terrains=[];
  try {
    for(const [name,terrain] of Object.entries({flat:FLAT,...TERRAINS})){
      const sim=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
      const environment=new RecoveryEnvironment(sim,profile,hold.torques);
      const still={speed:0,headingRad:0};
      const standing=await environment.run(0,undefined,still),standingGait=await environment.runSteppingHandBack(0,gait,still);
      const stance=[],stepping=[],handBack=[];
      for(const seed of seeds){stance.push(await environment.run(seed));stepping.push(await environment.runStepping(seed,gait));handBack.push(await environment.runSteppingHandBack(seed,gait));}
      terrains.push({name,terrain,
        standing:{success:standing.success,fallen:standing.fallen,finalTiltDeg:standing.finalTiltDeg},
        standingWithTrigger:{success:standingGait.success,fallen:standingGait.fallen,switchedAtSeconds:standingGait.stepping.switchedAtSeconds},
        stance:brief(stance),stepping:brief(stepping),handBack:{...brief(handBack),maxDriftMetres:Math.max(...handBack.map(o=>o.handBack!.driftMetres))}});
      sim.free();
    }
  } finally {await session.release();}
  const record={format:'microduck-terrain-baseline',version:1,seeds:[seeds[0],seeds.length],note:'Development seeds; no acceptance claimed.',terrains};
  if(process.env.UPDATE_TERRAIN_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
},1800000);
