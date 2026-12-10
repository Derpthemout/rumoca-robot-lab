// Roadmap A5 groundwork and A5a slope stance (A5a criteria declared in docs/plans/robot-lab-roadmap.md before the first run).
// One engine and mesh map serve every test, so each terrain's model compiles once.
// A5 groundwork: terrain geometry for the coupled Microduck, and a development baseline of the
// existing stance and stepping controllers on each declared terrain (development seeds 7,000,000 onward;
// no acceptance is claimed). `npm run test:robot:full` reruns the baseline; UPDATE_TERRAIN_FIXTURE=1 rewrites it.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import init,* as rumoca from '@cognipilot/rumoca';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {COUPLED_STEP,CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {solveSlopeStance} from '../src/robotics/slope-stance';
import {SupportedStanceController} from '../src/robotics/stance-execution';
import {RecoveryEnvironment,type RecoveryOutcome} from '../src/robotics/recovery-environment';
import {readOrientation,standingPose} from '../src/robotics/standing';
import {FLAT,TERRAINS,groundHeight,groundNormal,validateTerrain} from '../src/robotics/terrain';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_TERRAIN_FIXTURE;
const fixture='docs/evidence/terrain/baseline-dev.json';
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
const SLOPES=['slope-up-5','slope-down-5','slope-side-5'] as const;
const still={speed:0,headingRad:0};
let runtime:RobotRuntime;
let engine:Awaited<ReturnType<typeof createMuJoCo>>;
let session:InferenceSession;
const gait=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,61])}))[session.outputNames[0]].data as Float32Array;

beforeAll(async()=>{
  await init({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  runtime=new RobotRuntime(rumoca,profile);
  engine=await createMuJoCo();
  env.wasm.numThreads=1;
  session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
},60000);
afterAll(async()=>{runtime?.free();await session?.release();});

it('builds each declared terrain and starts the robot flat-footed on it',async()=>{
  expect(()=>validateTerrain({kind:'slope',pitchDeg:12,rollDeg:0})).toThrow(/±10°/);
  expect(()=>validateTerrain({kind:'step',heightMetres:.05,edgeMetres:.06,headingDeg:0,robotOn:'lower'})).toThrow(/3 cm/);
  const up=TERRAINS['slope-up-5'];
  expect(groundHeight(up,.1,0)).toBeCloseTo(.1*Math.tan(5*Math.PI/180),12);
  expect(groundNormal(up)[0]).toBeCloseTo(-Math.sin(5*Math.PI/180),12);
  expect(groundHeight(TERRAINS['step-up-1cm'],.07,0)).toBe(.01);
  expect(groundHeight(TERRAINS['step-down-1cm'],0,0)).toBe(.01);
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
  const preview=CoupledMicroduck.create(engine,profile,xml,meshes);const hold=preview.staticHoldTorques(standingPose(profile));preview.free();
  const seeds=Array.from({length:20},(_,i)=>7_000_000+i);
  const brief=(l:RecoveryOutcome[])=>({success:l.filter(o=>o.success).length,falls:l.filter(o=>o.fallen).length,
    maxFinalTiltDeg:Math.max(...l.filter(o=>!o.fallen).map(o=>o.finalTiltDeg),0)});
  const terrains=[];
  {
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
  }
  const record={format:'microduck-terrain-baseline',version:1,seeds:[seeds[0],seeds.length],note:'Development seeds; no acceptance claimed.',terrains};
  if(process.env.UPDATE_TERRAIN_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
},1800000);

// Roadmap A5a: slope-compensated stance.
const fk=(q:number[])=>runtime.framesFor(q);

function flatMargin(){
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {sim.resetStanding(standingPose(profile),0);return sim.supportEvidence().supportMarginMetres!;} finally {sim.free();}
}

it('keeps the flat standing pose and placement unchanged',()=>{
  const flat=solveSlopeStance(profile,fk,FLAT);
  expect(flat.solution.q).toEqual(standingPose(profile));
  expect(flat.offset).toEqual({lateral:0,down:0});
  const a=CoupledMicroduck.create(engine,profile,xml,meshes),b=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {expect(b.resetStanding(standingPose(profile),0,undefined,'level')).toEqual(a.resetStanding(standingPose(profile),0));}
  finally {a.free();b.free();}
},60000);

for(const name of SLOPES){
  it(`stands on ${name} with a level trunk and feet flat on the slope`,async()=>{
    const terrain=TERRAINS[name];
    const stance=solveSlopeStance(profile,fk,terrain);
    const q=stance.solution.q;
    const preview=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
    let placed,clearances,margin,hold;
    try {
      placed=preview.resetStanding(q,0,undefined,'level');
      clearances=preview.soleClearances();
      margin=preview.supportEvidence().supportMarginMetres;
      hold=preview.staticHoldTorques(q,1,'level');
    } finally {preview.free();}
    const reference=flatMargin();

    const sim=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
    try {
      const environment=new RecoveryEnvironment(sim,profile,hold.torques,{pose:q,attitude:'level'});
      const standing=await environment.run(0,undefined,still);
      const stepping=await environment.runStepping(0,gait,still);
      // 10 s under the stance controller from the level-trunk placement.
      const controller=new SupportedStanceController(profile,{start:q,startTorques:hold.torques,target:q,targetTorques:hold.torques,
        stiffness:sim.actuatorLimits().map(a=>a.stiffness)});
      let state=sim.resetStanding(q,0,undefined,'level');controller.reset();
      let fell=false,peakTilt=0;
      for(let i=0;i<Math.round(10/COUPLED_STEP);i++){
        sim.setCommand(controller.act(state));state=sim.step();
        const tilt=readOrientation(state).tilt;peakTilt=Math.max(peakTilt,tilt);
        if(tilt>=Math.PI/4||state.root.position[2]<.06){fell=true;break;}
      }
      const report={offset:stance.offset,ik:{positionMm:stance.positionErrorMetres*1000,angleDeg:stance.angleErrorRad*180/Math.PI},
        startTiltDeg:readOrientation(placed).tilt*180/Math.PI,soleClearancesMm:clearances.map(v=>v*1000),
        marginMm:margin===null?null:margin*1000,flatMarginMm:reference*1000,
        noPush:{success:standing.success,fallen:standing.fallen,finalTiltDeg:standing.finalTiltDeg},
        trigger:stepping.stepping.switchedAtSeconds,
        hold10s:{fell,finalTiltDeg:readOrientation(state).tilt*180/Math.PI,peakTiltDeg:peakTilt*180/Math.PI,
          drift:Math.hypot(state.root.position[0]-placed.root.position[0],state.root.position[1]-placed.root.position[1])}};
      console.log(name,JSON.stringify(report));
      expect(stance.solution.converged).toBe(true);
      expect(report.startTiltDeg).toBeLessThan(1e-9);
      expect(Math.max(...clearances)).toBeLessThanOrEqual(.003);
      expect(margin).not.toBeNull();
      expect(Math.abs(margin!-reference)).toBeLessThanOrEqual(.002);
      expect(standing.success).toBe(true);
      expect(stepping.stepping.switchedAtSeconds).toBeNull();
      expect(fell).toBe(false);
      expect(report.hold10s.finalTiltDeg).toBeLessThan(5);
    } finally {sim.free();}
  },180000);
}

// Roadmap A5: frozen side-slope seed 1,000,001 (stepped, then handed back under the surface-normal calm test) reproduces its record (tests/robot-terrain-recovery.test.ts runs all 100 in full mode).
it('reproduces a stepped frozen A5 side-slope hand-back episode',async()=>{
  const terrain=TERRAINS['slope-side-5'],record=JSON.parse(readFileSync('docs/evidence/terrain/a5-slope-side-5.json','utf8'));
  const q=solveSlopeStance(profile,fk,terrain).solution.q;
  const preview=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
  const hold=preview.staticHoldTorques(q,1,'level');preview.free();
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
  try {
    const h=await new RecoveryEnvironment(sim,profile,hold.torques,{pose:q,attitude:'level'}).runSteppingHandBack(1_000_001,gait);
    const want=record.handBack[1];
    expect(want.seed).toBe(1_000_001);expect(want.handedBackAtSeconds).not.toBeNull();
    expect({success:h.success,fallen:h.fallen,limitViolationSteps:h.limitViolationSteps,switchedAtSeconds:h.stepping.switchedAtSeconds,
      handedBackAtSeconds:h.handBack!.handedBackAtSeconds,driftMetres:+h.handBack!.driftMetres.toFixed(6)})
      .toEqual({success:want.success,fallen:want.fallen,limitViolationSteps:want.limitViolationSteps,switchedAtSeconds:want.switchedAtSeconds,
        handedBackAtSeconds:want.handedBackAtSeconds,driftMetres:want.driftMetres});
  } finally {sim.free();}
},120000);
