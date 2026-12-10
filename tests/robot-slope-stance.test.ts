// Roadmap A5a: slope-compensated stance. Criteria were declared in docs/plans/robot-lab-roadmap.md before the first run.
import {readFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import init,* as rumoca from '@cognipilot/rumoca';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {COUPLED_STEP,CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {RecoveryEnvironment} from '../src/robotics/recovery-environment';
import {solveSlopeStance} from '../src/robotics/slope-stance';
import {SupportedStanceController} from '../src/robotics/stance-execution';
import {readOrientation,standingPose} from '../src/robotics/standing';
import {FLAT,TERRAINS} from '../src/robotics/terrain';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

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
