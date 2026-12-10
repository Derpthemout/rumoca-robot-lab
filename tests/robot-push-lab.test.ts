import {readFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import init,* as rumoca from '@cognipilot/rumoca';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {PUSH_CONTROLLERS,runPushLab,validatePushRequest,type PushController,type PushLabRequest} from '../src/robotics/push-lab';
import {RecoveryEnvironment} from '../src/robotics/recovery-environment';
import {standingPose} from '../src/robotics/standing';
import {TERRAINS} from '../src/robotics/terrain';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

/** The every-controller sweep runs in the full suite; the fast suite keeps the seeded equality check. */
const FULL=import.meta.env.MODE==='full';
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
let engine:Awaited<ReturnType<typeof createMuJoCo>>;
let runtime:RobotRuntime;
let gaitSession:InferenceSession,residualSession:InferenceSession;
const gait=async(x:Float32Array)=>(await gaitSession.run({[gaitSession.inputNames[0]]:new Tensor('float32',x,[1,61])}))[gaitSession.outputNames[0]].data as Float32Array;
const residual=async(x:Float32Array)=>(await residualSession.run({observation:new Tensor('float32',x,[1,x.length])})).action.data as Float32Array;

beforeAll(async()=>{
  await init({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  runtime=new RobotRuntime(rumoca,profile);
  engine=await createMuJoCo();env.wasm.numThreads=1;
  gaitSession=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  residualSession=await InferenceSession.create(new Uint8Array(readFileSync('public/robots/push-recovery-policy.onnx')),{executionProviders:['wasm']});
},60000);
afterAll(async()=>{runtime?.free();await gaitSession?.release();await residualSession?.release();});

async function lab(request:PushLabRequest){
  const terrain=request.terrain==='flat'?undefined:TERRAINS[request.terrain];
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain),preview=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
  try {return await runPushLab(request,{sim,preview,profile,fk:q=>runtime.framesFor(q),gait:async()=>gait,residual:async()=>residual});}
  finally {sim.free();preview.free();}
}

it('records a seeded episode without changing its outcome',async()=>{
  const result=await lab({controller:'handBack',terrain:'flat',push:{mode:'seed',seed:1_000_003}});
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes),preview=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {
    const direct=await new RecoveryEnvironment(sim,profile,preview.staticHoldTorques(standingPose(profile)).torques).runSteppingHandBack(1_000_003,gait);
    expect(result.outcome).toEqual(direct);
  } finally {sim.free();preview.free();}
  expect(result.samples).toHaveLength(result.outcome.steps+1);
  expect(result.samples.filter(s=>s.pushes.length).map(s=>s.time)).toEqual([.4].map(t=>expect.closeTo(t,9)));
  expect(result.samples[0].frames).toHaveLength(profile.links.length+profile.sites.length);
  expect(result.summary.switchedAtSeconds).not.toBeNull();
},120000);

it.runIf(FULL)('runs every controller on a custom push and the level-trunk stance on a slope',async()=>{
  const outcomes:Record<string,boolean>={};
  for(const controller of Object.keys(PUSH_CONTROLLERS) as PushController[]){
    const result=await lab({controller,terrain:'flat',push:{mode:'custom',speed:.2,headingDeg:90}});
    expect(result.push.headingRad).toBeCloseTo(Math.PI/2,12);
    expect(result.samples.at(-1)!.time).toBeCloseTo(result.summary.durationSeconds,12);
    outcomes[controller]=result.outcome.success;
  }
  console.log('push lab custom 0.2 m/s left',JSON.stringify(outcomes));
  const slope=await lab({controller:'stance',terrain:'slope-up-5',push:{mode:'custom',speed:0,headingDeg:0}});
  expect(slope.stance.attitude).toBe('level');
  expect(slope.outcome.success).toBe(true);
  expect(()=>validatePushRequest({controller:'stance',terrain:'flat',push:{mode:'custom',speed:2,headingDeg:0}})).toThrow(/0.8 m\/s/);
  expect(()=>validatePushRequest({controller:'nope' as PushController,terrain:'flat',push:{mode:'seed',seed:1}})).toThrow(/controller/);
},300000);
