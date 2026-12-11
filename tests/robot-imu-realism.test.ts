// Roadmap B3a: the held-out recovery suites rerun with the assumed IMU error model (criteria declared in
// docs/plans/robot-lab-roadmap.md before implementation). Full mode only. UPDATE_IMU_FIXTURE=1 rewrites
// docs/evidence/push-recovery/imu-realism-<set>.json; IMU_SET=<set> limits a run to one set.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {ASSUMED_IMU} from '../src/robotics/imu-model';
import {validateProfile} from '../src/robotics/model';
import {mlpForward,type MlpShape} from '../src/robotics/policy-mlp';
import {RecoveryEnvironment,summarize,type RecoveryOutcome} from '../src/robotics/recovery-environment';
import {standingPose} from '../src/robotics/standing';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_IMU_FIXTURE;
const evidence='docs/evidence/push-recovery/';
const SEEDS=Array.from({length:100},(_,i)=>1_000_000+i);
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
const policy=JSON.parse(readFileSync(evidence+'policy.json','utf8')) as {shape:MlpShape;params:number[]};
const residual=(x:Float32Array)=>mlpForward(policy.shape,policy.params,x);
let engine:Awaited<ReturnType<typeof createMuJoCo>>,session:InferenceSession;
const gait=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,61])}))[session.outputNames[0]].data as Float32Array;

beforeAll(async()=>{
  if(!FULL)return;
  engine=await createMuJoCo();env.wasm.numThreads=1;
  session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
},60000);
afterAll(async()=>{await session?.release();});

type Outcome=RecoveryOutcome&{stepping?:{switchedAtSeconds:number|null};handBack?:{handedBackAtSeconds:number|null}|null};
const SETS=['baseline','candidate','stepping','handBack'] as const;
type Set=(typeof SETS)[number];
const committed=(set:Exclude<Set,'baseline'|'candidate'>):Outcome[]=>set==='stepping'
  ?JSON.parse(readFileSync(evidence+'stepping-report.json','utf8')).outcomes
  :JSON.parse(readFileSync(evidence+'hand-back-report.json','utf8')).heldOut.outcomes;

/** Why an episode's outcome changed: the first controller decision that differs, else the settle test. */
function mechanism(nominal:Outcome,noisy:Outcome){
  const a=nominal.stepping?.switchedAtSeconds??null,b=noisy.stepping?.switchedAtSeconds??null;
  if(nominal.stepping&&(a===null)!==(b===null))return b===null?'stepping trigger no longer fired':'stepping trigger fired only with IMU error';
  if(nominal.stepping&&a!==null&&b!==null&&Math.abs(a-b)>1e-9)return `stepping trigger moved from ${a.toFixed(2)} s to ${b.toFixed(2)} s`;
  const h=nominal.handBack?.handedBackAtSeconds??null,k=noisy.handBack?.handedBackAtSeconds??null;
  if(nominal.handBack&&h!==k)return k===null?'never handed back':h===null?'handed back only with IMU error':`hand-back moved from ${h.toFixed(2)} s to ${k.toFixed(2)} s`;
  if(nominal.fallen!==noisy.fallen)return noisy.fallen?'stance balance fell under IMU error':'stance balance held only with IMU error';
  return 'same controller decisions; the final settle test differs';
}

for(const set of SETS){
  const skip=!FULL||(!!process.env.IMU_SET&&process.env.IMU_SET!==set);
  it.skipIf(skip)(`reruns the held-out ${set} suite with the assumed IMU error model`,async()=>{
    const preview=CoupledMicroduck.create(engine,profile,xml,meshes);const hold=preview.staticHoldTorques(standingPose(profile));preview.free();
    const sim=CoupledMicroduck.create(engine,profile,xml,meshes);
    try {
      const environment=new RecoveryEnvironment(sim,profile,hold.torques);
      const episode=(seed:number):Promise<Outcome>=>set==='baseline'?environment.run(seed):set==='candidate'?environment.run(seed,residual)
        :set==='stepping'?environment.runStepping(seed,gait):environment.runSteppingHandBack(seed,gait);
      const nominal:Outcome[]=[];
      if(set==='baseline'||set==='candidate')for(const seed of SEEDS)nominal.push(await episode(seed));
      else nominal.push(...committed(set));
      environment.imuModel=ASSUMED_IMU;
      const noisy:Outcome[]=[];for(const seed of SEEDS)noisy.push(await episode(seed));
      // Repeatable: the first three seeds again.
      for(const i of [0,1,2])expect(await episode(SEEDS[i])).toEqual(noisy[i]);
      const trigger=(l:Outcome[])=>l.filter(o=>o.stepping?.switchedAtSeconds!=null).length;
      const changed=noisy.flatMap((o,i)=>o.success===nominal[i].success&&o.fallen===nominal[i].fallen?[]:[{
        seed:o.seed,push:{speed:+o.push.speed.toFixed(4),headingDeg:+(o.push.headingRad*180/Math.PI).toFixed(1)},
        nominal:{success:nominal[i].success,fallen:nominal[i].fallen,switchedAtSeconds:nominal[i].stepping?.switchedAtSeconds??null,handedBackAtSeconds:nominal[i].handBack?.handedBackAtSeconds??null},
        withImuError:{success:o.success,fallen:o.fallen,switchedAtSeconds:o.stepping?.switchedAtSeconds??null,handedBackAtSeconds:o.handBack?.handedBackAtSeconds??null,finalTiltDeg:+o.finalTiltDeg.toFixed(3)},
        mechanism:mechanism(nominal[i],o)}]);
      const record={format:'microduck-imu-realism',version:1,set,imu:ASSUMED_IMU,seeds:[SEEDS[0],SEEDS.length],
        nominal:{...summarize(nominal),triggered:set==='stepping'||set==='handBack'?trigger(nominal):null},
        withImuError:{...summarize(noisy),triggered:set==='stepping'||set==='handBack'?trigger(noisy):null,
          handedBack:set==='handBack'?noisy.filter(o=>o.handBack?.handedBackAtSeconds!=null).length:null,
          triggerTimesChanged:set==='stepping'||set==='handBack'?noisy.filter((o,i)=>(o.stepping?.switchedAtSeconds??null)!==(nominal[i].stepping?.switchedAtSeconds??null)).length:null},
        changed,outcomes:noisy};
      const file=evidence+`imu-realism-${set}.json`;
      if(process.env.UPDATE_IMU_FIXTURE)writeFileSync(file,JSON.stringify(record,null,1)+'\n');
      expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(file,'utf8')));
    } finally {sim.free();}
  },3600000);
}
