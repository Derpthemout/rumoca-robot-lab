// Roadmap A4: frozen model-variant robustness evaluation (about 6 minutes). Run with `npm run test:variants`;
// UPDATE_VARIANT_FIXTURE=1 rewrites the evidence record. `npm run test:robot` checks one variant quickly.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {frozenVariantSet,VARIANT_RANGES} from '../src/robotics/model-variants';
import {RecoveryEnvironment,summarize,type RecoveryOutcome} from '../src/robotics/recovery-environment';
import {standingPose} from '../src/robotics/standing';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

export const VARIANT_SEEDS=Array.from({length:20},(_,i)=>1_000_000+i);
const fixture='docs/evidence/push-recovery/model-variants-report.json';

it('evaluates stance, stepping and hand-back recovery across the frozen model-variant set',async()=>{
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const policy=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(o:Float32Array)=>(await policy.run({[policy.inputNames[0]]:new Tensor('float32',o,[1,61])}))[policy.outputNames[0]].data as Float32Array;
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes),preview=CoupledMicroduck.create(engine,profile,xml,meshes);
  // Controllers keep the nominal model's holding torques and stiffness, as a controller tuned on the nominal model would.
  const environment=new RecoveryEnvironment(sim,profile,preview.staticHoldTorques(standingPose(profile)).torques);
  preview.free();
  const rows=[];const all:{stepping:RecoveryOutcome[];handBack:RecoveryOutcome[]}={stepping:[],handBack:[]};
  for(const variant of frozenVariantSet()){
    sim.applyVariant(variant);
    const stance=[],stepping=[],handBack=[];
    for(const seed of VARIANT_SEEDS){stance.push(await environment.run(seed));stepping.push(await environment.runStepping(seed,infer));handBack.push(await environment.runSteppingHandBack(seed,infer));}
    all.stepping.push(...stepping);all.handBack.push(...handBack);
    rows.push({variant,stance:summarize(stance),stepping:summarize(stepping),handBack:summarize(handBack)});
  }
  sim.free();await policy.release();
  const handBack=summarize(all.handBack),stepping=summarize(all.stepping);
  const acceptance={criterion:'stepping plus hand-back success >= 90% over all variant episodes, no limit-violation episodes',
    handBackSuccessRate:handBack.successRate,limitViolationEpisodes:handBack.limitViolationEpisodes+stepping.limitViolationEpisodes,
    met:handBack.successRate>=.9&&handBack.limitViolationEpisodes+stepping.limitViolationEpisodes===0};
  const record={format:'microduck-model-variants',version:1,ranges:VARIANT_RANGES,seeds:[VARIANT_SEEDS[0],VARIANT_SEEDS.length],
    overall:{stepping,handBack},acceptance,rows};
  if(process.env.UPDATE_VARIANT_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
},3600000);
