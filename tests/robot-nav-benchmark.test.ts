// Regenerates docs/evidence/nav-approach25-90210.json, the 20-case navigation benchmark at seed 90210 (roadmap D3).
// Full mode only. UPDATE_NAV_BENCHMARK_FIXTURE=1 rewrites the record.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {NavigationBenchmark} from '../src/robotics/navigation-benchmark';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_NAV_BENCHMARK_FIXTURE;
const fixture='docs/evidence/nav-approach25-90210.json';

it.skipIf(!FULL)('reproduces the seed 90210 navigation benchmark record',async()=>{
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const policy=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(o:Float32Array)=>(await policy.run({[policy.inputNames[0]]:new Tensor('float32',o,[1,61])}))[policy.outputNames[0]].data as Float32Array;
  const benchmark=new NavigationBenchmark(CoupledMicroduck.create(engine,profile,xml,meshes,true),profile,infer,90210);
  try {
    let report=benchmark.report();
    while(report.casesCompleted<report.casesRequested)report=await benchmark.next();
    if(process.env.UPDATE_NAV_BENCHMARK_FIXTURE)writeFileSync(fixture,JSON.stringify(report,null,2)+'\n');
    expect(JSON.parse(JSON.stringify(report))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
  } finally {benchmark.free();await policy.release();}
},1800000);
