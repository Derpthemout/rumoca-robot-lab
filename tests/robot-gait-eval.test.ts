// Roadmap A2b: the external gait evaluation's interface check and its separation from the frozen sets.
// The evaluation itself runs with `npm run eval:gait -- <policy.onnx>` and is reproduced through
// docs/evidence/manifests/gait-eval-velstand-v8.json.
import {readFileSync} from 'node:fs';
import {InferenceSession,Tensor,env} from 'onnxruntime-web';
import {expect,it} from 'vitest';
import {checkGaitInterface,DEV_PUSH_GRID,GAIT_OBSERVATION_SIZE,SIDE_SLOPE_DEV_SEEDS} from '../src/robotics/gait-evaluation';
import {HELD_OUT_SEEDS,REPEATED_SEEDS,VARIANT_SEEDS} from '../src/robotics/recovery-jobs';
import {PUSH_SWEEP,sweepHeading} from '../src/robotics/recovery-sweep';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

it('accepts VelStand v8 and refuses policies with another interface',async()=>{
  env.wasm.numThreads=1;
  const session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  try {
    const infer=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,GAIT_OBSERVATION_SIZE])}))[session.outputNames[0]].data as Float32Array;
    expect(await checkGaitInterface(infer,session.inputNames,session.outputNames)).toEqual({input:'obs',output:'actions',observation:61,action:14});
  } finally {await session.release();}
  const ok=async()=>new Float32Array(14);
  await expect(checkGaitInterface(ok,['a','b'],['c'])).rejects.toThrow(/exactly one input/);
  await expect(checkGaitInterface(async()=>new Float32Array(13),['a'],['c'])).rejects.toThrow(/14 actions/);
  await expect(checkGaitInterface(async()=>new Float32Array(14).fill(Number.NaN),['a'],['c'])).rejects.toThrow(/non-finite/);
  await expect(checkGaitInterface(async()=>{throw Error('dims');},['a'],['c'])).rejects.toThrow(/1x61 float32/);
});

it('keeps the evaluation off the frozen A2 grid and the frozen seed sets',()=>{
  const frozenHeadings=Array.from({length:PUSH_SWEEP.headings},(_,k)=>sweepHeading(k)*180/Math.PI);
  for(const h of DEV_PUSH_GRID.headingsDeg)expect(Math.min(...frozenHeadings.map(f=>Math.abs(((h-f)%360+540)%360-180))),`${h}`).toBeGreaterThan(11);
  const frozen=new Set([...HELD_OUT_SEEDS,...REPEATED_SEEDS,...VARIANT_SEEDS]);
  expect(SIDE_SLOPE_DEV_SEEDS.filter(s=>frozen.has(s))).toEqual([]);
  // The development grid is the one A2a explored, so v8's zero-command row is the reference.
  expect(JSON.parse(readFileSync('docs/evidence/push-recovery/a2a-backward-command-dev.json','utf8')).grid).toEqual(JSON.parse(JSON.stringify(DEV_PUSH_GRID)));
  for(const f of ['scripts/evaluate-gait.ts','src/robotics/gait-evaluation.ts'])
    expect(readFileSync(f,'utf8'),f).not.toMatch(/from '[^']*recovery-sweep'/);
});
