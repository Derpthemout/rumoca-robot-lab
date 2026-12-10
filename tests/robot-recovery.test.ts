import {createHash} from 'node:crypto';
import {readFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {afterAll,beforeAll,describe,expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {mlpForward,parameterCount,type MlpShape} from '../src/robotics/policy-mlp';
import {ACTION_SIZE,HAND_BACK,REPEATED_PUSH,RETURN_TO_START,STRONG_PUSH,strongPushForSeed,OBSERVATION_SIZE,STEPPING_TRIGGER,RecoveryEnvironment,summarize,type RecoveryOutcome,type ResidualPolicy} from '../src/robotics/recovery-environment';
import {seededRandom} from '../src/robotics/seeded-random';
import {standingPose} from '../src/robotics/standing';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';
import {PUSH_SWEEP,sweepHeading,sweepPushes} from '../src/robotics/recovery-sweep';
import {compareRecovery} from '../src/robotics/recovery-evaluation';
import {writeFileSync} from 'node:fs';

const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
const evidence='docs/evidence/push-recovery/';
// Roadmap F2: the frozen held-out sweeps run under `npm run test:robot:full` (vitest --mode full) or when
// rewriting fixtures; `npm run test:robot` checks a slice of the same evidence through the parallel evaluator.
const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_RECOVERY_FIXTURE;
const onnxBytes=readFileSync(evidence+'policy.onnx');
const policyFile=JSON.parse(readFileSync(evidence+'policy.json','utf8')) as {shape:MlpShape;params:number[];onnxSha256:string};
const report=JSON.parse(readFileSync(evidence+'training-report.json','utf8'));
let sim:CoupledMicroduck,environment:RecoveryEnvironment,session:InferenceSession,gaitSession:InferenceSession;
const heldOut=Array.from({length:report.heldOut.seeds[1]},(_,i)=>report.heldOut.seeds[0]+i);

beforeAll(async()=>{
  const engine=await createMuJoCo();
  sim=CoupledMicroduck.create(engine,profile,xml,meshes);
  const preview=CoupledMicroduck.create(engine,profile,xml,meshes);
  const hold=preview.staticHoldTorques(standingPose(profile));
  preview.free();
  environment=new RecoveryEnvironment(sim,profile,hold.torques);
  env.wasm.numThreads=1;
  session=await InferenceSession.create(new Uint8Array(onnxBytes),{executionProviders:['wasm']});
  gaitSession=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
},60000);
afterAll(async()=>{sim?.free();await session?.release();await gaitSession?.release();});

const runtimePolicy:ResidualPolicy=x=>mlpForward(policyFile.shape,policyFile.params,x);
const onnxPolicy:ResidualPolicy=async x=>(await session.run({observation:new Tensor('float32',x,[1,OBSERVATION_SIZE])})).action.data as Float32Array;
const gait=async(x:Float32Array)=>(await gaitSession.run({[gaitSession.inputNames[0]]:new Tensor('float32',x,[1,61])}))[gaitSession.outputNames[0]].data as Float32Array;
const evaluate=async(policy?:ResidualPolicy)=>{const out:RecoveryOutcome[]=[];for(const seed of heldOut)out.push(await environment.run(seed,policy));return out;};

it('reproduces seeded episodes and treats a zero residual as the baseline',async()=>{
  const seeds=[7,8,9];
  const first=[];for(const s of seeds)first.push(await environment.run(s));
  const again=[];for(const s of seeds)again.push(await environment.run(s));
  expect(again).toEqual(first);
  const zero=[];for(const s of seeds)zero.push(await environment.run(s,()=>[0,0,0]));
  expect(zero).toEqual(first);
  await expect(environment.run(1,()=>[0,0])).rejects.toThrow(/three finite values/);
  await expect(environment.run(-1)).rejects.toThrow(/uint32/);
},60000);

it('exports ONNX that agrees with the training runtime',async()=>{
  expect(createHash('sha256').update(onnxBytes).digest('hex')).toBe(policyFile.onnxSha256);
  expect(policyFile.params).toHaveLength(parameterCount(policyFile.shape));
  expect([policyFile.shape.inputs,policyFile.shape.outputs]).toEqual([OBSERVATION_SIZE,ACTION_SIZE]);
  const random=seededRandom(11);let worst=0;
  for(let k=0;k<200;k++){
    const x=Float32Array.from({length:OBSERVATION_SIZE},()=>(2*random()-1)*1.5);
    const a=await onnxPolicy(x),b=await runtimePolicy(x);
    worst=Math.max(worst,...Array.from(a,(v,i)=>Math.abs(v-b[i])));
  }
  expect(worst).toBeLessThan(1e-5);
},60000);

it.runIf(FULL)('reproduces the frozen held-out evaluation and improves on the baseline without more falls or limit violations',async()=>{
  const baseline=summarize(await evaluate());
  const candidate=summarize(await evaluate(runtimePolicy));
  expect(baseline).toEqual(report.heldOut.baseline);
  expect(candidate).toEqual(report.heldOut.candidate);
  expect(candidate.successRate).toBeGreaterThan(baseline.successRate);
  expect(candidate.falls).toBeLessThanOrEqual(baseline.falls);
  expect(candidate.limitViolationEpisodes).toBeLessThanOrEqual(baseline.limitViolationEpisodes);
  const viaOnnx=summarize(await evaluate(onnxPolicy));
  expect(viaOnnx.successRate).toBeGreaterThan(baseline.successRate);
  expect(viaOnnx.falls).toBeLessThanOrEqual(baseline.falls);
  expect(viaOnnx.limitViolationEpisodes).toBeLessThanOrEqual(baseline.limitViolationEpisodes);
},300000);

it.runIf(FULL)('records the Node outcomes the browser comparison must reproduce, from the served policy file',async()=>{
  expect(readFileSync('public/robots/push-recovery-policy.onnx')).toEqual(onnxBytes);
  const engine=await createMuJoCo();
  const a=CoupledMicroduck.create(engine,profile,xml,meshes),b=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {
    const comparison=await compareRecovery(a,b,profile,onnxPolicy,gait);
    const fixture=evidence+'browser-comparison-node.json';
    if(process.env.UPDATE_RECOVERY_FIXTURE)writeFileSync(fixture,JSON.stringify(comparison,null,1));
    expect(JSON.parse(JSON.stringify(comparison))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
    expect(comparison.candidate.filter(o=>o.success).length).toBeGreaterThan(comparison.baseline.filter(o=>o.success).length);
  } finally {a.free();b.free();}
},120000);

it.runIf(FULL)('steps to recover held-out pushes beyond the residual policy, only after the push is sensed',async()=>{
  const outcomes=[];for(const seed of heldOut)outcomes.push(await environment.runStepping(seed,gait));
  const again=await environment.runStepping(heldOut[0],gait);
  expect(again).toEqual(outcomes[0]);
  for(const o of outcomes)if(o.stepping.switchedAtSeconds!==null)expect(o.stepping.switchedAtSeconds).toBeGreaterThanOrEqual(.4-1e-9);
  const stepping=summarize(outcomes);
  const fixture=evidence+'stepping-report.json';
  const record={format:'push-recovery-stepping',version:1,trigger:STEPPING_TRIGGER,seeds:report.heldOut.seeds,summary:stepping,
    switched:outcomes.filter(o=>o.stepping.switchedAtSeconds!==null).length,touchdowns:outcomes.reduce((n,o)=>n+o.stepping.touchdowns,0),
    hardestRecoveredPushSpeed:Math.max(...outcomes.filter(o=>o.success).map(o=>o.push.speed)),outcomes};
  if(process.env.UPDATE_RECOVERY_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
  const residual=report.heldOut.candidate;
  expect(stepping.successRate).toBeGreaterThan(residual.successRate);
  expect(stepping.falls).toBeLessThanOrEqual(residual.falls);
  expect(stepping.limitViolationEpisodes).toBeLessThanOrEqual(0);
},300000);

it.runIf(FULL)('records the stepping and stance push boundaries on a fixed speed and heading grid',async()=>{
  const stepping=await sweepPushes(environment,'stepping',gait),stance=await sweepPushes(environment,'stance');
  const record={format:'push-recovery-boundary',version:1,grid:PUSH_SWEEP,stepping,stance};
  const fixture=evidence+'push-boundary.json';
  if(process.env.UPDATE_RECOVERY_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
  // Stepping must cover the whole contract range (0.35 m/s) cleanly at every heading; the stance controller covers none of the grid.
  expect(stepping.cleanUpTo).toBeGreaterThanOrEqual(.35);
  expect(stance.anyHeadingUpTo).toBeNull();
  await expect(environment.run(0,undefined,{speed:-.1,headingRad:0})).rejects.toThrow(/non-negative/);
},300000);

it.runIf(FULL)('hands back to the stance controller after stepping and returns to the standing pose',async()=>{
  type HandBackOutcome=Awaited<ReturnType<RecoveryEnvironment['runSteppingHandBack']>>;
  const outcomes:HandBackOutcome[]=[];for(const seed of heldOut)outcomes.push(await environment.runSteppingHandBack(seed,gait));
  expect(await environment.runSteppingHandBack(heldOut[0],gait)).toEqual(outcomes[0]);
  const grid:HandBackOutcome[]=[];
  for(const speed of PUSH_SWEEP.speeds.filter(v=>v<=.45+1e-9))for(let k=0;k<PUSH_SWEEP.headings;k++)
    grid.push(await environment.runSteppingHandBack(0,gait,{speed,headingRad:sweepHeading(k)}));
  const brief=(list:typeof outcomes)=>({summary:summarize(list),stepped:list.filter(o=>o.stepping.switchedAtSeconds!==null).length,
    handedBack:list.filter(o=>o.handBack!.handedBackAtSeconds!==null).length,
    latestHandBackSeconds:Math.max(...list.map(o=>o.handBack!.handedBackAtSeconds??0)),
    maxFinalJointErrorRad:Math.max(...list.map(o=>o.handBack!.finalJointErrorRad)),
    maxDriftMetres:Math.max(...list.map(o=>o.handBack!.driftMetres))});
  const record={format:'push-recovery-hand-back',version:1,handBack:HAND_BACK,heldOut:{seeds:report.heldOut.seeds,...brief(outcomes),outcomes},
    grid:{speeds:PUSH_SWEEP.speeds.filter(v=>v<=.45+1e-9),headings:PUSH_SWEEP.headings,...brief(grid),outcomes:grid}};
  const fixture=evidence+'hand-back-report.json';
  if(process.env.UPDATE_RECOVERY_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
  // Acceptance declared before the held-out run.
  for(const list of [outcomes,grid]){
    expect(list.every(o=>o.success)).toBe(true);
    expect(list.some(o=>o.fallen||o.limitViolationSteps>0)).toBe(false);
    for(const o of list){
      if(o.stepping.switchedAtSeconds!==null)expect(o.handBack!.stanceSeconds).toBeGreaterThanOrEqual(HAND_BACK.minStanceSeconds-1e-9);
      expect(o.handBack!.finalJointErrorRad).toBeLessThanOrEqual(.01);
    }
  }
},600000);

it('walks back to the pre-push position before handing back to stance (roadmap A3)',async()=>{
  // Default run: the first three held-out seeds against the record. Full run: all 100 held-out seeds.
  type Returned=Awaited<ReturnType<RecoveryEnvironment['runReturnToStart']>>;
  const seeds=FULL?heldOut:heldOut.slice(0,3);
  const outcomes:Returned[]=[];for(const seed of seeds)outcomes.push(await environment.runReturnToStart(seed,gait));
  const stepped=outcomes.filter(o=>o.stepping.switchedAtSeconds!==null);
  const record={format:'push-recovery-return-to-start',version:1,returnToStart:RETURN_TO_START,handBack:HAND_BACK,seeds:[heldOut[0],heldOut.length],
    summary:summarize(outcomes),stepped:stepped.length,walkedBack:outcomes.filter(o=>o.returnToStart.returnStartedAtSeconds!==null).length,
    trackingLost:outcomes.filter(o=>o.returnToStart.trackingLostAtSeconds!==null).length,timedOut:outcomes.filter(o=>o.returnToStart.timedOut).length,
    maxDriftMetres:Math.max(...outcomes.map(o=>o.handBack.driftMetres)),maxEstimatedDisplacementMetres:Math.max(...outcomes.map(o=>o.returnToStart.estimatedDisplacementMetres)),
    maxFinalJointErrorRad:Math.max(...outcomes.map(o=>o.handBack.finalJointErrorRad)),latestHandBackSeconds:Math.max(...outcomes.map(o=>o.handBack.handedBackAtSeconds??0)),outcomes};
  const fixture=evidence+'return-to-start-report.json';
  if(process.env.UPDATE_RECOVERY_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  const stored=JSON.parse(readFileSync(fixture,'utf8'));
  if(FULL)expect(JSON.parse(JSON.stringify(record))).toEqual(stored);
  else expect(JSON.parse(JSON.stringify(outcomes))).toEqual(stored.outcomes.slice(0,3));
  // Acceptance declared before the held-out run (roadmap A3): final drift at most 3 cm, no falls, and every
  // episode ends under stance control (a stepped episode hands back with at least minStanceSeconds left).
  for(const o of outcomes){
    expect(o.fallen).toBe(false);
    expect(o.success).toBe(true);
    expect(o.limitViolationSteps).toBe(0);
    expect(o.handBack.driftMetres).toBeLessThanOrEqual(.03);
    expect(o.handBack.finalJointErrorRad).toBeLessThanOrEqual(.01);
    if(o.stepping.switchedAtSeconds!==null)expect(o.handBack.stanceSeconds).toBeGreaterThanOrEqual(HAND_BACK.minStanceSeconds-1e-9);
  }
},600000);

it.runIf(FULL)('recovers from a second push after handing back to stance',async()=>{
  const seeds=Array.from({length:100},(_,i)=>2_000_000+i);
  type Repeated=Awaited<ReturnType<RecoveryEnvironment['runRepeatedPushes']>>;
  const outcomes:Repeated[]=[];for(const seed of seeds)outcomes.push(await environment.runRepeatedPushes(seed,gait));
  expect(await environment.runRepeatedPushes(seeds[0],gait)).toEqual(outcomes[0]);
  const summary=summarize(outcomes);
  const record={format:'push-recovery-repeated',version:1,repeatedPush:REPEATED_PUSH,handBack:HAND_BACK,seeds:[seeds[0],seeds.length],summary,
    secondPushDelivered:outcomes.filter(o=>o.repeated.secondPushAtSeconds!==null).length,
    maxSwitches:Math.max(...outcomes.map(o=>o.repeated.switchesAtSeconds.length)),
    latestSecondPushSeconds:Math.max(...outcomes.map(o=>o.repeated.secondPushAtSeconds??0)),
    maxFinalJointErrorRad:Math.max(...outcomes.map(o=>o.repeated.finalJointErrorRad)),
    maxDriftMetres:Math.max(...outcomes.map(o=>o.repeated.driftMetres)),outcomes};
  const fixture=evidence+'repeated-push-report.json';
  if(process.env.UPDATE_RECOVERY_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
  // Acceptance declared before the frozen run (roadmap A1).
  expect(summary.successRate).toBeGreaterThanOrEqual(.95);
  expect(summary.limitViolationEpisodes).toBe(0);
  for(const o of outcomes.filter(x=>x.success)){
    expect(o.repeated.secondPushAtSeconds).not.toBeNull();
    expect(o.repeated.finalJointErrorRad).toBeLessThanOrEqual(.01);
    // No stepping switch fires during a hand-back ramp.
    for(const h of o.repeated.handBacksAtSeconds)expect(o.repeated.switchesAtSeconds.some(t=>t>h&&t<h+2-1e-9)).toBe(false);
  }
},900000);

describe('gait residual hook and strong-push distribution (roadmap D2)',()=>{
  it('leaves stepping unchanged with a zero gait residual and draws reproducible strong pushes',async()=>{
    for(const seed of [3_000_000,3_000_001]){
      const push=strongPushForSeed(seed);
      expect(strongPushForSeed(seed)).toEqual(push);
      expect(push.speed).toBeGreaterThanOrEqual(STRONG_PUSH.speedMetresPerSecond[0]);
      expect(push.speed).toBeLessThanOrEqual(STRONG_PUSH.speedMetresPerSecond[1]);
      expect(await environment.runStepping(seed,gait,push,()=>[0,0,0])).toEqual(await environment.runStepping(seed,gait,push));
    }
    await expect(environment.runStepping(1,gait,{speed:.6,headingRad:Math.PI},()=>[0])).rejects.toThrow(/three finite values/);
  },120000);

  it('records that the first gait-residual run selected no improvement over plain stepping',()=>{
    const run=JSON.parse(readFileSync(evidence+'stepping-residual-run1-report.json','utf8'));
    expect(run.selectedIteration).toBe(0);
    expect(run.heldOut.strong.withResidual).toEqual(run.heldOut.strong.stepping);
    expect(run.heldOut.contract.withResidual).toEqual(run.heldOut.contract.stepping);
  });
});

describe('model variants (roadmap A4)',()=>{
  it('restores the nominal model exactly and reproduces a recorded variant row',async()=>{
    const record=JSON.parse(readFileSync(evidence+'model-variants-report.json','utf8'));
    const nominal=await environment.runSteppingHandBack(heldOut[0],gait);
    try {
      expect(()=>sim.applyVariant({massScale:2,frictionScale:1,stiffnessScale:1,forceScale:1})).toThrow(/\[0.5, 1.5\]/);
      const row=record.rows[0];
      sim.applyVariant(row.variant);
      const seeds=Array.from({length:record.seeds[1]},(_,i)=>record.seeds[0]+i);
      const stance=[],stepping=[],handBack=[];
      for(const seed of seeds){stance.push(await environment.run(seed));stepping.push(await environment.runStepping(seed,gait));handBack.push(await environment.runSteppingHandBack(seed,gait));}
      expect(JSON.parse(JSON.stringify({stance:summarize(stance),stepping:summarize(stepping),handBack:summarize(handBack)})))
        .toEqual({stance:row.stance,stepping:row.stepping,handBack:row.handBack});
    } finally {sim.applyVariant({massScale:1,frictionScale:1,stiffnessScale:1,forceScale:1});}
    expect(await environment.runSteppingHandBack(heldOut[0],gait)).toEqual(nominal);
  },300000);
});
