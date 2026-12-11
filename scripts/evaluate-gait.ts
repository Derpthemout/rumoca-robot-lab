// Roadmap A2b: evaluate a gait policy trained elsewhere against plain VelStand v8.
// Usage (through scripts/evaluate-gait.mjs): <policy.onnx> [--workers N] [--json file]
// With VelStand v8 itself, every set must reproduce the committed records exactly, or the exit status is 1.
// Other policies are reported against v8 with no pass or fail. A2's frozen PUSH_SWEEP grid and A5's frozen
// side-slope seeds are never run here; see docs/plans/gait-policy-brief.md.
import {createHash} from 'node:crypto';
import {readFileSync,writeFileSync} from 'node:fs';
import {availableParallelism} from 'node:os';
import {basename} from 'node:path';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import {fileURLToPath} from 'node:url';
import createMuJoCo from '@mujoco/mujoco';
import init,* as rumoca from '@cognipilot/rumoca';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {assembleGaitEvaluation,checkGaitInterface,GAIT_OBSERVATION_SIZE,gaitJobs,runGaitJob,SIDE_SLOPE_TERRAIN,type GaitJob} from '../src/robotics/gait-evaluation';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {RecoveryEnvironment} from '../src/robotics/recovery-environment';
import {solveSlopeStance} from '../src/robotics/slope-stance';
import {standingPose} from '../src/robotics/standing';
import {TERRAINS} from '../src/robotics/terrain';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

const REFERENCE='docs/evidence/gait-eval/velstand-v8.json';
const sha256=(bytes:Uint8Array)=>createHash('sha256').update(bytes).digest('hex');

async function loadGait(bytes:Uint8Array){
  env.wasm.numThreads=1;
  const session=await InferenceSession.create(bytes,{executionProviders:['wasm']});
  const infer=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,GAIT_OBSERVATION_SIZE])}))[session.outputNames[0]].data as Float32Array;
  return {session,infer};
}

async function serve(){
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();
  await init({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  const runtime=new RobotRuntime(rumoca,profile);
  const flatSim=CoupledMicroduck.create(engine,profile,xml,meshes);
  const flat=new RecoveryEnvironment(flatSim,profile,flatSim.staticHoldTorques(standingPose(profile)).torques);
  // The side slope uses A5a's level-trunk stance, built as tests/robot-terrain-recovery.test.ts builds it.
  const terrain=TERRAINS[SIDE_SLOPE_TERRAIN];
  const slope=solveSlopeStance(profile,q=>runtime.framesFor(q),terrain);
  const preview=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
  const hold=preview.staticHoldTorques(slope.solution.q,1,'level');preview.free();
  const slopeSim=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
  const sideSlope=new RecoveryEnvironment(slopeSim,profile,hold.torques,{pose:slope.solution.q,attitude:'level'});
  const {session,infer}=await loadGait(new Uint8Array(readFileSync(workerData.policy)));
  parentPort!.on('message',async(m:{index:number;job:GaitJob}|null)=>{
    if(m===null){flatSim.free();slopeSim.free();runtime.free();await session.release();parentPort!.close();return;}
    parentPort!.postMessage({index:m.index,outcome:await runGaitJob(m.job,{profile,flat,sideSlope},infer)});
  });
  parentPort!.postMessage({ready:true});
}

async function runPool(jobs:GaitJob[],workers:number,policy:string){
  const outcomes:unknown[]=new Array(jobs.length);let next=0,done=0;
  await new Promise<void>((resolve,reject)=>{
    for(let k=0;k<Math.min(workers,jobs.length);k++){
      const w=new Worker(fileURLToPath(import.meta.url),{workerData:{policy}});
      const feed=()=>{if(next<jobs.length){const index=next++;w.postMessage({index,job:jobs[index]});}else w.postMessage(null);};
      w.on('message',(m:{ready?:true;index:number;outcome:unknown})=>{
        if(!m.ready){outcomes[m.index]=m.outcome;if(++done===jobs.length)resolve();}
        feed();
      });
      w.on('error',reject);
    }
  });
  return outcomes;
}

const same=(a:unknown,b:unknown)=>JSON.stringify(JSON.parse(JSON.stringify(a)))===JSON.stringify(JSON.parse(JSON.stringify(b)));

async function main(){
  const policyArg=process.argv[2];
  const arg=(name:string)=>{const i=process.argv.indexOf('--'+name);return i>=0?process.argv[i+1]:undefined;};
  if(!policyArg||policyArg.startsWith('--'))throw Error('Usage: npm run eval:gait -- <policy.onnx> [--workers N] [--json file]');
  const workers=Number(arg('workers')??Math.min(4,availableParallelism()));
  if(!Number.isInteger(workers)||workers<1)throw Error('Use --workers N with N >= 1');
  const bytes=new Uint8Array(readFileSync(policyArg));
  const hash=sha256(bytes),referenceHash=sha256(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)));
  const isReference=hash===referenceHash;
  // Interface check before any episode.
  const {session,infer}=await loadGait(bytes);
  const iface=await checkGaitInterface(infer,session.inputNames,session.outputNames);
  await session.release();
  const start=performance.now();
  const jobs=gaitJobs();
  const outcomes=await runPool(jobs,workers,policyArg);
  const results=assembleGaitEvaluation(jobs,outcomes);
  const episodes=(set:GaitJob['set'])=>outcomes.filter((_,i)=>jobs[i].set===set);
  const seconds=(performance.now()-start)/1000;
  const read=(f:string)=>JSON.parse(readFileSync(f,'utf8'));
  const record:Record<string,unknown>={format:'microduck-gait-evaluation',version:1,
    policy:{file:basename(policyArg),sha256:hash,isVelStandV8:isReference},interface:iface,...results,seconds};
  let checks:{set:string;identical:boolean}[]=[];
  if(isReference){
    // v8 must reproduce the committed records exactly.
    const stepping=read('docs/evidence/push-recovery/stepping-report.json'),handBack=read('docs/evidence/push-recovery/hand-back-report.json').heldOut;
    const dev=read('docs/evidence/push-recovery/a2a-backward-command-dev.json').results.find((r:{magnitude:number})=>r.magnitude===0);
    checks=[
      // Every held-out episode, not only the summaries.
      {set:'stepping',identical:same(episodes('stepping'),stepping.outcomes)&&same(results.stepping.summary,stepping.summary)},
      {set:'handBack',identical:same(episodes('handBack'),handBack.outcomes)&&same(results.handBack.summary,handBack.summary)&&results.handBack.handedBack===handBack.handedBack},
      {set:'devGrid',identical:same(results.devGrid,{clean:dev.clean,episodes:dev.episodes,falls:dev.falls,limitViolationEpisodes:dev.limitViolationEpisodes,cleanBoundaryByHeading:dev.cleanBoundaryByHeading})},
    ];
    try {checks.push({set:'sideSlope',identical:same(results.sideSlope,read(REFERENCE).sideSlope)});}
    catch {checks.push({set:'sideSlope (no committed reference yet)',identical:true});}
    record.checks=checks;
  } else {
    // Other policies: report against v8, with no pass or fail.
    const ref=read(REFERENCE);
    record.againstVelStandV8={
      steppingSuccess:[results.stepping.summary.successRate,ref.stepping.summary.successRate],
      handBackSuccess:[results.handBack.summary.successRate,ref.handBack.summary.successRate],
      devGridClean:[results.devGrid.clean,ref.devGrid.clean],
      devGridBoundary191:[results.devGrid.cleanBoundaryByHeading['191.25'],ref.devGrid.cleanBoundaryByHeading['191.25']],
      sideSlopeSuccess:[results.sideSlope.summary.success,ref.sideSlope.summary.success],
      sideSlopeLimitViolationEpisodes:[results.sideSlope.summary.limitViolationEpisodes,ref.sideSlope.summary.limitViolationEpisodes],
      note:'[candidate, VelStand v8]',
    };
  }
  const out=arg('json');if(out)writeFileSync(out,JSON.stringify(record,null,1)+'\n');
  const {sideSlope,...brief}=record as {sideSlope:{summary:unknown}};
  console.log(JSON.stringify({...brief,sideSlope:sideSlope.summary},null,1));
  if(checks.some(c=>!c.identical))process.exitCode=1;
}

if(isMainThread)await main();else await serve();
