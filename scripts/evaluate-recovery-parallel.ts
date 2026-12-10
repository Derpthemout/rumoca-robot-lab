// Roadmap D1: runs the frozen recovery evaluations on worker threads and checks them against the evidence.
// Usage (through scripts/evaluate-recovery-parallel.mjs): --workers N [--sets a,b] [--limit K] [--json file]
// Exit status 1 if any reassembled result differs from the committed single-threaded evidence.
import {readFileSync,writeFileSync} from 'node:fs';
import {availableParallelism} from 'node:os';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import {fileURLToPath} from 'node:url';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {mlpForward,type MlpShape} from '../src/robotics/policy-mlp';
import {RecoveryEnvironment,type RecoveryOutcome} from '../src/robotics/recovery-environment';
import {assembleRecovery,RECOVERY_SETS,recoveryJobs,runRecoveryJob,type RecoveryJob,type RecoverySet} from '../src/robotics/recovery-jobs';
import {standingPose} from '../src/robotics/standing';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

const evidence='docs/evidence/push-recovery/';

async function serve(){
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  // Compiling the meshed model takes about 7 s, so each worker builds one simulator and computes the holding
  // torques on it before any episode; every episode resets the simulator, so it needs no separate preview.
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes);
  const environment=new RecoveryEnvironment(sim,profile,sim.staticHoldTorques(standingPose(profile)).torques);
  const gaitSession=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const gait=async(x:Float32Array)=>(await gaitSession.run({[gaitSession.inputNames[0]]:new Tensor('float32',x,[1,61])}))[gaitSession.outputNames[0]].data as Float32Array;
  const policy=JSON.parse(readFileSync(evidence+'policy.json','utf8')) as {shape:MlpShape;params:number[]};
  const residual=(x:Float32Array)=>mlpForward(policy.shape,policy.params,x);
  parentPort!.on('message',async(m:{index:number;job:RecoveryJob}|null)=>{
    if(m===null){sim.free();await gaitSession.release();parentPort!.close();return;}
    const t=performance.now(),outcome=await runRecoveryJob(environment,m.job,gait,residual);
    parentPort!.postMessage({index:m.index,outcome,busy:(performance.now()-t)/1000});
  });
  parentPort!.postMessage({ready:true});
}

export async function runParallel(jobs:RecoveryJob[],workers:number){
  const outcomes:RecoveryOutcome[]=new Array(jobs.length);let next=0,done=0;const t0=performance.now();
  const stats:{readySeconds:number;jobs:number;busySeconds:number}[]=[];
  await new Promise<void>((resolve,reject)=>{
    const pool=Array.from({length:Math.min(workers,jobs.length)},()=>new Worker(fileURLToPath(import.meta.url)));
    for(const [k,w] of pool.entries()){
      stats[k]={readySeconds:0,jobs:0,busySeconds:0};
      const feed=()=>{if(next<jobs.length){const index=next++;w.postMessage({index,job:jobs[index]});}else w.postMessage(null);};
      w.on('message',(m:{ready?:true;index:number;outcome:RecoveryOutcome;busy?:number})=>{
        if(m.ready)stats[k].readySeconds=(performance.now()-t0)/1000;
        else{outcomes[m.index]=m.outcome;stats[k].jobs++;stats[k].busySeconds+=m.busy!;if(++done===jobs.length)resolve();}
        feed();
      });
      w.on('error',reject);
    }
  });
  return {outcomes,workers:stats};
}

function expected(set:RecoverySet,limit:number):unknown{
  const read=(f:string)=>JSON.parse(readFileSync(evidence+f,'utf8'));
  const cut=(o:{outcomes:unknown[]})=>o.outcomes.slice(0,limit);
  switch(set){
    case 'baseline':case 'candidate':return limit>=100?read('training-report.json').heldOut[set]:undefined;
    case 'stepping':return cut(read('stepping-report.json'));
    case 'handBack':return cut(read('hand-back-report.json').heldOut);
    case 'repeated':return cut(read('repeated-push-report.json'));
    case 'variants':return read('model-variants-report.json').rows.slice(0,limit).map((r:any)=>({stance:r.stance,stepping:r.stepping,handBack:r.handBack}));
  }
}

async function main(){
  const arg=(name:string)=>{const i=process.argv.indexOf('--'+name);return i>=0?process.argv[i+1]:undefined;};
  const workers=Number(arg('workers')??Math.min(4,availableParallelism()));
  const sets=(arg('sets')?.split(',')??RECOVERY_SETS) as RecoverySet[];
  if(!Number.isInteger(workers)||workers<1||sets.some(s=>!RECOVERY_SETS.includes(s)))throw Error('Use --workers N (N >= 1) and --sets from '+RECOVERY_SETS.join(','));
  const limit=Number(arg('limit')??Infinity);
  const jobs=recoveryJobs(sets,limit);
  const start=performance.now();
  const run=await runParallel(jobs,workers);
  const results=assembleRecovery(jobs,run.outcomes);
  const seconds=(performance.now()-start)/1000;
  const checks=sets.map(set=>{
    const want=expected(set,limit),got=results[set] as any;
    if(want===undefined)return {set,compared:'skipped (summary evidence covers all 100 seeds only)'};
    const value=set==='variants'?got:set==='baseline'||set==='candidate'?got.summary:got.outcomes;
    return {set,identical:JSON.stringify(JSON.parse(JSON.stringify(value)))===JSON.stringify(want)};
  });
  const record={format:'recovery-parallel-evaluation',version:1,workers,jobs:jobs.length,seconds,checks,
    perWorker:run.workers.map(w=>({readySeconds:+w.readySeconds.toFixed(2),jobs:w.jobs,busySeconds:+w.busySeconds.toFixed(1)}))};
  console.log(JSON.stringify(record));
  const out=arg('json');if(out)writeFileSync(out,JSON.stringify(record,null,1));
  if(checks.some(c=>'identical' in c&&!c.identical))process.exitCode=1;
}

if(isMainThread)await main();else {void workerData;await serve();}
