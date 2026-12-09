// Bounded evolution-strategies training for the Microduck push-recovery residual policy.
// Run through scripts/train-stance-recovery.mjs, which bundles this file.
import {createHash} from 'node:crypto';
import {mkdirSync,readFileSync,writeFileSync} from 'node:fs';
import {join} from 'node:path';
import createMuJoCo from '@mujoco/mujoco';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {exportMlpOnnx,mlpForward,parameterCount} from '../src/robotics/policy-mlp';
import {ACTION_SIZE,OBSERVATION_SIZE,RECOVERY_CONTRACT,RecoveryEnvironment,summarize,type RecoveryOutcome} from '../src/robotics/recovery-environment';
import {seededRandom} from '../src/robotics/seeded-random';
import {standingPose} from '../src/robotics/standing';

export const TRAINING={
  algorithm:'antithetic evolution strategies, centred-rank fitness, Adam',
  shape:{inputs:OBSERVATION_SIZE,hidden:8,outputs:ACTION_SIZE},
  seed:1,iterations:30,pairs:8,episodesPerCandidate:8,sigma:.1,learningRate:.03,
  trainingSeedBase:10_000,validationSeeds:[500_000,32] as [number,number],heldOutSeeds:[1_000_000,100] as [number,number],
};

function argument(name:string,fallback?:string){
  const i=process.argv.indexOf('--'+name);
  return i>=0?process.argv[i+1]:fallback;
}

const sha=(bytes:Uint8Array|string)=>createHash('sha256').update(bytes).digest('hex');

async function main(){
  const out=argument('out');const evidence=argument('evidence');
  if(!out)throw Error('Pass --out <checkpoint directory>');
  const iterations=Number(argument('iterations',String(TRAINING.iterations)));
  mkdirSync(out,{recursive:true});
  const profileText=readFileSync('public/robots/microduck.json','utf8');
  const profile=validateProfile(JSON.parse(profileText.replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes),preview=CoupledMicroduck.create(engine,profile,xml,meshes);
  const hold=preview.staticHoldTorques(standingPose(profile));
  preview.free();
  const env=new RecoveryEnvironment(sim,profile,hold.torques);
  const shape=TRAINING.shape,n=parameterCount(shape);
  const policy=(params:ArrayLike<number>)=>(x:Float32Array)=>mlpForward(shape,params,x);
  const evaluate=async(params:ArrayLike<number>|null,seeds:number[])=>{
    const outcomes:RecoveryOutcome[]=[];
    for(const seed of seeds)outcomes.push(await env.run(seed,params?policy(params):undefined));
    return outcomes;
  };
  const range=([start,count]:[number,number])=>Array.from({length:count},(_,i)=>start+i);
  const random=seededRandom(TRAINING.seed);
  const gaussian=()=>{const u=Math.max(1e-12,random()),v=random();return Math.sqrt(-2*Math.log(u))*Math.cos(2*Math.PI*v);};
  // Hidden layer starts random; the output layer starts at zero, so the initial policy is exactly the baseline.
  const theta=new Float64Array(n);
  for(let i=0;i<shape.hidden*shape.inputs;i++)theta[i]=.5*gaussian();
  const m=new Float64Array(n),v=new Float64Array(n);
  const validationSeeds=range(TRAINING.validationSeeds);
  const baselineValidation=summarize(await evaluate(null,validationSeeds));
  let best={iteration:0,params:Array.from(theta),validation:summarize(await evaluate(theta,validationSeeds))};
  const log=[];
  const started=Date.now();
  for(let iteration=1;iteration<=iterations;iteration++){
    const seeds=Array.from({length:TRAINING.episodesPerCandidate},(_,k)=>TRAINING.trainingSeedBase+(iteration-1)*TRAINING.episodesPerCandidate+k);
    const noises:Float64Array[]=[],scores:number[]=[];
    for(let p=0;p<TRAINING.pairs;p++){
      const e=Float64Array.from({length:n},gaussian);noises.push(e);
      for(const sign of [1,-1]){
        const candidate=theta.map((t,i)=>t+sign*TRAINING.sigma*e[i]);
        scores.push(summarize(await evaluate(candidate,seeds)).meanReturn);
      }
    }
    const order=scores.map((_,i)=>i).sort((a,b)=>scores[a]-scores[b]);
    const ranks=new Array<number>(scores.length);order.forEach((idx,r)=>{ranks[idx]=r/(scores.length-1)-.5;});
    const gradient=new Float64Array(n);
    noises.forEach((e,p)=>{const w=ranks[2*p]-ranks[2*p+1];for(let i=0;i<n;i++)gradient[i]+=w*e[i]/(TRAINING.pairs*TRAINING.sigma);});
    for(let i=0;i<n;i++){
      m[i]=.9*m[i]+.1*gradient[i];v[i]=.999*v[i]+.001*gradient[i]**2;
      const mh=m[i]/(1-.9**iteration),vh=v[i]/(1-.999**iteration);
      theta[i]+=TRAINING.learningRate*mh/(Math.sqrt(vh)+1e-8);
    }
    const validation=summarize(await evaluate(theta,validationSeeds));
    const better=validation.successRate>best.validation.successRate||
      (validation.successRate===best.validation.successRate&&validation.meanReturn>best.validation.meanReturn);
    if(better)best={iteration,params:Array.from(theta),validation};
    const checkpoint={format:'push-recovery-checkpoint',version:1,iteration,params:Array.from(theta),trainingSeeds:seeds,
      meanCandidateReturn:scores.reduce((a,b)=>a+b,0)/scores.length,validation};
    writeFileSync(join(out,`checkpoint-${String(iteration).padStart(3,'0')}.json`),JSON.stringify(checkpoint));
    log.push({iteration,meanCandidateReturn:checkpoint.meanCandidateReturn,validation});
    console.log(`iteration ${iteration}/${iterations} validation success ${(validation.successRate*100).toFixed(1)}% falls ${validation.falls} return ${validation.meanReturn.toFixed(2)} (${((Date.now()-started)/1000).toFixed(0)} s)`);
  }
  const heldOut=range(TRAINING.heldOutSeeds);
  const baseline=await evaluate(null,heldOut),candidate=await evaluate(best.params,heldOut);
  const onnx=exportMlpOnnx(shape,best.params);
  const report={format:'push-recovery-training-report',version:1,contract:RECOVERY_CONTRACT,training:{...TRAINING,iterations},
    model:{profileSha256:sha(profileText),mjcfSha256:sha(xml),engine:sim.info.engine},
    selectedIteration:best.iteration,baselineValidation,selectedValidation:best.validation,log,
    heldOut:{seeds:TRAINING.heldOutSeeds,baseline:summarize(baseline),candidate:summarize(candidate)},
    onnxSha256:sha(onnx),trainingSeconds:(Date.now()-started)/1000};
  writeFileSync(join(out,'report.json'),JSON.stringify(report,null,2));
  if(evidence){
    mkdirSync(evidence,{recursive:true});
    writeFileSync(join(evidence,'policy.onnx'),onnx);
    writeFileSync(join(evidence,'policy.json'),JSON.stringify({format:'push-recovery-policy',version:1,shape,params:best.params,
      selectedIteration:best.iteration,onnxSha256:report.onnxSha256},null,1));
    const {log:_,...summary}=report;void _;
    writeFileSync(join(evidence,'training-report.json'),JSON.stringify({...summary,log},null,1));
  }
  console.log(JSON.stringify({selectedIteration:best.iteration,heldOut:report.heldOut},null,2));
  sim.free();
}

await main();
