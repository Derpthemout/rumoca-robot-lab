// Bounded evolution-strategies training for a residual on the VelStand gait during stepping recovery.
// Run through `node scripts/train-stance-recovery.mjs --trainer stepping`, which bundles this file.
import {createHash} from 'node:crypto';
import {mkdirSync,readFileSync,writeFileSync} from 'node:fs';
import {join} from 'node:path';
import createMuJoCo from '@mujoco/mujoco';
import {env as ort,InferenceSession,Tensor} from 'onnxruntime-web';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {exportMlpOnnx,mlpForward,parameterCount} from '../src/robotics/policy-mlp';
import {ACTION_SIZE,OBSERVATION_SIZE,RECOVERY_CONTRACT,RecoveryEnvironment,STEPPING_TRIGGER,STRONG_PUSH,strongPushForSeed,summarize,type RecoveryOutcome} from '../src/robotics/recovery-environment';
import {seededRandom} from '../src/robotics/seeded-random';
import {standingPose} from '../src/robotics/standing';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

export const STEPPING_TRAINING={
  algorithm:'antithetic evolution strategies, centred-rank fitness, Adam',
  shape:{inputs:OBSERVATION_SIZE,hidden:8,outputs:ACTION_SIZE},
  seed:2,iterations:30,pairs:8,episodesPerCandidate:8,sigma:.1,learningRate:.03,
  trainingSeedBase:20_000,validationSeeds:[600_000,32] as [number,number],
  strongHeldOutSeeds:[3_000_000,100] as [number,number],contractHeldOutSeeds:[1_000_000,100] as [number,number],
};

function argument(name:string,fallback?:string){const i=process.argv.indexOf('--'+name);return i>=0?process.argv[i+1]:fallback;}
const sha=(bytes:Uint8Array|string)=>createHash('sha256').update(bytes).digest('hex');

async function main(){
  const out=argument('out');const evidence=argument('evidence');
  if(!out)throw Error('Pass --out <checkpoint directory>');
  const iterations=Number(argument('iterations',String(STEPPING_TRAINING.iterations)));
  mkdirSync(out,{recursive:true});
  const profileText=readFileSync('public/robots/microduck.json','utf8');
  const profile=validateProfile(JSON.parse(profileText.replace(/^\uFEFF/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const gaitBytes=readFileSync('public/'+REFERENCE_POLICY_PATH);
  ort.wasm.numThreads=1;
  const session=await InferenceSession.create(new Uint8Array(gaitBytes),{executionProviders:['wasm']});
  const infer=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,61])}))[session.outputNames[0]].data as Float32Array;
  const engine=await createMuJoCo();
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes),preview=CoupledMicroduck.create(engine,profile,xml,meshes);
  const hold=preview.staticHoldTorques(standingPose(profile));
  preview.free();
  const env=new RecoveryEnvironment(sim,profile,hold.torques);
  const shape=STEPPING_TRAINING.shape,n=parameterCount(shape);
  const residual=(params:ArrayLike<number>)=>(x:Float32Array)=>mlpForward(shape,params,x);
  const evaluate=async(params:ArrayLike<number>|null,seeds:number[],strong=true)=>{
    const outcomes:RecoveryOutcome[]=[];
    for(const seed of seeds)outcomes.push(await env.runStepping(seed,infer,strong?strongPushForSeed(seed):undefined,params?residual(params):undefined));
    return outcomes;
  };
  const range=([start,count]:[number,number])=>Array.from({length:count},(_,i)=>start+i);
  const random=seededRandom(STEPPING_TRAINING.seed);
  const gaussian=()=>{const u=Math.max(1e-12,random()),v=random();return Math.sqrt(-2*Math.log(u))*Math.cos(2*Math.PI*v);};
  // The output layer starts at zero, so iteration 0 is exactly plain stepping recovery.
  const theta=new Float64Array(n);
  for(let i=0;i<shape.hidden*shape.inputs;i++)theta[i]=.5*gaussian();
  const m=new Float64Array(n),v=new Float64Array(n);
  const validationSeeds=range(STEPPING_TRAINING.validationSeeds);
  const baselineValidation=summarize(await evaluate(null,validationSeeds));
  let best={iteration:0,params:Array.from(theta),validation:summarize(await evaluate(theta,validationSeeds))};
  const log=[];const started=Date.now();
  for(let iteration=1;iteration<=iterations;iteration++){
    const seeds=Array.from({length:STEPPING_TRAINING.episodesPerCandidate},(_,k)=>STEPPING_TRAINING.trainingSeedBase+(iteration-1)*STEPPING_TRAINING.episodesPerCandidate+k);
    const noises:Float64Array[]=[],scores:number[]=[];
    for(let p=0;p<STEPPING_TRAINING.pairs;p++){
      const e=Float64Array.from({length:n},gaussian);noises.push(e);
      for(const sign of [1,-1])scores.push(summarize(await evaluate(theta.map((t,i)=>t+sign*STEPPING_TRAINING.sigma*e[i]),seeds)).meanReturn);
    }
    const order=scores.map((_,i)=>i).sort((a,b)=>scores[a]-scores[b]);
    const ranks=new Array<number>(scores.length);order.forEach((idx,r)=>{ranks[idx]=r/(scores.length-1)-.5;});
    const gradient=new Float64Array(n);
    noises.forEach((e,p)=>{const w=ranks[2*p]-ranks[2*p+1];for(let i=0;i<n;i++)gradient[i]+=w*e[i]/(STEPPING_TRAINING.pairs*STEPPING_TRAINING.sigma);});
    for(let i=0;i<n;i++){
      m[i]=.9*m[i]+.1*gradient[i];v[i]=.999*v[i]+.001*gradient[i]**2;
      theta[i]+=STEPPING_TRAINING.learningRate*(m[i]/(1-.9**iteration))/(Math.sqrt(v[i]/(1-.999**iteration))+1e-8);
    }
    const validation=summarize(await evaluate(theta,validationSeeds));
    if(validation.successRate>best.validation.successRate||(validation.successRate===best.validation.successRate&&validation.meanReturn>best.validation.meanReturn))
      best={iteration,params:Array.from(theta),validation};
    const checkpoint={format:'stepping-residual-checkpoint',version:1,iteration,params:Array.from(theta),trainingSeeds:seeds,
      meanCandidateReturn:scores.reduce((a,b)=>a+b,0)/scores.length,validation};
    writeFileSync(join(out,`checkpoint-${String(iteration).padStart(3,'0')}.json`),JSON.stringify(checkpoint));
    log.push({iteration,meanCandidateReturn:checkpoint.meanCandidateReturn,validation});
    console.log(`iteration ${iteration}/${iterations} validation success ${(validation.successRate*100).toFixed(1)}% falls ${validation.falls} limit ${validation.limitViolationEpisodes} return ${validation.meanReturn.toFixed(2)} (${((Date.now()-started)/1000).toFixed(0)} s)`);
  }
  const strong=range(STEPPING_TRAINING.strongHeldOutSeeds),contract=range(STEPPING_TRAINING.contractHeldOutSeeds);
  const heldOut={
    strong:{seeds:STEPPING_TRAINING.strongHeldOutSeeds,stepping:summarize(await evaluate(null,strong)),withResidual:summarize(await evaluate(best.params,strong))},
    contract:{seeds:STEPPING_TRAINING.contractHeldOutSeeds,stepping:summarize(await evaluate(null,contract,false)),withResidual:summarize(await evaluate(best.params,contract,false))},
  };
  const onnx=exportMlpOnnx(shape,best.params);
  const report={format:'stepping-residual-training-report',version:1,contract:RECOVERY_CONTRACT,strongPush:STRONG_PUSH,trigger:STEPPING_TRIGGER,
    training:{...STEPPING_TRAINING,iterations},model:{profileSha256:sha(profileText),mjcfSha256:sha(xml),gaitPolicySha256:sha(gaitBytes),engine:sim.info.engine},
    selectedIteration:best.iteration,baselineValidation,selectedValidation:best.validation,log,heldOut,onnxSha256:sha(onnx),trainingSeconds:(Date.now()-started)/1000};
  writeFileSync(join(out,'report.json'),JSON.stringify(report,null,2));
  if(evidence){
    mkdirSync(evidence,{recursive:true});
    writeFileSync(join(evidence,'stepping-residual.onnx'),onnx);
    writeFileSync(join(evidence,'stepping-residual.json'),JSON.stringify({format:'stepping-residual-policy',version:1,shape,params:best.params,
      selectedIteration:best.iteration,onnxSha256:report.onnxSha256},null,1));
    writeFileSync(join(evidence,'stepping-residual-training-report.json'),JSON.stringify(report,null,1));
  }
  console.log(JSON.stringify({selectedIteration:best.iteration,heldOut},null,2));
  sim.free();await session.release();
}

await main();
