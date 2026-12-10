import type {ModelVariant} from './coupled';
import {frozenVariantSet} from './model-variants';
import {summarize,type RecoveryEnvironment,type RecoveryOutcome,type ResidualPolicy} from './recovery-environment';
import type {GaitInference} from './walking';

/**
 * Roadmap D1: the frozen recovery evaluations as independent per-episode jobs. Every episode resets the
 * simulator and depends only on its seed and the model variant, so jobs may run in any order on any
 * number of environments; results are put back in job order before summarizing.
 */
export type RecoverySet='baseline'|'candidate'|'stepping'|'handBack'|'repeated'|'variants';
export const RECOVERY_SETS:RecoverySet[]=['repeated','variants','handBack','stepping','candidate','baseline'];
export const HELD_OUT_SEEDS=Array.from({length:100},(_,i)=>1_000_000+i);
export const REPEATED_SEEDS=Array.from({length:100},(_,i)=>2_000_000+i);
export const VARIANT_SEEDS=Array.from({length:20},(_,i)=>1_000_000+i);
const NOMINAL:ModelVariant={massScale:1,frictionScale:1,stiffnessScale:1,forceScale:1};
type VariantMode='stance'|'stepping'|'handBack';

export interface RecoveryJob {set:RecoverySet;seed:number;variant?:number;mode?:VariantMode}

export function recoveryJobs(sets:RecoverySet[]=RECOVERY_SETS,limit=Infinity):RecoveryJob[]{
  const jobs:RecoveryJob[]=[];
  for(const set of sets){
    if(set==='variants'){
      const variants=frozenVariantSet().slice(0,Math.min(32,limit));
      variants.forEach((_,variant)=>{for(const seed of VARIANT_SEEDS)for(const mode of ['stance','stepping','handBack'] as const)jobs.push({set,seed,variant,mode});});
    } else for(const seed of (set==='repeated'?REPEATED_SEEDS:HELD_OUT_SEEDS).slice(0,limit))jobs.push({set,seed});
  }
  return jobs;
}

export async function runRecoveryJob(environment:RecoveryEnvironment,job:RecoveryJob,gait:GaitInference,residual:ResidualPolicy):Promise<RecoveryOutcome>{
  environment.sim.applyVariant(job.variant===undefined?NOMINAL:frozenVariantSet()[job.variant]);
  switch(job.set){
    case 'baseline':return environment.run(job.seed);
    case 'candidate':return environment.run(job.seed,residual);
    case 'stepping':return environment.runStepping(job.seed,gait);
    case 'handBack':return environment.runSteppingHandBack(job.seed,gait);
    case 'repeated':return environment.runRepeatedPushes(job.seed,gait);
    case 'variants':
      return job.mode==='stance'?environment.run(job.seed):job.mode==='stepping'?environment.runStepping(job.seed,gait):environment.runSteppingHandBack(job.seed,gait);
  }
}

/** Groups outcomes (in job order) into per-set outcome lists and the summaries the evidence records hold. */
export function assembleRecovery(jobs:RecoveryJob[],outcomes:RecoveryOutcome[]){
  if(jobs.length!==outcomes.length)throw Error('Every job needs exactly one outcome');
  const lists=new Map<string,RecoveryOutcome[]>();
  jobs.forEach((job,i)=>{const key=job.set==='variants'?`variants/${job.variant}/${job.mode}`:job.set;(lists.get(key)??lists.set(key,[]).get(key)!).push(outcomes[i]);});
  const out:Partial<Record<RecoverySet,unknown>>={};
  for(const set of new Set(jobs.map(j=>j.set))){
    if(set==='variants'){
      const n=new Set(jobs.filter(j=>j.set==='variants').map(j=>j.variant)).size;
      out.variants=Array.from({length:n},(_,v)=>({stance:summarize(lists.get(`variants/${v}/stance`)!),
        stepping:summarize(lists.get(`variants/${v}/stepping`)!),handBack:summarize(lists.get(`variants/${v}/handBack`)!)}));
    } else out[set]={summary:summarize(lists.get(set)!),outcomes:lists.get(set)!};
  }
  return out;
}
