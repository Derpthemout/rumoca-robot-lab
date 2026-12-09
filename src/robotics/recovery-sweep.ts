import {RecoveryEnvironment,type RecoveryOutcome} from './recovery-environment';
import type {GaitInference} from './walking';

/** Fixed push grid for measuring a controller's recovery boundary beyond the contract's seeded range. */
export const PUSH_SWEEP={speeds:Array.from({length:15},(_,i)=>Math.round((.30+.05*i)*100)/100),headings:16} as const;
export const sweepHeading=(k:number)=>2*Math.PI*k/PUSH_SWEEP.headings;

export interface SweepRow {speed:number;recovered:number;falls:number;limitViolationEpisodes:number;failedHeadingsDeg:number[]}
export interface SweepResult {rows:SweepRow[];cleanUpTo:number|null;allHeadingsUpTo:number|null;anyHeadingUpTo:number|null;halfHeadingsUpTo:number|null}

/** Runs every speed × heading push; seeds are irrelevant here because the push is overridden. */
export async function sweepPushes(environment:RecoveryEnvironment,mode:'stance'|'stepping',gait?:GaitInference):Promise<SweepResult>{
  const rows:SweepRow[]=[];
  for(const speed of PUSH_SWEEP.speeds){
    const outcomes:RecoveryOutcome[]=[];
    for(let k=0;k<PUSH_SWEEP.headings;k++){
      const push={speed,headingRad:sweepHeading(k)};
      outcomes.push(mode==='stepping'?await environment.runStepping(0,gait!,push):await environment.run(0,undefined,push));
    }
    rows.push({speed,recovered:outcomes.filter(o=>o.success).length,falls:outcomes.filter(o=>o.fallen).length,
      limitViolationEpisodes:outcomes.filter(o=>o.limitViolationSteps>0).length,
      failedHeadingsDeg:outcomes.flatMap((o,k)=>o.success?[]:[Math.round(sweepHeading(k)*180/Math.PI*10)/10])});
  }
  // Highest speed such that the criterion holds for it and every lower speed in the grid.
  const upTo=(ok:(r:SweepRow)=>boolean)=>{let last:number|null=null;for(const r of rows){if(!ok(r))break;last=r.speed;}return last;};
  return {rows,cleanUpTo:upTo(r=>r.recovered===PUSH_SWEEP.headings&&r.limitViolationEpisodes===0),allHeadingsUpTo:upTo(r=>r.recovered===PUSH_SWEEP.headings),halfHeadingsUpTo:upTo(r=>2*r.recovered>=PUSH_SWEEP.headings),anyHeadingUpTo:upTo(r=>r.recovered>0)};
}
