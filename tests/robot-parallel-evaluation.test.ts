// Roadmap D1: parallel recovery evaluation reproduces the single-threaded evidence exactly.
import {execFileSync} from 'node:child_process';
import {describe,expect,it} from 'vitest';
import {assembleRecovery,recoveryJobs,RECOVERY_SETS} from '../src/robotics/recovery-jobs';
import type {RecoveryOutcome} from '../src/robotics/recovery-environment';

describe('parallel recovery evaluation (roadmap D1)',()=>{
  it('lists every frozen episode once and reassembles outcomes in job order',()=>{
    const jobs=recoveryJobs();
    expect(jobs).toHaveLength(4*100+100+32*20*3);
    expect(new Set(jobs.map(j=>JSON.stringify(j))).size).toBe(jobs.length);
    expect(new Set(jobs.map(j=>j.set))).toEqual(new Set(RECOVERY_SETS));
    const small=recoveryJobs(['stepping'],3);
    const fake=(seed:number,success:boolean):RecoveryOutcome=>({seed,push:{speed:.2,headingRad:0},steps:120,return:-1,success,fallen:!success,limitViolationSteps:0,effort:.01,finalTiltDeg:0});
    const result=assembleRecovery(small,small.map(j=>fake(j.seed,j.seed%2===0))) as {stepping:{summary:{episodes:number;falls:number};outcomes:RecoveryOutcome[]}};
    expect(result.stepping.outcomes.map(o=>o.seed)).toEqual(small.map(j=>j.seed));
    expect(result.stepping.summary).toMatchObject({episodes:3,falls:1});
    expect(()=>assembleRecovery(small,[])).toThrow(/exactly one outcome/);
  });

  it('matches the committed evidence when episodes run on two worker threads',()=>{
    const out=execFileSync(process.execPath,['scripts/evaluate-recovery-parallel.mjs','--workers','2','--sets','repeated,variants,handBack,stepping','--limit','2'],{encoding:'utf8'});
    const record=JSON.parse(out.trim().split('\n').at(-1)!);
    expect(record).toMatchObject({workers:2,jobs:2+2*20*3+2+2});
    expect(record.checks).toEqual([{set:'repeated',identical:true},{set:'variants',identical:true},{set:'handBack',identical:true},{set:'stepping',identical:true}]);
  },300000);
});
