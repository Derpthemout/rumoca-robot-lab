import type {CoupledMicroduck} from './coupled';
import type {RobotProfile} from './model';
import {RECOVERY_CONTRACT,RecoveryEnvironment,summarize,type RecoveryOutcome,type ResidualPolicy} from './recovery-environment';
import {standingPose} from './standing';

export const RECOVERY_POLICY_PATH='robots/push-recovery-policy.onnx';
/** The first ten frozen held-out seeds, used to compare browser and Node runs. */
export const RECOVERY_COMPARISON_SEEDS=Array.from({length:10},(_,i)=>1_000_000+i);

/** Baseline and trained-policy outcomes on the comparison seeds, using simulators separate from any interactive one. */
export async function compareRecovery(sim:CoupledMicroduck,preview:CoupledMicroduck,profile:RobotProfile,policy:ResidualPolicy){
  const hold=preview.staticHoldTorques(standingPose(profile));
  const environment=new RecoveryEnvironment(sim,profile,hold.torques);
  const baseline:RecoveryOutcome[]=[],candidate:RecoveryOutcome[]=[];
  for(const seed of RECOVERY_COMPARISON_SEEDS)baseline.push(await environment.run(seed));
  for(const seed of RECOVERY_COMPARISON_SEEDS)candidate.push(await environment.run(seed,policy));
  return {format:'push-recovery-comparison',version:1,contract:RECOVERY_CONTRACT.format,policy:RECOVERY_POLICY_PATH,
    seeds:RECOVERY_COMPARISON_SEEDS,baseline,candidate,summary:{baseline:summarize(baseline),candidate:summarize(candidate)}};
}
export type RecoveryComparison=Awaited<ReturnType<typeof compareRecovery>>;
