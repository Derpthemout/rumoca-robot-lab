import {COUPLED_STEP,type CoupledMicroduck,type CoupledSnapshot} from './coupled';
import type {RobotProfile} from './model';
import {seededRandom} from './seeded-random';
import {SupportedStanceController} from './stance-execution';
import {readOrientation,standingPose} from './standing';
import {ReferenceGait,type GaitInference} from './walking';

/**
 * Standing push recovery on the coupled Microduck. The baseline is SupportedStanceController holding the
 * standing pose; a policy adds bounded residual joint targets on top of it.
 */
export const RECOVERY_CONTRACT={
  format:'microduck-push-recovery',version:1,
  controlStepSeconds:COUPLED_STEP,
  episodeSeconds:2.4,
  pushAtSeconds:.4,
  pushSpeedMetresPerSecond:[.10,.35] as [number,number],
  observation:['imu_roll_rad','imu_pitch_rad','gyro_x_rad_s','gyro_y_rad_s','gyro_z_rad_s'],
  action:['ankle_pitch_residual','hip_pitch_residual','hip_roll_residual'],
  actionScaleRad:.25,
  actionMapping:'ankle: +left/-right; hip pitch: -left/+right; hip roll: +left/+right (balanceCommand sign conventions)',
  success:'not fallen; final 0.5 s: both feet support, tilt below 5 degrees, root speed below 0.04 m/s',
  fall:'tilt at least 45 degrees or root height below 0.06 m (terminates)',
  limitViolation:'a step where any measured joint exceeds its limit by more than 0.001 rad',
  effort:'mean over steps of the sum of squared actuator torques (N^2 m^2)',
  reward:'per step: -(roll^2 + pitch^2) - 0.05 |gyro|^2 - 0.01 effort; fall: -20 and terminate',
} as const;

export const OBSERVATION_SIZE=RECOVERY_CONTRACT.observation.length;
export const ACTION_SIZE=RECOVERY_CONTRACT.action.length;
const STEPS=Math.round(RECOVERY_CONTRACT.episodeSeconds/COUPLED_STEP);
const PUSH_STEP=Math.round(RECOVERY_CONTRACT.pushAtSeconds/COUPLED_STEP);
const SETTLE_STEPS=Math.round(.5/COUPLED_STEP);

export interface RecoveryOutcome {
  seed:number;push:{speed:number;headingRad:number};
  steps:number;return:number;success:boolean;fallen:boolean;limitViolationSteps:number;effort:number;finalTiltDeg:number;
}

export type Push={speed:number;headingRad:number};
export function pushForSeed(seed:number){
  const random=seededRandom(seed^0x5bd1e995);
  const [lo,hi]=RECOVERY_CONTRACT.pushSpeedMetresPerSecond;
  return {speed:lo+(hi-lo)*random(),headingRad:2*Math.PI*random()};
}

export type ResidualPolicy=(observation:Float32Array)=>Float32Array|number[]|Promise<Float32Array|number[]>;

export class RecoveryEnvironment {
  private readonly stand:number[];
  private readonly joint:(name:string)=>number;
  private readonly controller:SupportedStanceController;

  /** `holdTorques` are the standing pose's static holding torques (CoupledMicroduck.staticHoldTorques on a preview instance). */
  constructor(private readonly sim:CoupledMicroduck,private readonly profile:RobotProfile,holdTorques:number[]){
    this.stand=standingPose(profile);
    this.joint=name=>profile.joints.findIndex(j=>j.name===name);
    this.controller=new SupportedStanceController(profile,{start:this.stand,startTorques:holdTorques,target:this.stand,
      targetTorques:holdTorques,stiffness:sim.actuatorLimits().map(a=>a.stiffness)});
  }

  static observe(state:CoupledSnapshot){
    const {roll,pitch}=readOrientation(state);
    return Float32Array.from([roll,pitch,...state.imu.angularVelocity]);
  }

  /** Stance controller, optionally with a residual policy (contract v1). */
  /** `push` replaces the seeded push (for boundary sweeps outside the contract's range). */
  run(seed:number,policy?:ResidualPolicy,push?:Push):Promise<RecoveryOutcome>{
    const L=(n:string)=>this.joint(n);
    return this.episode(seed,async state=>{
      const command=await this.controller.act(state);
      if(policy){
        const a=await policy(RecoveryEnvironment.observe(state));
        if(a.length!==ACTION_SIZE||!Array.from(a).every(Number.isFinite))throw Error('Policy action must have three finite values');
        const [ankle,hip,roll]=Array.from(a,v=>RECOVERY_CONTRACT.actionScaleRad*Math.max(-1,Math.min(1,v)));
        command[L('left_ankle')]+=ankle;command[L('right_ankle')]-=ankle;
        command[L('left_hip_pitch')]-=hip;command[L('right_hip_pitch')]+=hip;
        command[L('left_hip_roll')]+=roll;command[L('right_hip_roll')]+=roll;
      }
      return command;
    },undefined,undefined,push);
  }

  /**
   * Stepping recovery: the stance controller holds until the IMU reports a disturbance (armed after
   * STEPPING_TRIGGER.armSeconds), then the pinned VelStand gait policy takes over with a zero velocity
   * command for the rest of the episode. Only IMU readings decide the switch; the push itself is not known.
   */
  async runStepping(seed:number,infer:GaitInference,push?:Push):Promise<RecoveryOutcome&{stepping:SteppingRecord}>{
    let gait:ReferenceGait|undefined,switchedAtSeconds:number|null=null;
    const airborne=[0,0];let touchdowns=0;
    const outcome=await this.episode(seed,async state=>{
      if(!gait&&state.time>=STEPPING_TRIGGER.armSeconds-1e-9){
        const {tilt}=readOrientation(state),[wx,wy]=state.imu.angularVelocity;
        if(Math.hypot(wx,wy)>STEPPING_TRIGGER.gyroRadPerSecond||tilt>STEPPING_TRIGGER.tiltRad){
          gait=new ReferenceGait(this.sim,this.profile,infer,undefined,false);switchedAtSeconds=state.time;
        }
      }
      return gait?gait.command(0,0,state):this.controller.act(state);
    },state=>{
      for(const foot of [0,1]){
        const other=1-foot;
        if(!state.support[foot]&&state.support[other])airborne[foot]++;
        else if(state.support[foot]){if(airborne[foot]>=2)touchdowns++;airborne[foot]=0;}
      }
    },()=>{gait=undefined;},push);
    return {...outcome,stepping:{switchedAtSeconds,touchdowns}};
  }

  private async episode(seed:number,commandFor:(state:CoupledSnapshot)=>Promise<number[]>,observe?:(state:CoupledSnapshot)=>void,reset?:()=>void,override?:Push):Promise<RecoveryOutcome>{
    if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Seed must be a uint32');
    if(override&&!(Number.isFinite(override.speed)&&override.speed>=0&&Number.isFinite(override.headingRad)))throw Error('Push must have a finite non-negative speed and finite heading');
    const push=override?{speed:override.speed,headingRad:override.headingRad}:pushForSeed(seed);
    let state=this.sim.resetStanding(this.stand,0);
    this.controller.reset();reset?.();
    let total=0,effort=0,limitViolationSteps=0,fallen=false,settled=0,step=0;
    for(step=1;step<=STEPS;step++){
      const command=await commandFor(state);
      const clamped=command.map((v,i)=>Math.max(this.profile.joints[i].limits[0],Math.min(this.profile.joints[i].limits[1],v)));
      this.sim.setCommand(clamped);
      state=this.sim.step();
      if(step===PUSH_STEP)state=this.sim.pushRoot(push.speed*Math.cos(push.headingRad),push.speed*Math.sin(push.headingRad));
      observe?.(state);
      const {roll,pitch,tilt}=readOrientation(state);
      const torque=state.torque.reduce((s,t)=>s+t*t,0);
      effort+=torque;
      if(state.q.some((q,i)=>q<this.profile.joints[i].limits[0]-1e-3||q>this.profile.joints[i].limits[1]+1e-3))limitViolationSteps++;
      total+=-(roll*roll+pitch*pitch)-.05*state.imu.angularVelocity.reduce((s,w)=>s+w*w,0)-.01*torque;
      if(tilt>=Math.PI/4||state.root.position[2]<.06){fallen=true;total-=20;break;}
      const calm=state.support.every(Boolean)&&tilt<5*Math.PI/180&&Math.hypot(...state.root.linearVelocity)<.04;
      settled=calm?settled+1:0;
    }
    const steps=Math.min(step,STEPS);
    return {seed,push,steps,return:total,fallen,success:!fallen&&settled>=SETTLE_STEPS,limitViolationSteps,
      effort:effort/steps,finalTiltDeg:readOrientation(state).tilt*180/Math.PI};
  }
}

/** IMU disturbance trigger for switching from the stance controller to the stepping policy. */
export const STEPPING_TRIGGER={armSeconds:.3,gyroRadPerSecond:.6,tiltRad:.07} as const;
/** A touchdown is a foot regaining support after at least two control steps airborne while the other foot supported. */
export interface SteppingRecord {switchedAtSeconds:number|null;touchdowns:number}

export interface EvaluationSummary {episodes:number;successRate:number;falls:number;limitViolationEpisodes:number;meanEffort:number;meanReturn:number}
export function summarize(outcomes:RecoveryOutcome[]):EvaluationSummary{
  const n=outcomes.length;
  return {episodes:n,successRate:outcomes.filter(o=>o.success).length/n,falls:outcomes.filter(o=>o.fallen).length,
    limitViolationEpisodes:outcomes.filter(o=>o.limitViolationSteps>0).length,
    meanEffort:outcomes.reduce((s,o)=>s+o.effort,0)/n,meanReturn:outcomes.reduce((s,o)=>s+o.return,0)/n};
}
