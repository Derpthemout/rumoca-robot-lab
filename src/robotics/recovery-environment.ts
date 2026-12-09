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
  private readonly hold:number[];
  private readonly stiffness:number[];

  /** `holdTorques` are the standing pose's static holding torques (CoupledMicroduck.staticHoldTorques on a preview instance). */
  constructor(private readonly sim:CoupledMicroduck,private readonly profile:RobotProfile,holdTorques:number[]){
    this.stand=standingPose(profile);
    this.hold=holdTorques.slice();this.stiffness=sim.actuatorLimits().map(a=>a.stiffness);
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
    const {handBack:_,...outcome}=await this.stepping(seed,infer,push,false);
    return outcome;
  }

  /**
   * Stepping recovery that hands control back: once the robot has been calm for HAND_BACK.calmSeconds
   * under the gait policy, a fresh stance controller ramps from the measured joint pose to the standing pose.
   * Episodes last HAND_BACK.episodeSeconds; a stepped episode succeeds only if it handed back with at least
   * HAND_BACK.minStanceSeconds of stance control left and then settled as in contract v1.
   */
  runSteppingHandBack(seed:number,infer:GaitInference,push?:Push){return this.stepping(seed,infer,push,true);}

  private async stepping(seed:number,infer:GaitInference,push:Push|undefined,handBack:boolean):Promise<RecoveryOutcome&{stepping:SteppingRecord;handBack:HandBackRecord|null}>{
    let gait:ReferenceGait|undefined,back:SupportedStanceController|undefined,switchedAtSeconds:number|null=null,handedBackAtSeconds:number|null=null,calm=0;
    const airborne=[0,0];let touchdowns=0,last:CoupledSnapshot|undefined,start:number[]=[];
    const calmSteps=Math.round(HAND_BACK.calmSeconds/COUPLED_STEP);
    const outcome=await this.episode(seed,async state=>{
      if(back)return back.act({...state,time:state.time-handedBackAtSeconds!});
      if(handBack&&gait){
        const {tilt}=readOrientation(state);
        calm=state.support.every(Boolean)&&tilt<HAND_BACK.tiltRad&&Math.hypot(...state.imu.angularVelocity)<HAND_BACK.gyroRadPerSecond&&
          Math.hypot(...state.root.linearVelocity)<HAND_BACK.speedMetresPerSecond?calm+1:0;
        if(calm>=calmSteps){
          const q=state.q.slice();
          back=new SupportedStanceController(this.profile,{start:q,startTorques:this.hold,target:this.stand,targetTorques:this.hold,stiffness:this.stiffness});
          back.reset();handedBackAtSeconds=state.time;
          return back.act({...state,time:0});
        }
      }
      if(!gait&&state.time>=STEPPING_TRIGGER.armSeconds-1e-9){
        const {tilt}=readOrientation(state),[wx,wy]=state.imu.angularVelocity;
        if(Math.hypot(wx,wy)>STEPPING_TRIGGER.gyroRadPerSecond||tilt>STEPPING_TRIGGER.tiltRad){
          gait=new ReferenceGait(this.sim,this.profile,infer,undefined,false);switchedAtSeconds=state.time;
        }
      }
      return gait?gait.command(0,0,state):this.controller.act(state);
    },state=>{
      if(!start.length)start=state.root.position.slice(0,2);
      last=state;
      for(const foot of [0,1]){
        const other=1-foot;
        if(!state.support[foot]&&state.support[other])airborne[foot]++;
        else if(state.support[foot]){if(airborne[foot]>=2)touchdowns++;airborne[foot]=0;}
      }
    },()=>{gait=undefined;back=undefined;calm=0;},push,handBack?Math.round(HAND_BACK.episodeSeconds/COUPLED_STEP):STEPS);
    if(!handBack)return {...outcome,stepping:{switchedAtSeconds,touchdowns},handBack:null};
    const end=last!,stanceSeconds=handedBackAtSeconds===null?null:end.time-handedBackAtSeconds;
    const handed=switchedAtSeconds===null||(stanceSeconds!==null&&stanceSeconds>=HAND_BACK.minStanceSeconds-1e-9);
    return {...outcome,success:outcome.success&&handed,stepping:{switchedAtSeconds,touchdowns},
      handBack:{handedBackAtSeconds,stanceSeconds,
        finalJointErrorRad:Math.max(...end.q.map((q,i)=>Math.abs(q-this.stand[i]))),
        driftMetres:Math.hypot(end.root.position[0]-start[0],end.root.position[1]-start[1])}};
  }

  private async episode(seed:number,commandFor:(state:CoupledSnapshot)=>Promise<number[]>,observe?:(state:CoupledSnapshot)=>void,reset?:()=>void,override?:Push,episodeSteps=STEPS):Promise<RecoveryOutcome>{
    if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Seed must be a uint32');
    if(override&&!(Number.isFinite(override.speed)&&override.speed>=0&&Number.isFinite(override.headingRad)))throw Error('Push must have a finite non-negative speed and finite heading');
    const push=override?{speed:override.speed,headingRad:override.headingRad}:pushForSeed(seed);
    let state=this.sim.resetStanding(this.stand,0);
    this.controller.reset();reset?.();
    let total=0,effort=0,limitViolationSteps=0,fallen=false,settled=0,step=0;
    for(step=1;step<=episodeSteps;step++){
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
    const steps=Math.min(step,episodeSteps);
    return {seed,push,steps,return:total,fallen,success:!fallen&&settled>=SETTLE_STEPS,limitViolationSteps,
      effort:effort/steps,finalTiltDeg:readOrientation(state).tilt*180/Math.PI};
  }
}

/** IMU disturbance trigger for switching from the stance controller to the stepping policy. */
export const STEPPING_TRIGGER={armSeconds:.3,gyroRadPerSecond:.6,tiltRad:.07} as const;
/** A touchdown is a foot regaining support after at least two control steps airborne while the other foot supported. */
export interface SteppingRecord {switchedAtSeconds:number|null;touchdowns:number}
/** Calm test for handing back from the gait to the stance controller, and the longer hand-back episode. */
export const HAND_BACK={calmSeconds:.3,tiltRad:5*Math.PI/180,gyroRadPerSecond:.3,speedMetresPerSecond:.05,episodeSeconds:6,minStanceSeconds:2} as const;
/** Drift is measured from the root position after the first control step to the final one. */
export interface HandBackRecord {handedBackAtSeconds:number|null;stanceSeconds:number|null;finalJointErrorRad:number;driftMetres:number}

export interface EvaluationSummary {episodes:number;successRate:number;falls:number;limitViolationEpisodes:number;meanEffort:number;meanReturn:number}
export function summarize(outcomes:RecoveryOutcome[]):EvaluationSummary{
  const n=outcomes.length;
  return {episodes:n,successRate:outcomes.filter(o=>o.success).length/n,falls:outcomes.filter(o=>o.fallen).length,
    limitViolationEpisodes:outcomes.filter(o=>o.limitViolationSteps>0).length,
    meanEffort:outcomes.reduce((s,o)=>s+o.effort,0)/n,meanReturn:outcomes.reduce((s,o)=>s+o.return,0)/n};
}
