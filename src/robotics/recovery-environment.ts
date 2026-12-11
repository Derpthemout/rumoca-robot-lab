import {COUPLED_STEP,type CoupledMicroduck,type CoupledSnapshot} from './coupled';
import type {RobotProfile} from './model';
import {seededRandom} from './seeded-random';
import {groundNormal} from './terrain';
import type {ImuErrorModel} from './imu-model';
import {STANCE_RAMP_SECONDS,SupportedStanceController} from './stance-execution';
import {readOrientation,standingPose} from './standing';
import {ReferenceGait,type GaitInference} from './walking';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {labBoxes} from './lab-scene';
import {MappingSession} from './localization';
import {OccupancyMap,type Point2} from './mapping';
import {followWaypoint} from './navigation';
import {levelLidarFrame,sampleSensor} from './sensors';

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
/** Training and validation distribution for the gait residual: pushes beyond the contract range, any heading. */
export const STRONG_PUSH={format:'microduck-strong-push',version:1,speedMetresPerSecond:[.40,.80] as const};
export function strongPushForSeed(seed:number):Push{
  const random=seededRandom(seed^0x2c1b3c6d);
  const [lo,hi]=STRONG_PUSH.speedMetresPerSecond;
  return {speed:lo+(hi-lo)*random(),headingRad:2*Math.PI*random()};
}
export function pushForSeed(seed:number){
  const random=seededRandom(seed^0x5bd1e995);
  const [lo,hi]=RECOVERY_CONTRACT.pushSpeedMetresPerSecond;
  return {speed:lo+(hi-lo)*random(),headingRad:2*Math.PI*random()};
}

/**
 * Roadmap A5 edge-directed push: the contract speed for the seed, with the heading uniform within ±45° of
 * `edgeHeadingRad` (the direction from the start toward a step edge).
 */
export function edgePushForSeed(seed:number,edgeHeadingRad:number):Push{
  const {speed,headingRad}=pushForSeed(seed);
  return {speed,headingRad:edgeHeadingRad+(headingRad/(2*Math.PI)-.5)*Math.PI/2};
}

export type ResidualPolicy=(observation:Float32Array)=>Float32Array|number[]|Promise<Float32Array|number[]>;

export class RecoveryEnvironment {
  private readonly stand:number[];
  private readonly joint:(name:string)=>number;
  private readonly controller:SupportedStanceController;
  private readonly hold:number[];
  private readonly stiffness:number[];

  private readonly attitude:'surface'|'level';
  /** Roadmap B3a: an IMU error model applied to what the controllers read, seeded per episode. Off when undefined. */
  imuModel?:ImuErrorModel;
  /** Velocity command for the gait while stepping; zero when unset (roadmap A2/A2a). Reads only controller-visible state. */
  steppingCommand?:(state:CoupledSnapshot,atSwitch:CoupledSnapshot)=>{forward:number;yaw:number};
  /** Optional observer for playback: called with the reset state, then after every control step with any push applied in it. */
  recorder?:(state:CoupledSnapshot,pushes:Push[])=>void;
  /** `holdTorques` are the standing pose's static holding torques (CoupledMicroduck.staticHoldTorques on a preview instance).
   * `stance` replaces the standing pose, e.g. a roadmap A5a slope stance placed with a level trunk; the torques must be its own. */
  constructor(readonly sim:CoupledMicroduck,private readonly profile:RobotProfile,holdTorques:number[],stance?:{pose:number[];attitude:'surface'|'level'}){
    this.stand=stance?.pose.slice()??standingPose(profile);
    this.attitude=stance?.attitude??'surface';
    this.hold=holdTorques.slice();this.stiffness=sim.actuatorLimits().map(a=>a.stiffness);
    this.joint=name=>profile.joints.findIndex(j=>j.name===name);
    this.controller=new SupportedStanceController(profile,{start:this.stand,startTorques:holdTorques,target:this.stand,
      targetTorques:holdTorques,stiffness:sim.actuatorLimits().map(a=>a.stiffness)});
  }

  /**
   * Trunk tilt from the normal of the ground the gait stands on (roadmap A5). The gait is not slope-aware and
   * stands with its trunk square to the surface, so the hand-back calm test measures tilt from that normal.
   * On flat ground this is the tilt from vertical, unchanged.
   */
  private gaitTilt(state:CoupledSnapshot){
    if(this.sim.terrain.kind!=='slope')return readOrientation(state).tilt;
    const [w,x,y,z]=state.imu.orientation,n=groundNormal(this.sim.terrain);
    const up=[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)];
    return Math.acos(Math.max(-1,Math.min(1,up[0]*n[0]+up[1]*n[1]+up[2]*n[2])));
  }

  static observe(state:CoupledSnapshot){
    const {roll,pitch}=readOrientation(state);
    return Float32Array.from([roll,pitch,...state.imu.angularVelocity]);
  }

  /** Stance controller, optionally with a residual policy (contract v1). */
  /** `push` replaces the seeded push (for boundary sweeps outside the contract's range). */
  run(seed:number,policy?:ResidualPolicy,push?:Push):Promise<RecoveryOutcome>{
    return this.episode(seed,async state=>{
      const command=await this.controller.act(state);
      return policy?this.addResidual(command,state,policy):command;
    },undefined,undefined,push);
  }

  /** Adds the contract's mirrored ankle-pitch, hip-pitch and hip-roll residual to a joint command. */
  private async addResidual(command:number[],state:CoupledSnapshot,policy:ResidualPolicy){
    const L=(n:string)=>this.joint(n);
    const a=await policy(RecoveryEnvironment.observe(state));
    if(a.length!==ACTION_SIZE||!Array.from(a).every(Number.isFinite))throw Error('Policy action must have three finite values');
    const [ankle,hip,roll]=Array.from(a,v=>RECOVERY_CONTRACT.actionScaleRad*Math.max(-1,Math.min(1,v)));
    command[L('left_ankle')]+=ankle;command[L('right_ankle')]-=ankle;
    command[L('left_hip_pitch')]-=hip;command[L('right_hip_pitch')]+=hip;
    command[L('left_hip_roll')]+=roll;command[L('right_hip_roll')]+=roll;
    return command;
  }

  /**
   * Stepping recovery: the stance controller holds until the IMU reports a disturbance (armed after
   * STEPPING_TRIGGER.armSeconds), then the pinned VelStand gait policy takes over with a zero velocity
   * command for the rest of the episode. Only IMU readings decide the switch; the push itself is not known.
   */
  /** `gaitResidual`, if given, adds a residual (same contract as the stance residual) to the gait's commands while stepping. */
  async runStepping(seed:number,infer:GaitInference,push?:Push,gaitResidual?:ResidualPolicy):Promise<RecoveryOutcome&{stepping:SteppingRecord}>{
    const {handBack:_,...outcome}=await this.stepping(seed,infer,push,false,gaitResidual);
    return outcome;
  }

  /**
   * Stepping recovery that hands control back: once the robot has been calm for HAND_BACK.calmSeconds
   * under the gait policy, a fresh stance controller ramps from the measured joint pose to the standing pose.
   * Episodes last HAND_BACK.episodeSeconds; a stepped episode succeeds only if it handed back with at least
   * HAND_BACK.minStanceSeconds of stance control left and then settled as in contract v1.
   */
  runSteppingHandBack(seed:number,infer:GaitInference,push?:Push){return this.stepping(seed,infer,push,true);}

  private async stepping(seed:number,infer:GaitInference,push:Push|undefined,handBack:boolean,gaitResidual?:ResidualPolicy):Promise<RecoveryOutcome&{stepping:SteppingRecord;handBack:HandBackRecord|null}>{
    let gait:ReferenceGait|undefined,back:SupportedStanceController|undefined,switchedAtSeconds:number|null=null,handedBackAtSeconds:number|null=null,calm=0;
    let atSwitch:CoupledSnapshot|undefined;
    const airborne=[0,0];let touchdowns=0,last:CoupledSnapshot|undefined,start:number[]=[];
    const calmSteps=Math.round(HAND_BACK.calmSeconds/COUPLED_STEP);
    const outcome=await this.episode(seed,async state=>{
      if(back)return back.act({...state,time:state.time-handedBackAtSeconds!});
      if(handBack&&gait){
        calm=state.support.every(Boolean)&&this.gaitTilt(state)<HAND_BACK.tiltRad&&Math.hypot(...state.imu.angularVelocity)<HAND_BACK.gyroRadPerSecond&&
          Math.hypot(...state.root.linearVelocity)<HAND_BACK.speedMetresPerSecond?calm+1:0;
        if(calm>=calmSteps){
          const q=state.q.slice();
          back=new SupportedStanceController(this.profile,{start:q,startTorques:this.hold,target:this.stand,targetTorques:this.hold,stiffness:this.stiffness,...HAND_BACK_BALANCE});
          back.reset();handedBackAtSeconds=state.time;
          return back.act({...state,time:0});
        }
      }
      if(!gait&&state.time>=STEPPING_TRIGGER.armSeconds-1e-9){
        const {tilt}=readOrientation(state),[wx,wy]=state.imu.angularVelocity;
        if(Math.hypot(wx,wy)>STEPPING_TRIGGER.gyroRadPerSecond||tilt>STEPPING_TRIGGER.tiltRad){
          gait=new ReferenceGait(this.sim,this.profile,infer,undefined,false);switchedAtSeconds=state.time;atSwitch=state;
        }
      }
      if(!gait)return this.controller.act(state);
      const steer=this.steppingCommand?.(state,atSwitch!)??{forward:0,yaw:0};
      const command=await gait.command(steer.forward,steer.yaw,state);
      return gaitResidual?this.addResidual(command,state,gaitResidual):command;
    },state=>{
      if(!start.length)start=state.root.position.slice(0,2);
      last=state;
      for(const foot of [0,1]){
        const other=1-foot;
        if(!state.support[foot]&&state.support[other])airborne[foot]++;
        else if(state.support[foot]){if(airborne[foot]>=2)touchdowns++;airborne[foot]=0;}
      }
    },()=>{gait=undefined;back=undefined;calm=0;atSwitch=undefined;},push,handBack?Math.round(HAND_BACK.episodeSeconds/COUPLED_STEP):STEPS);
    if(!handBack)return {...outcome,stepping:{switchedAtSeconds,touchdowns},handBack:null};
    const end=last!,stanceSeconds=handedBackAtSeconds===null?null:end.time-handedBackAtSeconds;
    const handed=switchedAtSeconds===null||(stanceSeconds!==null&&stanceSeconds>=HAND_BACK.minStanceSeconds-1e-9);
    return {...outcome,success:outcome.success&&handed,stepping:{switchedAtSeconds,touchdowns},
      handBack:{handedBackAtSeconds,stanceSeconds,
        finalJointErrorRad:Math.max(...end.q.map((q,i)=>Math.abs(q-this.stand[i]))),
        driftMetres:Math.hypot(end.root.position[0]-start[0],end.root.position[1]-start[1])}};
  }

  /**
   * Two seeded pushes. The first lands at the contract's push time. The second lands once the robot has
   * been under completed stance control (no hand-back ramp in progress) and calm for REPEATED_PUSH.calmBeforeSecondSeconds.
   * The stance controller may switch to stepping and back any number of times. Success needs both pushes
   * delivered, no fall, and, if the robot stepped after the last push, a hand-back with at least
   * HAND_BACK.minStanceSeconds of stance control left before the contract's settle test.
   */
  /**
   * Roadmap A3: stepping recovery, then a walk back to the estimated pre-push position with the route follower,
   * then hand-back to stance. Position comes from range-only LiDAR odometry in the lab scene (10 Hz, anchored
   * to the first scan's true pose, as replay maps are). If tracking is lost or the return times out, the
   * robot hands back where it is and the record says why.
   */
  async runReturnToStart(seed:number,infer:GaitInference,push?:Push):Promise<RecoveryOutcome&{stepping:SteppingRecord;handBack:HandBackRecord;returnToStart:ReturnRecord}>{
    const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
    const mapping=new MappingSession(new OccupancyMap());
    let mode='stance' as 'stance'|'recover'|'return'|'arrive'|'back',gait:ReferenceGait|undefined,back:SupportedStanceController|undefined;
    let switchedAtSeconds:number|null=null,handedBackAtSeconds:number|null=null,returnStartedAt:number|null=null,arrivedAt:number|null=null;
    let calm=0,tick=0,attempts=0,turning=false,target:Point2|undefined,estimate:{x:number;y:number;yaw:number}|undefined,trackingLostAt:number|null=null,timedOut=false,handBackDistance:number|null=null;
    const airborne=[0,0];let touchdowns=0,last:CoupledSnapshot|undefined,start:number[]=[],maxDistance=0;
    const calmSteps=Math.round(HAND_BACK.calmSeconds/COUPLED_STEP);
    const isCalm=(state:CoupledSnapshot)=>state.support.every(Boolean)&&readOrientation(state).tilt<HAND_BACK.tiltRad&&
      Math.hypot(...state.imu.angularVelocity)<HAND_BACK.gyroRadPerSecond&&Math.hypot(...state.root.linearVelocity)<HAND_BACK.speedMetresPerSecond;
    const handBack=(state:CoupledSnapshot)=>{
      mode='back';handedBackAtSeconds=state.time;
      back=new SupportedStanceController(this.profile,{start:state.q.slice(),startTorques:this.hold,target:this.stand,targetTorques:this.hold,stiffness:this.stiffness,...HAND_BACK_BALANCE});
      back.reset();return back.act({...state,time:0});
    };
    const outcome=await this.episode(seed,async state=>{
      if(trackingLostAt===null&&tick++%RETURN_TO_START.scanTicks===0){
        try {
          const record=mapping.integrate(sampleSensor(levelLidarFrame(state.root.position,state.imu.orientation),'lidar',scene),state.time)!;
          estimate=record.estimate;target??=[record.estimate.x,record.estimate.y];
        } catch {trackingLostAt=state.time;}
      }
      if(mode==='back')return back!.act({...state,time:state.time-handedBackAtSeconds!});
      if(mode==='stance'&&state.time>=STEPPING_TRIGGER.armSeconds-1e-9){
        const {tilt}=readOrientation(state),[wx,wy]=state.imu.angularVelocity;
        if(Math.hypot(wx,wy)>STEPPING_TRIGGER.gyroRadPerSecond||tilt>STEPPING_TRIGGER.tiltRad){
          mode='recover';gait=new ReferenceGait(this.sim,this.profile,infer,undefined,false);switchedAtSeconds=state.time;calm=0;
        }
      }
      if(mode==='stance')return this.controller.act(state);
      if(mode==='recover'||mode==='arrive'){
        calm=isCalm(state)?calm+1:0;
        if(calm<calmSteps)return gait!.command(0,0,state);
        const distance=estimate&&target?Math.hypot(target[0]-estimate.x,target[1]-estimate.y):0;
        maxDistance=Math.max(maxDistance,distance);
        if(trackingLostAt!==null||timedOut||distance<RETURN_TO_START.arriveRadiusMetres||attempts>=RETURN_TO_START.maxApproaches){handBackDistance=distance;return handBack(state);}
        mode='return';attempts++;returnStartedAt??=state.time;turning=false;
      }
      // mode === 'return'
      if(trackingLostAt!==null){mode='arrive';calm=0;return gait!.command(0,0,state);}
      if(state.time-returnStartedAt!>=RETURN_TO_START.maxReturnSeconds-1e-9){timedOut=true;mode='arrive';calm=0;return gait!.command(0,0,state);}
      const command=followWaypoint(estimate!,target!,turning);turning=command.turning;
      if(command.distance<RETURN_TO_START.stopRadiusMetres){mode='arrive';arrivedAt=state.time;calm=0;return gait!.command(0,0,state);}
      return gait!.command(command.forward,command.yaw,state);
    },state=>{
      if(!start.length)start=state.root.position.slice(0,2);
      last=state;
      for(const foot of [0,1]){
        const other=1-foot;
        if(!state.support[foot]&&state.support[other])airborne[foot]++;
        else if(state.support[foot]){if(airborne[foot]>=2)touchdowns++;airborne[foot]=0;}
      }
    },()=>{mapping.reset('estimated');tick=0;},push,Math.round(RETURN_TO_START.episodeSeconds/COUPLED_STEP));
    const end=last!,stanceSeconds=handedBackAtSeconds===null?null:end.time-handedBackAtSeconds;
    const handed=switchedAtSeconds===null||(stanceSeconds!==null&&stanceSeconds>=HAND_BACK.minStanceSeconds-1e-9);
    const driftMetres=Math.hypot(end.root.position[0]-start[0],end.root.position[1]-start[1]);
    return {...outcome,success:outcome.success&&handed,stepping:{switchedAtSeconds,touchdowns},
      handBack:{handedBackAtSeconds,stanceSeconds,finalJointErrorRad:Math.max(...end.q.map((q,i)=>Math.abs(q-this.stand[i]))),driftMetres},
      returnToStart:{returnStartedAtSeconds:returnStartedAt,approaches:attempts,handBackDistanceMetres:handBackDistance,arrivedAtSeconds:arrivedAt,estimatedDisplacementMetres:maxDistance,
        trackingLostAtSeconds:trackingLostAt,timedOut,finalEstimateErrorMetres:estimate?Math.hypot(estimate.x-end.root.position[0],estimate.y-end.root.position[1]):null}};
  }

  async runRepeatedPushes(seed:number,infer:GaitInference,pushes?:[Push,Push]):Promise<RecoveryOutcome&{repeated:RepeatedPushRecord}>{
    const second=pushes?.[1]??secondPushForSeed(seed);
    if(!(Number.isFinite(second.speed)&&second.speed>=0&&Number.isFinite(second.headingRad)))throw Error('Push must have a finite non-negative speed and finite heading');
    let mode='stance' as 'stance'|'gait'|'back',gait:ReferenceGait|undefined,back:SupportedStanceController|undefined,backAt=0;
    let calm=0,stanceCalm=0,due=false,secondAt:number|null=null,lastSwitch:number|null=null;
    const switches:number[]=[],handBacks:number[]=[];
    const airborne=[0,0];let touchdowns=0,last:CoupledSnapshot|undefined,start:number[]=[];
    const calmSteps=Math.round(HAND_BACK.calmSeconds/COUPLED_STEP),secondSteps=Math.round(REPEATED_PUSH.calmBeforeSecondSeconds/COUPLED_STEP);
    const isCalm=(state:CoupledSnapshot)=>state.support.every(Boolean)&&readOrientation(state).tilt<HAND_BACK.tiltRad&&
      Math.hypot(...state.imu.angularVelocity)<HAND_BACK.gyroRadPerSecond&&Math.hypot(...state.root.linearVelocity)<HAND_BACK.speedMetresPerSecond;
    const outcome=await this.episode(seed,async state=>{
      // The hand-back ramp's own motion trips the IMU trigger, so stepping re-arms only once the ramp has finished.
      const armed=mode==='stance'?state.time>=STEPPING_TRIGGER.armSeconds-1e-9:mode==='back'&&state.time-backAt>=STANCE_RAMP_SECONDS-1e-9;
      if(armed){
        const {tilt}=readOrientation(state),[wx,wy]=state.imu.angularVelocity;
        if(Math.hypot(wx,wy)>STEPPING_TRIGGER.gyroRadPerSecond||tilt>STEPPING_TRIGGER.tiltRad){
          mode='gait';gait=new ReferenceGait(this.sim,this.profile,infer,undefined,false);switches.push(state.time);lastSwitch=state.time;calm=0;stanceCalm=0;
        }
      }
      if(mode==='gait'){
        calm=isCalm(state)?calm+1:0;
        if(calm<calmSteps)return gait!.command(0,0,state);
        mode='back';backAt=state.time;handBacks.push(backAt);calm=0;
        back=new SupportedStanceController(this.profile,{start:state.q.slice(),startTorques:this.hold,target:this.stand,targetTorques:this.hold,stiffness:this.stiffness,...HAND_BACK_BALANCE});
        back.reset();
      }
      const settledStance=mode==='stance'||state.time-backAt>=STANCE_RAMP_SECONDS-1e-9;
      stanceCalm=settledStance&&isCalm(state)?stanceCalm+1:0;
      if(secondAt===null&&state.time>RECOVERY_CONTRACT.pushAtSeconds&&stanceCalm>=secondSteps)due=true;
      return mode==='back'?back!.act({...state,time:state.time-backAt}):this.controller.act(state);
    },state=>{
      if(!start.length)start=state.root.position.slice(0,2);
      last=state;
      for(const foot of [0,1]){
        const other=1-foot;
        if(!state.support[foot]&&state.support[other])airborne[foot]++;
        else if(state.support[foot]){if(airborne[foot]>=2)touchdowns++;airborne[foot]=0;}
      }
    },()=>{mode='stance';gait=undefined;back=undefined;},pushes?.[0],Math.round(REPEATED_PUSH.episodeSeconds/COUPLED_STEP),state=>{
      if(!due)return null;
      due=false;secondAt=state.time;return second;
    });
    const end=last!;
    const steppedAfterLast=secondAt!==null&&lastSwitch!==null&&lastSwitch>=secondAt;
    const finalStanceSeconds=mode==='gait'?0:mode==='back'?end.time-backAt:null;
    const handedBack=!steppedAfterLast||(mode==='back'&&finalStanceSeconds!>=HAND_BACK.minStanceSeconds-1e-9);
    return {...outcome,success:outcome.success&&secondAt!==null&&handedBack,
      repeated:{secondPush:{speed:second.speed,headingRad:second.headingRad},secondPushAtSeconds:secondAt,switchesAtSeconds:switches,
        handBacksAtSeconds:handBacks,finalStanceSeconds,touchdowns,
        finalJointErrorRad:Math.max(...end.q.map((q,i)=>Math.abs(q-this.stand[i]))),
        driftMetres:Math.hypot(end.root.position[0]-start[0],end.root.position[1]-start[1])}};
  }

  private async episode(seed:number,commandFor:(state:CoupledSnapshot)=>Promise<number[]>,observe?:(state:CoupledSnapshot)=>void,reset?:()=>void,override?:Push,episodeSteps=STEPS,extraPush?:(state:CoupledSnapshot)=>Push|null):Promise<RecoveryOutcome>{
    if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Seed must be a uint32');
    if(override&&!(Number.isFinite(override.speed)&&override.speed>=0&&Number.isFinite(override.headingRad)))throw Error('Push must have a finite non-negative speed and finite heading');
    const push=override?{speed:override.speed,headingRad:override.headingRad}:pushForSeed(seed);
    let state=this.sim.resetStanding(this.stand,0,undefined,this.attitude);
    if(this.imuModel)state=this.sim.configureImu(this.imuModel,seed);
    // Roadmap B3a: controllers read state.imu (with any error model); scoring reads the true sensor.
    const truth=(s:CoupledSnapshot)=>this.imuModel?{...s,imu:this.sim.trueImu()}:s;
    this.controller.reset();reset?.();
    this.recorder?.(state,[]);
    let total=0,effort=0,limitViolationSteps=0,fallen=false,settled=0,step=0;
    for(step=1;step<=episodeSteps;step++){
      const command=await commandFor(state);
      const clamped=command.map((v,i)=>Math.max(this.profile.joints[i].limits[0],Math.min(this.profile.joints[i].limits[1],v)));
      this.sim.setCommand(clamped);
      state=this.sim.step();
      if(step===PUSH_STEP)state=this.sim.pushRoot(push.speed*Math.cos(push.headingRad),push.speed*Math.sin(push.headingRad));
      const extra=step>PUSH_STEP?extraPush?.(state):null;
      if(extra)state=this.sim.pushRoot(extra.speed*Math.cos(extra.headingRad),extra.speed*Math.sin(extra.headingRad));
      this.recorder?.(state,[...(step===PUSH_STEP?[push]:[]),...(extra?[extra]:[])]);
      observe?.(state);
      const scored=truth(state),{roll,pitch,tilt}=readOrientation(scored);
      const torque=state.torque.reduce((s,t)=>s+t*t,0);
      effort+=torque;
      if(state.q.some((q,i)=>q<this.profile.joints[i].limits[0]-1e-3||q>this.profile.joints[i].limits[1]+1e-3))limitViolationSteps++;
      total+=-(roll*roll+pitch*pitch)-.05*scored.imu.angularVelocity.reduce((s,w)=>s+w*w,0)-.01*torque;
      if(tilt>=Math.PI/4||state.root.position[2]<.06){fallen=true;total-=20;break;}
      const calm=state.support.every(Boolean)&&tilt<5*Math.PI/180&&Math.hypot(...state.root.linearVelocity)<.04;
      settled=calm?settled+1:0;
    }
    const steps=Math.min(step,episodeSteps);
    return {seed,push,steps,return:total,fallen,success:!fallen&&settled>=SETTLE_STEPS,limitViolationSteps,
      effort:effort/steps,finalTiltDeg:readOrientation(truth(state)).tilt*180/Math.PI};
  }
}

/** IMU disturbance trigger for switching from the stance controller to the stepping policy. */
export const STEPPING_TRIGGER={armSeconds:.3,gyroRadPerSecond:.6,tiltRad:.07} as const;
/** A touchdown is a foot regaining support after at least two control steps airborne while the other foot supported. */
export interface SteppingRecord {switchedAtSeconds:number|null;touchdowns:number}
/** Calm test for handing back from the gait to the stance controller, and the longer hand-back episode. */
export const HAND_BACK={calmSeconds:.3,tiltRad:5*Math.PI/180,gyroRadPerSecond:.3,speedMetresPerSecond:.05,episodeSeconds:6,minStanceSeconds:2} as const;
/**
 * Ankle pitch balance used after hand-back (roadmap A4a). The shared stance gains (1.6, 0.14) let the
 * trunk pitch oscillate while the joints ramp from the stepped pose; with more load per servo stiffness
 * that oscillation grows into a backward fall at the end of the ramp. Stiffer, better-damped gains hold it.
 */
export const HAND_BACK_BALANCE={pitchGain:2.5,pitchRateGain:.2} as const;
/** Roadmap A3 episode: 12 s, 10 Hz LiDAR odometry, at most 5 s of walking back. */
/** The robot stops walking within stopRadius of the start; once calm it re-approaches (at most maxApproaches walks) if still beyond arriveRadius. */
export const RETURN_TO_START={episodeSeconds:12,scanTicks:5,maxReturnSeconds:5,stopRadiusMetres:.015,arriveRadiusMetres:.02,maxApproaches:2} as const;
export interface ReturnRecord {returnStartedAtSeconds:number|null;approaches:number;handBackDistanceMetres:number|null;arrivedAtSeconds:number|null;estimatedDisplacementMetres:number;
  trackingLostAtSeconds:number|null;timedOut:boolean;finalEstimateErrorMetres:number|null}
/** Drift is measured from the root position after the first control step to the final one. */
/** Repeated-push episode: the second push waits for this much calm, completed stance control. */
export const REPEATED_PUSH={calmBeforeSecondSeconds:1,episodeSeconds:10} as const;
/** Second push for a seed, drawn from the same contract range with a derived seed. */
export function secondPushForSeed(seed:number):Push{return pushForSeed((seed+0x9e3779b9)>>>0);}
/** finalStanceSeconds is null when the robot never left the original stance controller. */
export interface RepeatedPushRecord {secondPush:Push;secondPushAtSeconds:number|null;switchesAtSeconds:number[];handBacksAtSeconds:number[];
  finalStanceSeconds:number|null;touchdowns:number;finalJointErrorRad:number;driftMetres:number}
export interface HandBackRecord {handedBackAtSeconds:number|null;stanceSeconds:number|null;finalJointErrorRad:number;driftMetres:number}

export interface EvaluationSummary {episodes:number;successRate:number;falls:number;limitViolationEpisodes:number;meanEffort:number;meanReturn:number}
export function summarize(outcomes:RecoveryOutcome[]):EvaluationSummary{
  const n=outcomes.length;
  return {episodes:n,successRate:outcomes.filter(o=>o.success).length/n,falls:outcomes.filter(o=>o.fallen).length,
    limitViolationEpisodes:outcomes.filter(o=>o.limitViolationSteps>0).length,
    meanEffort:outcomes.reduce((s,o)=>s+o.effort,0)/n,meanReturn:outcomes.reduce((s,o)=>s+o.return,0)/n};
}
