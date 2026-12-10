import {COUPLED_STEP,type CoupledMicroduck,type CoupledSnapshot} from './coupled';
import {RobotEpisode,type ControllerAdapter} from './episode';
import {MicroduckEpisodeRobot} from './episode-robots';
import type {Frame,RobotProfile} from './model';
import {rotationError} from './pose-ik';
import {previewStance,type StancePreview} from './stance-preview';
import {footPoses,type StanceTarget} from './stance';
import {readOrientation} from './standing';

const deg=180/Math.PI;
export const STANCE_RAMP_SECONDS=2;
export const STANCE_HOLD_SECONDS=3;
const SETTLE_SECONDS=.5;
export const SETTLE_POSITION=.005;
export const SETTLE_ANGLE_DEGREES=3;
const SETTLE_SPEED=.04;
const FALL_TILT=Math.PI/4;
// Same ankle-pitch and hip-roll gains as the verified standing stabilizer (balanceCommand).
const PITCH_GAIN=1.6,PITCH_RATE_GAIN=.14,ROLL_GAIN=.5,ROLL_RATE_GAIN=.1;
const TRIM_GAIN=.03,TRIM_LIMIT=.1;

export interface StanceControllerSettings {start:number[];startTorques:number[];target:number[];targetTorques:number[];stiffness:number[];
  /** Optional: ramp duration (default STANCE_RAMP_SECONDS), smoothstep ramp shape (default linear), ankle pitch gains. */
  rampSeconds?:number;smoothRamp?:boolean;pitchGain?:number;pitchRateGain?:number}

/**
 * Holds IK joint targets on soft position servos: static gravity feedforward (holding torque / stiffness),
 * ankle-strategy pitch balance and hip-roll balance from the simulated IMU, and a slow joint-encoder trim.
 * Balance terms vanish when the trunk is level, which is the planned trunk attitude of every stance target.
 */
export class SupportedStanceController implements ControllerAdapter<CoupledSnapshot> {
  readonly id='supported-stance:feedforward+ankle-balance+trim';
  readonly requires=['joint-position'] as const;
  private trim:number[]=[];
  private readonly joint:(name:string)=>number;
  constructor(private readonly profile:RobotProfile,private readonly settings:StanceControllerSettings){
    this.joint=name=>{const i=profile.joints.findIndex(j=>j.name===name);if(i<0)throw Error(`The stance controller needs the Microduck joint ${name}`);return i;};
    ['left_ankle','right_ankle','left_hip_roll','right_hip_roll'].forEach(this.joint);
    const n=profile.joints.length;
    if([settings.start,settings.startTorques,settings.target,settings.targetTorques,settings.stiffness].some(v=>v.length!==n))throw Error('Stance controller vectors must match the joint count');
  }
  initialPose(){return this.settings.start.slice();}
  reset(){this.trim=this.settings.start.map(()=>0);}
  act(state:CoupledSnapshot){
    const {start,startTorques,target,targetTorques,stiffness}=this.settings;
    const x=Math.min(1,state.time/(this.settings.rampSeconds??STANCE_RAMP_SECONDS)),a=this.settings.smoothRamp?x*x*(3-2*x):x;
    const desired=start.map((v,i)=>v+a*(target[i]-v));
    const {pitch,roll}=readOrientation(state),[wx,wy]=state.imu.angularVelocity;
    const pc=Math.max(-.4,Math.min(.4,(this.settings.pitchGain??PITCH_GAIN)*pitch+(this.settings.pitchRateGain??PITCH_RATE_GAIN)*wy));
    const rc=Math.max(-.2,Math.min(.2,ROLL_GAIN*roll+ROLL_RATE_GAIN*wx));
    desired[this.joint('left_ankle')]+=pc;desired[this.joint('right_ankle')]-=pc;
    desired[this.joint('left_hip_roll')]+=rc;desired[this.joint('right_hip_roll')]+=rc;
    this.trim=this.trim.map((t,i)=>Math.max(-TRIM_LIMIT,Math.min(TRIM_LIMIT,t+TRIM_GAIN*(desired[i]-state.q[i]))));
    return desired.map((v,i)=>{
      const torque=startTorques[i]+a*(targetTorques[i]-startTorques[i]);
      const [lo,hi]=this.profile.joints[i].limits;
      return Math.max(lo,Math.min(hi,v+torque/stiffness[i]+this.trim[i]));
    });
  }
}

export interface StanceExecution {
  format:'stance-execution';version:1;
  target:string;preview:StancePreview;
  outcome:'settled'|'rejected'|'fallen'|'not-settled'|'prohibited-contact';
  reason:string;
  controller?:string;
  settle?:{positionMetres:number;angleDegrees:number;windowSeconds:number};
  maxTiltDegrees?:number;
  contactAudit?:{checkedSubsteps:number;prohibitedSubsteps:number};
  durationSeconds?:number;
}

/**
 * Preview first; only a feasible target touches the live simulator. Execution ramps from the start pose
 * over 2 s and holds for 3 s. Success: every sample of the final 0.5 s has both feet supporting, root speed
 * under 0.04 m/s and foot poses relative to the trunk within 5 mm and 3 degrees of the target; no fall; and
 * no physics substep with a self or non-sole scene contact.
 */
export async function executeStance(live:CoupledMicroduck,previewSim:CoupledMicroduck,profile:RobotProfile,
  fk:(q:number[])=>Frame[],start:number[],target:StanceTarget):Promise<StanceExecution>{
  const base={format:'stance-execution' as const,version:1 as const,target:target.name};
  const startPreview=previewStance(previewSim,profile,fk,start,{name:'start',...footPoses(profile,fk(start))});
  if(startPreview.verdict!=='feasible')throw Error(`The start stance is not feasible: ${startPreview.reason}`);
  const preview=previewStance(previewSim,profile,fk,start,target);
  if(preview.verdict!=='feasible')return {...base,preview,outcome:'rejected',reason:preview.reason};
  const controller=new SupportedStanceController(profile,{start,startTorques:startPreview.mujoco!.holdTorques!,
    target:preview.q,targetTorques:preview.mujoco!.holdTorques!,stiffness:live.actuatorLimits().map(a=>a.stiffness)});
  const steps=Math.round((STANCE_RAMP_SECONDS+STANCE_HOLD_SECONDS)/COUPLED_STEP),window=Math.round(SETTLE_SECONDS/COUPLED_STEP);
  live.auditProhibitedContacts(true);
  try {
    const episode=new RobotEpisode(new MicroduckEpisodeRobot(live,profile),controller,{seed:0,maxSteps:steps});
    episode.reset();
    let maxTilt=0,fallen=false,worstPosition=0,worstAngle=0,settledWindow=true;
    for(let i=1;i<=steps;i++){
      await episode.step();
      const state=live.snapshot(),tilt=readOrientation(state).tilt;
      maxTilt=Math.max(maxTilt,tilt);
      if(tilt>=FALL_TILT||state.root.position[2]<.06)fallen=true;
      if(i>steps-window){
        const feet=footPoses(profile,state.frames);
        for(const side of ['left','right'] as const){
          worstPosition=Math.max(worstPosition,Math.hypot(...feet[side].position.map((v,k)=>v-target[side].position[k])));
          worstAngle=Math.max(worstAngle,rotationError(feet[side].rotation,target[side].rotation).angle*deg);
        }
        settledWindow&&=state.support.every(Boolean)&&Math.hypot(...state.root.linearVelocity)<SETTLE_SPEED;
      }
    }
    const audit=live.prohibitedContactEvidence();
    const measured={controller:controller.id,settle:{positionMetres:worstPosition,angleDegrees:worstAngle,windowSeconds:SETTLE_SECONDS},
      maxTiltDegrees:maxTilt*deg,contactAudit:audit,durationSeconds:live.snapshot().time};
    if(fallen)return {...base,preview,...measured,outcome:'fallen',reason:`tilt reached ${(maxTilt*deg).toFixed(1)}°`};
    if(audit.prohibitedSubsteps)return {...base,preview,...measured,outcome:'prohibited-contact',reason:`${audit.prohibitedSubsteps} of ${audit.checkedSubsteps} substeps had prohibited contact`};
    if(!settledWindow||worstPosition>SETTLE_POSITION||worstAngle>SETTLE_ANGLE_DEGREES){
      return {...base,preview,...measured,outcome:'not-settled',reason:`final ${SETTLE_SECONDS} s: ${(worstPosition*1000).toFixed(2)} mm, ${worstAngle.toFixed(2)}°, support and speed ${settledWindow?'held':'not held'}`};
    }
    return {...base,preview,...measured,outcome:'settled',reason:`within ${(worstPosition*1000).toFixed(2)} mm and ${worstAngle.toFixed(2)}° over the final ${SETTLE_SECONDS} s`};
  } finally {live.auditProhibitedContacts(false);}
}
