import {multiplyQuaternion} from './terrain';
import {seededRandom} from './seeded-random';

type Quaternion=[number,number,number,number];
type Vec3=[number,number,number];
export interface ImuReading {orientation:Quaternion;angularVelocity:Vec3}

/**
 * Roadmap B3a: an assumed IMU error model, not identified from hardware. Values are declared in
 * docs/plans/robot-lab-roadmap.md. Latency is in control steps; angles in radians.
 */
export interface ImuErrorModel {
  latencySteps:number;
  gyroNoiseRadPerSecond:number;gyroBiasRadPerSecond:number;
  attitudeOffsetRad:number;attitudeNoiseRad:number;
}
export const ASSUMED_IMU:ImuErrorModel={latencySteps:1,gyroNoiseRadPerSecond:.02,gyroBiasRadPerSecond:.01,
  attitudeOffsetRad:.5*Math.PI/180,attitudeNoiseRad:.3*Math.PI/180};

export function validateImuModel(m:ImuErrorModel){
  if(!Number.isInteger(m.latencySteps)||m.latencySteps<0||m.latencySteps>10)throw Error('IMU latency must be 0 to 10 control steps');
  for(const v of [m.gyroNoiseRadPerSecond,m.gyroBiasRadPerSecond,m.attitudeOffsetRad,m.attitudeNoiseRad])
    if(!Number.isFinite(v)||v<0||v>1)throw Error('IMU error magnitudes must be within 0 to 1');
  return m;
}

/** Seeded per episode: constant gyro bias and attitude offset, then per-sample white noise on a delayed reading. */
export class ImuErrorProcess {
  private readonly random:()=>number;
  private readonly bias:Vec3;private readonly offset:[number,number];
  private readonly history:ImuReading[]=[];
  constructor(readonly model:ImuErrorModel,seed:number){
    validateImuModel(model);
    if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Seed must be a uint32');
    this.random=seededRandom((seed^0x1b873593)>>>0);
    const uniform=(a:number)=>a*(2*this.random()-1);
    this.bias=[uniform(model.gyroBiasRadPerSecond),uniform(model.gyroBiasRadPerSecond),uniform(model.gyroBiasRadPerSecond)];
    this.offset=[uniform(model.attitudeOffsetRad),uniform(model.attitudeOffsetRad)];
  }
  private gaussian(){
    const u=Math.max(this.random(),1e-300),v=this.random();
    return Math.sqrt(-2*Math.log(u))*Math.cos(2*Math.PI*v);
  }
  /** Takes the true reading of this control step and returns what the controller reads. */
  sample(truth:ImuReading):ImuReading{
    this.history.push({orientation:[...truth.orientation],angularVelocity:[...truth.angularVelocity]});
    if(this.history.length>this.model.latencySteps+1)this.history.shift();
    const delayed=this.history[0],m=this.model;
    const roll=this.offset[0]+m.attitudeNoiseRad*this.gaussian(),pitch=this.offset[1]+m.attitudeNoiseRad*this.gaussian();
    // A small body-frame rotation: roll about x, then pitch about y.
    const qx:Quaternion=[Math.cos(roll/2),Math.sin(roll/2),0,0],qy:Quaternion=[Math.cos(pitch/2),0,Math.sin(pitch/2),0];
    const orientation=multiplyQuaternion(delayed.orientation,multiplyQuaternion(qy,qx));
    const angularVelocity=delayed.angularVelocity.map((w,i)=>w+this.bias[i]+m.gyroNoiseRadPerSecond*this.gaussian()) as Vec3;
    return {orientation,angularVelocity};
  }
}
