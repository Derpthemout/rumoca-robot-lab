// Roadmap B3a: the assumed IMU error process (no simulator needed).
import {expect,it} from 'vitest';
import {ASSUMED_IMU,ImuErrorProcess,validateImuModel,type ImuReading} from '../src/robotics/imu-model';

const reading=(k:number):ImuReading=>{const a=.01*k;return {orientation:[Math.cos(a),Math.sin(a),0,0],angularVelocity:[k,-k,2*k]};};
const angle=(q:readonly number[],r:readonly number[])=>2*Math.acos(Math.min(1,Math.abs(q.reduce((s,v,i)=>s+v*r[i],0))));

it('delays, biases and perturbs IMU readings repeatably within the declared model',()=>{
  expect(()=>validateImuModel({...ASSUMED_IMU,latencySteps:1.5})).toThrow(/latency/);
  const run=(seed:number)=>{const p=new ImuErrorProcess(ASSUMED_IMU,seed);return Array.from({length:400},(_,k)=>p.sample(reading(k)));};
  const a=run(7),b=run(7),c=run(8);
  expect(b).toEqual(a);
  expect(c).not.toEqual(a);
  // One step of latency: sample k reports truth k-1 (the first sample repeats truth 0).
  const gyroError=a.slice(1).map((s,i)=>s.angularVelocity.map((w,j)=>w-reading(i).angularVelocity[j]));
  for(const axis of [0,1,2]){
    const e=gyroError.map(v=>v[axis]),mean=e.reduce((s,v)=>s+v,0)/e.length,sd=Math.sqrt(e.reduce((s,v)=>s+(v-mean)**2,0)/e.length);
    expect(Math.abs(mean)).toBeLessThan(ASSUMED_IMU.gyroBiasRadPerSecond+.004);
    expect(sd).toBeGreaterThan(.016);expect(sd).toBeLessThan(.024);
  }
  // Attitude error: offset up to 0.5° per axis plus 0.3° noise, so almost always under 2°.
  const errors=a.slice(1).map((s,i)=>angle(s.orientation,reading(i).orientation)*180/Math.PI);
  expect(Math.max(...errors)).toBeLessThan(2.5);
  // A zero model with no latency is the identity.
  const exact=new ImuErrorProcess({latencySteps:0,gyroNoiseRadPerSecond:0,gyroBiasRadPerSecond:0,attitudeOffsetRad:0,attitudeNoiseRad:0},1);
  expect(exact.sample(reading(3))).toEqual(reading(3));
});
