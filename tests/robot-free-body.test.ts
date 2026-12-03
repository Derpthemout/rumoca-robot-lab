import {beforeAll,it,expect} from 'vitest';
import {readFileSync} from 'node:fs';
import init,* as rumoca from '@cognipilot/rumoca';
import {FreeBodyContact} from '../src/robotics/free-body';
import type {Vec3} from '../src/robotics/model';
const feet:Vec3[]=[[0,.035,-.12],[0,-.035,-.12]],zero:Vec3[]=[[0,0,0],[0,0,0]];
beforeAll(async()=>{await init({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});});
it('rotates freely in flight with no contact torque or hidden upright restoration',()=>{
 const sim=new FreeBodyContact(rumoca,{position:[0,0,2],angularVelocity:[.4,-.2,.3]},feet);
 try{let s=sim.snapshot();for(let i=0;i<20;i++)s=sim.step(feet,zero,[10,10]);expect(s.leftN+s.rightN).toBeCloseTo(0,12);expect(s.fx).toBeCloseTo(0,12);expect(s.fy).toBeCloseTo(0,12);s.torque.forEach(v=>expect(v).toBeCloseTo(0,12));expect(s.angularVelocity).toEqual([.4,-.2,.3]);expect(Math.abs(s.quaternion[1])).toBeGreaterThan(.015);expect(s.vz).toBeCloseTo(-.981,7);expect(Math.hypot(...s.quaternion)).toBeCloseTo(1,12);
 }finally{sim.free();}
},120000);
it('settles on centered finite patches with nonnegative normal forces and bounded friction',()=>{
 const sim=new FreeBodyContact(rumoca,{position:[0,0,.13]},feet);
 try{let s=sim.snapshot();for(let i=0;i<400;i++)s=sim.step(feet,zero,[0,0]);expect(s.leftN+s.rightN).toBeCloseTo(.6*9.81,2);expect(Math.abs(s.quaternion[1])+Math.abs(s.quaternion[2])).toBeLessThan(.001);
 s=sim.step(feet,zero,[1,1]);for(const c of s.contacts){expect(c.force[2]).toBeGreaterThanOrEqual(0);expect(Math.hypot(c.force[0],c.force[1])).toBeLessThanOrEqual(.6*c.force[2]+1e-8);}
 }finally{sim.free();}
},120000);
it('contact torque equals the sum of actual lever-arm cross force and tips outside support',()=>{
 const shifted:Vec3[]=feet.map(p=>[p[0]-.09,p[1],p[2]]);const sim=new FreeBodyContact(rumoca,{position:[0,0,.118]},shifted);
 try{let s=sim.snapshot();const torque:Vec3=[0,0,0];for(const c of s.contacts){const r=c.position.map((v,i)=>v-[s.x,s.y,s.z][i]);torque[0]+=r[1]*c.force[2]-r[2]*c.force[1];torque[1]+=r[2]*c.force[0]-r[0]*c.force[2];torque[2]+=r[0]*c.force[1]-r[1]*c.force[0];}torque.forEach((v,i)=>expect(s.torque[i]).toBeCloseTo(v,9));expect(s.torque[1]).toBeGreaterThan(0);
 for(let i=0;i<60;i++)s=sim.step(shifted,zero,[0,0]);expect(Math.abs(s.quaternion[2])).toBeGreaterThan(.1);expect(Math.abs(s.angularVelocity[1])).toBeGreaterThan(.2);
 }finally{sim.free();}
},120000);
it('rejects malformed inputs before advancing or changing the state',()=>{
 const sim=new FreeBodyContact(rumoca,{position:[0,0,.13]},feet);try{const before=sim.snapshot();expect(()=>sim.step(feet,zero,[NaN,0])).toThrow();expect(sim.snapshot()).toEqual(before);expect(()=>sim.step(feet,zero,[0,0],.1)).toThrow();expect(sim.snapshot()).toEqual(before);}finally{sim.free();}
},120000);

it('responds dynamically to a small initial tilt without resetting orientation',()=>{
 const angle=.04,sim=new FreeBodyContact(rumoca,{position:[0,0,.13],quaternion:[Math.cos(angle/2),Math.sin(angle/2),0,0]},feet);
 try{let s=sim.snapshot();expect(s.quaternion[1]).toBeCloseTo(Math.sin(angle/2),12);let peak=0;
 for(let i=0;i<400;i++){s=sim.step(feet,zero,[0,0]);peak=Math.max(peak,Math.abs(s.angularVelocity[0]));}
 expect(peak).toBeGreaterThan(.01);expect(Math.abs(s.quaternion[1])).toBeLessThan(.01);console.log(JSON.stringify({smallTiltFinalRoll:2*Math.atan2(s.quaternion[1],s.quaternion[0]),peakRollRate:peak}));
 }finally{sim.free();}
},120000);
it('active balance uses only nonnegative contacting-corner forces and still cannot rescue unsupported COM',()=>{
 const initialRoll=.02,sim=new FreeBodyContact(rumoca,{position:[0,0,.12],quaternion:[Math.cos(initialRoll/2),Math.sin(initialRoll/2),0,0],balanceEnabled:true},feet);
 try{let s=sim.snapshot();for(let i=0;i<300;i++){s=sim.step(feet,zero,[0,0]);for(const contact of s.contacts){expect(contact.force[2]).toBeGreaterThanOrEqual(0);if(contact.position[2]>=0)expect(contact.force[2]).toBeCloseTo(0,12);}}
 expect(Math.abs(s.quaternion[1])).toBeLessThan(.005);
 const moments:Vec3=[0,0,0];for(const c of s.contacts){const r=c.position.map((v,i)=>v-[s.x,s.y,s.z][i]);moments[0]+=r[1]*c.force[2]-r[2]*c.force[1];moments[1]+=r[2]*c.force[0]-r[0]*c.force[2];moments[2]+=r[0]*c.force[1]-r[1]*c.force[0];}moments.forEach((v,i)=>expect(s.torque[i]).toBeCloseTo(v,9));
 }finally{sim.free();}
 const shifted:Vec3[]=feet.map(p=>[p[0]-.09,p[1],p[2]]),unsupported=new FreeBodyContact(rumoca,{position:[0,0,.118],balanceEnabled:true},shifted);
 try{let s=unsupported.snapshot();for(let i=0;i<80;i++)s=unsupported.step(shifted,zero,[0,0]);expect(Math.abs(s.quaternion[2])).toBeGreaterThan(.1);}finally{unsupported.free();}
},120000);
it('active balance has no authority in flight',()=>{
 const sim=new FreeBodyContact(rumoca,{position:[0,0,2],quaternion:[Math.cos(.1),Math.sin(.1),0,0],angularVelocity:[.4,-.2,.3],balanceEnabled:true},feet);
 try{let s=sim.snapshot();for(let i=0;i<20;i++)s=sim.step(feet,zero,[10,10]);expect(s.leftN+s.rightN).toBeCloseTo(0,12);s.torque.forEach(v=>expect(v).toBeCloseTo(0,12));expect(s.angularVelocity).toEqual([.4,-.2,.3]);expect(s.quaternion[1]).toBeGreaterThan(Math.sin(.1));}finally{sim.free();}
},120000);
