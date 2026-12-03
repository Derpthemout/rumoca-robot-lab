import {beforeAll,it,expect} from 'vitest';
import {readFileSync} from 'node:fs';
import init,* as rumoca from '@cognipilot/rumoca';
import {SteppingExperiment} from '../src/robotics/stepping';
import {validateProfile} from '../src/robotics/model';
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^\uFEFF/,'')));
beforeAll(async()=>{await init({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});});
it('performs four support-gated Microduck steps with finite contact and joint states',()=>{
 const sim=new SteppingExperiment(rumoca,profile);let maxLift=0,maxIK=0,s=sim.snapshot();const initialX=s.feet.map(p=>p[0]);const lifts=[0,0];let transitions=0;
 try{for(let i=0;i<1000&&!s.done;i++){const previous=s;s=sim.step();maxIK=Math.max(maxIK,s.ikError);if(s.phase==='swing'){maxLift=Math.max(maxLift,...s.feet.map(p=>p[2]));s.feet.forEach((p,i)=>{lifts[i]=Math.max(lifts[i],p[2]);});if(previous.phase!=='swing')transitions++;}expect(s.base.leftN).toBeGreaterThanOrEqual(0);expect(s.base.rightN).toBeGreaterThanOrEqual(0);}
 console.log(JSON.stringify({steps:s.steps,phase:s.phase,time:s.base.time,maxLift,maxIK,lifts,transitions,feet:s.feet,base:s.base}));expect(s.done).toBe(true);expect(s.steps).toBe(4);expect(maxLift).toBeGreaterThan(.005);expect(lifts.every(v=>v>.005)).toBe(true);expect(transitions).toBe(4);expect(maxIK).toBeLessThan(.005);s.feet.forEach((p,i)=>expect(p[0]-initialX[i]).toBeGreaterThan(.02));
 }finally{sim.free();}
},120000);

import {OccupancyMap} from '../src/robotics/mapping';
import {compileStraightRoute} from '../src/robotics/route';
it('follows a short planned route in world coordinates and reports measured goal error',()=>{
 const map=new OccupancyMap();map.evidence.fill(-2);const route=compileStraightRoute(map.plan([0,0],[.075,0],.1),.1,map),sim=new SteppingExperiment(rumoca,profile,route);let s=sim.snapshot();
 try{expect((s.feet[0][0]+s.feet[1][0])/2).toBeCloseTo(route.start[0],8);expect((s.feet[0][1]+s.feet[1][1])/2).toBeCloseTo(route.start[1],8);
 for(let i=0;i<1800&&!s.done;i++)s=sim.step();expect(s.done).toBe(true);expect(s.steps).toBe(8);expect(s.routeError).toBeLessThan(.005);console.log(JSON.stringify({routeSteps:s.steps,error:s.routeError,time:s.base.time}));
 }finally{sim.free();}
},120000);
it('runs a tilted Microduck standing test with dynamic rotation and consistent world frames',()=>{
 const sim=new SteppingExperiment(rumoca,profile,undefined,.04,true);let s=sim.snapshot();
 try{expect(s.base.quaternion[1]).toBeGreaterThan(.019);for(let i=0;i<110&&!s.done;i++)s=sim.step();expect(s.phase).toBe('complete');expect(Math.acos(Math.min(1,s.base.rotation[8]))).toBeLessThan(.04);expect(s.base.time).toBeCloseTo(2,6);expect(s.base.leftN+s.base.rightN).toBeGreaterThan(4);
 }finally{sim.free();}
},120000);
