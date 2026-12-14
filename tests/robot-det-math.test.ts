// Roadmap B4a: engine-independent sin, cos and atan2 (fdlibm 5.3 ports). On Node they equal Math bit for bit;
// the Edge check shows the mapping path they serve then matches Node exactly. Criteria: docs/plans/robot-lab-roadmap.md.
import {expect,it} from 'vitest';
import {atan2,cos,sin} from '../src/robotics/det-math';
import {seededRandom} from '../src/robotics/seeded-random';

it('equals Node Math bit for bit on a seeded sample across scales',()=>{
  const random=seededRandom(4_000_000),scales=[1e-9,1e-3,.5,1,3.2,10,100,1e4,8e5],differ:string[]=[];
  for(let i=0;i<200_000;i++){
    const x=(random()*2-1)*scales[i%scales.length],y=(random()*2-1)*[1e-6,.1,1,5,100][i%5];
    if(!Object.is(sin(x),Math.sin(x)))differ.push(`sin(${x})`);
    if(!Object.is(cos(x),Math.cos(x)))differ.push(`cos(${x})`);
    if(!Object.is(atan2(y,x),Math.atan2(y,x)))differ.push(`atan2(${y},${x})`);
  }
  expect(differ).toEqual([]);
});

it('handles signed zeros, infinities, NaN and quadrant boundaries like Math',()=>{
  const values=[0,-0,1,-1,1e-320,-1e-320,1e-300,-1e-300,1e300,-1e300,1e-19,-1e-19,Infinity,-Infinity,NaN,Math.PI,-Math.PI,Math.PI/2,Math.PI/4,3*Math.PI/4];
  for(const x of values){
    if(Math.abs(x)>1e6&&Number.isFinite(x)){expect(()=>sin(x)).toThrow(/too large/);expect(()=>cos(x)).toThrow(/too large/);}
    else {
      expect(Object.is(sin(x),Math.sin(x)),`sin ${x}`).toBe(true);
      expect(Object.is(cos(x),Math.cos(x)),`cos ${x}`).toBe(true);
    }
    for(const y of values)expect(Object.is(atan2(y,x),Math.atan2(y,x)),`atan2 ${y} ${x}`).toBe(true);
  }
  expect(()=>sin(1e7)).toThrow(/too large/);
});
