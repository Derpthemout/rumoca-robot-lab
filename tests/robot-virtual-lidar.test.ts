import {expect,it} from 'vitest';
import {defaultVirtualLidar,VirtualLidar} from '../src/robotics/virtual-lidar';

const sample=()=>({ranges:Array.from({length:64},(_,i)=>i===0?null:.75),maxRange:2});
const config={...defaultVirtualLidar,rays:64,rangeMetres:2,rateHz:5};
function run(changes:object={}){
 const sensor=new VirtualLidar({...config,...changes});
 return Array.from({length:31},(_,i)=>sensor.advance(i*.02,sample)).flat();
}

it('applies rate and range, delivering each capture on or after its own timestamp',()=>{
 const shots=run({latencySeconds:.03});
 expect(shots.map(shot=>shot.captureTimeSeconds)).toEqual([0,.2,.4]);
 expect(shots[0].deliveryTimeSeconds).toBe(.04);
 expect(shots[1].deliveryTimeSeconds).toBe(.24);
 expect(shots[2].deliveryTimeSeconds).toBe(.44);
 expect(shots.every(shot=>shot.ranges.length===64&&shot.maxRange===2)).toBe(true);
});

it('varies noise and dropout independently and preserves valid no-hit rays',()=>{
 const noise=run({noiseHalfWidthMetres:.01});
 expect(noise[0].ranges[1]).not.toBe(.75);
 expect(noise[0].ranges.slice(1).every(range=>Math.abs(range!-.75)<=.010000001)).toBe(true);
 const dropout=run({dropoutProbability:.25});
 expect(dropout[0].missingRays.length).toBeGreaterThan(0);
 expect(dropout[0].missingRays).not.toContain(0);
 expect(dropout[0].ranges[0]).toBeNull();
 expect(dropout[0].ranges.slice(1).every(range=>range===null||range===.75)).toBe(true);
 const effects={noiseHalfWidthMetres:.01,dropoutProbability:.25,latencySeconds:.04};
 const combined=run(effects);
 expect(combined).toEqual(run(effects));
 expect(combined[0].missingRays).toEqual(dropout[0].missingRays);
 expect(combined[0].ranges.every((range,i)=>range===null||range===noise[0].ranges[i])).toBe(true);
 expect(combined[0].deliveryTimeSeconds).toBe(.04);
 expect(run({...effects,seed:43})).not.toEqual(combined);
 expect(()=>run({rays:120})).toThrow(/configuration/);
 expect(()=>run({mount:'tilted'})).toThrow(/configuration/);
});
