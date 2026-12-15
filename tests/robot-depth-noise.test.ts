// Roadmap B6: depth camera noise on flat-wall fixtures. Criteria: docs/plans/robot-lab-roadmap.md, "B6 thresholds".
// UPDATE_DEPTH_NOISE=1 rewrites docs/evidence/depth-noise/flat-wall.json.
import {readFileSync,writeFileSync} from 'node:fs';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {expect,it} from 'vitest';
import {DEPTH_NOISE,applyDepthNoise,depthEdges} from '../src/robotics/depth-noise';
import {sampleSensor} from '../src/robotics/sensors';

const file='docs/evidence/depth-noise/flat-wall.json',CAPTURES=200,SEED=7;
const box=(size:[number,number,number],center:[number,number,number])=>{const m=new Mesh(new BoxGeometry(...size),new MeshBasicMaterial());m.position.set(...center);m.updateMatrixWorld(true);return m;};
/** A camera at 0.5 m height facing +x; a wall whose face is `distance` ahead; optionally a near box over the y < 0 half. */
const FIXTURES=[
  {id:'wall-0.5m',scene:()=>[box([.1,20,20],[.55,0,.5])]},
  {id:'wall-1.0m',scene:()=>[box([.1,20,20],[1.05,0,.5])]},
  {id:'wall-2.0m',scene:()=>[box([.1,20,20],[2.05,0,.5])]},
  {id:'edge-1.0m-over-2.0m',scene:()=>[box([.1,20,20],[2.05,0,.5]),box([.1,10,20],[1.05,-5,.5])]},
];
const frame={position:[0,0,.5] as [number,number,number],rotation:[1,0,0,0,1,0,0,0,1]};

function statistics(id:string,scene:Mesh[]){
  const ideal=sampleSensor(frame,'depth',scene),edges=depthEdges(ideal.ranges,ideal.width,ideal.height);
  let n=0,sum=0,sumSq=0,interior=0,interiorDropped=0,edgeTotal=0,edgeMissing=0;
  for(let k=0;k<CAPTURES;k++){
    const noisy=applyDepthNoise(ideal,SEED,k*.02),missing=new Set(noisy.missingRays);
    ideal.ranges.forEach((r,i)=>{
      if(r===null)return;
      if(edges.has(i)){edgeTotal++;if(missing.has(i))edgeMissing++;return;}
      interior++;if(missing.has(i)){interiorDropped++;return;}
      const z=(noisy.ranges[i]!-r)/(DEPTH_NOISE.rangeSigmaFraction*r);n++;sum+=z;sumSq+=z*z;
    });
  }
  const mean=sum/n,std=Math.sqrt(sumSq/n-mean*mean),dropout=interiorDropped/interior,edgeRate=edgeTotal?edgeMissing/edgeTotal:null;
  const se=(p:number,count:number)=>Math.sqrt(p*(1-p)/count);
  return {id,captures:CAPTURES,returnsPerCapture:ideal.ranges.filter(r=>r!==null).length,edgePixels:edges.size,
    idealRangeMetres:[Math.min(...ideal.ranges.filter(r=>r!==null) as number[]),Math.max(...ideal.ranges.filter(r=>r!==null) as number[])],
    residual:{samples:n,mean,std},dropout:{samples:interior,rate:dropout,allowed:3*se(DEPTH_NOISE.dropoutProbability,interior)},
    edgeMissing:edgeRate===null?null:{samples:edgeTotal,rate:edgeRate,expected:1-DEPTH_NOISE.edgeFlickerProbability*(1-DEPTH_NOISE.dropoutProbability),
      allowed:3*se(.51,edgeTotal)}};
}

it('matches the declared noise statistics on the flat-wall fixtures',()=>{
  const results=FIXTURES.map(f=>statistics(f.id,f.scene()));
  const record={format:'depth-noise-fixture',version:1,model:DEPTH_NOISE,seed:SEED,cameraHeightMetres:.5,results};
  if(process.env.UPDATE_DEPTH_NOISE)writeFileSync(file,JSON.stringify(record,null,1)+'\n');
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(file,'utf8')));
  for(const r of results){
    expect(Math.abs(r.residual.mean),r.id).toBeLessThanOrEqual(.05);
    expect(r.residual.std,r.id).toBeGreaterThanOrEqual(.95);expect(r.residual.std,r.id).toBeLessThanOrEqual(1.05);
    expect(Math.abs(r.dropout.rate-DEPTH_NOISE.dropoutProbability),r.id).toBeLessThanOrEqual(r.dropout.allowed);
    if(r.id.startsWith('wall'))expect(r.edgePixels,r.id).toBe(0);
  }
  const edge=results.at(-1)!.edgeMissing!;
  expect(results.at(-1)!.edgePixels).toBeGreaterThanOrEqual(32);
  expect(Math.abs(edge.rate-edge.expected)).toBeLessThanOrEqual(edge.allowed);
},120000);

it('is seeded per capture step and leaves other kinds and the ideal capture untouched',()=>{
  const ideal=sampleSensor(frame,'depth',FIXTURES[3].scene()),copy=structuredClone(ideal);
  const a=applyDepthNoise(ideal,SEED,.4),b=applyDepthNoise(ideal,SEED,.4),c=applyDepthNoise(ideal,SEED,.42),d=applyDepthNoise(ideal,SEED+1,.4);
  expect(b).toEqual(a);expect(c.ranges).not.toEqual(a.ranges);expect(d.ranges).not.toEqual(a.ranges);
  expect(ideal).toEqual(copy);
  expect(a.points.length).toBe(a.ranges.filter(r=>r!==null).length);
  expect(()=>applyDepthNoise(sampleSensor(frame,'lidar',FIXTURES[0].scene()),SEED,0)).toThrow(/depth captures/);
  expect(()=>applyDepthNoise(ideal,-1,0)).toThrow(/whole numbers/);
});
