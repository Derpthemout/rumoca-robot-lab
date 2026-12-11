// Roadmap B3b: geometry checks of the self-occlusion model on the simulated standing Microduck.
import {readFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {Mesh,BoxGeometry,MeshBasicMaterial} from 'three';
import {expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile,type Frame} from '../src/robotics/model';
import {SelfOcclusion} from '../src/robotics/self-occlusion';
import {sampleSensor} from '../src/robotics/sensors';
import {ReferenceGait} from '../src/robotics/walking';

it('blocks rays that cross the robot body and leaves other rays untouched',async()=>{
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(n=>[n,new Uint8Array(readFileSync('public/robots/microduck-meshes/'+n))]));
  const engine=await createMuJoCo();const sim=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {
    const s=sim.resetStanding(ReferenceGait.pose(profile),0),[x,y]=s.root.position;
    expect(()=>new SelfOcclusion(profile,meshes,'no_such_link')).toThrow(/mount link/);
    const model=new SelfOcclusion(profile,meshes);
    const wall=new Mesh(new BoxGeometry(.02,4,4),new MeshBasicMaterial());wall.position.set(x+1,y,0);wall.updateMatrixWorld(true);
    const level=(z:number):Frame=>({position:[x,y,z],rotation:[1,0,0,0,1,0,0,0,1]});
    // Above the robot nothing is blocked and the scan is returned unchanged.
    const high=sampleSensor(level(.5),'lidar',[wall]);
    expect(model.apply(high,s.frames)).toEqual({scan:high,occludedRays:0});
    // Through the hips: most rays cross a leg; blocked rays carry no return and their points are dropped.
    const low=sampleSensor(level(.08),'lidar',[wall]),hit=model.apply(low,s.frames);
    expect(hit.occludedRays).toBeGreaterThan(60);
    const lowBody=model.bodyDistances(low,s.frames);
    low.ranges.forEach((r,i)=>expect(hit.scan.ranges[i]).toBe(lowBody[i]<(r??low.maxRange)?null:r));
    expect(lowBody.filter((d,i)=>d<(low.ranges[i]??low.maxRange)).length).toBe(hit.occludedRays);
    expect(hit.scan.points).toHaveLength(hit.scan.ranges.filter(r=>r!==null).length);
    expect(hit.scan.points.every(p=>low.points.some(q=>q===p))).toBe(true);
    // Planar slicing and 3D ray tests agree on the body seen from a sensor 0.3 m behind, looking forward.
    const z=s.root.position[2]+.03,behind:Frame={position:[x-.3,y,z],rotation:[1,0,0,0,1,0,0,0,1]};
    const planar=model.bodyDistances(sampleSensor(behind,'lidar',[]),s.frames)[0];
    const depth=sampleSensor(behind,'depth',[]),body=model.bodyDistances(depth,s.frames);
    const centre=[15*48+23,15*48+24,16*48+23,16*48+24].map(i=>body[i]);
    expect(planar).toBeGreaterThan(.25);expect(planar).toBeLessThan(.35);
    for(const d of centre)expect(Math.abs(d-planar)).toBeLessThan(.01);
    expect(model.apply(depth,s.frames).occludedRays).toBeGreaterThan(50);
  } finally {sim.free();}
},60000);
