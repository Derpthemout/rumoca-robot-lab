import {readFileSync} from 'node:fs';
import initRumoca,* as rumoca from '@cognipilot/rumoca';
import {beforeAll,expect,it} from 'vitest';
import {BODY_CLEARANCE_MARGIN,bodyOutline,bodyPoints,bodyRouteClearance,convexDistance,type BodyOutline,type Point2} from '../src/robotics/body-outline';
import {OccupancyMap} from '../src/robotics/mapping';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {ReferenceGait} from '../src/robotics/walking';

const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const meshes=new Map((profile.visuals??[]).map(v=>[v.mesh,new Uint8Array(readFileSync('public/robots/microduck-meshes/'+v.mesh))]));
let outline:BodyOutline,runtime:RobotRuntime;
beforeAll(async()=>{
  await initRumoca({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  runtime=new RobotRuntime(rumoca,profile);
  outline=bodyOutline(profile,runtime.framesFor(ReferenceGait.pose(profile)),meshes);
},120000);

/** A free map with the given blocked world cells (cell centres). */
function grid(blocked:Point2[]){
  const map=new OccupancyMap();map.evidence.fill(-1);
  for(const p of blocked){const [x,y]=map.cell(p);map.evidence[y*map.size+x]=1;}
  return map;
}
const circle=(map:OccupancyMap,points:Point2[])=>{try{map.assertRouteClearance(points,.1);return true;}catch{return false;}};
const along=(a:Point2,b:Point2)=>{const n=Math.round(Math.hypot(b[0]-a[0],b[1]-a[1])/.05);return Array.from({length:n+1},(_,i)=>[a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n] as Point2);};

it('builds an outline from Rumoca frames that encloses every visual-mesh vertex',()=>{
  const points=bodyPoints(profile,runtime.framesFor(ReferenceGait.pose(profile)),meshes);
  expect(points.length).toBeGreaterThan(1e6);
  let outside=0;
  for(let i=0;i<points.length;i+=97)if(convexDistance(outline.hull,[[points[i][0],points[i][1]],[points[i][0]+1e-9,points[i][1]],[points[i][0],points[i][1]+1e-9]])>1e-6)outside++;
  expect(outside).toBe(0);
  // Measured: 12.3 cm long, 14.2 cm wide, reach 8.3 cm from the root.
  const xs=outline.hull.map(p=>p[0]),ys=outline.hull.map(p=>p[1]);
  expect(Math.min(...xs)).toBeCloseTo(-.048,2);expect(Math.max(...xs)).toBeCloseTo(.075,2);
  expect(Math.max(...ys)-Math.min(...ys)).toBeCloseTo(.142,2);
  expect(outline.reachMetres).toBeCloseTo(.083,2);expect(outline.reachMetres+BODY_CLEARANCE_MARGIN).toBeGreaterThan(.1);
},120000);

it('classifies clearance fixtures for the circle and swept-body models',()=>{
  const start:Point2=[.025,.025],goal:Point2=[.325,.025],route=along(start,goal);
  // Open floor: both pass.
  let map=grid([]);
  expect([circle(map,route),bodyRouteClearance(map,[start,goal],outline,0).clear]).toEqual([true,true]);
  // A wall two cells behind a robot already facing the route: the 10 cm circle fails, the 6.8 cm tail with margin passes.
  map=grid([[-.075,.025],[-.075,-.025],[-.075,.075]]);
  expect([circle(map,route),bodyRouteClearance(map,[start,goal],outline,0).clear]).toEqual([false,true]);
  // With an unknown starting heading the robot may turn in place, and the turn sweeps into that wall.
  expect(bodyRouteClearance(map,[start,goal],outline).where).toBe('turn');
  // A wall two cells beside the route: both fail (7.5 cm edge distance is inside the 9.1 cm half-width with margin).
  map=grid([[.175,.125]]);
  expect([circle(map,route),bodyRouteClearance(map,[start,goal],outline,0).clear]).toEqual([false,false]);
  // A cell three cells beside the route: both pass.
  map=grid([[.175,.175]]);
  expect([circle(map,route),bodyRouteClearance(map,[start,goal],outline,0).clear]).toEqual([true,true]);
  // A cell diagonal to a turning waypoint, 10.6 cm away: both pass.
  const corner:Point2=[.325,.325],turn=[start,goal,corner] as Point2[];
  map=grid([[.425,-.075]]);
  expect([circle(map,[...route,...along(goal,corner).slice(1)]),bodyRouteClearance(map,turn,outline,0).clear]).toEqual([true,true]);
  // Unknown cells count as blocked, as for the circle.
  map=grid([]);const [ux,uy]=map.cell([.175,.075]);map.evidence[uy*map.size+ux]=0;
  expect([circle(map,route),bodyRouteClearance(map,[start,goal],outline,0).clear]).toEqual([false,false]);
});
