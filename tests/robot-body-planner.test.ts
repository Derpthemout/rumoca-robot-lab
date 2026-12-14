// Roadmap C4: heading-aware planning with the swept body. The fast tests check the planner and the body-shaped
// obstacle watch on synthetic grids. The full-mode test records the reference walk's replay map, runs the declared
// fixtures in the coupled simulation and checks docs/evidence/body-planner/fixtures.json
// (UPDATE_BODY_PLANNER_FIXTURE=1 rewrites it). Criteria: docs/plans/robot-lab-roadmap.md, "C4 thresholds".
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import initRumoca,* as rumoca from '@cognipilot/rumoca';
import {beforeAll,expect,it} from 'vitest';
import {bodyOutline,bodyRouteClearance,bodyRouteHit,type BodyOutline,type Point2} from '../src/robotics/body-outline';
import {bodyReplayRoute,planBodyRoute} from '../src/robotics/body-planner';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {labBoxes} from '../src/robotics/lab-scene';
import {replayLidarTrace} from '../src/robotics/lidar-replay';
import {OccupancyMap} from '../src/robotics/mapping';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {HOLD_SECONDS,NavigationTrial,WAYPOINT_TOLERANCE} from '../src/robotics/navigation';
import {routeMap} from '../src/robotics/route';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {REFERENCE_POLICY_PATH,ReferenceGait,WalkingTrial} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_BODY_PLANNER_FIXTURE;
const fixture='docs/evidence/body-planner/fixtures.json';
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,new Uint8Array(readFileSync('public/robots/microduck-meshes/'+name))]));
let outline:BodyOutline;
beforeAll(async()=>{
  await initRumoca({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  const runtime=new RobotRuntime(rumoca,profile);
  outline=bodyOutline(profile,runtime.framesFor(ReferenceGait.pose(profile)),meshes);runtime.free();
},120000);

/** A free square room with the given blocked cells (cell centres); everything outside it is unknown. */
function room(blocked:Point2[]){
  const map=new OccupancyMap();
  for(let y=0;y<map.size;y++)for(let x=0;x<map.size;x++){const [cx,cy]=map.center(x,y);if(Math.abs(cx)<.6&&Math.abs(cy)<.6)map.evidence[y*map.size+x]=-1;}
  for(const p of blocked){const [x,y]=map.cell(p);map.evidence[y*map.size+x]=1;}
  return map;
}
const circlePlans=(map:OccupancyMap,start:Point2,goal:Point2)=>{try{map.plan(start,goal,.1);return true;}catch{return false;}};
// A wall of cells two cells east of the start: its edge is 7.5 cm from the start cell's centre.
const wall:Point2[]=[-.125,-.075,-.025,.025,.075,.125].map(y=>[.125,y]);

it('plans away from an obstacle behind where the circle refuses, and refuses a blocked turn',()=>{
  const map=room(wall),start:Point2=[.025,.025];
  expect(circlePlans(map,start,[-.325,.025])).toBe(false);
  const plan=planBodyRoute(map,start,Math.PI,[-.325,.025],outline);
  expect(plan.waypoints).toEqual([[-.325,.025].map(v=>expect.closeTo(v,9))]);
  expect(bodyRouteClearance(map,[start,...plan.waypoints],outline,Math.PI).clear).toBe(true);
  // Facing north, any turn sweeps the body into the wall behind: no route.
  expect(()=>planBodyRoute(map,start,Math.PI/2,[-.325,.025],outline)).toThrow(/No route with swept-body clearance/);
  // A goal round a corner: the route first walks away from the wall, then turns.
  const turned=planBodyRoute(map,start,Math.PI,[-.225,-.325],outline);
  expect(turned.waypoints.length).toBeGreaterThan(1);
  expect(turned.waypoints[0][0]).toBeLessThan(start[0]);
  expect(bodyRouteClearance(map,[start,...turned.waypoints],outline,Math.PI).clear).toBe(true);
  // An off-centre start keeps its exact heading and still plans.
  const off=planBodyRoute(map,[.01,.03],Math.PI,[-.325,.025],outline);
  expect(bodyRouteClearance(map,[[.01,.03],...off.waypoints],outline,Math.PI).clear).toBe(true);
  expect(()=>planBodyRoute(map,start,0,[.04,.04],outline)).toThrow(/same map cell/);
},60000);

it('watches live hits against the swept body of the remaining route',()=>{
  const pose={x:.025,y:.025,yaw:Math.PI},route:Point2[]=[[-.325,.025]];
  // 64 rays: ray 0 points along the heading (west), ray 32 behind (east).
  const ranges=(i:number,r:number)=>Array.from({length:64},(_,k)=>k===i?r:null);
  expect(bodyRouteHit(ranges(0,.2),pose,route,outline)).toBeDefined();
  // 7.5 cm behind is outside the tail plus margin (6.8 cm): the circle would flag it, the body does not.
  expect(bodyRouteHit(ranges(32,.075),pose,route,outline)).toBeUndefined();
  expect(bodyRouteHit(ranges(32,.06),pose,route,outline)).toBeDefined();
  // A hit beyond the goal is ignored.
  expect(bodyRouteHit(ranges(0,.5),pose,route,outline)).toBeUndefined();
});

const FIXTURES=[
  {id:'away-west',start:[.225,.025] as Point2,yaw:Math.PI,goal:[-.125,.025] as Point2,expected:'passed'},
  {id:'away-then-south',start:[.225,-.075] as Point2,yaw:Math.PI,goal:[-.075,-.325] as Point2,expected:'passed'},
  {id:'away-then-north',start:[.225,.025] as Point2,yaw:Math.PI,goal:[-.075,.325] as Point2,expected:'passed'},
  {id:'facing-north',start:[.225,.025] as Point2,yaw:Math.PI/2,goal:[-.125,.025] as Point2,expected:'refused'},
  {id:'away-west-blocked',start:[.225,.025] as Point2,yaw:Math.PI,goal:[-.125,.025] as Point2,expected:'blocked',
    obstacle:{position:[0,.025] as Point2,appearAtSeconds:1.5}},
  // Declared after fixture 5 failed (its block appeared touching the robot); supplementary, see the roadmap.
  {id:'away-west-blocked-early',start:[.225,.025] as Point2,yaw:Math.PI,goal:[-.125,.025] as Point2,expected:'blocked',
    obstacle:{position:[-.05,.025] as Point2,appearAtSeconds:.5}},
];

it.skipIf(!FULL)('plans and executes the declared C4 fixtures in the coupled simulation',async()=>{
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(o:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',o,[1,61])}))[session.outputNames[0]].data as Float32Array;
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
  try {
    // The reference walk's replay map, recorded as tests/robot-detour.test.ts records it.
    const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
    const walk=new WalkingTrial(sim,profile,infer,'walk');let state=walk.snapshot(),last=-Infinity;const sensors=[];
    while(true){
      if(state.time-last>=.2-1e-9){const scan=sampleSensor(levelLidarFrame(state.root.position,state.imu.orientation),'lidar',scene);
        sensors.push({...scan,simulationTime:state.time,placement:'level-root',mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});last=state.time;}
      if(state.walking.done)break;state=await walk.step();
    }
    const replay=replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors,samples:sensors.map(s=>({time:s.simulationTime}))});
    const map=routeMap(replay.map.evidence);
    const round=(v:number)=>+v.toFixed(6);
    const results=[];
    for(const f of FIXTURES){
      const circle=circlePlans(map,f.start,f.goal);
      let plan;try{plan=planBodyRoute(map,f.start,f.yaw,f.goal,outline);}catch(error){plan=null;var refusal=(error as Error).message;}
      const row:Record<string,unknown>={id:f.id,expected:f.expected,circlePlanned:circle,bodyPlanned:plan!==null,
        waypoints:plan?.waypoints.map(p=>p.map(round))??null,lengthMetres:plan?round(plan.lengthMetres):null,refusal:plan?null:refusal!};
      if(plan){
        sim.auditProhibitedContacts(true);
        const trial=new NavigationTrial(sim,profile,infer,{initial:{x:f.start[0],y:f.start[1],yaw:f.yaw,roll:0},replayRoute:bodyReplayRoute(plan),
          bodyOutline:outline,obstacle:f.obstacle});
        let s=trial.snapshot();while(!s.navigation.done)s=await trial.step();
        const nav=s.navigation,scene=sim.sceneContactEvidence(),block=sim.obstacleSubstepEvidence();
        Object.assign(row,{phase:nav.phase,elapsedSeconds:round(s.time),trueGoalErrorMetres:round(nav.replay!.trueGoalErrorMetres),
          goalHoldSeconds:round(nav.holdTime),sceneContact:scene,testBlockContactSubsteps:block.contactSubsteps,
          testBlockContactFrames:nav.replay!.obstacleTrial?.robotContactFrames??0,
          ...(f.obstacle?{insertionRootClearanceMetres:round(nav.replay!.insertionClearanceMetres!),
            insertionBodyClearanceMetres:round(nav.replay!.insertionBodyClearanceMetres!)}:{})});
        sim.auditProhibitedContacts(false);
      }
      results.push(row);
    }
    const record={format:'microduck-body-planner-fixtures',version:1,map:'reference walk replay map (as tests/robot-detour.test.ts)',
      margin:'C1 outline plus 2 cm',results};
    if(process.env.UPDATE_BODY_PLANNER_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1)+'\n');
    expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
    // Declared bar.
    const byId=Object.fromEntries(results.map(r=>[r.id,r as any]));
    for(const f of FIXTURES.slice(0,4))expect(byId[f.id].circlePlanned,f.id).toBe(false);
    for(const id of ['away-west','away-then-south','away-then-north']){
      const r=byId[id];
      expect(r.phase,id).toBe('passed');
      expect(r.goalHoldSeconds,id).toBeGreaterThanOrEqual(HOLD_SECONDS);
      expect(r.trueGoalErrorMetres,id).toBeLessThanOrEqual(WAYPOINT_TOLERANCE);
      expect(r.sceneContact.sceneContactSubsteps,id).toBe(0);
      expect(r.sceneContact.checkedSubsteps,id).toBe(Math.round(r.elapsedSeconds/sim.info.timestep));
    }
    expect(byId['facing-north'].bodyPlanned).toBe(false);
    // Fixture 5 missed C4's declared bar (the block appeared touching the robot under the root-distance guard alone).
    // With the body-aware insertion guard it is refused before the block appears.
    const late=byId['away-west-blocked'];
    expect([late.phase,late.testBlockContactSubsteps,late.testBlockContactFrames]).toEqual(['insertion-rejected',0,0]);
    expect(late.insertionRootClearanceMetres).toBeGreaterThanOrEqual(.09);
    expect(late.insertionBodyClearanceMetres).toBeLessThan(.02);
    const early=byId['away-west-blocked-early'];
    expect([early.phase,early.testBlockContactSubsteps,early.testBlockContactFrames]).toEqual(['blocked',0,0]);
  } finally {sim.free();await session.release();}
},900000);
