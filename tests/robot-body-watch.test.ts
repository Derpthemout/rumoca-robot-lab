// Roadmap C4b: the body-shaped obstacle watch on seeded test-block insertions along C4's body-planned routes.
// Criteria: docs/plans/robot-lab-roadmap.md, "C4b thresholds". Full mode writes and checks docs/evidence/body-watch/
// (UPDATE_BODY_WATCH_DEV=1 for the development record, UPDATE_BODY_WATCH_HELD_OUT=1 for the held-out one).
import {existsSync,readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import initRumoca,* as rumoca from '@cognipilot/rumoca';
import {expect,it} from 'vitest';
import {bodyOutline,type Point2} from '../src/robotics/body-outline';
import {bodyReplayRoute,planBodyRoute} from '../src/robotics/body-planner';
import {BODY_WATCH,bodyWatchCase,pointAlong,progressAlong} from '../src/robotics/body-watch';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {labBoxes} from '../src/robotics/lab-scene';
import {replayLidarTrace} from '../src/robotics/lidar-replay';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {NavigationTrial} from '../src/robotics/navigation';
import {routeMap} from '../src/robotics/route';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {REFERENCE_POLICY_PATH,ReferenceGait,WalkingTrial} from '../src/robotics/walking';

const UPDATE_DEV=!!process.env.UPDATE_BODY_WATCH_DEV,UPDATE_HELD_OUT=!!process.env.UPDATE_BODY_WATCH_HELD_OUT;
const FULL=import.meta.env.MODE==='full'||UPDATE_DEV||UPDATE_HELD_OUT;
// C4's passing fixtures (tests/robot-body-planner.test.ts).
const ROUTES=[
  {id:'away-west',start:[.225,.025] as Point2,yaw:Math.PI,goal:[-.125,.025] as Point2},
  {id:'away-then-south',start:[.225,-.075] as Point2,yaw:Math.PI,goal:[-.075,-.325] as Point2},
  {id:'away-then-north',start:[.225,.025] as Point2,yaw:Math.PI,goal:[-.075,.325] as Point2},
];

it('draws seeded insertions on the second half of a route, within 4 cm of it, early in the walk',()=>{
  const routes:Point2[][]=[[[0,0],[.4,0]],[[0,0],[0,.2],[.3,.2]]];
  const counts=[0,0];
  for(let seed=0;seed<500;seed++){
    const c=bodyWatchCase(seed,routes);
    expect(c).toEqual(bodyWatchCase(seed,routes));
    counts[c.route]++;
    expect(c.appearAtSeconds).toBeGreaterThanOrEqual(.3);expect(c.appearAtSeconds).toBeLessThanOrEqual(.8);
    const total=c.route===0?.4:.5;
    expect(c.routeDistanceMetres).toBeGreaterThanOrEqual(.5*total-1e-12);expect(c.routeDistanceMetres).toBeLessThanOrEqual(total+1e-12);
    expect(Math.abs(c.sidewaysMetres)).toBeLessThanOrEqual(.04);
    expect(progressAlong(routes[c.route],c.position)).toBeCloseTo(c.routeDistanceMetres,9);
  }
  expect(Math.min(...counts)).toBeGreaterThan(200);
  expect(pointAlong([[0,0],[0,.2],[.3,.2]],.3)).toEqual({point:[expect.closeTo(.1,12),expect.closeTo(.2,12)],direction:[1,0]});
  const d=BODY_WATCH.developmentSeeds,h=BODY_WATCH.heldOutSeeds;
  expect(d.first+d.count<=h.first).toBe(true);
  expect(()=>bodyWatchCase(-1,routes)).toThrow(/whole numbers/);
});

it.skipIf(!FULL)('runs the seeded insertions in the coupled simulation',async()=>{
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^\uFEFF/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,new Uint8Array(readFileSync('public/robots/microduck-meshes/'+name))]));
  await initRumoca({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  const runtime=new RobotRuntime(rumoca,profile);
  const outline=bodyOutline(profile,runtime.framesFor(ReferenceGait.pose(profile)),meshes);runtime.free();
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(o:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',o,[1,61])}))[session.outputNames[0]].data as Float32Array;
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
  try {
    const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
    const walk=new WalkingTrial(sim,profile,infer,'walk');let state=walk.snapshot(),last=-Infinity;const sensors=[];
    while(true){
      if(state.time-last>=.2-1e-9){const scan=sampleSensor(levelLidarFrame(state.root.position,state.imu.orientation),'lidar',scene);
        sensors.push({...scan,simulationTime:state.time,placement:'level-root',mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});last=state.time;}
      if(state.walking.done)break;state=await walk.step();
    }
    const replay=replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors,samples:sensors.map(s=>({time:s.simulationTime}))});
    const map=routeMap(replay.map.evidence);
    const plans=ROUTES.map(r=>planBodyRoute(map,r.start,r.yaw,r.goal,outline));
    const polylines=plans.map(p=>[p.start,...p.waypoints]);
    const round=(v:number)=>+v.toFixed(6);
    const run=async(first:number,count:number)=>{
      const episodes:{seed:number;route:string;appearAtSeconds:number;position:number[];blockRouteDistanceMetres:number;sidewaysMetres:number;
        phase:string;elapsedSeconds:number;insertionRootClearanceMetres:number|null;insertionBodyClearanceMetres:number|null;
        robotRouteDistanceAtInsertionMetres:number|null;testBlockContactFrames:number;testBlockContactSubsteps:number;
        minimumRootClearanceMetres:number|null;sceneContact:{checkedSubsteps:number;sceneContactSubsteps:number}}[]=[];
      for(let seed=first;seed<first+count;seed++){
        const c=bodyWatchCase(seed,polylines),r=ROUTES[c.route];
        sim.auditProhibitedContacts(true);
        const trial=new NavigationTrial(sim,profile,infer,{initial:{x:r.start[0],y:r.start[1],yaw:r.yaw,roll:0},
          replayRoute:bodyReplayRoute(plans[c.route]),bodyOutline:outline,obstacle:{position:c.position,appearAtSeconds:c.appearAtSeconds}});
        let s=trial.snapshot(),rootAtInsertion:Point2|null=null;
        while(!s.navigation.done){s=await trial.step();if(!rootAtInsertion&&s.testObstacle)rootAtInsertion=[s.root.position[0],s.root.position[1]];}
        const nav=s.navigation,replayState=nav.replay!,sceneContact=sim.sceneContactEvidence();
        sim.auditProhibitedContacts(false);
        episodes.push({seed,route:r.id,appearAtSeconds:round(c.appearAtSeconds),position:c.position.map(round),
          blockRouteDistanceMetres:round(c.routeDistanceMetres),sidewaysMetres:round(c.sidewaysMetres),
          phase:nav.phase,elapsedSeconds:round(s.time),
          insertionRootClearanceMetres:replayState.insertionClearanceMetres===undefined?null:round(replayState.insertionClearanceMetres),
          insertionBodyClearanceMetres:replayState.insertionBodyClearanceMetres===undefined?null:round(replayState.insertionBodyClearanceMetres),
          robotRouteDistanceAtInsertionMetres:rootAtInsertion?round(progressAlong(polylines[c.route],rootAtInsertion)):null,
          testBlockContactFrames:replayState.obstacleTrial?.robotContactFrames??0,testBlockContactSubsteps:sim.obstacleSubstepEvidence().contactSubsteps,
          minimumRootClearanceMetres:replayState.obstacleTrial?round(replayState.obstacleTrial.minimumRootClearanceMetres):null,
          sceneContact});
      }
      const accepted=episodes.filter(e=>e.phase!=='insertion-rejected');
      return {format:BODY_WATCH.format,version:1,contract:BODY_WATCH,seeds:{first,count},routes:ROUTES.map((r,i)=>({...r,waypoints:plans[i].waypoints.map(p=>p.map(round))})),
        summary:{accepted:accepted.length,refused:episodes.length-accepted.length,
          blocked:accepted.filter(e=>e.phase==='blocked').length,
          phases:Object.fromEntries([...new Set(episodes.map(e=>e.phase))].sort().map(p=>[p,episodes.filter(e=>e.phase===p).length])),
          testBlockContactEpisodes:episodes.filter(e=>e.testBlockContactFrames||e.testBlockContactSubsteps).length,
          sceneContactEpisodes:episodes.filter(e=>e.sceneContact.sceneContactSubsteps).length,
          blockBehindRobotAtInsertion:accepted.filter(e=>e.robotRouteDistanceAtInsertionMetres!==null&&e.blockRouteDistanceMetres<=e.robotRouteDistanceAtInsertionMetres).length,
          minimumRootClearanceMetres:Math.min(...accepted.map(e=>e.minimumRootClearanceMetres??Infinity))},
        episodes};
    };
    const check=(path:string,value:unknown,update:boolean)=>{
      if(update)writeFileSync(path,JSON.stringify(value,null,1)+'\n');
      expect(JSON.parse(JSON.stringify(value))).toEqual(JSON.parse(readFileSync(path,'utf8')));
    };
    const dev=BODY_WATCH.developmentSeeds;
    check('docs/evidence/body-watch/development.json',await run(dev.first,dev.count),UPDATE_DEV);
    const heldOutPath='docs/evidence/body-watch/held-out.json';
    if(UPDATE_HELD_OUT||existsSync(heldOutPath)){
      const h=BODY_WATCH.heldOutSeeds,record=await run(h.first,h.count);
      check(heldOutPath,record,UPDATE_HELD_OUT);
      // Declared bar.
      const s=record.summary;
      expect(s.accepted).toBeGreaterThan(0);
      expect(s.blocked).toBe(s.accepted);
      expect([s.testBlockContactEpisodes,s.sceneContactEpisodes,s.blockBehindRobotAtInsertion]).toEqual([0,0,0]);
    }
  } finally {sim.free();await session.release();}
},1800000);
