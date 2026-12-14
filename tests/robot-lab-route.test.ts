// Roadmap C5: the lab's route preview with a chosen start pose and the body-planner fallback. Criteria:
// docs/plans/robot-lab-roadmap.md, "C5 thresholds". The committed reference walk trace and the Node reference
// (docs/evidence/body-planner/) are rewritten with UPDATE_LAB_ROUTE_FIXTURE=1; the Edge check compares against them.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import initRumoca,* as rumoca from '@cognipilot/rumoca';
import {beforeAll,expect,it} from 'vitest';
import {bodyOutline,type BodyOutline,type Point2} from '../src/robotics/body-outline';
import {labRouteTrialOptions,planLabRoute,type LabRouteStart} from '../src/robotics/body-planner';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {labBoxes} from '../src/robotics/lab-scene';
import {replayLidarTrace} from '../src/robotics/lidar-replay';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {HOLD_SECONDS,NavigationTrial,WAYPOINT_TOLERANCE} from '../src/robotics/navigation';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {REFERENCE_POLICY_PATH,ReferenceGait,WalkingTrial} from '../src/robotics/walking';

const UPDATE=!!process.env.UPDATE_LAB_ROUTE_FIXTURE,FULL=import.meta.env.MODE==='full'||UPDATE;
const tracePath='docs/evidence/body-planner/reference-walk-trace.json',referencePath='docs/evidence/body-planner/lab-reference.json';
export const LAB_ROUTES:{id:string;start:LabRouteStart;goal:Point2;radius:number;expectedPlanner:'circle'|'body'}[]=[
  {id:'away-west',start:{at:'chosen',x:.225,y:.025,yaw:Math.PI},goal:[-.125,.025],radius:.1,expectedPlanner:'body'},
  {id:'away-then-south',start:{at:'chosen',x:.225,y:-.075,yaw:Math.PI},goal:[-.075,-.325],radius:.1,expectedPlanner:'body'},
  {id:'open-floor',start:{at:'chosen',x:.025,y:.025,yaw:0},goal:[-.225,.025],radius:.1,expectedPlanner:'circle'},
];
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^\uFEFF/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,new Uint8Array(readFileSync('public/robots/microduck-meshes/'+name))]));
let outline:BodyOutline;
beforeAll(async()=>{
  await initRumoca({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  const runtime=new RobotRuntime(rumoca,profile);
  outline=bodyOutline(profile,runtime.framesFor(ReferenceGait.pose(profile)),meshes);runtime.free();
},120000);
const round=(v:number)=>+v.toFixed(6);
const plans=()=>{
  const replay=replayLidarTrace(JSON.parse(readFileSync(tracePath,'utf8')));
  return LAB_ROUTES.map(r=>({id:r.id,...planLabRoute(replay,r.start,r.goal,r.radius,outline)}));
};

it('plans the declared lab routes from the committed trace: body planner where the circle refuses',()=>{
  const reference=JSON.parse(readFileSync(referencePath,'utf8'));
  const c4=JSON.parse(readFileSync('docs/evidence/body-planner/fixtures.json','utf8')).results;
  for(const [i,lab] of plans().entries()){
    expect(lab.planner,lab.id).toBe(LAB_ROUTES[i].expectedPlanner);
    expect(JSON.parse(JSON.stringify({planner:lab.planner,route:lab.route,initial:lab.initial,circleRefusal:lab.circleRefusal}))).toEqual(reference.routes[i].plan);
    if(lab.planner==='body'){
      expect(lab.circleRefusal).toMatch(/clearance/);
      // The same waypoints as C4's fixtures on the live-recorded map.
      expect(lab.route.points.slice(1).map(p=>p.map(round))).toEqual(c4.find((r:{id:string})=>r.id===lab.id).waypoints);
    }
  }
},60000);

it.skipIf(!FULL)('records the reference walk trace and runs the lab routes in the coupled simulation',async()=>{
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(o:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',o,[1,61])}))[session.outputNames[0]].data as Float32Array;
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
  try {
    // The reference walk, recorded as tests/robot-detour.test.ts records it.
    const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
    const walk=new WalkingTrial(sim,profile,infer,'walk');let state=walk.snapshot(),last=-Infinity;const sensors=[];
    while(true){
      if(state.time-last>=.2-1e-9){const scan=sampleSensor(levelLidarFrame(state.root.position,state.imu.orientation),'lidar',scene);
        sensors.push({...scan,simulationTime:state.time,placement:'level-root',mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});last=state.time;}
      if(state.walking.done)break;state=await walk.step();
    }
    const trace={format:'microduck-coupled-trace',version:1,source:'simulation',
      recording:{note:'Reference walk with the lab boxes, recorded by tests/robot-lab-route.test.ts with UPDATE_LAB_ROUTE_FIXTURE=1'},
      sensors,samples:sensors.map(s=>({time:s.simulationTime}))};
    if(UPDATE)writeFileSync(tracePath,JSON.stringify(trace)+'\n');
    expect(JSON.parse(JSON.stringify(trace))).toEqual(JSON.parse(readFileSync(tracePath,'utf8')));
    const routes=[];
    for(const lab of plans()){
      const trial=new NavigationTrial(sim,profile,infer,labRouteTrialOptions(lab,outline));
      let s=trial.snapshot();while(!s.navigation.done)s=await trial.step();
      const nav=s.navigation;
      routes.push({id:lab.id,plan:{planner:lab.planner,route:lab.route,initial:lab.initial,circleRefusal:lab.circleRefusal},
        execution:{phase:nav.phase,elapsedSeconds:s.time,trueGoalErrorMetres:nav.replay!.trueGoalErrorMetres,holdSeconds:nav.holdTime,
          sceneContactSubsteps:nav.replay!.sceneContactSubsteps,finalRoot:[...s.root.position]}});
    }
    const record={format:'microduck-lab-route-reference',version:1,trace:tracePath,routes};
    if(UPDATE)writeFileSync(referencePath,JSON.stringify(record,null,1)+'\n');
    expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(referencePath,'utf8')));
    for(const r of routes){
      expect(r.execution.phase,r.id).toBe('passed');
      expect(r.execution.sceneContactSubsteps,r.id).toBe(0);
      expect(r.execution.trueGoalErrorMetres,r.id).toBeLessThanOrEqual(WAYPOINT_TOLERANCE);
      expect(r.execution.holdSeconds,r.id).toBeGreaterThanOrEqual(HOLD_SECONDS);
    }
  } finally {sim.free();await session.release();}
},900000);
