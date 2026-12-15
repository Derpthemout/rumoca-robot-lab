// Roadmap E6: Go1 follows planned routes on a replay map of the Go1-scale lab. Criteria: docs/plans/robot-lab-roadmap.md,
// "E6 thresholds". The full-mode test writes and checks docs/evidence/go1-route/fixtures.json (UPDATE_GO1_ROUTE=1).
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {GO1_LAB_BOXES,GO1_LAB_PREFIX,GO1_MESHES,GO1_POLICY,GO1_POLICY_PATH,GO1_XML_FILES,createGo1,go1HomePose,go1SceneXml,type Go1Xml} from '../src/robotics/go1';
import {GO1_ROUTE,go1RouteRecord} from '../src/robotics/go1-route';

const UPDATE=!!process.env.UPDATE_GO1_ROUTE,FULL=import.meta.env.MODE==='full'||UPDATE;
const dir='public/robots/go1/',file='docs/evidence/go1-route/fixtures.json';
const files=Object.fromEntries(GO1_XML_FILES.map(f=>[f,readFileSync(dir+f,'utf8')])) as Go1Xml;
const meshes=new Map(GO1_MESHES.map(name=>[name,new Uint8Array(readFileSync(dir+'assets/'+name))]));
const home=go1HomePose(files);
let engine:Awaited<ReturnType<typeof createMuJoCo>>,policy:InferenceSession;
const infer=async(o:Float32Array)=>(await policy.run({[GO1_POLICY.input]:new Tensor('float32',o,[1,GO1_POLICY.observationSize])}))[GO1_POLICY.output].data as Float32Array;
beforeAll(async()=>{
  engine=await createMuJoCo();env.wasm.numThreads=1;
  policy=await InferenceSession.create(new Uint8Array(readFileSync('public/'+GO1_POLICY_PATH)),{executionProviders:['wasm']});
},60000);
afterAll(async()=>{await policy?.release();});

it('adds the scaled lab boxes and measures body clearance to them',()=>{
  expect(GO1_LAB_BOXES.map(b=>b.name)).toEqual(['block_a','block_b','north_wall','west_wall','east_wall','south_wall']);
  [...GO1_LAB_BOXES[0].size,...GO1_LAB_BOXES[0].center].forEach((v,i)=>expect(v).toBeCloseTo([.45,.6,.72,1.2,0,.36][i],12));
  expect(go1SceneXml(files,undefined,false)).toBe(go1SceneXml(files));
  const robot=createGo1(engine,files,meshes,undefined,true);
  try {
    const state=robot.resetSupported(home);
    // At the start pose the nearest box is block A, its face 0.975 m ahead of the root.
    const clearance=robot.clearanceTo(GO1_LAB_PREFIX);
    expect(clearance).toBeGreaterThan(.6);expect(clearance).toBeLessThan(.8);
    // Placed against block A's face, Go1's head overlaps it.
    robot.pose([.8,0,state.root.position[2]],[1,0,0,0],home);
    expect(robot.clearanceTo(GO1_LAB_PREFIX)).toBeLessThanOrEqual(0);
  } finally {robot.free();}
},60000);

it.skipIf(!FULL)('follows the fixture routes on the replay map',async()=>{
  const robot=createGo1(engine,files,meshes,undefined,true);
  try {
    const record=await go1RouteRecord(robot,home,infer);
    if(UPDATE)writeFileSync(file,JSON.stringify(record,null,1)+'\n');
    expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(file,'utf8')));
    expect(record.map.trackingStatus).toBe('tracking');
    for(const r of record.routes){
      expect(r.phase,r.id).toBe('passed');
      expect(r.sceneContactSteps,r.id).toBe(0);
      expect(r.trueGoalErrorMetres,r.id).toBeLessThanOrEqual(GO1_ROUTE.goalToleranceMetres);
    }
  } finally {robot.free();}
},1800000);
