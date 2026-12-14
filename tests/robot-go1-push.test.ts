// Roadmap E4: seeded pushes on Go1 under Playground's joystick policy. Criteria: docs/plans/robot-lab-roadmap.md,
// "E4 thresholds". The full-mode tests write and check the records in docs/evidence/go1-push/
// (UPDATE_GO1_PUSH_DEV=1 for the development record, UPDATE_GO1_PUSH_HELD_OUT=1 for the held-out one).
import {existsSync,readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {GO1_MESHES,GO1_POLICY,GO1_POLICY_PATH,GO1_XML_FILES,createGo1,go1HomePose,type Go1Xml} from '../src/robotics/go1';
import {GO1_PUSH,go1PushForSeed,go1PushRecord,runGo1Push} from '../src/robotics/go1-push';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_GO1_PUSH_DEV||!!process.env.UPDATE_GO1_PUSH_HELD_OUT;
const dir='public/robots/go1/';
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

it('draws seeded pushes inside the declared ranges, with disjoint development and held-out seeds',()=>{
  const d=GO1_PUSH.developmentSeeds,h=GO1_PUSH.heldOutSeeds;
  expect(d.first+d.count<=h.first||h.first+h.count<=d.first).toBe(true);
  for(let seed=h.first;seed<h.first+h.count;seed++){
    const p=go1PushForSeed(seed,GO1_PUSH.contractRange);
    expect(p).toEqual(go1PushForSeed(seed,GO1_PUSH.contractRange));
    expect(p.speed).toBeGreaterThanOrEqual(.5);expect(p.speed).toBeLessThanOrEqual(2.5);
    expect(p.headingRad).toBeGreaterThanOrEqual(0);expect(p.headingRad).toBeLessThan(2*Math.PI);
  }
  expect(()=>go1PushForSeed(-1,GO1_PUSH.contractRange)).toThrow(/whole numbers/);
});

it('settles without a push, repeats a pushed episode exactly, and reports a fall',async()=>{
  const robot=createGo1(engine,files,meshes);
  try {
    const still=await runGo1Push(robot,home,infer,0,{speed:0,headingRad:0});
    expect([still.success,still.fallen,still.limitViolationSteps,still.steps]).toEqual([true,false,0,200]);
    const push=go1PushForSeed(GO1_PUSH.developmentSeeds.first,GO1_PUSH.contractRange);
    const a=await runGo1Push(robot,home,infer,1,push),b=await runGo1Push(robot,home,infer,1,push);
    expect(b).toEqual(a);
    // From the development probe: a 4 m/s push straight ahead falls.
    const fall=await runGo1Push(robot,home,infer,2,{speed:4,headingRad:0});
    expect(fall.fallen).toBe(true);expect(fall.success).toBe(false);expect(fall.steps).toBeLessThan(200);
    await expect(runGo1Push(robot,home,infer,0,{speed:6,headingRad:0})).rejects.toThrow(/0 to 5 m\/s/);
  } finally {robot.free();}
},120000);

async function record(kind:'development'|'held-out'){
  const seeds=kind==='development'?GO1_PUSH.developmentSeeds:GO1_PUSH.heldOutSeeds,robot=createGo1(engine,files,meshes);
  try {
    return {contract:await go1PushRecord(robot,home,infer,seeds.first,seeds.count,'contract'),
      stress:await go1PushRecord(robot,home,infer,seeds.first,seeds.count,'stress')};
  } finally {robot.free();}
}
const check=(path:string,value:unknown,update:boolean)=>{
  if(update)writeFileSync(path,JSON.stringify(value,null,1)+'\n');
  expect(JSON.parse(JSON.stringify(value))).toEqual(JSON.parse(readFileSync(path,'utf8')));
};

it.skipIf(!FULL)('records the development seeds',async()=>{
  check('docs/evidence/go1-push/development.json',await record('development'),!!process.env.UPDATE_GO1_PUSH_DEV);
},600000);

it.skipIf(!FULL||(!existsSync('docs/evidence/go1-push/held-out.json')&&!process.env.UPDATE_GO1_PUSH_HELD_OUT))('records the held-out seeds against the declared bar',async()=>{
  const r=await record('held-out');
  check('docs/evidence/go1-push/held-out.json',r,!!process.env.UPDATE_GO1_PUSH_HELD_OUT);
  expect(r.contract.summary.successes).toBeGreaterThanOrEqual(95);
  expect(r.contract.summary.limitViolationSteps).toBe(0);
},600000);
