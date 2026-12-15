// Roadmap E5: Go1 on terrain. Criteria: docs/plans/robot-lab-roadmap.md, "E5 thresholds". The full-mode tests write and
// check docs/evidence/go1-terrain/ (UPDATE_GO1_TERRAIN_DEV=1: standing, walking and development pushes;
// UPDATE_GO1_TERRAIN_HELD_OUT=1: held-out pushes).
import {existsSync,readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {GO1_LEGS,GO1_MESHES,GO1_POLICY,GO1_POLICY_PATH,GO1_XML_FILES,createGo1,go1HomePose,go1SceneXml,type Go1Xml} from '../src/robotics/go1';
import {GO1_PUSH} from '../src/robotics/go1-push';
import {GO1_TERRAIN_BARS,GO1_TERRAINS,go1TerrainPushes,go1TerrainStand,go1TerrainWalk} from '../src/robotics/go1-terrain';
import {FLAT,groundHeight,groundNormal} from '../src/robotics/terrain';

const DEV=!!process.env.UPDATE_GO1_TERRAIN_DEV,HELD_OUT=!!process.env.UPDATE_GO1_TERRAIN_HELD_OUT;
const FULL=import.meta.env.MODE==='full'||DEV||HELD_OUT;
const dir='public/robots/go1/',out='docs/evidence/go1-terrain/';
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

it('keeps the flat scene unchanged and places Go1 1 mm above each terrain, rotated to slopes',()=>{
  expect(go1SceneXml(files,FLAT)).toBe(go1SceneXml(files));
  for(const [name,terrain] of Object.entries(GO1_TERRAINS)){
    const robot=createGo1(engine,files,meshes,terrain);
    try {
      const state=robot.resetSupported(home),n=groundNormal(terrain);
      const feet=robot.frames([],[...GO1_LEGS]).map(f=>f.position);
      const gaps=feet.map(c=>(terrain.kind==='slope'?n[0]*c[0]+n[1]*c[1]+n[2]*c[2]:c[2]-groundHeight(terrain,c[0],c[1]))-.023);
      expect(Math.min(...gaps),name).toBeCloseTo(.001,9);
      expect(Math.max(...gaps),name).toBeLessThan(.01);
      const [w,x,y,z]=state.root.quaternion,up=[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)];
      expect(up[0]*n[0]+up[1]*n[1]+up[2]*n[2],name).toBeCloseTo(1,12);
      // The step edge lies ahead of the front feet.
      if(terrain.kind==='step')expect(Math.max(...feet.map(f=>f[0]))+.023,name).toBeLessThan(terrain.edgeMetres-.03);
    } finally {robot.free();}
  }
},60000);

async function terrainRecord(kind:'development'|'held-out'){
  const seeds=kind==='development'?GO1_PUSH.developmentSeeds:GO1_PUSH.heldOutSeeds,terrains=[];
  for(const [name,terrain] of Object.entries(GO1_TERRAINS)){
    const robot=createGo1(engine,files,meshes,terrain);
    try {
      const movement=kind==='development'?{stand:await go1TerrainStand(robot,home,infer),walk:await go1TerrainWalk(robot,home,infer)}:{};
      const pushes=await go1TerrainPushes(robot,home,infer,seeds.first,seeds.count);
      terrains.push({name,terrain,...movement,pushes:{meetsBar:pushes.meetsBar,summary:pushes.summary,episodes:pushes.episodes}});
    } finally {robot.free();}
  }
  return {format:'go1-terrain-record',version:1,bars:GO1_TERRAIN_BARS,pushContract:GO1_PUSH,set:kind,seeds,terrains};
}
const check=(path:string,value:unknown,update:boolean)=>{
  if(update)writeFileSync(path,JSON.stringify(value,null,1)+'\n');
  expect(JSON.parse(JSON.stringify(value))).toEqual(JSON.parse(readFileSync(path,'utf8')));
};

it.skipIf(!FULL||HELD_OUT)('records standing, walking and development pushes on every terrain',async()=>{
  check(out+'development.json',await terrainRecord('development'),DEV);
},3600000);

it.skipIf(!FULL||DEV||(!HELD_OUT&&!existsSync(out+'held-out.json')))('records held-out pushes on every terrain',async()=>{
  check(out+'held-out.json',await terrainRecord('held-out'),HELD_OUT);
},3600000);
