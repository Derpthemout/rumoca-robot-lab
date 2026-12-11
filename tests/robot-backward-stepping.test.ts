// Roadmap A2a: can the stepping gait step backward, and does stepping backward help strong backward pushes?
// The fast test checks VelStand v8's backward command deadband. The full-mode test records the development-grid
// exploration of command-steered backward stepping (UPDATE_A2A_FIXTURE=1 rewrites the record). The frozen A2 grid is not used.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {RecoveryEnvironment} from '../src/robotics/recovery-environment';
import {standingPose} from '../src/robotics/standing';
import {REFERENCE_POLICY_PATH,ReferenceGait} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_A2A_FIXTURE;
const fixture='docs/evidence/push-recovery/a2a-backward-command-dev.json';
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(n=>[n,readFileSync('public/robots/microduck-meshes/'+n)]));
let engine:Awaited<ReturnType<typeof createMuJoCo>>,session:InferenceSession;
const gait=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,61])}))[session.outputNames[0]].data as Float32Array;
beforeAll(async()=>{
  engine=await createMuJoCo();env.wasm.numThreads=1;
  session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
},60000);
afterAll(async()=>{await session?.release();});

it('walks VelStand v8 backward only past its command deadband',async()=>{
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {
    const travel=async(forward:number)=>{
      const g=new ReferenceGait(sim,profile,gait);const x0=g.snapshot().root.position[0];let s=g.snapshot();
      for(let i=0;i<150;i++)s=await g.step(i<25?0:forward,0);
      return s.root.position[0]-x0;
    };
    // 2.5 s of command after 0.5 s standing. The 2026-12-09 probe tried only -0.25 and -0.35.
    expect(Math.abs(await travel(-.36))).toBeLessThan(.01);
    expect(await travel(-.4)).toBeLessThan(-.2);
  } finally {sim.free();}
},60000);

/** Development grid: the A2 grid's headings offset by 11.25 degrees, speeds 0.475-0.775 m/s. */
const DEV={speeds:Array.from({length:7},(_,i)=>Math.round((.475+.05*i)*1000)/1000),headingsDeg:Array.from({length:16},(_,k)=>k*22.5+11.25)};
/** Push heading estimated from the trunk lean at the switch to stepping (gravity in the IMU frame). */
const leanHeading=(q:number[])=>{const [w,x,y,z]=q;return Math.atan2(-2*(w*x+z*y),2*(w*y-z*x));};
const VARIANTS=[{name:'zero command',magnitude:0,seconds:0},...[.4,.5,.6].map(m=>({name:`-${m} for 0.5 s`,magnitude:m,seconds:.5})),
  {name:'-0.5 for 1 s',magnitude:.5,seconds:1},{name:'-0.5 for the whole episode',magnitude:.5,seconds:Infinity}];

it.skipIf(!FULL)('records command-steered backward stepping on the development grid',async()=>{
  const pre=CoupledMicroduck.create(engine,profile,xml,meshes);const hold=pre.staticHoldTorques(standingPose(profile));pre.free();
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {
    const environment=new RecoveryEnvironment(sim,profile,hold.torques),results=[];
    for(const v of VARIANTS){
      environment.steppingCommand=v.magnitude===0?undefined:(state,atSwitch)=>
        Math.cos(leanHeading(atSwitch.imu.orientation))<-Math.SQRT1_2&&state.time-atSwitch.time<v.seconds-1e-9?{forward:-v.magnitude,yaw:0}:{forward:0,yaw:0};
      const boundary:Record<string,number|null>={};let clean=0,falls=0,limit=0;
      for(const h of DEV.headingsDeg){
        let up:number|null=null;
        for(const speed of DEV.speeds){
          const o=await environment.runStepping(0,gait,{speed,headingRad:h*Math.PI/180});
          const ok=o.success&&o.limitViolationSteps===0;clean+=+ok;falls+=+o.fallen;limit+=+(o.limitViolationSteps>0);
          if(ok&&up===(speed===DEV.speeds[0]?null:Math.round((speed-.05)*1000)/1000))up=speed;
        }
        boundary[h.toFixed(2)]=up;
      }
      results.push({...v,seconds:Number.isFinite(v.seconds)?v.seconds:null,clean,episodes:DEV.speeds.length*DEV.headingsDeg.length,falls,limitViolationEpisodes:limit,cleanBoundaryByHeading:boundary});
    }
    environment.steppingCommand=undefined;
    const record={format:'microduck-a2a-backward-command-dev',version:1,policy:REFERENCE_POLICY_PATH,grid:DEV,
      steer:'command forward = -magnitude while the lean heading at the switch is within 45 degrees of straight back',results};
    if(process.env.UPDATE_A2A_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1)+'\n');
    expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));
  } finally {sim.free();}
},3600000);
