// Roadmap B1: verified scan-matched loop closure on LiDAR replay maps.
// UPDATE_LOOP_TRACE=1 re-records the walking traces from the coupled simulation (about a minute);
// UPDATE_LOOP_FIXTURE=1 rewrites the evaluation record.
import {readFileSync,writeFileSync} from 'node:fs';
import {describe,expect,it} from 'vitest';
import {STRESS_CONDITIONS,stressPerturbation} from '../src/robotics/lidar-replay-stress';
import {alignScan,closeReplayLoops,LOOP_CLOSURE,optimizePoseGraph,relative,compose} from '../src/robotics/loop-closure';
import type {Point2} from '../src/robotics/mapping';

const dir='docs/evidence/loop-closure/';
const TRACES={'wide-loop':{forward:.35,yaw:-.3},'tight-loop':{forward:.35,yaw:-.5},'straight-walk':{forward:.35,yaw:0}} as const;
type TraceName=keyof typeof TRACES;
const read=(name:TraceName)=>JSON.parse(readFileSync(`${dir}${name}.json`,'utf8'));
/** Frozen stress seeds, disjoint from the development seeds 1-5 used while building the checks. */
const STRESS_SEEDS=Array.from({length:20},(_,i)=>100+i);
// Roadmap F2: `npm run test:robot` checks two frozen stress seeds against the record; `test:robot:full` runs all.
const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_LOOP_FIXTURE;
const seeds=FULL?STRESS_SEEDS:STRESS_SEEDS.slice(0,2);

it.runIf(process.env.UPDATE_LOOP_TRACE)('records the walking LiDAR traces from the coupled simulation',async()=>{
  const {default:createMuJoCo}=await import('@mujoco/mujoco');
  const {env,InferenceSession,Tensor}=await import('onnxruntime-web');
  const {BoxGeometry,Mesh,MeshBasicMaterial}=await import('three');
  const {CoupledMicroduck,meshFiles}=await import('../src/robotics/coupled');
  const {labBoxes}=await import('../src/robotics/lab-scene');
  const {validateProfile}=await import('../src/robotics/model');
  const {levelLidarFrame,sampleSensor}=await import('../src/robotics/sensors');
  const {readOrientation}=await import('../src/robotics/standing');
  const {REFERENCE_POLICY_PATH,ReferenceGait}=await import('../src/robotics/walking');
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();env.wasm.numThreads=1;
  const policy=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(o:Float32Array)=>(await policy.run({[policy.inputNames[0]]:new Tensor('float32',o,[1,61])}))[policy.outputNames[0]].data as Float32Array;
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
  const scene=labBoxes.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
  for(const [name,command] of Object.entries(TRACES)){
    // Start west of the blocks, facing +x; walk until one full turn (or 0.8 m straight), then stop and settle.
    const gait=new ReferenceGait(sim,profile,infer,{x:-.1,y:.15,yaw:0,roll:0} as never);
    let s=gait.snapshot(),last=-Infinity,turned=0,previous=0;const sensors=[],samples=[];
    for(let i=0;i<3000;i++){
      samples.push({time:s.time});
      if(s.time-last>=.1-1e-9){
        const {points:_,...scan}=sampleSensor(levelLidarFrame(s.root.position,s.imu.orientation),'lidar',scene);
        sensors.push({...scan,simulationTime:s.time,placement:'level-root',mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});
        last=s.time;
      }
      const [w,x,y,z]=s.imu.orientation,yaw=Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));
      turned+=Math.atan2(Math.sin(yaw-previous),Math.cos(yaw-previous));previous=yaw;
      const walking=s.time>=.45&&(command.yaw===0?s.root.position[0]<.2:Math.abs(turned)<2*Math.PI-.05);
      if(s.time>1&&!walking&&Math.hypot(...s.root.linearVelocity)<.03)break;
      s=await gait.step(walking?command.forward:0,walking?command.yaw:0);
      expect(readOrientation(s).tilt).toBeLessThan(Math.PI/4);
    }
    writeFileSync(`${dir}${name}.json`,JSON.stringify({format:'microduck-coupled-trace',version:1,source:'simulation',
      recording:{start:{x:-.1,y:.15,yaw:0},command,lidarHz:10,note:'Recorded by tests/robot-loop-closure.test.ts with UPDATE_LOOP_TRACE=1'},sensors,samples}));
  }
  sim.free();await policy.release();
},600000);

describe('loop closure (roadmap B1)',()=>{
  it('aligns scans and optimizes a pose graph on analytic fixtures',()=>{
    // Square room points seen from the origin, matched from an offset guess.
    const room:Point2[]=[];for(let i=0;i<128;i++){const a=2*Math.PI*i/128,dx=Math.cos(a),dy=Math.sin(a);
      const t=Math.min(...[[1,0],[-.8,0],[0,.6],[0,-.9]].flatMap(([wx,wy])=>wx?[(wx>0?1:-.8)/dx]:[(wy>0?.6:-.9)/dy]).filter(v=>v>0));room.push([t*dx,t*dy]);}
    const fit=alignScan(room,room,{x:.03,y:-.02,yaw:.04})!;
    expect(Math.hypot(fit.pose.x,fit.pose.y)).toBeLessThan(1e-3);expect(Math.abs(fit.pose.yaw)).toBeLessThan(1e-3);
    // A square loop with drifted odometry: the loop edge pulls the last node back to the first.
    const truth=[{x:0,y:0,yaw:0},{x:1,y:0,yaw:Math.PI/2},{x:1,y:1,yaw:Math.PI},{x:0,y:1,yaw:-Math.PI/2},{x:0,y:0,yaw:0}];
    const odo=truth.slice(1).map((p,i)=>{const r=relative(truth[i],p);return {...r,x:r.x*1.05,yaw:r.yaw+.02};});
    const initial=[truth[0]];for(const r of odo)initial.push(compose(initial.at(-1)!,r));
    const edges=odo.map((measured,i)=>({from:i,to:i+1,measured}));
    const solved=optimizePoseGraph(initial,[...edges,{from:0,to:4,measured:{x:0,y:0,yaw:0}}]);
    expect(Math.hypot(solved[4].x,solved[4].y)).toBeLessThan(Math.hypot(initial[4].x,initial[4].y)/3);
    expect(optimizePoseGraph(initial,edges)).toEqual(initial.map(p=>expect.objectContaining({x:expect.closeTo(p.x,9),y:expect.closeTo(p.y,9)})));
  });

  it('closes the recorded loops, rejects nothing falsely under stress and reproduces the frozen record',()=>{
    const runs=(Object.keys(TRACES) as TraceName[]).map(name=>{
      const trace=read(name),report=closeReplayLoops(trace);
      expect(closeReplayLoops(trace)).toEqual(report);
      const stress=STRESS_CONDITIONS.slice(1).flatMap(condition=>seeds.map(seed=>{
        // As in the replay stress test, the anchoring first scan stays as recorded.
        let first=true;const perturb=stressPerturbation(condition,seed);
        const r=closeReplayLoops(trace,scan=>first?(first=false,scan):perturb(scan));
        return {condition:condition.name,seed,scans:r.scans,trackingLost:r.trackingLoss!==null,attempts:r.attempts.length,accepted:r.accepted,falseClosures:r.falseClosures,
          finalOdometryMetres:r.final?.odometry.metres??null,finalClosedMetres:r.final?.closed.metres??null};
      }));
      const verdicts:Record<string,number>={};for(const a of report.attempts)verdicts[a.verdict]=(verdicts[a.verdict]??0)+1;
      return {name,recording:trace.recording,scans:report.scans,keyframes:report.keyframes,verdicts,accepted:report.accepted,falseClosures:report.falseClosures,
        final:report.final,meanPositionErrorMetres:report.meanPositionErrorMetres,
        maxAcceptedTruthErrorMetres:Math.max(0,...report.attempts.filter(a=>a.verdict==='accepted').map(a=>a.truthErrorMetres!)),
        stress:{runs:stress.length,falseClosures:stress.reduce((n,s)=>n+s.falseClosures,0),accepted:stress.reduce((n,s)=>n+s.accepted,0),
          trackingLost:stress.filter(s=>s.trackingLost).length,
          improvedFinal:stress.filter(s=>!s.trackingLost&&s.accepted>0&&s.finalClosedMetres!<s.finalOdometryMetres!).length,
          withClosures:stress.filter(s=>s.accepted>0).length,runsDetail:stress}};
    });
    const record={format:'microduck-loop-closure-evaluation',version:1,settings:LOOP_CLOSURE,stressSeeds:[STRESS_SEEDS[0],STRESS_SEEDS.length],runs};
    const fixture=dir+'evaluation.json';
    if(process.env.UPDATE_LOOP_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
    const stored=JSON.parse(readFileSync(fixture,'utf8')),fresh=JSON.parse(JSON.stringify(record));
    if(FULL)expect(fresh).toEqual(stored);
    else fresh.runs.forEach((run:any,i:number)=>{
      const {stress,...rest}=run,{stress:storedStress,...storedRest}=stored.runs[i];
      expect(rest).toEqual(storedRest);
      expect(stress.runsDetail).toEqual(storedStress.runsDetail.filter((d:any)=>seeds.includes(d.seed)));
      expect(storedStress.falseClosures).toBe(0);
    });
    // Acceptance declared before the frozen stress seeds were run.
    const wide=runs.find(r=>r.name==='wide-loop')!;
    expect(wide.accepted).toBeGreaterThan(0);
    expect(wide.final!.closed.metres).toBeLessThan(wide.final!.odometry.metres);
    expect(wide.final!.closed.radians).toBeLessThan(wide.final!.odometry.radians);
    for(const run of runs){expect(run.falseClosures).toBe(0);expect(run.stress.falseClosures).toBe(0);}
    expect(runs.find(r=>r.name==='straight-walk')!.accepted).toBe(0);
  },900000);
});
