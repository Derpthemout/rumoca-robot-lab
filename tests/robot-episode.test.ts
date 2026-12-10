import {readFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {RobotEpisode} from '../src/robotics/episode';
import {JointTargetController,MicroduckEpisodeRobot,MicroduckReferenceGaitController,MujocoArticulatedRobot,
  syntheticSledRock,syntheticSledSpec,syntheticSledXml} from '../src/robotics/episode-robots';
import {labBoxes} from '../src/robotics/lab-scene';
import {validateProfile} from '../src/robotics/model';
import {defaultVirtualLidar} from '../src/robotics/virtual-lidar';
import {REFERENCE_POLICY_PATH,WalkingTrial} from '../src/robotics/walking';

const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
const scene=labBoxes.map(box=>{
  const mesh=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());
  mesh.position.set(...box.center);mesh.updateMatrixWorld(true);return mesh;
});
const lidar={...defaultVirtualLidar,rays:64 as const,rateHz:10 as const,rangeMetres:2.5,noiseHalfWidthMetres:.001,dropoutProbability:.02,latencySeconds:.04};
let engine:Awaited<ReturnType<typeof createMuJoCo>>;
let policy:InferenceSession;
const infer=async(observation:Float32Array)=>{
  const output=await policy.run({[policy.inputNames[0]]:new Tensor('float32',observation,[1,61])});
  return output[policy.outputNames[0]].data as Float32Array;
};

beforeAll(async()=>{
  engine=await createMuJoCo();
  env.wasm.numThreads=1;
  policy=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
},60000);
afterAll(async()=>{await policy?.release();});

it('reproduces the verified Microduck reference walk through the shared episode loop',async()=>{
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {
    const trial=new WalkingTrial(sim,profile,infer,'walk');
    const expected=[trial.snapshot()];
    while(['settling','walking'].includes(expected.at(-1)!.walking.phase))expected.push(await trial.step());
    expected.pop(); // The last state's command came from the trial's stopping logic.
    expect(expected.length).toBeGreaterThan(100);
    const robot=new MicroduckEpisodeRobot(sim,profile);
    const controller=new MicroduckReferenceGaitController(sim,profile,infer,time=>[time>=.45?.35:0,0]);
    const episode=new RobotEpisode(robot,controller,{seed:7,maxSteps:expected.length-1,lidar,scene});
    episode.reset();
    while(!episode.done)await episode.step();
    const record=episode.export();
    expect(record.robot.jointOrder).toEqual(profile.joints.map(joint=>joint.name));
    expect(record.records.map(r=>r.truth.rootPosition)).toEqual(expected.map(s=>s.root.position));
    expect(record.records.map(r=>r.q)).toEqual(expected.map(s=>s.q));
    expect(record.summary.rootDisplacementMetres).toBeGreaterThan(.05);
    expect(record.lidarObservations.length).toBeGreaterThan(10);
    expect(record.lidarObservations.every(o=>o.deliveryTimeSeconds-o.captureTimeSeconds>=.04-1e-9)).toBe(true);
  } finally {sim.free();}
},120000);

it('resets, steps, senses and exports a synthetic articulated robot with the same orchestration',async()=>{
  const run=async()=>{
    const robot=MujocoArticulatedRobot.create(engine,syntheticSledXml(),syntheticSledSpec);
    try {
      const controller=new JointTargetController('synthetic-rock',[0,0],time=>syntheticSledRock(time));
      const episode=new RobotEpisode(robot,controller,{seed:7,maxSteps:200,lidar,scene});
      const first=episode.reset();
      expect(first.q).toEqual([0,0]);
      let sceneContacts=0,lastObservation=first;
      while(!episode.done){lastObservation=await episode.step();sceneContacts=Math.max(sceneContacts,robot.snapshot().sceneContacts);}
      expect(sceneContacts).toBeGreaterThan(0);
      expect(lastObservation.time).toBeCloseTo(4,9);
      return episode.export();
    } finally {robot.free();}
  };
  const record=await run();
  expect(record.robot).toMatchObject({name:'synthetic-sled',jointOrder:['front_hip','rear_hip'],controls:['joint-position']});
  expect(record.records).toHaveLength(201);
  const heights=record.records.map(r=>r.truth.rootPosition[2]);
  expect(Math.min(...heights)).toBeGreaterThan(.03); // Stays on its skids: torso above the floor throughout.
  const [,x,y]=record.records.at(-1)!.truth.rootQuaternion;
  expect(1-2*(x*x+y*y)).toBeGreaterThan(Math.cos(Math.PI/4)); // Final tilt under 45 degrees.
  expect(Math.max(...record.records.map(r=>Math.abs(r.q[0]))) ).toBeGreaterThan(.2); // Joints follow the script.
  expect(record.lidarObservations).toHaveLength(40);
  expect(record.lidarObservations.every(o=>o.ranges.length===64&&o.ranges.some(v=>v!==null))).toBe(true);
  expect(await run()).toEqual(record);
},60000);

it('fails clearly for unsupported controllers, poses and sensing',async()=>{
  const robot=MujocoArticulatedRobot.create(engine,syntheticSledXml(),syntheticSledSpec);
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes);
  try {
    const gait=new MicroduckReferenceGaitController(sim,profile,infer,()=>[0,0]);
    // Deliberately mismatched: the runtime capability check must refuse it.
    expect(()=>new RobotEpisode(robot,gait as never,{seed:1,maxSteps:10})).toThrow('Controller reference-gait:robots/velstand-v8.onnx requires microduck-reference-gait, which synthetic-sled does not provide.');
    expect(()=>new RobotEpisode(robot,new JointTargetController('hold',[0,0]),{seed:1,maxSteps:10,lidar})).toThrow(/scan geometry/);
    expect(()=>new RobotEpisode(robot,new JointTargetController('hold',[0,0]),{seed:1,maxSteps:10,lidar:{...lidar,mount:'tilted'} as never,scene})).toThrow(/LiDAR configuration/);
    expect(()=>new RobotEpisode(robot,new JointTargetController('wrong',[0,0,0]),{seed:1,maxSteps:10}).reset()).toThrow('Controller wrong has 3 joints; synthetic-sled has 2.');
    expect(()=>new RobotEpisode(robot,new JointTargetController('far',[2,0]),{seed:1,maxSteps:10}).reset()).toThrow(/outside synthetic-sled's joint limits/);
    const episode=new RobotEpisode(robot,new JointTargetController('bad-output',[0,0],()=>[0]),{seed:1,maxSteps:10});
    episode.reset();
    await expect(episode.step()).rejects.toThrow('Controller bad-output returned an invalid joint command.');
  } finally {robot.free();sim.free();}
},60000);
