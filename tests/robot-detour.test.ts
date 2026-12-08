import {readFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {prepareDetourScenarios,runDetourScenarios} from '../src/robotics/detour-scenarios';
import {labBoxes} from '../src/robotics/lab-scene';
import {replayLidarTrace} from '../src/robotics/lidar-replay';
import {validateProfile} from '../src/robotics/model';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {REFERENCE_POLICY_PATH,WalkingTrial} from '../src/robotics/walking';

it('executes three detours and refuses a blocked goal using real WASM physics and policy',async()=>{
  const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^\uFEFF/,'')));
  const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
  const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
  const engine=await createMuJoCo();
  env.wasm.numThreads=1;
  const policy=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
  const infer=async(observation:Float32Array)=>{
    const output=await policy.run({[policy.inputNames[0]]:new Tensor('float32',observation,[1,61])});
    return output[policy.outputNames[0]].data as Float32Array;
  };
  const sim=CoupledMicroduck.create(engine,profile,xml,meshes,true);
  try {
    const scene=labBoxes.map(box=>{
      const mesh=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());
      mesh.position.set(...box.center);mesh.updateMatrixWorld(true);
      return mesh;
    });
    const walk=new WalkingTrial(sim,profile,infer,'walk');
    let state=walk.snapshot(),lastSample=-Infinity;
    const sensors=[];
    while(true){
      if(state.time-lastSample>=.2-1e-9){
        const scan=sampleSensor(levelLidarFrame(state.root.position,state.imu.orientation),'lidar',scene);
        sensors.push({...scan,simulationTime:state.time,placement:'level-root',
          mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});
        lastSample=state.time;
      }
      if(state.walking.done)break;
      state=await walk.step();
    }
    expect(state.walking.phase).toBe('passed');
    const replay=replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors,
      samples:sensors.map(sensor=>({time:sensor.simulationTime}))});
    const report=await runDetourScenarios(sim,profile,infer,prepareDetourScenarios(replay));
    expect(report.passed,JSON.stringify(report.results,null,2)).toBe(true);
  } finally {
    sim.free();await policy.release();
  }
},120000);
