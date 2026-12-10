import {readFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import {BoxGeometry,Mesh,MeshBasicMaterial} from 'three';
import {expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {prepareDetourScenarios,runDetourScenarios} from '../src/robotics/detour-scenarios';
import {labBoxes} from '../src/robotics/lab-scene';
import {prepareReplayNavigation,replayLidarTrace} from '../src/robotics/lidar-replay';
import {NavigationTrial} from '../src/robotics/navigation';
import {VirtualLidar,defaultVirtualLidar} from '../src/robotics/virtual-lidar';
import {validateProfile} from '../src/robotics/model';
import {levelLidarFrame,sampleSensor} from '../src/robotics/sensors';
import {REFERENCE_POLICY_PATH,ReferenceGait,WalkingTrial} from '../src/robotics/walking';
import initRumoca,* as rumoca from '@cognipilot/rumoca';
import {bodyOutline} from '../src/robotics/body-outline';
import {RobotRuntime} from '../src/robotics/motion';
import {prepareObstacleScenarios,runObstacleScenarios} from '../src/robotics/obstacle-scenarios';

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
    // Roadmap C1: the same scenarios with the swept-body gate enabled still match their expected outcomes.
    await initRumoca({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
    const runtime=new RobotRuntime(rumoca,profile);
    const outline=bodyOutline(profile,runtime.framesFor(ReferenceGait.pose(profile)),new Map([...meshes].map(([k,v])=>[k,new Uint8Array(v)])));
    runtime.free();
    const gatedDetours=await runDetourScenarios(sim,profile,infer,prepareDetourScenarios(replay),outline);
    expect(gatedDetours.passed,JSON.stringify(gatedDetours.results,null,2)).toBe(true);
    const gatedObstacles=await runObstacleScenarios(sim,profile,infer,prepareObstacleScenarios(replay),outline);
    expect(gatedObstacles.results.every(r=>r.matches),JSON.stringify(gatedObstacles.results,null,2)).toBe(true);
    const runConfigured=async(rateHz:5|10)=>{
      const config={...defaultVirtualLidar,heightMetres:.14,rateHz,rays:64 as const,rangeMetres:2.5,
        noiseHalfWidthMetres:.001,dropoutProbability:.02,latencySeconds:.04};
      const lidar=new VirtualLidar<ReturnType<typeof sampleSensor>>(config);
      const configuredWalk=new WalkingTrial(sim,profile,infer,'walk');
      let current=configuredWalk.snapshot();
      const observations=[],samples=[];
      while(true){
        samples.push({time:current.time});
        const frame=levelLidarFrame(current.root.position,current.imu.orientation,config.heightMetres);
        for(const shot of lidar.advance(current.time,()=>sampleSensor(frame,'lidar',scene,config.rangeMetres,config.rays))){
          observations.push({...shot,simulationTime:shot.captureTimeSeconds,placement:'level-root',
            mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});
        }
        if(current.walking.done)break;
        current=await configuredWalk.step();
      }
      const configuredReplay=replayLidarTrace({format:'microduck-coupled-trace',version:1,source:'simulation',sensors:observations,samples});
      const setup=prepareReplayNavigation(configuredReplay,[.128,-.126],.1);
      expect(setup.lidarConfig).toEqual(config);
      const navigation=new NavigationTrial(sim,profile,infer,{initial:setup.initial,replayRoute:setup.route,lidarConfig:setup.lidarConfig});
      let moved=navigation.snapshot();
      while(!moved.navigation.done)moved=await navigation.step();
      expect(moved.navigation.replay?.lidar?.config).toEqual(config);
      return moved;
    };
    // Supported corner profile: 64 rays at 10 Hz with seeded noise, dropout and delivery latency.
    const supported=await runConfigured(10);
    expect(supported.navigation.phase,JSON.stringify(supported.navigation)).toBe('passed');
    expect(supported.navigation.holdTime).toBe(2);
    expect(supported.navigation.replay!.trueGoalErrorMetres).toBeLessThanOrEqual(.038);
    const timing=supported.navigation.replay!.lidar!;
    expect(timing.lastDeliverySeconds!-timing.lastCaptureSeconds!).toBeCloseTo(.04,6);
    // Known limitation: the same geometry at 5 Hz loses scan tracking at the corner and must say so.
    const limited=await runConfigured(5);
    expect(limited.navigation.phase,JSON.stringify(limited.navigation)).toBe('tracking-lost');

  } finally {
    sim.free();await policy.release();
  }
},120000);
