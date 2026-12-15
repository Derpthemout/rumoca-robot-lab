import {prepareDetourScenarios,runDetourScenarios} from './detour-scenarios';
import {prepareObstacleScenarios,runObstacleScenarios} from './obstacle-scenarios';
import {stressLidarReplay} from './lidar-replay-stress';
import {prepareReplayNavigation,replayLidarTrace,type LidarReplayReport} from './lidar-replay';
import {labLoopClosure,labRelocalization} from './loop-lab';
import {verifyCoupledModel} from './model-agreement';
/// <reference lib="webworker" />
import {NavigationBenchmark,navigationCases} from './navigation-benchmark';
import {NavigationTrial} from './navigation';
import {ReferenceGait,WalkingTrial,type GaitInference} from './walking';
import {StandingTrial} from './standing';
import {CoupledMicroduck,loadCoupledAssets} from './coupled';
import {compilerAsset} from '../compiler-assets';
import {compileStraightRoute,routeMap} from './route';
import {SteppingExperiment} from './stepping';
import {sensorSweep} from './sensor-sweep';
import {RobotRuntime} from './motion';
import {runReachBaseline} from './reach-environment';
import {RECOVERY_POLICY_PATH,compareRecovery} from './recovery-evaluation';
import {bodyOutline,type BodyOutline} from './body-outline';
let navBenchmark:NavigationBenchmark|undefined;
let navigation:NavigationTrial|undefined;
let lastLidarReplay:LidarReplayReport|undefined;
let walking:WalkingTrial|undefined;
let referencePolicy:GaitInference|undefined;
let standing:StandingTrial|undefined;
let coupled:CoupledMicroduck|undefined;
let coupledEngine:Awaited<ReturnType<typeof import('./coupled-browser').loadMuJoCo>>|undefined;
let assetBase:URL;
let stepping:SteppingExperiment|undefined;
let compiler:typeof import('@cognipilot/rumoca'),runtime:RobotRuntime|undefined;
async function createCoupled(profile:RobotRuntime['profile'],injectObstacle=false,terrain?:import('./terrain').Terrain){
  const {loadMuJoCo}=await import('./coupled-browser');
  const [engine,assets]=await Promise.all([coupledEngine ?? loadMuJoCo(),loadCoupledAssets(assetBase)]);
  coupledEngine=engine;
  const sim=CoupledMicroduck.create(engine,profile,assets.xml,assets.meshes,injectObstacle,terrain);
  try {
    sim.info.modelAgreement=verifyCoupledModel(runtime!,sim);
    return sim;
  } catch(error) {sim.free();throw error;}
}
let outlineFor:{runtime:RobotRuntime;outline:BodyOutline}|undefined;
/** Swept-body outline from Rumoca frames in the gait reference pose, computed once per loaded robot. */
async function getBodyOutline(){
  if(outlineFor?.runtime!==runtime){
    const {meshes}=await loadCoupledAssets(assetBase);
    outlineFor={runtime:runtime!,outline:bodyOutline(runtime!.profile,runtime!.framesFor(ReferenceGait.pose(runtime!.profile)),meshes)};
  }
  return outlineFor!.outline;
}
async function getReferencePolicy(){
  const {loadReferencePolicy}=await import('./reference-policy');
  referencePolicy??=await loadReferencePolicy(assetBase);
  return referencePolicy;
}
/** Roadmap E2 browser check: hashes, Rumoca/MuJoCo geometry, then 0.5 s at rest and 1.5 s of 0.5 m/s walking. */
async function go1Check(){
  if(!compiler)throw Error('Load the Rumoca compiler first');
  const [{loadMuJoCo},go1,{loadGo1Assets,loadGo1Policy}]=await Promise.all([import('./coupled-browser'),import('./go1'),import('./go1-browser')]);
  const [engine,assets]=await Promise.all([coupledEngine ?? loadMuJoCo(),loadGo1Assets(assetBase)]);
  coupledEngine=engine;
  const infer=await loadGo1Policy(assets.policy);
  const home=go1.go1HomePose(assets.files);
  const kinematics=new RobotRuntime(compiler,assets.profile);
  const robot=go1.createGo1(engine,assets.files,assets.meshes);
  try {
    const modelAgreement=go1.verifyGo1Kinematics(q=>kinematics.framesFor(q),robot,assets.profile,home);
    const {summary}=await go1.runGo1Episode(robot,new go1.Go1JoystickController(home,infer,t=>t<.5?[0,0,0]:[.5,0,0]),2);
    const passed=summary.maxTiltDegrees<=15&&summary.minHeightMetres>=.18;
    return {engine:engine.mj_versionString(),hashesChecked:assets.hashesChecked,modelAgreement,summary,passed};
  } finally {robot.free();kinematics.free();}
}
/** Roadmap E3: the lab's interactive Go1, separate from the Microduck runtime so switching back leaves the Microduck untouched. */
let go1Lab:{session:import('./go1').Go1LabSession;kinematics:RobotRuntime;create:()=>import('./episode-robots').MujocoArticulatedRobot}|undefined;
let go1Policy:{bytes:Uint8Array;infer:import('./go1').Go1Inference}|undefined;
function closeGo1Lab(){if(go1Lab){go1Lab.session.robot.free();go1Lab.kinematics.free();go1Lab=undefined;}}
async function go1Open(){
  if(!compiler)throw Error('Load the Rumoca compiler first');
  closeGo1Lab();
  const [{loadMuJoCo},go1,{loadGo1Assets,loadGo1Policy}]=await Promise.all([import('./coupled-browser'),import('./go1'),import('./go1-browser')]);
  const [engine,assets]=await Promise.all([coupledEngine ?? loadMuJoCo(),loadGo1Assets(assetBase)]);
  coupledEngine=engine;
  if(go1Policy?.bytes.length!==assets.policy.length||!go1Policy.bytes.every((b,i)=>b===assets.policy[i]))go1Policy={bytes:assets.policy,infer:await loadGo1Policy(assets.policy)};
  const home=go1.go1HomePose(assets.files);
  const kinematics=new RobotRuntime(compiler,assets.profile);
  const robot=go1.createGo1(engine,assets.files,assets.meshes);
  try {
    const modelAgreement=go1.verifyGo1Kinematics(q=>kinematics.framesFor(q),robot,assets.profile,home);
    const session=new go1.Go1LabSession(robot,assets.profile,home,go1Policy.infer,q=>kinematics.framesFor(q));
    const view=session.reset();
    go1Lab={session,kinematics,create:()=>go1.createGo1(engine,assets.files,assets.meshes,undefined,true)};
    return {engine:engine.mj_versionString(),hashesChecked:assets.hashesChecked,modelAgreement,links:assets.profile.links.map(l=>l.name),
      shapes:robot.visualGeometry(),commandLimits:go1.GO1_POLICY.commandLimits,view};
  } catch(error) {robot.free();kinematics.free();throw error;}
}
async function execute(data:any){
  if(data.type==='init'){
    compiler??=await import(/* @vite-ignore */ compilerAsset(data.base,'js'));
    await compiler.default({module_or_path:compilerAsset(data.base,'wasm')});
    navBenchmark?.free();navBenchmark=undefined;lastLidarReplay=undefined;
    const next=new RobotRuntime(compiler,data.profile);runtime?.free();runtime=next;assetBase=new URL(data.base);coupled?.free();coupled=undefined;standing=undefined;walking=undefined;navigation=undefined;stepping?.free();stepping=undefined;
    return {...runtime.snapshot(),source:runtime.kinematicSource,compiler:compiler.get_version()};
  }
  if(data.type==='replayLidar'){
    lastLidarReplay=undefined;
    lastLidarReplay=replayLidarTrace(data.trace);
    return lastLidarReplay;
  }
  if(data.type==='stressLidarReplay')return stressLidarReplay(data.trace,data.seed);
  if(data.type==='closeLoops')return labLoopClosure(data.trace);
  if(data.type==='relocalize')return labRelocalization(data.trace,data.seed);
  if(data.type==='go1Check')return go1Check();
  if(data.type==='go1Open')return go1Open();
  if(data.type==='go1Close'){closeGo1Lab();return {closed:true};}
  if(data.type==='go1PushTest'){if(!go1Lab)throw Error('Open Go1 first');return go1Lab.session.pushTest(data.seed);}
  if(data.type==='go1RouteTest'){
    if(!go1Lab)throw Error('Open Go1 first');
    const labRobot=go1Lab.create();
    try {return await go1Lab.session.routeTest(labRobot,data.fixture);} finally {labRobot.free();}
  }
  if(data.type==='go1Reset'){if(!go1Lab)throw Error('Open Go1 first');return go1Lab.session.reset();}
  if(data.type==='go1Advance'){
    if(!go1Lab)throw Error('Open Go1 first');
    go1Lab.session.setCommand(data.command);
    return go1Lab.session.advance(data.steps);
  }
  if(!runtime)throw Error('Load a robot first');
  if(data.type==='beginNavigationBenchmark'){
    if(navBenchmark)throw Error('A benchmark is already open');
    navigationCases(data.seed);
    const infer=await getReferencePolicy();
    const sim=await createCoupled(runtime.profile);
    try {
      navBenchmark=new NavigationBenchmark(sim,runtime.profile,infer,data.seed);
      return navBenchmark.report();
    } catch(error) {
      sim.free();
      throw error;
    }
  }
  if(data.type==='nextNavigationCase'){
    if(!navBenchmark)throw Error('Start a benchmark first');
    return navBenchmark.next();
  }
  if(data.type==='endNavigationBenchmark'){
    navBenchmark?.free();
    navBenchmark=undefined;
    return null;
  }
  if(data.type==='startCoupled'){
    if (coupled) throw Error('Coupled session is already open');
    const candidate=await createCoupled(runtime.profile);
    try {
      const snapshot=candidate.reset(data.initial);
      coupled=candidate;
      return {...snapshot,info:candidate.info};
    } catch(error) {
      candidate.free();
      throw error;
    }
  }
  if(data.type==='runObstacleScenarios'){
    if(!lastLidarReplay)throw Error('Replay a reference walk first');
    const setup=prepareObstacleScenarios(lastLidarReplay);
    const infer=await getReferencePolicy();
    const candidate=await createCoupled(runtime.profile,true);
    try {return await runObstacleScenarios(candidate,runtime.profile,infer,setup,await getBodyOutline());}
    finally {candidate.free();}
  }
  if(data.type==='runRecoveryComparison'){
    const {loadRecoveryPolicy}=await import('./reference-policy');
    const policy=await loadRecoveryPolicy(assetBase,RECOVERY_POLICY_PATH);
    const sim=await createCoupled(runtime.profile);
    try {
      const preview=await createCoupled(runtime.profile);
      try {return await compareRecovery(sim,preview,runtime.profile,policy,await getReferencePolicy());}
      finally {preview.free();}
    } finally {sim.free();}
  }
  if(data.type==='runPushLab'){
    const [{runPushLab,validatePushRequest},{LAB_TERRAINS},{loadRecoveryPolicy}]=await Promise.all([import('./push-lab'),import('./terrain'),import('./reference-policy')]);
    const request=validatePushRequest(data.request);
    const terrain=request.terrain==='flat'?undefined:LAB_TERRAINS[request.terrain];
    const sim=await createCoupled(runtime.profile,false,terrain);
    try {
      const preview=await createCoupled(runtime.profile,false,terrain);
      try {
        const kinematics=runtime;
        return await runPushLab(request,{sim,preview,profile:kinematics.profile,fk:q=>kinematics.framesFor(q),gait:getReferencePolicy,
          residual:()=>loadRecoveryPolicy(assetBase,RECOVERY_POLICY_PATH)});
      } finally {preview.free();}
    } finally {sim.free();}
  }
  if(data.type==='pushCoupled'){
    if(!coupled)throw Error('Open the coupled simulation first');
    const speed=Number(data.speed),relative=Number(data.headingDeg)*Math.PI/180;
    if(!(Number.isFinite(speed)&&speed>=0&&speed<=.8)||!Number.isFinite(relative))throw Error('Push speed must be 0 to 0.8 m/s');
    // The direction is relative to where the robot faces now: add the trunk's yaw.
    const [w,x,y,z]=coupled.snapshot().root.quaternion,heading=relative+Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));
    const state=coupled.pushRoot(speed*Math.cos(heading),speed*Math.sin(heading));
    return navigation?{...state,navigation:navigation.snapshot().navigation}:walking?{...state,walking:walking.snapshot().walking}:standing?{...state,standing:standing.snapshot().standing}:state;
  }
  if(data.type==='runDetourScenarios'){
    if(!lastLidarReplay)throw Error('Replay a reference walk first');
    const setup=prepareDetourScenarios(lastLidarReplay);
    const infer=await getReferencePolicy();
    const candidate=await createCoupled(runtime.profile,true);
    try {return await runDetourScenarios(candidate,runtime.profile,infer,setup,await getBodyOutline());}
    finally {candidate.free();}
  }
  if(data.type==='planLabRoute'){
    if(!lastLidarReplay)throw Error('Replay a trace first');
    const {planLabRoute}=await import('./body-planner');
    const outline=await getBodyOutline();
    return {...planLabRoute(lastLidarReplay,data.start,data.goal,data.radius,outline),outline:outline.hull};
  }
  if(data.type==='startReplayRoute'){
    if(!coupled||!lastLidarReplay)throw Error('Open the coupled simulation and replay a trace first');
    if(!Array.isArray(data.goal)||data.goal.length!==2)throw Error('Invalid replay goal');
    // Roadmap C5: chosen-pose starts and body-planned routes run without the configured LiDAR, as in the C4 tests.
    const {planLabRoute,labRouteTrialOptions}=await import('./body-planner');
    const lab=data.start?planLabRoute(lastLidarReplay,data.start,data.goal,data.radius,await getBodyOutline()):undefined;
    const labPath=lab&&!(lab.planner==='circle'&&lab.route.startAt==='first');
    if(lab?.route.startAt==='last')throw Error('Run routes from the first estimated position or a chosen pose.');
    const {route,initial,lidarConfig}=labPath?{...labRouteTrialOptions(lab!,await getBodyOutline()),route:lab!.route,lidarConfig:undefined}:
      prepareReplayNavigation(lastLidarReplay,data.goal,data.radius);
    const injectObstacle=data.injectObstacle===true;
    if(injectObstacle&&route.distanceMetres<.199999)throw Error('Preview a route of at least 0.20 m for the test block.');
    const infer=await getReferencePolicy();
    const candidate=await createCoupled(runtime.profile,injectObstacle);
    let trial:NavigationTrial;
    try {
      const obstacle=injectObstacle?{position:route.points.at(-1)!,appearAtSeconds:.8}:undefined;
      const push=data.push?{atSeconds:Number(data.push.atSeconds),speed:Number(data.push.speed),headingRad:Number(data.push.headingDeg)*Math.PI/180}:undefined;
      if(push&&!([push.atSeconds,push.speed,push.headingRad].every(Number.isFinite)&&push.atSeconds>0&&push.speed>=0&&push.speed<=.8))throw Error('Route push needs a time after 0 s and a speed of 0 to 0.8 m/s');
      trial=new NavigationTrial(candidate,runtime.profile,infer,{initial,replayRoute:route,obstacle,lidarConfig,resumeAfterObstacle:data.resumeAfterObstacle===true,bodyOutline:await getBodyOutline(),push,
        ...(labPath?{auditSceneContacts:true}:{})});
    } catch(error) {candidate.free();throw error;}
    coupled.free();
    coupled=candidate;
    navigation=trial;
    standing=undefined;
    walking=undefined;
    return {...trial.snapshot(),info:candidate.info};
  }
  if(data.type==='exitCoupled'){
    const snapshot=runtime.snapshot();
    coupled?.free();
    coupled=undefined;
    standing=undefined;
    walking=undefined;
    navigation=undefined;
    return snapshot;
  }
  if(data.type==='walkCoupled'||data.type==='standCoupled'||data.type==='resetCoupled'||data.type==='stepCoupled'||data.type==='commandCoupled'){
    if(!coupled)throw Error('Open the coupled simulation first');
    if(data.type==='walkCoupled'){
      if(data.kind!=='walk'&&data.kind!=='turn'&&data.kind!=='route')throw Error('Unknown locomotion trial');
      const infer=await getReferencePolicy();
      if(data.kind==='route'){
        navigation=new NavigationTrial(coupled,runtime.profile,infer);
        standing=undefined;
        walking=undefined;
        return navigation.snapshot();
      }
      walking=new WalkingTrial(coupled,runtime.profile,infer,data.kind);
      navigation=undefined;
      standing=undefined;
      return walking.snapshot();
    }
    if(data.type==='standCoupled'){
      standing=new StandingTrial(coupled,runtime.profile,data.roll);
      walking=undefined;
      navigation=undefined;
      return standing.snapshot();
    }
    if(data.type==='resetCoupled'){
      const snapshot=coupled.reset(data.initial);
      standing=undefined;
      walking=undefined;
      navigation=undefined;
      return snapshot;
    }
    if(data.type==='stepCoupled')return navigation?.step()??walking?.step()??standing?.step()??coupled.step();
    if(standing||walking||navigation)throw Error('Reset the drop to resume manual joint control');
    coupled.setCommand(data.q);
    return coupled.snapshot();
  }
  if(data.type==='startStepping'){const route=data.route?compileStraightRoute(data.route.points,data.route.radius,routeMap(data.route.evidence)):undefined;const next=new SteppingExperiment(compiler,runtime.profile,route,data.initialRoll??0,data.standing===true,data.balanceEnabled!==false);stepping?.free();stepping=next;return {...stepping.snapshot(),contactSource:stepping.contact.source,route:stepping.route};}
  if(data.type==='stepGait'){if(!stepping)throw Error('Start stepping first');return {...stepping.step(),servoSource:stepping.runtime.motionSource};}
  if(data.type==='exitStepping'){stepping?.free();stepping=undefined;return runtime.snapshot();}
  if(data.type==='sensorSweep')return sensorSweep(compiler);
  if(data.type==='pose')return runtime.setPose(data.q);
  if(data.type==='target')return runtime.setCommand(data.q);
  if(data.type==='step')return {...runtime.step(data.dt),motionSource:runtime.motionSource};
  if(data.type==='resetMotion')return runtime.reset();
  if(data.type==='configureMotion')return {...runtime.configure(data.parameters),motionSource:runtime.motionSource};
  if(data.type==='solve')return runtime.solve(data.site,data.target,data.animate!==false);
  if(data.type==='benchmark'){
    const rollout=runReachBaseline(runtime,{seed:data.seed,site:data.site,goal:data.goal,horizon:150,dt:.02});
    return {...runtime.snapshot(),rollout,motionSource:runtime.motionSource};
  }
  throw Error('Unknown robot command');
}
let queue=Promise.resolve();
self.onmessage=({data})=>{queue=queue.then(async()=>{try{self.postMessage({id:data.id,result:await execute(data)});}catch(error){self.postMessage({id:data.id,error:String(error)});}});};
