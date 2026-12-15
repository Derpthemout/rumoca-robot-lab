import {VirtualLidar,defaultVirtualLidar,type TimedLidarObservation} from './virtual-lidar';
import type {DetourScenariosReport} from './detour-scenarios';
import type {ObstacleScenariosReport} from './obstacle-scenarios';
import type {RecoveryComparison} from './recovery-evaluation';
import type {PushController,PushLabRequest,PushLabResult,PushLabSample} from './push-lab';
import {LAB_TERRAINS,slopeQuaternion} from './terrain';
import type {LidarReplayStressReport} from './lidar-replay-stress';
import type {NavigationBenchmarkReport} from './navigation-benchmark';
import {planReplayRoute,type LidarReplayReport,type ReplayRoute} from './lidar-replay';
import type {LabLoopClosure,LabRelocalization} from './loop-lab';
import {initTraceComparison} from './trace-panel';
import type {NavigationSnapshot,NavigationStatus} from './navigation';
import type {TrialKind,WalkStatus,WalkingSnapshot} from './walking';
import type {StandingSnapshot,StandStatus} from './standing';
import {labBoxes,replayObstacleColor,replayObstacleSize} from './lab-scene';
import type {CoupledInitial,CoupledModelInfo,CoupledSnapshot} from './coupled';
import {compileStraightRoute,type StraightRoute} from './route';
import {FREE_BODY_PARAMETERS} from './free-body';
import type {SteppingState} from './stepping';
import {MappingSession} from './localization';
import {OccupancyMap,type Point2} from './mapping';
import * as THREE from 'three';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {validateProfile,type RobotProfile,type Frame,type Vec3} from './model';
import {levelLidarFrame,mountFrame,sampleSensor} from './sensors';
import {SelfOcclusion} from './self-occlusion';
import {applyDepthNoise} from './depth-noise';
import {DEFAULT_SERVO,homePose,validatePose,validateServo,type RobotSnapshot,type ServoParameters} from './motion';
import type {runReachBaseline} from './reach-environment';
import './lab.css';
const $=<T extends HTMLElement>(id:string)=>document.getElementById(id) as T;
const worker=new Worker(new URL('./robot.worker.ts',import.meta.url),{type:'module'});
let sequence=0;const pending=new Map<number,{resolve:(v:any)=>void;reject:(e:Error)=>void}>();
worker.onmessage=({data})=>{const request=pending.get(data.id);if(!request)return;pending.delete(data.id);data.error?request.reject(Error(data.error)):request.resolve(data.result);};
worker.onerror=()=>{for(const r of pending.values())r.reject(Error('Robot worker failed. Reload the page.'));pending.clear();};
const call=(type:string,data:Record<string,unknown>={})=>new Promise<any>((resolve,reject)=>{const id=++sequence;pending.set(id,{resolve,reject});worker.postMessage({id,type,...data});});
const scene=new THREE.Scene();scene.background=new THREE.Color('#111923');
const view=$('viewport'),renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));view.append(renderer.domElement);
const camera=new THREE.PerspectiveCamera(45,1,.001,20);camera.up.set(0,0,1);camera.position.set(.5,-.65,.43);
const orbit=new OrbitControls(camera,renderer.domElement);orbit.target.set(0,0,.12);orbit.enableDamping=true;
scene.add(new THREE.HemisphereLight(0xe5f7ff,0x4d6171,2));const light=new THREE.DirectionalLight(0xffffff,2);light.position.set(1,-1,2);scene.add(light);
const grid=new THREE.GridHelper(2,40,0x4b6676,0x263948);grid.rotation.x=Math.PI/2;scene.add(grid);
const obstacles:THREE.Object3D[]=[];
function box(size:Vec3,position:Vec3,color:number){const mesh=new THREE.Mesh(new THREE.BoxGeometry(...size),new THREE.MeshStandardMaterial({color}));mesh.position.set(...position);scene.add(mesh);obstacles.push(mesh);}
labBoxes.forEach(({size,center,color})=>box(size,center,color));
const testBlock=new THREE.Mesh(new THREE.BoxGeometry(...replayObstacleSize),new THREE.MeshStandardMaterial({color:replayObstacleColor}));
testBlock.visible=false;scene.add(testBlock);
const robot=new THREE.Group();scene.add(robot);
const visuals=new THREE.Group();scene.add(visuals);
const meshCache=new Map<string,THREE.BufferGeometry>();
async function loadVisuals(p:RobotProfile){
 const loader=new STLLoader();
 const geometries=await Promise.all((p.visuals??[]).map(async v=>{if(!meshCache.has(v.mesh)){const geometry=await loader.loadAsync(new URL('robots/microduck-meshes/'+v.mesh,new URL(import.meta.env.BASE_URL,location.href)).href);meshCache.set(v.mesh,geometry);}return meshCache.get(v.mesh)!;}));
 visuals.traverse(o=>{if(o instanceof THREE.Mesh)(o.material as THREE.Material).dispose();});visuals.clear();
 (p.visuals??[]).forEach((v,i)=>{const body=new THREE.Group();body.userData.link=p.links.findIndex(l=>l.name===v.link);body.matrixAutoUpdate=false;
 const mesh=new THREE.Mesh(geometries[i],new THREE.MeshStandardMaterial({color:new THREE.Color(...v.rgba.slice(0,3) as [number,number,number]),roughness:.65}));mesh.position.set(...v.position);const [w,x,y,z]=v.quaternion;mesh.quaternion.set(x,y,z,w).normalize();body.add(mesh);visuals.add(body);});
 robot.visible=!p.visuals?.length;
}
const target=new THREE.Mesh(new THREE.SphereGeometry(.008,16,12),new THREE.MeshBasicMaterial({color:0xffcc69}));scene.add(target);
const sensorAxes=new THREE.AxesHelper(.07);scene.add(sensorAxes);
const cloud=new THREE.Points(new THREE.BufferGeometry(),new THREE.PointsMaterial({color:0x49e3d1,size:.003}));scene.add(cloud);
const linkMaterial=new THREE.LineBasicMaterial({color:0x58cfc0});const jointMaterial=new THREE.MeshStandardMaterial({color:0xf4c87b});

let profile:RobotProfile,q:number[]=[],commands:number[]=[],frames:Frame[]=[],source='',motionSource='',compilerVersion='';
let coupledActive=false,coupledRunning=false,bundledProfile=false;
let coupledStanding:StandStatus|undefined;
let coupledWalking:WalkStatus|undefined;
let coupledNavigation:NavigationStatus|undefined;
let benchmarkRunning=false;
let navigationReport:NavigationBenchmarkReport|undefined;
let coupledInfo:CoupledModelInfo|undefined;
let coupledPose:Pick<CoupledSnapshot,'root'|'imu'>|undefined;
let lidarReplay:LidarReplayReport|undefined;
let replayRoute:ReplayRoute|undefined;
/** Roadmap C5: how the preview was planned; body routes carry the outline hull for drawing. */
let replayPlan:{planner:'circle'|'body';circleRefusal:string|null;outline:Point2[];initialYaw:number}|undefined;
let loopClosure:LabLoopClosure|undefined;
let relocalization:LabRelocalization|undefined;
let obstacleReport:ObstacleScenariosReport|undefined;
let recoveryReport:RecoveryComparison|undefined;
let detourReport:DetourScenariosReport|undefined;
let lidarStress:LidarReplayStressReport|undefined;
type CoupledTraceSample=Pick<CoupledSnapshot,'time'|'q'|'velocity'|'torque'|'command'|'root'|'support'|'imu'|'testObstacle'>;
let coupledTrace:CoupledTraceSample[]=[];
let coupledSensors:Omit<Capture,'points'>[]=[];
let lastCoupledAutoCapture=-Infinity;
type RawSensorSample=ReturnType<typeof sampleSensor>;
let configuredStream:VirtualLidar<RawSensorSample>|undefined;
let steppingRunning=false,steppingPreview=false;
let steppingRecords:Omit<SteppingState,'robot'>[]=[];let steppingJoints:{q:number[];velocity:number[];torque:number[]}[]=[];let contactModel='',steppingServo='';let executedRoute:StraightRoute|undefined;let steppingSetup={initialRoll:0,balanceEnabled:true,standing:false};
const footprints=[0,1].map(()=>{const m=new THREE.Mesh(new THREE.BoxGeometry(.06,.036,.001),new THREE.MeshBasicMaterial({color:0x4ee0c5,transparent:true,opacity:.55}));m.visible=false;scene.add(m);return m;});
let busy=false,running=false,ready=false,simulationTime=0,lastSensorTime=-Infinity;
let activeRobot:'microduck'|'go1'='microduck',go1Open=false,go1Running=false,go1View:import('./go1').Go1LabView|undefined;
let servoParameters:ServoParameters={...DEFAULT_SERVO};
type MountSettings={name:string;offset:Vec3;rpyDegrees:Vec3};
type Capture=RawSensorSample&{simulationTime:number;mount:MountSettings;placement?:'level-root'}&
  Partial<Pick<TimedLidarObservation<RawSensorSample>,'lidarConfig'|'captureTimeSeconds'|'deliveryTimeSeconds'|'missingRays'>>;
let lastCapture:Capture|undefined,lastRollout:ReturnType<typeof runReachBaseline>|undefined;
type RecordedState=Omit<RobotSnapshot,'frames'>;
let recording:RecordedState[]=[],recordedSensors:Capture[]=[];
const occupancy=new OccupancyMap();const mapping=new MappingSession(occupancy);let sweepSource='';let plannedRoute:Point2[]=[];
const MAX_RECORDING=3000;
// Keep dense depth traces within the comparison tool's 16 MB file limit.
const MAX_COUPLED_SENSOR_CAPTURES=200;
const SENSOR_INTERVAL=.2;
const parameterFields=['inertia','kp','kd','damping','maxTorque'] as const;
const axes=['tx','ty','tz','sx','sy','sz','sr','sp','sw'];
const simulated=()=>$<HTMLInputElement>('animate').checked;
function numbers(ids:string[]):Vec3 {
  const values=ids.map(id=>{const input=$<HTMLInputElement>(id);if(input.value.trim()==='')throw Error('Enter all coordinates');return Number(input.value);});
  if(values.some(v=>!Number.isFinite(v)))throw Error('Enter finite coordinates');return values as Vec3;
}
function controls(){
  document.querySelectorAll<HTMLButtonElement|HTMLInputElement|HTMLSelectElement>('button,input,select').forEach(e=>{if(e.closest('#traceCompare,.tabs,#playback,.compass,.free')||e.matches('[data-goto]'))return;e.disabled=busy||running||!ready||steppingPreview||coupledActive;});
  $<HTMLButtonElement>('pause').disabled=!running;
  $<HTMLButtonElement>('rollout').disabled=busy||running||coupledActive||!lastRollout;
  $<HTMLButtonElement>('recording').disabled=busy||running||coupledActive||recording.length===0;
  $<HTMLButtonElement>('standTest').disabled=busy||running||!ready||coupledActive;
  $<HTMLButtonElement>('startStepping').disabled=busy||running||!ready||coupledActive;
  $<HTMLButtonElement>('stopStepping').disabled=!steppingRunning;
  $<HTMLButtonElement>('exitStepping').disabled=busy||running||!steppingPreview;
  $<HTMLButtonElement>('exportStepping').disabled=busy||running||coupledActive||!steppingRecords.length;
  $<HTMLButtonElement>('followRoute').disabled=busy||running||!ready||steppingPreview||coupledActive||plannedRoute.length<2;
  if(steppingPreview){$<HTMLButtonElement>('rollout').disabled=true;$<HTMLButtonElement>('recording').disabled=true;}
  const coupledIdle=coupledActive&&!busy;
  $<HTMLButtonElement>('coupledOpen').disabled=busy||running||!ready||!bundledProfile||steppingPreview||coupledActive;
  for(const id of ['coupledRun','coupledStep']) $<HTMLButtonElement>(id).disabled=!coupledIdle||coupledStanding?.done===true||coupledWalking?.done===true||coupledNavigation?.done===true;
  for(const id of ['coupledReset','coupledExit','coupledStand','standRoll','coupledWalk','coupledTurn','coupledRoute']) $<HTMLInputElement>(id).disabled=!coupledIdle;
  $<HTMLButtonElement>('coupledExport').disabled=!coupledIdle||!coupledTrace.length;
  $<HTMLButtonElement>('coupledPause').disabled=!coupledRunning;
  for(const id of ['coupledHeight','coupledRoll']) $<HTMLInputElement>(id).disabled=busy||running||steppingPreview;
  if(coupledIdle){
    document.querySelectorAll<HTMLInputElement>('#joints input').forEach(input=>{input.disabled=coupledStanding!==undefined||coupledWalking!==undefined||coupledNavigation!==undefined;});
    for(const id of ['capture','mount','sensor','sx','sy','sz','sr','sp','sw','liveSensor','selfOcclusion','depthNoise','depthNoiseSeed']) $<HTMLInputElement>(id).disabled=false;
  }
  $<HTMLInputElement>('levelLidar').disabled=!coupledIdle||$<HTMLSelectElement>('sensor').value!=='lidar';
  const configureLidar=coupledIdle&&$<HTMLInputElement>('levelLidar').checked&&$<HTMLSelectElement>('sensor').value==='lidar';
  $<HTMLInputElement>('configuredLidar').disabled=!configureLidar;
  for(const id of ['lidarHeight','lidarRange','lidarRays','lidarRate','lidarNoise','lidarDropout','lidarLatency','lidarSeed']){
    $<HTMLInputElement>(id).disabled=!configureLidar||!$<HTMLInputElement>('configuredLidar').checked;
  }
  $<HTMLInputElement>('replayFile').disabled=busy||running||steppingPreview||!ready;
  $<HTMLButtonElement>('replayLidar').disabled=$<HTMLInputElement>('replayFile').disabled||!$<HTMLInputElement>('replayFile').files?.length;
  $<HTMLButtonElement>('exportLidarReplay').disabled=busy||!lidarReplay;
  const loopLabDisabled=busy||running||steppingPreview||!lidarReplay;
  for(const id of ['closeLoops','relocalize','lossSeed'])$<HTMLInputElement|HTMLButtonElement>(id).disabled=loopLabDisabled;
  $<HTMLButtonElement>('exportLoopClosure').disabled=busy||!loopClosure;
  $<HTMLButtonElement>('exportRelocalization').disabled=busy||!relocalization;
  const replayPlanDisabled=busy||running||steppingPreview||!lidarReplay||lidarReplay.loss!==null||lidarReplay.map.history.length<2;
  for(const id of ['replayStart','replayGX','replayGY','replayRadius','planReplayRoute','replaySX','replaySY','replaySH']){
    $<HTMLInputElement|HTMLSelectElement|HTMLButtonElement>(id).disabled=replayPlanDisabled;
  }
  $('replayChosenStart').hidden=$<HTMLSelectElement>('replayStart').value!=='chosen';
  // Circle routes keep the 0.40 m coupled limit; body routes have the body planner's own 0.80 m limit (roadmap C5).
  $<HTMLButtonElement>('runReplayRoute').disabled=!coupledIdle||!replayRoute||replayRoute.startAt==='last'||
    (!replayRoute.bodyPlanned&&replayRoute.distanceMetres>.400001)||lidarReplay?.scannerPlacement!=='level-root';
  $<HTMLButtonElement>('obstacleScenariosRun').disabled=replayPlanDisabled||!bundledProfile||!!lidarReplay?.lidarConfig;
  $<HTMLButtonElement>('obstacleScenariosExport').disabled=busy||!obstacleReport;
  $<HTMLButtonElement>('detourScenariosRun').disabled=replayPlanDisabled||!bundledProfile||!!lidarReplay?.lidarConfig;
  $<HTMLButtonElement>('detourScenariosExport').disabled=busy||!detourReport;
  $<HTMLInputElement>('replayResume').disabled=$<HTMLButtonElement>('runReplayRoute').disabled;
  $<HTMLInputElement>('replayTestBlock').disabled=$<HTMLButtonElement>('runReplayRoute').disabled;
  $<HTMLButtonElement>('stressLidarReplay').disabled=$<HTMLButtonElement>('replayLidar').disabled;
  $<HTMLInputElement>('lidarStressSeed').disabled=$<HTMLInputElement>('replayFile').disabled;
  $<HTMLButtonElement>('exportLidarStress').disabled=busy||!lidarStress;
  const benchmarkIdle=ready&&bundledProfile&&!busy&&!running&&!steppingPreview;
  $<HTMLButtonElement>('recoveryRun').disabled=!benchmarkIdle;
  $<HTMLButtonElement>('recoveryExport').disabled=busy||!recoveryReport;
  $<HTMLButtonElement>('navBenchmarkRun').disabled=!benchmarkIdle;
  $<HTMLInputElement>('navBenchmarkSeed').disabled=!benchmarkIdle;
  $<HTMLButtonElement>('navBenchmarkStop').disabled=!benchmarkRunning;
  $<HTMLButtonElement>('navBenchmarkExport').disabled=!benchmarkIdle||!navigationReport?.casesCompleted;
  $<HTMLButtonElement>('go1Check').disabled=busy||running||!ready;
  $<HTMLInputElement>('replayPush').disabled=$<HTMLButtonElement>('runReplayRoute').disabled;
  for(const id of ['replayPushAt','replayPushSpeed','replayPushHeading'])$<HTMLInputElement>(id).disabled=$<HTMLInputElement>('replayPush').disabled;
  const pushIdle=benchmarkIdle;
  document.querySelectorAll<HTMLInputElement|HTMLSelectElement|HTMLButtonElement>('#panel-push .push-card :is(input,select,button)').forEach(element=>{element.disabled=!pushIdle;});
  $<HTMLButtonElement>('pushExport').disabled=busy||!pushResult;
  const canPush=coupledActive&&(!busy||coupledRunning);
  for(const id of ['livePush','livePushSpeed','livePushHeading'])$<HTMLInputElement>(id).disabled=!canPush;
  document.querySelectorAll<HTMLButtonElement>('.compass button').forEach(b=>{b.disabled=b.closest('#panel-push')?!pushIdle:!canPush;});
  $('livePushStatus').textContent=canPush?($('livePushStatus').textContent==='Open the simulation to push the robot.'?'Ready. Press Push now, even while the simulation plays.':$('livePushStatus').textContent):'Open the simulation to push the robot.';
  if(!ready&&!busy)$<HTMLButtonElement>('import').disabled=false;
  // Roadmap E3: robot selector and the Go1 card.
  document.querySelectorAll<HTMLInputElement>('input[name=robot]').forEach(radio=>{radio.disabled=busy||running||steppingPreview||!ready;});
  const go1Idle=activeRobot==='go1'&&go1Open&&!busy;
  for(const id of ['go1Run','go1Step','go1Reset','go1PushTest','go1PushSeed','go1RouteTest','go1RouteFixture'])$<HTMLButtonElement>(id).disabled=!go1Idle;
  $<HTMLButtonElement>('go1Pause').disabled=!go1Running;
  for(const id of ['go1Forward','go1Lateral','go1Yaw','go1Stop'])$<HTMLInputElement>(id).disabled=!(go1Open&&(go1Idle||go1Running));
}
async function action(fn:()=>Promise<void>){
  if(busy||running)return;busy=true;controls();
  try{await fn();}catch(error){$('status').textContent=String(error);}finally{busy=false;controls();}
}
function invalidateCapture(){
  lastCapture=undefined;cloud.geometry.dispose();cloud.geometry=new THREE.BufferGeometry();
  const canvas=$<HTMLCanvasElement>('sensor-view');canvas.getContext('2d')!.clearRect(0,0,canvas.width,canvas.height);
  $('sensor-status').textContent='Capture to refresh the sensor data.';
}
function clearRecords(){invalidateCapture();recording=[];recordedSensors=[];lastRollout=undefined;lastSensorTime=-Infinity;$('recording-status').textContent='No motion recorded yet.';}
function createSkeleton(){
  robot.traverse(o=>{if(o instanceof THREE.Mesh||o instanceof THREE.Line)o.geometry.dispose();});robot.clear();
  profile.links.forEach((link,i)=>{
    const point=new THREE.Mesh(new THREE.SphereGeometry(link.joint?.length ? .0035 : .006,12,8),jointMaterial);point.userData.frame=i;robot.add(point);
    const parent=profile.links.findIndex(l=>l.name===link.parent);
    if(parent>=0){const geometry=new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3()]);const line=new THREE.Line(geometry,linkMaterial);line.userData={from:parent,to:i};robot.add(line);}
  });
}
function poseVisuals(frames:Frame[]){
  visuals.children.forEach(body=>{const f=frames[body.userData.link],r=f.rotation;body.matrix.set(r[0],r[1],r[2],f.position[0],r[3],r[4],r[5],f.position[1],r[6],r[7],r[8],f.position[2],0,0,0,1);body.matrixWorldNeedsUpdate=true;});
  if(robot.visible)robot.children.forEach(o=>{
    if(o instanceof THREE.Mesh)o.position.set(...frames[o.userData.frame].position);
    else if(o instanceof THREE.Line){const positions=o.geometry.getAttribute('position');positions.setXYZ(0,...frames[o.userData.from].position);positions.setXYZ(1,...frames[o.userData.to].position);positions.needsUpdate=true;o.geometry.computeBoundingSphere();}
  });
}
function update(result:(RobotSnapshot&{motionSource?:string})|CoupledSnapshot){
  q=result.q;commands=result.command??q;frames=result.frames;simulationTime=result.time??0;
  if('motionSource' in result&&result.motionSource)motionSource=result.motionSource;
  if(!playback)poseVisuals(frames);
  if(!coupledActive&&!steppingPreview&&!playback)hud({mode:'Rumoca joint lab',time:simulationTime});
  document.querySelectorAll<HTMLInputElement>('#joints input').forEach((input,i)=>{
    input.value=String(commands[i]);input.previousElementSibling!.textContent=`${profile.joints[i].name} · ${(q[i]*180/Math.PI).toFixed(1)}° → ${(commands[i]*180/Math.PI).toFixed(1)}°`;
  });
  $('time').textContent=`${simulationTime.toFixed(2)} s`;
  $('tracking').textContent=`${(Math.max(0,...q.map((v,i)=>Math.abs(commands[i]-v)))*180/Math.PI).toFixed(2)}°`;
  $('torque').textContent=`${Math.max(0,...result.torque.map(Math.abs)).toFixed(3)} Nm`;
  const keepCapture=(result.mode==='servo'||result.mode==='coupled')&&$<HTMLInputElement>('liveSensor').checked;
  if(!keepCapture)invalidateCapture();
  updateMount();
}
function setTarget(position?:Vec3){
  const index=profile.sites.findIndex(s=>s.name===$<HTMLSelectElement>('effector').value);if(index<0)return;
  const p=position??frames[profile.links.length+index].position;
  ['tx','ty','tz'].forEach((id,i)=>{$<HTMLInputElement>(id).value=p[i].toFixed(5);});target.position.set(...p);
}
function updateMount(){
  const index=Number($<HTMLSelectElement>('mount').value);
  if(!frames[index])return;
  const level=coupledPose&&$<HTMLSelectElement>('sensor').value==='lidar'&&$<HTMLInputElement>('levelLidar').checked;
  try {
    const mount:MountSettings=level
      ? {name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}
      : {name:profile.links[index]?.name??profile.sites[index-profile.links.length].name,
        offset:numbers(['sx','sy','sz']),rpyDegrees:numbers(['sr','sp','sw'])};
    const frame=level&&coupledPose
      ? levelLidarFrame(coupledPose.root.position,coupledPose.imu.orientation,configuredStream?.config.heightMetres)
      : mountFrame({frame:frames[index],offset:mount.offset,rpy:mount.rpyDegrees.map(v=>v*Math.PI/180) as Vec3});
    const r=frame.rotation,p=frame.position;
    sensorAxes.matrixAutoUpdate=false;
    sensorAxes.matrix.set(r[0],r[1],r[2],p[0],r[3],r[4],r[5],p[1],r[6],r[7],r[8],p[2],0,0,0,1);
    sensorAxes.matrixWorldNeedsUpdate=true;
    sensorAxes.visible=true;
    return {frame,mount,placement:level?'level-root' as const:undefined};
  } catch {
    sensorAxes.visible=false;
  }
}
async function load(value:unknown,bundled=false){
  const next=validateProfile(value),result=await call('init',{profile:next,base:new URL(import.meta.env.BASE_URL,location.href).href});
  mapping.reset();sweepSource='';plannedRoute=[];drawMap();profile=next;resetOcclusion();if($<HTMLInputElement>('selfOcclusion').checked)void enableOcclusion();bundledProfile=bundled;source=result.source;motionSource='';compilerVersion=result.compiler;servoParameters={...DEFAULT_SERVO};
  parameterFields.forEach(id=>{$<HTMLInputElement>(id).value=String(servoParameters[id]);});
  ['sx','sy','sz','sr','sp','sw'].forEach(id=>{$<HTMLInputElement>(id).value='0';});
  let visualWarning='';
  try{await loadVisuals(profile);}catch{visuals.clear();robot.visible=true;visualWarning=' Meshes unavailable; using skeleton view.';}
  createSkeleton();$('name').textContent=profile.name;$('legend-name').textContent=`${profile.name} · motion prototype`;
  $('description').textContent=profile.description;$('engine').textContent=`Rumoca ${compilerVersion} · Modelica → WASM`;
  $('joints').replaceChildren();profile.joints.forEach((j,i)=>{
    const label=document.createElement('label'),name=document.createElement('span'),input=document.createElement('input');input.type='range';input.min=String(j.limits[0]);input.max=String(j.limits[1]);input.step='.002';
    input.onchange=()=>action(async()=>{const next=commands.slice();next[i]=Number(input.value);if(coupledActive){displayCoupled(await call('commandCoupled',{q:next}));return;}const result=await call(simulated()?'target':'pose',{q:next});if(!simulated()){clearRecords();motionSource='';}update(result);$('status').textContent=simulated()?'Joint target set. Press Run or Step to move.':'Pose updated instantly.';});
    label.append(name,input);$('joints').append(label);
  });
  const options=(select:HTMLSelectElement,items:{name:string;value:string}[])=>select.replaceChildren(...items.map(item=>{const o=document.createElement('option');o.textContent=item.name;o.value=item.value;return o;}));
  options($<HTMLSelectElement>('effector'),profile.sites.map(s=>({name:s.name,value:s.name})));
  options($<HTMLSelectElement>('mount'),[...profile.links,...profile.sites].map((s,i)=>({name:s.name,value:String(i)})));
  $<HTMLSelectElement>('effector').value=profile.sites.some(s=>s.name==='left_foot')?'left_foot':profile.sites[0]?.name??'';
  const sensor=profile.sites.findIndex(s=>s.name==='head_camera');$<HTMLSelectElement>('mount').value=String(sensor<0?0:profile.links.length+sensor);
  clearRecords();update(result);setTarget();ready=true;$('status').textContent='Ready. Set a joint or IK target, then press Run.'+visualWarning;
}
function configuredLevelLidar(){
  return coupledActive&&$<HTMLSelectElement>('sensor').value==='lidar'&&
    $<HTMLInputElement>('levelLidar').checked&&$<HTMLInputElement>('configuredLidar').checked;
}
function configuredLidarStream(){
  const number=(id:string)=>$<HTMLInputElement>(id).valueAsNumber;
  return new VirtualLidar<RawSensorSample>({...defaultVirtualLidar,heightMetres:number('lidarHeight'),rangeMetres:number('lidarRange'),
    rays:Number($<HTMLSelectElement>('lidarRays').value),rateHz:Number($<HTMLSelectElement>('lidarRate').value),seed:number('lidarSeed'),
    noiseHalfWidthMetres:number('lidarNoise')/1000,dropoutProbability:number('lidarDropout')/100,latencySeconds:number('lidarLatency')/1000});
}
function sensorScene(){
  scene.updateMatrixWorld(true);
  return testBlock.visible?[...obstacles,testBlock]:obstacles;
}
// Roadmap B3b: the robot's own body blocks lab sensor rays when the option is on.
let occlusionMeshes:Map<string,Uint8Array>|undefined,occlusionLoading:Promise<void>|undefined;
const occlusionModels=new Map<string,SelfOcclusion>();
let lastOccludedRays:number|null=null;
async function loadOcclusionMeshes(){
  const base=new URL(import.meta.env.BASE_URL,location.href),names=[...new Set((profile.visuals??[]).map(v=>v.mesh))];
  const bytes=await Promise.all(names.map(async name=>{const response=await fetch(new URL('robots/microduck-meshes/'+name,base));
    if(!response.ok)throw Error(`Could not load ${name}`);return [name,new Uint8Array(await response.arrayBuffer())] as const;}));
  occlusionMeshes=new Map(bytes);occlusionModels.clear();
}
function resetOcclusion(){occlusionMeshes=undefined;occlusionLoading=undefined;occlusionModels.clear();}
/** Applies self-occlusion for a sensor carried by `mountLink`; returns the scan unchanged when the option is off. */
function occludeCapture<T extends ReturnType<typeof sampleSensor>>(scan:T,mountLink:string,linkFrames:Frame[]):T{
  lastOccludedRays=null;
  if(!$<HTMLInputElement>('selfOcclusion').checked||!occlusionMeshes)return scan;
  let model=occlusionModels.get(mountLink);
  if(!model){model=new SelfOcclusion(profile,occlusionMeshes,mountLink);occlusionModels.set(mountLink,model);}
  const result=model.apply(scan,linkFrames);lastOccludedRays=result.occludedRays;
  return result.scan;
}
function mountLinkName(index:number,level:boolean){
  if(level)return profile.links[0].name;
  return index<profile.links.length?profile.links[index].name:profile.sites[index-profile.links.length].link;
}
let lastDepthDropped:number|null=null;
function captureSensor(){
  if(configuredLevelLidar()){
    $('sensor-status').textContent='Use automatic recording for configured LiDAR delivery.';
    return;
  }
  const placement=updateMount();
  if(!placement){
    invalidateCapture();
    $('sensor-status').textContent='Enter finite mount offsets and angles to capture.';
    return;
  }
  const {frame,mount,placement:placementMode}=placement;
  const scan=sampleSensor(frame,$<HTMLSelectElement>('sensor').value as 'depth'|'lidar',sensorScene());
  const occluded=occludeCapture(scan,mountLinkName(Number($<HTMLSelectElement>('mount').value),placementMode==='level-root'),frames);
  // Roadmap B6: seeded depth noise after self-occlusion, keyed by the seed and this capture's control step.
  lastDepthDropped=null;
  let observed:typeof occluded=occluded;
  if(occluded.kind==='depth'&&$<HTMLInputElement>('depthNoise').checked){
    const seed=$<HTMLInputElement>('depthNoiseSeed').valueAsNumber;
    if(!Number.isInteger(seed)||seed<0||seed>0xffffffff){$('sensor-status').textContent='Depth noise seeds are whole numbers from 0 to 4294967295.';return;}
    const noisy=applyDepthNoise(occluded,seed,simulationTime);
    observed=noisy;lastDepthDropped=noisy.missingRays.length;
  }
  const capture:Capture={...observed,simulationTime,mount,placement:placementMode};
  displaySensorCapture(capture);
}
function displaySensorCapture(capture:Capture){
  lastCapture=capture;
  if(coupledActive){
    if(coupledSensors.length<MAX_COUPLED_SENSOR_CAPTURES&&coupledTrace.some(sample=>sample.time===capture.simulationTime)){
      const {points:unusedPoints,...observation}=capture;
      coupledSensors.push(observation);
      const count=coupledSensors.length;
      $('coupledSensorStatus').textContent=count===MAX_COUPLED_SENSOR_CAPTURES
        ? 'Sensor recording limit reached. Export the trace, then reset to record again.'
        : count+' sensor captures recorded in the simulation trace.';
    }
  }else{
    lastSensorTime=simulationTime;
  }
  if(!coupledActive&&lastCapture.kind==='lidar'&&$<HTMLInputElement>('mapEnabled').checked){
    try{if(sweepSource)throw Error('Clear map before using the mounted sensor after a sweep.');const record=mapping.integrate(lastCapture,lastCapture.simulationTime);showTracking(record);plannedRoute=[];drawMap();$('map-status').textContent=`${occupancy.scans} scans · 5 cm cells · ${mapping.mode} poses · gray = unknown`;}catch(error){$('map-status').textContent=String(error);}
  }
  cloud.geometry.dispose();cloud.geometry=new THREE.BufferGeometry().setFromPoints(lastCapture.points.map(p=>new THREE.Vector3(...p)));
  const canvas=$<HTMLCanvasElement>('sensor-view'),ctx=canvas.getContext('2d')!;ctx.fillStyle='#070e17';ctx.fillRect(0,0,canvas.width,canvas.height);
  if(lastCapture.kind==='depth')lastCapture.ranges.forEach((distance,i)=>{const value=distance===null?0:Math.round(255*(1-distance/lastCapture!.maxRange));ctx.fillStyle=`rgb(${value},${value},${value})`;ctx.fillRect((i%48)*6,Math.floor(i/48)*6,6,6);});
  else{ctx.fillStyle='#4de1cf';lastCapture.ranges.forEach((distance,i)=>{if(distance===null)return;const a=2*Math.PI*i/lastCapture!.width,scale=85/lastCapture!.maxRange;ctx.fillRect(144+Math.cos(a)*distance*scale,96-Math.sin(a)*distance*scale,3,3);});}
  const timing=capture.deliveryTimeSeconds===undefined?'':` · delivered at ${capture.deliveryTimeSeconds.toFixed(2)} s`;
  const blocked=(lastOccludedRays===null?'':` · ${lastOccludedRays} rays blocked by the robot body`)+
    (lastDepthDropped===null?'':` · ${lastDepthDropped} pixels dropped by depth noise`);
  $('sensor-status').textContent=`t=${capture.simulationTime.toFixed(2)} s${timing} · ${capture.points.length} returns · max ${capture.maxRange} m${blocked}`;
  $('sensor-status').dataset.blocked=lastOccludedRays===null?'':String(lastOccludedRays);
  $('sensor-status').dataset.returns=String(capture.points.length);
  $('sensor-status').dataset.depthDropped=lastDepthDropped===null?'':String(lastDepthDropped);
  $('sensor-status').dataset.ranges=JSON.stringify(capture.ranges);
}
function advanceConfiguredLidar(state:CoupledSnapshot){
  try {
    const stream=configuredStream??=configuredLidarStream();
    const config=stream.config,frame=levelLidarFrame(state.root.position,state.imu.orientation,config.heightMetres);
    for(const shot of stream.advance(state.time,()=>occludeCapture(sampleSensor(frame,'lidar',sensorScene(),config.rangeMetres,config.rays),profile.links[0].name,state.frames))){
      const yaw=Math.atan2(shot.frame.rotation[3],shot.frame.rotation[0]),[x,y,z]=shot.frame.position;
      const points=shot.ranges.flatMap((range,i):Vec3[]=>{
        const angle=yaw+2*Math.PI*i/shot.width;
        return range===null?[]:[[x+range*Math.cos(angle),y+range*Math.sin(angle),z]];
      });
      displaySensorCapture({...shot,points,simulationTime:shot.captureTimeSeconds,placement:'level-root',
        mount:{name:'virtual_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});
    }
  } catch(error) {$('sensor-status').textContent=error instanceof Error?error.message:String(error);}
}

function coupledInitial():CoupledInitial {
  return {
    height:$<HTMLInputElement>('coupledHeight').valueAsNumber,
    roll:$<HTMLInputElement>('coupledRoll').valueAsNumber*Math.PI/180,
  };
}
function clearCoupledRecording(){
  coupledTrace=[];
  coupledSensors=[];
  lastCoupledAutoCapture=-Infinity;
  configuredStream=undefined;
  $('coupledSensorStatus').textContent='';
  invalidateCapture();
}
function displayCoupled(state:CoupledSnapshot|StandingSnapshot|WalkingSnapshot|NavigationSnapshot,newEpisode=false){
  closePlayback();
  if(newEpisode){clearCoupledRecording();$('replayRunStatus').textContent='';}
  coupledPose=state;
  testBlock.visible=state.testObstacle!==undefined;
  if(state.testObstacle)testBlock.position.set(...state.testObstacle.position);
  update(state);
  if(coupledTrace.length<MAX_RECORDING && state.time>(coupledTrace.at(-1)?.time??-1)){
    const {time,q,velocity,torque,command,root,support,imu,testObstacle}=state;
    coupledTrace.push({time,q,velocity,torque,command,root,support,imu,testObstacle});
    if(coupledSensors.length<MAX_COUPLED_SENSOR_CAPTURES&&$<HTMLInputElement>('liveSensor').checked){
      if(configuredLevelLidar())advanceConfiguredLidar(state);
      else if(state.time-lastCoupledAutoCapture>=SENSOR_INTERVAL-1e-9){
        lastCoupledAutoCapture=state.time;
        captureSensor();
      }
    }
  }
  coupledStanding='standing' in state?state.standing:undefined;
  coupledWalking='walking' in state?state.walking:undefined;
  coupledNavigation='navigation' in state?state.navigation:undefined;
  if(coupledNavigation){
    const nav=coupledNavigation;
    const phase={settling:'Settling',walking:'Following route',turning:'Turning toward waypoint',holding:'Holding the stop',passed:'Passed',fallen:'Fall detected','tracking-lost':'Tracking lost',recovering:'Recovering from a push','recovery-failed':'Push recovery failed','leg-passed':'Mission leg reached','leg-blocked':'Mission leg blocked','timed-out':'Route timed out','goal-miss':'True goal tolerance missed',braking:'Braking for obstacle',blocked:'Stopped for obstacle','stop-failed':'Obstacle stop failed','insertion-rejected':'Obstacle placement refused','replan-refused':'Detour refused',resuming:'Resuming on detour','plan-refused':'Route clearance refused'}[nav.phase];
    const progress=phase+' · '+nav.visited+'/'+nav.waypoints.length+' waypoints · '+(nav.goalError*100).toFixed(1)+' cm estimated goal error · '+nav.holdTime.toFixed(2)+' s hold'+(nav.detail?' · '+nav.detail:'');
    $('walkStatus').textContent=progress;
    if(nav.replay)$('replayRunStatus').textContent=progress+' · '+(nav.replay.trueGoalErrorMetres*100).toFixed(2)+' cm true goal error';
  }else if(coupledWalking){
    const walk=coupledWalking;
    const phase={settling:'Settling',walking:walk.kind==='turn'?'Turning':'Walking',stopping:'Holding the stop',passed:'Passed',fallen:'Fall detected','timed-out':'Goal not met'}[walk.phase];
    const progress=walk.kind==='turn'?(walk.heading*180/Math.PI).toFixed(1)+'° heading · '+(walk.peakDrift*100).toFixed(1)+' cm peak drift'
      :walk.landings.length+' contacts · '+(walk.forward*100).toFixed(1)+' cm forward';
    $('walkStatus').textContent=phase+' · '+progress+' · '+walk.holdTime.toFixed(2)+' s hold';
  }else{
    $('walkStatus').textContent='';
  }
  const stand=coupledStanding;
  if(stand){
    const phase={settling:'Settling',holding:'Holding stance',passed:'Passed',fallen:'Fall detected',unstable:'Hold criteria missed'}[stand.phase];
    $('standStatus').textContent=phase+' · '+stand.holdTime.toFixed(2)+' / '+stand.holdDuration+' s hold · '+(100*stand.twoFootSupport).toFixed(0)+'% two-foot support';
  }else{
    $('standStatus').textContent='';
  }
  const [,x,y]=state.root.quaternion;
  const tilt=Math.acos(Math.max(-1,Math.min(1,1-2*(x*x+y*y))))*180/Math.PI;
  $('coupledState').textContent=[state.time.toFixed(2)+' s', 'root '+state.root.position[2].toFixed(3)+' m',
    'tilt '+tilt.toFixed(1)+'°', state.sceneContacts+' scene contacts', 'soles '+state.support.map(on=>on?'on':'off').join(' / ')].join(' · ');
  $('coupledTorque').textContent=Math.max(0,...state.torque.map(Math.abs)).toFixed(3)+' Nm peak actuator torque';
  if(!playback)hud({mode:coupledNavigation?'Route':coupledWalking?(coupledWalking.kind==='turn'?'Turn trial':'Walk trial'):coupledStanding?'Standing trial':'MuJoCo · full body',time:state.time,tiltDeg:tilt,support:state.support});
}
$('coupledOpen').onclick=()=>action(async()=>{
  $('coupledState').textContent='Loading the Microduck model and MuJoCo…';
  try{
    const result:CoupledSnapshot&{info:CoupledModelInfo}=await call('startCoupled',{initial:coupledInitial()});
    coupledActive=true;
    coupledInfo=result.info;
    target.visible=false;
    $('legend-name').textContent='Microduck · coupled full-body physics';
    $('engine').textContent='MuJoCo '+result.info.engine+' · coupled physics';
    $('coupledModel').textContent=result.info.bodies+' bodies · '+result.info.joints+' actuators · '+result.info.massKg.toFixed(3)+' kg'+(result.info.modelAgreement?' · Rumoca geometry checked ('+result.info.modelAgreement.poses+' poses)':'');
    displayCoupled(result,true);
  }catch(error){
    $('coupledState').textContent=String(error);
  }
});
$('coupledStep').onclick=()=>action(async()=>displayCoupled(await call('stepCoupled')));
$('coupledReset').onclick=()=>action(async()=>displayCoupled(await call('resetCoupled',{initial:coupledInitial()}),true));
async function playCoupled(){
  coupledRunning=true;
  controls();
  try{
    while(coupledRunning){
      const start=performance.now();
      if(pendingPush){const push=pendingPush;pendingPush=undefined;await applyLivePush(push);}
      displayCoupled(await call('stepCoupled'));
      if(coupledStanding?.done||coupledWalking?.done||coupledNavigation?.done)break;
      await new Promise(resolve=>setTimeout(resolve,Math.max(0,20-(performance.now()-start))));
    }
  }finally{
    coupledRunning=false;
  }
}
$('coupledRun').onclick=()=>action(playCoupled);
$('coupledStand').onclick=()=>action(async()=>{
  const roll=$<HTMLInputElement>('standRoll').valueAsNumber*Math.PI/180;
  displayCoupled(await call('standCoupled',{roll}),true);
  await playCoupled();
});
async function startReferenceTrial(kind:TrialKind|'route'){
  $('walkStatus').textContent='Loading the reference gait…';
  try{
    displayCoupled(await call('walkCoupled',{kind}),true);
    await playCoupled();
  }catch(error){
    $('walkStatus').textContent=String(error);
  }
}
$('coupledWalk').onclick=()=>action(()=>startReferenceTrial('walk'));
$('coupledTurn').onclick=()=>action(()=>startReferenceTrial('turn'));
$('coupledRoute').onclick=()=>action(()=>startReferenceTrial('route'));
$('coupledExport').onclick=()=>{
  if(!coupledInfo||!coupledTrace.length)return;
  download('microduck-coupled-trace.json',JSON.stringify({
    format:'microduck-coupled-trace',version:1,source:'simulation',model:coupledInfo,
    jointNames:profile.joints.map(joint=>joint.name),
    units:{time:'s',q:'rad',command:'rad',velocity:'rad/s',torque:'N m',position:'m'},
    quaternionOrder:'w,x,y,z',supportOrder:['left','right'],samples:coupledTrace,
    capped:coupledTrace.length===MAX_RECORDING,
    navigation:coupledNavigation?.replay?coupledNavigation:undefined,
    sensors:coupledSensors,sensorCapped:coupledSensors.length===MAX_COUPLED_SENSOR_CAPTURES,
  },null,coupledSensors.length?undefined:2));
};
$('coupledPause').onclick=()=>{coupledRunning=false;controls();};
$('coupledExit').onclick=()=>action(exitCoupled);
async function exitCoupled(){
  const result=await call('exitCoupled');
  coupledActive=false;
  coupledInfo=undefined;
  coupledPose=undefined;
  testBlock.visible=false;
  clearCoupledRecording();
  coupledStanding=undefined;
  coupledWalking=undefined;
  coupledNavigation=undefined;
  $('standStatus').textContent='';
  $('walkStatus').textContent='';
  $('replayRunStatus').textContent='';
  target.visible=true;
  $('engine').textContent='Rumoca '+compilerVersion+' · Modelica → WASM';
  $('legend-name').textContent=profile.name+' · motion prototype';
  $('coupledState').textContent='Simulation closed.';
  $('coupledModel').textContent='';
  $('coupledTorque').textContent='';
  update(result);
  setTarget();
}

async function stepOnce(){
  if(recording.length>=MAX_RECORDING)throw Error('Recording limit reached (3,000 steps). Export it, then reset the episode.');
  const result:RobotSnapshot&{motionSource:string}=await call('step',{dt:.02});update(result);
  const {frames:unused,motionSource:unusedSource,...sample}=result;recording.push(sample);
  if($<HTMLInputElement>('liveSensor').checked&&simulationTime-lastSensorTime>=SENSOR_INTERVAL-1e-9){captureSensor();if(lastCapture)recordedSensors.push(lastCapture);}
  $('recording-status').textContent=`${recording.length} steps · ${recordedSensors.length} sensor captures · dt=20 ms`;
  return result;
}
$('play').onclick=async()=>{
  if(busy||running||!ready)return;running=true;controls();let failed=false;
  $('status').textContent='Running Rumoca joint dynamics. Pause to edit targets.';
  try{while(running){const started=performance.now();await stepOnce();if(running)await new Promise(resolve=>setTimeout(resolve,Math.max(0,20-(performance.now()-started))));}}
  catch(error){failed=true;$('status').textContent=String(error);}
  finally{running=false;controls();if(!failed)$('status').textContent=`Paused at ${simulationTime.toFixed(2)} s.`;}
};
$('pause').onclick=()=>{running=false;$('status').textContent='Pausing after the current simulation step…';};
$('step').onclick=()=>action(async()=>{await stepOnce();$('status').textContent=`Advanced to ${simulationTime.toFixed(2)} s.`;});
$('resetMotion').onclick=()=>action(async()=>{const result=await call('resetMotion');clearRecords();update(result);setTarget();$('status').textContent='Episode reset: initial pose, zero velocity, time zero.';});
$('configureMotion').onclick=()=>action(async()=>{
  const parameters={...servoParameters};parameterFields.forEach(id=>{parameters[id]=Number($<HTMLInputElement>(id).value);});validateServo(parameters);
  const result=await call('configureMotion',{parameters});servoParameters=parameters;clearRecords();update(result);setTarget();$('status').textContent='Servo parameters applied. New episode starts from this pose.';
});
$<HTMLSelectElement>('effector').onchange=()=>setTarget();
axes.forEach(id=>{$<HTMLInputElement>(id).onchange=()=>{try{target.position.set(...numbers(['tx','ty','tz']));updateMount();invalidateCapture();}catch(error){$('status').textContent=String(error);}};});
$<HTMLSelectElement>('mount').onchange=()=>{updateMount();invalidateCapture();};
for(const id of ['sensor','levelLidar','configuredLidar']) $(id).onchange=()=>{updateMount();invalidateCapture();controls();};
$('solve').onclick=()=>action(async()=>{
  $('status').textContent='Solving bounded IK using Rumoca evaluations…';
  const result=await call('solve',{site:$<HTMLSelectElement>('effector').value,target:numbers(['tx','ty','tz']),animate:simulated()});
  if(!simulated()){clearRecords();motionSource='';}update(result);const s=result.solution;
  $('status').textContent=`${s.converged?'IK target found':'Closest IK target; requested position not reached'} · ${(s.error*1000).toFixed(2)} mm residual · ${s.iterations} iterations.${simulated()?' Press Run to move.':''}`;
});
$('reset').onclick=()=>action(async()=>{const result=await call('pose',{q:homePose(profile)});clearRecords();motionSource='';update(result);setTarget();$('status').textContent='Neutral pose restored; simulation clock reset.';});
$('capture').onclick=()=>action(async()=>captureSensor());
async function enableOcclusion(){
  const box=$<HTMLInputElement>('selfOcclusion');
  if(!box.checked||occlusionMeshes)return;
  $('sensor-status').textContent='Loading body meshes for self-occlusion…';
  try{await (occlusionLoading??=loadOcclusionMeshes());$('sensor-status').textContent='Self-occlusion on: rays that hit the robot body report no return.';}
  catch(error){occlusionLoading=undefined;box.checked=false;$('sensor-status').textContent=String(error);}
  box.dataset.ready=occlusionMeshes?'true':'false';
}
$('selfOcclusion').onchange=()=>void enableOcclusion();
$('benchmark').onclick=()=>action(async()=>{
  const seed=Number($<HTMLInputElement>('seed').value);if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Seed must be a uint32');
  $('status').textContent='Running a seeded reaching episode in Rumoca…';
  const result=await call('benchmark',{seed,site:$<HTMLSelectElement>('effector').value});clearRecords();lastRollout=result.rollout;update(result);setTarget(lastRollout!.initial.goal);
  const summary=lastRollout!.summary;$('status').textContent=`Reach baseline ${summary.terminated?'succeeded':'hit the time limit'} · ${(summary.finalDistance*1000).toFixed(2)} mm final error · ${summary.steps} steps. Rollout ready to export.`;
});
function download(name:string,data:string,type='application/json'){
  const url=URL.createObjectURL(new Blob([data],{type})),a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
}
initTraceComparison(download);
function renderNavigationReport(report:NavigationBenchmarkReport){
  const {casesCompleted,casesRequested,summary}=report;
  const counts=summary.counts;
  $('navBenchmarkSummary').textContent=casesCompleted+'/'+casesRequested+' tested · '+counts.passed+' passed'+
    (summary.completionRate===null?'':' ('+(100*summary.completionRate).toFixed(0)+'%)')+
    ' · '+counts.fallen+' falls · '+counts['tracking-lost']+' tracking losses · '+counts['timed-out']+' timeouts · '+
    counts['plan-failed']+' plan failures · '+counts['goal-miss']+' goal misses'+
    (summary.meanTrueGoalErrorMetres===null?'':' · '+(100*summary.meanTrueGoalErrorMetres).toFixed(1)+' cm mean end error');
  const labels={passed:'Passed',fallen:'Fell','tracking-lost':'Tracking lost','timed-out':'Timeout','plan-failed':'Plan failed','goal-miss':'Goal miss'};
  $('navBenchmarkRows').replaceChildren(...report.results.map(result=>{
    const row=document.createElement('tr');
    const error=result.trueGoalErrorMetres===null?'—':(100*result.trueGoalErrorMetres).toFixed(1)+' cm';
    for(const value of [String(result.scenario.seed),labels[result.outcome],error]){
      const cell=document.createElement('td');
      cell.textContent=value;
      row.append(cell);
    }
    return row;
  }));
  $('navBenchmarkResults').hidden=casesCompleted===0;
}
$('navBenchmarkRun').onclick=()=>action(async()=>{
  navigationReport=undefined;
  $('navBenchmarkResults').hidden=true;
  $('navBenchmarkSummary').textContent='';
  $('navBenchmarkStatus').textContent='Loading benchmark…';
  benchmarkRunning=true;
  controls();
  let opened=false;
  try{
    const seed=$<HTMLInputElement>('navBenchmarkSeed').valueAsNumber;
    let report:NavigationBenchmarkReport=await call('beginNavigationBenchmark',{seed});
    opened=true;
    while(benchmarkRunning&&report.casesCompleted<report.casesRequested){
      $('navBenchmarkStatus').textContent='Running trial '+(report.casesCompleted+1)+' of '+report.casesRequested+'…';
      report=await call('nextNavigationCase');
      navigationReport=report;
      renderNavigationReport(report);
    }
    $('navBenchmarkStatus').textContent=report.casesCompleted===report.casesRequested?'Benchmark complete.':'Benchmark stopped. Partial results are available.';
  }catch(error){
    $('navBenchmarkStatus').textContent=String(error);
  }finally{
    benchmarkRunning=false;
    if(opened)await call('endNavigationBenchmark');
  }
});
$('navBenchmarkStop').onclick=()=>{
  benchmarkRunning=false;
  controls();
  $('navBenchmarkStatus').textContent='Stopping after the current trial…';
};
$('navBenchmarkExport').onclick=()=>{
  if(navigationReport)download('microduck-navigation-benchmark.json',JSON.stringify(navigationReport,null,2));
};

$('model').onclick=()=>download(motionSource?'RobotServos.mo':'RobotKinematics.mo',motionSource||source,'text/plain');
$('rollout').onclick=()=>{if(lastRollout)download('rumoca-reach-rollout.json',JSON.stringify({...lastRollout,profile,compilerVersion,servoParameters,modelicaSource:motionSource},null,2));};
$('recording').onclick=()=>download('rumoca-motion-recording.json',JSON.stringify({format:'rumoca-motion-recording',version:1,profile,compilerVersion,servoParameters,modelicaSource:motionSource,units:{time:'s',q:'rad',velocity:'rad/s',torque:'Nm'},dt:.02,states:recording,sensors:recordedSensors},null,2));
$('export').onclick=()=>action(async()=>{
  // Compliant stops may briefly overshoot; an editable pose must obey limits.
  const pose=q.map((v,i)=>Math.max(profile.joints[i].limits[0],Math.min(v,profile.joints[i].limits[1])));
  download('robot-experiment.json',JSON.stringify({version:2,profile,q:pose,measuredQ:q,command:commands,servoParameters,sensor:lastCapture??null,mount:{kind:$<HTMLSelectElement>('sensor').value,frame:Number($<HTMLSelectElement>('mount').value),offset:numbers(['sx','sy','sz']),rpyDegrees:numbers(['sr','sp','sw'])},restoreSemantics:'pose clamped to joint limits and settings only; time and velocities reset; measuredQ preserves the captured pose'},null,2));
});
$('import').onclick=()=>$<HTMLInputElement>('file').click();
$<HTMLInputElement>('file').onchange=()=>action(async()=>{
  const file=$<HTMLInputElement>('file').files?.[0];if(!file)return;if(file.size>2000000)throw Error('Profile limit: 2 MB');
  const data=JSON.parse(await file.text()),p=validateProfile(data.profile??data);
  if(data.q)validatePose(p,data.q);if(data.command)validatePose(p,data.command);if(data.servoParameters)validateServo(data.servoParameters);
  await load(p);if(data.q)update(await call('pose',{q:data.q}));
  if(data.servoParameters){servoParameters=validateServo(data.servoParameters);update(await call('configureMotion',{parameters:servoParameters}));parameterFields.forEach(id=>{$<HTMLInputElement>(id).value=String(servoParameters[id]);});}
  if(data.command)update(await call('target',{q:data.command}));
  if(data.mount&&Number.isInteger(data.mount.frame)&&data.mount.frame>=0&&data.mount.frame<frames.length&&[data.mount.offset,data.mount.rpyDegrees].every(v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite))){
    $<HTMLSelectElement>('mount').value=String(data.mount.frame);if(['depth','lidar'].includes(data.mount.kind))$<HTMLSelectElement>('sensor').value=data.mount.kind;
    ['sx','sy','sz'].forEach((id,i)=>{$<HTMLInputElement>(id).value=String(data.mount.offset[i]);});['sr','sp','sw'].forEach((id,i)=>{$<HTMLInputElement>(id).value=String(data.mount.rpyDegrees[i]);});updateMount();
  }
  setTarget();$<HTMLInputElement>('file').value='';$('status').textContent='Restored pose and settings at time zero. Transient velocities are not resumed.';
});
async function runStepping(routeRequest?:{points:Point2[];radius:number;evidence:number[]},standing=false){
  steppingSetup={initialRoll:Number($<HTMLInputElement>('initialRoll').value)*Math.PI/180,balanceEnabled:$<HTMLInputElement>('balanceFeedback').checked,standing};
  const initial:SteppingState&{contactSource:string;route?:StraightRoute}=await call('startStepping',{route:routeRequest,...steppingSetup});executedRoute=initial.route;contactModel=initial.contactSource;steppingServo='';steppingRecords=[];steppingJoints=[];steppingPreview=true;steppingRunning=true;clearRecords();if(!routeRequest){mapping.reset();sweepSource='';plannedRoute=[];}drawMap();controls();
  const display=(s:SteppingState)=>{update(s.robot);footprints.forEach((m,i)=>{m.visible=true;m.position.set(...s.feet[i]);const [w,x,y,z]=s.base.quaternion;m.quaternion.set(x,y,z,w);(m.material as THREE.MeshBasicMaterial).color.setHex((i===0?s.base.leftN:s.base.rightN)>.3?0x4ee0c5:0xffcc69);});
    $('stepping-status').textContent=`${s.phase} · ${s.steps}/${s.totalSteps} steps · t=${s.base.time.toFixed(2)} s · tilt ${(Math.acos(Math.max(-1,Math.min(1,s.base.rotation[8])))*180/Math.PI).toFixed(1)}° · contact ${s.base.leftN.toFixed(1)} / ${s.base.rightN.toFixed(1)} N · support-box margin ${(s.supportMargin*1000).toFixed(1)} mm · IK ${(s.ikError*1000).toFixed(1)} mm${s.routeError===null?'':' · goal '+(s.routeError*1000).toFixed(1)+' mm'}`;
  };
  display(initial);
  try{while(steppingRunning){const started=performance.now(),s:SteppingState&{servoSource:string}=await call('stepGait');steppingServo=s.servoSource;display(s);
    const {robot,servoSource:unusedServo,...state}=s;steppingRecords.push(state);steppingJoints.push({q:robot.q,velocity:robot.velocity,torque:robot.torque});
    if(s.done){$('status').textContent=s.phase!=='complete'?`Experiment stopped: ${s.phase}. The body was not forced upright. Return to joint lab to reset.`:standing?'Two-second free-body balance test completed.':executedRoute?'Route completed within 5 mm of the goal. Return to joint lab to resume normal controls.':'Four reduced-order steps completed. Return to joint lab to resume normal controls.';break;}
    if(steppingRecords.length>=2200)throw Error('Stepping time limit reached');
    await new Promise(resolve=>setTimeout(resolve,Math.max(0,20-(performance.now()-started))));
  }}catch(error){$('stepping-status').textContent=`Stopped: ${String(error)}`;throw error;}
  finally{steppingRunning=false;controls();}
}
$('standTest').onclick=()=>action(()=>runStepping(undefined,true));
$('startStepping').onclick=()=>action(()=>runStepping());
$('followRoute').onclick=()=>action(async()=>{
 const radius=Number($<HTMLInputElement>('routeRadius').value);compileStraightRoute(plannedRoute,radius,occupancy);
 await runStepping({points:plannedRoute.map(p=>[...p]),radius,evidence:Array.from(occupancy.evidence)});
});
$('stopStepping').onclick=()=>{steppingRunning=false;$('status').textContent='Stopping after the current contact step.';};
$('exitStepping').onclick=()=>action(async()=>{const result=await call('exitStepping');steppingPreview=false;footprints.forEach(m=>m.visible=false);update(result);setTarget();$('status').textContent='Returned to the saved joint-lab state.';});
$('exportStepping').onclick=()=>download('rumoca-stepping.json',JSON.stringify({format:'rumoca-reduced-order-stepping',version:3,profile,compilerVersion,dt:.02,physicsDt:.005,route:executedRoute,setup:steppingSetup,assumptions:{...FREE_BODY_PARAMETERS,orientation:'free quaternion rigid-body rotation; contact torques only',supportHalfSizeMetres:[.03,.018],model:'separate joint servos and floating rigid body; uncalibrated; only short straight +X route execution'},contactModel,servoModel:steppingServo,states:steppingRecords,joints:steppingJoints},null,2));
function showTracking(record:MappingSession['history'][number]|undefined){
  $('tracking-status').textContent=record?`Position drift ${(record.positionError*1000).toFixed(1)} mm · yaw drift ${(record.yawError*180/Math.PI).toFixed(2)}° · residual ${(record.rmse*1000).toFixed(1)} mm · ${(record.overlap*100).toFixed(0)}% overlap`:'Ground-truth mapping. Select LiDAR odometry to estimate motion.';
}
$<HTMLSelectElement>('poseMode').onchange=()=>{mapping.reset($<HTMLSelectElement>('poseMode').value as 'truth'|'estimated');sweepSource='';plannedRoute=[];drawMap();$('tracking-status').textContent='Map reset. First valid scan establishes the pose anchor.';};
$('sweep').onclick=()=>action(async()=>{
  const sweep=await call('sensorSweep');mapping.reset('estimated');sweepSource=sweep.source;$<HTMLSelectElement>('poseMode').value='estimated';plannedRoute=[];
  scene.updateMatrixWorld(true);
  try{for(const sample of sweep.samples){const scan=sampleSensor(sample.frame,'lidar',obstacles);showTracking(mapping.integrate(scan,sample.time));drawMap();await new Promise(resolve=>setTimeout(resolve,20));}
    $('map-status').textContent=`${occupancy.scans} scans from a Rumoca virtual sensor sweep. Export map includes drift history and Modelica. Clear map before switching back to the mounted sensor.`;
  }catch(error){$('map-status').textContent=String(error);throw error;}
});
function drawMap(){drawOccupancy('map-view',occupancy,mapping.history,plannedRoute);}
function drawOccupancy(canvasId:string,occupancy:Pick<OccupancyMap,'size'|'origin'|'resolution'|'evidence'>|LidarReplayReport['map'],
    history:MappingSession['history'],plannedRoute:Point2[]=[],zoomToMap=false):(p:Point2)=>number[]{
  const canvas=$<HTMLCanvasElement>(canvasId),ctx=canvas.getContext('2d')!;
  const {size,origin,resolution,evidence}=occupancy;
  let left=0,bottom=0,span=size;
  if(zoomToMap){
    let minX=size,minY=size,maxX=-1,maxY=-1;
    evidence.forEach((value,i)=>{
      if(!value)return;
      const x=i%size,y=Math.floor(i/size);
      minX=Math.min(minX,x);maxX=Math.max(maxX,x);
      minY=Math.min(minY,y);maxY=Math.max(maxY,y);
    });
    if(maxX>=0){
      span=Math.min(size,Math.max(maxX-minX,maxY-minY)+7);
      left=Math.max(0,Math.min(size-span,Math.floor((minX+maxX+1-span)/2)));
      bottom=Math.max(0,Math.min(size-span,Math.floor((minY+maxY+1-span)/2)));
    }
  }
  const scale=canvas.width/span;
  for(let y=bottom;y<bottom+span;y++)for(let x=left;x<left+span;x++){
    const value=evidence[y*size+x];
    ctx.fillStyle=value>0?'#111923':value<0?'#bcd9d4':'#53616e';
    ctx.fillRect((x-left)*scale,(bottom+span-1-y)*scale,Math.ceil(scale),Math.ceil(scale));
  }
  const pixel=(p:Point2)=>[((p[0]-origin[0])/resolution-left)*scale,
    canvas.height-((p[1]-origin[1])/resolution-bottom)*scale];
  const drawPath=(points:Point2[],color:string,width:number)=>{
    if(!points.length)return;
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();
    points.forEach((p,i)=>{const [x,y]=pixel(p);if(i)ctx.lineTo(x,y);else ctx.moveTo(x,y);});
    ctx.stroke();
  };
  for(const [key,color] of [['truth','#49e3d1'],['estimate','#f17fca']] as const){
    drawPath(history.map(record=>[record[key].x,record[key].y]),color,2);
  }
  if(plannedRoute.length){
    drawPath(plannedRoute,'#7f5412',4);
    drawPath(plannedRoute,'#ffcc69',2);
    ctx.fillStyle='#ffcc69';
    for(const point of [plannedRoute[0],plannedRoute.at(-1)!]){
      const [x,y]=pixel(point);ctx.beginPath();ctx.arc(x,y,3,0,2*Math.PI);ctx.fill();
    }
  }else if(!zoomToMap){
    ctx.fillStyle='#49e3d1';const [x,y]=pixel([0,0]);ctx.fillRect(x-2,y-2,4,4);
  }
  return pixel;
}
function drawReplayMap(){
  if(!lidarReplay)return;
  const pixel=drawOccupancy('replayMap',lidarReplay.map,lidarReplay.map.history,replayRoute?.points,true);
  const ctx=$<HTMLCanvasElement>('replayMap').getContext('2d')!,history=lidarReplay.map.history;
  if(replayRoute&&replayPlan){
    // Roadmap C5: the start pose, and for body routes the outline at the start and at each waypoint, facing its leg.
    const points=replayRoute.points,[sx,sy]=pixel(points[0]);
    const [hx,hy]=pixel([points[0][0]+.08*Math.cos(replayPlan.initialYaw),points[0][1]+.08*Math.sin(replayPlan.initialYaw)]);
    ctx.strokeStyle='#ffcc69';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(sx,sy);ctx.lineTo(hx,hy);ctx.stroke();
    if(replayPlan.planner==='body'){
      ctx.strokeStyle='rgba(255,204,105,.8)';ctx.lineWidth=1;
      points.forEach((p,i)=>{
        const yaw=i?Math.atan2(p[1]-points[i-1][1],p[0]-points[i-1][0]):replayPlan!.initialYaw,c=Math.cos(yaw),n=Math.sin(yaw);
        ctx.beginPath();
        replayPlan!.outline.forEach(([x,y],k)=>{const [px,py]=pixel([p[0]+c*x-n*y,p[1]+n*x+c*y]);if(k)ctx.lineTo(px,py);else ctx.moveTo(px,py);});
        ctx.closePath();ctx.stroke();
      });
    }
  }
  if(loopClosure){
    // Accepted closures join the corrected keyframe poses they matched; the corrected path is drawn over them.
    ctx.strokeStyle='#ff9f43';ctx.lineWidth=2;
    for(const a of loopClosure.attempts.filter(a=>a.verdict==='accepted')){
      const [p,q]=[loopClosure.poses[loopClosure.keyframeScans[a.from]],loopClosure.poses[loopClosure.keyframeScans[a.to]]];
      const [x0,y0]=pixel([p.x,p.y]),[x1,y1]=pixel([q.x,q.y]);ctx.beginPath();ctx.moveTo(x0,y0);ctx.lineTo(x1,y1);ctx.stroke();
    }
    ctx.strokeStyle='#9be15d';ctx.lineWidth=2;ctx.beginPath();
    loopClosure.poses.forEach((p,i)=>{const [x,y]=pixel([p.x,p.y]);if(i)ctx.lineTo(x,y);else ctx.moveTo(x,y);});ctx.stroke();
  }
  if(relocalization&&relocalization.lostAt<history.length){
    const lost=history[relocalization.lostAt].estimate,[lx,ly]=pixel([lost.x,lost.y]);
    ctx.strokeStyle='#ff5d5d';ctx.lineWidth=2;ctx.beginPath();
    ctx.moveTo(lx-5,ly-5);ctx.lineTo(lx+5,ly+5);ctx.moveTo(lx+5,ly-5);ctx.lineTo(lx-5,ly+5);ctx.stroke();
    const at=relocalization.attempts.at(-1);
    const marker=(pose:{x:number;y:number;yaw:number},color:string,radius:number)=>{
      const [x,y]=pixel([pose.x,pose.y]),[hx,hy]=pixel([pose.x+.08*Math.cos(pose.yaw),pose.y+.08*Math.sin(pose.yaw)]);
      ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();ctx.arc(x,y,radius,0,2*Math.PI);ctx.moveTo(x,y);ctx.lineTo(hx,hy);ctx.stroke();
    };
    if(at&&at.index<history.length)marker(history[at.index].truth,'#49e3d1',6);
    if(relocalization.pose)marker(relocalization.pose,'#ffffff',4);
  }
}
function clearLoopLab(){
  loopClosure=undefined;relocalization=undefined;
  $('loopClosureStatus').textContent='';$('relocalizationStatus').textContent='';
}
function clearObstacleScenarios(){
  obstacleReport=undefined;
  $('obstacleScenariosStatus').textContent='';
}
function clearDetourScenarios(){
  detourReport=undefined;$('detourScenariosStatus').textContent='';
}
function clearReplayRoute(){
  replayRoute=undefined;replayPlan=undefined;
  $('replayRouteStatus').textContent='';
}

async function readReplayFile(){
  const file=$<HTMLInputElement>('replayFile').files?.[0];
  if(!file)throw Error('Choose a coupled simulation trace.');
  if(file.size>16*1024*1024)throw Error('Use a simulation trace under 16 MB.');
  return JSON.parse(await file.text());
}
function clearLidarStress(){
  lidarStress=undefined;
  $('lidarStressTable').hidden=true;
  $('lidarStressStatus').textContent='';
}
$<HTMLInputElement>('replayFile').onchange=()=>{
  lidarReplay=undefined;
  clearLoopLab();
  clearObstacleScenarios();
  clearDetourScenarios();
  clearReplayRoute();
  clearLidarStress();
  $('replayStatus').textContent='';
  $('replayMap').hidden=true;
  controls();
};
$('replayLidar').onclick=()=>action(async()=>{
  lidarReplay=undefined;
  clearLoopLab();
  clearObstacleScenarios();
  clearDetourScenarios();
  clearReplayRoute();
  $('replayMap').hidden=true;
  $('replayStatus').textContent='Replaying LiDAR scans…';
  try {
    const result:LidarReplayReport=await call('replayLidar',{trace:await readReplayFile()});
    lidarReplay=result;
    const last=result.map.history.at(-1);
    const summary=[`${result.map.scans} scans mapped`,`${result.skipped.length} skipped`];
    if(result.loss)summary.push(`Tracking failed at ${result.loss.time.toFixed(2)} s (${result.loss.detail})`);
    if(last)summary.push(`${(last.positionError*100).toFixed(2)} cm position error at ${last.time?.toFixed(2)} s`);
    else summary.push('No usable level LiDAR scans');
    $('replayStatus').textContent=summary.join(' · ');
    $('replayMap').hidden=false;
    drawReplayMap();
    if(result.loss||result.map.history.length<2){
      $('replayRouteStatus').textContent='Route preview requires two mapped scans with tracking intact.';
    }
  } catch(error) {$('replayStatus').textContent=String(error);}
});
$('closeLoops').onclick=()=>action(async()=>{
  loopClosure=undefined;
  $('loopClosureStatus').textContent='Closing loops…';
  try {
    const result:LabLoopClosure=await call('closeLoops',{trace:await readReplayFile()});
    loopClosure=result;
    const cm=(m:number)=>(m*100).toFixed(2)+' cm';
    const parts=[`${result.attempts.length} closure attempts`,`${result.accepted} accepted`,`${result.falseClosures} false`];
    if(result.final)parts.push(`final error ${cm(result.final.odometry.metres)} with odometry, ${cm(result.final.closed.metres)} with closures`);
    if(!result.attempts.length)parts.push('the path never revisits a mapped place after 1 m of travel');
    if(result.trackingLoss)parts.push('tracking was lost during the replay');
    $('loopClosureStatus').textContent=parts.join(' · ');
  } catch(error) {$('loopClosureStatus').textContent=error instanceof Error?error.message:String(error);}
  drawReplayMap();
});
$('exportLoopClosure').onclick=()=>{if(loopClosure)download('microduck-loop-closure.json',JSON.stringify(loopClosure,null,2));};
$('lossSeed').oninput=()=>{relocalization=undefined;$('relocalizationStatus').textContent='';drawReplayMap();controls();};
$('relocalize').onclick=()=>action(async()=>{
  relocalization=undefined;
  $('relocalizationStatus').textContent='Relocalizing…';
  try {
    const seed=$<HTMLInputElement>('lossSeed').valueAsNumber;
    if(!Number.isInteger(seed)||seed<0)throw Error('Use a whole-number seed.');
    const result:LabRelocalization=await call('relocalize',{trace:await readReplayFile(),seed});
    relocalization=result;
    const lost=`Lost at scan ${result.lostAt}, ${result.gap} scans dropped`;
    if(result.status==='relocalized'){
      const at=result.attempts.at(-1)!;
      $('relocalizationStatus').textContent=`${lost} · relocalized at scan ${at.index} after ${result.attempts.length} attempt${result.attempts.length>1?'s':''}`+
        ` · ${(result.error!.metres*100).toFixed(2)} cm and ${(result.error!.radians*180/Math.PI).toFixed(2)}° from truth`+
        (result.resumed?` · tracking resumed to the end, ${(result.resumed.finalError.metres*100).toFixed(2)} cm final error`:'');
    } else {
      const reasons=[...new Set(result.attempts.map(a=>a.reason).filter(Boolean))];
      $('relocalizationStatus').textContent=`${lost} · tracking-lost after ${result.attempts.length} attempts`+(reasons.length?` (${reasons.join('; ')})`:'');
    }
  } catch(error) {$('relocalizationStatus').textContent=error instanceof Error?error.message:String(error);}
  drawReplayMap();
});
$('exportRelocalization').onclick=()=>{if(relocalization)download('microduck-relocalization.json',JSON.stringify(relocalization,null,2));};
$('exportLidarReplay').onclick=()=>{
  if(lidarReplay)download('microduck-lidar-replay.json',JSON.stringify({...lidarReplay,route:replayRoute},null,2));
};
for(const id of ['replayStart','replayGX','replayGY','replayRadius','replaySX','replaySY','replaySH']){
  $(id).oninput=()=>{clearReplayRoute();drawReplayMap();controls();};
}
$('planReplayRoute').onclick=()=>action(async()=>{
  if(!lidarReplay)return;
  clearReplayRoute();
  const goal:Point2=[$<HTMLInputElement>('replayGX').valueAsNumber,$<HTMLInputElement>('replayGY').valueAsNumber];
  const choice=$<HTMLSelectElement>('replayStart').value,start=choice==='last'?'last':'first';
  const radius=$<HTMLInputElement>('replayRadius').valueAsNumber;
  const describe=(route:ReplayRoute)=>`${route.points.length} waypoints · ${route.distanceMetres.toFixed(2)} m · ${Math.round(radius*100)} cm footprint radius`;
  // Trace-pose circle previews keep their main-thread path; chosen poses and circle refusals plan in the worker (roadmap C5).
  let circleError:unknown;
  if(choice!=='chosen'){
    try {replayRoute=planReplayRoute(lidarReplay,start,goal,radius);}catch(error){circleError=error;}
  }
  if(!replayRoute){
    const chosen={at:'chosen' as const,x:$<HTMLInputElement>('replaySX').valueAsNumber,y:$<HTMLInputElement>('replaySY').valueAsNumber,
      yaw:$<HTMLInputElement>('replaySH').valueAsNumber*Math.PI/180};
    try {
      const lab=await call('planLabRoute',{start:choice==='chosen'?chosen:{at:start},goal,radius});
      replayRoute=lab.route;replayPlan={planner:lab.planner,circleRefusal:lab.circleRefusal,outline:lab.outline,initialYaw:lab.initial.yaw};
      $('replayRouteStatus').textContent=lab.planner==='body'?
        `Body planner (circle refused: ${lab.circleRefusal}) · ${lab.route.points.length-1} waypoints from heading ${(lab.initial.yaw*180/Math.PI).toFixed(0)}° · ${lab.route.distanceMetres.toFixed(2)} m`:
        'Circle planner · '+describe(lab.route);
    } catch(error) {
      const message=error instanceof Error?error.message:String(error);
      $('replayRouteStatus').textContent=circleError?`${circleError instanceof Error?circleError.message:String(circleError)} Body planner: ${message}`:message;
    }
  } else $('replayRouteStatus').textContent=describe(replayRoute);
  drawReplayMap();
});
$('runReplayRoute').onclick=()=>action(async()=>{
  if(!replayRoute)return;
  $('replayRunStatus').textContent='Checking the previewed route against a fresh scan…';
  try {
    const chosen=replayRoute.startAt==='chosen'?{at:'chosen',x:replayRoute.requestedStart[0],y:replayRoute.requestedStart[1],
      yaw:replayPlan!.initialYaw}:undefined;
    const result:NavigationSnapshot&{info:CoupledModelInfo}=await call('startReplayRoute',{
      goal:replayRoute.requestedGoal,radius:replayRoute.footprintRadiusMetres,
      ...(replayPlan?{start:chosen??{at:replayRoute.startAt}}:{}),
      injectObstacle:$<HTMLInputElement>('replayTestBlock').checked,
      resumeAfterObstacle:$<HTMLInputElement>('replayResume').checked,
      push:$<HTMLInputElement>('replayPush').checked?{atSeconds:$<HTMLInputElement>('replayPushAt').valueAsNumber,
        speed:$<HTMLInputElement>('replayPushSpeed').valueAsNumber,headingDeg:$<HTMLInputElement>('replayPushHeading').valueAsNumber}:undefined,
    });
    coupledInfo=result.info;
    displayCoupled(result,true);
    await playCoupled();
  } catch(error) {$('replayRunStatus').textContent=error instanceof Error?error.message:String(error);}
});
$('go1Check').onclick=()=>action(async()=>{
  const status=$('go1Status');
  status.textContent='Loading Go1 files and checking hashes…';
  try {
    const result=await call('go1Check');
    const {summary:s,modelAgreement:m}=result;
    status.textContent=`${result.passed?'Passed':'Failed'}: ${result.hashesChecked} files match their hashes; Rumoca geometry checked (${m.poses} poses, max ${m.maxPositionErrorMetres.toExponential(1)} m); `+
      `walked ${s.forwardMetres.toFixed(2)} m in ${s.seconds.toFixed(2)} s, max tilt ${s.maxTiltDegrees.toFixed(1)}°, lowest trunk ${s.minHeightMetres.toFixed(3)} m. ${result.engine}.`;
  } catch(error) {status.textContent='Error: '+String(error);throw error;}
});
$('recoveryRun').onclick=()=>action(async()=>{
  recoveryReport=undefined;
  $('recoveryTable').hidden=true;
  const status=$('recoveryStatus');
  status.textContent='Running push-recovery episodes in a separate simulation…';
  try {
    const report:RecoveryComparison=await call('runRecoveryComparison');
    recoveryReport=report;
    const count=(list:typeof report.baseline)=>`${list.filter(o=>o.success).length} recovered, ${list.filter(o=>o.fallen).length} fell`;
    status.textContent=`${report.seeds.length} held-out pushes: baseline ${count(report.baseline)}; trained policy ${count(report.candidate)}; stepping ${count(report.stepping)}; stepping then back to stance ${count(report.handBack)}; two pushes ${count(report.repeated)}.`;
    renderRecoveryTable(report);
  } catch(error) {status.textContent=error instanceof Error?error.message:String(error);}
});
$('recoveryExport').onclick=()=>{
  if(recoveryReport)download('microduck-push-recovery.json',JSON.stringify(recoveryReport,null,2));
};
$('obstacleScenariosRun').onclick=()=>action(async()=>{
  clearObstacleScenarios();
  const status=$('obstacleScenariosStatus');
  status.textContent='Running six isolated simulation scenarios…';
  try {
    const report:ObstacleScenariosReport=await call('runObstacleScenarios');
    obstacleReport=report;
    const matched=report.results.filter(result=>result.matches).length;
    status.textContent=`${matched}/${report.results.length} expected outcomes matched.`;
  } catch(error) {status.textContent=error instanceof Error?error.message:String(error);}
});
$('obstacleScenariosExport').onclick=()=>{
  if(obstacleReport)download('microduck-obstacle-scenarios.json',JSON.stringify(obstacleReport,null,2));
};
$('detourScenariosRun').onclick=()=>action(async()=>{
  clearDetourScenarios();
  const status=$('detourScenariosStatus');
  status.textContent='Running isolated detour scenarios…';
  try {
    const report:DetourScenariosReport=await call('runDetourScenarios');
    detourReport=report;
    const matched=report.results.filter(result=>result.matches).length;
    status.textContent=`${matched}/${report.results.length} expected outcomes matched.`;
  } catch(error) {status.textContent=error instanceof Error?error.message:String(error);}
});
$('detourScenariosExport').onclick=()=>{
  if(detourReport)download('microduck-detour-scenarios.json',JSON.stringify(detourReport,null,2));
};
$<HTMLInputElement>('lidarStressSeed').onchange=()=>{clearLidarStress();controls();};
$('stressLidarReplay').onclick=()=>action(async()=>{
  clearLidarStress();
  $('lidarStressStatus').textContent='Running five replay conditions…';
  try {
    const seed=$<HTMLInputElement>('lidarStressSeed').valueAsNumber;
    const result:LidarReplayStressReport=await call('stressLidarReplay',{trace:await readReplayFile(),seed});
    const rows=result.trials.map(trial=>{
      const row=document.createElement('tr');
      const time=trial.lastTrackedTimeSeconds,error=trial.lastPositionErrorMetres;
      const state=trial.trackingLoss?`Lost at ${trial.trackingLoss.time.toFixed(2)} s`:'Finished';
      const label=`${trial.name} (${trial.noiseHalfWidthMetres*1000} mm, ${trial.missedReturnProbability*100}% missed)`;
      for(const value of [label,String(trial.scansMapped),time===null?'—':`${time.toFixed(2)} s`,
          error===null||trial.scansMapped<2?'—':`${(error*100).toFixed(2)} cm`,state]){
        const cell=document.createElement('td');
        cell.textContent=value;
        row.append(cell);
      }
      return row;
    });
    lidarStress=result;
    $('lidarStressRows').replaceChildren(...rows);
    $('lidarStressTable').hidden=false;
    $('lidarStressStatus').textContent=`Seed ${seed} · Position errors are measured at each run’s last tracked scan.`;
  } catch(error) {$('lidarStressStatus').textContent=String(error);}
});
$('exportLidarStress').onclick=()=>{
  if(lidarStress)download('microduck-lidar-replay-stress.json',JSON.stringify(lidarStress,null,2));
};
$('mapSensor').onclick=()=>action(async()=>{
  $<HTMLSelectElement>('sensor').value='lidar';$<HTMLSelectElement>('mount').value=String(profile.links.findIndex(l=>l.parent===null));
  ['sx','sy','sr','sp','sw'].forEach(id=>{$<HTMLInputElement>(id).value='0';});$<HTMLInputElement>('sz').value='.1';
  mapping.reset();sweepSource='';plannedRoute=[];drawMap();updateMount();invalidateCapture();$('map-status').textContent='Level LiDAR selected, 0.1 m above root. Click Capture sensor.';
});
$('clearMap').onclick=()=>action(async()=>{mapping.reset();sweepSource='';plannedRoute=[];drawMap();$('map-status').textContent='Map cleared. Capture a level LiDAR scan.';});
$('planRoute').onclick=()=>action(async()=>{
  plannedRoute=[];drawMap();
  const read=(id:string)=>{const v=$<HTMLInputElement>(id).value;if(!v.trim()||!Number.isFinite(Number(v)))throw Error('Enter finite route settings');return Number(v);};
  try{plannedRoute=occupancy.plan([read('routeSX'),read('routeSY')],[read('routeGX'),read('routeGY')],read('routeRadius'));drawMap();$('map-status').textContent=`Route preview: ${plannedRoute.length} cell centers; unknown cells blocked. Follow short route supports +X only, up to 10 cm.`;}catch(error){$('map-status').textContent=String(error);}
});
['routeSX','routeSY','routeGX','routeGY','routeRadius'].forEach(id=>{$<HTMLInputElement>(id).onchange=()=>{plannedRoute=[];drawMap();$('map-status').textContent='Route settings changed. Plan again.';};});
$('exportMap').onclick=()=>download('robot-occupancy-map.json',JSON.stringify({...mapping.export(),sweepModelica:sweepSource||undefined,route:plannedRoute,footprintRadius:plannedRoute.length?Number($<HTMLInputElement>('routeRadius').value):null,routeSemantics:'cell-center path on a horizontal sensor slice; limited upright route experiment available'},null,2));
// ---- Tabs ----
function showTab(name:string){
  document.querySelectorAll<HTMLButtonElement>('.tabs .tab').forEach(tab=>{const on=tab.dataset.tab===name;tab.classList.toggle('active',on);tab.setAttribute('aria-selected',String(on));tab.tabIndex=on?0:-1;});
  document.querySelectorAll<HTMLElement>('.tab-panel').forEach(panel=>panel.classList.toggle('active',panel.dataset.panel===name));
}
document.querySelectorAll<HTMLButtonElement>('.tabs .tab').forEach((tab,i,all)=>{
  tab.onclick=()=>showTab(tab.dataset.tab!);
  tab.onkeydown=event=>{
    const step=event.key==='ArrowRight'?1:event.key==='ArrowLeft'?-1:0;if(!step)return;
    const next=all[(i+step+all.length)%all.length];next.focus();showTab(next.dataset.tab!);event.preventDefault();
  };
});
document.querySelectorAll<HTMLButtonElement>('[data-goto]').forEach(link=>{link.onclick=()=>{showTab(link.dataset.goto!);(document.querySelector('#lidarReplay') as HTMLDetailsElement).open=true;};});

// ---- Viewport HUD ----
function hud(state:{mode:string;time:number;tiltDeg?:number;support?:readonly boolean[]}){
  $('hudMode').textContent=state.mode;
  $('hudTime').textContent=state.time.toFixed(2)+' s';
  const tilt=state.tiltDeg;
  $('hudTilt').textContent=tilt===undefined?'—':tilt.toFixed(1)+'°';
  const bar=$('hudTiltBar');bar.style.width=tilt===undefined?'0':Math.min(100,tilt/45*100)+'%';
  bar.className=tilt===undefined?'':tilt<5?'ok':tilt<20?'warn':'bad';
  (['hudLeft','hudRight'] as const).forEach((id,i)=>$(id).classList.toggle('on',state.support?.[i]===true));
}

// ---- Push direction controls ----
const DIRECTION_NAMES=['forward','front-left','left','back-left','backward','back-right','right','front-right'];
function directionName(deg:number){
  const d=((deg%360)+360)%360,i=Math.round(d/45)%8;
  return Math.abs(d-45*Math.round(d/45))<.5?DIRECTION_NAMES[i]:d.toFixed(0)+'°';
}
function pushPhrase(deg:number){
  const name=directionName(deg);
  return name==='forward'||name==='backward'?name:name==='left'||name==='right'?'to the '+name:name.endsWith('°')?'toward '+name:'toward the '+name;
}
function syncCompass(compass:HTMLElement){
  const input=$<HTMLInputElement>(compass.dataset.target!),deg=input.valueAsNumber||0;
  compass.querySelectorAll<HTMLButtonElement>('button').forEach(b=>{const on=((Number(b.dataset.heading)-deg)%360+360)%360===0;b.classList.toggle('selected',on);b.setAttribute('aria-pressed',String(on));});
  compass.querySelector<HTMLElement>('.dir')!.textContent=(((deg%360)+360)%360).toFixed(0)+'°';
}
document.querySelectorAll<HTMLElement>('.compass').forEach(compass=>{
  compass.querySelectorAll<HTMLButtonElement>('button').forEach(b=>{b.onclick=()=>{$<HTMLInputElement>(compass.dataset.target!).value=b.dataset.heading!;syncCompass(compass);};});
  $<HTMLInputElement>(compass.dataset.target!).addEventListener('input',()=>syncCompass(compass));
  syncCompass(compass);
});
const [CONTRACT_LO,CONTRACT_HI]=[.1,.35];
function syncSpeed(input:string,label:string,hint?:string){
  const v=$<HTMLInputElement>(input).valueAsNumber;$(label).textContent=v.toFixed(2)+' m/s';
  if(!hint)return;
  const inside=v>=CONTRACT_LO&&v<=CONTRACT_HI;
  $(hint).textContent=inside?'Within the tested range (0.10–0.35 m/s).':v<CONTRACT_LO?'Gentler than the tested range.':'Stronger than the tested range (0.10–0.35 m/s): exploratory.';
  $(hint).classList.toggle('warn',!inside);
}
$('livePushSpeed').oninput=()=>syncSpeed('livePushSpeed','livePushSpeedLabel');
$('pushSpeed').oninput=()=>syncSpeed('pushSpeed','pushSpeedLabel','pushRangeHint');
syncSpeed('pushSpeed','pushSpeedLabel','pushRangeHint');

// ---- Push arrow in the 3D view ----
const pushArrow=new THREE.Group(),arrowMaterial=new THREE.MeshBasicMaterial({color:0xff8a3d,transparent:true,depthTest:false});
const arrowShaft=new THREE.Mesh(new THREE.CylinderGeometry(.006,.006,1,12),arrowMaterial),arrowHead=new THREE.Mesh(new THREE.ConeGeometry(.018,.04,16),arrowMaterial);
pushArrow.add(arrowShaft,arrowHead);pushArrow.renderOrder=10;arrowShaft.renderOrder=10;arrowHead.renderOrder=10;
pushArrow.visible=false;scene.add(pushArrow);
let pushArrowUntil=0;
function showPushArrow(at:Vec3,speed:number,headingRad:number){
  const length=.08+.3*speed,dir=new THREE.Vector3(Math.cos(headingRad),Math.sin(headingRad),0);
  // Draw the arrow arriving at the body from the side it is pushed from.
  pushArrow.position.set(at[0]-dir.x*length,at[1]-dir.y*length,at[2]);
  pushArrow.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),dir);
  arrowShaft.scale.y=length-.04;arrowShaft.position.y=(length-.04)/2;arrowHead.position.y=length-.02;
  arrowMaterial.opacity=1;pushArrow.visible=true;pushArrowUntil=performance.now()+1200;
}

// ---- Live push on the coupled simulation ----
type LivePush={speed:number;headingDeg:number};
let pendingPush:LivePush|undefined;
let livePushCount=0;
async function applyLivePush(push:LivePush){
  const state:CoupledSnapshot=await call('pushCoupled',push);
  const [w,x,y,z]=state.root.quaternion,yaw=Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));
  showPushArrow(state.root.position,push.speed,yaw+push.headingDeg*Math.PI/180);
  livePushCount++;
  $('livePushStatus').textContent=`Push ${livePushCount}: ${push.speed.toFixed(2)} m/s ${pushPhrase(push.headingDeg)} at ${state.time.toFixed(2)} s.`+(coupledRunning?'':' Press Play to watch the response.');
  displayCoupled(state);
}
$('livePush').onclick=()=>{
  const push={speed:$<HTMLInputElement>('livePushSpeed').valueAsNumber,headingDeg:$<HTMLInputElement>('livePushHeading').valueAsNumber||0};
  if(coupledRunning){pendingPush=push;return;}
  void action(()=>applyLivePush(push));
};

// ---- Push Lab ----
const PUSH_LABELS:Record<PushController,string>={
  stance:'Stance controller only',residual:'Stance + trained residual policy',stepping:'Stepping recovery (gait takes over)',
  handBack:'Stepping, then back to stance',returnToStart:'Stepping, walk back to start, then stance',repeated:'Two pushes (second after hand-back)',
};
$<HTMLSelectElement>('pushController').replaceChildren(...Object.entries(PUSH_LABELS).map(([value,label])=>{const o=document.createElement('option');o.value=value;o.textContent=label;return o;}));
$<HTMLSelectElement>('pushController').value='handBack';
// Roadmap A5 held-out results (seeds 1,000,000–1,000,099, contract speeds), for "Stepping, then back to stance".
const A5_EVALUATED='Evaluated in roadmap A5 for “Stepping, then back to stance” with tested-range pushes';
const TERRAIN_HINTS:Record<string,string>={
  'slope-up-5':A5_EVALUATED+': 100/100 recovered. Other strategies are exploratory here.',
  'slope-down-5':A5_EVALUATED+': 100/100 recovered. Other strategies are exploratory here.',
  'slope-side-5':A5_EVALUATED+': 99/100 recovered; one nearly backward push fell. Other strategies are exploratory here.',
  'step-up-1cm-near':A5_EVALUATED+' aimed within 45° of the edge: 100/100 recovered, though no foot ended up on the step. Other strategies are exploratory here.',
  'step-down-1cm-near':A5_EVALUATED+' aimed within 45° of the edge: 100/100 recovered. Other strategies are exploratory here.',
};
const syncTerrainHint=()=>{
  const name=$<HTMLSelectElement>('pushTerrain').value;
  $('pushTerrainHint').hidden=name==='flat';
  $('pushTerrainHint').textContent=TERRAIN_HINTS[name]??'Only a development baseline exists for this terrain; treat results as exploratory.';
};
$<HTMLSelectElement>('pushTerrain').onchange=syncTerrainHint;syncTerrainHint();
document.querySelectorAll<HTMLInputElement>('input[name=pushSource]').forEach(radio=>{radio.onchange=()=>{
  const seeded=document.querySelector<HTMLInputElement>('input[name=pushSource]:checked')?.value==='seed';
  $('pushCustom').hidden=seeded;$('pushSeedRow').hidden=!seeded;
};});
let pushResult:PushLabResult|undefined;
function pushRequest():PushLabRequest{
  const seeded=document.querySelector<HTMLInputElement>('input[name=pushSource]:checked')!.value==='seed';
  return {controller:$<HTMLSelectElement>('pushController').value as PushController,terrain:$<HTMLSelectElement>('pushTerrain').value as PushLabRequest['terrain'],
    push:seeded?{mode:'seed',seed:$<HTMLInputElement>('pushSeed').valueAsNumber}:{mode:'custom',speed:$<HTMLInputElement>('pushSpeed').valueAsNumber,headingDeg:$<HTMLInputElement>('pushHeading').valueAsNumber||0}};
}
$('pushRun').onclick=()=>action(async()=>{
  pushResult=undefined;$('pushResult').hidden=true;closePlayback();
  const request=pushRequest(),started=performance.now();
  $('pushStatus').textContent='Running the push test in its own simulation…';
  try {
    pushResult=await call('runPushLab',{request});
    $('pushStatus').textContent=`Simulated ${pushResult!.summary.durationSeconds.toFixed(1)} s in ${((performance.now()-started)/1000).toFixed(1)} s. Playing back in the 3D view.`;
    renderPushResult(pushResult!);
    startPlayback(pushResult!);
  } catch(error) {$('pushStatus').textContent=error instanceof Error?error.message:String(error);}
});
$('pushExport').onclick=()=>{
  if(!pushResult)return;
  const {samples,...rest}=pushResult;
  download('microduck-push-test.json',JSON.stringify({...rest,samples:samples.map(({frames:unused,...sample})=>sample)},null,2));
};
function outcomeBadge(o:{success:boolean;fallen:boolean}){return o.fallen?['Fell','bad']:o.success?['Recovered','ok']:['Not settled','warn'];}
function renderPushResult(result:PushLabResult){
  const [label,tone]=outcomeBadge(result.outcome);
  const badge=$('pushBadge');badge.textContent=label;badge.className='badge '+tone;
  const pushDeg=result.push.headingRad*180/Math.PI;
  const source=result.request.push.mode==='seed'?`seed ${result.request.push.seed}: `:'';
  $('pushHeadline').textContent=`${source}${result.push.speed.toFixed(2)} m/s ${pushPhrase(pushDeg)} · ${$<HTMLSelectElement>('pushTerrain').selectedOptions[0].textContent!.split(' (')[0].toLowerCase()}`;
  const s=result.summary,metric=(name:string,value:string)=>{const div=document.createElement('div'),dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=name;dd.textContent=value;div.append(dt,dd);return div;};
  $('pushMetrics').replaceChildren(...[
    metric('Peak tilt',s.peakTiltDeg.toFixed(1)+'°'),metric('Final tilt',result.outcome.finalTiltDeg.toFixed(1)+'°'),
    metric('Drift',(s.driftMetres*100).toFixed(1)+' cm'),metric('Duration',s.durationSeconds.toFixed(2)+' s'),
    ...(s.switchedAtSeconds===null?[]:[metric('Stepping at',s.switchedAtSeconds.toFixed(2)+' s')]),
    ...(s.touchdowns===null||s.switchedAtSeconds===null?[]:[metric('Touchdowns',String(s.touchdowns))]),
    ...(s.handedBackAtSeconds===null?[]:[metric('Back to stance',s.handedBackAtSeconds.toFixed(2)+' s')]),
    ...(result.stance.attitude==='level'?[metric('Stance offset',`${(result.stance.lateralOffsetMetres*1000).toFixed(0)} / ${(result.stance.downOffsetMetres*1000).toFixed(0)} mm`)]:[]),
  ]);
  $('pushResult').hidden=false;
  drawPushChart(result,0);
}
function drawPushChart(result:PushLabResult,cursor:number){
  const canvas=$<HTMLCanvasElement>('pushChart'),ctx=canvas.getContext('2d')!,ratio=Math.min(devicePixelRatio,2);
  const W=Math.max(240,canvas.clientWidth||300),H=Math.round(W*.45);
  if(canvas.width!==Math.round(W*ratio)){canvas.width=Math.round(W*ratio);canvas.height=Math.round(H*ratio);}
  ctx.setTransform(ratio,0,0,ratio,0,0);
  const pad={l:40,r:12,t:12,b:28},samples=result.samples,T=samples.at(-1)!.time||1;
  const top=Math.max(10,Math.ceil(result.summary.peakTiltDeg/10)*10);
  const x=(t:number)=>pad.l+(W-pad.l-pad.r)*t/T,y=(v:number)=>H-pad.b-(H-pad.t-pad.b)*Math.min(v,top)/top;
  ctx.clearRect(0,0,W,H);ctx.font='11px system-ui';ctx.lineWidth=1;
  ctx.fillStyle='#8aa0b2';ctx.strokeStyle='#26384a';
  const yStep=top<=20?5:top<=60?10:30;
  for(let v=0;v<=top;v+=yStep){ctx.beginPath();ctx.moveTo(pad.l,y(v));ctx.lineTo(W-pad.r,y(v));ctx.stroke();ctx.fillText(v+'°',6,y(v)+4);}
  const tStep=T>6?2:T>3?1:.5;
  for(let t=0;t<=T+1e-9;t+=tStep)ctx.fillText(t.toFixed(tStep<1?1:0)+' s',x(t)-10,H-8);
  const vline=(t:number|null,color:string,dash:number[]=[])=>{if(t===null)return;ctx.strokeStyle=color;ctx.setLineDash(dash);ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(x(t),pad.t);ctx.lineTo(x(t),H-pad.b);ctx.stroke();ctx.setLineDash([]);};
  ctx.strokeStyle='#7d8b99';ctx.setLineDash([4,4]);ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(pad.l,y(5));ctx.lineTo(W-pad.r,y(5));ctx.stroke();ctx.setLineDash([]);
  samples.forEach(s=>{if(s.pushes.length)vline(s.time,'#ff8a3d');});
  vline(result.summary.switchedAtSeconds,'#a98bff',[6,4]);
  vline(result.summary.handedBackAtSeconds,'#58d68d',[6,4]);
  ctx.strokeStyle='#52d3be';ctx.lineWidth=2;ctx.beginPath();
  samples.forEach((s,i)=>{if(i)ctx.lineTo(x(s.time),y(s.tiltDeg));else ctx.moveTo(x(s.time),y(s.tiltDeg));});ctx.stroke();
  const c=samples[Math.min(cursor,samples.length-1)];
  ctx.strokeStyle='#e4ebf4aa';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(x(c.time),pad.t);ctx.lineTo(x(c.time),H-pad.b);ctx.stroke();
  ctx.fillStyle='#e4ebf4';ctx.beginPath();ctx.arc(x(c.time),y(c.tiltDeg),4,0,2*Math.PI);ctx.fill();
}
function renderRecoveryTable(report:RecoveryComparison){
  const rows:[string,typeof report.baseline][]=[['Stance only',report.baseline],['Stance + trained policy',report.candidate],['Stepping recovery',report.stepping],['Stepping, back to stance',report.handBack],['Two pushes',report.repeated]];
  $('recoveryRows').replaceChildren(...rows.map(([name,list])=>{
    const tr=document.createElement('tr'),ok=list.filter(o=>o.success).length,fell=list.filter(o=>o.fallen).length;
    const cells=[name,`${ok}/${list.length}`,String(fell)].map(text=>{const td=document.createElement('td');td.textContent=text;return td;});
    const barCell=document.createElement('td'),bar=document.createElement('span');bar.className='bar';bar.style.setProperty('--value',String(ok/list.length));barCell.append(bar);
    tr.append(...cells,barCell);return tr;
  }));
  $('recoveryTable').hidden=false;
}

// ---- Push Lab playback in the 3D view ----
let playback:{result:PushLabResult;index:number;clock:number;playing:boolean;last:number;testBlock:boolean}|undefined;
const terrainGroup=new THREE.Group();scene.add(terrainGroup);
function showTerrain(name:string){
  terrainGroup.traverse(o=>{if(o instanceof THREE.Mesh){o.geometry.dispose();(o.material as THREE.Material).dispose();}});terrainGroup.clear();
  const floor=obstacles[0];floor.visible=true;
  const terrain=name==='flat'?undefined:LAB_TERRAINS[name];if(!terrain)return;
  const material=new THREE.MeshStandardMaterial({color:0x2c4656,roughness:.9});
  if(terrain.kind==='slope'){
    const [w,qx,qy,qz]=slopeQuaternion(terrain),mesh=new THREE.Mesh(new THREE.BoxGeometry(2,2,.02),material);
    mesh.quaternion.set(qx,qy,qz,w);mesh.position.copy(new THREE.Vector3(0,0,-.01).applyQuaternion(mesh.quaternion));
    terrainGroup.add(mesh);floor.visible=false;
  }else if(terrain.kind==='step'){
    const h=terrain.headingDeg*Math.PI/180,offset=terrain.robotOn==='lower'?terrain.edgeMetres+.5:terrain.edgeMetres-.5;
    const mesh=new THREE.Mesh(new THREE.BoxGeometry(1,1,terrain.heightMetres),material);
    mesh.position.set(offset*Math.cos(h),offset*Math.sin(h),terrain.heightMetres/2);mesh.rotation.z=h;terrainGroup.add(mesh);
    const edge=new THREE.Mesh(new THREE.BoxGeometry(.004,1,.0015),new THREE.MeshBasicMaterial({color:0xffcc69}));
    edge.position.set(terrain.edgeMetres*Math.cos(h),terrain.edgeMetres*Math.sin(h),terrain.heightMetres+.001);edge.rotation.z=h;terrainGroup.add(edge);
  }
}
function startPlayback(result:PushLabResult){
  playback={result,index:0,clock:0,playing:true,last:performance.now(),testBlock:testBlock.visible};
  showTerrain(result.request.terrain);
  target.visible=false;footprints.forEach(m=>m.visible=false);testBlock.visible=false;
  const scrub=$<HTMLInputElement>('playbackScrub');scrub.max=String(result.samples.length-1);scrub.value='0';
  $('playback').hidden=false;$('playbackToggle').textContent='❚❚';$('playbackToggle').setAttribute('aria-label','Pause the push test replay');
  const root=result.samples[0].root;orbit.target.set(root[0],root[1],.1);
  showSample(0);
}
function showSample(index:number){
  if(!playback)return;
  const result=playback.result,samples=result.samples;
  playback.index=Math.max(0,Math.min(samples.length-1,index));
  const sample:PushLabSample=samples[playback.index];
  poseVisuals(sample.frames);
  for(const push of sample.pushes)showPushArrow(sample.root,push.speed,push.headingRad);
  const t=sample.time,s=result.summary;
  const phase=result.outcome.fallen&&playback.index===samples.length-1?'Fell':s.handedBackAtSeconds!==null&&t>=s.handedBackAtSeconds?'Back in stance':s.switchedAtSeconds!==null&&t>=s.switchedAtSeconds?'Stepping recovery':t>=.4?'Responding to push':'Standing';
  hud({mode:'Push test replay · '+phase,time:t,tiltDeg:sample.tiltDeg,support:sample.support});
  $('playbackTime').textContent=`${t.toFixed(2)} / ${samples.at(-1)!.time.toFixed(2)} s`;
  $<HTMLInputElement>('playbackScrub').value=String(playback.index);
  drawPushChart(result,playback.index);
}
function tickPlayback(now:number){
  if(!playback)return;
  const dt=Math.min(.1,(now-playback.last)/1000);playback.last=now;
  if(!playback.playing)return;
  playback.clock+=dt*Number($<HTMLSelectElement>('playbackSpeed').value);
  const index=Math.floor(playback.clock/.02);
  if(index>=playback.result.samples.length-1){showSample(playback.result.samples.length-1);setPlaying(false);return;}
  if(index!==playback.index)showSample(index);
  const root=playback.result.samples[playback.index].root;orbit.target.lerp(new THREE.Vector3(root[0],root[1],.1),.05);
}
function setPlaying(on:boolean){
  if(!playback)return;
  if(on&&playback.index>=playback.result.samples.length-1){playback.clock=0;showSample(0);}
  playback.playing=on;playback.clock=playback.index*.02;
  $('playbackToggle').textContent=on?'❚❚':'▶';$('playbackToggle').setAttribute('aria-label',on?'Pause the push test replay':'Play the push test replay');
}
function closePlayback(){
  if(!playback)return;
  testBlock.visible=playback.testBlock;
  playback=undefined;$('playback').hidden=true;showTerrain('flat');
  if(frames.length)poseVisuals(frames);
  target.visible=!coupledActive;footprints.forEach(m=>m.visible=steppingPreview);
  hud({mode:coupledActive?'MuJoCo · full body':'Rumoca joint lab',time:simulationTime});
}
$('playbackToggle').onclick=()=>setPlaying(!playback?.playing);
$<HTMLInputElement>('playbackScrub').oninput=()=>{if(!playback)return;setPlaying(false);showSample(Number($<HTMLInputElement>('playbackScrub').value));};
$('playbackClose').onclick=()=>closePlayback();
$<HTMLInputElement>('replayPush').onchange=()=>{$('replayPushSettings').hidden=!$<HTMLInputElement>('replayPush').checked;};
// ---- Robot selector and interactive Go1 (roadmap E3) ----
type Go1Shape=import('./episode-robots').VisualGeometry;
type Go1View=import('./go1').Go1LabView;
let go1Segment:{start:[number,number];yaw:number;startTime:number;maxTilt:number;minHeight:number;command:[number,number,number]}|undefined;
let microduckSaved:{frames:string;q:string;target:THREE.Vector3;camera:THREE.Vector3;skeleton:boolean}|undefined;
const go1Group=new THREE.Group();go1Group.visible=false;scene.add(go1Group);
const yawOf=([w,x,y,z]:readonly number[])=>Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));
function clearGo1Group(){
  go1Group.traverse(o=>{if(o instanceof THREE.Mesh){o.geometry.dispose();(o.material as THREE.Material).dispose();}});go1Group.clear();
}
function buildGo1(shapes:Go1Shape[],links:string[]){
  clearGo1Group();
  for(const shape of shapes){
    const body=new THREE.Group();body.matrixAutoUpdate=false;body.userData.link=links.indexOf(shape.body);
    let geometry:THREE.BufferGeometry,color:THREE.Color;
    if(shape.kind==='mesh'){
      geometry=new THREE.BufferGeometry();geometry.setAttribute('position',new THREE.BufferAttribute(shape.vertices,3));
      geometry.setIndex(new THREE.BufferAttribute(shape.faces,1));geometry.computeVertexNormals();
      // The model's dark material is lifted so the robot reads against the dark scene.
      const [r,g,b]=shape.rgba;color=new THREE.Color(Math.max(r,.52),Math.max(g,.58),Math.max(b,.64));
    } else {geometry=new THREE.SphereGeometry(shape.radius,16,12);color=new THREE.Color(0xf4c87b);}
    const mesh=new THREE.Mesh(geometry,new THREE.MeshStandardMaterial({color,roughness:.6,metalness:.1}));
    mesh.position.set(...shape.position);const [w,x,y,z]=shape.quaternion;mesh.quaternion.set(x,y,z,w).normalize();
    body.add(mesh);go1Group.add(body);
  }
}
function poseGo1(view:Go1View){
  go1Group.children.forEach(body=>{const f=view.frames[body.userData.link],r=f.rotation;body.matrix.set(r[0],r[1],r[2],f.position[0],r[3],r[4],r[5],f.position[1],r[6],r[7],r[8],f.position[2],0,0,0,1);body.matrixWorldNeedsUpdate=true;});
}
function go1Command():[number,number,number]{return [$<HTMLInputElement>('go1Forward').valueAsNumber,$<HTMLInputElement>('go1Lateral').valueAsNumber,$<HTMLInputElement>('go1Yaw').valueAsNumber];}
function syncGo1Labels(){
  const [f,l,y]=go1Command();
  $('go1ForwardLabel').textContent=f.toFixed(2)+' m/s';$('go1LateralLabel').textContent=l.toFixed(2)+' m/s';$('go1YawLabel').textContent=y.toFixed(2)+' rad/s';
}
/** Measures motion since the last command change or reset: travel along and across the starting heading, peak tilt, lowest height. */
function startGo1Segment(){
  if(!go1View)return;
  go1Segment={start:[go1View.root.position[0],go1View.root.position[1]],yaw:yawOf(go1View.root.quaternion),startTime:go1View.time,
    maxTilt:go1View.tiltDegrees,minHeight:go1View.heightMetres,command:go1Command()};
}
function showGo1(view:Go1View){
  go1View=view;poseGo1(view);
  const seg=go1Segment;
  if(seg){
    seg.maxTilt=Math.max(seg.maxTilt,view.tiltDegrees);seg.minHeight=Math.min(seg.minHeight,view.heightMetres);
    const dx=view.root.position[0]-seg.start[0],dy=view.root.position[1]-seg.start[1];
    const forward=dx*Math.cos(seg.yaw)+dy*Math.sin(seg.yaw),lateral=-dx*Math.sin(seg.yaw)+dy*Math.cos(seg.yaw),duration=view.time-seg.startTime;
    const el=$('go1LabSegment');
    Object.assign(el.dataset,{duration:String(duration),forward:String(forward),lateral:String(lateral),drift:String(Math.hypot(dx,dy)),maxTilt:String(seg.maxTilt),minHeight:String(seg.minHeight)});
    el.textContent=`Last ${duration.toFixed(2)} s at ${seg.command[0].toFixed(2)} m/s forward, ${seg.command[1].toFixed(2)} m/s sideways, ${seg.command[2].toFixed(2)} rad/s: moved ${(forward*100).toFixed(1)} cm ahead and ${(lateral*100).toFixed(1)} cm left; peak tilt ${seg.maxTilt.toFixed(1)}°, lowest trunk ${seg.minHeight.toFixed(3)} m.`;
  }
  $('go1LabState').dataset.state=JSON.stringify({time:view.time,root:view.root,q:view.q});
  $('go1LabState').textContent=`${view.time.toFixed(2)} s · trunk ${view.heightMetres.toFixed(3)} m high · tilt ${view.tiltDegrees.toFixed(1)}° · ${view.sceneContacts} ground contacts`;
  hud({mode:go1Running?'Unitree Go1 · walking policy':'Unitree Go1 · paused',time:view.time,tiltDeg:view.tiltDegrees});
  // Follow the trunk: move the camera with the orbit target so the view keeps its angle.
  const goal=new THREE.Vector3(view.root.position[0],view.root.position[1],.25),shift=goal.sub(orbit.target).multiplyScalar(go1Running?.08:1);
  orbit.target.add(shift);camera.position.add(shift);
}
async function playGo1(){
  go1Running=true;controls();
  try{
    while(go1Running&&go1Open){
      const start=performance.now();
      showGo1(await call('go1Advance',{steps:1,command:go1Command()}));
      await new Promise(resolve=>setTimeout(resolve,Math.max(0,20-(performance.now()-start))));
    }
  }finally{go1Running=false;if(go1View)showGo1(go1View);}
}
function showMicroduckScene(on:boolean){
  visuals.visible=on;robot.visible=on&&(microduckSaved?.skeleton??robot.visible);
  target.visible=on&&!coupledActive;sensorAxes.visible=on;cloud.visible=on;go1Group.visible=!on;
  // Go1's physics scene is Playground's flat floor alone, so the Microduck room's boxes are hidden with it.
  obstacles.forEach((o,i)=>{if(i>0)o.visible=on;});
  grid.scale.setScalar(on?1:5);
  if(!on)footprints.forEach(m=>m.visible=false);else footprints.forEach(m=>m.visible=steppingPreview);
}
async function selectRobot(name:'microduck'|'go1'){
  if(name===activeRobot)return;
  if(name==='go1'){
    closePlayback();
    if(coupledActive)await exitCoupled();
    microduckSaved={frames:JSON.stringify(frames),q:JSON.stringify(q),target:orbit.target.clone(),camera:camera.position.clone(),skeleton:robot.visible};
    activeRobot='go1';document.body.dataset.robot='go1';showMicroduckScene(false);
    if(document.querySelector('.tabs .tab.active')?.classList.contains('microduck-only'))showTab('simulate');
    $('name').textContent='Unitree Go1';
    $('description').textContent='Quadruped from MuJoCo Menagerie (BSD-3-Clause), driven by MuJoCo Playground’s ONNX joystick policy (Apache-2.0).';
    $('legend-name').textContent='Unitree Go1 · walking policy';
    $('go1LabState').textContent='Loading Go1 files and checking hashes…';$('go1LabModel').textContent='';$('go1LabSegment').textContent='';
    try{
      const result=await call('go1Open');
      buildGo1(result.shapes,result.links);go1Open=true;
      for(const id of ['go1Forward','go1Lateral','go1Yaw'])$<HTMLInputElement>(id).value='0';syncGo1Labels();
      const a=result.modelAgreement;
      $('go1LabModel').textContent=`${result.hashesChecked} files match their hashes · Rumoca and MuJoCo agree on ${a.poses} poses (max ${a.maxPositionErrorMetres.toExponential(1)} m) · MuJoCo ${result.engine}`;
      go1View=result.view;startGo1Segment();showGo1(result.view);
      $('go1LabModel').dataset.initial=JSON.stringify({time:result.view.time,root:result.view.root,q:result.view.q});
      const root=result.view.root.position;orbit.target.set(root[0],root[1],.25);camera.position.set(root[0]+.75,root[1]-.95,.6);
    }catch(error){
      $('go1LabState').textContent=String(error);
      await leaveGo1();
      document.querySelector<HTMLInputElement>('input[name=robot][value=microduck]')!.checked=true;
      throw error;
    }
  } else await leaveGo1();
}
async function leaveGo1(){
  go1Running=false;
  if(go1Open){await call('go1Close');go1Open=false;}
  clearGo1Group();go1View=undefined;go1Segment=undefined;
  activeRobot='microduck';delete document.body.dataset.robot;showMicroduckScene(true);
  $('name').textContent=profile.name;$('description').textContent=profile.description;$('legend-name').textContent=`${profile.name} · motion prototype`;
  if(microduckSaved){
    orbit.target.copy(microduckSaved.target);camera.position.copy(microduckSaved.camera);
    poseVisuals(frames);
    const exact=JSON.stringify(frames)===microduckSaved.frames&&JSON.stringify(q)===microduckSaved.q;
    $('coupledState').textContent=exact?'Microduck restored exactly as it was before switching robots.':'Microduck state changed while Go1 was shown.';
    microduckSaved=undefined;
  }
  hud({mode:'Rumoca joint lab',time:simulationTime});
}
document.querySelectorAll<HTMLInputElement>('input[name=robot]').forEach(radio=>{radio.onchange=()=>{if(radio.checked)void action(()=>selectRobot(radio.value as 'microduck'|'go1'));};});
$('go1Run').onclick=()=>action(playGo1);
// Roadmap E4: a seeded push test, played back at real time; the session is reset afterwards.
$('go1PushTest').onclick=()=>action(async()=>{
  const seed=$<HTMLInputElement>('go1PushSeed').valueAsNumber,status=$('go1PushStatus');
  if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Seeds are whole numbers from 0 to 4294967295');
  status.textContent=`Running push test ${seed}…`;delete status.dataset.outcome;
  for(const id of ['go1Forward','go1Lateral','go1Yaw'])$<HTMLInputElement>(id).value='0';syncGo1Labels();
  const {outcome,views,pushAtSeconds}=await call('go1PushTest',{seed});
  go1Segment=undefined;
  for(const view of views){const start=performance.now();showGo1(view);await new Promise(r=>setTimeout(r,Math.max(0,40-(performance.now()-start))));}
  const o=outcome;
  status.dataset.outcome=JSON.stringify(o);
  status.textContent=`Seed ${seed}: ${o.push.speed.toFixed(2)} m/s push toward ${(o.push.headingRad*180/Math.PI).toFixed(0)}° at ${pushAtSeconds} s. `+
    (o.fallen?`Fell at ${o.fellAtSeconds.toFixed(2)} s.`:o.success?`Recovered: settled ${(o.settledAtSeconds-pushAtSeconds).toFixed(2)} s after the push`:'Did not settle by 3.5 s')+
    (o.fallen?'':`, drift ${(o.driftMetres*100).toFixed(1)} cm, peak tilt ${o.peakTiltDeg.toFixed(1)}°.`)+' Go1 is reset; press Play to drive it again.';
  go1View=await call('go1Reset');startGo1Segment();showGo1(go1View!);
});
// Roadmap E6: a fixture route in the Go1-scale lab, played back with the scaled boxes; the session is reset afterwards.
const go1LabGroup=new THREE.Group();go1LabGroup.visible=false;scene.add(go1LabGroup);
$('go1RouteTest').onclick=()=>action(async()=>{
  const fixture=$<HTMLSelectElement>('go1RouteFixture').value,status=$('go1RouteStatus');
  status.textContent='Mapping the Go1-scale lab and following the route…';delete status.dataset.outcome;
  for(const id of ['go1Forward','go1Lateral','go1Yaw'])$<HTMLInputElement>(id).value='0';syncGo1Labels();
  const {outcome,views,boxes}=await call('go1RouteTest',{fixture});
  if(!go1LabGroup.children.length)for(const b of boxes as {size:[number,number,number];center:[number,number,number];color:number}[]){
    const mesh=new THREE.Mesh(new THREE.BoxGeometry(...b.size),new THREE.MeshStandardMaterial({color:b.color,transparent:true,opacity:.55}));
    mesh.position.set(...b.center);go1LabGroup.add(mesh);
  }
  go1LabGroup.visible=true;go1Segment=undefined;
  try {for(const view of views){const start=performance.now();showGo1(view);await new Promise(r=>setTimeout(r,Math.max(0,40-(performance.now()-start))));}}
  finally {go1LabGroup.visible=false;}
  const o=outcome;
  status.dataset.outcome=JSON.stringify(o);
  status.textContent=`${o.id}: ${o.phase==='passed'?'Passed':o.phase} at ${o.endSeconds.toFixed(2)} s · ${o.route.distanceMetres.toFixed(2)} m route · `+
    `true goal error ${(o.trueGoalErrorMetres*100).toFixed(1)} cm · ${o.sceneContactSteps} body contacts · closest body clearance ${(o.minBodyClearanceMetres*100).toFixed(1)} cm. Go1 is reset.`;
  go1View=await call('go1Reset');startGo1Segment();showGo1(go1View!);
});
$('go1Pause').onclick=()=>{go1Running=false;controls();};
$('go1Step').onclick=()=>action(async()=>showGo1(await call('go1Advance',{steps:1,command:go1Command()})));
$('go1Reset').onclick=()=>action(async()=>{
  for(const id of ['go1Forward','go1Lateral','go1Yaw'])$<HTMLInputElement>(id).value='0';syncGo1Labels();
  go1View=await call('go1Reset');startGo1Segment();showGo1(go1View!);
});
for(const id of ['go1Forward','go1Lateral','go1Yaw'])$<HTMLInputElement>(id).oninput=()=>{syncGo1Labels();startGo1Segment();if(go1View)showGo1(go1View);};
$('go1Stop').onclick=()=>{for(const id of ['go1Forward','go1Lateral','go1Yaw'])$<HTMLInputElement>(id).value='0';syncGo1Labels();startGo1Segment();if(go1View)showGo1(go1View);};
new ResizeObserver(()=>{renderer.setSize(view.clientWidth,view.clientHeight);camera.aspect=view.clientWidth/view.clientHeight;camera.updateProjectionMatrix();}).observe(view);
renderer.setAnimationLoop(now=>{tickPlayback(now);if(pushArrow.visible){const left=pushArrowUntil-performance.now();if(left<=0)pushArrow.visible=false;else arrowMaterial.opacity=Math.min(1,left/400);}orbit.update();renderer.render(scene,camera);});
window.addEventListener('pagehide',()=>{running=false;coupledRunning=false;worker.terminate();renderer.dispose();});
void action(async()=>{const response=await fetch(new URL('robots/microduck.json',new URL(import.meta.env.BASE_URL,location.href)));if(!response.ok)throw Error('Microduck model unavailable');await load(await response.json(),true);});
