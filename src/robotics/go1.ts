import type {MainModule,MjModel} from '@mujoco/mujoco';
import {RobotEpisode,type ControllerAdapter,type RobotDescription} from './episode';
import {MujocoArticulatedRobot,type MujocoRobotSpec,type MujocoRobotState} from './episode-robots';
import {compareModelFrames,type ModelAgreement} from './model-agreement';
import type {Frame,RobotProfile,Vec3} from './model';
import {labBoxes} from './lab-scene';
import {FLAT,slopeQuaternion,validateTerrain,type Terrain} from './terrain';

/** Roadmap E2: Unitree Go1 (MuJoCo Menagerie, BSD-3-Clause) with MuJoCo Playground's joystick policy (Apache-2.0).
 * Files are vendored unchanged under public/robots/go1 and pinned in hashes.json; see docs/plans/second-robot-decision.md. */
export const GO1_DIRECTORY='robots/go1/';
export const GO1_POLICY_PATH=GO1_DIRECTORY+'go1_policy.onnx';
export const GO1_XML_FILES=['scene_mjx_feetonly_flat_terrain.xml','go1_mjx_feetonly.xml','sensor_feet.xml'] as const;
export const GO1_MESHES=['trunk.stl','hip.stl','thigh.stl','thigh_mirror.stl','calf.stl'] as const;
export const GO1_LEGS=['FR','FL','RR','RL'] as const;
const PARTS=['hip','thigh','calf'] as const;

export const GO1_SPEC:MujocoRobotSpec={name:'unitree-go1',
  source:'public/robots/go1/scene_mjx_feetonly_flat_terrain.xml (MuJoCo Playground, unchanged) with Menagerie unitree_go1 meshes',
  rootJoint:'go1_root',joints:GO1_LEGS.flatMap(leg=>PARTS.map(part=>`${leg}_${part}_joint`)),
  actuators:GO1_LEGS.flatMap(leg=>PARTS.map(part=>`${leg}_${part}`)),
  orientationSensor:'orientation',gyroSensor:'gyro',extraSensors:['local_linvel']};

/** Playground's deployment settings (play_go1_joystick.py at the pinned commit). */
export const GO1_POLICY={actionScale:.5,observationSize:48,actionSize:12,input:'obs',output:'continuous_actions',
  commandLimits:[1.5,.8,2*Math.PI] as const};

export type Go1Xml=Record<(typeof GO1_XML_FILES)[number],string>;

function inner(xml:string,file:string){
  const match=xml.match(/^\s*<mujoco[^>]*>([\s\S]*)<\/mujoco>\s*$/);
  if(!match)throw Error(`${file} is not one <mujoco> element`);
  return match[1];
}

/** Assemble the pinned scene into one MJCF string. The source files stay unchanged; only two things are rewritten here:
 * includes are inlined, and upstream's repository-relative mesh paths point at the vendored `assets/` copies.
 * The free joint is named so the generic backend can find the root. */
export function go1SceneXml(files:Go1Xml,terrain:Terrain=FLAT,lab=false){
  let robot=inner(files['go1_mjx_feetonly.xml'],'go1_mjx_feetonly.xml');
  const meshdir=/meshdir="[^"]*"/;
  if(!meshdir.test(robot))throw Error('Go1 MJCF has no meshdir');
  robot=robot.replace(meshdir,'meshdir="assets"');
  let meshes=0;
  robot=robot.replace(/file="[^"]*\/(\w+\.stl)"/g,(_,name:string)=>{
    if(!(GO1_MESHES as readonly string[]).includes(name))throw Error(`Unexpected Go1 mesh ${name}`);
    meshes++;return `file="${name}"`;
  });
  if(meshes!==GO1_MESHES.length)throw Error('Go1 MJCF mesh list changed');
  if((robot.match(/<freejoint\/>/g)??[]).length!==1)throw Error('Go1 MJCF must have one free joint');
  robot=robot.replace('<freejoint/>','<freejoint name="go1_root"/>');
  let scene=files['scene_mjx_feetonly_flat_terrain.xml'];
  for(const [file,body] of [['go1_mjx_feetonly.xml',robot],['sensor_feet.xml',inner(files['sensor_feet.xml'],'sensor_feet.xml')]] as const){
    const tag=`<include file="${file}"/>`;
    if(scene.split(tag).length!==2)throw Error(`Go1 scene must include ${file} once`);
    scene=scene.replace(tag,()=>body);
  }
  if(scene.includes('<include'))throw Error('Go1 scene has an unexpected include');
  if(lab){
    if(terrain.kind!=='flat')throw Error('The Go1 lab scene is flat');
    // Roadmap E6: the lab's boxes at Go1 scale, with the floor's contact settings, so the feet can touch them.
    const boxes=GO1_LAB_BOXES.map(b=>`<geom name="${GO1_LAB_PREFIX}${b.name}" type="box" size="${b.size.map(v=>v/2).join(' ')}" pos="${b.center.join(' ')}" `+
      `rgba="0.25 0.35 0.42 1" contype="1" conaffinity="0" priority="1" friction="0.6" condim="3"/>`).join('');
    return scene.replace('</worldbody>',()=>boxes+'\n  </worldbody>');
  }
  return terrain.kind==='flat'?scene:withGo1Terrain(scene,terrain);
}

/** Roadmap E6: the lab's boxes, except the floor, scaled about the origin so Go1 fits (see "E6 thresholds"). */
export const GO1_LAB_SCALE=3;
export const GO1_LAB_PREFIX='go1_lab_';
export const GO1_LAB_BOXES=labBoxes.filter(b=>b.name!=='floor').map(b=>({...b,size:b.size.map(v=>v*GO1_LAB_SCALE) as Vec3,
  center:b.center.map(v=>v*GO1_LAB_SCALE) as Vec3}));

/**
 * Roadmap E5: a slope tilts Playground's plane floor about the origin; a step adds a slab with the floor's contact settings,
 * 10 m long beyond (or before) its edge and 5 m to each side, so walks never reach its far end.
 */
function withGo1Terrain(scene:string,terrain:Terrain){
  validateTerrain(terrain);
  const floor='<geom name="floor" size="0 0 0.01" type="plane"';
  if(scene.split(floor).length!==2)throw Error('Go1 scene floor changed');
  if(terrain.kind==='slope')return scene.replace(floor,()=>floor+` quat="${slopeQuaternion(terrain).join(' ')}"`);
  if(terrain.kind!=='step')throw Error('Unknown terrain');
  const h=terrain.headingDeg*Math.PI/180,half=10,offset=terrain.robotOn==='lower'?terrain.edgeMetres+half:terrain.edgeMetres-half;
  const slab=`<geom name="go1_step" type="box" size="${half} 5 ${terrain.heightMetres/2}" pos="${offset*Math.cos(h)} ${offset*Math.sin(h)} ${terrain.heightMetres/2}" `+
    `euler="0 0 ${h}" material="groundplane" contype="1" conaffinity="0" priority="1" friction="0.6" condim="3"/>`;
  return scene.replace('</worldbody>',()=>slab+'\n  </worldbody>');
}

/** The `home` keyframe's joint pose, which is also the policy's default pose. */
export function go1HomePose(files:Go1Xml){
  const match=files['scene_mjx_feetonly_flat_terrain.xml'].match(/<key\s+name="home"\s+qpos="([^"]*)"/);
  if(!match)throw Error('Go1 scene has no home keyframe');
  const values=match[1].trim().split(/\s+/).map(Number);
  if(values.length!==7+12||!values.every(Number.isFinite))throw Error('Go1 home keyframe has the wrong size');
  return values.slice(7);
}

export function go1Assets(meshes:ReadonlyMap<string,Uint8Array>){
  return new Map(GO1_MESHES.map(name=>{
    const bytes=meshes.get(name);if(!bytes)throw Error(`Missing Go1 mesh ${name}`);
    return ['assets/'+name,bytes] as const;
  }));
}

/** Compile the scene alone, for reading model data such as the kinematic tree. The caller deletes the model. */
export function compileGo1Model(engine:MainModule,files:Go1Xml,meshes:ReadonlyMap<string,Uint8Array>){
  const vfs=new engine.MjVFS();
  try {for(const [path,bytes] of go1Assets(meshes))vfs.addBuffer(path,bytes);return engine.MjModel.from_xml_string(go1SceneXml(files),vfs);}
  finally {vfs.delete();}
}

export function createGo1(engine:MainModule,files:Go1Xml,meshes:ReadonlyMap<string,Uint8Array>,terrain:Terrain=FLAT,lab=false){
  return MujocoArticulatedRobot.create(engine,go1SceneXml(files,terrain,lab),GO1_SPEC,go1Assets(meshes),terrain);
}

/** Sites compared between Rumoca and MuJoCo: the IMU, the four foot centres and the head marker. */
export const GO1_PROFILE_SITES=['imu',...GO1_LEGS,'head'];

/** Kinematic tree for Rumoca, read from the compiled MuJoCo model. Joint pivots, axes and limits are MuJoCo's own values. */
export function go1ProfileFromModel(engine:MainModule,model:MjModel):RobotProfile {
  const {mjOBJ_BODY,mjOBJ_JOINT,mjOBJ_SITE}=engine.mjtObj;
  const name=(type:number,id:number)=>engine.mj_id2name(model,type,id);
  const vec=(values:ArrayLike<number>,start:number,count:number)=>Array.from({length:count},(_,i)=>Number(values[start+i]));
  const links:RobotProfile['links']=[],joints:RobotProfile['joints']=[];
  for(let b=1;b<model.nbody;b++){
    const parent=model.body_parentid[b];
    const hinges=Array.from({length:model.body_jntnum[b]},(_,k)=>model.body_jntadr[b]+k)
      .filter(j=>model.jnt_type[j]===engine.mjtJoint.mjJNT_HINGE.value);
    if(hinges.length>1)throw Error('Go1 profile expects at most one hinge per body');
    const link:RobotProfile['links'][number]={name:name(mjOBJ_BODY.value,b),parent:parent===0?null:name(mjOBJ_BODY.value,parent),
      position:vec(model.body_pos,3*b,3) as [number,number,number],quaternion:vec(model.body_quat,4*b,4) as [number,number,number,number]};
    if(hinges.length){
      const j=hinges[0];
      joints.push({name:name(mjOBJ_JOINT.value,j),axis:vec(model.jnt_axis,3*j,3) as [number,number,number],
        position:vec(model.jnt_pos,3*j,3) as [number,number,number],limits:vec(model.jnt_range,2*j,2) as [number,number]});
      link.joint=joints.at(-1)!.name;
    }
    links.push(link);
  }
  const sites=GO1_PROFILE_SITES.map(site=>{
    const s=engine.mj_name2id(model,mjOBJ_SITE.value,site);if(s<0)throw Error(`Missing Go1 site ${site}`);
    return {name:site,link:name(mjOBJ_BODY.value,model.site_bodyid[s]),
      position:vec(model.site_pos,3*s,3) as [number,number,number],quaternion:vec(model.site_quat,4*s,4) as [number,number,number,number]};
  });
  // Joint order must match the actuators so q vectors mean the same thing in both engines.
  const order=GO1_SPEC.joints;
  if(joints.length!==order.length||joints.some((j,i)=>j.name!==order[i]))throw Error('Go1 joint order differs from its actuators');
  return {version:1,name:'unitree-go1',description:'Kinematic tree of the Unitree Go1 (MuJoCo Menagerie, BSD-3-Clause) as compiled by MuJoCo from MuJoCo Playground go1_mjx_feetonly.xml. Derived by go1ProfileFromModel; regenerate with GO1_WRITE_PROFILE=1 npx vitest run tests/robot-go1.test.ts.',
    source:'public/robots/go1/go1_mjx_feetonly.xml',links,joints,sites};
}

export type Go1Inference=(observation:Float32Array)=>Promise<Float32Array>;
type Command=readonly [forward:number,lateral:number,yaw:number];

/** Playground's 48-value Go1 observation. Gravity is the world down vector in the IMU frame. */
export function go1Observation(state:MujocoRobotState,home:readonly number[],lastAction:Float32Array,command:Command){
  const [w,x,y,z]=state.imu.orientation;
  const gravity=[-2*(x*z-w*y),-2*(y*z+w*x),-(1-2*(x*x+y*y))];
  const linvel=state.sensors.local_linvel;
  if(!linvel||linvel.length!==3)throw Error('Go1 state lacks the local_linvel sensor');
  const observation=new Float32Array(GO1_POLICY.observationSize);
  observation.set([...linvel,...state.imu.angularVelocity,...gravity,...state.q.map((q,i)=>q-home[i]),...state.velocity,...lastAction,...command]);
  return observation;
}

/** Runs Playground's Go1 joystick policy. The command schedule gives forward, lateral (m/s) and yaw (rad/s) targets. */
export class Go1JoystickController implements ControllerAdapter<MujocoRobotState> {
  readonly id=`go1-joystick:${GO1_POLICY_PATH}`;
  readonly requires=['joint-position'] as const;
  private lastAction=new Float32Array(GO1_POLICY.actionSize);
  private limits:[number,number][]=[];
  constructor(private readonly home:readonly number[],private readonly infer:Go1Inference,
    private readonly schedule:(time:number)=>Command){
    if(home.length!==GO1_POLICY.actionSize)throw Error('Go1 home pose must have 12 joints');
  }
  initialPose(robot:RobotDescription){
    if(robot.jointOrder.length!==this.home.length)throw Error(`Controller ${this.id} expects 12 joints; ${robot.name} has ${robot.jointOrder.length}.`);
    this.limits=robot.jointLimits.map(([lo,hi])=>[lo,hi]);
    return this.home.slice();
  }
  reset(){this.lastAction=new Float32Array(GO1_POLICY.actionSize);}
  async act(state:MujocoRobotState){
    const command=this.schedule(state.time);
    if(command.length!==3||command.some((v,i)=>!Number.isFinite(v)||Math.abs(v)>GO1_POLICY.commandLimits[i]))throw Error('Go1 command outside the policy range');
    const action=await this.infer(go1Observation(state,this.home,this.lastAction,command));
    if(action.length!==GO1_POLICY.actionSize||!action.every(Number.isFinite))throw Error('Go1 policy returned an invalid action');
    this.lastAction=Float32Array.from(action);
    // MuJoCo clamps position-actuator controls to ctrlrange, which these actuators inherit from the joint range.
    return this.home.map((h,i)=>Math.min(this.limits[i][1],Math.max(this.limits[i][0],h+GO1_POLICY.actionScale*action[i])));
  }
}

/** Roadmap E2 geometry gate: Rumoca's frames against MuJoCo's, root-relative, in the home pose and at 35/50/65 % of every range. */
export function verifyGo1Kinematics(framesFor:(q:number[])=>Frame[],robot:MujocoArticulatedRobot,profile:RobotProfile,home:readonly number[]):ModelAgreement {
  const poses=[home.slice(),...[.35,.5,.65].map(f=>profile.joints.map(j=>j.limits[0]+f*(j.limits[1]-j.limits[0])))];
  const report:ModelAgreement={poses:0,framesPerPose:profile.links.length+profile.sites.length,maxPositionErrorMetres:0,maxRotationElementError:0};
  const tilted=[Math.cos(.2),.1,-.05,Math.sin(.2)],norm=Math.hypot(...tilted);
  for(const q of poses){
    robot.pose([.3,-.2,.4],tilted.map(v=>v/norm) as [number,number,number,number],q);
    const errors=compareModelFrames(framesFor(q),robot.frames(profile.links.map(l=>l.name),profile.sites.map(s=>s.name)),0);
    report.poses++;
    report.maxPositionErrorMetres=Math.max(report.maxPositionErrorMetres,errors.maxPositionErrorMetres);
    report.maxRotationElementError=Math.max(report.maxRotationElementError,errors.maxRotationElementError);
  }
  if(report.maxPositionErrorMetres>1e-6||report.maxRotationElementError>1e-6)throw Error('Rumoca/MuJoCo Go1 geometry mismatch: '+JSON.stringify(report));
  return report;
}

export interface Go1RunSummary {seconds:number;forwardMetres:number;maxTiltDegrees:number;minHeightMetres:number;finalHeightMetres:number}

/** Runs one episode on a fresh reset and summarizes it. Tilt is the trunk up axis against vertical. */
export async function runGo1Episode(robot:MujocoArticulatedRobot,controller:ControllerAdapter<MujocoRobotState>,seconds:number,seed=0){
  const episode=new RobotEpisode(robot,controller,{seed,maxSteps:Math.round(seconds/.02)});
  episode.reset();
  const states=[robot.snapshot()];
  while(!episode.done){await episode.step();states.push(robot.snapshot());}
  const tilt=(s:MujocoRobotState)=>{const [,x,y]=s.root.quaternion;return Math.acos(Math.min(1,1-2*(x*x+y*y)));};
  const [w,,,z]=states[0].root.quaternion,heading=Math.atan2(2*w*z,1-2*z*z);
  const end=states.at(-1)!.root.position,start=states[0].root.position;
  const summary:Go1RunSummary={seconds:states.at(-1)!.time,
    forwardMetres:(end[0]-start[0])*Math.cos(heading)+(end[1]-start[1])*Math.sin(heading),
    maxTiltDegrees:Math.max(...states.map(tilt))*180/Math.PI,
    minHeightMetres:Math.min(...states.map(s=>s.root.position[2])),finalHeightMetres:end[2]};
  return {states,record:episode.export(),summary};
}

export interface Go1LabView {
  time:number;command:[number,number,number];
  root:{position:[number,number,number];quaternion:[number,number,number,number]};q:number[];
  /** World frames of the profile's links, from Rumoca's root-relative frames placed at MuJoCo's root pose. */
  frames:Frame[];
  tiltDegrees:number;heightMetres:number;sceneContacts:number;
}

/**
 * Roadmap E3: the lab's interactive Go1. It steps exactly as RobotEpisode does (controller, command, one control step),
 * with a velocity command the viewer may change between steps, and poses the display from Rumoca kinematics.
 */
export class Go1LabSession {
  private command:[number,number,number]=[0,0,0];
  private readonly controller:Go1JoystickController;
  private state:MujocoRobotState|undefined;
  constructor(readonly robot:MujocoArticulatedRobot,readonly profile:RobotProfile,private readonly home:readonly number[],private readonly infer:Go1Inference,
    private readonly framesFor:(q:number[])=>Frame[]){
    this.controller=new Go1JoystickController(home,infer,()=>this.command);
  }
  setCommand(command:readonly number[]){
    if(command.length!==3||command.some((v,i)=>!Number.isFinite(v)||Math.abs(v)>GO1_POLICY.commandLimits[i]))throw Error('Go1 command outside the policy range');
    this.command=[command[0],command[1],command[2]];
  }
  reset(){
    this.command=[0,0,0];
    this.state=this.robot.resetSupported(this.controller.initialPose(this.robot.description));
    this.controller.reset();
    return this.view();
  }
  async advance(steps:number){
    if(!this.state)throw Error('Reset the Go1 session first');
    if(!Number.isInteger(steps)||steps<1||steps>500)throw Error('Advance 1 to 500 steps at a time');
    for(let i=0;i<steps;i++){
      this.robot.setCommand(await this.controller.act(this.state));
      this.state=this.robot.step();
    }
    return this.view();
  }
  /** The current state, as MujocoArticulatedRobot.snapshot gives it. */
  snapshot(){if(!this.state)throw Error('Reset the Go1 session first');return this.state;}
  /**
   * Roadmap E4: the seeded push test, exactly as runGo1Push runs it (a fresh reset, zero command), with every
   * second state posed for playback. The session is reset afterwards.
   */
  async pushTest(seed:number){
    const {GO1_PUSH,go1PushForSeed,runGo1Push}=await import('./go1-push');
    const views:Go1LabView[]=[];let step=0;
    const outcome=await runGo1Push(this.robot,this.home,this.infer,seed,go1PushForSeed(seed,GO1_PUSH.contractRange),
      state=>{if(step++%2===0)views.push(this.viewOf(state,[0,0,0]));});
    const last=this.robot.snapshot();
    if(views.at(-1)?.time!==last.time)views.push(this.viewOf(last,[0,0,0]));
    this.reset();
    return {outcome,views,pushAtSeconds:GO1_PUSH.pushAtSeconds,contractRange:GO1_PUSH.contractRange};
  }
  /**
   * Roadmap E6: on `labRobot` (a Go1 in the Go1-scale lab scene), record the map walk, then follow one fixture route exactly as
   * runGo1Route runs it, with every second state posed for playback. This session's own robot is reset afterwards.
   */
  async routeTest(labRobot:MujocoArticulatedRobot,id:string){
    const {GO1_ROUTE,go1LabMeshes,recordGo1Map,runGo1Route}=await import('./go1-route');
    const fixture=GO1_ROUTE.fixtures.find(f=>f.id===id);if(!fixture)throw Error('Choose a Go1 fixture route');
    const scene=go1LabMeshes(),{replay}=await recordGo1Map(labRobot,this.home,this.infer,scene);
    const views:Go1LabView[]=[];let step=0;
    const outcome=await runGo1Route(labRobot,this.home,this.infer,scene,replay,fixture,(s,c)=>{if(step++%2===0)views.push(this.viewOf(s,c));});
    const last=labRobot.snapshot();
    if(views.at(-1)?.time!==last.time)views.push(this.viewOf(last,[0,0,0]));
    this.reset();
    return {outcome,views,boxes:GO1_LAB_BOXES};
  }
  view():Go1LabView{return this.viewOf(this.snapshot(),this.command);}
  private viewOf(s:MujocoRobotState,command:readonly number[]):Go1LabView{
    const [w,x,y,z]=s.root.quaternion,p=s.root.position;
    const R=[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
    // Rumoca places the trunk at its body offset in the model frame; express every frame relative to the trunk first.
    const all=this.framesFor(s.q),t=all[0].position,T=all[0].rotation;
    const frames=all.map(f=>{
      const d=[0,1,2].map(i=>f.position[i]-t[i]);
      const q=[0,1,2].map(i=>T[i]*d[0]+T[3+i]*d[1]+T[6+i]*d[2]);
      const r=[0,1,2].flatMap(i=>[0,1,2].map(j=>T[i]*f.rotation[j]+T[3+i]*f.rotation[3+j]+T[6+i]*f.rotation[6+j]));
      return {position:[0,1,2].map(i=>p[i]+R[3*i]*q[0]+R[3*i+1]*q[1]+R[3*i+2]*q[2]) as [number,number,number],
        rotation:[0,1,2].flatMap(i=>[0,1,2].map(j=>R[3*i]*r[j]+R[3*i+1]*r[3+j]+R[3*i+2]*r[6+j]))};
    });
    return {time:s.time,command:[command[0],command[1],command[2]],root:{position:[...p],quaternion:[w,x,y,z]},q:s.q.slice(),frames:frames.slice(0,this.profile.links.length),
      tiltDegrees:Math.acos(Math.min(1,1-2*(x*x+y*y)))*180/Math.PI,heightMetres:p[2],sceneContacts:s.sceneContacts};
  }
}
