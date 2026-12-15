import type {MainModule,MjData,MjModel} from '@mujoco/mujoco';
import {COUPLED_STEP,COUPLED_TIMESTEP,type CoupledMicroduck,type CoupledSnapshot} from './coupled';
import type {ArticulatedRobot,ArticulatedState,ControllerAdapter,RobotDescription} from './episode';
import {labBoxes} from './lab-scene';
import {FLAT,groundHeight,groundNormal,multiplyQuaternion,slopeQuaternion,validateTerrain,type Terrain} from './terrain';
import type {RobotProfile,Vec3} from './model';
import {REFERENCE_POLICY_PATH,ReferenceGait,type GaitInference} from './walking';

type Quaternion=[number,number,number,number];
const read=(values:Float64Array,start:number,count:number)=>Array.from(values.subarray(start,start+count));
const readAny=(values:ArrayLike<number>,start:number,count:number)=>Array.from({length:count},(_,i)=>Number(values[start+i]));

/** One display shape of a MuJoCo robot, posed relative to its body (see MujocoArticulatedRobot.visualGeometry). */
export type VisualGeometry={body:string;position:Vec3;quaternion:Quaternion;rgba:number[]}&
  ({kind:'mesh';vertices:Float32Array;faces:Uint32Array}|{kind:'sphere';radius:number});

/** Adapts the verified Microduck simulator without changing its dynamics or contact handling. */
export class MicroduckEpisodeRobot implements ArticulatedRobot<CoupledSnapshot> {
  readonly description:RobotDescription;
  constructor(readonly sim:CoupledMicroduck,readonly profile:RobotProfile){
    this.description={format:'robot-description',version:1,name:profile.name,
      source:'public/robots/microduck-walk.xml with public/robots/microduck.json',root:'free',
      jointOrder:profile.joints.map(joint=>joint.name),jointLimits:profile.joints.map(joint=>[...joint.limits] as [number,number]),
      controlStepSeconds:COUPLED_STEP,physicsTimestepSeconds:sim.info.timestep,
      sensors:['joint-state','imu','contacts','level-lidar'],controls:['joint-position','microduck-reference-gait']};
  }
  resetSupported(q:number[]){return this.sim.resetStanding(q,0);}
  setCommand(q:number[]){this.sim.setCommand(q);}
  step(){return this.sim.step();}
  snapshot(){return this.sim.snapshot();}
}

/** Runs the pinned VelStand policy from episode states using a time-scheduled velocity command. */
export class MicroduckReferenceGaitController implements ControllerAdapter<CoupledSnapshot> {
  readonly id=`reference-gait:${REFERENCE_POLICY_PATH}`;
  readonly requires=['joint-position','microduck-reference-gait'] as const;
  private gait:ReferenceGait|undefined;
  constructor(private readonly sim:CoupledMicroduck,private readonly profile:RobotProfile,private readonly infer:GaitInference,
    private readonly schedule:(time:number)=>[forward:number,yaw:number]){}
  initialPose(){return ReferenceGait.pose(this.profile);}
  reset(){this.gait=new ReferenceGait(this.sim,this.profile,this.infer,undefined,false);}
  act(state:CoupledSnapshot){
    if(!this.gait)throw Error('Reset the controller first.');
    return this.gait.command(...this.schedule(state.time),state);
  }
}

/** Holds or scripts joint-position targets for any robot that accepts them. */
export class JointTargetController implements ControllerAdapter {
  readonly requires=['joint-position'] as const;
  constructor(readonly id:string,private readonly pose:number[],private readonly script?:(time:number,pose:number[])=>number[]){}
  initialPose(robot:RobotDescription){
    if(this.pose.length!==robot.jointOrder.length)throw Error(`Controller ${this.id} has ${this.pose.length} joints; ${robot.name} has ${robot.jointOrder.length}.`);
    return this.pose.slice();
  }
  reset(){}
  act(state:ArticulatedState){return this.script?this.script(state.time,this.pose.slice()):this.pose.slice();}
}

export interface MujocoRobotSpec {
  name:string;source:string;rootJoint:string;joints:string[];orientationSensor:string;gyroSensor:string;
  /** Actuator names in joint order, when they differ from the hinge names. */
  actuators?:string[];
  /** Further sensors to report in state.sensors, by name. */
  extraSensors?:string[];
}

/** State of a generic MuJoCo robot, with any extra named sensor readings. */
export interface MujocoRobotState extends ArticulatedState {sensors:Record<string,number[]>}

/** Generic free-root MuJoCo backend: position actuators named after their hinges, an IMU and box/capsule/sphere collision geometry. */
export class MujocoArticulatedRobot implements ArticulatedRobot<MujocoRobotState> {
  readonly description:RobotDescription;
  private readonly joints:{position:number;velocity:number;actuator:number}[];
  private readonly rootPosition:number;private readonly rootVelocity:number;
  private readonly orientation:number;private readonly gyro:number;
  private readonly substeps:number;
  private readonly extra:{name:string;address:number;size:number}[];

  /** `assets` are written into MuJoCo's virtual file system under their given paths, for meshes. */
  static create(engine:MainModule,xml:string,spec:MujocoRobotSpec,assets?:ReadonlyMap<string,Uint8Array>,terrain:Terrain=FLAT){
    validateTerrain(terrain);
    let model:MjModel;
    if(assets?.size){
      const vfs=new engine.MjVFS();
      try {for(const [path,bytes] of assets)vfs.addBuffer(path,bytes);model=engine.MjModel.from_xml_string(xml,vfs);}
      finally {vfs.delete();}
    } else model=engine.MjModel.from_xml_string(xml);
    let data:MjData|undefined;
    try {data=new engine.MjData(model);return new MujocoArticulatedRobot(engine,model,data,spec,terrain);}
    catch(error){data?.delete();model.delete();throw error;}
  }

  /** `terrain` must match the geometry in the scene XML; it only changes where resetSupported places the robot (roadmap E5). */
  private constructor(private readonly engine:MainModule,private readonly model:MjModel,private readonly data:MjData,spec:MujocoRobotSpec,
    readonly terrain:Terrain=FLAT){
    const {mjOBJ_JOINT,mjOBJ_ACTUATOR,mjOBJ_SENSOR}=engine.mjtObj;
    const lookup=(type:number,name:string)=>{const id=engine.mj_name2id(model,type,name);if(id<0)throw Error(`Missing ${spec.name} model element: ${name}`);return id;};
    const root=lookup(mjOBJ_JOINT.value,spec.rootJoint);
    if(model.jnt_type[root]!==engine.mjtJoint.mjJNT_FREE.value)throw Error(`${spec.name} root is not free`);
    this.rootPosition=model.jnt_qposadr[root];this.rootVelocity=model.jnt_dofadr[root];
    this.orientation=model.sensor_adr[lookup(mjOBJ_SENSOR.value,spec.orientationSensor)];
    this.gyro=model.sensor_adr[lookup(mjOBJ_SENSOR.value,spec.gyroSensor)];
    if(spec.actuators&&spec.actuators.length!==spec.joints.length)throw Error(`${spec.name} needs one actuator per joint`);
    this.extra=(spec.extraSensors??[]).map(name=>{const id=lookup(mjOBJ_SENSOR.value,name);return {name,address:model.sensor_adr[id],size:model.sensor_dim[id]};});
    const limits:[number,number][]=[];
    this.joints=spec.joints.map((name,i)=>{
      const id=lookup(mjOBJ_JOINT.value,name),actuator=lookup(mjOBJ_ACTUATOR.value,spec.actuators?.[i]??name);
      if(model.jnt_type[id]!==engine.mjtJoint.mjJNT_HINGE.value||model.actuator_trnid[2*actuator]!==id||!model.jnt_limited[id]){
        throw Error(`${spec.name} actuator does not drive a limited hinge: ${name}`);
      }
      limits.push([model.jnt_range[2*id],model.jnt_range[2*id+1]]);
      return {position:model.jnt_qposadr[id],velocity:model.jnt_dofadr[id],actuator};
    });
    const timestep=model.opt.timestep;
    this.substeps=Math.round(COUPLED_STEP/timestep);
    if(Math.abs(this.substeps*timestep-COUPLED_STEP)>1e-12)throw Error(`${spec.name} timestep must divide the ${COUPLED_STEP} s control step`);
    this.description={format:'robot-description',version:1,name:spec.name,source:spec.source,root:'free',
      jointOrder:spec.joints.slice(),jointLimits:limits,controlStepSeconds:COUPLED_STEP,physicsTimestepSeconds:timestep,
      sensors:['joint-state','imu','contacts','level-lidar'],controls:['joint-position']};
  }

  resetSupported(q:number[]){
    const {engine,model,data}=this;
    this.validate(q);
    engine.mj_resetData(model,data);
    this.joints.forEach((joint,i)=>{data.qpos[joint.position]=q[i];});
    this.setCommand(q);
    engine.mj_forward(model,data);
    if(this.terrain.kind!=='flat')return this.placeOnTerrain();
    let lowest=Infinity;
    const {mjGEOM_SPHERE,mjGEOM_CAPSULE,mjGEOM_BOX}=engine.mjtGeom;
    for(let g=0;g<model.ngeom;g++){
      // World geometry and geoms that can never collide (visual meshes) do not support the robot.
      if(model.geom_bodyid[g]===0||(model.geom_contype[g]===0&&model.geom_conaffinity[g]===0))continue;
      const z=data.geom_xpos[3*g+2],r=read(data.geom_xmat,9*g+6,3),size=read(model.geom_size,3*g,3),type=model.geom_type[g];
      if(type===mjGEOM_SPHERE.value)lowest=Math.min(lowest,z-size[0]);
      else if(type===mjGEOM_CAPSULE.value)lowest=Math.min(lowest,z-Math.abs(r[2])*size[1]-size[0]);
      else if(type===mjGEOM_BOX.value)lowest=Math.min(lowest,z-r.reduce((sum,v,k)=>sum+Math.abs(v)*size[k],0));
      else throw Error(`${this.description.name} supported placement handles only sphere, capsule and box geometry`);
    }
    if(!Number.isFinite(lowest))throw Error(`${this.description.name} has no collision geometry`);
    data.qpos[this.rootPosition+2]+=.001-lowest;
    engine.mj_forward(model,data);
    return this.snapshot();
  }

  /**
   * Roadmap E5: on a slope, rotate the robot to the surface about its root; on any terrain, move it along the surface normal
   * until its lowest collision sphere is 1 mm above the surface beneath that sphere's centre.
   */
  private placeOnTerrain(){
    const {engine,model,data,terrain}=this,n=groundNormal(terrain),r=this.rootPosition+3;
    if(terrain.kind==='slope'){
      const q=multiplyQuaternion(slopeQuaternion(terrain),read(data.qpos,r,4));
      q.forEach((v,i)=>{data.qpos[r+i]=v;});
      engine.mj_forward(model,data);
    }
    let lowest=Infinity;
    for(let g=0;g<model.ngeom;g++){
      if(model.geom_bodyid[g]===0||(model.geom_contype[g]===0&&model.geom_conaffinity[g]===0))continue;
      if(model.geom_type[g]!==engine.mjtGeom.mjGEOM_SPHERE.value)throw Error(`${this.description.name} terrain placement handles only sphere geometry`);
      const c=read(data.geom_xpos,3*g,3),radius=model.geom_size[3*g];
      lowest=Math.min(lowest,(terrain.kind==='slope'?n[0]*c[0]+n[1]*c[1]+n[2]*c[2]:c[2]-groundHeight(terrain,c[0],c[1]))-radius);
    }
    if(!Number.isFinite(lowest))throw Error(`${this.description.name} has no collision geometry`);
    for(let k=0;k<3;k++)data.qpos[this.rootPosition+k]+=(.001-lowest)*n[k];
    engine.mj_forward(model,data);
    return this.snapshot();
  }

  /**
   * Roadmap E6: the smallest distance from any of the robot's collision shapes (geom group 3, which includes shapes the
   * model leaves non-colliding) to any world geom whose name starts with `prefix`, capped at `cap`. At or below 0 they touch.
   */
  clearanceTo(prefix:string,cap=1){
    const {engine,model,data}=this;
    if(!this.clearancePairs||this.clearancePairs.prefix!==prefix){
      const world:number[]=[],own:number[]=[];
      for(let g=0;g<model.ngeom;g++){
        if(model.geom_bodyid[g]===0){if(engine.mj_id2name(model,engine.mjtObj.mjOBJ_GEOM.value,g)?.startsWith(prefix))world.push(g);}
        else if(model.geom_group[g]===3)own.push(g);
      }
      if(!world.length||!own.length)throw Error(`No ${prefix} scene geoms or robot collision shapes`);
      this.clearancePairs={prefix,world,own,fromto:new Float64Array(6)};
    }
    const {world,own,fromto}=this.clearancePairs;
    let closest=cap;
    for(const a of own)for(const b of world)closest=Math.min(closest,engine.mj_geomDistance(model,data,a,b,cap,fromto));
    return closest;
  }
  private clearancePairs:{prefix:string;world:number[];own:number[];fromto:Float64Array}|undefined;

  private validate(q:number[]){
    const limits=this.description.jointLimits;
    if(!Array.isArray(q)||q.length!==limits.length||q.some((v,i)=>!Number.isFinite(v)||v<limits[i][0]-1e-9||v>limits[i][1]+1e-9)){
      throw Error(`Joint target outside ${this.description.name} limits`);
    }
  }

  setCommand(q:number[]){this.validate(q);this.joints.forEach((joint,i)=>{this.data.ctrl[joint.actuator]=q[i];});}

  step(){
    const {engine,model,data}=this,expected=data.time+COUPLED_STEP;
    for(let i=0;i<this.substeps;i++)engine.mj_step(model,data);
    if(Math.abs(data.time-expected)>1e-8)throw Error('MuJoCo simulation time reset unexpectedly');
    engine.mj_forward(model,data);
    return this.snapshot();
  }

  /** Adds a horizontal velocity (m/s) to the free root, as CoupledMicroduck.pushRoot does (roadmap E4). */
  pushRoot(dx:number,dy:number,maxSpeed=5){
    if(![dx,dy].every(Number.isFinite)||Math.hypot(dx,dy)>maxSpeed+1e-12)throw Error('Invalid push');
    this.data.qvel[this.rootVelocity]+=dx;
    this.data.qvel[this.rootVelocity+1]+=dy;
    this.engine.mj_forward(this.model,this.data);
    return this.snapshot();
  }

  /** World frames of named bodies and sites, for geometry checks against Rumoca. */
  frames(bodies:string[],sites:string[]){
    const {engine,model,data}=this,{mjOBJ_BODY,mjOBJ_SITE}=engine.mjtObj;
    const id=(type:number,name:string)=>{const i=engine.mj_name2id(model,type,name);if(i<0)throw Error(`Missing ${this.description.name} frame: ${name}`);return i;};
    return [...bodies.map(name=>{const i=id(mjOBJ_BODY.value,name);return {position:read(data.xpos,3*i,3) as Vec3,rotation:read(data.xmat,9*i,9)};}),
      ...sites.map(name=>{const i=id(mjOBJ_SITE.value,name);return {position:read(data.site_xpos,3*i,3) as Vec3,rotation:read(data.site_xmat,9*i,9)};})];
  }

  /** Place the root and joints without stepping, then recompute kinematics. */
  pose(rootPosition:Vec3,rootQuaternion:Quaternion,q:number[]){
    this.validate(q);
    const {engine,model,data}=this;
    rootPosition.forEach((v,i)=>{data.qpos[this.rootPosition+i]=v;});
    rootQuaternion.forEach((v,i)=>{data.qpos[this.rootPosition+3+i]=v;});
    this.joints.forEach((joint,i)=>{data.qpos[joint.position]=q[i];});
    engine.mj_forward(model,data);
  }

  snapshot():MujocoRobotState{
    const {data,model}=this;
    const q=this.joints.map(j=>Number(data.qpos[j.position])),velocity=this.joints.map(j=>Number(data.qvel[j.velocity]));
    const root={position:read(data.qpos,this.rootPosition,3) as Vec3,quaternion:read(data.qpos,this.rootPosition+3,4) as Quaternion,
      linearVelocity:read(data.qvel,this.rootVelocity,3) as Vec3,angularVelocity:read(data.qvel,this.rootVelocity+3,3) as Vec3};
    if(![data.time,...q,...velocity,...root.position,...root.quaternion].every(Number.isFinite))throw Error('MuJoCo returned nonfinite state');
    let sceneContacts=0;
    if(data.ncon){
      const contacts=data.contact;
      try {
        for(let i=0;i<contacts.size();i++){
          const contact=contacts.get(i);if(!contact)continue;
          try {if(contact.efc_address>=0&&(model.geom_bodyid[contact.geom1]===0||model.geom_bodyid[contact.geom2]===0))sceneContacts++;}
          finally {contact.delete();}
        }
      } finally {contacts.delete();}
    }
    const sensors=Object.fromEntries(this.extra.map(s=>[s.name,read(data.sensordata,s.address,s.size)]));
    return {time:data.time,q,velocity,root,contacts:data.ncon,sceneContacts,sensors,
      command:this.joints.map(j=>Number(data.ctrl[j.actuator])),
      imu:{orientation:read(data.sensordata,this.orientation,4) as Quaternion,angularVelocity:read(data.sensordata,this.gyro,3) as Vec3}};
  }

  /**
   * Display geometry for a viewer (roadmap E3): every mesh geom that never collides, with the compiled mesh's own
   * vertices (MuJoCo recentres meshes, so the source files would need its offsets), plus sphere geoms that touch
   * the world, such as feet. Poses are relative to the geom's body.
   */
  visualGeometry():VisualGeometry[]{
    const {engine,model}=this,{mjOBJ_BODY}=engine.mjtObj,{mjGEOM_MESH,mjGEOM_SPHERE}=engine.mjtGeom;
    const out:VisualGeometry[]=[];
    for(let g=0;g<model.ngeom;g++){
      const body=model.geom_bodyid[g];if(body===0)continue;
      const type=model.geom_type[g],visualOnly=model.geom_contype[g]===0&&model.geom_conaffinity[g]===0;
      const base:{body:string;position:Vec3;quaternion:Quaternion;rgba:number[]}={body:engine.mj_id2name(model,mjOBJ_BODY.value,body),position:readAny(model.geom_pos,3*g,3) as Vec3,
        quaternion:readAny(model.geom_quat,4*g,4) as Quaternion,rgba:readAny(model.geom_rgba,4*g,4)};
      const material=model.geom_matid[g];if(material>=0)base.rgba=readAny(model.mat_rgba,4*material,4);
      if(type===mjGEOM_MESH.value&&visualOnly){
        const mesh=model.geom_dataid[g],v0=model.mesh_vertadr[mesh],nv=model.mesh_vertnum[mesh],f0=model.mesh_faceadr[mesh],nf=model.mesh_facenum[mesh];
        out.push({...base,kind:'mesh',vertices:Float32Array.from(model.mesh_vert.subarray(3*v0,3*(v0+nv))),faces:Uint32Array.from(model.mesh_face.subarray(3*f0,3*(f0+nf)))});
      } else if(type===mjGEOM_SPHERE.value&&model.geom_conaffinity[g]!==0)out.push({...base,kind:'sphere',radius:Number(model.geom_size[3*g])});
    }
    return out;
  }

  free(){this.data.delete();this.model.delete();}
}

/** A two-skid free-root sled in the lab scene. It exists to exercise shared orchestration, not to model hardware. */
export function syntheticSledXml(){
  const boxes=labBoxes.map(box=>`<geom name="lab_${box.name}" type="box" size="${box.size.map(v=>v/2).join(' ')}" pos="${box.center.join(' ')}"/>`);
  const leg=(name:string,x:number)=>`<body name="${name}_leg" pos="${x} 0 -0.02">
      <joint name="${name}_hip" type="hinge" axis="0 1 0" range="-0.6 0.6" limited="true" damping="0.02"/>
      <geom name="${name}_skid" type="box" size="0.008 0.05 0.03" pos="0 0 -0.03" mass="0.08" friction="0.8"/>
    </body>`;
  return `<mujoco model="synthetic-sled">
  <compiler angle="radian"/>
  <option timestep="${COUPLED_TIMESTEP}"/>
  <worldbody>
    ${boxes.join('\n    ')}
    <body name="torso" pos="0 0 0.2">
      <freejoint name="root"/>
      <geom name="torso_box" type="box" size="0.08 0.05 0.02" mass="0.5"/>
      <site name="imu"/>
      ${leg('front',.06)}
      ${leg('rear',-.06)}
    </body>
  </worldbody>
  <actuator>
    <position name="front_hip" joint="front_hip" kp="3" ctrlrange="-0.6 0.6"/>
    <position name="rear_hip" joint="rear_hip" kp="3" ctrlrange="-0.6 0.6"/>
  </actuator>
  <sensor>
    <framequat name="orientation" objtype="site" objname="imu"/>
    <gyro name="angular-velocity" site="imu"/>
  </sensor>
</mujoco>`;
}

export const syntheticSledSpec:MujocoRobotSpec={name:'synthetic-sled',source:'syntheticSledXml() in src/robotics/episode-robots.ts',
  rootJoint:'root',joints:['front_hip','rear_hip'],orientationSensor:'orientation',gyroSensor:'angular-velocity'};

/** Alternating skid targets for the synthetic sled. */
export function syntheticSledRock(time:number){
  const phase=2*Math.PI*1.5*time;
  return [.45*Math.sin(phase),.45*Math.sin(phase-Math.PI/2)];
}
