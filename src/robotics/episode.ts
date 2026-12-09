import type {Object3D} from 'three';
import type {Vec3} from './model';
import {levelLidarFrame,sampleSensor} from './sensors';
import {VirtualLidar,readVirtualLidarConfig,type TimedLidarObservation,type VirtualLidarConfig} from './virtual-lidar';

type Quaternion=[number,number,number,number];
export type SensorCapability='joint-state'|'imu'|'contacts'|'level-lidar';
export type ControlCapability='joint-position'|'microduck-reference-gait';

/** What shared orchestration may assume about a robot. Joint order defines every q, velocity and command vector. */
export interface RobotDescription {
  format:'robot-description';version:1;
  name:string;source:string;
  root:'free';
  jointOrder:string[];
  jointLimits:[number,number][];
  controlStepSeconds:number;
  physicsTimestepSeconds:number;
  sensors:SensorCapability[];
  controls:ControlCapability[];
}

export interface ArticulatedState {
  time:number;
  q:number[];velocity:number[];command:number[];
  root:{position:Vec3;quaternion:Quaternion;linearVelocity:Vec3;angularVelocity:Vec3};
  imu:{orientation:Quaternion;angularVelocity:Vec3};
  contacts:number;sceneContacts:number;
}

/** A physics backend with joint-position actuation and a free root. */
export interface ArticulatedRobot<S extends ArticulatedState=ArticulatedState> {
  readonly description:RobotDescription;
  /** Deterministically place the robot supported on the floor in the given joint pose. */
  resetSupported(q:number[]):S;
  setCommand(q:number[]):void;
  step():S;
  snapshot():S;
}

/** Maps observations to joint-position targets. Requirements are checked before the episode starts. */
export interface ControllerAdapter<S extends ArticulatedState=ArticulatedState> {
  readonly id:string;
  readonly requires:readonly ControlCapability[];
  initialPose(robot:RobotDescription):number[];
  reset(state:S,seed:number):void;
  act(state:S):Promise<number[]>|number[];
}

export interface EpisodeOptions {
  seed:number;
  maxSteps:number;
  lidar?:VirtualLidarConfig;
  /** Geometry the virtual LiDAR ray-casts against. It should match the physics scene. */
  scene?:Object3D[];
}

export interface EpisodeObservation {
  time:number;q:number[];velocity:number[];
  imu:ArticulatedState['imu'];
  lidar:TimedLidarObservation<ReturnType<typeof sampleSensor>>[];
}

export interface EpisodeRecord {
  step:number;time:number;q:number[];command:number[];
  /** Simulation truth for evaluation only. Controllers receive observations, not this record. */
  truth:{rootPosition:Vec3;rootQuaternion:Quaternion};
  contacts:number;sceneContacts:number;
}

export function validateDescription(d:RobotDescription){
  if(d.format!=='robot-description'||d.version!==1||!d.name||d.root!=='free'||!d.jointOrder.length||
    new Set(d.jointOrder).size!==d.jointOrder.length||d.jointLimits.length!==d.jointOrder.length||
    d.jointLimits.some(([lo,hi])=>!(Number.isFinite(lo)&&Number.isFinite(hi)&&lo<hi))||
    !(d.controlStepSeconds>0)||!(d.physicsTimestepSeconds>0))throw Error('Invalid robot description');
  return d;
}

/** Shared reset/step/observe/export loop. It contains no robot-specific branches. */
export class RobotEpisode<S extends ArticulatedState=ArticulatedState> {
  private state:S|undefined;
  private stepCount=0;
  private lidar:VirtualLidar<ReturnType<typeof sampleSensor>>|undefined;
  private observations:EpisodeObservation['lidar']=[];
  private records:EpisodeRecord[]=[];
  private latest:EpisodeObservation|undefined;
  private readonly options:EpisodeOptions;

  constructor(readonly robot:ArticulatedRobot<S>,readonly controller:ControllerAdapter<S>,options:EpisodeOptions){
    const description=validateDescription(robot.description);
    const missing=controller.requires.filter(capability=>!description.controls.includes(capability));
    if(missing.length)throw Error(`Controller ${controller.id} requires ${missing.join(', ')}, which ${description.name} does not provide.`);
    if(!Number.isInteger(options.seed)||options.seed<0||options.seed>0xffffffff)throw Error('Seed must be a uint32');
    if(!Number.isInteger(options.maxSteps)||options.maxSteps<1||options.maxSteps>20000)throw Error('Invalid episode step limit');
    if(options.lidar){
      if(!description.sensors.includes('level-lidar'))throw Error(`${description.name} does not provide a level LiDAR.`);
      if(!options.scene?.length)throw Error('A LiDAR episode needs scan geometry.');
      readVirtualLidarConfig(options.lidar);
    }
    this.options={...options};
  }

  reset():EpisodeObservation{
    const description=this.robot.description;
    const pose=this.controller.initialPose(description);
    if(pose.length!==description.jointOrder.length||pose.some((v,i)=>!Number.isFinite(v)||v<description.jointLimits[i][0]-1e-9||v>description.jointLimits[i][1]+1e-9)){
      throw Error(`Controller ${this.controller.id} gave an initial pose outside ${description.name}'s joint limits.`);
    }
    this.state=this.robot.resetSupported(pose);
    this.stepCount=0;this.observations=[];this.records=[];
    this.lidar=this.options.lidar?new VirtualLidar(this.options.lidar):undefined;
    this.controller.reset(this.state,this.options.seed);
    this.record();
    return this.observe();
  }

  get done(){return !this.state||this.stepCount>=this.options.maxSteps;}

  async step():Promise<EpisodeObservation>{
    if(!this.state)throw Error('Reset the episode first.');
    if(this.done)throw Error('Episode reached its step limit.');
    const command=await this.controller.act(this.state);
    const d=this.robot.description;
    if(!Array.isArray(command)||command.length!==d.jointOrder.length||!command.every(Number.isFinite)){
      throw Error(`Controller ${this.controller.id} returned an invalid joint command.`);
    }
    this.robot.setCommand(command);
    this.state=this.robot.step();
    this.stepCount++;
    this.record();
    return this.observe();
  }

  observe():EpisodeObservation{
    if(!this.latest)throw Error('Reset the episode first.');
    return this.latest;
  }

  private record(){
    const s=this.state!;
    const lidar=this.lidar?this.lidar.advance(s.time,()=>sampleSensor(
      levelLidarFrame(s.root.position,s.imu.orientation,this.lidar!.config.heightMetres),'lidar',
      this.options.scene!,this.lidar!.config.rangeMetres,this.lidar!.config.rays)):[];
    this.observations.push(...lidar);
    this.records.push({step:this.stepCount,time:s.time,q:s.q.slice(),command:s.command.slice(),
      truth:{rootPosition:s.root.position.slice() as Vec3,rootQuaternion:s.root.quaternion.slice() as Quaternion},
      contacts:s.contacts,sceneContacts:s.sceneContacts});
    this.latest={time:s.time,q:s.q.slice(),velocity:s.velocity.slice(),imu:{orientation:[...s.imu.orientation],angularVelocity:[...s.imu.angularVelocity]},lidar};
  }

  export(){
    if(!this.state)throw Error('Reset the episode first.');
    const first=this.records[0].truth.rootPosition,last=this.records.at(-1)!.truth.rootPosition;
    return {format:'robot-episode',version:1,robot:this.robot.description,
      controller:{id:this.controller.id,requires:[...this.controller.requires]},
      seed:this.options.seed,maxSteps:this.options.maxSteps,lidarConfig:this.lidar?.config??null,
      records:this.records,lidarObservations:this.observations,
      summary:{steps:this.stepCount,time:this.state.time,
        rootDisplacementMetres:Math.hypot(last[0]-first[0],last[1]-first[1]),finalRootHeightMetres:last[2],
        lidarScans:this.observations.length}};
  }
}
