import type {ImuErrorModel} from './imu-model';
import {VirtualLidar,type VirtualLidarConfig} from './virtual-lidar';
import type {ReplayRoute} from './lidar-replay';
import {BoxGeometry, Mesh, MeshBasicMaterial} from 'three';
import {COUPLED_STEP, type CoupledMicroduck, type CoupledSnapshot, type StandingPlacement} from './coupled';
import {labBoxes,replayObstacleSize} from './lab-scene';
import {MappingSession} from './localization';
import {OccupancyMap, type Point2} from './mapping';
import type {Pose2} from './odometry';
import type {RobotProfile} from './model';
import {levelLidarFrame, sampleSensor} from './sensors';
import {blockingRouteHit,planObservedDetour,smoothObservedDetour} from './replay-obstacle';
import {BODY_CLEARANCE_MARGIN,bodyBoxClearance,bodyRouteClearance,bodyRouteHit,type BodyOutline} from './body-outline';
import {readOrientation} from './standing';
import {RELOCALIZATION,StoredMapLocalizer,type StoredKeyframe} from './relocalization';
import {ReferenceGait, type GaitInference} from './walking';
import type {SelfOcclusion} from './self-occlusion';

const GOAL: Point2 = [.128, -.126];
export const WAYPOINT_TOLERANCE = .038;
const CLEARANCE = .1;
// Leave room for settling drift inside the unchanged final goal tolerance.
export const FINAL_APPROACH_RADIUS = .025;
export const HOLD_SECONDS = 2;
const TRIAL_TIMEOUT = 22;
const STOP_DWELL = .47;
const SCAN_TICKS = 5;

export const BRAKE_HOLD_SECONDS=.5;
export const BRAKE_TIMEOUT=2;
const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a));

// Shared scene geometry. The ideal horizontal scanner has fixed height and follows root XY/yaw.
const scanScene = labBoxes.map(box => {
  const mesh = new Mesh(new BoxGeometry(...box.size), new MeshBasicMaterial());
  mesh.position.set(...box.center);
  mesh.updateMatrixWorld(true);
  return mesh;
});

const replayObstacleMesh=new Mesh(new BoxGeometry(...replayObstacleSize),new MeshBasicMaterial());

/** Self-occlusion tally for one trial (roadmap B3b). */
export interface SelfOcclusionStats {scans:number;occludedRays:number;maxOccludedRays:number}
function scanAt(state: CoupledSnapshot, rangeError?: () => number,config?:VirtualLidarConfig,occlusion?:{model:SelfOcclusion;stats:SelfOcclusionStats}) {
  if(state.testObstacle){
    replayObstacleMesh.position.set(...state.testObstacle.position);
    replayObstacleMesh.updateMatrixWorld(true);
  }
  const scene=state.testObstacle?[...scanScene,replayObstacleMesh]:scanScene;
  let scan = sampleSensor(levelLidarFrame(state.root.position,state.imu.orientation,config?.heightMetres), 'lidar', scene,config?.rangeMetres,config?.rays);
  if(occlusion){
    const result=occlusion.model.apply(scan,state.frames);scan=result.scan;
    occlusion.stats.scans++;occlusion.stats.occludedRays+=result.occludedRays;
    occlusion.stats.maxOccludedRays=Math.max(occlusion.stats.maxOccludedRays,result.occludedRays);
  }
  if (rangeError) scan.ranges = scan.ranges.map(range => range === null ? null : Math.max(.005, Math.min(scan.maxRange, range + rangeError())));
  return scan;
}

export function corners(path: Point2[]) {
  return path.filter((point, i) => {
    if (i === 0) return false;
    if (i === path.length - 1) return true;
    const before = path[i - 1], after = path[i + 1];
    return Math.abs((point[0] - before[0]) * (after[1] - point[1]) -
      (point[1] - before[1]) * (after[0] - point[0])) > 1e-6;
  });
}

type RoutePhase = 'settling' | 'walking' | 'turning' | 'holding' | 'passed' | 'fallen' | 'tracking-lost' | 'timed-out' | 'goal-miss' | 'braking' | 'blocked' | 'stop-failed' | 'insertion-rejected' | 'replan-refused' | 'resuming' | 'plan-refused' | 'recovering' | 'recovery-failed' | 'leg-passed' | 'leg-blocked';
/** Result of one mission leg (roadmap C3). */
export interface MissionLeg {goal:Point2;startedAtSeconds:number;waypoints:Point2[];footprintRadiusMetres:number;passedAtSeconds:number|null;trueGoalErrorMetres:number|null}
/** A root velocity change applied mid-route (roadmap C2). Heading is in the world frame. */
export interface ScheduledPush {atSeconds:number;speed:number;headingRad:number}
/** IMU trigger and calm test shared with the push-recovery contract (STEPPING_TRIGGER, HAND_BACK). */
export const ROUTE_RECOVERY={triggerWindowSeconds:1,gyroRadPerSecond:.6,tiltRad:.07,calmSeconds:.3,calmTiltRad:5*Math.PI/180,calmGyroRadPerSecond:.3,calmSpeedMetresPerSecond:.05,maxRecoverySeconds:4} as const;
interface RouteRecovery {pushedAtSeconds:number;triggeredAtSeconds:number|null;resumedAtSeconds:number|null;resumeEstimate?:Pose2;waypoints?:Point2[];
  trackingLostAtSeconds:number|null;resumeFootprintRadiusMetres?:number;relocalization?:{status:'relocalized'|'tracking-lost';attempts:number;positionErrorMetres?:number;reason?:string};
  sceneContactSubstepsAfterResume:number;fellAfterResume:boolean}
export interface ScheduledObstacle {position:Point2;appearAtSeconds:number}
interface Obstruction {detectedAtSeconds:number;hit:Point2}
interface Detour {
  stoppedAtSeconds:number; detectedAtSeconds:number; newScansDuringBrake:number;
  startEstimate:Pose2; points:Point2[]; waypoints:Point2[]; footprintRadiusMetres:number;
}
interface ObstacleTrial {appearedAtSeconds:number;robotContactFrames:number;minimumRootClearanceMetres:number}
export interface NavigationStatus {
  phase: RoutePhase;
  done: boolean;
  waypoints: Point2[];
  visited: number;
  estimate: Pose2;
  goalError: number;
  localizationError: number;
  holdTime: number;
  detail?: string;
  replay?: {route:ReplayRoute;trueGoalErrorMetres:number;obstruction?:Obstruction;obstacleTrial?:ObstacleTrial;
    brakingHoldSeconds:number; insertionClearanceMetres?:number; insertionBodyClearanceMetres?:number;
    detour?:Detour; liveScansDuringBrake?:number; contactSubsteps:number; sceneContactSubsteps?:number;
    lidar?:{config:VirtualLidarConfig;scansUsed:number;lastCaptureSeconds:number|null;lastDeliverySeconds:number|null};
    recovery?:RouteRecovery;
    mission?:{goals:Point2[];legs:MissionLeg[];blockedLeg?:{index:number;goal:Point2;reason:string}}};
}
export type NavigationSnapshot = CoupledSnapshot & {navigation: NavigationStatus};

export class NavigationPlanError extends Error {}

/**
 * The route follower's control law: turn in place toward the waypoint when the bearing error exceeds 0.32 rad
 * (until it falls below 0.19 rad), otherwise walk forward with proportional yaw. Returns the next turning state.
 */
export function followWaypoint(estimate:Pose2,waypoint:Point2,turning:boolean){
  const dx=waypoint[0]-estimate.x,dy=waypoint[1]-estimate.y;
  const error=wrap(Math.atan2(dy,dx)-estimate.yaw);
  if(Math.abs(error)>.32)turning=true;
  if(Math.abs(error)<.19)turning=false;
  return {forward:turning?0:.35,yaw:turning?.85*Math.sign(error):.5*error,turning,distance:Math.hypot(dx,dy)};
}
export interface NavigationOptions {
  initial?: StandingPlacement & {roll: number};
  rangeError?: () => number;
  replayRoute?: ReplayRoute;
  obstacle?:ScheduledObstacle;
  resumeAfterObstacle?:boolean;
  lidarConfig?:VirtualLidarConfig;
  /** When given, replay routes and detours must also clear the swept body outline (roadmap C1). */
  bodyOutline?:BodyOutline;
  /** Push the robot once mid-route; it recovers with the gait and replans to the goal (roadmap C2). */
  push?:ScheduledPush;
  /** Further goals after the replay route's goal, each planned on the observed map when the previous leg holds (roadmap C3). */
  missionGoals?:Point2[];
  /** The robot's own body blocks LiDAR rays; blocked rays report no return (roadmap B3b). */
  selfOcclusion?:SelfOcclusion;
  /** Count non-sole scene contacts for the whole trial and report them as replay.sceneContactSubsteps (roadmap C5). */
  auditSceneContacts?:boolean;
  /**
   * Roadmap B5: a seeded IMU error model (B3a). The gait, LiDAR levelling, the push-recovery trigger and calm test, and the
   * brake-hold and goal-hold tests read it; the fall test keeps the true sensor.
   */
  imu?:{model:ImuErrorModel;seed:number};
}

export class NavigationTrial {
  private readonly gait: ReferenceGait;
  private obstruction:Obstruction|undefined;
  private obstacleTrial:ObstacleTrial|undefined;
  private brakeHoldTicks=0;
  private detour:Detour|undefined;
  private scansAtDetection=0;
  private insertionClearanceMetres:number|undefined;
  private insertionBodyClearanceMetres:number|undefined;
  private readonly mapping = new MappingSession(new OccupancyMap());
  private waypoints: Point2[];
  private current: NavigationSnapshot;
  private scanTick = 0;
  private readonly lidar?:VirtualLidar<ReturnType<typeof scanAt>>;
  private readonly occlusion?:{model:SelfOcclusion;stats:SelfOcclusionStats};
  /** Rays the robot's own body blocked, when self-occlusion is on. */
  get selfOcclusionStats():SelfOcclusionStats|undefined {return this.occlusion&&{...this.occlusion.stats};}
  private lidarReady=true;
  private lidarScansUsed=0;
  private lidarTiming:{lastCaptureSeconds:number;lastDeliverySeconds:number}|undefined;
  private visited = 0;
  private stopUntil = .45;
  private turning = false;
  private holdTicks = 0;
  private estimate: Pose2;
  private localizationError = 0;
  private recovery:RouteRecovery|undefined;
  private legStartedAt=0;
  private readonly legs:MissionLeg[]=[];
  private blockedLeg:{index:number;goal:Point2;reason:string}|undefined;
  private recovering=false;
  private readonly keyframes:StoredKeyframe[]=[];
  private lostScan:ReturnType<typeof scanAt>|undefined;
  private relocalizationAttempts=0;
  private calmTicks=0;

  constructor(private readonly sim: CoupledMicroduck, profile: RobotProfile, infer: GaitInference, private readonly options: NavigationOptions = {}) {
    if(options.selfOcclusion)this.occlusion={model:options.selfOcclusion,stats:{scans:0,occludedRays:0,maxOccludedRays:0}};
    const obstacle=options.obstacle;
    if(obstacle&&(!options.replayRoute||!Number.isFinite(obstacle.appearAtSeconds)||obstacle.appearAtSeconds<0||
      obstacle.appearAtSeconds>=TRIAL_TIMEOUT||!obstacle.position.every(Number.isFinite))){
      throw Error('Invalid obstacle schedule');
    }
    const push=options.push;
    if(push&&(!options.replayRoute||![push.atSeconds,push.speed,push.headingRad].every(Number.isFinite)||push.atSeconds<.45||push.atSeconds>=TRIAL_TIMEOUT||push.speed<0||push.speed>1)){
      throw Error('Invalid push schedule');
    }
    this.gait = new ReferenceGait(sim, profile, infer, options.initial);
    if(options.imu)this.gait.sync(sim.configureImu(options.imu.model,options.imu.seed));
    if(push||options.auditSceneContacts)sim.auditProhibitedContacts(true);
    const goals=options.missionGoals;
    if(goals&&(!options.replayRoute||goals.length<1||goals.length>2||!goals.every(g=>g.length===2&&g.every(Number.isFinite)))){
      throw Error('A mission needs a replay route and one or two further goals.');
    }
    this.mapping.reset('estimated');
    const initial = this.gait.snapshot();
    try {
      const replay=options.replayRoute;
      if(options.lidarConfig){
        if(!replay||!options.initial)throw Error('Configured navigation requires a replay with a known initial pose.');
        this.lidar=new VirtualLidar(options.lidarConfig);
        this.lidarReady=false;
        this.estimate={x:options.initial.x,y:options.initial.y,yaw:options.initial.yaw};
      }else{
        this.estimate=this.mapping.integrate(scanAt(initial,options.rangeError,undefined,this.occlusion),initial.time)!.estimate;
      }
      if (replay) {
        this.waypoints = corners(replay.points);
        if(replay.bodyPlanned&&!options.bodyOutline)throw Error('A body-planned route needs the body outline.');
        if(this.lidarReady){this.assertRouteClearance(replay);this.assertBodyClearance(replay.points[0],this.waypoints);}
        if (!this.waypoints.length || this.waypoints.length > 3) throw Error('Choose a route with up to three turning or goal waypoints.');
      } else {
        this.waypoints = corners(this.mapping.map.plan([this.estimate.x, this.estimate.y], GOAL, CLEARANCE));
        if (this.waypoints.length < 2) throw Error('The lab scene did not yield a corner route');
      }
    } catch (error) {
      throw new NavigationPlanError(error instanceof Error ? error.message : String(error));
    }
    if(options.missionGoals&&options.replayRoute)this.legs.push({goal:options.replayRoute.points.at(-1)!,startedAtSeconds:0,waypoints:this.waypoints,
      footprintRadiusMetres:options.replayRoute.footprintRadiusMetres,passedAtSeconds:null,trueGoalErrorMetres:null});
    this.current = this.makeSnapshot(initial, 'settling');
  }

  snapshot() { return this.current; }

  async step(): Promise<NavigationSnapshot> {
    if (this.current.navigation.done) return this.current;
    let state = this.gait.snapshot();
    const route=this.options.replayRoute;
    const push=this.options.push;
    if(push&&!this.recovery&&state.time>=push.atSeconds-1e-9){
      state=this.sim.pushRoot(push.speed*Math.cos(push.headingRad),push.speed*Math.sin(push.headingRad));
      this.gait.sync(state);
      this.recovery={pushedAtSeconds:state.time,triggeredAtSeconds:null,resumedAtSeconds:null,trackingLostAtSeconds:null,sceneContactSubstepsAfterResume:0,fellAfterResume:false};
    }
    const obstacle=this.options.obstacle;
    if(obstacle&&!this.obstacleTrial&&state.time>=obstacle.appearAtSeconds-1e-9){
      this.insertionClearanceMetres=this.obstacleClearance(state,obstacle.position);
      if(this.insertionClearanceMetres<.09){
        return this.finish(state,'insertion-rejected','The test block would appear too close to Microduck.');
      }
      // Roadmap C4: with the body outline, the block must also clear the outline at the true pose by the margin.
      if(this.options.bodyOutline){
        const [w,qx,qy,qz]=state.root.quaternion,yaw=Math.atan2(2*(w*qz+qx*qy),1-2*(qy*qy+qz*qz));
        this.insertionBodyClearanceMetres=bodyBoxClearance(this.options.bodyOutline,{x:state.root.position[0],y:state.root.position[1],yaw},
          obstacle.position,[replayObstacleSize[0],replayObstacleSize[1]]);
        if(this.insertionBodyClearanceMetres<BODY_CLEARANCE_MARGIN)
          return this.finish(state,'insertion-rejected','The test block would appear touching or too close to Microduck\'s body.');
      }
      state=this.sim.placeReplayObstacle(...obstacle.position);
      this.obstacleTrial={appearedAtSeconds:state.time,robotContactFrames:0,minimumRootClearanceMetres:this.insertionClearanceMetres};
    }
    if(this.obstacleTrial&&state.testObstacle){
      const [x,y]=state.testObstacle.position;
      this.obstacleTrial.minimumRootClearanceMetres=Math.min(this.obstacleTrial.minimumRootClearanceMetres,
        this.obstacleClearance(state,[x,y]));
      if(state.testObstacle.robotContacts)this.obstacleTrial.robotContactFrames++;
      if(state.testObstacle.robotContacts||this.sim.obstacleSubstepEvidence().contactSubsteps){
        return this.finish(state,'stop-failed','Microduck contacted the test block.');
      }
    }
    if(!this.obstruction||this.options.resumeAfterObstacle){
      try {
        const observations=this.lidar
          ? this.lidar.advance(state.time,()=>scanAt(state,undefined,this.lidar!.config,this.occlusion))
          : this.scanTick++%SCAN_TICKS===0
            ? [{...scanAt(state,this.options.rangeError,undefined,this.occlusion),captureTimeSeconds:state.time,deliveryTimeSeconds:state.time}]
            : [];
        for(const observation of observations){
          if(this.recovery?.trackingLostAtSeconds!=null&&this.recovery.resumedAtSeconds===null){this.lostScan=observation;continue;}
          let scan;
          try {scan=this.mapping.integrate(observation,observation.captureTimeSeconds)!;}
          catch(error){
            // During push recovery a lost track is recovered by relocalization once calm (roadmap B2, C2).
            if(this.recovering&&this.recovery&&this.options.push&&this.keyframes.length){this.recovery.trackingLostAtSeconds=state.time;this.lostScan=observation;continue;}
            throw error;
          }
          this.storeKeyframe(observation,scan.estimate);
          this.estimate=scan.estimate;
          this.localizationError=scan.positionError;
          if(this.lidar){
            this.lidarScansUsed++;
            this.lidarTiming={lastCaptureSeconds:observation.captureTimeSeconds,lastDeliverySeconds:observation.deliveryTimeSeconds};
            if(!this.lidarReady&&route){
              try {this.assertRouteClearance(route);this.assertBodyClearance(route.points[0],this.waypoints);}
              catch(error){return this.finish(state,'plan-refused',error instanceof Error?error.message:String(error));}
              this.lidarReady=true;
            }
          }
          if(route&&!this.obstruction){
            const hit=route.bodyPlanned?bodyRouteHit(observation.ranges,this.estimate,this.waypoints.slice(this.visited),this.options.bodyOutline!):
              blockingRouteHit(observation.ranges,this.estimate,this.waypoints.slice(this.visited),route.footprintRadiusMetres);
            if(hit){
              this.obstruction={detectedAtSeconds:state.time,hit};
              this.scansAtDetection=this.mapping.history.length;
              this.brakeHoldTicks=0;
            }
          }
        }
      } catch (error) {
        return this.finish(state, 'tracking-lost', String(error));
      }
    }

    const {tilt} = readOrientation(state);
    const trueTilt=this.options.imu?readOrientation({...state,imu:this.sim.trueImu()}).tilt:tilt;
    if(this.recovery&&this.recovery.resumedAtSeconds!==null)this.recovery.sceneContactSubstepsAfterResume=this.sim.sceneContactEvidence().sceneContactSubsteps-this.contactsAtResume;
    if (trueTilt > .78 || state.root.position[2] < .06){
      if(this.recovery&&this.recovery.resumedAtSeconds!==null)this.recovery.fellAfterResume=true;
      return this.finish(state, 'fallen');
    }
    if(this.recovery&&route){
      const R=ROUTE_RECOVERY,r=this.recovery;
      if(r.triggeredAtSeconds===null&&r.resumedAtSeconds===null&&state.time-r.pushedAtSeconds<=R.triggerWindowSeconds+1e-9){
        const [wx,wy]=state.imu.angularVelocity;
        if(Math.hypot(wx,wy)>R.gyroRadPerSecond||tilt>R.tiltRad){r.triggeredAtSeconds=state.time;this.recovering=true;this.calmTicks=0;}
      }
      if(this.recovering){
        const calm=state.support.every(Boolean)&&tilt<R.calmTiltRad&&Math.hypot(...state.imu.angularVelocity)<R.calmGyroRadPerSecond&&
          Math.hypot(...state.root.linearVelocity)<R.calmSpeedMetresPerSecond;
        this.calmTicks=calm?this.calmTicks+1:0;
        if(this.calmTicks*COUPLED_STEP>=R.calmSeconds-1e-9){
          if(r.trackingLostAtSeconds!==null&&!this.relocalize(state))return this.finish(await this.gait.step(0,0),'recovering');
          if(r.relocalization?.status==='tracking-lost')return this.finish(state,'tracking-lost','Relocalization after the push failed: '+r.relocalization.reason);
          return this.resumeAfterPush(state,route);
        }
        if(state.time-r.triggeredAtSeconds!>=R.maxRecoverySeconds-1e-9)return this.finish(state,'recovery-failed','Microduck did not become calm after the push.');
        return this.finish(await this.gait.step(0,0),'recovering');
      }
    }
    if(this.obstruction){
      const stable=state.support.every(Boolean)&&tilt<.15&&Math.hypot(...state.root.linearVelocity)<.04;
      this.brakeHoldTicks=stable?this.brakeHoldTicks+1:0;
      if(this.brakeHoldTicks*COUPLED_STEP>=BRAKE_HOLD_SECONDS){
        if(this.options.resumeAfterObstacle&&route&&!this.detour){
          return this.resume(state,route,this.obstruction);
        }
        return this.finish(state,'blocked',this.detour?'The detour is obstructed.':undefined);
      }
      if(state.time-this.obstruction.detectedAtSeconds>=BRAKE_TIMEOUT-1e-9){
        return this.finish(state,'stop-failed','Microduck did not settle within two seconds.');
      }
      return this.finish(await this.gait.step(0,0),'braking');
    }
    if (state.time-this.legStartedAt >= TRIAL_TIMEOUT - 1e-9) return this.finish(state, 'timed-out');

    let forward = 0, yaw = 0;
    let phase: RoutePhase = 'settling';
    const waypoint = this.waypoints[this.visited];
    if (waypoint && this.lidarReady && state.time > this.stopUntil) {
      const dx = waypoint[0] - this.estimate.x, dy = waypoint[1] - this.estimate.y;
      if (Math.hypot(dx, dy) < (this.visited === this.waypoints.length - 1 ? FINAL_APPROACH_RADIUS : WAYPOINT_TOLERANCE)) {
        this.visited++;
        this.stopUntil = state.time + STOP_DWELL;
        this.turning = false;
      } else {
        const command = followWaypoint(this.estimate, waypoint, this.turning);
        this.turning = command.turning;
        yaw = command.yaw;
        forward = command.forward;
        phase = this.turning ? 'turning' : 'walking';
      }
    }
    if (this.visited === this.waypoints.length && state.time > this.stopUntil) {
      phase = 'holding';
      const stable = this.goalError() <= WAYPOINT_TOLERANCE && state.support.every(Boolean) &&
        tilt < .15 && Math.hypot(...state.root.linearVelocity) < .04;
      this.holdTicks = stable ? this.holdTicks + 1 : 0;
      if (this.holdTicks * COUPLED_STEP >= HOLD_SECONDS) {
        const missed = this.options.replayRoute && this.trueGoalError(state) > WAYPOINT_TOLERANCE;
        if(!missed&&route&&this.options.missionGoals&&this.legs.length<=this.options.missionGoals.length)return this.nextLeg(state,route);
        const leg=this.legs.at(-1);if(leg){leg.passedAtSeconds=missed?null:state.time;leg.trueGoalErrorMetres=this.trueGoalError(state);}
        return this.finish(state, missed ? 'goal-miss' : 'passed');
      }
    }
    return this.finish(await this.gait.step(forward, yaw), phase);
  }

  /** The circle check for circle-planned routes; a body-planned route (roadmap C4) relies on the body check alone. */
  private assertRouteClearance(route:ReplayRoute){
    if(!route.bodyPlanned)this.mapping.map.assertRouteClearance(route.points,route.footprintRadiusMetres);
  }

  private assertBodyClearance(start:Point2,waypoints:Point2[]){
    const outline=this.options.bodyOutline;
    if(!outline)return;
    const result=bodyRouteClearance(this.mapping.map,[start,...waypoints],outline,this.estimate.yaw);
    if(!result.clear)throw Error(`Route lacks swept-body clearance at a ${result.where} near map cell ${result.blockedCell!.join(', ')}.`);
  }

  private contactsAtResume=0;

  /** Closes the current mission leg and plans the next one from the estimate on the observed map. */
  private nextLeg(state:CoupledSnapshot,route:ReplayRoute){
    const leg=this.legs.at(-1)!;
    leg.passedAtSeconds=state.time;leg.trueGoalErrorMetres=this.trueGoalError(state);
    const index=this.legs.length,goal=this.options.missionGoals![index-1];
    const start:Point2=[this.estimate.x,this.estimate.y];
    let waypoints:Point2[]=[],radius=0,lastError:unknown;
    for(const r of [Math.min(.5,route.footprintRadiusMetres+.025),route.footprintRadiusMetres]){
      try {
        waypoints=smoothObservedDetour(this.mapping.map,start,planObservedDetour(this.mapping.map,start,goal,r),r);
        if(!waypoints.length||waypoints.length>6)throw Error('The leg requires more than six waypoints or has no motion.');
        this.assertBodyClearance(start,waypoints);
        radius=r;lastError=undefined;break;
      } catch(error){lastError=error;}
    }
    if(lastError){
      const reason=lastError instanceof Error?lastError.message:String(lastError);
      this.blockedLeg={index,goal,reason};
      return this.finish(state,'leg-blocked',`Leg ${index+1} to (${goal.map(v=>v.toFixed(3)).join(', ')}) is blocked: ${reason}`);
    }
    this.legs.push({goal,startedAtSeconds:state.time,waypoints,footprintRadiusMetres:radius,passedAtSeconds:null,trueGoalErrorMetres:null});
    this.waypoints=waypoints;this.visited=0;this.holdTicks=0;this.turning=false;this.stopUntil=state.time;this.legStartedAt=state.time;
    return this.finish(state,'leg-passed');
  }

  private storeKeyframe(scan:ReturnType<typeof scanAt>,pose:Pose2){
    if(!this.options.push)return;
    const last=this.keyframes.at(-1);
    if(!last||Math.hypot(pose.x-last.pose.x,pose.y-last.pose.y)>=.1||Math.abs(wrap(pose.yaw-last.pose.yaw))>=15*Math.PI/180)this.keyframes.push({pose:{...pose},scan});
  }

  /** Tries the latest scan against the keyframes stored before the loss; true once resolved either way. */
  private relocalize(state:CoupledSnapshot){
    const r=this.recovery!;
    if(!this.lostScan)return false;
    const scan=this.lostScan;this.lostScan=undefined;
    this.relocalizationAttempts++;
    const result=new StoredMapLocalizer(this.keyframes).locate(scan);
    if(result.status==='relocalized'){
      const record=this.mapping.reanchor(scan,result.pose,state.time);
      this.estimate=record.estimate;this.localizationError=record.positionError;
      r.trackingLostAtSeconds=r.trackingLostAtSeconds;
      r.relocalization={status:'relocalized',attempts:this.relocalizationAttempts,positionErrorMetres:record.positionError};
      return true;
    }
    if(this.relocalizationAttempts>=RELOCALIZATION.attemptScans){
      r.relocalization={status:'tracking-lost',attempts:this.relocalizationAttempts,reason:result.reason};
      return true;
    }
    return false;
  }

  /** After a push: replan from the current estimate to the route goal on the observed map, with the detour checks. */
  private resumeAfterPush(state:CoupledSnapshot,route:ReplayRoute){
    const r=this.recovery!;
    this.recovering=false;
    try {
      const start:Point2=[this.estimate.x,this.estimate.y];
      // Prefer the detour margin; a push can leave the robot nearer an obstacle, so fall back to the
      // route's own declared footprint before refusing.
      let waypoints:Point2[]=[],lastError:unknown;
      for(const radius of [Math.min(.5,route.footprintRadiusMetres+.025),route.footprintRadiusMetres]){
        try {
          const points=planObservedDetour(this.mapping.map,start,route.points.at(-1)!,radius);
          waypoints=smoothObservedDetour(this.mapping.map,start,points,radius);
          r.resumeFootprintRadiusMetres=radius;lastError=undefined;break;
        } catch(error){lastError=error;}
      }
      if(lastError)throw lastError;
      if(!waypoints.length||waypoints.length>6)throw Error('Resumed route requires more than six waypoints or has no motion.');
      this.assertBodyClearance(start,waypoints);
      r.resumedAtSeconds=state.time;r.resumeEstimate={...this.estimate};r.waypoints=waypoints;
      this.contactsAtResume=this.sim.sceneContactEvidence().sceneContactSubsteps;
      this.waypoints=waypoints;this.visited=0;this.holdTicks=0;this.turning=false;this.stopUntil=state.time;
      return this.finish(state,'resuming');
    } catch(error) {
      return this.finish(state,'replan-refused',error instanceof Error?error.message:String(error));
    }
  }

  private resume(state:CoupledSnapshot,route:ReplayRoute,obstruction:Obstruction){
    const newScansDuringBrake=this.mapping.history.length-this.scansAtDetection;
    try {
      if(!newScansDuringBrake)throw Error('No fresh LiDAR scans while braking.');
      const startEstimate={...this.estimate};
      // Leave margin for grid snapping and the gait's lateral displacement while turning.
      const radius=Math.min(.5,route.footprintRadiusMetres+.025);
      const start:Point2=[startEstimate.x,startEstimate.y];
      const points=planObservedDetour(this.mapping.map,start,route.points.at(-1)!,radius);
      const waypoints=smoothObservedDetour(this.mapping.map,start,points,radius);
      if(!waypoints.length||waypoints.length>6)throw Error('Detour requires more than six waypoints or has no motion.');
      this.assertBodyClearance(start,waypoints);
      this.detour={stoppedAtSeconds:state.time,detectedAtSeconds:obstruction.detectedAtSeconds,newScansDuringBrake,
        startEstimate,points,waypoints,footprintRadiusMetres:radius};
      this.waypoints=waypoints;
      this.visited=0;
      this.holdTicks=0;
      this.turning=false;
      this.stopUntil=state.time;
      this.obstruction=undefined;
      return this.finish(state,'resuming');
    } catch(error) {
      return this.finish(state,'replan-refused',error instanceof Error?error.message:String(error));
    }
  }

  private obstacleClearance(state:CoupledSnapshot,[x,y]:Point2){
    return Math.hypot(Math.max(0,Math.abs(state.root.position[0]-x)-replayObstacleSize[0]/2),
      Math.max(0,Math.abs(state.root.position[1]-y)-replayObstacleSize[1]/2));
  }

  private goalError() {
    const [x, y] = this.waypoints.at(-1)!;
    return Math.hypot(x - this.estimate.x, y - this.estimate.y);
  }

  private trueGoalError(state: CoupledSnapshot) {
    const [x,y] = this.waypoints.at(-1)!;
    return Math.hypot(x-state.root.position[0],y-state.root.position[1]);
  }

  private makeSnapshot(state: CoupledSnapshot, phase: RoutePhase, detail?: string): NavigationSnapshot {
    const done = phase === 'passed' || phase === 'fallen' || phase === 'tracking-lost' || phase === 'timed-out' || phase === 'goal-miss' || phase === 'blocked' || phase === 'stop-failed' || phase === 'insertion-rejected' || phase === 'replan-refused' || phase === 'plan-refused' || phase === 'recovery-failed' || phase === 'leg-blocked';
    return {...state, navigation: {
      phase, done, waypoints: this.waypoints, visited: this.visited, estimate: this.estimate,
      ...(this.options.replayRoute ? {replay:{route:this.options.replayRoute,trueGoalErrorMetres:this.trueGoalError(state),
        obstruction:this.obstruction,obstacleTrial:this.obstacleTrial&&{...this.obstacleTrial},
        brakingHoldSeconds:this.brakeHoldTicks*COUPLED_STEP,insertionClearanceMetres:this.insertionClearanceMetres,
        ...(this.insertionBodyClearanceMetres===undefined?{}:{insertionBodyClearanceMetres:this.insertionBodyClearanceMetres}),
        contactSubsteps:this.sim.obstacleSubstepEvidence().contactSubsteps,detour:this.detour,
        ...(this.options.auditSceneContacts?{sceneContactSubsteps:this.sim.sceneContactEvidence().sceneContactSubsteps}:{}),
        liveScansDuringBrake:this.obstruction?this.mapping.history.length-this.scansAtDetection:undefined,
        lidar:this.lidar?{config:this.lidar.config,scansUsed:this.lidarScansUsed,
          lastCaptureSeconds:this.lidarTiming?.lastCaptureSeconds??null,lastDeliverySeconds:this.lidarTiming?.lastDeliverySeconds??null}:undefined,
        ...(this.recovery?{recovery:{...this.recovery}}:{}),
        ...(this.options.missionGoals?{mission:{goals:[this.legs[0]?.goal??this.waypoints.at(-1)!,...this.options.missionGoals],legs:this.legs.map(l=>({...l})),blockedLeg:this.blockedLeg}}:{})}} : {}),
      goalError: this.goalError(), localizationError: this.localizationError, holdTime: this.holdTicks * COUPLED_STEP, detail,
    }};
  }

  private finish(state: CoupledSnapshot, phase: RoutePhase, detail?: string) {
    this.current = this.makeSnapshot(state, phase, detail);
    return this.current;
  }
}
