import {BoxGeometry,Mesh,MeshBasicMaterial,type Object3D} from 'three';
import {RobotEpisode} from './episode';
import type {MujocoArticulatedRobot,MujocoRobotState} from './episode-robots';
import {GO1_LAB_BOXES,GO1_LAB_PREFIX,Go1JoystickController,type Go1Inference} from './go1';
import {go1Measures} from './go1-push';
import {planReplayRoute,replayLidarTrace,type LidarReplayReport} from './lidar-replay';
import {MappingSession} from './localization';
import {OccupancyMap,type Point2} from './mapping';
import {corners,followWaypoint} from './navigation';
import {sampleSensor} from './sensors';
import {VirtualLidar,defaultVirtualLidar} from './virtual-lidar';

/**
 * Roadmap E6: Go1 follows planned routes on a replay map of the Go1-scale lab. Criteria: docs/plans/robot-lab-roadmap.md,
 * "E6 thresholds".
 */
export const GO1_ROUTE={
  lidar:{heightMetres:.3,rays:256 as const,rangeMetres:6},
  mapWalk:{scanEverySeconds:.2,restSeconds:1,walkSeconds:2,settleSeconds:1,forward:.3},
  footprintRadiusMetres:.35,
  follower:{walk:.4,yawGain:1,turnRate:.8,waypointToleranceMetres:.114,finalApproachMetres:.075},
  hold:{seconds:1,maxTiltDeg:5,maxSpeed:.05},
  goalToleranceMetres:.114,timeoutSeconds:30,
  fixtures:[{id:'around-block-a',goal:[1.9,-1] as Point2},{id:'north-west',goal:[-1.5,1.2] as Point2},{id:'south-west',goal:[-.5,-1.6] as Point2}],
} as const;

/** The scaled lab boxes as ray-cast targets for the virtual LiDAR. */
export function go1LabMeshes():Object3D[]{
  return GO1_LAB_BOXES.map(box=>{const m=new Mesh(new BoxGeometry(...box.size),new MeshBasicMaterial());m.position.set(...box.center);m.updateMatrixWorld(true);return m;});
}
/** A level LiDAR at the declared height, following the trunk's position and yaw. */
function go1Scan(state:MujocoRobotState,scene:Object3D[]){
  const [w,x,y,z]=state.root.quaternion,yaw=Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)),c=Math.cos(yaw),s=Math.sin(yaw),L=GO1_ROUTE.lidar;
  return sampleSensor({position:[state.root.position[0],state.root.position[1],L.heightMetres],rotation:[c,-s,0,s,c,0,0,0,1]},'lidar',scene,L.rangeMetres,L.rays);
}

/** The map walk: scans every 0.2 s while Go1 stands, walks forward and stands again; mapped by replayLidarTrace. */
export async function recordGo1Map(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference,scene:Object3D[]){
  const W=GO1_ROUTE.mapWalk,total=W.restSeconds+W.walkSeconds+W.settleSeconds;
  const episode=new RobotEpisode(robot,new Go1JoystickController(home,infer,t=>t>=W.restSeconds-1e-9&&t<W.restSeconds+W.walkSeconds-1e-9?[W.forward,0,0]:[0,0,0]),
    {seed:0,maxSteps:Math.round(total/.02)});
  episode.reset();
  // A noiseless configured LiDAR: replay traces need a configuration for 256 rays.
  const L=GO1_ROUTE.lidar,lidar=new VirtualLidar<ReturnType<typeof go1Scan>>({...defaultVirtualLidar,heightMetres:L.heightMetres,rateHz:1/W.scanEverySeconds,
    rays:L.rays,rangeMetres:L.rangeMetres});
  const sensors=[],samples=[];let state=robot.snapshot();
  while(true){
    samples.push({time:state.time});
    for(const shot of lidar.advance(state.time,()=>go1Scan(state,scene)))sensors.push({...shot,simulationTime:shot.captureTimeSeconds,placement:'level-root',
      mount:{name:'go1_level_lidar',offset:[0,0,0],rpyDegrees:[0,0,0]}});
    if(episode.done)break;
    await episode.step();state=robot.snapshot();
  }
  const trace={format:'microduck-coupled-trace',version:1,source:'simulation',recording:{note:'Go1 map walk in the Go1-scale lab (roadmap E6)'},sensors,samples};
  return {trace,replay:replayLidarTrace(trace)};
}

export interface Go1RouteOutcome {
  id:string;goal:Point2;route:{points:Point2[];distanceMetres:number};waypoints:Point2[];
  phase:'passed'|'goal-miss'|'fallen'|'scene-contact'|'tracking-lost'|'timed-out';detail:string|null;
  endSeconds:number;trueGoalErrorMetres:number;finalRoot:number[];sceneContactSteps:number;minBodyClearanceMetres:number;
  maxLocalizationErrorMetres:number;peakTiltDeg:number;
}

/** One fixture route from a fresh reset at the map's first pose. */
export async function runGo1Route(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference,scene:Object3D[],
  replay:LidarReplayReport,fixture:{id:string;goal:Point2},record?:(state:MujocoRobotState,command:[number,number,number])=>void):Promise<Go1RouteOutcome>{
  const R=GO1_ROUTE,F=R.follower,route=planReplayRoute(replay,'first',fixture.goal,R.footprintRadiusMetres);
  const waypoints=corners(route.points);
  let command:[number,number,number]=[0,0,0];
  const episode=new RobotEpisode(robot,new Go1JoystickController(home,infer,()=>command),{seed:0,maxSteps:Math.round(R.timeoutSeconds/.02)});
  episode.reset();
  const mapping=new MappingSession(new OccupancyMap());mapping.reset('estimated');
  const {tiltDeg,height}=go1Measures(robot.terrain);
  let state=robot.snapshot(),visited=0,turning=false,holdTicks=0,sceneContactSteps=0,minBodyClearance=Infinity,maxLocalization=0,peakTilt=0;
  const goal=route.points.at(-1)!,trueError=(s:MujocoRobotState)=>Math.hypot(s.root.position[0]-goal[0],s.root.position[1]-goal[1]);
  const finish=(phase:Go1RouteOutcome['phase'],detail:string|null=null):Go1RouteOutcome=>({id:fixture.id,goal:fixture.goal,
    route:{points:route.points,distanceMetres:route.distanceMetres},waypoints,phase,detail,endSeconds:state.time,trueGoalErrorMetres:trueError(state),
    finalRoot:[...state.root.position],sceneContactSteps,minBodyClearanceMetres:minBodyClearance,maxLocalizationErrorMetres:maxLocalization,peakTiltDeg:peakTilt});
  while(true){
    let estimate;
    try {
      const r=mapping.integrate(go1Scan(state,scene),state.time)!;
      estimate=r.estimate;maxLocalization=Math.max(maxLocalization,r.positionError);
    } catch(error){return finish('tracking-lost',error instanceof Error?error.message:String(error));}
    const clearance=robot.clearanceTo(GO1_LAB_PREFIX);
    minBodyClearance=Math.min(minBodyClearance,clearance);if(clearance<=0)sceneContactSteps++;
    const tilt=tiltDeg(state);peakTilt=Math.max(peakTilt,tilt);
    if(tilt>=45||height(state)<.15)return finish('fallen');
    command=[0,0,0];
    const waypoint=waypoints[visited];
    if(waypoint){
      const last=visited===waypoints.length-1;
      if(Math.hypot(waypoint[0]-estimate.x,waypoint[1]-estimate.y)<(last?F.finalApproachMetres:F.waypointToleranceMetres)){visited++;turning=false;}
      else {
        const next=followWaypoint(estimate,waypoint,turning);turning=next.turning;
        const error=Math.atan2(Math.sin(Math.atan2(waypoint[1]-estimate.y,waypoint[0]-estimate.x)-estimate.yaw),Math.cos(Math.atan2(waypoint[1]-estimate.y,waypoint[0]-estimate.x)-estimate.yaw));
        command=turning?[0,0,F.turnRate*Math.sign(error)]:[F.walk,0,F.yawGain*error];
      }
    }
    if(visited===waypoints.length){
      const quiet=tilt<R.hold.maxTiltDeg&&Math.hypot(state.root.linearVelocity[0],state.root.linearVelocity[1])<R.hold.maxSpeed;
      holdTicks=quiet?holdTicks+1:0;
      if(holdTicks*.02>=R.hold.seconds-1e-9){
        if(sceneContactSteps)return finish('scene-contact',`${sceneContactSteps} steps with a body shape touching a lab box`);
        return finish(trueError(state)<=R.goalToleranceMetres?'passed':'goal-miss');
      }
    }
    record?.(state,command);
    if(episode.done)return finish('timed-out');
    await episode.step();state=robot.snapshot();
  }
}

/** The map, then every fixture route (roadmap E6). */
export async function go1RouteRecord(robot:MujocoArticulatedRobot,home:readonly number[],infer:Go1Inference){
  const scene=go1LabMeshes(),{replay}=await recordGo1Map(robot,home,infer,scene);
  const routes=[];
  for(const fixture of GO1_ROUTE.fixtures)routes.push(await runGo1Route(robot,home,infer,scene,replay,fixture));
  const last=replay.map.history.at(-1)!;
  return {format:'go1-route-record',version:1,contract:GO1_ROUTE,
    map:{scans:replay.map.scans,trackingStatus:replay.map.trackingStatus,finalPositionErrorMetres:last.positionError,loss:replay.loss},routes};
}
