import {blockingRouteHit} from '../src/robotics/replay-obstacle';
import {stressLidarReplay} from '../src/robotics/lidar-replay-stress';
import {planReplayRoute, prepareReplayNavigation, replayLidarTrace} from '../src/robotics/lidar-replay';
import {it,expect} from 'vitest';
import {LidarOdometry,type Pose2} from '../src/robotics/odometry';
// Analytic intersections with an asymmetric room and internal wall segment.
function scan(p:Pose2){
 const segments=[[-1,-1,1.4,-1],[1.4,-1,1.4,1.2],[1.4,1.2,-1,1.2],[-1,1.2,-1,-1],[.5,.2,.5,.7]];
 const ranges=Array.from({length:128},(_,i)=>{const a=p.yaw+2*Math.PI*i/128,dx=Math.cos(a),dy=Math.sin(a);let best=3;
 for(const [x,y,u,v] of segments){const ex=u-x,ey=v-y,det=dx*ey-dy*ex;if(Math.abs(det)<1e-9)continue;const t=((x-p.x)*ey-(y-p.y)*ex)/det,s=((x-p.x)*dy-(y-p.y)*dx)/det;if(t>0&&s>=0&&s<=1)best=Math.min(best,t);}
 return best<3?best:null;});return {ranges,maxRange:3};
}
it('tracks small translations and yaw from ranges alone',()=>{
 const tracker=new LidarOdometry();tracker.initialize(scan({x:0,y:0,yaw:0}),{x:0,y:0,yaw:0});
 let result;for(let i=1;i<=10;i++)result=tracker.update(scan({x:i*.005,y:i*.002,yaw:i*.002}));
 expect(Math.hypot(result!.pose.x-.05,result!.pose.y-.02)).toBeLessThan(.025);expect(Math.abs(result!.pose.yaw-.02)).toBeLessThan(.025);expect(result!.rmse).toBeLessThan(.04);
});
it('rejects missing or invalid geometry without poisoning the reference',()=>{
 const t=new LidarOdometry(),initial=scan({x:0,y:0,yaw:0});t.initialize(initial,{x:0,y:0,yaw:0});
 expect(()=>t.update({ranges:Array(128).fill(null),maxRange:3})).toThrow();expect(()=>t.update({ranges:Array(128).fill(NaN),maxRange:3})).toThrow();
 const result=t.update(initial);expect(result.pose.x).toBeCloseTo(0,8);expect(result.rmse).toBeLessThan(1e-8);
 t.reset();expect(()=>t.update(initial)).toThrow(/Initialize/);
});
it('anchors once and keeps identical scans stationary in an arbitrary map frame',()=>{
 const s=scan({x:0,y:0,yaw:0}),t=new LidarOdometry(),anchor={x:.7,y:-.2,yaw:.4};t.initialize(s,anchor);
 expect(t.update(s).pose.x).toBeCloseTo(anchor.x,8);expect(t.update(s).pose.yaw).toBeCloseTo(anchor.yaw,8);
});
import {MappingSession} from '../src/robotics/localization';
import {OccupancyMap} from '../src/robotics/mapping';
function planar(p:Pose2){const c=Math.cos(p.yaw),s=Math.sin(p.yaw);return {...scan(p),kind:'lidar',frame:{position:[p.x,p.y,.22] as [number,number,number],rotation:[c,-s,0,s,c,0,0,0,1]}};}
it('uses truth only for the first anchor and diagnostics, not subsequent estimates',()=>{
 const a=new MappingSession(new OccupancyMap()),b=new MappingSession(new OccupancyMap());a.reset('estimated');b.reset('estimated');
 const first=planar({x:0,y:0,yaw:0});a.integrate(first);b.integrate(first);
 const next=planar({x:.01,y:.005,yaw:.004}),fake={...next,frame:{...next.frame,position:[.8,-.7,.22] as [number,number,number]}};
 const x=a.integrate(next)!,y=b.integrate(fake)!;expect(y.estimate).toEqual(x.estimate);expect(y.positionError).toBeGreaterThan(.9);expect(b.map.evidence).toEqual(a.map.evidence);
});
it('stops fusion on tracking failure until explicitly reset',()=>{
 const session=new MappingSession(new OccupancyMap());session.reset('estimated');const s=planar({x:0,y:0,yaw:0});session.integrate(s);const before=Array.from(session.map.evidence);
 expect(()=>session.integrate({...s,ranges:Array(128).fill(null)})).toThrow();expect(session.map.scans).toBe(1);expect(Array.from(session.map.evidence)).toEqual(before);
 expect(()=>session.integrate(s)).toThrow(/stopped/);expect(session.export().trackingStatus).toBe('lost');session.reset('estimated');session.integrate(s);expect(session.map.scans).toBe(1);
});


it('replays only usable LiDAR scans, anchors once and stops after tracking loss', () => {
  const observation = (x: number, time: number) => ({...planar({x,y:0,yaw:0}),simulationTime:time,
    rangeConvention:'radial-metres',width:128,height:1,mount:{name:'test',offset:[0,0,0],rpyDegrees:[0,0,0]}});
  const tilted = observation(.005,.1);
  tilted.frame.rotation[6] = .1;
  const trace = {format:'microduck-coupled-trace',version:1,source:'simulation',
    samples:[0,.1,.2,.3,.4,.5].map(time=>({time})),
    sensors:[observation(0,0),tilted,observation(.01,.2),observation(.015,.3),observation(.02,.4),observation(.025,.5)]};
  trace.sensors[3].frame.position[2] += .02;
  trace.sensors[4].ranges.fill(null);
  const report = replayLidarTrace(trace);
  expect(replayLidarTrace(trace)).toEqual(report);
  expect(report.map.scans).toBe(2);
  expect(report.skipped.map(scan=>scan.reason)).toEqual([expect.stringMatching(/tilted/),expect.stringMatching(/height/),expect.stringMatching(/stopped/)]);
  expect(report.loss?.time).toBe(.4);
  expect(report.map.trackingStatus).toBe('lost');
  expect(()=>planReplayRoute(report,'first',[.2,0],.1)).toThrow(/tracking intact/);
  const changed = structuredClone(trace);
  changed.sensors[2].frame.position[0] += .2;
  const changedReport = replayLidarTrace(changed);
  expect(changedReport.map.evidence).toEqual(report.map.evidence);
  expect(changedReport.map.history[1].estimate).toEqual(report.map.history[1].estimate);
  expect(changedReport.map.history[1].positionError).toBeGreaterThan(.15);
});


it('isolates seeded hit loss and range noise while preserving the input trace and initial anchor', () => {
  const trace = {format:'microduck-coupled-trace',version:1,source:'simulation',
    samples:Array.from({length:8},(_,i)=>({time:i/5})),
    sensors:Array.from({length:8},(_,i)=>({...planar({x:i*.005,y:i*.002,yaw:i*.002}),
      simulationTime:i/5,rangeConvention:'radial-metres',width:128,height:1,
      mount:{name:'test',offset:[0,0,0],rpyDegrees:[0,0,0]}}))};
  const original = structuredClone(trace);
  const replay = replayLidarTrace(trace);
  const report = stressLidarReplay(trace,42);
  expect(stressLidarReplay(trace,42)).toEqual(report);
  expect(trace).toEqual(original);
  expect(report.trials[0].scansMapped).toBe(replay.map.scans);
  expect(report.trials[0].lastPositionErrorMetres).toBe(replay.map.history.at(-1)?.positionError);
  expect(report.trials[1].returnsRemoved).toBe(0);
  expect(report.trials[2].returnsRemoved).toBeGreaterThan(0);
  expect(report.trials[2].scansMapped).toBe(replay.map.scans);
  expect(report.trials[2].missingRaysIgnored).toBe(report.trials[2].returnsRemoved);
  expect(report.trials[2].freeWhereBaselineOccupied).not.toBeNull();
  expect(report.trials[4].trackingLoss?.time).toBe(.2);
  expect(report.trials[4].scansMapped).toBe(1);
  expect(report.trials[4].freeWhereBaselineOccupied).toBeNull();
  expect(report.trials[4].missingRaysIgnored).toBe(0);
  expect(report.trials[4].lastTrackedTimeSeconds).toBe(0);
  expect(stressLidarReplay(trace,43).trials).not.toEqual(report.trials);
  expect(()=>stressLidarReplay(trace,2**32)).toThrow(/seed/);
});


it('replays imported missing ray indices and rejects a mask that overlaps a hit',()=>{
 const original=planar({x:0,y:0,yaw:0});
 const mount={name:'test',offset:[0,0,0],rpyDegrees:[0,0,0]};
 const capture={...original,rangeConvention:'radial-metres',width:128,height:1,mount};
 const ranges=[...capture.ranges];ranges[0]=null;
 const trace={format:'microduck-coupled-trace',version:1,source:'simulation',samples:[{time:0},{time:.2}],
  sensors:[{...capture,simulationTime:0,missingRays:[0]},{...capture,simulationTime:.2,ranges,missingRays:[0]}]};
 const replay=replayLidarTrace(trace);
 expect(replay.skipped).toEqual([{index:0,time:0,reason:'Missing rays must be unique indices of null ranges'}]);
 expect(replay.map.scans).toBe(1);
 expect(replay.map.missingRaysIgnored).toBe(1);
});


it('plans with clearance on the replay map from either estimated endpoint',()=>{
 const trace={format:'microduck-coupled-trace',version:1,source:'simulation',
  samples:Array.from({length:3},(_,i)=>({time:i/5})),
  sensors:Array.from({length:3},(_,i)=>({...planar({x:i*.03,y:0,yaw:0}),
   simulationTime:i/5,rangeConvention:'radial-metres',width:128,height:1,
   mount:{name:'test',offset:[0,0,0],rpyDegrees:[0,0,0]}}))};
 const replay=replayLidarTrace(trace);
 const baseline=structuredClone(replay);
 const first=planReplayRoute(replay,'first',[.27,-.23],.1);
 const last=planReplayRoute(replay,'last',[.27,-.23],.1);
 expect(first.startTimeSeconds).toBe(0);
 expect(last.startTimeSeconds).toBe(.4);
 expect(last.requestedStart).toEqual([replay.map.history[2].estimate.x,replay.map.history[2].estimate.y]);
 expect(first.distanceMetres).toBeGreaterThan(last.distanceMetres);
 expect(first.points.at(-1)).toEqual(last.points.at(-1));
 expect(()=>planReplayRoute(replay,'first',[2.5,2.5],.1)).toThrow(/observed clearance/);
 expect(()=>planReplayRoute(replay,'first',[.27,-.23],.05)).toThrow(/footprint radius/);
 expect(replay).toEqual(baseline);
 expect(()=>prepareReplayNavigation(replay,[.27,-.23],.1)).toThrow(/level virtual LiDAR/);
 const level=replayLidarTrace({...trace,sensors:trace.sensors.map(scan=>({...scan,placement:'level-root',
  frame:{...scan.frame,position:[scan.frame.position[0],scan.frame.position[1],.135]}}))});
 const execution=prepareReplayNavigation(level,[.125,-.125],.1);
 expect(execution.initial).toEqual({x:0,y:0,yaw:0,roll:0});
 expect(execution.route).toEqual(planReplayRoute(level,'first',[.125,-.125],.1));
 expect(()=>prepareReplayNavigation(level,[.6,0],.1)).toThrow(/limited to 0.40/);
});


it('detects measured hits along a turned remaining path using estimated yaw',()=>{
 const ranges:Array<number|null>=Array(128).fill(null);
 const pose={x:.2,y:.3,yaw:Math.PI/2};
 const path:[[number,number],[number,number]]=[[.2,.45],[.4,.45]];
 ranges[32]=.15; // A measured hit to the left of the current travel path.
 expect(blockingRouteHit(ranges,pose,path,.05)).toBeUndefined();
 ranges[112]=Math.hypot(.15,.15);
 const hit=blockingRouteHit(ranges,pose,path,.05)!;
 expect(hit[0]).toBeCloseTo(.35);
 expect(hit[1]).toBeCloseTo(.45);
 expect(blockingRouteHit(ranges,pose,path.slice(0,1),.05)).toBeUndefined();
});
