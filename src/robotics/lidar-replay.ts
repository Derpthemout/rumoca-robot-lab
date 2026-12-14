import {atan2 as datan2,cos as dcos,sin as dsin} from './det-math';
import {isLidarResolution,readVirtualLidarConfig,type VirtualLidarConfig} from './virtual-lidar';
import {MappingSession} from './localization';
import {OccupancyMap, type PlanarScan, type Point2} from './mapping';
import {routeMap} from './route';
import type {Vec3} from './model';

function object(value: unknown): Record<string, unknown> | undefined {
  return value && typeof value === 'object' && !Array.isArray(value) ? value as Record<string, unknown> : undefined;
}

function vector(value: unknown, length: number): value is number[] {
  return Array.isArray(value) && value.length === length && value.every(Number.isFinite);
}

function readObservation(value: Record<string, unknown>): {scan: PlanarScan; mountKey: string; placement?: 'level-root'; config?:VirtualLidarConfig} {
  const {kind, maxRange, ranges, width, height, rangeConvention, placement, missingRays} = value;
  const frame = object(value.frame), mount = object(value.mount);
  if (kind !== 'lidar' || !isLidarResolution(width) || height !== 1 || rangeConvention !== 'radial-metres' ||
      !Array.isArray(ranges) || ranges.length !== width || typeof maxRange !== 'number' ||
      !ranges.every(range => range === null || (Number.isFinite(range) && range > 0 && range <= maxRange)) ||
      !vector(frame?.position, 3) || !vector(frame?.rotation, 9) ||
      typeof mount?.name !== 'string' || !vector(mount.offset, 3) || !vector(mount.rpyDegrees, 3) ||
      (missingRays !== undefined && !Array.isArray(missingRays)) ||
      (placement !== undefined && placement !== 'level-root')) throw Error('Invalid LiDAR observation');
  const config=value.lidarConfig===undefined?undefined:readVirtualLidarConfig(value.lidarConfig);
  if(!config&&width!==128)throw Error('A non-default resolution needs a LiDAR configuration');
  if(config&&(placement!=='level-root'||width!==config.rays||maxRange!==config.rangeMetres||
    Math.abs(frame.position[2]-config.heightMetres)>1e-6))throw Error('Scan does not match its LiDAR configuration');
  const r = frame.rotation;
  if (Math.abs(r[6]) > 1e-4 || Math.abs(r[7]) > 1e-4 || Math.abs(r[8] - 1) > 1e-4) {
    throw Error('Scan is tilted');
  }
  const yaw = datan2(r[3], r[0]), c = dcos(yaw), s = dsin(yaw);
  if (r.some((value, i) => Math.abs(value - [c,-s,0,s,c,0,0,0,1][i]) > 1e-4)) {
    throw Error('Invalid horizontal rotation matrix');
  }
  return {
    scan: {kind, maxRange, ranges, missingRays, frame: {position: frame.position as Vec3, rotation:r}},
    placement,config,
    mountKey: JSON.stringify([placement, mount.name, mount.offset, mount.rpyDegrees, maxRange,width,config]),
  };
}

type SkippedScan = {index: number; time: number | null; reason: string};

/** Replays recorded ranges in order, using simulation pose only for the first anchor and diagnostics. */
export function replayLidarTrace(value: unknown,
    perturbScan?: (scan: PlanarScan) => PlanarScan,
    /** Called with each scan as fused (after any perturbation) and its tracking record. */
    observe?: (scan: PlanarScan, record: NonNullable<ReturnType<MappingSession['integrate']>>) => void) {
  const trace = object(value);
  if (trace?.format !== 'microduck-coupled-trace' || trace.version !== 1 || trace.source !== 'simulation' ||
      !Array.isArray(trace.samples) || !trace.samples.length || trace.samples.length > 3000) {
    throw Error('Choose a version 1 Microduck coupled simulation trace.');
  }
  if (!Array.isArray(trace.sensors) || !trace.sensors.length) throw Error('This trace has no recorded sensor observations.');
  if (trace.sensors.length > 300) throw Error('Use a trace with at most 300 sensor observations.');
  const sampleTimes = new Set(trace.samples.map(sample => object(sample)?.time));
  const map = new OccupancyMap();
  const session = new MappingSession(map);
  session.reset('estimated');
  const skipped: SkippedScan[] = [];
  let loss: {index: number; time: number; detail: string} | undefined;
  let previousTime = -Infinity;
  let activeMount: string | undefined;
  let scannerPlacement: 'level-root' | 'mounted' | null = null;
  let lidarConfig:VirtualLidarConfig|undefined;
  for (const [index, value] of trace.sensors.entries()) {
    const capture = object(value);
    const rawTime = capture?.simulationTime;
    const time = typeof rawTime === 'number' && Number.isFinite(rawTime) ? rawTime : null;
    const skip = (reason: string) => skipped.push({index, time, reason});
    if (capture?.kind === 'depth') {skip('Depth observation');continue;}
    if (!capture || time === null || time < 0 || !sampleTimes.has(time) || time <= previousTime) {
      skip('Expected an increasing timestamp matching a physics sample');
      continue;
    }
    if (loss) {skip('Tracking already stopped');continue;}
    let candidate;
    try {
      candidate = readObservation(capture);
      if(candidate.config){
        const delivered=capture.deliveryTimeSeconds;
        if(capture.captureTimeSeconds!==time||typeof delivered!=='number'||!Number.isFinite(delivered)||!sampleTimes.has(delivered)||
          delivered-time<candidate.config.latencySeconds-1e-9){
          throw Error('Invalid configured LiDAR capture or delivery time');
        }
      }
      map.validateScan(candidate.scan);
      if (activeMount !== undefined && candidate.mountKey !== activeMount) throw Error('Scanner configuration changed');
    } catch(error) {
      skip(error instanceof Error ? error.message : String(error));
      continue;
    }
    try {
      const scan = candidate.scan;
      const observed = activeMount !== undefined && perturbScan ? perturbScan(scan) : scan;
      const record = session.integrate(observed, time);
      if (record) observe?.(observed, record);
      activeMount = candidate.mountKey;
      scannerPlacement ??= candidate.placement ?? 'mounted';
      lidarConfig ??= candidate.config;
      previousTime = time;
    } catch(error) {
      loss = {index, time, detail: error instanceof Error ? error.message : String(error)};
    }
  }
  return {
    format: 'microduck-lidar-replay', version: 1, observations: trace.sensors.length, scannerPlacement, lidarConfig, skipped, loss: loss ?? null,
    map: {...session.export(), poseSource: 'range-only LiDAR odometry; first pose anchored to simulation truth',
      limitations: 'horizontal slice and local odometry; no loop closure or relocalization'},
  };
}

export type LidarReplayReport = ReturnType<typeof replayLidarTrace>;


export function planReplayRoute(report: LidarReplayReport, startAt: 'first'|'last', goal: Point2, radius: number) {
  if (report.loss || report.map.trackingStatus !== 'tracking' || report.map.history.length < 2) {
    throw Error('Replay at least two scans with tracking intact before planning a route.');
  }
  if (startAt !== 'first' && startAt !== 'last') throw Error('Choose a replay start position.');
  if (!Number.isFinite(radius) || radius < .1 || radius > .5) throw Error('Use a footprint radius from 0.10 to 0.50 m.');
  const record = startAt === 'first' ? report.map.history[0] : report.map.history.at(-1)!;
  const start: Point2 = [record.estimate.x, record.estimate.y];
  const points = routeMap(report.map.evidence).plan(start, goal, radius);
  if (points.length < 2) throw Error('Start and goal are in the same map cell.');
  return {
    startAt, startTimeSeconds: record.time, requestedStart: start, requestedGoal: goal,
    footprintRadiusMetres: radius, distanceMetres: (points.length - 1) * report.map.resolution, points,
  };
}

/** `bodyPlanned` marks a route from planBodyRoute (roadmap C4): checked and watched with the swept body, not the circle. */
export type ReplayRoute = Omit<ReturnType<typeof planReplayRoute>,'startAt'> & {startAt: 'first'|'last'|'chosen'; bodyPlanned?: {initialYaw: number}};


/** First execution milestone uses the same virtual scan rig and a known starting pose. */
export function prepareReplayNavigation(report: LidarReplayReport, goal: Point2, radius: number, limit=.40) {
  if (report.scannerPlacement !== 'level-root' || Math.abs((report.map.height ?? 0) - (report.lidarConfig?.heightMetres??.135)) > 1e-6) {
    throw Error('Record the coupled level virtual LiDAR to run a replay route.');
  }
  const route = planReplayRoute(report, 'first', goal, radius);
  if (route.distanceMetres > limit+1e-6) throw Error(`Coupled replay routes are limited to ${limit.toFixed(2)} m.`);
  const {x,y,yaw} = report.map.history[0].estimate;
  return {route, initial:{x,y,yaw,roll:0},lidarConfig:report.lidarConfig};
}
