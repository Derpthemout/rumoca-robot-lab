import type {OccupancyMap,Point2} from './mapping';
import type {Pose2} from './odometry';

function distanceToSegment(p: Point2, a: Point2, b: Point2) {
  const x=b[0]-a[0],y=b[1]-a[1],lengthSquared=x*x+y*y;
  const projection=lengthSquared ? Math.max(0,Math.min(1,((p[0]-a[0])*x+(p[1]-a[1])*y)/lengthSquared)) : 0;
  return Math.hypot(p[0]-a[0]-x*projection,p[1]-a[1]-y*projection);
}

/** Hit endpoints only. The pose is the live scan match, not simulator truth. */
export function blockingRouteHit(ranges: readonly (number|null)[], pose: Pose2, waypoints: Point2[], radius:number) {
  const path:Point2[]=[[pose.x,pose.y],...waypoints];
  for (const [i,range] of ranges.entries()) {
    if (range===null) continue;
    const angle=pose.yaw+2*Math.PI*i/ranges.length;
    const hit:Point2=[pose.x+range*Math.cos(angle),pose.y+range*Math.sin(angle)];
    if(path.some((point,j)=>j>0&&distanceToSegment(hit,path[j-1],point)<=radius))return hit;
  }
}


/** Observed-free cells are required along the entire replacement path. */
export function planObservedDetour(map:OccupancyMap, start:Point2, goal:Point2, radius:number){
  try {map.assertRouteClearance([goal],radius);}
  catch {throw Error('Original goal is blocked or lacks observed clearance.');}
  try {map.assertRouteClearance([start],radius);}
  catch {throw Error('Stopped position lacks observed footprint clearance.');}
  let points:Point2[];
  try {points=map.plan(start,goal,radius);}
  catch {throw Error('No detour through observed free space.');}
  if((points.length-1)*map.resolution>.800001)throw Error('Detour exceeds the 0.80 m route limit.');
  map.assertRouteClearance(points,radius);
  return points;
}


/** Greedily join visible grid waypoints, checking the clearance of each crossed cell. */
export function smoothObservedDetour(map:OccupancyMap,start:Point2,points:Point2[],radius:number){
  const waypoints:Point2[]=[];
  let from=start,next=0;
  while(next<points.length){
    let selected=-1;
    for(let i=points.length-1;i>=next;i--){
      const to=points[i],dx=to[0]-from[0],dy=to[1]-from[1];
      const samples=Math.max(1,Math.ceil(Math.hypot(dx,dy)/(map.resolution/8)));
      try {
        map.assertRouteClearance(Array.from({length:samples+1},(_,j):Point2=>[
          from[0]+dx*j/samples,from[1]+dy*j/samples]),radius);
        selected=i;
        break;
      } catch { /* Check the next shorter connection. */ }
    }
    if(selected<0)throw Error('No clearance along the detour from the current pose.');
    from=points[selected];
    waypoints.push(from);
    next=selected+1;
  }
  return waypoints;
}
