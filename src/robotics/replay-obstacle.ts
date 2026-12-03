import type {Point2} from './mapping';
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
