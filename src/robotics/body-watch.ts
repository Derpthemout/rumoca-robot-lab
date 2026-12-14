import type {Point2} from './body-outline';
import {seededRandom} from './seeded-random';

/**
 * Roadmap C4b: seeded test-block insertions along body-planned routes, to test the body-shaped obstacle watch.
 * Criteria: docs/plans/robot-lab-roadmap.md, "C4b thresholds".
 */
export const BODY_WATCH={
  format:'body-watch-insertions',version:1,
  appearSeconds:[.3,.8] as const,routeFraction:[.5,1] as const,sidewaysMetres:.04,
  developmentSeeds:{first:10_000_000,count:20},heldOutSeeds:{first:11_000_000,count:60},
} as const;

const length=(points:Point2[])=>points.reduce((sum,p,i)=>i?sum+Math.hypot(p[0]-points[i-1][0],p[1]-points[i-1][1]):0,0);

/** The point at `distance` along a polyline, and the unit direction of the segment it lies on. */
export function pointAlong(points:Point2[],distance:number):{point:Point2;direction:Point2}{
  let left=distance;
  for(let i=1;i<points.length;i++){
    const a=points[i-1],b=points[i],d=Math.hypot(b[0]-a[0],b[1]-a[1]);
    if(d<1e-12)continue;
    const direction:Point2=[(b[0]-a[0])/d,(b[1]-a[1])/d];
    if(left<=d+1e-12||i===points.length-1){const t=Math.min(left,d);return {point:[a[0]+direction[0]*t,a[1]+direction[1]*t],direction};}
    left-=d;
  }
  throw Error('A route needs two distinct points');
}

/** Distance along a polyline of the point on it nearest to `p`. */
export function progressAlong(points:Point2[],p:Point2){
  let best=Infinity,at=0,walked=0;
  for(let i=1;i<points.length;i++){
    const a=points[i-1],b=points[i],dx=b[0]-a[0],dy=b[1]-a[1],l=Math.hypot(dx,dy);
    if(l<1e-12)continue;
    const t=Math.max(0,Math.min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(l*l)));
    const d=Math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy);
    if(d<best){best=d;at=walked+t*l;}
    walked+=l;
  }
  return at;
}

export interface BodyWatchCase {seed:number;route:number;appearAtSeconds:number;routeDistanceMetres:number;sidewaysMetres:number;position:Point2}

/** One seeded insertion on one of `routes` (each the polyline [start, ...waypoints]). */
export function bodyWatchCase(seed:number,routes:Point2[][]):BodyWatchCase{
  if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Seeds are whole numbers from 0 to 4294967295');
  if(!routes.length)throw Error('No routes to insert along');
  const random=seededRandom(seed^0x6a09e667);
  const route=Math.min(routes.length-1,Math.floor(random()*routes.length));
  const [t0,t1]=BODY_WATCH.appearSeconds,[f0,f1]=BODY_WATCH.routeFraction;
  const appearAtSeconds=t0+(t1-t0)*random();
  const routeDistanceMetres=(f0+(f1-f0)*random())*length(routes[route]);
  const sidewaysMetres=(2*random()-1)*BODY_WATCH.sidewaysMetres;
  const {point,direction}=pointAlong(routes[route],routeDistanceMetres);
  return {seed,route,appearAtSeconds,routeDistanceMetres,sidewaysMetres,
    position:[point[0]-direction[1]*sidewaysMetres,point[1]+direction[0]*sidewaysMetres]};
}
