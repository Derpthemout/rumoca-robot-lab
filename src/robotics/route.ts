import {OccupancyMap,type Point2} from './mapping';
export interface StraightRoute {start:Point2;goal:Point2;stride:number;steps:number;radius:number;points:Point2[]}
/** The current upright gait supports short forward motion, not turns or backward steps. */
export function compileStraightRoute(points:Point2[],radius:number,map:OccupancyMap):StraightRoute {
 if(!Array.isArray(points)||points.length<2||points.length>4||points.some(p=>!Array.isArray(p)||p.length!==2||!p.every(Number.isFinite)))throw Error('Choose a short forward route with 2–4 grid cells.');
 if(!Number.isFinite(radius)||radius<.1||radius>.5)throw Error('Route execution requires at least 0.10 m footprint radius.');
 const start=points[0],goal=points.at(-1)!;
 if(points.some((p,i)=>Math.abs(p[1]-start[1])>1e-8||(i>0&&Math.abs(p[0]-points[i-1][0]-map.resolution)>1e-8)))throw Error('The current gait supports straight +X routes only; turns and backward motion are not supported.');
 const distance=goal[0]-start[0];if(distance<=0||distance>.100001)throw Error('Route execution is limited to 0.10 m.');
 const checked=map.plan(start,goal,radius);
 if(checked.length!==points.length||checked.some((p,i)=>Math.hypot(p[0]-points[i][0],p[1]-points[i][1])>1e-8))throw Error('Route no longer matches observed clearance; plan again.');
 const pairs=Math.ceil((distance-1e-9)/.015);
 return {start:[...start],goal:[...goal],stride:distance/pairs,steps:2*pairs,radius,points:points.map(p=>[...p])};
}
export function routeMap(evidence:unknown):OccupancyMap {
 const map=new OccupancyMap();if(!Array.isArray(evidence)||evidence.length!==map.evidence.length||evidence.some(v=>!Number.isInteger(v)||v< -20||v>20))throw Error('Invalid route occupancy grid');
 map.evidence.set(evidence);return map;
}
