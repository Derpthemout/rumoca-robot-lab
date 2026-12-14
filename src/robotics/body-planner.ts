import {atan2 as datan2,cos as dcos,sin as dsin} from './det-math';
import {bodyLegClearance,bodyRouteClearance,bodyTurnClearance,type BodyOutline,type ClearanceGrid,type Point2} from './body-outline';
import {planReplayRoute,type LidarReplayReport,type ReplayRoute} from './lidar-replay';
import {routeMap} from './route';

/**
 * Roadmap C4: plan in position and heading with the swept body instead of a circle. The route follower
 * turns in place through the shorter angle toward each waypoint and walks forward facing along each leg
 * (followWaypoint), so a route's heading is fixed by its waypoints and the starting yaw. The search runs over
 * (map cell, arrival heading); a move is an in-place turn plus a one-cell forward leg to one of the eight
 * neighbouring cells, each checked with the swept outline and margin of bodyRouteClearance. Unknown, occupied
 * and off-map cells are blocked, as for the circle planner.
 */
export const BODY_PLANNER={maxLengthMetres:.8,turnCostMetresPerRadian:.05,maxWaypoints:3} as const;

const DIRECTIONS:Point2[]=[[1,0],[1,1],[0,1],[-1,1],[-1,0],[-1,-1],[0,-1],[1,-1]];

export interface BodyPlan {start:Point2;initialYaw:number;goal:Point2;points:Point2[];waypoints:Point2[];lengthMetres:number;expanded:number}

class Heap {
  private items:{cost:number;node:number}[]=[];
  get size(){return this.items.length;}
  push(cost:number,node:number){
    const a=this.items;a.push({cost,node});
    for(let i=a.length-1;i>0;){const p=(i-1)>>1;if(a[p].cost<=a[i].cost)break;[a[p],a[i]]=[a[i],a[p]];i=p;}
  }
  pop(){
    const a=this.items,top=a[0],last=a.pop()!;
    if(a.length){a[0]=last;for(let i=0;;){const l=2*i+1,r=l+1;let m=i;
      if(l<a.length&&a[l].cost<a[m].cost)m=l;if(r<a.length&&a[r].cost<a[m].cost)m=r;if(m===i)break;[a[m],a[i]]=[a[i],a[m]];i=m;}}
    return top;
  }
}

export function planBodyRoute(grid:ClearanceGrid,start:Point2,initialYaw:number,goal:Point2,outline:BodyOutline):BodyPlan{
  if(![...start,...goal,initialYaw].every(Number.isFinite))throw Error('Invalid route coordinates or heading');
  const {size,resolution:r,origin}=grid;
  const cellOf=(p:Point2)=>p.map((v,i)=>Math.floor((v-origin[i])/r)) as Point2;
  const centre=(x:number,y:number):Point2=>[origin[0]+(x+.5)*r,origin[1]+(y+.5)*r];
  const inside=(x:number,y:number)=>x>=0&&y>=0&&x<size&&y<size;
  const [sx,sy]=cellOf(start),[gx,gy]=cellOf(goal);
  if(!inside(sx,sy)||!inside(gx,gy))throw Error('Route lies outside map');
  if(sx===gx&&sy===gy)throw Error('Start and goal are in the same map cell.');
  // Node 0 is the exact start pose; node 1 + (cell * 8 + d) is a cell centre reached facing direction d.
  const START=0,node=(x:number,y:number,d:number)=>1+(y*size+x)*8+d;
  const cost=new Map<number,number>([[START,0]]),parent=new Map<number,number>(),heap=new Heap();
  const legCache=new Map<string,boolean>(),turnCache=new Map<string,boolean>();
  // Nodes reached directly from the start keep the exact heading of that first leg.
  const exactYaw=new Map<number,number>();
  const yawOf=(d:number)=>datan2(DIRECTIONS[d][1],DIRECTIONS[d][0]);
  heap.push(0,START);
  let expanded=0,reached=-1;
  while(heap.size){
    const {cost:c,node:n}=heap.pop();
    if(c>(cost.get(n)??Infinity))continue;
    expanded++;
    let at:Point2,yaw:number,cx:number,cy:number,arrival=-1;
    if(n===START){at=start;yaw=initialYaw;[cx,cy]=[sx,sy];}
    else{const k=n-1,cell=Math.floor(k/8);arrival=k%8;cx=cell%size;cy=Math.floor(cell/size);at=centre(cx,cy);yaw=exactYaw.get(n)??yawOf(arrival);}
    if(cx===gx&&cy===gy&&n!==START){reached=n;break;}
    const moves:[number,number,number][]=DIRECTIONS.map(([dx,dy],d)=>[cx+dx,cy+dy,d]);
    // From the exact start, the robot may also walk to the centre of its own cell first.
    if(n===START&&Math.hypot(start[0]-centre(sx,sy)[0],start[1]-centre(sx,sy)[1])>1e-6)moves.push([sx,sy,-1]);
    for(const [nx,ny,d] of moves){
      if(!inside(nx,ny))continue;
      const target=centre(nx,ny),length=Math.hypot(target[0]-at[0],target[1]-at[1]);
      const legYaw=datan2(target[1]-at[1],target[0]-at[0]);
      const turn=Math.abs(datan2(dsin(legYaw-yaw),dcos(legYaw-yaw)));
      const next=c+length+BODY_PLANNER.turnCostMetresPerRadian*turn;
      if(next>BODY_PLANNER.maxLengthMetres+.25)continue;
      // A first leg from an off-centre start is indexed by its nearest grid direction; its exact heading is kept.
      const nd=d>=0?d:((Math.round(legYaw/(Math.PI/4))%8)+8)%8;
      const to=node(nx,ny,nd);
      if(next>=(cost.get(to)??Infinity))continue;
      let clear:boolean;
      if(n===START)clear=bodyRouteClearance(grid,[start,target],outline,initialYaw).clear;
      else{
        const tk=`${cx},${cy},${arrival},${d}`,lk=`${cx},${cy},${d}`,exact=exactYaw.has(n);
        const turnClear=()=>Math.abs(datan2(dsin(legYaw-yaw),dcos(legYaw-yaw)))<1e-12||bodyTurnClearance(grid,at,yaw,legYaw,outline).clear;
        if(exact)turnCache.set(tk+',exact',turnClear());else if(!turnCache.has(tk))turnCache.set(tk,turnClear());
        if(!legCache.has(lk))legCache.set(lk,bodyLegClearance(grid,at,target,outline).clear);
        clear=turnCache.get(exact?tk+',exact':tk)!&&legCache.get(lk)!;
      }
      if(!clear)continue;
      cost.set(to,next);parent.set(to,n);heap.push(next,to);
      if(n===START)exactYaw.set(to,legYaw);else exactYaw.delete(to);
    }
  }
  if(reached<0)throw Error('No route with swept-body clearance through observed free space');
  const points:Point2[]=[];
  for(let n=reached;n!==START;n=parent.get(n)!){const cell=Math.floor((n-1)/8);points.push(centre(cell%size,Math.floor(cell/size)));}
  points.reverse();
  // Greedy smoothing: from each waypoint, join the farthest later grid point whose turn and leg stay clear.
  const waypoints:Point2[]=[];let from=start,yaw=initialYaw,next=0;
  while(next<points.length){
    let selected=-1;
    for(let i=points.length-1;i>=next;i--)if(bodyRouteClearance(grid,[from,points[i]],outline,yaw).clear){selected=i;break;}
    if(selected<0)throw Error('No swept-body clearance along the smoothed route');
    yaw=datan2(points[selected][1]-from[1],points[selected][0]-from[0]);from=points[selected];waypoints.push(from);next=selected+1;
  }
  const check=bodyRouteClearance(grid,[start,...waypoints],outline,initialYaw);
  if(!check.clear)throw Error('Smoothed route lost swept-body clearance');
  let lengthMetres=0;[start,...waypoints].forEach((p,i,a)=>{if(i)lengthMetres+=Math.hypot(p[0]-a[i-1][0],p[1]-a[i-1][1]);});
  if(lengthMetres>BODY_PLANNER.maxLengthMetres+1e-9)throw Error(`The body route exceeds the ${BODY_PLANNER.maxLengthMetres.toFixed(2)} m limit.`);
  if(waypoints.length>BODY_PLANNER.maxWaypoints)throw Error(`The body route needs more than ${BODY_PLANNER.maxWaypoints} waypoints.`);
  return {start,initialYaw,goal,points,waypoints,lengthMetres,expanded};
}

/** A replay route for NavigationTrial from a body plan; `footprintRadiusMetres` only sizes any later detour. */
export function bodyReplayRoute(plan:BodyPlan,footprintRadiusMetres=.1){
  const points=[plan.start,...plan.waypoints];
  return {startAt:'first' as const,startTimeSeconds:0,requestedStart:plan.start,requestedGoal:plan.goal,footprintRadiusMetres,
    distanceMetres:plan.lengthMetres,points,bodyPlanned:{initialYaw:plan.initialYaw}};
}

/** Where a lab route starts: a replay trace pose, or a pose the user chose (roadmap C5). */
export type LabRouteStart={at:'first'|'last'}|{at:'chosen';x:number;y:number;yaw:number};
export interface LabRoute {planner:'circle'|'body';route:ReplayRoute;initial:{x:number;y:number;yaw:number;roll:0};circleRefusal:string|null}
/** Circle routes from a chosen pose keep the coupled replay-route length limit (prepareReplayNavigation). */
export const LAB_CIRCLE_ROUTE_LIMIT_METRES=.4;

/**
 * Roadmap C5: the lab's route preview. The circle planner runs first; trace-pose circle routes are exactly
 * planReplayRoute's. When the circle refuses, planBodyRoute plans from the start position and heading.
 */
export function planLabRoute(report:LidarReplayReport,start:LabRouteStart,goal:Point2,radius:number,outline:BodyOutline):LabRoute{
  if(report.loss||report.map.trackingStatus!=='tracking'||report.map.history.length<2)throw Error('Replay at least two scans with tracking intact before planning a route.');
  if(!Number.isFinite(radius)||radius<.1||radius>.5)throw Error('Use a footprint radius from 0.10 to 0.50 m.');
  if(goal.length!==2||!goal.every(Number.isFinite))throw Error('Invalid route goal');
  let pose:{x:number;y:number;yaw:number},circleRefusal:string;
  if(start.at==='chosen'){
    if(![start.x,start.y,start.yaw].every(Number.isFinite))throw Error('Choose a start position and heading.');
    pose={x:start.x,y:start.y,yaw:start.yaw};
    try {
      const points=routeMap(report.map.evidence).plan([pose.x,pose.y],goal,radius);
      if(points.length<2)throw Error('Start and goal are in the same map cell.');
      const route:ReplayRoute={startAt:'chosen',startTimeSeconds:0,requestedStart:[pose.x,pose.y],requestedGoal:goal,
        footprintRadiusMetres:radius,distanceMetres:(points.length-1)*report.map.resolution,points};
      return {planner:'circle',route,initial:{...pose,roll:0},circleRefusal:null};
    } catch(error){circleRefusal=error instanceof Error?error.message:String(error);}
  } else {
    if(start.at!=='first'&&start.at!=='last')throw Error('Choose a replay start position.');
    const record=start.at==='first'?report.map.history[0]:report.map.history.at(-1)!;
    pose={x:record.estimate.x,y:record.estimate.y,yaw:record.estimate.yaw};
    try {return {planner:'circle',route:planReplayRoute(report,start.at,goal,radius),initial:{...pose,roll:0},circleRefusal:null};}
    catch(error){circleRefusal=error instanceof Error?error.message:String(error);}
  }
  const plan=planBodyRoute(routeMap(report.map.evidence),[pose.x,pose.y],pose.yaw,goal,outline);
  return {planner:'body',route:{...bodyReplayRoute(plan,radius),startAt:start.at},initial:{...pose,roll:0},circleRefusal};
}

/** NavigationTrial options for a lab route that does not take the trace-pose circle path (roadmap C5). */
export function labRouteTrialOptions(lab:LabRoute,outline:BodyOutline){
  if(lab.planner==='circle'&&lab.route.distanceMetres>LAB_CIRCLE_ROUTE_LIMIT_METRES+1e-6)
    throw Error(`Coupled replay routes are limited to ${LAB_CIRCLE_ROUTE_LIMIT_METRES.toFixed(2)} m.`);
  return {initial:lab.initial,replayRoute:lab.route,bodyOutline:outline,auditSceneContacts:true};
}
