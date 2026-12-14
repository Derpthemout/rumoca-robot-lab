import {atan2 as datan2,cos as dcos,sin as dsin} from './det-math';
import type {Frame,RobotProfile} from './model';

export type Point2=[number,number];

/** Vertices of a binary STL file as a flat xyz array. */
export function stlVertices(bytes:Uint8Array):Float32Array{
  if(bytes.length<84)throw Error('STL file is too short');
  const view=new DataView(bytes.buffer,bytes.byteOffset,bytes.byteLength),count=view.getUint32(80,true);
  if(84+50*count!==bytes.length)throw Error('Only binary STL files are supported');
  const out=new Float32Array(count*9);
  for(let t=0;t<count;t++)for(let k=0;k<9;k++)out[9*t+k]=view.getFloat32(84+50*t+12+4*k,true);
  return out;
}

const rotate=(q:number[],v:number[])=>{
  const [w,x,y,z]=q,n=Math.hypot(w,x,y,z),[a,b,c,d]=[w/n,x/n,y/n,z/n];
  const m=[1-2*(c*c+d*d),2*(b*c-a*d),2*(b*d+a*c),2*(b*c+a*d),1-2*(b*b+d*d),2*(c*d-a*b),2*(b*d-a*c),2*(c*d+a*b),1-2*(b*b+c*c)];
  return [m[0]*v[0]+m[1]*v[1]+m[2]*v[2],m[3]*v[0]+m[4]*v[1]+m[5]*v[2],m[6]*v[0]+m[7]*v[1]+m[8]*v[2]];
};

/** Every visual-mesh vertex placed by Rumoca link frames (frames[i] belongs to profile.links[i]; sites follow), relative to the root link frame. */
export function bodyPoints(profile:RobotProfile,frames:Frame[],meshes:Map<string,Uint8Array>){
  if(frames.length<profile.links.length)throw Error('Frames must cover the profile links');
  const index=new Map(profile.links.map((l,i)=>[l.name,i]));
  const root=frames[0],rootT=[root.rotation[0],root.rotation[3],root.rotation[6],root.rotation[1],root.rotation[4],root.rotation[7],root.rotation[2],root.rotation[5],root.rotation[8]];
  const toRoot=(p:number[])=>{const d=[p[0]-root.position[0],p[1]-root.position[1],p[2]-root.position[2]];
    return [rootT[0]*d[0]+rootT[1]*d[1]+rootT[2]*d[2],rootT[3]*d[0]+rootT[4]*d[1]+rootT[5]*d[2],rootT[6]*d[0]+rootT[7]*d[1]+rootT[8]*d[2]];};
  const cache=new Map<string,Float32Array>(),points:number[][]=[];
  for(const visual of profile.visuals??[]){
    const bytes=meshes.get(visual.mesh);if(!bytes)throw Error(`Missing mesh ${visual.mesh}`);
    let vertices=cache.get(visual.mesh);if(!vertices){vertices=stlVertices(bytes);cache.set(visual.mesh,vertices);}
    const f=frames[index.get(visual.link)!],R=f.rotation;
    for(let k=0;k<vertices.length;k+=3){
      const local=rotate(visual.quaternion,[vertices[k],vertices[k+1],vertices[k+2]]).map((v,j)=>v+visual.position[j]);
      const world=[R[0]*local[0]+R[1]*local[1]+R[2]*local[2]+f.position[0],R[3]*local[0]+R[4]*local[1]+R[5]*local[2]+f.position[1],R[6]*local[0]+R[7]*local[1]+R[8]*local[2]+f.position[2]];
      points.push(toRoot(world));
    }
  }
  return points;
}

/** Counter-clockwise convex hull (monotone chain) of ground-plane points. */
export function convexHull(points:Point2[]):Point2[]{
  const p=points.slice().sort((a,b)=>a[0]-b[0]||a[1]-b[1]);
  if(p.length<3)return p;
  const cross=(o:Point2,a:Point2,b:Point2)=>(a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0]);
  const lower:Point2[]=[],upper:Point2[]=[];
  for(const q of p){while(lower.length>=2&&cross(lower[lower.length-2],lower[lower.length-1],q)<=0)lower.pop();lower.push(q);}
  for(const q of p.slice().reverse()){while(upper.length>=2&&cross(upper[upper.length-2],upper[upper.length-1],q)<=0)upper.pop();upper.push(q);}
  return lower.slice(0,-1).concat(upper.slice(0,-1));
}

/** Ground-plane outline in the root frame and its reach (largest distance from the root). */
export interface BodyOutline {hull:Point2[];reachMetres:number}
/** Clearance added around the outline for leg swing and path tracking during the gait. */
export const BODY_CLEARANCE_MARGIN=.02;
/** Angle step for sweeping the outline through an in-place turn. */
export const TURN_SAMPLE_RAD=5*Math.PI/180;

export function bodyOutline(profile:RobotProfile,frames:Frame[],meshes:Map<string,Uint8Array>):BodyOutline{
  const seen=new Set<string>(),flat:Point2[]=[];
  for(const p of bodyPoints(profile,frames,meshes)){
    // Round outward to 0.1 mm so the hull stays small and still encloses every vertex.
    const q:Point2=[p[0]<0?Math.floor(p[0]*1e4)/1e4:Math.ceil(p[0]*1e4)/1e4,p[1]<0?Math.floor(p[1]*1e4)/1e4:Math.ceil(p[1]*1e4)/1e4];
    const key=q[0]+','+q[1];if(!seen.has(key)){seen.add(key);flat.push(q);}
  }
  const hull=convexHull(flat);
  return {hull,reachMetres:Math.max(...hull.map(p=>Math.hypot(p[0],p[1])))};
}

/** The occupancy grid fields the clearance check needs; cells with evidence >= 0 (unknown or occupied) and cells outside the map are blocked. */
export interface ClearanceGrid {size:number;resolution:number;origin:Point2;evidence:ArrayLike<number>}

const place=(hull:Point2[],at:Point2,yaw:number):Point2[]=>hull.map(([x,y])=>[at[0]+x*dcos(yaw)-y*dsin(yaw),at[1]+x*dsin(yaw)+y*dcos(yaw)]);
const segmentDistance=(p:Point2,a:Point2,b:Point2)=>{
  const dx=b[0]-a[0],dy=b[1]-a[1],l=dx*dx+dy*dy,t=l?Math.max(0,Math.min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/l)):0;
  return Math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy);
};
const insideConvex=(p:Point2,poly:Point2[])=>poly.every((a,i)=>{const b=poly[(i+1)%poly.length];return (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])>=-1e-12;});
/** Distance between two convex counter-clockwise polygons (zero if they overlap). */
export function convexDistance(a:Point2[],b:Point2[]){
  if(a.some(p=>insideConvex(p,b))||b.some(p=>insideConvex(p,a)))return 0;
  let best=Infinity;
  const edges=(poly:Point2[])=>poly.map((p,i)=>[p,poly[(i+1)%poly.length]] as [Point2,Point2]);
  for(const [p,q] of edges(a))for(const [r,s] of edges(b)){
    // Proper crossing of two edges means overlap.
    const d1=(q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0]),d2=(q[0]-p[0])*(s[1]-p[1])-(q[1]-p[1])*(s[0]-p[0]);
    const d3=(s[0]-r[0])*(p[1]-r[1])-(s[1]-r[1])*(p[0]-r[0]),d4=(s[0]-r[0])*(q[1]-r[1])-(s[1]-r[1])*(q[0]-r[0]);
    if(d1*d2<0&&d3*d4<0)return 0;
    best=Math.min(best,segmentDistance(p,r,s),segmentDistance(q,r,s),segmentDistance(r,p,q),segmentDistance(s,p,q));
  }
  return best;
}

export interface BodyClearance {clear:boolean;blockedCell?:Point2;where?:'leg'|'turn';index?:number}
type SweptShape={poly?:Point2[];disk?:[Point2,number];where:'leg'|'turn';index:number;extra?:number};

/** Outlines swept through an in-place turn from `fromYaw` by `turn` radians (chord error added to the margin). */
function turnShapes(at:Point2,fromYaw:number,turn:number,outline:BodyOutline,index:number):SweptShape[]{
  const chord=outline.reachMetres*(1-dcos(TURN_SAMPLE_RAD/2)),n=Math.ceil(Math.abs(turn)/TURN_SAMPLE_RAD),shapes:SweptShape[]=[];
  for(let k=0;k<n;k++)shapes.push({poly:convexHull([...place(outline.hull,at,fromYaw+turn*k/n),...place(outline.hull,at,fromYaw+turn*(k+1)/n)]),where:'turn',index,extra:chord});
  return shapes;
}
const legShape=(a:Point2,b:Point2,yaw:number,outline:BodyOutline,index:number):SweptShape=>
  ({poly:convexHull([...place(outline.hull,a,yaw),...place(outline.hull,b,yaw)]),where:'leg',index});
const shorterTurn=(from:number,to:number)=>datan2(dsin(to-from),dcos(to-from));

/** The swept shapes of a route executed as in-place turns (shorter angle) and forward legs; see bodyRouteClearance. */
function routeShapes(waypoints:Point2[],outline:BodyOutline,initialYaw?:number):SweptShape[]{
  const shapes:SweptShape[]=[];
  let previousYaw:number|null=initialYaw??null;
  for(let i=0;i+1<waypoints.length;i++){
    const a=waypoints[i],b=waypoints[i+1],yaw=datan2(b[1]-a[1],b[0]-a[0]);
    if(Math.hypot(b[0]-a[0],b[1]-a[1])<1e-9)continue;
    if(previousYaw===null)shapes.push({disk:[a,outline.reachMetres],where:'turn',index:i});
    else shapes.push(...turnShapes(a,previousYaw,shorterTurn(previousYaw,yaw),outline,i));
    shapes.push(legShape(a,b,yaw,outline,i));
    previousYaw=yaw;
  }
  return shapes;
}

function firstBlocked(grid:ClearanceGrid,shapes:SweptShape[],margin:number):BodyClearance{
  const r=grid.resolution;
  for(const shape of shapes){
    const pts=shape.poly??[[shape.disk![0][0]-shape.disk![1],shape.disk![0][1]-shape.disk![1]],[shape.disk![0][0]+shape.disk![1],shape.disk![0][1]+shape.disk![1]]] as Point2[];
    const lo=[0,1].map(k=>Math.floor((Math.min(...pts.map(p=>p[k]))-margin-grid.origin[k])/r)-1);
    const hi=[0,1].map(k=>Math.floor((Math.max(...pts.map(p=>p[k]))+margin-grid.origin[k])/r)+1);
    for(let y=lo[1];y<=hi[1];y++)for(let x=lo[0];x<=hi[0];x++){
      const inside=x>=0&&y>=0&&x<grid.size&&y<grid.size;
      if(inside&&grid.evidence[y*grid.size+x]<0)continue;
      const x0=grid.origin[0]+x*r,y0=grid.origin[1]+y*r,square:Point2[]=[[x0,y0],[x0+r,y0],[x0+r,y0+r],[x0,y0+r]];
      const distance=shape.poly?convexDistance(shape.poly,square):
        Math.hypot(Math.max(0,x0-shape.disk![0][0],shape.disk![0][0]-x0-r),Math.max(0,y0-shape.disk![0][1],shape.disk![0][1]-y0-r))-shape.disk![1];
      if(distance<=margin+(shape.extra??0))return {clear:false,blockedCell:[x,y],where:shape.where,index:shape.index};
    }
  }
  return {clear:true};
}

/**
 * Checks the swept body along straight legs between `waypoints` (the first is the start). On each leg the
 * outline faces along the leg. At every heading change the robot turns in place through the shorter angle,
 * swept as outlines every TURN_SAMPLE_RAD (the chord error is added to the margin). With no `initialYaw`
 * the starting heading is unknown, so a full disk of the body's reach is swept at the start.
 * Every blocked cell within the margin of a swept shape fails.
 */
export function bodyRouteClearance(grid:ClearanceGrid,waypoints:Point2[],outline:BodyOutline,initialYaw?:number,margin=BODY_CLEARANCE_MARGIN):BodyClearance{
  if(waypoints.length<2)throw Error('Body clearance needs a start and at least one waypoint');
  return firstBlocked(grid,routeShapes(waypoints,outline,initialYaw),margin);
}

/** Clearance of one in-place turn (shorter angle) at `at` from `fromYaw` to `toYaw` (roadmap C4). */
export function bodyTurnClearance(grid:ClearanceGrid,at:Point2,fromYaw:number,toYaw:number,outline:BodyOutline,margin=BODY_CLEARANCE_MARGIN){
  return firstBlocked(grid,turnShapes(at,fromYaw,shorterTurn(fromYaw,toYaw),outline,0),margin);
}
/** Clearance of one forward leg from `a` to `b`, facing along it (roadmap C4). */
export function bodyLegClearance(grid:ClearanceGrid,a:Point2,b:Point2,outline:BodyOutline,margin=BODY_CLEARANCE_MARGIN){
  return firstBlocked(grid,[legShape(a,b,datan2(b[1]-a[1],b[0]-a[0]),outline,0)],margin);
}

/**
 * Roadmap C4: the first LiDAR hit inside the swept body (plus margin) of the remaining route from `pose`,
 * the body-shaped counterpart of blockingRouteHit for routes planned with the body outline.
 */
export function bodyRouteHit(ranges:readonly (number|null)[],pose:{x:number;y:number;yaw:number},waypoints:Point2[],outline:BodyOutline,margin=BODY_CLEARANCE_MARGIN){
  const shapes=routeShapes([[pose.x,pose.y],...waypoints],outline,pose.yaw);
  for(const [i,range] of ranges.entries()){
    if(range===null)continue;
    const angle=pose.yaw+2*Math.PI*i/ranges.length,hit:Point2=[pose.x+range*dcos(angle),pose.y+range*dsin(angle)];
    const dot:Point2[]=[hit,[hit[0]+1e-9,hit[1]],[hit[0],hit[1]+1e-9]];
    if(shapes.some(s=>s.poly&&convexDistance(s.poly,dot)<=margin+(s.extra??0)))return hit;
  }
}

/** Ground-plane distance from the outline at a pose to an axis-aligned box footprint (roadmap C4 insertion guard). */
export function bodyBoxClearance(outline:BodyOutline,pose:{x:number;y:number;yaw:number},centre:Point2,size:Point2){
  const [hx,hy]=[size[0]/2,size[1]/2];
  return convexDistance(place(outline.hull,[pose.x,pose.y],pose.yaw),
    [[centre[0]-hx,centre[1]-hy],[centre[0]+hx,centre[1]-hy],[centre[0]+hx,centre[1]+hy],[centre[0]-hx,centre[1]+hy]]);
}
