import {atan2 as datan2,cos as dcos,sin as dsin} from './det-math';
import {relative} from './loop-closure';
import {LidarOdometry,type Pose2} from './odometry';
import {replayLidarTrace} from './lidar-replay';
import type {PlanarScan,Point2} from './mapping';
import {seededRandom} from './seeded-random';

/**
 * Roadmap B2: recover the pose from the stored map after tracking is lost. A global search scores every
 * pose hypothesis on a distance field built from the stored keyframe scans, refines the best distinct
 * hypotheses, and accepts one only if scan matching verifies it and no distinct rival scores nearly as well.
 * Otherwise the result is `tracking-lost`: a wrong pose is never reported silently.
 */
export const RELOCALIZATION={
  fieldResolutionMetres:.005,fieldCutoffMetres:.1,
  searchStepMetres:.05,searchYawSteps:36,refineCandidates:6,distinctMetres:.15,distinctRadians:15*Math.PI/180,
  inlierMetres:.03,minInlierFraction:.7,maxRmseMetres:.015,minSpread:.005,
  basinOffsetMetres:.04,basinOffsetRadians:4*Math.PI/180,basinAgreementMetres:.015,basinAgreementRadians:Math.PI/180,
  /** A nearby refinement that lands elsewhere must score at least this many times worse than the winner. */
  basinRatio:1.5,
  /** The best rival's score must be at least this many times the winner's (scores are mean squared distances). */
  minRivalRatio:3,
  attemptScans:10,
} as const;

const wrap=(a:number)=>datan2(dsin(a),dcos(a));
const apply=(t:Pose2,p:Point2):Point2=>[t.x+dcos(t.yaw)*p[0]-dsin(t.yaw)*p[1],t.y+dsin(t.yaw)*p[0]+dcos(t.yaw)*p[1]];
function scanPoints(scan:PlanarScan):Point2[]{
  const n=scan.ranges.length;
  return scan.ranges.flatMap((v,i)=>v===null?[]:[[v*dcos(2*Math.PI*i/n),v*dsin(2*Math.PI*i/n)] as Point2]);
}

function spread(p:Point2[]){
  if(!p.length)return 0;
  const m=p.reduce((a,v)=>[a[0]+v[0]/p.length,a[1]+v[1]/p.length],[0,0]);let xx=0,xy=0,yy=0;
  for(const v of p){const x=v[0]-m[0],y=v[1]-m[1];xx+=x*x;xy+=x*y;yy+=y*y;}
  const t=xx+yy;return t===0?0:(t-Math.sqrt((xx-yy)**2+4*xy*xy))/(2*t);
}

export interface StoredKeyframe {pose:Pose2;scan:PlanarScan}

/** Truncated Euclidean distance to the nearest stored scan point, on a fine grid. */
class DistanceField {
  readonly origin:Point2;readonly width:number;readonly height:number;readonly distance:Float32Array;
  constructor(points:Point2[],private readonly resolution:number,private readonly cutoff:number){
    const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]),pad=cutoff+resolution;
    this.origin=[Math.min(...xs)-pad,Math.min(...ys)-pad];
    this.width=Math.ceil((Math.max(...xs)+pad-this.origin[0])/resolution);this.height=Math.ceil((Math.max(...ys)+pad-this.origin[1])/resolution);
    this.distance=new Float32Array(this.width*this.height).fill(cutoff);
    const reach=Math.ceil(cutoff/resolution);
    for(const [px,py] of points){
      const cx=Math.floor((px-this.origin[0])/resolution),cy=Math.floor((py-this.origin[1])/resolution);
      for(let y=Math.max(0,cy-reach);y<=Math.min(this.height-1,cy+reach);y++)for(let x=Math.max(0,cx-reach);x<=Math.min(this.width-1,cx+reach);x++){
        const d=Math.hypot(this.origin[0]+(x+.5)*resolution-px,this.origin[1]+(y+.5)*resolution-py);
        const i=y*this.width+x;if(d<this.distance[i])this.distance[i]=d;
      }
    }
  }
  /** Scan points within `within` of the stored map, their RMS distance and their world positions. */
  inliers(points:Point2[],pose:Pose2,within:number){
    const c=dcos(pose.yaw),s=dsin(pose.yaw),hits:Point2[]=[];let sum=0;
    for(const [u,v] of points){
      const wx=pose.x+c*u-s*v,wy=pose.y+s*u+c*v,x=Math.floor((wx-this.origin[0])/this.resolution),y=Math.floor((wy-this.origin[1])/this.resolution);
      const d=x>=0&&y>=0&&x<this.width&&y<this.height?this.distance[y*this.width+x]:this.cutoff;
      if(d<within){hits.push([wx,wy]);sum+=d*d;}
    }
    return {fraction:hits.length/points.length,rmse:hits.length?Math.sqrt(sum/hits.length):Infinity,points:hits};
  }
  /** Mean squared truncated distance of the scan points placed at the pose. */
  score(points:Point2[],pose:Pose2){
    const c=dcos(pose.yaw),s=dsin(pose.yaw);let sum=0;
    for(const [u,v] of points){
      const x=Math.floor((pose.x+c*u-s*v-this.origin[0])/this.resolution),y=Math.floor((pose.y+s*u+c*v-this.origin[1])/this.resolution);
      const d=x>=0&&y>=0&&x<this.width&&y<this.height?this.distance[y*this.width+x]:this.cutoff;sum+=d*d;
    }
    return sum/points.length;
  }
}

export type RelocalizationResult=
  {status:'relocalized';pose:Pose2;score:number;rivalRatio:number;rmse:number;inlierFraction:number}|
  {status:'tracking-lost';reason:string;rivalRatio?:number};

export class StoredMapLocalizer {
  private readonly field:DistanceField;private readonly reference:Point2[][];private readonly candidates:Point2[]=[];
  constructor(private readonly keyframes:StoredKeyframe[]){
    if(!keyframes.length)throw Error('Relocalization needs a stored map');
    const P=RELOCALIZATION;
    this.reference=keyframes.map(k=>scanPoints(k.scan).map(p=>apply(k.pose,p)));
    this.field=new DistanceField(this.reference.flat(),P.fieldResolutionMetres,P.fieldCutoffMetres);
    // Hypothesis positions: a grid over the area the stored keyframes were observed from, within 0.6 m of one.
    const xs=keyframes.map(k=>k.pose.x),ys=keyframes.map(k=>k.pose.y),step=P.searchStepMetres;
    for(let x=Math.min(...xs)-.6;x<=Math.max(...xs)+.6+1e-9;x+=step)for(let y=Math.min(...ys)-.6;y<=Math.max(...ys)+.6+1e-9;y+=step)
      if(keyframes.some(k=>Math.hypot(k.pose.x-x,k.pose.y-y)<=.6))this.candidates.push([x,y]);
  }

  private refine(points:Point2[],pose:Pose2){
    let best={...pose},score=this.field.score(points,best);
    for(let step=.02,turn=2*Math.PI/180;step>=.0005;step/=2,turn/=2){
      for(let improved=true;improved;){
        improved=false;
        for(const [dx,dy,dw] of [[step,0,0],[-step,0,0],[0,step,0],[0,-step,0],[0,0,turn],[0,0,-turn]]){
          const trial={x:best.x+dx,y:best.y+dy,yaw:wrap(best.yaw+dw)},s=this.field.score(points,trial);
          if(s<score){best=trial;score=s;improved=true;}
        }
      }
    }
    return {pose:best,score};
  }

  locate(scan:PlanarScan):RelocalizationResult{
    const P=RELOCALIZATION,points=scanPoints(scan);
    if(points.length<12)return {status:'tracking-lost',reason:'Too few returns to relocalize'};
    const coarse:{pose:Pose2;score:number}[]=[];
    for(const [x,y] of this.candidates)for(let k=0;k<P.searchYawSteps;k++){
      const pose={x,y,yaw:wrap(2*Math.PI*k/P.searchYawSteps)};coarse.push({pose,score:this.field.score(points,pose)});
    }
    coarse.sort((a,b)=>a.score-b.score);
    const distinct=(a:Pose2,b:Pose2)=>Math.hypot(a.x-b.x,a.y-b.y)>P.distinctMetres||Math.abs(wrap(a.yaw-b.yaw))>P.distinctRadians;
    const seeds:{pose:Pose2;score:number}[]=[];
    for(const c of coarse){if(seeds.length>=P.refineCandidates)break;if(seeds.every(s=>distinct(s.pose,c.pose)))seeds.push(c);}
    // Each distinct seed is refined from its own pose and from four perturbed starts; the best result wins.
    const o=P.basinOffsetMetres,w=P.basinOffsetRadians,offsets=[[0,0,0],[o,0,w],[-o,0,-w],[0,o,-w],[0,-o,w]];
    const refinedSets=seeds.map(seed=>offsets.map(([dx,dy,dw])=>this.refine(points,{x:seed.pose.x+dx,y:seed.pose.y+dy,yaw:wrap(seed.pose.yaw+dw)})));
    const refined=refinedSets.map(set=>set.reduce((m,r)=>r.score<m.score?r:m)).sort((a,b)=>a.score-b.score);
    const best=refined[0],rival=refined.slice(1).find(r=>distinct(r.pose,best.pose));
    const rivalRatio=rival?rival.score/Math.max(best.score,1e-12):Infinity;
    if(rivalRatio<P.minRivalRatio)return {status:'tracking-lost',reason:'Ambiguous: a distinct pose explains the scan nearly as well',rivalRatio};
    // Stability: every refinement started near the winner either reaches it or ends clearly worse.
    const near=refinedSets.flat().filter(r=>Math.hypot(r.pose.x-best.pose.x,r.pose.y-best.pose.y)<=P.distinctMetres&&Math.abs(wrap(r.pose.yaw-best.pose.yaw))<=P.distinctRadians);
    const unstable=near.some(r=>(Math.hypot(r.pose.x-best.pose.x,r.pose.y-best.pose.y)>P.basinAgreementMetres||Math.abs(wrap(r.pose.yaw-best.pose.yaw))>P.basinAgreementRadians)&&r.score<P.basinRatio*best.score);
    if(unstable)return {status:'tracking-lost',reason:'The map match is not stable around the pose',rivalRatio};
    // Verify on the whole stored map: enough inliers, small inlier residual and non-degenerate matched geometry.
    const fit=this.field.inliers(points,best.pose,P.inlierMetres);
    if(fit.fraction<P.minInlierFraction)return {status:'tracking-lost',reason:'Too few scan points match the stored map',rivalRatio};
    if(fit.rmse>P.maxRmseMetres)return {status:'tracking-lost',reason:'Map residual too large',rivalRatio};
    if(spread(fit.points)<P.minSpread)return {status:'tracking-lost',reason:'Matched geometry is degenerate',rivalRatio};
    return {status:'relocalized',pose:best.pose,score:best.score,rivalRatio,rmse:fit.rmse,inlierFraction:fit.fraction};
  }
}

/** Frozen loss points: where tracking stops and how many scans pass before the sensor returns. */
export const LOSS_POINTS={seedBase:3_000_000,count:30,minMappedScans:40,gapScans:[10,30],minRemainingScans:15} as const;
export function lossPoint(seed:number,scans:number){
  const r=seededRandom(seed),[g0,g1]=LOSS_POINTS.gapScans;
  const span=scans-LOSS_POINTS.minMappedScans-g1-LOSS_POINTS.minRemainingScans;
  if(span<1)throw Error('Trace too short for a loss point');
  return {lostAt:LOSS_POINTS.minMappedScans+Math.floor(r()*span),gap:g0+Math.floor(r()*(g1-g0+1))};
}

/**
 * Replays a trace, stores keyframes up to the loss, drops `gap` scans, then tries to relocalize each of the next
 * RELOCALIZATION.attemptScans scans. On success, odometry restarts from the recovered pose for the rest of the trace.
 */
export function relocalizeAfterLoss(trace:unknown,lostAt:number,gap:number,scanOverride?:(scan:PlanarScan,index:number)=>PlanarScan){
  const mapped:{scan:PlanarScan;estimate:Pose2;truth:Pose2;time:number}[]=[];
  replayLidarTrace(trace,undefined,(scan,record)=>mapped.push({scan,estimate:record.estimate,truth:record.truth,time:record.time!}));
  if(lostAt<2||lostAt+gap>=mapped.length)throw Error('Loss point lies outside the tracked trace');
  const keyframes:StoredKeyframe[]=[];
  for(const m of mapped.slice(0,lostAt)){
    const last=keyframes.at(-1),r=last&&relative(last.pose,m.estimate);
    if(!r||Math.hypot(r.x,r.y)>=.1||Math.abs(r.yaw)>=15*Math.PI/180)keyframes.push({pose:m.estimate,scan:m.scan});
  }
  const built=performance.now(),localizer=new StoredMapLocalizer(keyframes),buildSeconds=(performance.now()-built)/1000;
  const error=(p:Pose2,t:Pose2)=>({metres:Math.hypot(p.x-t.x,p.y-t.y),radians:Math.abs(wrap(p.yaw-t.yaw))});
  const attempts:{index:number;secondsAfterReturn:number;locateSeconds:number;status:string;reason?:string;rivalRatio?:number;errorMetres?:number;errorRadians?:number}[]=[];
  const first=lostAt+gap;
  for(let i=first;i<Math.min(mapped.length,first+RELOCALIZATION.attemptScans);i++){
    const scan=scanOverride?scanOverride(mapped[i].scan,i):mapped[i].scan;
    const started=performance.now(),result=localizer.locate(scan),locateSeconds=(performance.now()-started)/1000;
    const entry={index:i,secondsAfterReturn:mapped[i].time-mapped[first].time,status:result.status,rivalRatio:result.rivalRatio,locateSeconds};
    if(result.status==='tracking-lost'){attempts.push({...entry,reason:result.reason});continue;}
    const e=error(result.pose,mapped[i].truth);
    attempts.push({...entry,errorMetres:e.metres,errorRadians:e.radians});
    // Resume range-only tracking from the recovered pose.
    const odometry=new LidarOdometry();let resumed:Pose2|null=null,resumeLoss:string|null=null;
    try{
      odometry.initialize({ranges:scan.ranges,maxRange:scan.maxRange},result.pose);
      for(let k=i+1;k<mapped.length;k++)resumed=odometry.update({ranges:mapped[k].scan.ranges,maxRange:mapped[k].scan.maxRange}).pose;
    }catch(err){resumeLoss=err instanceof Error?err.message:String(err);}
    return {status:'relocalized' as const,lostAt,gap,keyframes:keyframes.length,buildSeconds,attempts,pose:result.pose,error:e,
      resumed:resumed&&!resumeLoss?{finalError:error(resumed,mapped.at(-1)!.truth),scans:mapped.length-1-i}:null,resumeLoss};
  }
  return {status:'tracking-lost' as const,lostAt,gap,keyframes:keyframes.length,buildSeconds,attempts,pose:null,error:null,resumed:null,resumeLoss:null};
}
