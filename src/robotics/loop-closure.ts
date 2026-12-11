import {replayLidarTrace} from './lidar-replay';
import {OccupancyMap,type PlanarScan,type Point2} from './mapping';
import type {Pose2} from './odometry';

/**
 * Roadmap B1: loop closure for LiDAR replay maps. Keyframes come from the range-only odometry; when the
 * estimate revisits an earlier keyframe after enough travel, the scans are aligned and the alignment must
 * pass geometric checks before it becomes a pose-graph constraint. Truth poses are used only for diagnostics.
 */
export const LOOP_CLOSURE={
  keyframeMetres:.1,keyframeRadians:15*Math.PI/180,
  minLoopPathMetres:1,searchRadiusMetres:.35,
  maxRmseMetres:.015,minOverlap:.8,minSpread:.005,
  basinOffsetMetres:.04,basinOffsetRadians:4*Math.PI/180,basinAgreementMetres:.01,basinAgreementRadians:.5*Math.PI/180,
  driftMetres:[.05,.05],driftRadians:[3*Math.PI/180,3*Math.PI/180],
  falseClosureMetres:.05,falseClosureRadians:5*Math.PI/180,
} as const;

const wrap=(a:number)=>Math.atan2(Math.sin(a),Math.cos(a));
const apply=(t:Pose2,p:Point2):Point2=>[t.x+Math.cos(t.yaw)*p[0]-Math.sin(t.yaw)*p[1],t.y+Math.sin(t.yaw)*p[0]+Math.cos(t.yaw)*p[1]];
/** Pose of b expressed in a's frame. */
export function relative(a:Pose2,b:Pose2):Pose2{
  const c=Math.cos(a.yaw),s=Math.sin(a.yaw),dx=b.x-a.x,dy=b.y-a.y;
  return {x:c*dx+s*dy,y:-s*dx+c*dy,yaw:wrap(b.yaw-a.yaw)};
}
export function compose(a:Pose2,b:Pose2):Pose2{const [x,y]=apply(a,[b.x,b.y]);return {x,y,yaw:wrap(a.yaw+b.yaw)};}

function scanPoints(scan:PlanarScan):Point2[]{
  const n=scan.ranges.length;
  return scan.ranges.flatMap((v,i)=>v===null?[]:[[v*Math.cos(2*Math.PI*i/n),v*Math.sin(2*Math.PI*i/n)] as Point2]);
}
function spread(p:Point2[]){
  if(!p.length)return 0;
  const m=p.reduce((s,v)=>[s[0]+v[0]/p.length,s[1]+v[1]/p.length],[0,0]);let xx=0,xy=0,yy=0;
  for(const v of p){const x=v[0]-m[0],y=v[1]-m[1];xx+=x*x;xy+=x*y;yy+=y*y;}
  const t=xx+yy;return t===0?0:(t-Math.sqrt((xx-yy)**2+4*xy*xy))/(2*t);
}

/** Point-to-polyline ICP of local scan points onto world reference points (ordered by bearing). */
export function alignScan(reference:Point2[],points:Point2[],guess:Pose2){
  const correspond=(t:Pose2)=>points.map(v=>{const a=apply(t,v);let d=.15**2,b:Point2|undefined;
    for(let i=0;i<reference.length;i++){
      const r=reference[i],next=reference[(i+1)%reference.length],vx=next[0]-r[0],vy=next[1]-r[1],len=vx*vx+vy*vy;
      const u=len>1e-10&&len<.2**2?Math.max(0,Math.min(1,((a[0]-r[0])*vx+(a[1]-r[1])*vy)/len)):0;
      const c:Point2=[r[0]+u*vx,r[1]+u*vy],dist=(a[0]-c[0])**2+(a[1]-c[1])**2;if(dist<d){d=dist;b=c;}
    }return b?{a,b,d}:null;}).filter(v=>v!==null);
  let pose={...guess};
  for(let k=0;k<60;k++){
    const all=correspond(pose);if(all.length<12)return null;
    const pairs=all.sort((p,q)=>p.d-q.d).slice(0,Math.max(12,Math.floor(all.length*.85)));
    const ac:Point2=[0,0],bc:Point2=[0,0];
    for(const {a,b} of pairs){ac[0]+=a[0]/pairs.length;ac[1]+=a[1]/pairs.length;bc[0]+=b[0]/pairs.length;bc[1]+=b[1]/pairs.length;}
    let dot=0,cross=0;for(const {a,b} of pairs){const x=a[0]-ac[0],y=a[1]-ac[1],u=b[0]-bc[0],v=b[1]-bc[1];dot+=x*u+y*v;cross+=x*v-y*u;}
    const yaw=Math.atan2(cross,dot),c=Math.cos(yaw),s=Math.sin(yaw),dx=bc[0]-c*ac[0]+s*ac[1],dy=bc[1]-s*ac[0]-c*ac[1];
    pose={x:c*pose.x-s*pose.y+dx,y:s*pose.x+c*pose.y+dy,yaw:wrap(pose.yaw+yaw)};
    if(Math.hypot(dx,dy)<1e-7&&Math.abs(yaw)<1e-7)break;
  }
  const matched=correspond(pose);
  if(matched.length<12)return null;
  return {pose,rmse:Math.sqrt(matched.reduce((s,p)=>s+p.d,0)/matched.length),overlap:matched.length/points.length,spread:spread(matched.map(m=>m.b))};
}

/** Gauss-Newton on a 2D pose graph with node 0 fixed; unit information on every edge. */
export function optimizePoseGraph(initial:Pose2[],edges:{from:number;to:number;measured:Pose2}[],iterations=20){
  const n=initial.length,poses=initial.map(p=>({...p}));
  if(n<2)return poses;
  const dim=3*(n-1);
  for(let it=0;it<iterations;it++){
    const H=new Float64Array(dim*dim),g=new Float64Array(dim);
    for(const {from:i,to:j,measured:z} of edges){
      const a=poses[i],b=poses[j],c=Math.cos(a.yaw),s=Math.sin(a.yaw),dx=b.x-a.x,dy=b.y-a.y;
      const e=[c*dx+s*dy-z.x,-s*dx+c*dy-z.y,wrap(b.yaw-a.yaw-z.yaw)];
      // Jacobians of the error with respect to (x,y,yaw) of a and b.
      const A=[[-c,-s,-s*dx+c*dy],[s,-c,-c*dx-s*dy],[0,0,-1]],B=[[c,s,0],[-s,c,0],[0,0,1]];
      const blocks:[number,number[][]][]=[[i,A],[j,B]];
      for(const [p,J] of blocks){if(p===0)continue;const P=3*(p-1);
        for(let r=0;r<3;r++)for(let k=0;k<3;k++)g[P+r]+=J[k][r]*e[k];
        for(const [q,K] of blocks){if(q===0)continue;const Q=3*(q-1);
          for(let r=0;r<3;r++)for(let col=0;col<3;col++){let v=0;for(let k=0;k<3;k++)v+=J[k][r]*K[k][col];H[(P+r)*dim+Q+col]+=v;}}
      }
    }
    // Solve H dx = -g by Gaussian elimination with partial pivoting.
    const x=Array.from(g,v=>-v),M=H;
    for(let col=0;col<dim;col++){
      let piv=col;for(let r=col+1;r<dim;r++)if(Math.abs(M[r*dim+col])>Math.abs(M[piv*dim+col]))piv=r;
      if(Math.abs(M[piv*dim+col])<1e-12)throw Error('Pose graph is under-constrained');
      if(piv!==col){for(let k=0;k<dim;k++){const t=M[col*dim+k];M[col*dim+k]=M[piv*dim+k];M[piv*dim+k]=t;}const t=x[col];x[col]=x[piv];x[piv]=t;}
      for(let r=col+1;r<dim;r++){const f=M[r*dim+col]/M[col*dim+col];if(f===0)continue;for(let k=col;k<dim;k++)M[r*dim+k]-=f*M[col*dim+k];x[r]-=f*x[col];}
    }
    for(let r=dim-1;r>=0;r--){let v=x[r];for(let k=r+1;k<dim;k++)v-=M[r*dim+k]*x[k];x[r]=v/M[r*dim+r];}
    let step=0;
    for(let p=1;p<n;p++){const P=3*(p-1);poses[p]={x:poses[p].x+x[P],y:poses[p].y+x[P+1],yaw:wrap(poses[p].yaw+x[P+2])};step=Math.max(step,Math.abs(x[P]),Math.abs(x[P+1]),Math.abs(x[P+2]));}
    if(step<1e-10)break;
  }
  return poses;
}

export type ClosureVerdict='accepted'|'no-alignment'|'residual'|'overlap'|'degenerate'|'basin'|'drift';
export interface ClosureAttempt {from:number;to:number;pathMetres:number;verdict:ClosureVerdict;rmse?:number;overlap?:number;
  correctionMetres?:number;correctionRadians?:number;truthErrorMetres:number|null;truthErrorRadians:number|null}

type Mapped={scan:PlanarScan;time:number;estimate:Pose2;truth:Pose2};

/** Replays a trace with odometry, then closes loops and rebuilds the map from the optimized poses. */
export function closeReplayLoops(trace:unknown,perturbScan?:(scan:PlanarScan)=>PlanarScan){
  const mapped:Mapped[]=[];
  const odometry=replayLidarTrace(trace,perturbScan,(scan,record)=>mapped.push({scan,time:record.time!,estimate:record.estimate,truth:record.truth}));
  const P=LOOP_CLOSURE;
  // Keyframes: the first scan and every scan that moved or turned enough since the previous keyframe.
  const keys:number[]=[];
  for(let i=0;i<mapped.length;i++){
    const k=keys.at(-1);
    if(k===undefined){keys.push(i);continue;}
    const r=relative(mapped[k].estimate,mapped[i].estimate);
    if(Math.hypot(r.x,r.y)>=P.keyframeMetres||Math.abs(r.yaw)>=P.keyframeRadians)keys.push(i);
  }
  const path=[0];for(let m=1;m<keys.length;m++){const a=mapped[keys[m-1]].estimate,b=mapped[keys[m]].estimate;path.push(path[m-1]+Math.hypot(b.x-a.x,b.y-a.y));}
  const reference=keys.map(i=>scanPoints(mapped[i].scan).map(p=>apply(mapped[i].estimate,p)));
  const attempts:ClosureAttempt[]=[],loops:{from:number;to:number;measured:Pose2}[]=[];
  for(let m=1;m<keys.length;m++){
    const here=mapped[keys[m]].estimate;
    let best=-1,bestDistance=Infinity;
    for(let j=0;j<m;j++){
      if(path[m]-path[j]<P.minLoopPathMetres)continue;
      const e=mapped[keys[j]].estimate,d=Math.hypot(e.x-here.x,e.y-here.y);
      if(d<=P.searchRadiusMetres&&d<bestDistance){best=j;bestDistance=d;}
    }
    if(best<0)continue;
    const points=scanPoints(mapped[keys[m]].scan),j=best;
    const truthRel=relative(mapped[keys[j]].truth,mapped[keys[m]].truth);
    const attempt:ClosureAttempt={from:j,to:m,pathMetres:path[m]-path[j],verdict:'accepted',truthErrorMetres:null,truthErrorRadians:null};
    attempts.push(attempt);
    const fit=alignScan(reference[j],points,here);
    if(!fit){attempt.verdict='no-alignment';continue;}
    Object.assign(attempt,{rmse:fit.rmse,overlap:fit.overlap});
    // The alignment places keyframe m in the frame where keyframe j sits at its odometry estimate.
    const measured=relative(mapped[keys[j]].estimate,fit.pose);
    attempt.truthErrorMetres=Math.hypot(measured.x-truthRel.x,measured.y-truthRel.y);
    attempt.truthErrorRadians=Math.abs(wrap(measured.yaw-truthRel.yaw));
    attempt.correctionMetres=Math.hypot(fit.pose.x-here.x,fit.pose.y-here.y);
    attempt.correctionRadians=Math.abs(wrap(fit.pose.yaw-here.yaw));
    const travelled=attempt.pathMetres;
    if(fit.rmse>P.maxRmseMetres){attempt.verdict='residual';continue;}
    if(fit.overlap<P.minOverlap){attempt.verdict='overlap';continue;}
    if(fit.spread<P.minSpread){attempt.verdict='degenerate';continue;}
    if(attempt.correctionMetres>P.driftMetres[0]+P.driftMetres[1]*travelled||attempt.correctionRadians>P.driftRadians[0]+P.driftRadians[1]*travelled){attempt.verdict='drift';continue;}
    // The same alignment must be reached from perturbed starting guesses.
    const o=P.basinOffsetMetres,w=P.basinOffsetRadians;
    const agree=[[o,0,w],[-o,0,-w],[0,o,-w],[0,-o,w]].every(([dx,dy,dw])=>{
      const alt=alignScan(reference[j],points,{x:here.x+dx,y:here.y+dy,yaw:here.yaw+dw});
      return alt!==null&&Math.hypot(alt.pose.x-fit.pose.x,alt.pose.y-fit.pose.y)<=P.basinAgreementMetres&&Math.abs(wrap(alt.pose.yaw-fit.pose.yaw))<=P.basinAgreementRadians;
    });
    if(!agree){attempt.verdict='basin';continue;}
    loops.push({from:j,to:m,measured});
  }
  const keyEstimates=keys.map(i=>mapped[i].estimate);
  const odometryEdges=keys.slice(1).map((_,m)=>({from:m,to:m+1,measured:relative(keyEstimates[m],keyEstimates[m+1])}));
  const optimized=loops.length?optimizePoseGraph(keyEstimates,[...odometryEdges,...loops]):keyEstimates;
  // Each scan keeps its odometry offset from the latest keyframe at or before it.
  let k=0;
  const corrected=mapped.map((entry,i)=>{while(k+1<keys.length&&keys[k+1]<=i)k++;return compose(optimized[k],relative(keyEstimates[k],entry.estimate));});
  const map=new OccupancyMap();
  mapped.forEach((entry,i)=>{const p=corrected[i],c=Math.cos(p.yaw),s=Math.sin(p.yaw);
    map.integrate({...entry.scan,frame:{position:[p.x,p.y,entry.scan.frame.position[2]],rotation:[c,-s,0,s,c,0,0,0,1]}});});
  const error=(p:Pose2,t:Pose2)=>({metres:Math.hypot(p.x-t.x,p.y-t.y),radians:Math.abs(wrap(p.yaw-t.yaw))});
  const accepted=attempts.filter(a=>a.verdict==='accepted');
  const falseClosures=accepted.filter(a=>a.truthErrorMetres!>P.falseClosureMetres||a.truthErrorRadians!>P.falseClosureRadians).length;
  const last=mapped.length-1;
  return {
    format:'microduck-loop-closure',version:1,settings:P,
    scans:mapped.length,keyframes:keys.length,keyframeScans:keys,trackingLoss:odometry.loss,
    attempts,accepted:accepted.length,falseClosures,
    final:last<0?null:{odometry:error(mapped[last].estimate,mapped[last].truth),closed:error(corrected[last],mapped[last].truth)},
    meanPositionErrorMetres:last<0?null:{odometry:mapped.reduce((s,e)=>s+error(e.estimate,e.truth).metres,0)/mapped.length,
      closed:mapped.reduce((s,e,i)=>s+error(corrected[i],e.truth).metres,0)/mapped.length},
    poses:corrected,map:{...map.export(),poseSource:'range-only LiDAR odometry with verified scan-matched loop closures; first pose anchored to simulation truth'},
  };
}
export type LoopClosureReport=ReturnType<typeof closeReplayLoops>;
