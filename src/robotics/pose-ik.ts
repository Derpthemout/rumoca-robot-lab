import type {Frame,Vec3} from './model';

/** Row-major 3x3 rotation. */
export type Rotation=number[];
export interface FramePose {position:Vec3;rotation:Rotation}
export interface PoseIKResult {q:number[];positionError:number;angleError:number;iterations:number;converged:boolean}

const mul=(a:Rotation,b:Rotation)=>Array.from({length:9},(_,k)=>{const r=Math.floor(k/3),c=k%3;return a[3*r]*b[c]+a[3*r+1]*b[3+c]+a[3*r+2]*b[6+c];});
export const transpose=(a:Rotation)=>[a[0],a[3],a[6],a[1],a[4],a[7],a[2],a[5],a[8]];
export const rotate=(a:Rotation,v:Vec3):Vec3=>[a[0]*v[0]+a[1]*v[1]+a[2]*v[2],a[3]*v[0]+a[4]*v[1]+a[5]*v[2],a[6]*v[0]+a[7]*v[1]+a[8]*v[2]];
export const compose=mul;

/** Rotation by angle about a unit axis (Rodrigues). */
export function axisAngle(axis:Vec3,angle:number):Rotation{
  const n=Math.hypot(...axis),[x,y,z]=axis.map(v=>v/n),c=Math.cos(angle),s=Math.sin(angle),t=1-c;
  return [t*x*x+c,t*x*y-s*z,t*x*z+s*y,t*x*y+s*z,t*y*y+c,t*y*z-s*x,t*x*z-s*y,t*y*z+s*x,t*z*z+c];
}

/** Rotation vector taking `from` to `to` (world-frame error), and its angle. */
export function rotationError(from:Rotation,to:Rotation):{vector:Vec3;angle:number}{
  const e=mul(to,transpose(from));
  const cos=Math.max(-1,Math.min(1,(e[0]+e[4]+e[8]-1)/2)),angle=Math.acos(cos);
  const v:Vec3=[(e[7]-e[5])/2,(e[2]-e[6])/2,(e[3]-e[1])/2],s=Math.sin(angle);
  if(angle<1e-9)return {vector:v,angle:0};
  const scale=s>1e-6?angle/s:1;
  return {vector:v.map(x=>x*scale) as Vec3,angle};
}

/** Pose of `frame` expressed in `base`. */
export function relativePose(base:Frame,frame:Frame):FramePose{
  const rt=transpose(base.rotation);
  return {position:rotate(rt,frame.position.map((v,i)=>v-base.position[i]) as Vec3),rotation:mul(rt,frame.rotation)};
}

function solve(a:number[][],b:number[]){
  const n=b.length,m=a.map((row,i)=>[...row,b[i]]);
  for(let c=0;c<n;c++){
    let p=c;for(let r=c+1;r<n;r++)if(Math.abs(m[r][c])>Math.abs(m[p][c]))p=r;
    [m[c],m[p]]=[m[p],m[c]];
    for(let r=0;r<n;r++)if(r!==c){const f=m[r][c]/m[c][c];for(let k=c;k<=n;k++)m[r][k]-=f*m[c][k];}
  }
  return m.map((row,i)=>row[n]/row[i]);
}

const ROTATION_WEIGHT=.05; // metres per radian: 1 degree weighs about 0.87 mm.
export const IK_POSITION_TOLERANCE=.001;
export const IK_ANGLE_TOLERANCE=Math.PI/180;

/**
 * Bounded damped least squares on position and orientation. `fk` must return
 * the end-effector pose in the target's frame; here it comes from Rumoca.
 */
export function solvePoseIK(fk:(q:number[])=>FramePose,initial:number[],limits:readonly [number,number][],active:number[],target:FramePose,maxIterations=100):PoseIKResult{
  if(!target.position.every(Number.isFinite)||target.rotation.length!==9||!target.rotation.every(Number.isFinite)||
    initial.length!==limits.length||active.some(i=>!Number.isInteger(i)||i<0||i>=initial.length))throw Error('Invalid pose IK inputs');
  const residual=(pose:FramePose)=>{
    const r=rotationError(pose.rotation,target.rotation);
    return {e:[...target.position.map((v,i)=>v-pose.position[i]),...r.vector.map(v=>v*ROTATION_WEIGHT)],angle:r.angle,
      position:Math.hypot(...target.position.map((v,i)=>v-pose.position[i]))};
  };
  const norm=(e:number[])=>Math.hypot(...e);
  let q=initial.map((v,i)=>Math.max(limits[i][0],Math.min(limits[i][1],v))),current=residual(fk(q)),iteration=0;
  const done=()=>current.position<=IK_POSITION_TOLERANCE/10&&current.angle<=IK_ANGLE_TOLERANCE/10;
  let damping=1e-6;
  for(;iteration<maxIterations&&!done();iteration++){
    const jac=active.map(index=>{
      const up=limits[index][1]-q[index],down=q[index]-limits[index][0];
      const h=up>=down?Math.min(1e-6,up):-Math.min(1e-6,down);
      if(Math.abs(h)<1e-14)return current.e.map(()=>0);
      const pert=q.slice();pert[index]+=h;const e=residual(fk(pert)).e;
      return e.map((v,k)=>(current.e[k]-v)/h);
    });
    const g=active.map((_,r)=>jac[r].reduce((sum,v,k)=>sum+v*current.e[k],0));
    let improved=false;
    // Levenberg-Marquardt: raise damping near singular or limit-bound configurations.
    for(;damping<=10&&!improved;damping*=10){
      const a=active.map((_,r)=>active.map((_,c)=>jac[r].reduce((sum,v,k)=>sum+v*jac[c][k],0)+(r===c?damping:0)));
      const delta=solve(a,g).map(v=>Math.max(-.2,Math.min(.2,v)));
      for(let scale=1;scale>=1/16&&!improved;scale/=2){
        const candidate=q.slice();
        active.forEach((index,j)=>{candidate[index]=Math.max(limits[index][0],Math.min(limits[index][1],q[index]+scale*delta[j]));});
        const next=residual(fk(candidate));
        if(norm(next.e)<norm(current.e)-1e-12){q=candidate;current=next;improved=true;}
      }
      if(improved)damping=Math.max(1e-9,damping/100);
    }
    if(!improved)break;
  }
  return {q,positionError:current.position,angleError:current.angle,iterations:iteration,
    converged:current.position<=IK_POSITION_TOLERANCE&&current.angle<=IK_ANGLE_TOLERANCE};
}
