import {stlVertices} from './body-outline';
import type {Frame,RobotProfile,Vec3} from './model';
import {SENSOR_NEAR_METRES,sensorRayDirections} from './sensors';

/** A sensor sample as `sampleSensor` returns it. */
export interface SensorSample {kind:'depth'|'lidar';width:number;height:number;maxRange:number;frame:Frame;points:Vec3[];ranges:(number|null)[]}
export interface OcclusionResult<T extends SensorSample> {scan:T;occludedRays:number}

interface Part {link:number;name:string;triangles:Float64Array;center:Vec3;radius:number}

const rotate=(q:readonly number[],v:readonly number[])=>{
  const [w,x,y,z]=q,n=Math.hypot(w,x,y,z),[a,b,c,d]=[w/n,x/n,y/n,z/n];
  return [(1-2*(c*c+d*d))*v[0]+2*(b*c-a*d)*v[1]+2*(b*d+a*c)*v[2],
    2*(b*c+a*d)*v[0]+(1-2*(b*b+d*d))*v[1]+2*(c*d-a*b)*v[2],
    2*(b*d-a*c)*v[0]+2*(c*d+a*b)*v[1]+(1-2*(b*b+c*c))*v[2]];
};
const place=(f:Frame,p:readonly number[]):Vec3=>{const R=f.rotation,o=f.position;
  return [R[0]*p[0]+R[1]*p[1]+R[2]*p[2]+o[0],R[3]*p[0]+R[4]*p[1]+R[5]*p[2]+o[1],R[6]*p[0]+R[7]*p[1]+R[8]*p[2]+o[2]];};

/**
 * Roadmap B3b: the robot's own visual meshes block sensor rays. The link carrying the sensor is excluded.
 * Occluded rays are self-filtered (no return). Frames: frames[i] belongs to profile.links[i].
 */
export class SelfOcclusion {
  private readonly parts:Part[]=[];
  constructor(profile:RobotProfile,meshes:Map<string,Uint8Array>,readonly mountLink='trunk_base'){
    const index=new Map(profile.links.map((l,i)=>[l.name,i]));
    if(!index.has(mountLink))throw Error(`Unknown sensor mount link ${mountLink}`);
    for(const visual of profile.visuals??[]){
      if(visual.link===mountLink)continue;
      const bytes=meshes.get(visual.mesh);if(!bytes)throw Error(`Missing mesh ${visual.mesh}`);
      const raw=stlVertices(bytes),triangles=new Float64Array(raw.length);
      const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];
      for(let k=0;k<raw.length;k+=3){
        const p=rotate(visual.quaternion,[raw[k],raw[k+1],raw[k+2]]);
        for(let j=0;j<3;j++){const v=p[j]+visual.position[j];triangles[k+j]=v;lo[j]=Math.min(lo[j],v);hi[j]=Math.max(hi[j],v);}
      }
      const center=[0,1,2].map(j=>(lo[j]+hi[j])/2) as Vec3;
      let radius=0;for(let k=0;k<triangles.length;k+=3)radius=Math.max(radius,Math.hypot(triangles[k]-center[0],triangles[k+1]-center[1],triangles[k+2]-center[2]));
      this.parts.push({link:index.get(visual.link)!,name:visual.link,triangles,center,radius});
    }
  }

  /** Distance along each ray to the nearest body crossing (Infinity when none). */
  bodyDistances(scan:SensorSample,frames:Frame[]):number[]{
    return scan.kind==='lidar'?this.planar(scan,frames):this.spatial(scan,frames);
  }

  apply<T extends SensorSample>(scan:T,frames:Frame[]):OcclusionResult<T>{
    const body=this.bodyDistances(scan,frames);
    let occludedRays=0;const ranges=scan.ranges.slice(),points:Vec3[]=[];let hit=0;
    for(let i=0;i<ranges.length;i++){
      const range=ranges[i];
      if(body[i]<(range??scan.maxRange)){if(range!==null)hit++;ranges[i]=null;occludedRays++;continue;}
      if(range!==null)points.push(scan.points[hit++]);
    }
    return {scan:{...scan,ranges,points},occludedRays};
  }

  private planar(scan:SensorSample,frames:Frame[]):number[]{
    const r=scan.frame.rotation;
    if(Math.abs(r[6])>1e-6||Math.abs(r[7])>1e-6||Math.abs(r[8]-1)>1e-6)throw Error('Planar self-occlusion needs a level LiDAR');
    const [ox,oy,h]=scan.frame.position,segments:number[]=[];
    for(const part of this.parts){
      const f=frames[part.link],c=place(f,part.center);
      if(Math.abs(c[2]-h)>part.radius||Math.hypot(c[0]-ox,c[1]-oy)-part.radius>scan.maxRange)continue;
      const t=part.triangles,w=new Float64Array(9);
      for(let k=0;k<t.length;k+=9){
        for(let v=0;v<3;v++){const p=place(f,[t[k+3*v],t[k+3*v+1],t[k+3*v+2]]);w[3*v]=p[0];w[3*v+1]=p[1];w[3*v+2]=p[2];}
        let n=0;const s=[0,0,0,0];
        for(let e=0;e<3;e++){const a=3*e,b=3*((e+1)%3),da=w[a+2]-h,db=w[b+2]-h;
          if((da<0)!==(db<0)&&n<4){const u=da/(da-db);s[n++]=w[a]+u*(w[b]-w[a])-ox;s[n++]=w[a+1]+u*(w[b+1]-w[a+1])-oy;}}
        if(n===4)segments.push(s[0],s[1],s[2],s[3]);
      }
    }
    return sensorRayDirections(scan.frame,'lidar',scan.width as 64|128|256).map(d=>{
      let best=Infinity;
      for(let k=0;k<segments.length;k+=4){
        const ax=segments[k],ay=segments[k+1],ex=segments[k+2]-ax,ey=segments[k+3]-ay,den=d.x*ey-d.y*ex;
        if(Math.abs(den)<1e-15)continue;
        const t=(ax*ey-ay*ex)/den,u=(ax*d.y-ay*d.x)/den;
        if(t>=SENSOR_NEAR_METRES&&u>=0&&u<=1&&t<best)best=t;
      }
      return best;
    });
  }

  private spatial(scan:SensorSample,frames:Frame[]):number[]{
    const o=scan.frame.position,placed=this.parts.map(part=>{const f=frames[part.link];return {f,part,c:place(f,part.center)};})
      .filter(({c,part})=>Math.hypot(c[0]-o[0],c[1]-o[1],c[2]-o[2])-part.radius<scan.maxRange);
    const world=new Map<Part,Float64Array>();
    const triangles=(f:Frame,part:Part)=>{let w=world.get(part);if(w)return w;w=new Float64Array(part.triangles.length);
      for(let k=0;k<w.length;k+=3){const p=place(f,[part.triangles[k],part.triangles[k+1],part.triangles[k+2]]);w[k]=p[0];w[k+1]=p[1];w[k+2]=p[2];}
      world.set(part,w);return w;};
    return sensorRayDirections(scan.frame,'depth').map(d=>{
      let best=Infinity;
      for(const {f,part,c} of placed){
        // Ray-sphere cull.
        const lx=c[0]-o[0],ly=c[1]-o[1],lz=c[2]-o[2],along=lx*d.x+ly*d.y+lz*d.z;
        if(lx*lx+ly*ly+lz*lz-along*along>part.radius*part.radius||along+part.radius<SENSOR_NEAR_METRES)continue;
        const w=triangles(f,part);
        for(let k=0;k<w.length;k+=9){
          // Moller-Trumbore, both faces.
          const e1x=w[k+3]-w[k],e1y=w[k+4]-w[k+1],e1z=w[k+5]-w[k+2],e2x=w[k+6]-w[k],e2y=w[k+7]-w[k+1],e2z=w[k+8]-w[k+2];
          const px=d.y*e2z-d.z*e2y,py=d.z*e2x-d.x*e2z,pz=d.x*e2y-d.y*e2x,det=e1x*px+e1y*py+e1z*pz;
          if(Math.abs(det)<1e-15)continue;
          const inv=1/det,tx=o[0]-w[k],ty=o[1]-w[k+1],tz=o[2]-w[k+2],u=(tx*px+ty*py+tz*pz)*inv;
          if(u<0||u>1)continue;
          const qx=ty*e1z-tz*e1y,qy=tz*e1x-tx*e1z,qz=tx*e1y-ty*e1x,v=(d.x*qx+d.y*qy+d.z*qz)*inv;
          if(v<0||u+v>1)continue;
          const t=(e2x*qx+e2y*qy+e2z*qz)*inv;
          if(t>=SENSOR_NEAR_METRES&&t<best)best=t;
        }
      }
      return best;
    });
  }
}
