import type {Frame,Vec3} from './model';
export interface BodyPose {x:number;y:number;z:number;rotation:number[]}
export function worldFrame(frame:Frame,body:BodyPose,pivot:Vec3):Frame {
 const r=body.rotation,p=frame.position.map((v,i)=>v-pivot[i]),b=[body.x,body.y,body.z];
 return {position:b.map((v,i)=>v+r[i*3]*p[0]+r[i*3+1]*p[1]+r[i*3+2]*p[2]) as Vec3,rotation:Array.from({length:9},(_,i)=>{const row=Math.floor(i/3),col=i%3;return [0,1,2].reduce((s,k)=>s+r[row*3+k]*frame.rotation[k*3+col],0);})};
}
export function bodyTarget(world:Vec3,body:BodyPose,pivot:Vec3):Vec3 {
 const p=[world[0]-body.x,world[1]-body.y,world[2]-body.z],r=body.rotation;
 return pivot.map((v,i)=>v+r[i]*p[0]+r[3+i]*p[1]+r[6+i]*p[2]) as Vec3;
}
