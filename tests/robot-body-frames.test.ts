import {it,expect} from 'vitest';
import {worldFrame,bodyTarget} from '../src/robotics/body-frames';
it('rotates robot frames around the COM and inverts world IK targets',()=>{
 const pivot:[number,number,number]=[.1,.2,.3],body={x:1,y:2,z:3,rotation:[0,-1,0,1,0,0,0,0,1]},frame={position:[.2,.2,.3] as [number,number,number],rotation:[1,0,0,0,1,0,0,0,1]};
 const world=worldFrame(frame,body,pivot);expect(world.position[0]).toBeCloseTo(1);expect(world.position[1]).toBeCloseTo(2.1);expect(world.rotation).toEqual(body.rotation);
 bodyTarget(world.position,body,pivot).forEach((v,i)=>expect(v).toBeCloseTo(frame.position[i],10));
});
