import type {Vec3} from './model';
import {seededRandom} from './seeded-random';
import {SENSOR_NEAR_METRES,sensorRayDirections} from './sensors';
import type {SensorSample} from './self-occlusion';

/**
 * Roadmap B6: an assumed depth camera noise model, not identified from a camera. Declared in docs/plans/robot-lab-roadmap.md,
 * "B6 thresholds". Off by default; applied after self-occlusion.
 */
export const DEPTH_NOISE={edgeJumpMetres:.05,edgeFlickerProbability:.5,dropoutProbability:.02,rangeSigmaFraction:.01} as const;
export const CONTROL_STEP_SECONDS=.02;

/** Indices of returns with a 4-neighbour that has no return or differs by more than the edge jump. */
export function depthEdges(ranges:readonly (number|null)[],width:number,height:number){
  const edges=new Set<number>();
  for(let y=0;y<height;y++)for(let x=0;x<width;x++){
    const i=y*width+x,r=ranges[i];if(r===null)continue;
    for(const [dx,dy] of [[1,0],[-1,0],[0,1],[0,-1]]){
      const nx=x+dx,ny=y+dy;if(nx<0||ny<0||nx>=width||ny>=height)continue;
      const n=ranges[ny*width+nx];
      if(n===null||Math.abs(n-r)>DEPTH_NOISE.edgeJumpMetres){edges.add(i);break;}
    }
  }
  return edges;
}

/** The capture's random stream: the noise seed and its control step. */
export function depthNoiseStream(seed:number,simulationTime:number){
  if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Depth noise seeds are whole numbers from 0 to 4294967295');
  const step=Math.round(simulationTime/CONTROL_STEP_SECONDS);
  if(!Number.isFinite(simulationTime)||step<0)throw Error('Invalid capture time');
  return seededRandom((seed^Math.imul(step+1,0x9e3779b1)^0x2545f491)>>>0);
}

/** Applies flicker, dropout and range noise to a depth capture; other kinds are rejected. */
export function applyDepthNoise<T extends SensorSample>(scan:T,seed:number,simulationTime:number):T&{missingRays:number[]}{
  if(scan.kind!=='depth')throw Error('Depth noise applies to depth captures');
  const random=depthNoiseStream(seed,simulationTime);
  const gaussian=()=>{const u=Math.max(random(),1e-300),v=random();return Math.sqrt(-2*Math.log(u))*Math.cos(2*Math.PI*v);};
  const edges=depthEdges(scan.ranges,scan.width,scan.height),directions=sensorRayDirections(scan.frame,'depth'),origin=scan.frame.position;
  const missingRays:number[]=[],points:Vec3[]=[];
  const ranges=scan.ranges.map((range,i)=>{
    if(range===null)return null;
    // Draw the same three numbers for every return, so one pixel's fate does not shift the others' noise.
    const flicker=random(),dropout=random(),noise=gaussian();
    if((edges.has(i)&&flicker<DEPTH_NOISE.edgeFlickerProbability)||dropout<DEPTH_NOISE.dropoutProbability){missingRays.push(i);return null;}
    const r=Math.max(SENSOR_NEAR_METRES,Math.min(scan.maxRange,range+DEPTH_NOISE.rangeSigmaFraction*range*noise)),d=directions[i];
    points.push([origin[0]+d.x*r,origin[1]+d.y*r,origin[2]+d.z*r]);
    return r;
  });
  return {...scan,ranges,points,missingRays};
}
