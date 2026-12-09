import {seededRandom} from './seeded-random';

export const lidarResolutions=[64,128,256] as const;
export function isLidarResolution(value:unknown):value is VirtualLidarConfig['rays'] {
  return lidarResolutions.some(rays=>rays===value);
}

export interface VirtualLidarConfig {
  version:1;
  mount:'level-root';
  heightMetres:number;
  rateHz:5|10|25;
  rangeMetres:number;
  rays:64|128|256;
  seed:number;
  noiseHalfWidthMetres:number;
  dropoutProbability:number;
  latencySeconds:number;
}

export const defaultVirtualLidar:Readonly<VirtualLidarConfig>={
  version:1,mount:'level-root',heightMetres:.135,rateHz:10,rangeMetres:3,rays:128,seed:42,
  noiseHalfWidthMetres:0,dropoutProbability:0,latencySeconds:0,
};
const finiteIn=(value:unknown,min:number,max:number):value is number=>
  typeof value==='number'&&Number.isFinite(value)&&value>=min&&value<=max;

export function readVirtualLidarConfig(value:unknown):VirtualLidarConfig{
  const c=value as Partial<VirtualLidarConfig>|null;
  if(!c||c.version!==1||c.mount!=='level-root'||!finiteIn(c.heightMetres,.05,.3)||
    (c.rateHz!==5&&c.rateHz!==10&&c.rateHz!==25)||!finiteIn(c.rangeMetres,.25,10)||!isLidarResolution(c.rays)||
    !finiteIn(c.seed,0,0xffffffff)||!Number.isInteger(c.seed)||!finiteIn(c.noiseHalfWidthMetres,0,.05)||
    !finiteIn(c.dropoutProbability,0,1)||!finiteIn(c.latencySeconds,0,.5)){
    throw Error('Invalid level virtual LiDAR configuration.');
  }
  const {version,mount,heightMetres,rateHz,rangeMetres,rays,seed,noiseHalfWidthMetres,dropoutProbability,latencySeconds}=c;
  return {version,mount,heightMetres,rateHz,rangeMetres,rays,seed,noiseHalfWidthMetres,dropoutProbability,latencySeconds};
}

type Observation={ranges:(number|null)[];maxRange:number};
export type TimedLidarObservation<T extends Observation>=T&{
  ranges:(number|null)[];missingRays:number[];captureTimeSeconds:number;deliveryTimeSeconds:number;lidarConfig:VirtualLidarConfig;
};

/** Steps in simulation time. Missing hits are distinct from valid max-range misses. */
export class VirtualLidar<T extends Observation> {
  readonly config:VirtualLidarConfig;
  private readonly noise:()=>number;
  private readonly dropout:()=>number;
  private lastCapture=-Infinity;
  private lastTime=-Infinity;
  private readonly queue:TimedLidarObservation<T>[]=[];

  constructor(config:unknown){
    this.config=readVirtualLidarConfig(config);
    this.noise=seededRandom(this.config.seed^0x9e3779b9);
    this.dropout=seededRandom(this.config.seed^0x85ebca6b);
  }

  advance(time:number,sample:()=>T,enabled=true):TimedLidarObservation<T>[] {
    if(!Number.isFinite(time)||time<0||time<this.lastTime)throw Error('Invalid virtual LiDAR simulation time.');
    this.lastTime=time;
    if(enabled&&time-this.lastCapture>=1/this.config.rateHz-1e-9){
      const observation=sample();
      if(observation.ranges.length!==this.config.rays||observation.maxRange!==this.config.rangeMetres)throw Error('Virtual LiDAR geometry differs from its configuration.');
      const missingRays:number[]=[];
      const ranges=observation.ranges.map((range,i)=>{
        if(range===null)return null;
        const noise=(2*this.noise()-1)*this.config.noiseHalfWidthMetres;
        if(this.dropout()<this.config.dropoutProbability){missingRays.push(i);return null;}
        return Math.max(.005,Math.min(observation.maxRange,range+noise));
      });
      this.queue.push({...observation,ranges,missingRays,lidarConfig:this.config,
        captureTimeSeconds:time,deliveryTimeSeconds:time+this.config.latencySeconds});
      this.lastCapture=time;
    }
    const delivered:TimedLidarObservation<T>[]=[];
    while(this.queue.length&&this.queue[0].deliveryTimeSeconds<=time+1e-9){
      delivered.push({...this.queue.shift()!,deliveryTimeSeconds:time});
    }
    return delivered;
  }
}
