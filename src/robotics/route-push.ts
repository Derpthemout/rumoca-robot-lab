import type {ScheduledPush} from './navigation';
import {seededRandom} from './seeded-random';

/** Roadmap C2 frozen route-plus-push set: push-recovery contract speeds, any heading, during the route. */
export const ROUTE_PUSH={format:'microduck-route-push',version:1,seedBase:5_000_000,count:50,
  atSeconds:[1,4],speedMetresPerSecond:[.1,.35]} as const;
export function routePushForSeed(seed:number):ScheduledPush{
  if(!Number.isInteger(seed)||seed<0||seed>0xffffffff)throw Error('Route push seeds are uint32 values');
  const r=seededRandom(seed),[t0,t1]=ROUTE_PUSH.atSeconds,[v0,v1]=ROUTE_PUSH.speedMetresPerSecond;
  return {atSeconds:t0+(t1-t0)*r(),speed:v0+(v1-v0)*r(),headingRad:2*Math.PI*r()};
}
