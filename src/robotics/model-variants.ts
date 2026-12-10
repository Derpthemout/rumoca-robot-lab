import type {ModelVariant} from './coupled';
import {seededRandom} from './seeded-random';

/** Roadmap A4 ranges: mass ±10%, sole-floor friction ±30%, servo stiffness and force limit ±15%. */
export const VARIANT_RANGES={massScale:[.9,1.1],frictionScale:[.7,1.3],stiffnessScale:[.85,1.15],forceScale:[.85,1.15]} as const;
type Key=keyof typeof VARIANT_RANGES;
const keys=Object.keys(VARIANT_RANGES) as Key[];

/** Frozen A4 set: the 16 corners of the ranges, then 16 seeded uniform draws (seeds 4,000,000 onward). */
export function frozenVariantSet():(ModelVariant&{id:string})[]{
  const corners=Array.from({length:16},(_,c)=>({id:'corner-'+c,...Object.fromEntries(keys.map((k,b)=>[k,VARIANT_RANGES[k][(c>>b)&1]])) as unknown as ModelVariant}));
  const random=Array.from({length:16},(_,i)=>{
    const r=seededRandom(4_000_000+i);
    return {id:'random-'+i,...Object.fromEntries(keys.map(k=>[k,VARIANT_RANGES[k][0]+(VARIANT_RANGES[k][1]-VARIANT_RANGES[k][0])*r()])) as unknown as ModelVariant};
  });
  return [...corners,...random];
}
