/**
 * Roadmap A5 terrains for the coupled Microduck. A slope tilts the whole floor about the origin; a step adds
 * a raised slab whose edge lies `edgeMetres` from the origin along `headingDeg`. With `robotOn: 'lower'` the
 * slab lies beyond the edge (a step up ahead); with `'upper'` the robot starts on the slab (a step down ahead).
 */
export type Terrain =
  | {kind:'flat'}
  | {kind:'slope';pitchDeg:number;rollDeg:number}
  | {kind:'step';heightMetres:number;edgeMetres:number;headingDeg:number;robotOn:'lower'|'upper'};

export const FLAT:Terrain={kind:'flat'};

/** Declared terrains: slopes of ±5° and 1 cm steps up and down, edges 6 cm from the start. */
export const TERRAINS:Readonly<Record<string,Terrain>>={
  'slope-up-5':{kind:'slope',pitchDeg:5,rollDeg:0},
  'slope-down-5':{kind:'slope',pitchDeg:-5,rollDeg:0},
  'slope-side-5':{kind:'slope',pitchDeg:0,rollDeg:5},
  'step-up-1cm':{kind:'step',heightMetres:.01,edgeMetres:.06,headingDeg:0,robotOn:'lower'},
  'step-down-1cm':{kind:'step',heightMetres:.01,edgeMetres:.06,headingDeg:0,robotOn:'upper'},
};

/**
 * Roadmap A5 step terrains with the edge 4.3 cm ahead, just past the toes, so that edge-directed pushes carry a
 * sole over it. The 6 cm steps in TERRAINS stay as declared for the development baseline.
 */
export const NEAR_STEP_TERRAINS:Readonly<Record<string,Terrain>>={
  'step-up-1cm-near':{kind:'step',heightMetres:.01,edgeMetres:.043,headingDeg:0,robotOn:'lower'},
  'step-down-1cm-near':{kind:'step',heightMetres:.01,edgeMetres:.043,headingDeg:0,robotOn:'upper'},
};

/** Every named terrain the lab offers: the declared terrains and the A5 near-edge steps. */
export const LAB_TERRAINS:Readonly<Record<string,Terrain>>={...TERRAINS,...NEAR_STEP_TERRAINS};

export function validateTerrain(t:Terrain){
  if(t.kind==='flat')return t;
  if(t.kind==='slope'){
    if(![t.pitchDeg,t.rollDeg].every(v=>Number.isFinite(v)&&Math.abs(v)<=10))throw Error('Slopes are limited to ±10°');
    return t;
  }
  if(t.kind==='step'){
    if(!(Number.isFinite(t.heightMetres)&&t.heightMetres>0&&t.heightMetres<=.03))throw Error('Steps are limited to 3 cm');
    if(!(Number.isFinite(t.edgeMetres)&&t.edgeMetres>=.04&&t.edgeMetres<=.5)||!Number.isFinite(t.headingDeg))throw Error('Invalid step edge');
    if(t.robotOn!=='lower'&&t.robotOn!=='upper')throw Error('Invalid step side');
    return t;
  }
  throw Error('Unknown terrain');
}

/** Floor rotation as a quaternion [w,x,y,z]: pitch about +y (positive raises +x... uphill toward +x), then roll about +x. */
export function slopeQuaternion(t:Terrain):[number,number,number,number]{
  if(t.kind!=='slope')return [1,0,0,0];
  // Uphill toward +x means the surface rises with x: a rotation of -pitch about +y.
  const p=-t.pitchDeg*Math.PI/360,r=t.rollDeg*Math.PI/360;
  const qy=[Math.cos(p),0,Math.sin(p),0],qx=[Math.cos(r),Math.sin(r),0,0];
  return multiply(qy,qx);
}

/** Unit normal of the ground surface the robot starts on. */
export function groundNormal(t:Terrain):[number,number,number]{
  const [w,x,y,z]=slopeQuaternion(t);
  return [2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)];
}

/** Height of the ground surface at (x, y). */
export function groundHeight(t:Terrain,x:number,y:number){
  if(t.kind==='slope'){const n=groundNormal(t);return -(n[0]*x+n[1]*y)/n[2];}
  if(t.kind==='step'){
    const h=t.headingDeg*Math.PI/180,along=x*Math.cos(h)+y*Math.sin(h);
    return (along>=t.edgeMetres)===(t.robotOn==='lower')?t.heightMetres:0;
  }
  return 0;
}

/** MJCF geoms for the terrain: the replacement floor (slope) or the added slab (step). */
export function terrainGeoms(t:Terrain,floor:{size:readonly number[];center:readonly number[]}){
  if(t.kind==='slope'){
    const q=slopeQuaternion(t),n=groundNormal(t),d=-floor.center[2];
    return {floor:'<geom name="lab_floor" type="box" size="'+floor.size.map(v=>v/2).join(' ')+'" pos="'+[-n[0]*d,-n[1]*d,-n[2]*d].join(' ')+
      '" quat="'+q.join(' ')+'" contype="1" conaffinity="7"/>',extra:''};
  }
  if(t.kind==='step'){
    const h=t.headingDeg*Math.PI/180,half=1,offset=t.robotOn==='lower'?t.edgeMetres+half:t.edgeMetres-half;
    return {floor:null,extra:'<geom name="lab_step" type="box" size="'+[half,half,t.heightMetres/2].join(' ')+'" pos="'+
      [offset*Math.cos(h),offset*Math.sin(h),t.heightMetres/2].join(' ')+'" euler="0 0 '+h+'" contype="1" conaffinity="7"/>'};
  }
  return {floor:null,extra:''};
}

function multiply(a:number[],b:number[]):[number,number,number,number]{
  return [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
    a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
}
export {multiply as multiplyQuaternion};
