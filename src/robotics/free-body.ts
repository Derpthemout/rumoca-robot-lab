import type {WasmSimulationSession} from '@cognipilot/rumoca';
import type {Vec3} from './model';
import type {RobotCompiler} from './motion';
export interface FreeBodyInitial {position:Vec3;quaternion?:[number,number,number,number];angularVelocity?:Vec3;velocity?:Vec3;balanceEnabled?:boolean}
export interface FreeBodyState {
 time:number;x:number;y:number;z:number;vx:number;vy:number;vz:number;
 leftN:number;rightN:number;fx:number;fy:number;
 quaternion:[number,number,number,number];angularVelocity:Vec3;rotation:number[];torque:Vec3;
 contacts:{position:Vec3;force:Vec3}[];
}
export const FREE_BODY_PARAMETERS=Object.freeze({mass:.6,inertia:.0025,stiffnessPerCorner:375,dampingPerCorner:5,friction:.6,halfLength:.03,halfWidth:.018});
const finiteVector=(v:unknown,n:number):v is number[]=>Array.isArray(v)&&v.length===n&&v.every(x=>typeof x==='number'&&Number.isFinite(x));
function validateFeet(feet:Vec3[]){if(!Array.isArray(feet)||feet.length!==2||!feet.every(p=>finiteVector(p,3)))throw Error('Require two finite body-local foot vectors');}
function initialState(initial:FreeBodyInitial){
 if(!finiteVector(initial?.position,3))throw Error('Invalid COM position');
 const quaternion=initial.quaternion??[1,0,0,0],angularVelocity=initial.angularVelocity??[0,0,0],velocity=initial.velocity??[0,0,0];
 if(!finiteVector(quaternion,4)||Math.hypot(...quaternion)<1e-9||!finiteVector(angularVelocity,3)||!finiteVector(velocity,3))throw Error('Invalid body orientation or velocity');
 const length=Math.hypot(...quaternion);return {...initial,quaternion:quaternion.map(v=>v/length),angularVelocity,velocity};
}
/** Free isotropic rigid body, with an externally prescribed body-local foot geometry.
 * A four-corner foot patch rotates with the body (individual sole articulation is not modeled).
 * All applied torques are contact lever-arm cross force. There is no upright spring or clamp.
 * The target-XY controller requests bounded contact traction; it cannot act in flight.
 * Optional active balance redistributes the measured total normal force across penetrating
 * corners toward a requested center of pressure. It cannot pull on ground or act in flight,
 * and is a reduced active-contact allocator, not a solved joint-actuator controller. */
export function freeBodySource(initial:FreeBodyInitial){
 const state=initialState(initial),p=FREE_BODY_PARAMETERS;
 const decl:string[]=[],eq:string[]=[];
 ['x','y','z'].forEach((k,i)=>decl.push(`output Real ${k}(start=${state.position[i]},fixed=true);`,`output Real v${k}(start=${state.velocity[i]},fixed=true);`));
 ['qw','qx','qy','qz'].forEach((k,i)=>decl.push(`output Real ${k}(start=${state.quaternion[i]},fixed=true);`));
 ['wx','wy','wz'].forEach((k,i)=>decl.push(`output Real ${k}(start=${state.angularVelocity[i]},fixed=true);`));
 decl.push('input Real balanceEnabled;','Real rawTotal; Real meanX; Real meanY; Real covXX; Real covYY; Real covXY; Real det; Real wantX; Real wantY; Real gradX; Real gradY; Real weightTotal;','input Real targetX;','input Real targetY;','Real qnorm;','Real w; Real a; Real b; Real c;','output Real r[3,3];','Real requestX; Real requestY;','output Real leftN; output Real rightN; output Real fx; output Real fy;','output Real tx; output Real ty; output Real tz;','Real totalN;');
 for(let foot=0;foot<2;foot++)for(let axis=0;axis<3;axis++)decl.push(`input Real foot${foot}_${axis};`,`input Real footV${foot}_${axis};`);
 eq.push('der(x)=vx; der(y)=vy; der(z)=vz;',
 'der(qw)=(-wx*qx-wy*qy-wz*qz)/2;',
 'der(qx)=(wx*qw+wy*qz-wz*qy)/2;',
 'der(qy)=(-wx*qz+wy*qw+wz*qx)/2;',
 'der(qz)=(wx*qy-wy*qx+wz*qw)/2;',
 'qnorm=sqrt(qw*qw+qx*qx+qy*qy+qz*qz);','w=qw/qnorm; a=qx/qnorm; b=qy/qnorm; c=qz/qnorm;',
 'r[1,1]=1-2*(b*b+c*c); r[1,2]=2*(a*b-w*c); r[1,3]=2*(a*c+w*b);',
 'r[2,1]=2*(a*b+w*c); r[2,2]=1-2*(a*a+c*c); r[2,3]=2*(b*c-w*a);',
 'r[3,1]=2*(a*c-w*b); r[3,2]=2*(b*c+w*a); r[3,3]=1-2*(a*a+b*b);',
 `requestX=${p.mass}*(40*(targetX-x)-12*vx); requestY=${p.mass}*(40*(targetY-y)-12*vy);`);
 for(let i=0;i<8;i++){
  const foot=Math.floor(i/4),corner=i%4,offset=[corner%2===0?-p.halfLength:p.halfLength,corner<2?-p.halfWidth:p.halfWidth,0];
  for(const name of ['rx','ry','rz','ux','uy','uz','nx','ny','scale','rawN','weight'])decl.push(`Real ${name}${i};`);
  for(const name of ['px','py','pz','fx','fy','fz'])decl.push(`output Real ${name}${i};`);
  for(let axis=0;axis<3;axis++)eq.push(`r${'xyz'[axis]}${i} = `+[0,1,2].map(k=>`r[${axis+1},${k+1}]*(foot${foot}_${k}+(${offset[k]}))`).join('+')+';');
  eq.push(`px${i}=x+rx${i}; py${i}=y+ry${i}; pz${i}=z+rz${i};`,
   `ux${i}=vx+wy*rz${i}-wz*ry${i}+r[1,1]*footV${foot}_0+r[1,2]*footV${foot}_1+r[1,3]*footV${foot}_2;`,
   `uy${i}=vy+wz*rx${i}-wx*rz${i}+r[2,1]*footV${foot}_0+r[2,2]*footV${foot}_1+r[2,3]*footV${foot}_2;`,
   `uz${i}=vz+wx*ry${i}-wy*rx${i}+r[3,1]*footV${foot}_0+r[3,2]*footV${foot}_1+r[3,3]*footV${foot}_2;`,
   `rawN${i}=if pz${i}<0 then max(0,-${p.stiffnessPerCorner}*pz${i}-${p.dampingPerCorner}*uz${i}) else 0;`,
   `weight${i}=max(0,rawN${i}*(1+gradX*(rx${i}-meanX)+gradY*(ry${i}-meanY)));`,
   `fz${i}=if balanceEnabled>0.5 then rawTotal*weight${i}/max(0.000000001,weightTotal) else rawN${i};`,
   `nx${i}=requestX*fz${i}/max(0.000001,totalN)-2*ux${i}; ny${i}=requestY*fz${i}/max(0.000001,totalN)-2*uy${i};`,
   `scale${i}=min(1,${p.friction}*fz${i}/max(0.000001,sqrt(nx${i}*nx${i}+ny${i}*ny${i})));`,
   `fx${i}=scale${i}*nx${i}; fy${i}=scale${i}*ny${i};`);
 }
 const sum=(term:(i:number)=>string,indices=[0,1,2,3,4,5,6,7])=>indices.map(term).join('+');
 eq.push(`rawTotal=${sum(i=>`rawN${i}`)}; weightTotal=${sum(i=>`weight${i}`)};`,
 `meanX=(${sum(i=>`rx${i}*rawN${i}`)})/max(0.000000001,rawTotal); meanY=(${sum(i=>`ry${i}*rawN${i}`)})/max(0.000000001,rawTotal);`,
 `covXX=(${sum(i=>`rawN${i}*(rx${i}-meanX)^2`)})/max(0.000000001,rawTotal)+0.0000001;`,
 `covYY=(${sum(i=>`rawN${i}*(ry${i}-meanY)^2`)})/max(0.000000001,rawTotal)+0.0000001;`,
 `covXY=(${sum(i=>`rawN${i}*(rx${i}-meanX)*(ry${i}-meanY)`)})/max(0.000000001,rawTotal); det=covXX*covYY-covXY*covXY;`,
 'wantX=(0.8*r[1,3]+0.08*wy-z*requestX)/max(0.000001,rawTotal);',
 'wantY=(0.8*r[2,3]-0.08*wx-z*requestY)/max(0.000001,rawTotal);',
 'gradX=(covYY*(wantX-meanX)-covXY*(wantY-meanY))/max(0.00000000000001,det);',
 'gradY=(covXX*(wantY-meanY)-covXY*(wantX-meanX))/max(0.00000000000001,det);',
 `leftN=${sum(i=>`fz${i}`,[0,1,2,3])}; rightN=${sum(i=>`fz${i}`,[4,5,6,7])}; totalN=leftN+rightN;`,
 `fx=${sum(i=>`fx${i}`)}; fy=${sum(i=>`fy${i}`)};`,
 `tx=${sum(i=>`(ry${i}*fz${i}-rz${i}*fy${i})`)};`,
 `ty=${sum(i=>`(rz${i}*fx${i}-rx${i}*fz${i})`)};`,
 `tz=${sum(i=>`(rx${i}*fy${i}-ry${i}*fx${i})`)};`,
 `${p.mass}*der(vx)=fx; ${p.mass}*der(vy)=fy; ${p.mass}*der(vz)=totalN-${p.mass}*9.81;`,
 `${p.inertia}*der(wx)=tx; ${p.inertia}*der(wy)=ty; ${p.inertia}*der(wz)=tz;`);
 return `model FreeBodyContact\n${decl.join('\n')}\nequation\n${eq.join('\n')}\nend FreeBodyContact;`;
}
export class FreeBodyContact {
 readonly source:string;private session:WasmSimulationSession;private balanceEnabled=false;
 constructor(compiler:RobotCompiler,initial:FreeBodyInitial,feet:Vec3[]){
  validateFeet(feet);this.balanceEnabled=initial.balanceEnabled??false;const state=initialState(initial);this.source=freeBodySource(initial);
  this.session=compiler.WasmSimulationSession.withInteractiveOptions(this.source,'FreeBodyContact',.00025,'rk-like',1e-9,1e-7,JSON.stringify(this.inputs(feet,[[0,0,0],[0,0,0]],[state.position[0],state.position[1]])));
  try{this.snapshot();}catch(error){this.session.free();throw error;}
 }
 private inputs(feet:Vec3[],velocities:Vec3[],target:[number,number]){return feet.flatMap((p,i)=>p.flatMap((v,k)=>[[`foot${i}_${k}`,v],[`footV${i}_${k}`,velocities[i][k]]])).concat([['targetX',target[0]],['targetY',target[1]],['balanceEnabled',this.balanceEnabled?1:0]]);}
 step(feet:Vec3[],velocities:Vec3[],targetXY:[number,number],dt=.005){
  validateFeet(feet);validateFeet(velocities);if(!finiteVector(targetXY,2)||!Number.isFinite(dt)||dt<=0||dt>.02)throw Error('Invalid free-body input or step');
  this.session.set_inputs(JSON.stringify(this.inputs(feet,velocities,targetXY)));this.session.advance_to(Math.round((this.session.time()+dt)*1e12)/1e12);return this.snapshot();
 }
 snapshot():FreeBodyState{
  const {time,values:v}=JSON.parse(this.session.state_json());
  const read=(k:string)=>{if(typeof v[k]!=='number'||!Number.isFinite(v[k]))throw Error(`Invalid free-body output ${k}`);return v[k];};
  if(!Number.isFinite(time))throw Error('Invalid free-body time');
  const q=['qw','qx','qy','qz'].map(read),length=Math.hypot(...q);if(length<1e-9)throw Error('Invalid free-body quaternion');
  return {time,x:read('x'),y:read('y'),z:read('z'),vx:read('vx'),vy:read('vy'),vz:read('vz'),leftN:read('leftN'),rightN:read('rightN'),fx:read('fx'),fy:read('fy'),quaternion:q.map(v=>v/length) as [number,number,number,number],angularVelocity:['wx','wy','wz'].map(read) as Vec3,rotation:[1,2,3].flatMap(r=>[1,2,3].map(c=>read(`r[${r},${c}]`))),torque:['tx','ty','tz'].map(read) as Vec3,contacts:Array.from({length:8},(_,i)=>({position:['px','py','pz'].map(k=>read(k+i)) as Vec3,force:['fx','fy','fz'].map(k=>read(k+i)) as Vec3}))};
 }
 free(){this.session.free();}
}
