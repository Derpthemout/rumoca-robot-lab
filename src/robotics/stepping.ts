import type {StraightRoute} from './route';
import {FreeBodyContact,type FreeBodyState} from './free-body';
import {worldFrame,bodyTarget} from './body-frames';
import {RobotRuntime,type RobotCompiler,type RobotSnapshot} from './motion';
import {chain,type RobotProfile,type Vec3} from './model';
export interface SteppingState {robot:RobotSnapshot;base:FreeBodyState;phase:string;steps:number;totalSteps:number;routeError:number|null;supportMargin:number;feet:Vec3[];desiredFeet:Vec3[];ikError:number;done:boolean}
/** Reduced-order centroidal contact experiment. Orientation follows contact torques without an upright constraint.
 * Joint servos and the contact body are co-simulated at 20 ms, not coupled multibody dynamics. */
export class SteppingExperiment {
 readonly runtime:RobotRuntime;readonly contact:FreeBodyContact;
 private sites=['left_foot','right_foot'];private indices:number[];private footTargets:Vec3[];private previous:Vec3[];
 private initialBodyXY:[number,number]=[0,0];private pivot:Vec3=[0,0,0];private nominalZ=0;private phase='settle';private phaseTime=0;private steps=0;private swing=0;private start:Vec3=[0,0,0];private last:SteppingState;private fault=false;
 constructor(compiler:RobotCompiler,profile:RobotProfile,readonly route?:StraightRoute,readonly initialRoll=0,readonly standing=false,readonly balanceEnabled=true){
  if(!Number.isFinite(initialRoll)||Math.abs(initialRoll)>30*Math.PI/180)throw Error("Initial roll must be within ±30 degrees");
  if(!this.sites.every(name=>profile.sites.some(s=>s.name===name)))throw Error('Stepping requires left_foot and right_foot sites');
  this.runtime=new RobotRuntime(compiler,profile);let initial=this.runtime.snapshot();this.indices=this.sites.map(name=>profile.links.length+profile.sites.findIndex(s=>s.name===name));
    // Begin from a modest crouch and narrower stance, within the imported joint limits.
  for(let i=0;i<2;i++){const p=initial.frames[this.indices[i]].position;const target:Vec3=[p[0],p[1]+(i===0?-.015:.015),p[2]+.012];const solved=this.runtime.solve(this.sites[i],target,false);if(solved.solution.error>.002){this.runtime.free();throw Error('Profile cannot reach the initial crouched stance');}initial=this.runtime.snapshot();}
  this.previous=this.indices.map(i=>initial.frames[i].position.slice() as Vec3);this.footTargets=this.previous.map(p=>[p[0],p[1],0]);
    const initialXY:[number,number]=this.route?[this.route.start[0]-(this.previous[0][0]+this.previous[1][0])/2,this.route.start[1]-(this.previous[0][1]+this.previous[1][1])/2]:[0,0];
  this.initialBodyXY=initialXY;this.footTargets=this.footTargets.map(p=>[p[0]+initialXY[0],p[1]+initialXY[1],p[2]]);
  this.pivot=[(this.previous[0][0]+this.previous[1][0])/2,(this.previous[0][1]+this.previous[1][1])/2,initial.frames[profile.links.findIndex(l=>l.parent===null)].position[2]];
  this.nominalZ=this.pivot[2]-Math.min(...this.previous.map(p=>p[2]));
  try{this.contact=new FreeBodyContact(compiler,{position:[initialXY[0]+this.pivot[0],initialXY[1]+this.pivot[1],this.nominalZ+.01],quaternion:[Math.cos(initialRoll/2),Math.sin(initialRoll/2),0,0],balanceEnabled:this.balanceEnabled},this.previous.map(p=>p.map((v,i)=>v-this.pivot[i]) as Vec3));}catch(error){this.runtime.free();throw error;}
  this.initialBodyXY=[initialXY[0]+this.pivot[0],initialXY[1]+this.pivot[1]];
  this.last=this.makeState(initial,this.contact.snapshot(),0);this.start=this.footTargets[0].slice() as Vec3;
 }
 private makeState(robot:RobotSnapshot,base:FreeBodyState,ikError:number):SteppingState{
  const frames=robot.frames.map(f=>worldFrame(f,base,this.pivot)),feet=this.indices.map(i=>frames[i].position);
  const active=base.contacts.filter(c=>c.force[2]>.05).map(c=>c.position);
  const margin=active.length?Math.min(base.x-Math.min(...active.map(p=>p[0])),Math.max(...active.map(p=>p[0]))-base.x,base.y-Math.min(...active.map(p=>p[1])),Math.max(...active.map(p=>p[1]))-base.y):-1;
  return {robot:{...robot,frames},base,feet,desiredFeet:this.footTargets.map(p=>p.slice() as Vec3),phase:this.phase,steps:this.steps,totalSteps:this.standing?0:this.route?.steps??4,routeError:this.route?Math.hypot((feet[0][0]+feet[1][0])/2-this.route.goal[0],(feet[0][1]+feet[1][1])/2-this.route.goal[1]):null,supportMargin:margin,ikError,done:['complete','fallen','controller-stop'].includes(this.phase)};
 }
 snapshot(){return this.last;}
 step():SteppingState{
  if(this.fault)throw Error('Stepping faulted; reset experiment');if(this.last.done)return this.last;
  try{return this.advance();}catch(error){this.fault=true;throw error;}
 }
 private advanceStand(){
  let robot=this.runtime.snapshot(),base=this.contact.snapshot();
  for(let i=0;i<4;i++){robot=this.runtime.step(.005);const feet=this.indices.map(k=>robot.frames[k].position);const velocity=feet.map((p,j)=>p.map((v,k)=>(v-this.previous[j][k])/.005) as Vec3);base=this.contact.step(feet.map(p=>p.map((v,k)=>v-this.pivot[k]) as Vec3),velocity,this.initialBodyXY,.005);this.previous=feet.map(p=>p.slice() as Vec3);if(base.rotation[8]<Math.cos(Math.PI/4)||base.z<.035){this.phase='fallen';break;}}
  if(this.phase!=='fallen')this.phase=base.time>=2?'complete':'balance-test';
  this.last=this.makeState(robot,base,0);return this.last;
 }
 private advance(){
  if(this.standing)return this.advanceStand();
  const dt=.02;this.phaseTime+=dt;const base=this.contact.snapshot();let error=0;
  const support=1-this.swing;
  const target: [number,number]=this.route&&this.phase==='settle'?this.initialBodyXY:this.phase==='settle'||this.phase==='complete'?[(this.footTargets[0][0]+this.footTargets[1][0])/2,(this.footTargets[0][1]+this.footTargets[1][1])/2]:[this.footTargets[support][0],this.footTargets[support][1]-(support===0?1:-1)*.016];
  if(this.phase==='swing'){
   const t=Math.min(1,this.phaseTime/1.2),smooth=t*t*(3-2*t);
   this.footTargets[this.swing]=[this.start[0]+(this.route?.stride??.015)*smooth,this.start[1],.012*Math.sin(Math.PI*t)**2];
   if(t>=1){this.phase='touchdown';this.phaseTime=0;}
  }
  if(this.phase!=='settle'){
   const total=Math.max(1,Math.min(10,.6*(9.81+30*(this.nominalZ-base.z)-8*base.vz)));
   const swingWeight=this.phase==='swing'?0:this.phase==='touchdown'?.5:.5*(1-Math.min(1,this.phaseTime/.8));
   this.footTargets[support][2]=-total*(1-swingWeight)/1500;
   if(this.phase!=='swing')this.footTargets[this.swing][2]=-total*swingWeight/1500;
   const command=this.runtime.snapshot().q.slice();
   this.sites.forEach((name,i)=>{const p=this.footTargets[i],solution=this.runtime.solve(name,bodyTarget(p,base,this.pivot)).solution;error=Math.max(error,solution.error);for(const j of chain(this.runtime.profile,name))command[j]=solution.q[j];});
   if(error>.005){this.phase='controller-stop';this.last=this.makeState(this.runtime.snapshot(),base,error);return this.last;}this.runtime.setCommand(command);
  }
  let robot=this.runtime.snapshot(),next=base;
  for(let sub=0;sub<4;sub++){
   robot=this.runtime.step(.005);const local=this.indices.map(i=>robot.frames[i].position);
   const velocities=local.map((p,i)=>p.map((v,k)=>(v-this.previous[i][k])/.005) as Vec3);
   next=this.contact.step(local.map(p=>p.map((v,k)=>v-this.pivot[k]) as Vec3),velocities,target,.005);this.previous=local.map(p=>p.slice() as Vec3);
   if(next.rotation[8]<Math.cos(Math.PI/4)||next.z<.035||Math.abs(next.vz)>1){this.phase='fallen';this.last=this.makeState(robot,next,error);return this.last;}
  }
  if(this.phase==='settle'&&this.phaseTime>=1){this.phase='shift';this.phaseTime=0;}
  else if(this.phase==='shift'){
   const foot=worldFrame(robot.frames[this.indices[support]],next,this.pivot).position,normal=support===0?next.leftN:next.rightN;
   if(this.phaseTime>.8&&next.rotation[8]>Math.cos(.12)&&Math.hypot(...next.angularVelocity)<.2&&normal>.3&&Math.abs(next.x-foot[0])<.027&&Math.abs(next.y-foot[1])<.0175){this.phase='swing';this.phaseTime=0;this.start=this.footTargets[this.swing].slice() as Vec3;}
   else if(this.phaseTime>4)throw Error('Support transfer timed out; foot was not lifted');
  }else if(this.phase==='touchdown'){
   const normal=this.swing===0?next.leftN:next.rightN;
   if(this.phaseTime>.3&&normal>.3){this.steps++;this.swing=1-this.swing;this.phase=this.steps>=(this.route?.steps??4)?'complete':'shift';this.phaseTime=0;}
   else if(this.phaseTime>3)throw Error('Touchdown timed out');
  }
    this.last=this.makeState(robot,next,error);
  if(this.route){const mid=[(this.last.feet[0][0]+this.last.feet[1][0])/2,(this.last.feet[0][1]+this.last.feet[1][1])/2];if(Math.abs(mid[1]-this.route.start[1])>.02||mid[0]<this.route.start[0]-.02||mid[0]>this.route.goal[0]+.02)throw Error('Route tracking left its allowed corridor');if(this.last.done&&this.last.routeError!>.005)throw Error('Route ended outside the 5 mm goal tolerance');}
  return this.last;
 }
 free(){this.runtime.free();this.contact.free();}
}
