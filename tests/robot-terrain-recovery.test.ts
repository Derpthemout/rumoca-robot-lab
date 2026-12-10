// Roadmap A5: standing and stepping recovery on each declared terrain, on frozen seeds 1,000,000–1,000,099.
// The criteria were declared in docs/plans/robot-lab-roadmap.md before the first frozen run. Full mode only
// (`npm run test:robot:full`); UPDATE_A5_FIXTURE=1 rewrites docs/evidence/terrain/a5-<terrain>.json, and
// A5_TERRAIN=<name> limits a run to one terrain. tests/robot-terrain.test.ts checks one seed in the fast suite.
import {readFileSync,writeFileSync} from 'node:fs';
import createMuJoCo from '@mujoco/mujoco';
import {env,InferenceSession,Tensor} from 'onnxruntime-web';
import init,* as rumoca from '@cognipilot/rumoca';
import {afterAll,beforeAll,expect,it} from 'vitest';
import {CoupledMicroduck,meshFiles} from '../src/robotics/coupled';
import {validateProfile} from '../src/robotics/model';
import {RobotRuntime} from '../src/robotics/motion';
import {edgePushForSeed,RecoveryEnvironment} from '../src/robotics/recovery-environment';
import {solveSlopeStance} from '../src/robotics/slope-stance';
import {standingPose} from '../src/robotics/standing';
import {NEAR_STEP_TERRAINS,TERRAINS,type Terrain} from '../src/robotics/terrain';
import {REFERENCE_POLICY_PATH} from '../src/robotics/walking';

const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_A5_FIXTURE;
const SEEDS=Array.from({length:100},(_,i)=>1_000_000+i);
const profile=validateProfile(JSON.parse(readFileSync('public/robots/microduck.json','utf8').replace(/^﻿/,'')));
const xml=readFileSync('public/robots/microduck-walk.xml','utf8');
const meshes=new Map(meshFiles(xml).map(name=>[name,readFileSync('public/robots/microduck-meshes/'+name)]));
let runtime:RobotRuntime,engine:Awaited<ReturnType<typeof createMuJoCo>>,session:InferenceSession;
const gait=async(x:Float32Array)=>(await session.run({[session.inputNames[0]]:new Tensor('float32',x,[1,61])}))[session.outputNames[0]].data as Float32Array;

beforeAll(async()=>{
  if(!FULL)return;
  await init({module_or_path:readFileSync(new URL('./rumoca_bind_wasm_bg.wasm',import.meta.resolve('@cognipilot/rumoca')))});
  runtime=new RobotRuntime(rumoca,profile);engine=await createMuJoCo();env.wasm.numThreads=1;
  session=await InferenceSession.create(new Uint8Array(readFileSync('public/'+REFERENCE_POLICY_PATH)),{executionProviders:['wasm']});
},60000);
afterAll(async()=>{runtime?.free();await session?.release();});

const round=(v:number,d=6)=>+v.toFixed(d);
const TERRAIN_SET:[string,Terrain][]=[...['slope-up-5','slope-down-5','slope-side-5'].map(n=>[n,TERRAINS[n]] as [string,Terrain]),...Object.entries(NEAR_STEP_TERRAINS)];

// Seed 1,000,006 on the side slope (0.324 m/s at 186°, nearly straight backward) falls with two steps past a
// joint limit: 99/100 succeed, but the declared bar is 0 limit-violation episodes. See the validation notes.
const KNOWN_MISSES:Record<string,string[]>={'slope-side-5':['hand-back limit-violation episodes']};

for(const [name,terrain] of TERRAIN_SET){
  const skip=!FULL||(!!process.env.A5_TERRAIN&&process.env.A5_TERRAIN!==name);
  it.skipIf(skip)(`meets the declared A5 criteria on ${name}`,async()=>{
    const slope=terrain.kind==='slope'?solveSlopeStance(profile,q=>runtime.framesFor(q),terrain):null;
    const q=slope?slope.solution.q:standingPose(profile),attitude=slope?'level' as const:'surface' as const;
    const preview=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
    const hold=preview.staticHoldTorques(q,1,attitude);preview.free();
    const sim=CoupledMicroduck.create(engine,profile,xml,meshes,false,terrain);
    try {
      const environment=new RecoveryEnvironment(sim,profile,hold.torques,slope?{pose:q,attitude}:undefined);
      const pushFor=terrain.kind==='step'?(seed:number)=>edgePushForSeed(seed,terrain.headingDeg*Math.PI/180):()=>undefined;
      let crossed=false,endPast=false;
      environment.recorder=state=>{
        if(state.time===0)crossed=false;
        const past=sim.solesPastEdge();endPast=past[0]||past[1];if(endPast)crossed=true;
      };
      const still={speed:0,headingRad:0};
      const standing=await environment.run(0,undefined,still),trigger=await environment.runStepping(0,gait,still);
      const stance=[],handBack=[];
      for(const seed of SEEDS){
        const o=await environment.run(seed,undefined,pushFor(seed));
        stance.push({seed,success:o.success,fallen:o.fallen,limitViolationSteps:o.limitViolationSteps,crossed});
        const h=await environment.runSteppingHandBack(seed,gait,pushFor(seed));
        handBack.push({seed,push:{speed:round(h.push.speed),headingDeg:round(h.push.headingRad*180/Math.PI,3)},success:h.success,fallen:h.fallen,
          limitViolationSteps:h.limitViolationSteps,finalTiltDeg:round(h.finalTiltDeg,4),switchedAtSeconds:h.stepping.switchedAtSeconds,
          handedBackAtSeconds:h.handBack!.handedBackAtSeconds,driftMetres:round(h.handBack!.driftMetres),
          finalJointErrorRad:round(h.handBack!.finalJointErrorRad),crossed,endPast});
      }
      const count=<T,>(l:T[],f:(o:T)=>boolean)=>l.filter(f).length;
      const summary={
        standing:{success:standing.success,fallen:standing.fallen,triggerSeconds:trigger.stepping.switchedAtSeconds},
        stance:{success:count(stance,o=>o.success),falls:count(stance,o=>o.fallen),limitViolationEpisodes:count(stance,o=>o.limitViolationSteps>0),crossed:count(stance,o=>o.crossed)},
        handBack:{success:count(handBack,o=>o.success),falls:count(handBack,o=>o.fallen),limitViolationEpisodes:count(handBack,o=>o.limitViolationSteps>0),
          stepped:count(handBack,o=>o.switchedAtSeconds!==null),handedBack:count(handBack,o=>o.handedBackAtSeconds!==null),
          crossed:count(handBack,o=>o.crossed),endPast:count(handBack,o=>o.endPast),
          maxDriftMetres:Math.max(...handBack.map(o=>o.driftMetres)),maxFinalJointErrorRad:Math.max(...handBack.map(o=>o.finalJointErrorRad)),
          maxFinalTiltDeg:Math.max(...handBack.filter(o=>!o.fallen).map(o=>o.finalTiltDeg))},
      };
      const record={format:'microduck-terrain-recovery',version:1,terrain:name,definition:terrain,seeds:[SEEDS[0],SEEDS.length],
        pushes:terrain.kind==='step'?'edgePushForSeed (contract speed, heading within ±45° of the edge normal)':'pushForSeed (contract)',
        standingPose:slope?{kind:'A5a level-trunk slope stance',offset:slope.offset}:{kind:'flat standing pose'},summary,handBack,stanceOnly:stance};
      const file=`docs/evidence/terrain/a5-${name}.json`;
      if(process.env.UPDATE_A5_FIXTURE)writeFileSync(file,JSON.stringify(record,null,1)+'\n');
      console.log(name,JSON.stringify(summary));
      expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(file,'utf8')));
      // Declared criteria. A miss is kept as a named known failure rather than loosened: the list must match exactly,
      // so this turns red if another criterion fails or if a known failure starts passing.
      const missed=[
        ...(summary.standing.success?[]:['standing']),
        ...(summary.standing.triggerSeconds===null?[]:['trigger fired without a push']),
        ...(summary.handBack.success>=95?[]:['hand-back success below 95/100']),
        ...(summary.handBack.limitViolationEpisodes===0?[]:['hand-back limit-violation episodes']),
        ...(terrain.kind!=='step'||summary.handBack.crossed>=30?[]:['fewer than 30 episodes crossed the edge']),
      ];
      expect(missed).toEqual(KNOWN_MISSES[name]??[]);
    } finally {sim.free();}
  },1800000);
}
