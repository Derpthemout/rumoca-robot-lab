// Roadmap B2: relocalization from the stored replay map after a seeded tracking loss.
// UPDATE_RELOCALIZATION_FIXTURE=1 rewrites the evaluation record.
import {readFileSync,writeFileSync} from 'node:fs';
import {expect,it} from 'vitest';
import {LOSS_POINTS,lossPoint,RELOCALIZATION,relocalizeAfterLoss,StoredMapLocalizer} from '../src/robotics/relocalization';

const traces=['wide-loop','tight-loop'] as const;
const read=(name:string)=>JSON.parse(readFileSync(`docs/evidence/loop-closure/${name}.json`,'utf8'));
/** Declared before the frozen loss points were run (development used seeds 7,000,000 onward). */
const ACCEPTANCE={maxErrorMetres:.05,maxErrorRadians:5*Math.PI/180,withinSeconds:1,minSuccessRate:.85,mirrorTraps:6} as const;
// Roadmap F2: `npm run test:robot` checks the first five loss points and two traps per trace against the record.
const FULL=import.meta.env.MODE==='full'||!!process.env.UPDATE_RELOCALIZATION_FIXTURE;
const mirror=(scan:{ranges:(number|null)[]})=>({...scan,ranges:[scan.ranges[0],...scan.ranges.slice(1).reverse()]});

it('rejects an empty stored map and a scan with too few returns',()=>{
  expect(()=>new StoredMapLocalizer([])).toThrow(/stored map/);
  const trace=read('tight-loop'),scan={...trace.sensors[0],ranges:trace.sensors[0].ranges.map(()=>null)};
  const localizer=new StoredMapLocalizer([{pose:{x:0,y:0,yaw:0},scan:trace.sensors[0]}]);
  expect(localizer.locate(scan)).toMatchObject({status:'tracking-lost',reason:expect.stringMatching(/few returns/)});
});

it('relocalizes frozen loss points within the declared error and time, and never reports a wrong pose',()=>{
  const runs=traces.map(name=>{
    const trace=read(name);
    const cases=Array.from({length:FULL?LOSS_POINTS.count:5},(_,i)=>{
      const seed=LOSS_POINTS.seedBase+i,{lostAt,gap}=lossPoint(seed,trace.sensors.length);
      const r=relocalizeAfterLoss(trace,lostAt,gap);
      const secondsPerAttempt=Math.max(...r.attempts.map(a=>a.locateSeconds)),buildSeconds=r.buildSeconds;
      return {seed,lostAt,gap,keyframes:r.keyframes,status:r.status,attempts:r.attempts.length,
        secondsAfterReturn:r.status==='relocalized'?r.attempts.at(-1)!.secondsAfterReturn:null,
        error:r.error,resumedFinalError:r.resumed?.finalError??null,resumeLoss:r.resumeLoss,
        reasons:r.attempts.filter(a=>a.reason).map(a=>a.reason),secondsPerAttempt,buildSeconds};
    });
    const traps=Array.from({length:FULL?ACCEPTANCE.mirrorTraps:2},(_,i)=>{
      const {lostAt,gap}=lossPoint(LOSS_POINTS.seedBase+100_000+i,trace.sensors.length);
      const r=relocalizeAfterLoss(trace,lostAt,gap,mirror as never);
      return {lostAt,gap,status:r.status,error:r.error};
    });
    return {name,cases,traps};
  });
  // Determinism: a rerun of one case reproduces it exactly.
  const again=relocalizeAfterLoss(read('wide-loop'),runs[0].cases[0].lostAt,runs[0].cases[0].gap);
  expect(again.status).toBe(runs[0].cases[0].status);expect(again.error).toEqual(runs[0].cases[0].error);
  const all=runs.flatMap(r=>r.cases);
  const relocalized=all.filter(c=>c.status==='relocalized');
  const wrong=relocalized.filter(c=>c.error!.metres>ACCEPTANCE.maxErrorMetres||c.error!.radians>ACCEPTANCE.maxErrorRadians);
  const inTime=relocalized.filter(c=>c.secondsAfterReturn!<=ACCEPTANCE.withinSeconds+1e-9&&!wrong.includes(c));
  const summary={lossPoints:all.length,relocalized:relocalized.length,wrongPoses:wrong.length,withinDeclared:inTime.length,
    successRate:inTime.length/all.length,trackingLost:all.length-relocalized.length,
    maxErrorMetres:Math.max(0,...relocalized.map(c=>c.error!.metres)),maxErrorRadians:Math.max(0,...relocalized.map(c=>c.error!.radians)),
    latestSecondsAfterReturn:Math.max(0,...relocalized.map(c=>c.secondsAfterReturn!)),
    resumedToEnd:relocalized.filter(c=>c.resumedFinalError!==null).length,
    mirrorTraps:runs.reduce((n,r)=>n+r.traps.length,0),mirrorRelocalized:runs.reduce((n,r)=>n+r.traps.filter(t=>t.status==='relocalized').length,0),
    maxSecondsPerAttempt:Math.max(...all.map(c=>c.secondsPerAttempt)),maxBuildSeconds:Math.max(...all.map(c=>c.buildSeconds))};
  // Wall-clock timing is machine dependent: it is reported but kept out of the frozen comparison.
  const strip=(v:unknown)=>JSON.parse(JSON.stringify(v,(k,x)=>['secondsPerAttempt','maxSecondsPerAttempt','buildSeconds','maxBuildSeconds'].includes(k)?undefined:x));
  const record={format:'microduck-relocalization-evaluation',version:1,settings:RELOCALIZATION,lossPoints:LOSS_POINTS,acceptance:ACCEPTANCE,summary,runs};
  const fixture='docs/evidence/relocalization/evaluation.json';
  if(process.env.UPDATE_RELOCALIZATION_FIXTURE)writeFileSync(fixture,JSON.stringify(record,null,1));
  const stored=strip(JSON.parse(readFileSync(fixture,'utf8')));
  if(FULL){
    expect(strip(record)).toEqual(stored);
    expect(summary.successRate).toBeGreaterThanOrEqual(ACCEPTANCE.minSuccessRate);
  } else runs.forEach((run,i)=>{
    expect(strip(run.cases)).toEqual(stored.runs[i].cases.slice(0,run.cases.length));
    expect(strip(run.traps)).toEqual(stored.runs[i].traps.slice(0,run.traps.length));
  });
  expect(summary.wrongPoses).toBe(0);
  expect(summary.mirrorRelocalized).toBe(0);
},900000);
