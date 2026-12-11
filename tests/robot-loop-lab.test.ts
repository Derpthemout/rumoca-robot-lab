// Roadmap B4: the Node reference for the lab's loop closure and relocalization, checked in Edge by
// scripts/check-robot-model-agreement.mjs. UPDATE_LOOP_LAB_FIXTURE=1 rewrites the record.
import {readFileSync,writeFileSync} from 'node:fs';
import {expect,it} from 'vitest';
import {labLoopClosure,labRelocalization} from '../src/robotics/loop-lab';
import {LOSS_POINTS} from '../src/robotics/relocalization';

const dir='docs/evidence/loop-closure/';
const fixture=dir+'lab-reference.json';
const TRACES=['wide-loop','tight-loop','straight-walk'] as const;
const RELOCALIZED=['wide-loop','tight-loop'];
const SEEDS=Array.from({length:5},(_,i)=>LOSS_POINTS.seedBase+i);
const read=(name:string)=>JSON.parse(readFileSync(dir+name+'.json','utf8'));

it('records the lab reference and agrees with the frozen B1 and B2 records',()=>{
  const traces=TRACES.map(name=>{
    const trace=read(name);
    return {name,loopClosure:labLoopClosure(trace),relocalization:RELOCALIZED.includes(name)?SEEDS.map(seed=>labRelocalization(trace,seed)):[]};
  });
  const record={format:'microduck-lab-loop-reference',version:1,traces};
  if(process.env.UPDATE_LOOP_LAB_FIXTURE)writeFileSync(fixture,JSON.stringify(record)+'\n');
  expect(JSON.parse(JSON.stringify(record))).toEqual(JSON.parse(readFileSync(fixture,'utf8')));

  // Every field the reference shares with the frozen records matches them.
  const b1=JSON.parse(readFileSync(dir+'evaluation.json','utf8')),b2=JSON.parse(readFileSync('docs/evidence/relocalization/evaluation.json','utf8'));
  for(const t of traces){
    const frozen=b1.runs.find((r:{name:string})=>r.name===t.name),l=t.loopClosure;
    const verdicts:Record<string,number>={};for(const a of l.attempts)verdicts[a.verdict]=(verdicts[a.verdict]??0)+1;
    expect({scans:l.scans,keyframes:l.keyframes,verdicts,accepted:l.accepted,falseClosures:l.falseClosures,final:l.final,meanPositionErrorMetres:l.meanPositionErrorMetres},t.name)
      .toEqual({scans:frozen.scans,keyframes:frozen.keyframes,verdicts:frozen.verdicts,accepted:frozen.accepted,falseClosures:frozen.falseClosures,final:frozen.final,meanPositionErrorMetres:frozen.meanPositionErrorMetres});
    expect(l.poses).toHaveLength(l.scans);expect(l.keyframeScans).toHaveLength(l.keyframes);
    const cases=b2.runs.find((r:{name:string})=>r.name===t.name)?.cases??[];
    t.relocalization.forEach((r,i)=>{
      const c=cases[i];
      expect({seed:r.seed,lostAt:r.lostAt,gap:r.gap,keyframes:r.keyframes,status:r.status,attempts:r.attempts.length,error:r.error,resumedFinalError:r.resumed?.finalError??null,resumeLoss:r.resumeLoss},`${t.name} ${r.seed}`)
        .toEqual({seed:c.seed,lostAt:c.lostAt,gap:c.gap,keyframes:c.keyframes,status:c.status,attempts:c.attempts,error:c.error,resumedFinalError:c.resumedFinalError,resumeLoss:c.resumeLoss});
    });
  }
},300000);
