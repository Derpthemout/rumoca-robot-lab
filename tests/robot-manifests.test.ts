// Roadmap D3: every robot-lab evidence file belongs to exactly one experiment manifest, and the manifests match this checkout.
// Regenerating evidence is `npm run reproduce -- <manifest>`; this test only checks the bookkeeping.
import {existsSync,readFileSync,readdirSync,statSync} from 'node:fs';
import {join} from 'node:path';
import {expect,it} from 'vitest';
// @ts-expect-error -- plain ESM script without type declarations
import {MANIFEST_DIR,contentSha256,inputMismatches,manifestPaths,readManifest} from '../scripts/reproduce-experiment.mjs';
import {RECOVERY_CONTRACT} from '../src/robotics/recovery-environment';
import {ROUTE_PUSH} from '../src/robotics/route-push';

/** Upstream SLAM Web capture records that predate this fork; out of scope by the D3 declaration. */
const UPSTREAM=['environment-scale-cpu-r1','hallway-baseline-r1','laptop-browser-r1','office-capture-gpu-preflight-r1'];
interface Output {evidence:string;produced?:string;ignore?:string[];contentSha256:string}
interface Manifest {id:string;seeds:{first?:number;count?:number}[];contract:{format:string;version:number}|null;
  command:{steps:{run:string[];env?:Record<string,string>}[]};outputs:Output[]}

function evidenceFiles(dir='docs/evidence'):string[]{
  return readdirSync(dir).flatMap(name=>{
    const path=`${dir}/${name}`;
    if(statSync(path).isDirectory())return path===MANIFEST_DIR||UPSTREAM.some(u=>path===`docs/evidence/${u}`)?[]:evidenceFiles(path);
    return name.endsWith('.md')?[]:[path];
  });
}

it('assigns every robot-lab evidence file to exactly one manifest that matches the checkout',()=>{
  const manifests=(manifestPaths() as string[]).map(p=>({path:p,m:readManifest(p) as Manifest}));
  expect(new Set(manifests.map(x=>x.m.id)).size).toBe(manifests.length);
  for(const u of UPSTREAM)expect(existsSync(`docs/evidence/${u}`)).toBe(true);
  const owners=new Map<string,string[]>();
  for(const {m} of manifests)for(const o of m.outputs)owners.set(o.evidence,[...(owners.get(o.evidence)??[]),m.id]);
  for(const file of evidenceFiles())expect(owners.get(file),file).toHaveLength(1);
  for(const [file] of owners)expect(existsSync(file),file).toBe(true);
  for(const {path,m} of manifests){
    expect(inputMismatches(m),path).toEqual([]);
    for(const o of m.outputs)expect(contentSha256(o.evidence),o.evidence).toBe(o.contentSha256);
    if(m.contract)expect(m.contract).toEqual({format:RECOVERY_CONTRACT.format,version:RECOVERY_CONTRACT.version});
    // A vitest generator must read every update flag the manifest sets.
    for(const step of m.command.steps){
      const test=step.run.find(a=>a.startsWith('tests/'));
      if(test)for(const name of Object.keys(step.env??{}))expect(readFileSync(test,'utf8'),`${m.id}: ${name}`).toContain(`process.env.${name}`);
      for(const a of step.run)if(/^(scripts|tests)\//.test(a))expect(existsSync(join(a)),a).toBe(true);
    }
  }
  const routePush=manifests.find(x=>x.m.id==='route-push')!.m;
  expect(routePush.seeds[0]).toMatchObject({first:ROUTE_PUSH.seedBase,count:ROUTE_PUSH.count});
});
