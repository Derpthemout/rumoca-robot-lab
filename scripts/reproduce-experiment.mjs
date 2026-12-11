// Roadmap D3: regenerate an experiment's evidence from its manifest and compare it with the committed files.
// Usage: node scripts/reproduce-experiment.mjs <manifest.json ...|--all> [--keep] [--force] [--report <file>]
//        node scripts/reproduce-experiment.mjs --update-hashes <manifest.json ...|--all>
// Committed files are restored after the comparison unless --keep is given. JSON is compared as parsed content;
// other files byte for byte. Only keys a manifest lists under `ignore` (wall-clock timing) are left out.
import {spawnSync} from 'node:child_process';
import {createHash} from 'node:crypto';
import {copyFileSync,existsSync,mkdirSync,readdirSync,readFileSync,rmSync,writeFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {dirname,join,resolve} from 'node:path';
import {fileURLToPath} from 'node:url';
import {isDeepStrictEqual} from 'node:util';

export const MANIFEST_DIR='docs/evidence/manifests';
const root=resolve(dirname(fileURLToPath(import.meta.url)),'..');
const sha=bytes=>createHash('sha256').update(bytes).digest('hex');
const isJson=path=>path.endsWith('.json');
const parse=bytes=>JSON.parse(bytes.toString('utf8').replace(/^﻿/,''));
/** Content hash: parsed JSON re-serialized (line endings and indentation do not count), raw bytes otherwise. */
export const contentSha256=path=>{const bytes=readFileSync(join(root,path));return sha(isJson(path)?JSON.stringify(parse(bytes)):bytes);};
export const installedVersion=name=>JSON.parse(readFileSync(join(root,'node_modules',name,'package.json'),'utf8')).version;
export const manifestPaths=()=>readdirSync(join(root,MANIFEST_DIR)).filter(f=>f.endsWith('.json')).sort().map(f=>`${MANIFEST_DIR}/${f}`);
export const readManifest=path=>{
  const m=JSON.parse(readFileSync(join(root,path),'utf8'));
  if(m.format!=='robot-lab-experiment-manifest'||m.version!==1)throw Error(`${path} is not a version 1 experiment manifest`);
  if(!m.id||!Array.isArray(m.outputs)||!m.outputs.length||!Array.isArray(m.command?.steps)||!m.command.steps.length)throw Error(`${path} is incomplete`);
  return m;
};

/** Differences between the manifest's recorded inputs and this checkout. */
export function inputMismatches(m){
  const out=[];
  for(const p of m.policies??[])if(contentSha256(p.path)!==p.sha256)out.push(`policy ${p.path} hash differs`);
  for(const [name,version] of Object.entries(m.packages??{}))if(installedVersion(name)!==version)out.push(`${name} is ${installedVersion(name)}, manifest has ${version}`);
  return out;
}

function strip(value,ignore){
  if(Array.isArray(value))return value.map(v=>strip(v,ignore));
  if(value&&typeof value==='object')return Object.fromEntries(Object.entries(value).filter(([k])=>!ignore.includes(k)).map(([k,v])=>[k,strip(v,ignore)]));
  return value;
}
function firstDifference(a,b,path='$'){
  if(isDeepStrictEqual(a,b))return null;
  if(a&&b&&typeof a==='object'&&typeof b==='object'){
    for(const k of new Set([...Object.keys(a),...Object.keys(b)])){const d=firstDifference(a[k],b[k],`${path}.${k}`);if(d)return d;}
  }
  return `${path}: committed ${JSON.stringify(a)?.slice(0,80)} vs regenerated ${JSON.stringify(b)?.slice(0,80)}`;
}

function reproduce(path,{keep,force}){
  const m=readManifest(path),started=Date.now();
  const mismatches=inputMismatches(m);
  if(mismatches.length&&!force)return {manifest:path,id:m.id,status:'inputs-differ',mismatches};
  const tmp=join(tmpdir(),`slam_web-reproduce-${m.id}-${process.pid}`),backup=join(tmp,'committed');
  rmSync(tmp,{recursive:true,force:true});mkdirSync(backup,{recursive:true});
  const sub=s=>s.replaceAll('{tmp}',tmp);
  m.outputs.forEach((o,i)=>copyFileSync(join(root,o.evidence),join(backup,String(i))));
  // Files regenerated in place are removed first, so a generator that writes nothing cannot pass.
  m.outputs.forEach(o=>{if(!o.produced)rmSync(join(root,o.evidence));});
  const steps=[];
  try {
    for(const step of m.command.steps){
      const [cmd,...args]=step.run.map(sub);
      console.error(`[${m.id}] ${[cmd,...args].join(' ')}`);
      const r=spawnSync(cmd,args,{cwd:root,stdio:['ignore','inherit','inherit'],shell:process.platform==='win32',
        env:{...process.env,...Object.fromEntries(Object.entries(step.env??{}).map(([k,v])=>[k,sub(v)]))}});
      steps.push({run:step.run,exitCode:r.status});
      if(r.status!==0)break;
    }
    const outputs=m.outputs.map((o,i)=>{
      const produced=resolve(root,sub(o.produced??o.evidence));
      if(!existsSync(produced))return {evidence:o.evidence,status:'missing'};
      const committed=readFileSync(join(backup,String(i))),fresh=readFileSync(produced),ignore=o.ignore??[];
      if(!isJson(o.evidence))return {evidence:o.evidence,status:committed.equals(fresh)?'reproduced':'differs'};
      const a=strip(parse(committed),ignore),b=strip(parse(fresh),ignore);
      return isDeepStrictEqual(a,b)?{evidence:o.evidence,status:'reproduced',...(ignore.length?{ignored:ignore}:{})}
        :{evidence:o.evidence,status:'differs',firstDifference:firstDifference(a,b)};
    });
    const ok=steps.every(s=>s.exitCode===0)&&outputs.every(o=>o.status==='reproduced');
    if(keep)m.outputs.forEach(o=>{if(o.produced)copyFileSync(resolve(root,sub(o.produced)),join(root,o.evidence));});
    return {manifest:path,id:m.id,status:ok?'reproduced':'failed',seconds:(Date.now()-started)/1000,steps,outputs,...(mismatches.length?{mismatches}:{})};
  } finally {
    if(!keep)m.outputs.forEach((o,i)=>copyFileSync(join(backup,String(i)),join(root,o.evidence)));
    rmSync(tmp,{recursive:true,force:true});
  }
}

function updateHashes(path){
  const m=readManifest(path);
  for(const p of m.policies??[])p.sha256=contentSha256(p.path);
  for(const name of Object.keys(m.packages??{}))m.packages[name]=installedVersion(name);
  for(const o of m.outputs)o.contentSha256=contentSha256(o.evidence);
  writeFileSync(join(root,path),JSON.stringify(m,null,2)+'\n');
}

if(process.argv[1]&&resolve(process.argv[1])===fileURLToPath(import.meta.url)){
  const args=process.argv.slice(2),flag=f=>args.includes(f);
  const reportAt=args.indexOf('--report'),report=reportAt>=0?args[reportAt+1]:undefined;
  const named=args.filter((a,i)=>!a.startsWith("--")&&(reportAt<0||i!==reportAt+1));
  const paths=flag('--all')?manifestPaths():named;
  if(!paths.length)throw Error('Name one or more manifests, or pass --all');
  if(flag('--update-hashes')){paths.forEach(updateHashes);console.log(`Updated ${paths.length} manifests`);}
  else {
    const results=paths.map(p=>reproduce(p,{keep:flag('--keep'),force:flag('--force')}));
    const summary={format:'robot-lab-reproduction-report',version:1,results};
    if(report)writeFileSync(report,JSON.stringify(summary,null,1)+'\n');
    console.log(JSON.stringify(results.map(r=>({id:r.id,status:r.status,seconds:r.seconds,
      differs:r.outputs?.filter(o=>o.status!=='reproduced'),mismatches:r.mismatches})),null,1));
    process.exitCode=results.every(r=>r.status==='reproduced')?0:1;
  }
}
