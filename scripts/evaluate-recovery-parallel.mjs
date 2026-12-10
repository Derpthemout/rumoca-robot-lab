// Usage: node scripts/evaluate-recovery-parallel.mjs --workers N [--sets repeated,variants,handBack,stepping,candidate,baseline] [--limit K] [--json file]
// Bundles scripts/evaluate-recovery-parallel.ts (roadmap D1) into a task directory under the system temporary
// folder and runs it from the repository root, as scripts/train-stance-recovery.mjs does.
import {existsSync,mkdirSync,symlinkSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {dirname,join,resolve} from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {build} from 'esbuild';

const root=resolve(dirname(fileURLToPath(import.meta.url)),'..');
const work=join(tmpdir(),'slam_web-parallel-bundle');
mkdirSync(work,{recursive:true});
const modules=join(work,'node_modules');
if(!existsSync(modules))symlinkSync(join(root,'node_modules'),modules,'junction');
const outfile=join(work,'evaluate-recovery-parallel.mjs');
await build({entryPoints:[join(root,'scripts','evaluate-recovery-parallel.ts')],bundle:true,platform:'node',format:'esm',
  target:'node22',outfile,external:['@mujoco/mujoco','onnxruntime-web'],logLevel:'warning'});
process.chdir(root);
await import(pathToFileURL(outfile).href);
