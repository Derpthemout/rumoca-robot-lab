// Usage: node scripts/train-stance-recovery.mjs [--trainer stance|stepping] --out <checkpoint dir> [--evidence <dir>] [--iterations N]
// --trainer stepping trains the gait residual (scripts/train-stepping-residual.ts); the default trains the stance residual.
// Bundles the TypeScript trainer into a task directory under the system temporary folder and runs it
// from the repository root. Node resolves @mujoco/mujoco through a junction to this checkout's node_modules.
import {existsSync,mkdirSync,symlinkSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {dirname,join,resolve} from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {build} from 'esbuild';

const root=resolve(dirname(fileURLToPath(import.meta.url)),'..');
const work=join(tmpdir(),'slam_web-train-bundle');
mkdirSync(work,{recursive:true});
const modules=join(work,'node_modules');
if(!existsSync(modules))symlinkSync(join(root,'node_modules'),modules,'junction');
const i=process.argv.indexOf('--trainer'),trainer=i>=0?process.argv[i+1]:'stance';
const entry={stance:'train-stance-recovery',stepping:'train-stepping-residual'}[trainer];
if(!entry)throw Error('--trainer must be stance or stepping');
const outfile=join(work,entry+'.mjs');
await build({entryPoints:[join(root,'scripts',entry+'.ts')],bundle:true,platform:'node',format:'esm',
  target:'node22',outfile,external:['@mujoco/mujoco','onnxruntime-web'],logLevel:'warning'});
process.chdir(root);
await import(pathToFileURL(outfile).href);
