// Usage: node scripts/train-stance-recovery.mjs --out <checkpoint dir> [--evidence <dir>] [--iterations N]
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
const outfile=join(work,'train-stance-recovery.mjs');
await build({entryPoints:[join(root,'scripts','train-stance-recovery.ts')],bundle:true,platform:'node',format:'esm',
  target:'node22',outfile,external:['@mujoco/mujoco'],logLevel:'warning'});
process.chdir(root);
await import(pathToFileURL(outfile).href);
