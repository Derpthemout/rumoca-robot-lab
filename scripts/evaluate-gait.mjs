// Usage: npm run eval:gait -- <policy.onnx> [--workers N] [--json file]
// Bundles scripts/evaluate-gait.ts (roadmap A2b) into a task directory under the system temporary folder and
// runs it from the repository root, as scripts/evaluate-recovery-parallel.mjs does.
import {existsSync,mkdirSync,symlinkSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {dirname,join,resolve} from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {build} from 'esbuild';

const root=resolve(dirname(fileURLToPath(import.meta.url)),'..');
const work=join(tmpdir(),'slam_web-gait-eval-bundle');
mkdirSync(work,{recursive:true});
const modules=join(work,'node_modules');
if(!existsSync(modules))symlinkSync(join(root,'node_modules'),modules,'junction');
const outfile=join(work,'evaluate-gait.mjs');
await build({entryPoints:[join(root,'scripts','evaluate-gait.ts')],bundle:true,platform:'node',format:'esm',
  target:'node22',outfile,external:['@mujoco/mujoco','onnxruntime-web','@cognipilot/rumoca'],logLevel:'warning'});
// Resolve the policy path against the caller's directory before changing to the repository root.
const argv=process.argv.slice(2);
if(argv[0]&&!argv[0].startsWith('--'))process.argv[2]=resolve(argv[0]);
process.chdir(root);
await import(pathToFileURL(outfile).href);
