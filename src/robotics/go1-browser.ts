import {env,InferenceSession,Tensor} from 'onnxruntime-web/wasm';
import wasmUrl from 'onnxruntime-web/ort-wasm-simd-threaded.wasm?url';
import glueUrl from 'onnxruntime-web/ort-wasm-simd-threaded.mjs?url';
import {GO1_DIRECTORY,GO1_MESHES,GO1_POLICY,GO1_POLICY_PATH,GO1_XML_FILES,type Go1Inference,type Go1Xml} from './go1';
import {validateProfile} from './model';

const hex=(buffer:ArrayBuffer)=>Array.from(new Uint8Array(buffer),b=>b.toString(16).padStart(2,'0')).join('');

/** Fetches the vendored Go1 files and refuses any whose SHA-256 differs from hashes.json. */
export async function loadGo1Assets(base:URL){
  const get=async(path:string)=>{const response=await fetch(new URL(path,base));if(!response.ok)throw Error(`Go1 file unavailable: ${path}`);return new Uint8Array(await response.arrayBuffer());};
  const manifest=JSON.parse(new TextDecoder().decode(await get(GO1_DIRECTORY+'hashes.json'))) as {file:string;sha256:string}[];
  const bytes=new Map<string,Uint8Array>();
  await Promise.all(manifest.map(async entry=>{
    const data=await get(GO1_DIRECTORY+entry.file);
    if(hex(await crypto.subtle.digest('SHA-256',data))!==entry.sha256)throw Error(`Go1 file hash mismatch: ${entry.file}`);
    bytes.set(entry.file,data);
  }));
  const need=(file:string)=>{const data=bytes.get(file);if(!data)throw Error(`Go1 manifest lacks ${file}`);return data;};
  const files=Object.fromEntries(GO1_XML_FILES.map(file=>[file,new TextDecoder().decode(need(file))])) as Go1Xml;
  const meshes=new Map(GO1_MESHES.map(name=>[name,need('assets/'+name)]));
  const policy=need(GO1_POLICY_PATH.slice(GO1_DIRECTORY.length));
  const profile=validateProfile(JSON.parse(new TextDecoder().decode(await get('robots/go1.json'))));
  return {files,meshes,policy,profile,hashesChecked:manifest.length};
}

export async function loadGo1Policy(bytes:Uint8Array):Promise<Go1Inference>{
  env.wasm.numThreads=1;
  env.wasm.wasmPaths={wasm:new URL(wasmUrl,import.meta.url),mjs:new URL(glueUrl,import.meta.url)};
  const session=await InferenceSession.create(bytes,{executionProviders:['wasm']});
  return async observation=>{
    const input=new Tensor('float32',observation,[1,GO1_POLICY.observationSize]);
    try {
      const outputs=await session.run({[GO1_POLICY.input]:input});
      try {
        const values=outputs[GO1_POLICY.output].data;
        if(!(values instanceof Float32Array))throw Error('Go1 policy returned the wrong tensor type');
        return values.slice();
      } finally {for(const tensor of Object.values(outputs))tensor.dispose();}
    } finally {input.dispose();}
  };
}
