import {env, InferenceSession, Tensor} from 'onnxruntime-web/wasm';
import wasmUrl from 'onnxruntime-web/ort-wasm-simd-threaded.wasm?url';
import glueUrl from 'onnxruntime-web/ort-wasm-simd-threaded.mjs?url';
import {REFERENCE_POLICY_PATH, type GaitInference} from './walking';

export async function loadReferencePolicy(base: URL): Promise<GaitInference> {
  env.wasm.numThreads = 1;
  env.wasm.wasmPaths = {wasm: new URL(wasmUrl, import.meta.url), mjs: new URL(glueUrl, import.meta.url)};
  const response = await fetch(new URL(REFERENCE_POLICY_PATH, base));
  if (!response.ok) throw Error('Reference gait policy unavailable');
  const session = await InferenceSession.create(new Uint8Array(await response.arrayBuffer()), {executionProviders: ['wasm']});
  return async observation => {
    const input = new Tensor('float32', observation, [1, 61]);
    try {
      const outputs = await session.run({[session.inputNames[0]]: input});
      const result = outputs[session.outputNames[0]];
      try {
        const values = result.data;
        if (!(values instanceof Float32Array)) throw Error('Reference policy returned the wrong tensor type');
        return values.slice();
      } finally {
        for (const tensor of Object.values(outputs)) tensor.dispose();
      }
    } finally {
      input.dispose();
    }
  };
}
