import createMuJoCo from '@mujoco/mujoco';
import wasmUrl from '@mujoco/mujoco/mujoco.wasm?url';

export function loadMuJoCo() {
  return createMuJoCo({locateFile: (file: string) => file.endsWith('.wasm') ? wasmUrl : file});
}
