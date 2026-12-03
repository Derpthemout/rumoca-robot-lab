import {defineConfig} from 'vite';

export default defineConfig({
  base: './',
  worker: {format: 'es'},
  optimizeDeps: {include: ['@mujoco/mujoco', 'onnxruntime-web/wasm']},
  build: {target: 'es2022', rollupOptions: {input: {main: 'index.html', robot: 'robot.html'}}},
});
