import { defineConfig } from 'vite';
import { fileURLToPath } from 'node:url';
import { bridge } from '../cli/bridge.ts';
export default defineConfig({
  root: fileURLToPath(new URL('.', import.meta.url)),
  server: { host: '127.0.0.1', port: 5173, strictPort: true },
  preview: { host: '127.0.0.1', port: 5173, strictPort: true },
  build: { outDir: '../../dist', emptyOutDir: true },
  plugins: [{ name: 'local-planner-bridge', configureServer(server) { server.middlewares.use(bridge); }, configurePreviewServer(server) { server.middlewares.use(bridge); } }],
});
