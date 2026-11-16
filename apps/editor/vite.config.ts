import { defineConfig } from 'vite';
import { fileURLToPath } from 'node:url';
import { bridge } from '../cli/bridge.ts';
export default defineConfig(({ mode }) => ({
  root: fileURLToPath(new URL('.', import.meta.url)),
  base: mode === 'pages' ? process.env.VITE_BASE_PATH ?? '/ftc-autonomous-planner/' : '/',
  server: { host: '127.0.0.1', port: 5173, strictPort: true },
  preview: { host: '127.0.0.1', port: 5173, strictPort: true },
  build: { outDir: '../../dist', emptyOutDir: true },
  plugins: mode === 'pages' ? [] : [{ name: 'local-planner-bridge', configureServer(server) { server.middlewares.use(bridge); }, configurePreviewServer(server) { server.middlewares.use(bridge); } }],
}));
