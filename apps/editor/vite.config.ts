import { defineConfig } from 'vite';
import { fileURLToPath } from 'node:url';
import license from '../../packages/export/license.node.ts';
import { bridge } from '../cli/bridge.ts';
export default defineConfig(({ mode }) => ({
  root: fileURLToPath(new URL('.', import.meta.url)),
  base: mode === 'pages' ? process.env.VITE_BASE_PATH ?? '/ftc-autonomous-planner/' : '/',
  server: { host: '127.0.0.1', port: 5173, strictPort: true },
  preview: { host: '127.0.0.1', port: 5173, strictPort: true },
  build: { outDir: '../../dist', emptyOutDir: true },
  plugins: [
    {
      name: 'planner-license',
      generateBundle() {
        this.emitFile({ type: 'asset', fileName: 'LICENSE.txt', source: license });
      },
      configureServer(server) {
        server.middlewares.use('/LICENSE.txt', (_request, response) => {
          response.setHeader('Content-Type', 'text/plain; charset=utf-8');
          response.end(license);
        });
      },
    },
    mode !== 'pages' && {
      name: 'local-planner-bridge',
      configureServer(server) { server.middlewares.use(bridge); },
      configurePreviewServer(server) { server.middlewares.use(bridge); },
    },
  ],
}));
