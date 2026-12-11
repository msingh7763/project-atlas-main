import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vite';
import { createAtlasApiMiddleware } from './apps/dashboard/api-middleware.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

export default defineConfig({
  root: path.resolve(__dirname, 'apps/dashboard'),
  server: {
    host: '0.0.0.0',
    port: 5173,
    fs: {
      allow: [__dirname],
    },
  },
  build: {
    outDir: path.resolve(__dirname, 'dist'),
    emptyOutDir: true,
  },
  plugins: [
    {
      name: 'project-atlas-api',
      configureServer(server) {
        server.middlewares.use(createAtlasApiMiddleware());
      },
    },
  ],
});
