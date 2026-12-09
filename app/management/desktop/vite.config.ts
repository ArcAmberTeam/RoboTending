import { resolve } from "node:path";
import { defineConfig } from "vite";
import { Backend, stationEnvironment } from "./runtime";
import { rendererPlugins } from "./renderer.config";

export default defineConfig(() => {
  const backend = new Backend();
  return {
    plugins: [...rendererPlugins(), {
      name: "station-development-backend",
      apply: "serve",
      async configureServer(server) {
        const resources = resolve(server.config.root, "resources");
        await backend.start(resources, stationEnvironment(server.config.root, resources));
        server.config.server.proxy = {
          "^/api/": {
            ...backend.proxyOptions(),
            changeOrigin: true,
            rewrite: (path) => path.slice(4),
          },
        };
        server.middlewares.use((request, response, next) => {
          if (!request.url?.startsWith("/api/")) return next();
          const origin = request.headers.origin;
          if (request.headers["x-rt-manager"] !== "browser-dev" ||
              (origin && origin !== `http://${request.headers.host}`)) {
            response.writeHead(403, { "Content-Type": "application/json" });
            response.end(JSON.stringify({ error: "仅允许管理页面发起本地开发请求" }));
            return;
          }
          next();
        });
      },
      async closeBundle() { await backend.stop(); },
    }],
    server: { host: "127.0.0.1", port: 5173, strictPort: true, cors: false },
  };
});
