import { resolve } from "node:path";
import { defineConfig, externalizeDepsPlugin } from "electron-vite";
import { rendererPlugins } from "./renderer.config";

export default defineConfig({
  main: {
    plugins: [externalizeDepsPlugin()],
    build: { rollupOptions: { input: { index: resolve("electron/main.ts") } } },
  },
  preload: {
    plugins: [externalizeDepsPlugin()],
    build: { rollupOptions: { input: { index: resolve("electron/preload.ts") } } },
  },
  renderer: {
    root: ".",
    plugins: rendererPlugins(),
    build: { rollupOptions: { input: resolve("index.html") } },
  },
});
