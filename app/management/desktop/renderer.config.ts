import react from "@vitejs/plugin-react";
import tailwindcss from "@tailwindcss/vite";
import type { PluginOption } from "vite";

export function rendererPlugins(): PluginOption[] {
  return [react(), tailwindcss(), {
    name: "development-csp",
    apply: "serve",
    transformIndexHtml(html) {
      return html.replace("script-src 'self'", "script-src 'self' 'unsafe-inline'");
    },
  }];
}
