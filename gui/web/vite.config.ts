import { defineConfig } from "vite";
import { execFileSync } from "node:child_process";
import react from "@vitejs/plugin-react";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { tempoVendordeps } from "./vendordepsPlugin";

execFileSync("python3", [resolve(__dirname, "../../tools/packs/sync-bundled-pack.py")]);

const assets = resolve(__dirname, "../../assets");

export default defineConfig({
  base: "./",
  // each checkout optimizes its dependencies into its own folder. Under the
  // default, node_modules/.vite, checkouts that share one node_modules through a
  // symlink rewrite each other's optimized files whenever a dev server starts,
  // and a page the other server already loaded stops loading its modules.
  cacheDir: resolve(__dirname, ".vite"),
  build: { rollupOptions: { input: { editor: resolve(__dirname, "index.html"), tutorial: resolve(__dirname, "tutorial.html") } } },
  plugins: [react(), tempoVendordeps(resolve(__dirname, "../..")), {
    name: "tempo-favicon",
    transformIndexHtml: () => [{
      tag: "link",
      attrs: {
        rel: "icon",
        type: "image/svg+xml",
        href: `data:image/svg+xml,${encodeURIComponent(readFileSync(resolve(assets, "brand/tempoIcon.svg"), "utf8"))}`,
      },
      injectTo: "head",
    }],
  }],
  resolve: { alias: { "@pkg": resolve(__dirname, "../wasm/web"), "@assets": assets } },
  server: { port: 1420, strictPort: true, fs: { allow: [resolve(__dirname, ".."), assets] } },
  worker: { format: "es" },
  // the theme editor reads tokens.css as its catalog, so that one stylesheet is
  // processed in tests; every other CSS import stays stubbed.
  test: { environment: "jsdom", globals: true, css: { include: [/tokens\.css$/] }, setupFiles: ["./src/test/setup.ts"] },
});
