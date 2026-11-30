import { spawnSync } from "node:child_process";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const root = dirname(dirname(fileURLToPath(import.meta.url)));
const args = process.argv.slice(2);
// tauri.conf.json asks for signed updater artifacts, which need the release
// key. A build without it still bundles the
// app, just without the .sig files the release manifest is made from.
if (args[0] === "build" && !process.env.TAURI_SIGNING_PRIVATE_KEY) {
  console.log("TAURI_SIGNING_PRIVATE_KEY is not set: building without updater signatures.");
  args.push("--config", JSON.stringify({ bundle: { createUpdaterArtifacts: false } }));
}
const result = spawnSync(process.execPath, [
  join(root, "node_modules/@tauri-apps/cli/tauri.js"),
  ...args,
], {
  cwd: root,
  stdio: "inherit",
  env: {
    ...process.env,
    TAURI_APP_PATH: join(root, "desktop"),
    TAURI_FRONTEND_PATH: root,
  },
});

if (result.error) throw result.error;
process.exit(result.status ?? 1);
