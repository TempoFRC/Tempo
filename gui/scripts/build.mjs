// build the React editor in web/ and assemble the shared bundle in dist/.
//
// one bundle serves both targets. Vite is configured with base "./", so every
// asset, worker chunk and wasm URL is relative: the same dist/ that the Tauri
// shell embeds also runs as a static site. Native features use the runtime
// isTauri() check.
import { rmSync, cpSync, existsSync, mkdirSync } from "node:fs";
import { execSync } from "node:child_process";
import { fileURLToPath } from "node:url";
import { dirname, join } from "node:path";

const root = dirname(dirname(fileURLToPath(import.meta.url)));
const web = join(root, "web");
const dist = join(root, "dist");

if (!existsSync(join(root, "wasm", "web", "wasm.js")))
  throw new Error("wasm/web/ missing: run the wasm-pack build first");

// execSync, not execFileSync: on Windows npm is npm.cmd, which Node will only
// run through a shell since CVE-2024-27980, and a shell takes one command
// string (an argument array with shell: true is deprecated, DEP0190).
execSync("npm run build", { cwd: web, stdio: "inherit" });

rmSync(dist, { recursive: true, force: true });
cpSync(join(web, "dist"), dist, { recursive: true });
// the bundle carries the wasm build of the Rust core, which contains the
// CORE-MATH port, so its notice and the editor's licenses ship beside it.
const licenses = join(dist, "LICENSES");
mkdirSync(licenses, { recursive: true });
cpSync(join(root, "LICENSE-MIT"), join(licenses, "LICENSE-MIT"));
cpSync(join(root, "LICENSE-APACHE"), join(licenses, "LICENSE-APACHE"));
cpSync(
  join(root, "..", "rust", "core", "LICENSES", "core-math.txt"),
  join(licenses, "core-math.txt"),
);
// the bundled field renders are PathPlanner's, under its MIT license.
cpSync(join(web, "public", "fields", "LICENSE-PathPlanner.txt"), join(licenses, "LICENSE-PathPlanner.txt"));
console.log("assembled dist/ from web/dist (React editor)");
