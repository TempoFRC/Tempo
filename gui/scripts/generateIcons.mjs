import { copyFileSync, mkdtempSync, readFileSync, readdirSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { execFileSync } from "node:child_process";

const root = dirname(dirname(fileURLToPath(import.meta.url)));
const source = join(root, "../assets/brand/tempoIcon.svg");
const destination = join(root, "desktop/icons");
const scratch = mkdtempSync(join(tmpdir(), "tempo-brand-icons-"));
try {
  // native icon renderers use the SVG's fallback colors rather than page CSS variables.
  const svg = readFileSync(source, "utf8").replace(/var\(--tempo-icon-(?:background|accent),\s*(#[0-9a-fA-F]{6})\)/g, "$1");
  if (svg.includes("var(")) throw new Error("Native icons require a literal fallback for every SVG color variable.");
  const input = join(scratch, "tempo.svg");
  const output = join(scratch, "icons");
  writeFileSync(input, svg);
  execFileSync(process.execPath, [join(root, "node_modules/@tauri-apps/cli/tauri.js"), "icon", input, "--output", output], { stdio: "inherit" });
  const icons = readdirSync(destination).filter((name) => /\.(png|ico|icns)$/.test(name));
  for (const name of icons) copyFileSync(join(output, name), join(destination, name));
  console.log(`Generated ${icons.length} desktop icons from ${source}`);
} finally {
  rmSync(scratch, { recursive: true, force: true });
}
