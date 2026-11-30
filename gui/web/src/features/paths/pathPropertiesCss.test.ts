import { readdirSync, readFileSync, statSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { expect, test } from "vitest";

const src = join(dirname(fileURLToPath(import.meta.url)), "..", "..");

function walk(dir: string, out: string[] = []): string[] {
  for (const name of readdirSync(dir)) {
    const path = join(dir, name);
    if (statSync(path).isDirectory()) walk(path, out);
    else if (/\.(css|tsx?)$/.test(name)) out.push(path);
  }
  return out;
}

const SHEETS = [
  "features/paths/pathProperties.css", "features/paths/rotationTargets.css", "features/paths/terrainCrossings.css",
  "components/outline/outline.css", "components/navigation/sidebarEntries.css",
  "components/inspector/inspector.css", "app/editorShell.css", "features/paths/pathPanel.css",
];

test("every custom property the path sidebar reads is declared somewhere", () => {
  const declared = new Set<string>();
  for (const file of walk(src)) {
    const text = readFileSync(file, "utf8");
    const pattern = file.endsWith(".css") ? /(--[a-z0-9-]+)\s*:/gi : /["'`](--[a-z0-9-]+)["'`]/gi;
    for (const match of text.matchAll(pattern)) declared.add(match[1]);
  }
  const missing: string[] = [];
  for (const sheet of SHEETS) {
    const text = readFileSync(join(src, sheet), "utf8");
    for (const match of text.matchAll(/var\((--[a-z0-9-]+)/gi)) {
      if (!declared.has(match[1])) missing.push(`${sheet}: ${match[1]}`);
    }
  }
  expect(missing).toEqual([]);
});
