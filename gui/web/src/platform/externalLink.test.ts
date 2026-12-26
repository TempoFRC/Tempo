import { expect, test } from "vitest";
import { readdirSync, readFileSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const sources = resolve(here, "..");

/** the shell's allow-list, read from desktop/src/external_link.rs. */
function allowedUrls(): string[] {
  const rust = readFileSync(resolve(here, "../../../desktop/src/external_link.rs"), "utf8");
  const list = /const ALLOWED_URLS: &\[&str\] = &\[([^\]]*)\];/.exec(rust)?.[1] ?? "";
  return [...list.matchAll(/"([^"]+)"/g)].map((match) => match[1]);
}

/** every HTTPS address written in the page's sources, tests and fixtures apart. */
function pageUrls(folder = sources): string[] {
  return readdirSync(folder, { withFileTypes: true }).flatMap((entry) => {
    const path = join(folder, entry.name);
    if (entry.isDirectory()) return entry.name === "test" ? [] : pageUrls(path);
    if (!/\.tsx?$/.test(entry.name) || /\.test\.tsx?$/.test(entry.name)) return [];
    return [...readFileSync(path, "utf8").matchAll(/"(https:\/\/[^"]+)"/g)].map((match) => match[1]);
  });
}

test("the shell allows exactly the addresses the page opens", () => {
  expect(allowedUrls().length).toBeGreaterThan(0);
  expect([...new Set(pageUrls())].sort()).toEqual(allowedUrls().sort());
});
