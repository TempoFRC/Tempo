// Validates the built site's internal references after npm run build. Exit 1 for
// a missing page, asset or fragment id (including anchors whose headings were
// renamed), and for a relative href, which resolves differently from every
// page that shares it.
//
//   node scripts/check-links.mjs [dist-dir]
import { readdirSync, readFileSync, existsSync, statSync } from "node:fs";
import { join, relative } from "node:path";
import { fileURLToPath } from "node:url";

const DIST = process.argv[2] ?? fileURLToPath(new URL("../dist", import.meta.url));

function* htmlFiles(dir) {
  for (const e of readdirSync(dir, { withFileTypes: true })) {
    const p = join(dir, e.name);
    if (e.isDirectory()) yield* htmlFiles(p);
    else if (e.name.endsWith(".html")) yield p;
  }
}

if (!existsSync(DIST)) { console.error("dist/ missing: run npm run build first"); process.exit(1); }

// id="..." attributes a built page defines, keyed by the html file that defines them.
const idCache = new Map();
function idsIn(htmlPath) {
  if (!idCache.has(htmlPath)) {
    const ids = new Set();
    try {
      for (const m of readFileSync(htmlPath, "utf8").matchAll(/\sid="([^"]*)"/g)) {
        ids.add(decodeURIComponent(m[1]));
      }
    } catch { /* unreadable: treated as defining no ids */ }
    idCache.set(htmlPath, ids);
  }
  return idCache.get(htmlPath);
}

const ASSET = /\.(css|js|svg|png|jpg|jpeg|gif|ico|json|xml|webmanifest|woff2?|pdf|txt|mp4|webm|zip|java|py|h|toml|webp|avif)$/;
const EXTERNAL = /^(?:[a-z][a-z0-9+.-]*:|\/\/)/i;

const errors = [];
let scanned = 0;
let fragmentsChecked = 0;
for (const file of htmlFiles(DIST)) {
  let html;
  try { html = readFileSync(file, "utf8"); }
  catch (e) { errors.push(`${relative(DIST, file)} -> (unreadable: ${e.message})`); continue; }
  scanned++;
  for (const m of html.matchAll(/\b(href|src)="([^"]*)"/g)) {
    const [, attribute, raw] = m;
    if (raw === "" || EXTERNAL.test(raw)) continue;
    if (!raw.startsWith("/") && !raw.startsWith("#")) {
      errors.push(`${relative(DIST, file)} -> ${attribute}="${raw}" (relative reference)`);
      continue;
    }
    const hashAt = raw.indexOf("#");
    const fragment = hashAt === -1 ? "" : decodeURIComponent(raw.slice(hashAt + 1));
    let target = decodeURIComponent(raw.slice(0, hashAt === -1 ? raw.length : hashAt).split("?")[0]);

    // A bare "#frag" (or "#") points back at the page it appears on.
    const samePage = raw.startsWith("#");
    if (samePage) {
      if (!fragment) continue;
      fragmentsChecked++;
      if (!idsIn(file).has(fragment)) errors.push(`${relative(DIST, file)} -> ${raw} (no id="${fragment}" on this page)`);
      continue;
    }

    if (target.startsWith("/pagefind/")) continue;
    if (ASSET.test(target) || attribute === "src") {
      if (!existsSync(join(DIST, target))) errors.push(`${relative(DIST, file)} -> ${target} (asset missing)`);
      continue;
    }
    target = target.replace(/\/$/, "");
    const candidates = [join(DIST, target, "index.html"), join(DIST, target + ".html")];
    const resolved = target === ""
      ? (existsSync(join(DIST, "index.html")) ? join(DIST, "index.html") : null)
      : candidates.find((c) => existsSync(c) && statSync(c).isFile()) ?? null;
    if (!resolved) { errors.push(`${relative(DIST, file)} -> ${raw}`); continue; }
    if (!fragment) continue;
    fragmentsChecked++;
    if (!idsIn(resolved).has(fragment)) {
      errors.push(`${relative(DIST, file)} -> ${raw} (page exists, but no id="${fragment}" in ${relative(DIST, resolved)})`);
    }
  }
}

if (errors.length) {
  const unique = [...new Set(errors)];
  console.error(`BROKEN INTERNAL LINKS (${unique.length}):`);
  for (const e of unique) console.error("  " + e);
  process.exit(1);
}
console.log(`OK: all internal links resolve (${scanned} pages scanned, ${fragmentsChecked} fragment links verified)`);
