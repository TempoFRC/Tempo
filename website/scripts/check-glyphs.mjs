// Rejects typographic punctuation in the documentation prose. Outside code
// fences the docs use ASCII: a hyphen or colon instead of an en or em dash,
// three periods instead of an ellipsis, straight quotes, and no box-drawing
// characters. Fenced code keeps whatever its language needs.
//
//   node scripts/check-glyphs.mjs [docs-dir]
import { readdirSync, readFileSync } from 'node:fs';
import { join, relative } from 'node:path';
import { fileURLToPath } from 'node:url';

const DOCS = process.argv[2] ?? fileURLToPath(new URL('../src/content/docs', import.meta.url));

const NAMES = {
  '–': 'en dash', '—': 'em dash', '…': 'ellipsis',
  '‘': 'curly quote', '’': 'curly quote', '“': 'curly quote', '”': 'curly quote',
};
const FORBIDDEN = /[–—…‘’“”─-╿]/g;
const nameOf = (glyph) => NAMES[glyph] ?? 'box-drawing character';

function* pages(dir) {
  for (const entry of readdirSync(dir, { withFileTypes: true })) {
    const path = join(dir, entry.name);
    if (entry.isDirectory()) yield* pages(path);
    else if (/\.mdx?$/.test(entry.name)) yield path;
  }
}

// Fenced code is blanked line by line so reported line numbers stay right.
function proseOnly(source) {
  let fenced = false;
  return source.split('\n').map((line) => {
    if (/^\s*(```|~~~)/.test(line)) { fenced = !fenced; return ''; }
    return fenced ? '' : line;
  });
}

const findings = [];
let scanned = 0;
for (const file of pages(DOCS)) {
  scanned++;
  proseOnly(readFileSync(file, 'utf8')).forEach((line, index) => {
    for (const m of line.matchAll(FORBIDDEN)) {
      findings.push(`${relative(DOCS, file)}:${index + 1}:${m.index + 1}  ${nameOf(m[0])} U+${m[0].codePointAt(0).toString(16).toUpperCase().padStart(4, '0')}`);
    }
  });
}

if (findings.length) {
  console.error(`TYPOGRAPHIC GLYPHS IN PROSE (${findings.length}):`);
  for (const finding of findings) console.error('  ' + finding);
  process.exit(1);
}
console.log(`OK: prose in ${scanned} pages uses ASCII punctuation`);
