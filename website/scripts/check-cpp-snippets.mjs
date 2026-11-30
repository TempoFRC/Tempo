// Checks that every cpp code fence under src/content/docs is one of the snippets
// tests/robot/cpp_docs compiles and runs in DocsSnippetsTest.cpp, or is listed
// there in kExcused, and that every snippet that file marks is still on its
// page. The robot simulation runs only in the C++ consumer gate; this check runs with
// the site, so a page edit that changes a C++ snippet fails here and points at
// the test to update. It compares text the way DocsSnippetsTest does: includes,
// using-directives and blank lines dropped, trailing space trimmed and the
// common indent removed, each marked part on its own.
//
//   node scripts/check-cpp-snippets.mjs [repository-root] [website-root]
import { readFileSync, readdirSync, statSync, existsSync } from 'node:fs';
import { join, relative, sep } from 'node:path';
import { fileURLToPath } from 'node:url';

const CORE = process.argv[2] ?? fileURLToPath(new URL('../../', import.meta.url));
const SITE = process.argv[3] ?? fileURLToPath(new URL('../', import.meta.url));
const DOCS = join(SITE, 'src/content/docs');
const TEST = join(CORE, 'tests/robot/cpp_docs/src/test/cpp/sim/DocsSnippetsTest.cpp');

function walk(dir, out = []) {
  for (const entry of readdirSync(dir)) {
    const path = join(dir, entry);
    if (statSync(path).isDirectory()) walk(path, out);
    else if (path.endsWith('.mdx')) out.push(path);
  }
  return out;
}

export function normalize(lines) {
  const kept = [];
  for (const raw of lines) {
    const line = raw.replace(/[ \t\r]+$/, '');
    const bare = line.trim();
    if (!bare || bare.startsWith('#include') || bare.startsWith('using namespace')) continue;
    kept.push(line);
  }
  const indents = kept.map((line) => line.length - line.trimStart().length);
  const indent = indents.length ? Math.min(...indents) : 0;
  return kept.map((line) => `${line.slice(indent)}\n`).join('');
}

export function docsSnippets(docs) {
  const pages = new Map();
  for (const path of walk(docs)) {
    const page = relative(docs, path).split(sep).join('/');
    const lines = readFileSync(path, 'utf8').split('\n');
    for (let i = 0; i < lines.length; i++) {
      if (!lines[i].trim().startsWith('```cpp')) continue;
      const block = [];
      for (i++; i < lines.length && !lines[i].trim().startsWith('```'); i++) block.push(lines[i]);
      if (!pages.has(page)) pages.set(page, []);
      pages.get(page).push(normalize(block));
    }
  }
  return pages;
}

export function markedSnippets(source) {
  const lines = source.split('\n');
  const texts = new Map();
  const open = '// docs-snippet: ';
  for (let i = 0; i < lines.length; i++) {
    const bare = lines[i].trim();
    if (!bare.startsWith(open)) continue;
    const key = bare.slice(open.length);
    const part = [];
    for (i++; i < lines.length && lines[i].trim() !== '// docs-snippet-end'; i++) part.push(lines[i]);
    texts.set(key, (texts.get(key) ?? '') + normalize(part));
  }
  return [...texts].map(([key, text]) => ({ page: key.split(' ')[0], key, text }));
}

export function excused(source) {
  const start = source.indexOf('const std::vector<Excused> kExcused = {');
  if (start < 0) return [];
  const body = source.slice(start, source.indexOf('};', start));
  return [...body.matchAll(/\{\s*"([^"]+)",\s*"((?:[^"\\]|\\.)*)",/g)]
    .map((m) => ({ page: m[1], first: m[2].replace(/\\(.)/g, '$1') }));
}

export function problems(docs, test) {
  const found = [];
  if (!existsSync(test)) return [`${test} is missing`];
  const source = readFileSync(test, 'utf8');
  const pages = docsSnippets(docs);
  const marked = markedSnippets(source);
  const allowed = excused(source);
  for (const { page, key, text } of marked) {
    if (!(pages.get(page) ?? []).includes(text)) {
      found.push(`${key}: the snippet DocsSnippetsTest.cpp marks is no longer on ${page}`);
    }
  }
  for (const [page, blocks] of pages) {
    for (const block of blocks) {
      if (marked.some((m) => m.page === page && m.text === block)) continue;
      const first = block.split('\n')[0];
      if (allowed.some((e) => e.page === page && e.first === first)) continue;
      found.push(`${page}: a C++ snippet has no test in DocsSnippetsTest.cpp, starting "${first}"`);
    }
  }
  return found;
}

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  const found = problems(DOCS, TEST);
  for (const problem of found) console.error(problem);
  if (found.length) {
    console.error(`\n${found.length} C++ snippet(s) differ from ${relative(CORE, TEST)}. ` +
      'Update the marked snippet there and run the tests/robot/cpp_docs tests.');
    process.exitCode = 1;
  } else {
    console.log('check-cpp-snippets: every C++ snippet is compiled and run by DocsSnippetsTest.cpp');
  }
}
