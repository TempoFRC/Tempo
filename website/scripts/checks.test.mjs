import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdtemp, mkdir, writeFile, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { test } from 'node:test';

const scripts = fileURLToPath(new URL('./', import.meta.url));

async function tree(files) {
  const root = await mkdtemp(join(tmpdir(), 'tempo-docs-check-'));
  for (const [path, content] of Object.entries(files)) {
    await mkdir(dirname(join(root, path)), { recursive: true });
    await writeFile(join(root, path), content);
  }
  return root;
}

function run(script, ...args) {
  const result = spawnSync(process.execPath, [join(scripts, script), ...args], { encoding: 'utf8' });
  return { status: result.status, output: result.stdout + result.stderr };
}

const bindings = {
  'java/src/main/java/com/tempo/Composer.java': `package com.tempo;
public class Composer {
  public static NamedBuilder named(String name) { return null; }
  public static Composer startAt(Pose2d start) { return null; }
  public Composer to(Pose2d target) { return this; }
  public record Waypoint(double x, double y) {}
}
`,
  'python/tempo/__init__.py': 'from .composer import Composer\n',
  'python/tempo/composer.py': `class Composer:
    @classmethod
    def named(cls, name):
        return cls()

    def __init__(self):
        self.callback = None
        self.pairs = {}

    def start_at(self, start):
        return self

    def to(self, target):
        return self

    @property
    def progress(self):
        return self.pairs.items()
`,
  'cpp/include/tempo/composer.h': `namespace tempo {
namespace speed { struct Fast {}; }
class Composer {
 public:
  static NamedBuilder named(std::string name);
  static Composer start_at(Pose2d start);
  Composer& to(Pose2d target);
  bool is_complete() const;
};
}
`,
};

const fence = (lang, code) => '```' + lang + '\n' + code + '\n```\n';

test('check-api accepts fences whose names exist in the bindings', async (t) => {
  const core = await tree(bindings);
  const docs = await tree({
    'src/content/docs/good.mdx': [
      fence('java', 'import com.tempo.Composer;\nvar route = Composer.named("Taxi").startAt(start).to(target);\nvar w = new Composer.Waypoint(1, 2); w.x();'),
      fence('python', 'from tempo import Composer\nroute = Composer.named("Taxi").start_at(start).to(target)\nroute.callback()'),
      fence('cpp', '#include <tempo/composer.h>\nauto route = tempo::Composer::named("Taxi").start_at(start).to(target);\nif (route->is_complete()) {}\ntempo::speed::Fast fast;'),
    ].join('\n'),
  });
  t.after(() => Promise.all([rm(core, { recursive: true }), rm(docs, { recursive: true })]));
  const { status, output } = run('check-api.mjs', core, docs);
  assert.equal(status, 0, output);
  assert.match(output, /^OK: every fence call/m);
});

test('check-api refuses a Composer name after its start in every language', async (t) => {
  const core = await tree(bindings);
  const docs = await tree({
    'src/content/docs/old.mdx': [
      fence('java', 'Composer.startAt(start).to(target).named("Taxi");'),
      fence('python', '(Composer.start_at(start).named("Taxi").to(target))'),
      fence('cpp', 'tempo::Composer::start_at(start).to(target).named("Taxi");'),
      fence('java', 'Tempo.to(target).named("Taxi");'),
      fence('python', 'Tempo.to(target).named("Taxi")'),
      fence('cpp', 'tempo::Tempo::to(target).named("Taxi");'),
    ].join('\n'),
  });
  t.after(() => Promise.all([rm(core, { recursive: true }), rm(docs, { recursive: true })]));
  const { status, output } = run('check-api.mjs', core, docs);
  assert.equal(status, 1, output);
  assert.match(output, /Composer\.named\("Taxi"\)\.startAt\(START\)/);
  assert.match(output, /Composer\.named\("Taxi"\)\.start_at\(START\)/);
  assert.match(output, /Composer::named\("Taxi"\)\.start_at\(START\)/);
  assert.equal((output.match(/\.named\(\.\.\.\) must precede the start/g) ?? []).length, 6);
  assert.match(output, /Composer\.named\("Taxi"\)\.to\(TARGET\)/);
  assert.match(output, /Composer::named\("Taxi"\)\.to\(TARGET\)/);
});

test('check-api reports dead calls, types, imports, includes, namespaces and arrow calls', async (t) => {
  const core = await tree(bindings);
  const docs = await tree({
    'src/content/docs/bad.mdx': [
      fence('java', 'import com.tempo.Missing;\nComposer.startAt(start).gone();\nNoSuchType.of(1);'),
      fence('python', 'from tempo.missing import thing\nroute.pairs.items()\nroute.vanished()'),
      fence('cpp', '#include <tempo/missing.h>\nroute->no_such_call();\ntempo::nowhere::Thing t;\ntempo::speed::absent();'),
    ].join('\n'),
  });
  t.after(() => Promise.all([rm(core, { recursive: true }), rm(docs, { recursive: true })]));
  const { status, output } = run('check-api.mjs', core, docs);
  assert.equal(status, 1, output);
  for (const line of [
    'bad.mdx  [java]  .gone(',
    'bad.mdx  [java]  NoSuchType.  (no such type in the java binding)',
    'bad.mdx  [java]  import com.tempo.Missing;  (no such java source)',
    'bad.mdx  [python]  .items(',
    'bad.mdx  [python]  .vanished(',
    'bad.mdx  [python]  tempo.missing  (no such python module)',
    'bad.mdx  [cpp]  .no_such_call(',
    'bad.mdx  [cpp]  #include <tempo/missing.h>  (no such header)',
    'bad.mdx  [cpp]  tempo::nowhere  (no such namespace, type, or free function)',
    'bad.mdx  [cpp]  tempo::...::absent(  (no such free function or member)',
  ]) assert.ok(output.includes(line), `expected "${line}" in:\n${output}`);
  assert.match(output, /^10 unknown name\(s\)/m);
});

const page = (body) => `<html><body>${body}</body></html>`;

test('check-links accepts a site whose pages, fragments and assets resolve', async (t) => {
  const dist = await tree({
    'index.html': page('<a href="/guide/">g</a> <a href="/guide/#steps">s</a> <a href="#top">t</a> <h1 id="top">x</h1> <img src="/_astro/pic.png"> <a href="https://example.com/x">e</a> <a href="mailto:a@b.c">m</a>'),
    'guide/index.html': page('<h2 id="steps">steps</h2> <a href="/">home</a> <script src="/_astro/app.js"></script>'),
    '_astro/pic.png': 'png',
    '_astro/app.js': 'js',
  });
  t.after(() => rm(dist, { recursive: true }));
  const { status, output } = run('check-links.mjs', dist);
  assert.equal(status, 0, output);
  assert.match(output, /^OK: all internal links resolve \(2 pages scanned, 2 fragment links verified\)/m);
});

test('check-links reports missing pages, fragments, assets and relative references', async (t) => {
  const dist = await tree({
    'index.html': page('<a href="/missing/">m</a> <a href="/guide/#gone">f</a> <a href="#nowhere">n</a> <img src="/_astro/lost.png"> <a href="guide/">r</a> <script src="/_astro/lost.js"></script>'),
    'guide/index.html': page('<h2 id="steps">steps</h2>'),
  });
  t.after(() => rm(dist, { recursive: true }));
  const { status, output } = run('check-links.mjs', dist);
  assert.equal(status, 1, output);
  for (const line of [
    'index.html -> /missing/',
    'index.html -> /guide/#gone (page exists, but no id="gone" in guide/index.html)',
    'index.html -> #nowhere (no id="nowhere" on this page)',
    'index.html -> /_astro/lost.png (asset missing)',
    'index.html -> /_astro/lost.js (asset missing)',
    'index.html -> href="guide/" (relative reference)',
  ]) assert.ok(output.includes(line), `expected "${line}" in:\n${output}`);
  assert.match(output, /BROKEN INTERNAL LINKS \(6\)/);
});

test('check-links refuses to run without a build', async (t) => {
  const root = await mkdtemp(join(tmpdir(), 'tempo-docs-check-'));
  t.after(() => rm(root, { recursive: true }));
  const { status, output } = run('check-links.mjs', join(root, 'dist'));
  assert.equal(status, 1);
  assert.match(output, /dist\/ missing/);
});

test('check-glyphs accepts ASCII prose and ignores fenced code', async (t) => {
  const docs = await tree({
    'plain.mdx': '---\ntitle: Plain\n---\n\nA hyphen - a colon: and "straight" quotes...\n\n```text\nbox ─ and dash — inside a fence\n```\n',
  });
  t.after(() => rm(docs, { recursive: true }));
  const { status, output } = run('check-glyphs.mjs', docs);
  assert.equal(status, 0, output);
  assert.match(output, /^OK: prose in 1 pages/m);
});

test('check-glyphs reports each typographic glyph with its line and column', async (t) => {
  const docs = await tree({
    'fancy.md': 'Line one\nan em — dash and “curly”\n```\n… fenced\n```\nbox │ here…\n',
  });
  t.after(() => rm(docs, { recursive: true }));
  const { status, output } = run('check-glyphs.mjs', docs);
  assert.equal(status, 1, output);
  for (const line of [
    'fancy.md:2:7  em dash U+2014',
    'fancy.md:2:18  curly quote U+201C',
    'fancy.md:2:24  curly quote U+201D',
    'fancy.md:6:5  box-drawing character U+2502',
    'fancy.md:6:11  ellipsis U+2026',
  ]) assert.ok(output.includes(line), `expected "${line}" in:\n${output}`);
  assert.match(output, /TYPOGRAPHIC GLYPHS IN PROSE \(5\)/);
});

// a repository with one docs page and the simulation test that marks its snippets.
function snippetTree(page, test) {
  return tree({
    'website/src/content/docs/build/page.mdx': page,
    'tests/robot/cpp_docs/src/test/cpp/sim/DocsSnippetsTest.cpp': test,
  });
}

const snippetPage = '# Page\n\n```cpp\n#include <tempo/Composer.h>\n\nroute.to(1.0, 2.0)\n    .run_after(score_.get());\n```\n';

test('check-cpp-snippets accepts a snippet the simulation test marks, indent and includes aside', async (t) => {
  const root = await snippetTree(snippetPage,
    'void f() {\n  // docs-snippet: build/page.mdx\n  route.to(1.0, 2.0)\n      .run_after(score_.get());\n  // docs-snippet-end\n}\n');
  t.after(() => rm(root, { recursive: true }));
  const { status, output } = run('check-cpp-snippets.mjs', root, join(root, 'website'));
  assert.equal(status, 0, output);
});

test('check-cpp-snippets reports a changed snippet and an untested one', async (t) => {
  const root = await snippetTree(snippetPage + '\n```cpp\nauto other = 1;\n```\n',
    '// docs-snippet: build/page.mdx\nroute.to(1.0, 3.0)\n    .run_after(score_.get());\n// docs-snippet-end\n');
  t.after(() => rm(root, { recursive: true }));
  const { status, output } = run('check-cpp-snippets.mjs', root, join(root, 'website'));
  assert.equal(status, 1, output);
  assert.match(output, /build\/page\.mdx: the snippet DocsSnippetsTest\.cpp marks is no longer on build\/page\.mdx/);
  assert.match(output, /build\/page\.mdx: a C\+\+ snippet has no test in DocsSnippetsTest\.cpp, starting "route\.to\(1\.0, 2\.0\)"/);
  assert.match(output, /starting "auto other = 1;"/);
});

test('check-cpp-snippets accepts a snippet excused in the simulation test', async (t) => {
  const root = await snippetTree('```cpp\nauto other = 1;\n```\n',
    'const std::vector<Excused> kExcused = {\n    {"build/page.mdx", "auto other = 1;", "a reason"},\n};\n');
  t.after(() => rm(root, { recursive: true }));
  const { status, output } = run('check-cpp-snippets.mjs', root, join(root, 'website'));
  assert.equal(status, 0, output);
});
