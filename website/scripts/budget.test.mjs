import assert from 'node:assert/strict';
import { readFile, readdir, stat } from 'node:fs/promises';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';

// Post-build budgets over dist/. They fail when a change adds script or CSS to
// every page, loads search before it is opened, brings back a web font, or
// ships a screenshot without sized WebP candidates and reserved space.
// Measured on 2026-10-31: 10.3 KB of module script and 43 KB of CSS per page
// (before compression), a 153 KB user search index, a 165 KB Contributing
// index, and 192 KB for the largest page (the Contributing book's Core modules
// guide). The core module reference is split across five pages so that no
// single page approaches the HTML budget.
const dist = fileURLToPath(new URL('../dist/', import.meta.url));
const KB = 1024;
const BUDGET = { css: 48 * KB, js: 14 * KB, html: 220 * KB, index: 220 * KB };

async function htmlPages(directory = dist, pages = []) {
  for (const entry of await readdir(directory, { withFileTypes: true })) {
    const path = directory + entry.name;
    if (entry.isDirectory()) await htmlPages(path + '/', pages);
    else if (entry.name.endsWith('.html')) pages.push({ path: path.slice(dist.length), html: await readFile(path, 'utf8') });
  }
  return pages;
}

const size = async (route) => (await stat(dist + route.replace(/^\//, ''))).size;

test('every page stays inside its CSS, script and HTML budgets', async () => {
  for (const { path, html } of await htmlPages()) {
    let css = 0;
    for (const m of html.matchAll(/<link rel="stylesheet" href="(\/_astro\/[^"]+\.css)"/g)) css += await size(m[1]);
    let js = 0;
    for (const m of html.matchAll(/<script type="module" src="(\/_astro\/[^"]+\.js)"/g)) js += await size(m[1]);
    assert.ok(css < BUDGET.css, `${path} links ${css} bytes of CSS`);
    assert.ok(js < BUDGET.js, `${path} loads ${js} bytes of module script`);
    assert.ok(Buffer.byteLength(html) < BUDGET.html, `${path} is ${Buffer.byteLength(html)} bytes`);
    assert.equal((html.match(/<script type="module">/g) ?? []).length, 0, `${path} inlines a module script`);
  }
});

test('pages load no web font and no search code or index before search opens', async () => {
  const assets = await readdir(dist + '_astro');
  assert.deepEqual(assets.filter((name) => /\.(woff2?|ttf|otf)$/.test(name)), [], 'no font files are built');
  const css = (await Promise.all(assets.filter((name) => name.endsWith('.css')).map((name) => readFile(`${dist}_astro/${name}`, 'utf8')))).join('');
  assert.doesNotMatch(css, /@font-face/);
  const search = assets.find((name) => /^search\.[\w-]+\.js$/.test(name));
  assert.ok(search, 'search code is its own chunk');
  for (const { path, html } of await htmlPages()) {
    assert.doesNotMatch(html, /rel="preload" as="font"/, path);
    assert.ok(!html.includes(search), `${path} references the search chunk`);
    // A page may name the index in its prose (the docs-site guide does); no
    // attribute may load it.
    assert.doesNotMatch(html, /=["'][^"']*search-index\.json/, `${path} references the search index`);
  }
});

test('the search index fits its budget and every entry opens a real page and heading', async () => {
  assert.ok(await size('/search-index.json') < BUDGET.index);
  const entries = JSON.parse(await readFile(dist + 'search-index.json', 'utf8'));
  const kinds = new Set(entries.map((entry) => entry[0]));
  assert.deepEqual([...kinds].sort(), ['api', 'error', 'heading', 'page']);
  const pages = new Map();
  for (const [, , , href] of entries) {
    const [path, hash] = href.split('#');
    if (!pages.has(path)) pages.set(path, await readFile(`${dist}${path.slice(1)}index.html`, 'utf8'));
    if (hash) assert.ok(pages.get(path).includes(`id="${hash}"`), `${href} has no target`);
  }
  const api = entries.filter((entry) => entry[0] === 'api');
  assert.ok(api.some((entry) => entry[1].startsWith('originAlliance') && entry[5].includes('origin_alliance')), 'API entries carry snake_case');
  assert.ok(entries.some((entry) => entry[0] === 'error' && entry[1].startsWith('No matching distribution found')));
  const messages = entries.filter(([kind, , , href]) => kind === 'error' && href.startsWith('/error-messages/'));
  assert.ok(messages.some(([, title, , , detail]) => title.startsWith('[Tempo] background planning is off')
    && detail.includes('Remove inBackground(false)')));
  for (const [, title, , , detail] of messages) assert.ok(detail && detail !== title, title);
  assert.ok(entries.every((entry) => !entry[3].startsWith('/contributing/')), 'the user index leaves the contributor guides out');
});

test('the Contributing index fits its budget and every entry opens a contributor page and heading', async () => {
  assert.ok(await size('/contributing/search-index.json') < BUDGET.index);
  const entries = JSON.parse(await readFile(dist + 'contributing/search-index.json', 'utf8'));
  assert.deepEqual([...new Set(entries.map((entry) => entry[0]))].sort(), ['heading', 'page']);
  const pages = new Map();
  for (const [, , , href] of entries) {
    assert.ok(href.startsWith('/contributing/'), href);
    const [path, hash] = href.split('#');
    if (!pages.has(path)) pages.set(path, await readFile(`${dist}${path.slice(1)}index.html`, 'utf8'));
    if (hash) assert.ok(pages.get(path).includes(`id="${hash}"`), `${href} has no target`);
  }
  assert.ok(entries.some((entry) => entry[0] === 'heading' && entry[5].includes('plan_rejoin')), 'headings carry the code they cite');
});

test('screenshots are offered as WebP with reserved space, and only the hero loads eagerly', async () => {
  let pictures = 0;
  for (const { path, html } of await htmlPages()) {
    for (const m of html.matchAll(/<img [^>]*src="(\/_astro\/[^"]+\.png)"[^>]*>/g)) {
      const tag = m[0];
      const before = html.slice(Math.max(0, m.index - 1600), m.index);
      const picture = before.lastIndexOf('<picture>');
      assert.ok(picture !== -1 && before.slice(picture).includes('type="image/webp"'), `${path}: ${m[1]} has no WebP source`);
      for (const candidate of before.slice(picture).matchAll(/(\/_astro\/[^" ]+\.webp) \d+w/g)) {
        assert.ok(await size(candidate[1]) < 100 * KB, candidate[1]);
      }
      assert.match(tag, /width="\d+"/, `${path}: ${m[1]} has no width`);
      assert.match(tag, /height="\d+"/, `${path}: ${m[1]} has no height`);
      if (path === 'index.html') assert.match(tag, /fetchpriority="high"/, 'the hero screenshot loads at high priority');
      else assert.match(tag, /loading="lazy"/, `${path}: ${m[1]} loads eagerly`);
      pictures++;
    }
  }
  assert.ok(pictures >= 3, 'the hero and the GUI guides carry their screenshots');
});

test('hashed assets are cached for a year', async () => {
  const headers = await readFile(dist + '_headers', 'utf8');
  assert.match(headers, /^\/_astro\/\*\n\s+Cache-Control: public, max-age=31536000, immutable$/m);
});
