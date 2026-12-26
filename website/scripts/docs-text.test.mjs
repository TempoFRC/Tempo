import assert from 'node:assert/strict';
import { existsSync, readFileSync } from 'node:fs';
import { test } from 'node:test';
import { fileURLToPath } from 'node:url';
import { sections, frontPages, pageLinks, linkFor } from '../src/nav.ts';

// Post-build checks on the two plain-text exports of the user docs: /llms.txt
// lists every sidebar page with its description, and /llms-full.txt holds
// every page flattened to Markdown, with no MDX left in its prose.
const dist = fileURLToPath(new URL('../dist/', import.meta.url));
const docs = new URL('../src/content/docs/', import.meta.url);
const SITE = 'https://docs.tempofrc.com';

const read = (name) => readFileSync(dist + name, 'utf8');
const frontmatter = (href) => {
  const slug = href.replace(/^\/|\/$/g, '');
  const file = (slug ? [`${slug}.mdx`, `${slug}/index.mdx`] : ['index.mdx']).map((name) => new URL(name, docs)).find(existsSync);
  assert.ok(file, `${href} has no MDX source`);
  const source = readFileSync(file, 'utf8');
  const head = source.match(/^---\n([\s\S]*?)\n---/)[1];
  const field = (name) => head.match(new RegExp(`^${name}:\\s*(.+)$`, 'm'))?.[1].trim().replace(/^(['"])(.*)\1$/, '$2');
  return { title: field('title'), description: field('description'), source };
};
const sidebarPages = sections.flatMap((section) => section.items.flatMap(pageLinks)
  .map((link) => ({ section, href: linkFor(link), ...frontmatter(linkFor(link)) })));
// Lines outside fenced code, with inline code spans blanked.
const prose = (text) => {
  const lines = [];
  let fence = null;
  for (const line of text.split('\n')) {
    const marker = line.trim().match(/^(`{3,}|~{3,})/);
    if (fence) {
      if (marker && marker[1][0] === fence[0] && marker[1].length >= fence.length && !line.trim().slice(marker[1].length).trim()) fence = null;
      continue;
    }
    if (marker) { fence = marker[1]; continue; }
    lines.push(line.replace(/(`+)[\s\S]*?[^`]\1(?!`)/g, '``'));
  }
  return lines;
};
const fenceLangs = (text) => [...text.matchAll(/^\s*```(\w*)/gm)].map((m) => m[1]).filter((_, index) => index % 2 === 0);
const pageSection = (full, url) => {
  const start = full.indexOf(`\nURL: ${url}\n`);
  assert.ok(start > 0, `${url} is missing`);
  const next = full.indexOf('\nURL: ', start + 1);
  return full.slice(start, next < 0 ? undefined : full.lastIndexOf('\n# ', next));
};

test('both files are built', () => {
  for (const name of ['llms.txt', 'llms-full.txt']) {
    assert.ok(existsSync(dist + name), `${name} is built`);
    assert.match(read(name), /^# Tempo\n/, `${name} starts with the site's H1`);
  }
});

test('llms.txt has the summary, one section per chapter in sidebar order, and every page with its description', () => {
  const index = read('llms.txt');
  const home = frontmatter('/');
  assert.ok(index.startsWith(`# Tempo\n\n> ${home.description}\n`), 'the summary is the Introduction description');
  const headings = [...index.matchAll(/^## (.+)$/gm)].map((m) => m[1]);
  assert.deepEqual(headings, [...sections.map((section) => section.label), 'Optional']);
  for (const page of sidebarPages) {
    assert.ok(page.description, `${page.href} has a description`);
    const line = `- [${page.title}](${SITE}${page.href}): ${page.description}`;
    const chapter = index.slice(index.indexOf(`\n## ${page.section.label}\n`));
    assert.ok(chapter.slice(0, chapter.indexOf('\n## ', 1)).includes(line + '\n'), `${page.href} is listed under ${page.section.label}`);
  }
  const beforeChapters = index.slice(0, index.indexOf('\n## '));
  for (const link of frontPages) {
    const page = frontmatter(linkFor(link));
    assert.ok(beforeChapters.includes(`- [${page.title}](${SITE}${linkFor(link)}): ${page.description}\n`), `${linkFor(link)} is listed before the first chapter`);
  }
  const optional = index.slice(index.indexOf('\n## Optional\n'));
  assert.ok(optional.includes(`](${SITE}/llms-full.txt): `), 'the Optional section links the full text');
  assert.ok(!index.includes('/contributing/'), 'the Contributing book is left out');
});

test('llms-full.txt holds every page in sidebar order with no MDX left in its prose', () => {
  const full = read('llms-full.txt');
  let last = -1;
  for (const link of frontPages) {
    const at = full.indexOf(`\n# ${frontmatter(linkFor(link)).title}\n\nURL: ${SITE}${linkFor(link)}\n`);
    assert.ok(at > last, `${linkFor(link)} comes before the chapters`);
    last = at;
  }
  for (const page of sidebarPages) {
    const at = full.indexOf(`\n# ${page.title}\n\nURL: ${SITE}${page.href}\n`);
    assert.ok(at > last, `${page.href} follows the page before it`);
    last = at;
  }
  assert.ok(!full.includes(`URL: ${SITE}/contributing/`), 'the Contributing book is left out');
  for (const line of prose(full)) {
    assert.doesNotMatch(line, /^\s*(?:<CodeTabs|<LangOnly|import |\{\/\*)/, line);
    assert.doesNotMatch(line, /<\/?[A-Z][\w.]*[\s/>]|\{\/\*|\]\(\/(?!\/)|href="\//, line);
  }
});

test('code tabs come out as fenced blocks, Java first', () => {
  const full = read('llms-full.txt');
  for (const page of [frontmatter('/'), ...sidebarPages]) {
    const url = page.href ? `${SITE}${page.href}` : `${SITE}/`;
    assert.deepEqual(fenceLangs(pageSection(full, url)), fenceLangs(page.source.replace(/^---\n[\s\S]*?\n---\n/, '')), `${url} keeps every fence`);
  }
  const setup = pageSection(full, `${SITE}/getting-started/robot-setup/`);
  assert.deepEqual(fenceLangs(setup).filter((lang) => ['java', 'python', 'cpp'].includes(lang)).slice(0, 3), ['java', 'python', 'cpp']);
  assert.match(full, /^Java:\n\n[\s\S]*?^Python:\n\n[\s\S]*?^C\+\+:\n/m, 'prose tabs are labeled');
  assert.match(full, /^WPILib 2026:\n\n[\s\S]*?^WPILib 2027:\n/m, 'year tabs are labeled');
});

test('every docs.tempofrc.com link in both files opens a built page and fragment', () => {
  const ids = new Map();
  for (const name of ['llms.txt', 'llms-full.txt']) {
    for (const [, path, hash] of read(name).matchAll(/https:\/\/docs\.tempofrc\.com(\/[^\s)#]*)(?:#([^\s)]+))?/g)) {
      const file = path.endsWith('/') ? `${path.slice(1)}index.html` : path.slice(1);
      assert.ok(existsSync(dist + file), `${name} links ${path}, which is not built`);
      if (!hash) continue;
      if (!ids.has(file)) ids.set(file, new Set([...read(file).matchAll(/\sid="([^"]*)"/g)].map((m) => m[1])));
      assert.ok(ids.get(file).has(hash), `${name} links ${path}#${hash}, which has no target`);
    }
  }
});
