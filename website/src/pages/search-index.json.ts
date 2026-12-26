// The search index, built from the MDX sources at build time and fetched by
// the search palette on first use. Entries are pages, headings, API methods
// (camelCase with a snake_case alias) and console messages. Each entry is
// [kind, title, trail, href, detail, extra search text]. The Contributing book
// has its own index (contributing/search-index.json.ts), so user searches stay
// within the user docs.
import type { APIRoute } from 'astro';
import { getCollection, render } from 'astro:content';
import { bookPageFor } from '../nav';

type Kind = 'page' | 'heading' | 'api' | 'error';
type Entry = [Kind, string, string, string, string, string];

const snake = (name: string) => name.replace(/([a-z0-9])([A-Z])/g, '$1_$2').toLowerCase();
const plain = (markdown: string) => markdown
  .replace(/<[^>]+>/g, '')
  .replace(/\[([^\]]*)\]\([^)]*\)/g, '$1')
  .replace(/\*\*|`/g, '')
  .trim();
const cells = (row: string) => {
  const out: string[] = [];
  let cell = '';
  let code = false;
  for (const ch of row.trim().replace(/^\|/, '').replace(/\|$/, '')) {
    if (ch === '`') code = !code;
    if (ch === '|' && !code) { out.push(cell.trim()); cell = ''; } else cell += ch;
  }
  out.push(cell.trim());
  return out;
};
// A console message: a [Tempo] line, or a long sentence-shaped string in code.
const isMessage = (text: string) => /^\[Tempo\] \S/.test(text)
  || (text.length >= 26 && /\s/.test(text) && !/[(){};=<>]/.test(text) && /^[A-Z]/.test(text));
const API_HEADS = new Set(['Method', 'Factory', 'Java', 'Factories']);

export const GET: APIRoute = async () => {
  const entries: Entry[] = [];
  const seen = new Set<string>();
  const add = (entry: Entry) => {
    const key = `${entry[0]}|${entry[1]}|${entry[0] === 'error' ? '' : entry[3]}`;
    if (seen.has(key)) return;
    seen.add(key);
    entries.push(entry);
  };
  const docs = (await getCollection('docs')).sort((a, b) => a.id.localeCompare(b.id));
  for (const doc of docs) {
    const href = doc.id === 'index' ? '/' : `/${doc.id}/`;
    const book = bookPageFor(href);
    const title = doc.data.title === 'Tempo' ? 'Introduction' : doc.data.title;
    const trail = book ? [book.section.label, book.group?.label].filter(Boolean).join(' › ') : '';
    add(['page', book ? `${book.num} ${title}` : title, trail, href, doc.data.description ?? '', '']);

    const { headings } = await render(doc);
    let heading = { text: title, slug: '' };
    let headingIndex = 0;
    let fence: { lang: string; lines: string[] } | null = null;
    let table: string[] = [];
    const where = () => `${href}${heading.slug ? `#${heading.slug}` : ''}`;
    const crumb = () => `${title}${heading.slug ? ` › ${heading.text}` : ''}`;
    const headingEntry = () => entries.find((entry) => entry[0] === 'heading' && entry[3] === where());
    const feed = (words: string[]) => {
      const entry = headingEntry();
      if (!entry || !words.length) return;
      const known = new Set(entry[5].split(' '));
      entry[5] = [...known, ...words.filter((word) => !known.has(word))].join(' ').trim();
    };
    const flushTable = () => {
      if (table.length < 2) { table = []; return; }
      const rows = table.filter((row) => !/^\|?[\s:|-]+\|?$/.test(row)).map(cells);
      const head = rows[0].map(plain);
      const message = head.indexOf('Message');
      for (const row of rows.slice(1)) {
        if (message >= 0) {
          const detail = plain(row[message === 0 ? 1 : 0] ?? '');
          for (const m of (row[message] ?? '').matchAll(/`([^`]+)`/g)) add(['error', m[1], crumb(), where(), detail, '']);
        }
        if (doc.id.startsWith('reference/') && API_HEADS.has(head[0])) {
          for (const m of (row[0] ?? '').matchAll(/`([^`]+)`/g)) {
            const name = m[1].replace(/\(.*$/, '').replace(/^.*[.:]/, '');
            if (!/^[A-Za-z_]\w*$/.test(name)) continue;
            add(['api', m[1], `${title} › ${heading.text}`, where(), plain(row.at(-1) ?? ''), `${name} ${snake(name)}`]);
          }
        }
      }
      table = [];
    };
    for (const line of (doc.body ?? '').split('\n')) {
      const trimmed = line.trim();
      if (fence) {
        if (/^```/.test(trimmed)) {
          const code = fence.lines.join('\n');
          if (['text', 'console', ''].includes(fence.lang) && code && !/^\w+ = /.test(code)) {
            add(['error', code.split('\n')[0].trim(), crumb(), where(), heading.text, code.slice(0, 400)]);
          }
          feed([...new Set([...code.matchAll(/\.(\w+)\(/g)].map((m) => m[1]))]);
          fence = null;
        } else fence.lines.push(line);
        continue;
      }
      const open = trimmed.match(/^```(\S*)/);
      if (open) { flushTable(); fence = { lang: open[1], lines: [] }; continue; }
      if (trimmed.startsWith('|')) { table.push(trimmed); continue; }
      flushTable();
      const h = line.match(/^(#{2,4})\s+(.+)$/);
      if (h) {
        const rendered = headings[headingIndex++];
        heading = { text: rendered?.text ?? plain(h[2]), slug: rendered?.slug ?? '' };
        if (h[1].length <= 3) add(['heading', heading.text, title, where(), '', '']);
        continue;
      }
      for (const m of line.matchAll(/message="([^"]+)"/g)) add(['error', m[1], `${title} › If it fails...`, `${href}#if-it-fails`, '', '']);
      for (const m of line.matchAll(/`([^`]+)`/g)) {
        if (isMessage(m[1])) add(['error', m[1], crumb(), where(), heading.text, '']);
        feed([m[1]]);
      }
    }
    flushTable();
  }
  return new Response(JSON.stringify(entries), { headers: { 'Content-Type': 'application/json' } });
};
