// The user docs as plain Markdown, for /llms.txt and /llms-full.txt. Pages are
// read from the MDX sources the site renders and taken in sidebar order, so
// the text files change with every page edit and nav.ts change.
//
// The components flatten to Markdown:
// - CodeTabs: one block per language, Java, Python, then C++. A group of
//   fences tagged with their own language stays bare fences; a prose group,
//   or a pane holding more than its fence, gets a "Java:" label per pane;
// - YearTabs and AppTabs: every pane under a "WPILib 2026:" or "Desktop app:"
//   label;
// - LangOnly, and the `langs` of Callout and Fail: a "(Python only)" prefix;
// - Callout: a blockquote headed by its kind and title;
// - Fail: a list item with the symptom, the console message and the fix link;
// - GuideFigure: its alt text in brackets, then the caption;
// - ReleaseLink: a link to the release address, or its pending text;
// - imports, comments, HomeHero, FindTopic, SymptomIndex and HTML wrappers:
//   dropped, with any content of a wrapper kept.
// Links to site pages become absolute docs.tempofrc.com URLs.
import { desktop, gui, offlineBundle, pendingText, vendordep, type ReleaseLink } from './installLinks';
import { bookPageFor, frontPages, linkFor, pageLinks, sections, type DocSection } from './nav';

export const SITE = 'https://docs.tempofrc.com';

export interface DocsEntry { id: string; body?: string; data: { title: string; description?: string } }
export interface Chapter { section: DocSection; pages: DocsEntry[] }

export const pageUrl = (id: string) => (id === 'index' ? `${SITE}/` : `${SITE}/${id}/`);

// The pages between the Introduction and the first chapter, in sidebar order.
export function frontDocs(docs: DocsEntry[]): DocsEntry[] {
  const byHref = new Map(docs.map((doc) => [`/${doc.id}/`, doc]));
  return frontPages.map((link) => {
    const doc = byHref.get(linkFor(link));
    if (!doc) throw new Error(`nav.ts lists ${linkFor(link)}, which has no page`);
    return doc;
  });
}

// The sidebar's chapters with their pages, in reading order.
export function chapters(docs: DocsEntry[]): Chapter[] {
  const byHref = new Map(docs.map((doc) => [doc.id === 'index' ? '/' : `/${doc.id}/`, doc]));
  return sections.map((section) => ({
    section,
    pages: section.items.flatMap(pageLinks).map((link) => {
      const doc = byHref.get(linkFor(link));
      if (!doc) throw new Error(`nav.ts lists ${linkFor(link)}, which has no page`);
      return doc;
    }),
  }));
}

const LANGS: [string, string][] = [['java', 'Java'], ['python', 'Python'], ['cpp', 'C++']];
const YEARS: [string, string][] = [['y2026', 'WPILib 2026'], ['y2027', 'WPILib 2027']];
const APPS: [string, string][] = [['desktop', 'Desktop app'], ['browser', 'In the browser']];
// The labels Callout.astro prints for each kind.
const KINDS: Record<string, string> = { info: 'Note', warn: 'Warning', tip: 'Tip', danger: 'Danger', math: 'Math' };
const RELEASE_LINKS: Record<string, unknown> = { gui, desktop, vendordep, offlineBundle };
const DROPPED = new Set(['HomeHero', 'FindTopic', 'SymptomIndex']);

type Attrs = Record<string, string | true>;
type Node =
  | { kind: 'text'; lines: string[] }
  | { kind: 'fence'; lang: string; lines: string[] }
  | { kind: 'element'; name: string; attrs: Attrs; indent: number; children: Node[] };

const ATTR = String.raw`\s+[\w-]+(?:=(?:"[^"]*"|'[^']*'|\{[^}]*\}))?`;
// A tag alone on its line opens or closes a block; any other tag is inline.
const OPEN = new RegExp(String.raw`^<([A-Za-z][\w.]*)((?:${ATTR})*)\s*(/?)>$`);
const CLOSE = /^<\/([A-Za-z][\w.]*)>$/;
const FENCE = /^(`{3,}|~{3,})(.*)$/;
const TAG = new RegExp(String.raw`<(/?)([A-Za-z][\w.]*)((?:${ATTR})*)\s*(/?)>`, 'g');
const IMPORT = /^import\s.*\sfrom\s+['"][^'"]+['"];?\s*$|^import\s+['"][^'"]+['"];?\s*$/;
const CODE_SPAN = /(`+)[\s\S]*?[^`]\1(?!`)/g;
// Marks where an inline LangOnly label starts, until the spacing is settled.
const MARK = '\u0000';
const ENTITIES: Record<string, string> = { quot: '"', amp: '&', lt: '<', gt: '>', apos: "'", nbsp: ' ', '#39': "'" };

function attrsOf(source: string): Attrs {
  const attrs: Attrs = {};
  for (const m of source.matchAll(/([\w-]+)(?:=(?:"([^"]*)"|'([^']*)'|\{([^}]*)\}))?/g)) {
    attrs[m[1]] = m[2] ?? m[3] ?? (m[4] !== undefined ? `{${m[4]}}` : true);
  }
  return attrs;
}
const text = (value: string | true | undefined) => (typeof value === 'string' ? decode(value) : '');
const decode = (value: string) => value.replace(/&(#39|[a-z]+);/g, (whole, name) => ENTITIES[name] ?? whole);
const indentOf = (line: string) => line.length - line.trimStart().length;
const dedent = (line: string, by: number) => line.slice(Math.min(by, indentOf(line)));

// The line that closes the block opened at `start`. A close tag alone on its
// line ends an inline element first when one of that name is still open.
function closing(lines: string[], start: number, name: string): number {
  let depth = 1;
  let inline = 0;
  for (let i = start + 1; i < lines.length; i++) {
    const trimmed = lines[i].trim();
    const fence = trimmed.match(FENCE);
    if (fence) {
      const close = new RegExp(`^${fence[1][0]}{${fence[1].length},}\\s*$`);
      while (++i < lines.length && !close.test(lines[i].trim()));
      continue;
    }
    const open = trimmed.match(OPEN);
    const close = trimmed.match(CLOSE);
    if (open && open[1] === name && !attrsOf(open[2]).inline) {
      if (!open[3]) depth++;
    } else if (close && close[1] === name) {
      if (inline > 0) inline--;
      else if (--depth === 0) return i;
    } else {
      for (const tag of trimmed.matchAll(TAG)) {
        if (tag[2] !== name || tag[4]) continue;
        inline += tag[1] ? -1 : 1;
      }
      inline = Math.max(inline, 0);
    }
  }
  throw new Error(`<${name}> at line ${start + 1} is never closed`);
}

function parse(lines: string[]): Node[] {
  const nodes: Node[] = [];
  let run: string[] = [];
  const flush = () => {
    if (run.length) nodes.push({ kind: 'text', lines: run });
    run = [];
  };
  for (let i = 0; i < lines.length; i++) {
    const line = lines[i];
    const trimmed = line.trim();
    const fence = trimmed.match(FENCE);
    if (fence) {
      flush();
      const close = new RegExp(`^${fence[1][0]}{${fence[1].length},}\\s*$`);
      const body = [line];
      while (++i < lines.length) {
        body.push(lines[i]);
        if (close.test(lines[i].trim())) break;
      }
      nodes.push({ kind: 'fence', lang: fence[2].trim().split(/\s/)[0], lines: body });
      continue;
    }
    const open = trimmed.match(OPEN);
    const attrs = open ? attrsOf(open[2]) : {};
    if (open && !attrs.inline) {
      flush();
      const indent = indentOf(line);
      if (open[3]) {
        nodes.push({ kind: 'element', name: open[1], attrs, indent, children: [] });
        continue;
      }
      // Children lose the tag's indent only as far as they all share it, so
      // a pane indented under its tag keeps its code's own indentation.
      const end = closing(lines, i, open[1]);
      const inner = lines.slice(i + 1, end);
      const shared = Math.min(indent, ...inner.filter((child) => child.trim()).map(indentOf));
      nodes.push({ kind: 'element', name: open[1], attrs, indent: shared,
        children: parse(inner.map((child) => dedent(child, shared))) });
      i = end;
      continue;
    }
    run.push(line);
  }
  flush();
  return nodes;
}

const only = (langs: string) => {
  const names = langs.split(/\s+/).filter(Boolean).map((key) => LANGS.find(([id]) => id === key)?.[1] ?? key);
  const list = names.length > 1 ? `${names.slice(0, -1).join(', ')} and ${names.at(-1)}` : names[0];
  return `(${list} only)`;
};

const trimBlank = (lines: string[]) => {
  let start = 0;
  let end = lines.length;
  while (start < end && !lines[start].trim()) start++;
  while (end > start && !lines[end - 1].trim()) end--;
  return lines.slice(start, end);
};

// Puts a label in front of the first line: after a heading's hashes or a list
// marker, on its own line before a fence, table or blockquote.
function prefixed(lines: string[], label: string): string[] {
  const out = trimBlank(lines);
  if (!out.length) return out;
  const marker = out[0].match(/^(\s*(?:#{1,6}|[-*+]|\d+\.)\s+)(.*)$/);
  if (marker) out[0] = `${marker[1]}${label} ${marker[2]}`;
  else if (/^\s*(?:`{3}|~{3}|\||>)/.test(out[0])) out.unshift(label, '');
  else out[0] = out[0].replace(/^(\s*)/, `$1${label} `);
  return out;
}

class Page {
  constructor(readonly url: string) {}

  absolute(href: string) {
    if (href.startsWith('#')) return this.url + href;
    if (href.startsWith('/')) return SITE + href;
    return href;
  }

  releaseLink(attrs: Attrs) {
    const path = typeof attrs.link === 'string' ? attrs.link.replace(/^\{|\}$/g, '').trim() : '';
    const link = path.split('.').reduce<unknown>((value, key) => (value as Record<string, unknown>)?.[key], RELEASE_LINKS) as ReleaseLink | undefined;
    if (!link || typeof link.url !== 'string') throw new Error(`ReleaseLink names ${path}, which installLinks.ts does not export`);
    if (!link.url) return pendingText;
    return attrs.show === 'url' ? link.url : `[${link.label}](${link.url})`;
  }

  // Prose between code spans: inline components, HTML tags, comments, links
  // and entities. `anchors` carries an <a> open in one piece of prose to its
  // close in a later one.
  prose(source: string, anchors: string[]) {
    return decode(source
      .replace(/\{\/\*[\s\S]*?\*\/\}/g, '')
      .replace(TAG, (whole, closeTag: string, name: string, attrSource: string) => {
        const attrs = attrsOf(attrSource);
        if (name === 'LangOnly') return closeTag ? '' : `${MARK}${only(text(attrs.langs))} `;
        if (name === 'ReleaseLink') return this.releaseLink(attrs);
        if (name === 'code') return '`';
        if (name === 'a') {
          if (!closeTag) {
            anchors.push(this.absolute(text(attrs.href)));
            return '[';
          }
          return `](${anchors.pop() ?? ''})`;
        }
        return '';
      })
      .replace(/\]\((\/(?!\/)|#)/g, (whole, lead: string) => `](${this.absolute(lead)}`));
  }

  inline(source: string) {
    const anchors: string[] = [];
    let out = '';
    let last = 0;
    for (const span of source.matchAll(CODE_SPAN)) {
      out += this.prose(source.slice(last, span.index!), anchors) + span[0];
      last = span.index! + span[0].length;
    }
    // An inline LangOnly label right after a word or another label gets a space.
    out += this.prose(source.slice(last), anchors);
    return out.replace(/([^\s([\u0000])?\u0000/g, (whole, before?: string) => (before ? `${before} ` : ''));
  }

  render(nodes: Node[]): string[] {
    return nodes.flatMap((node) => {
      if (node.kind === 'fence') return node.lines;
      if (node.kind === 'text') {
        const kept = node.lines.filter((line) => !IMPORT.test(line.trim()));
        return this.inline(kept.join('\n')).split('\n');
      }
      const pad = ' '.repeat(node.indent);
      return this.element(node).map((line) => (line.trim() ? pad + line : ''));
    });
  }

  panes(children: Node[]) {
    const panes = new Map<string, Node[]>();
    for (const child of children) {
      if (child.kind === 'element' && child.name === 'Fragment' && typeof child.attrs.slot === 'string') {
        panes.set(child.attrs.slot, child.children);
      }
    }
    return panes;
  }

  tabs(children: Node[], labels: [string, string][]) {
    const panes = this.panes(children);
    return labels.flatMap(([key, label]) => {
      const pane = panes.get(key);
      return pane ? [`${label}:`, '', ...trimBlank(this.render(pane)), ''] : [];
    });
  }

  element(node: Extract<Node, { kind: 'element' }>): string[] {
    const { name, attrs, children } = node;
    if (DROPPED.has(name)) return [];
    if (name === 'ReleaseLink') return [this.releaseLink(attrs)];
    if (name === 'CodeTabs') {
      const panes = this.panes(children);
      const bare = !attrs.prose && LANGS.every(([key]) => {
        const pane = panes.get(key)?.filter((child) => child.kind !== 'text' || child.lines.some((line) => line.trim()));
        return !pane || (pane.length === 1 && pane[0].kind === 'fence' && pane[0].lang === key);
      });
      if (!bare) return this.tabs(children, LANGS);
      return LANGS.flatMap(([key]) => (panes.has(key) ? [...trimBlank(this.render(panes.get(key)!)), ''] : []));
    }
    if (name === 'YearTabs') return this.tabs(children, YEARS);
    if (name === 'AppTabs') return this.tabs(children, APPS);
    if (name === 'LangOnly') return ['', ...prefixed(this.render(children), only(text(attrs.langs))), ''];
    if (name === 'Callout') {
      const kind = KINDS[text(attrs.type)] ?? text(attrs.type);
      const head = [kind, attrs.langs && only(text(attrs.langs))].filter(Boolean).join(' ');
      const title = text(attrs.title);
      const body = trimBlank(this.render(children)).map((line) => line.trimStart());
      return ['', `> **${head}${title ? `: ${title}` : ''}**`, '>', ...body.map((line) => (line ? `> ${line}` : '>')), ''];
    }
    if (name === 'Fail') {
      const href = text(attrs.href);
      const label = text(attrs.target)
        || (href.startsWith('#') ? 'this page' : bookPageFor(href.split('#')[0])?.label ?? href);
      const lines = [`- ${attrs.langs ? `${only(text(attrs.langs))} ` : ''}**${text(attrs.symptom)}**`];
      if (attrs.message) lines.push(`  - Message: \`${text(attrs.message)}\``);
      lines.push(`  - See: [${label}](${this.absolute(href)})`);
      const body = trimBlank(this.render(children));
      return [...lines, ...(body.length ? ['', ...body.map((line) => (line.trim() ? `  ${line}` : ''))] : []), ''];
    }
    if (name === 'GuideFigure') {
      const caption = text(attrs.caption);
      return ['', `[${text(attrs.alt)}]${caption ? ` ${caption}` : ''}`, ''];
    }
    return this.render(children);
  }
}

// One page as Markdown: its title, URL, description and body.
export function flatPage(doc: DocsEntry): string {
  const url = pageUrl(doc.id);
  const page = new Page(url);
  const body = page.render(parse((doc.body ?? '').split('\n')));
  const lines = [`# ${doc.data.title}`, '', `URL: ${url}`, ''];
  if (doc.data.description) lines.push(`> ${doc.data.description}`, '');
  return [...lines, ...body].map((line) => line.trimEnd()).join('\n').replace(/\n{3,}/g, '\n\n').trim() + '\n';
}
