// Page-content transforms that keep the MDX plain:
// - a step heading "## 1. Open Tempo's GUI" (or "## 2b. ...") renders its
//   number in its own span;
// - every h2, h3 and h4 with an id ends in a link to itself, which
//   scripts/docs.ts copies on click;
// - every table sits in a bordered wrapper that scrolls sideways;
// - table rows whose first column is "Language" carry data-lang-only;
// - a first column holding long pieces of code, such as console messages, is
//   marked long-code and wraps;
// - headings inside an element with a `langs` attribute (LangOnly, Fail,
//   Callout) are recorded in the page's remark frontmatter as `langHeadings`,
//   so "On this page" and the symptom index can hide them with their section.
// Heading ids come from Astro's own rehypeHeadingIds, run here first so the
// recorded ids are the ones the page uses.
import { rehypeHeadingIds } from '@astrojs/markdown-remark';
import { visit } from 'unist-util-visit';

const LANGS = { java: 'java', python: 'python', cpp: 'cpp' };
const isHeading = (node) => node.type === 'element' && /^h[1-6]$/.test(node.tagName);
const langsOf = (node) => {
  if (node.type !== 'mdxJsxFlowElement' && node.type !== 'mdxJsxTextElement') return undefined;
  const attr = node.attributes?.find((a) => a.type === 'mdxJsxAttribute' && a.name === 'langs');
  return typeof attr?.value === 'string' ? attr.value : undefined;
};
const textOf = (node) => (node.type === 'text' ? node.value : (node.children ?? []).map(textOf).join(''));

function numberStepHeading(node) {
  if (node.tagName !== 'h2') return;
  const first = node.children[0];
  const m = first?.type === 'text' && first.value.match(/^(\d+[a-z]?)\.\s+/);
  if (!m) return;
  first.value = first.value.slice(m[0].length);
  node.children.unshift(
    { type: 'element', tagName: 'span', properties: { className: ['h-num'] }, children: [{ type: 'text', value: `${m[1]}.` }] },
    { type: 'text', value: ' ' },
  );
}

// The link carries no text, so the heading's text in "On this page" and the
// search index stays the heading alone; custom.css draws its icon.
function linkHeading(node) {
  const id = node.properties?.id;
  if (!id || !/^h[234]$/.test(node.tagName)) return;
  node.children.push({ type: 'element', tagName: 'a', properties: { className: ['h-anchor'], href: `#${id}`, ariaLabel: 'Copy link to this section' },
    children: [] });
}

function tagLanguageRows(table) {
  let head;
  visit(table, (node) => { if (!head && node.type === 'element' && node.tagName === 'th') head = node; });
  if (!head || textOf(head).trim() !== 'Language') return;
  visit(table, (node) => {
    if (node.type !== 'element' || node.tagName !== 'tr') return;
    const cell = node.children.find((child) => child.type === 'element' && child.tagName === 'td');
    if (!cell) return;
    const label = textOf(cell);
    const langs = [/Java/.test(label) && 'java', /Python/.test(label) && 'python', /C\+\+/.test(label) && 'cpp'].filter(Boolean);
    if (langs.length) node.properties['data-lang-only'] = langs.join(' ');
  });
}

// past this many characters a first-column code cell takes width from the
// columns beside it, so every code cell in that column wraps; a table of short
// API names stays on one line.
const LONG_CODE = 60;

function markLongCode(table) {
  const cells = [];
  visit(table, (node) => {
    if (node.type !== 'element' || node.tagName !== 'tr') return;
    const cell = node.children.find((child) => child.type === 'element');
    if (cell?.tagName !== 'td') return;
    const content = cell.children.filter((child) => child.type !== 'text' || child.value.trim());
    if (content.length === 1 && content[0].tagName === 'code') cells.push({ cell, length: textOf(content[0]).length });
  });
  if (!cells.some(({ length }) => length > LONG_CODE)) return;
  for (const { cell } of cells) cell.properties.className = [...(cell.properties.className ?? []), 'long-code'];
}

export default function rehypeDocs() {
  const ids = rehypeHeadingIds();
  return (tree, file) => {
    ids(tree, file);
    const langHeadings = {};
    const walk = (node, langs) => {
      const own = langsOf(node);
      const scope = own ? own.split(/\s+/).filter((l) => LANGS[l]).join(' ') : langs;
      if (isHeading(node)) {
        if (scope) langHeadings[node.properties.id] = scope;
        numberStepHeading(node);
        linkHeading(node);
      }
      if (node.type === 'element' && node.tagName === 'table') {
        tagLanguageRows(node);
        markLongCode(node);
      }
      if (node.children) {
        const classes = node.properties?.className ?? [];
        if (!classes.includes('table-wrap')) node.children = node.children.map((child) => (child.type === 'element' && child.tagName === 'table'
          ? { type: 'element', tagName: 'div', properties: { className: ['table-wrap'] }, children: [child] }
          : child));
        for (const child of node.children) walk(child, scope);
      }
    };
    walk(tree, '');
    file.data.astro ??= {};
    file.data.astro.frontmatter ??= {};
    file.data.astro.frontmatter.langHeadings = langHeadings;
    return tree;
  };
}
