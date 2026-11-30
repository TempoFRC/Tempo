// The search palette's behavior, loaded on first open. It fetches the index of
// the book the page belongs to once (/search-index.json for the user docs,
// /contributing/search-index.json for the Contributing book), scores entries by title (a page's book number
// left out) and by the extra text the
// index stores (code names, snake_case aliases, message bodies), and groups
// results by kind. With an empty query it offers sample queries, recently read
// pages and the starting pages.
type Kind = 'page' | 'heading' | 'api' | 'error';
type Raw = [Kind, string, string, string, string, string];
interface Entry { kind: Kind; title: string; trail: string; href: string; detail: string; hay: string; low: string }

const GROUP: Record<Kind, string> = { page: 'Pages', heading: 'Sections', api: 'API', error: 'Console messages' };
const TAG: Record<Kind, string> = { page: 'Page', heading: 'Section', api: 'API', error: 'Console' };
const MAX: Record<Kind, number> = { page: 6, heading: 6, api: 6, error: 5 };
const CONTRIBUTING = location.pathname.startsWith('/contributing/');
const TRIES = CONTRIBUTING
  ? ['ffi.rs', 'plan_rejoin', 'TEMPO_REGEN_TRACES', 'wpilib2027Bundles']
  : ['rotationLock', 'replanFailed', 'No matching distribution found', '[Tempo] background planning is off'];
const START = CONTRIBUTING
  ? ['/contributing/working-on-tempo/', '/contributing/data-flow/', '/contributing/testing/', '/contributing/architecture/']
  : ['/getting-started/installation/', '/getting-started/first-auto/', '/reference/api/composer/', '/troubleshooting/'];
export const RECENT_KEY = 'tempo-docs-recent';

let index: Promise<Entry[]> | undefined;
export function loadIndex() {
  index ??= fetch(CONTRIBUTING ? '/contributing/search-index.json' : '/search-index.json').then((response) => {
    if (!response.ok) throw new Error(`search index: HTTP ${response.status}`);
    return response.json();
  }).then((raw: Raw[]) => raw.map(([kind, title, trail, href, detail, extra]) => ({
    kind, title, trail, href, detail, low: title.replace(/^\d+(\.\d+)?\s+/, '').toLowerCase(), hay: `${title} ${trail} ${extra}`.toLowerCase(),
  })));
  index.catch(() => { index = undefined; });
  return index;
}

function score(entry: Entry, q: string, squashed: string, words: string[]) {
  const t = entry.low;
  if (t === q) return 100;
  if (t.startsWith(q)) return 85;
  if (t.includes(q)) return 65;
  if (squashed.length >= 4 && t.replace(/[\s_]/g, '').includes(squashed)) return 55;
  if (entry.hay.includes(q)) return 45;
  if (squashed.length >= 4 && entry.hay.replace(/[\s_]/g, '').includes(squashed)) return 40;
  if (words.length > 1) {
    const hits = words.filter((word) => entry.hay.includes(word)).length;
    if (hits / words.length >= 0.7) return (30 * hits) / words.length;
  }
  return 0;
}

export function search(entries: Entry[], query: string) {
  const q = query.trim().toLowerCase();
  if (!q) return [];
  const squashed = q.replace(/[\s_]/g, '');
  const words = q.split(/[^a-z0-9_.\-[\]]+/).filter((word) => word.length >= 3);
  const byKind = new Map<Kind, [number, Entry][]>();
  for (const entry of entries) {
    const s = score(entry, q, squashed, words) + (entry.kind === 'page' ? 2 : 0);
    if (s > 2) byKind.set(entry.kind, [...(byKind.get(entry.kind) ?? []), [s, entry]]);
  }
  return [...byKind].map(([kind, hits]) => {
    hits.sort((a, b) => b[0] - a[0]);
    return { label: GROUP[kind], best: hits[0][0], items: hits.slice(0, MAX[kind]).map(([, entry]) => entry) };
  }).sort((a, b) => b.best - a.best);
}

const el = <K extends keyof HTMLElementTagNameMap>(tag: K, className?: string, text?: string) => {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text !== undefined) node.textContent = text;
  return node;
};

export function mountPalette(dialog: HTMLDialogElement, go: (href: string) => void) {
  const input = dialog.querySelector<HTMLInputElement>('[data-search-input]')!;
  const list = dialog.querySelector<HTMLElement>('[data-search-list]')!;
  const preview = dialog.querySelector<HTMLElement>('[data-search-preview]')!;
  let entries: Entry[] = [];
  let flat: Entry[] = [];
  let selected = 0;

  const recent = () => {
    try { return (JSON.parse(localStorage.getItem(RECENT_KEY) ?? '[]') as string[]); } catch { return []; }
  };
  const pageFor = (href: string) => entries.find((entry) => entry.kind === 'page' && entry.href === href);

  function showPreview() {
    const entry = flat[selected];
    preview.hidden = !entry;
    preview.replaceChildren();
    if (!entry) return;
    preview.append(el('span', 'pv-tag', TAG[entry.kind]));
    preview.append(el('span', `pv-title${entry.kind === 'api' || entry.kind === 'error' ? ' mono' : ''}`, entry.title));
    if (entry.trail) preview.append(el('span', 'pv-trail', entry.trail));
    if (entry.detail) preview.append(el('p', 'pv-detail', entry.detail));
    preview.append(el('span', 'pv-fill'));
    preview.append(el('span', 'pv-open', `↵ Open ${entry.kind === 'page' ? 'page' : 'at this section'}`));
  }

  function select(next: number) {
    selected = Math.max(0, Math.min(next, flat.length - 1));
    list.querySelectorAll<HTMLElement>('[role="option"]').forEach((row, i) => {
      const on = i === selected;
      row.setAttribute('aria-selected', String(on));
      if (on) {
        input.setAttribute('aria-activedescendant', row.id);
        row.scrollIntoView({ block: 'nearest' });
      }
    });
    showPreview();
  }

  function render() {
    const q = input.value;
    list.replaceChildren();
    let groups: { label: string; items: Entry[] }[];
    if (!q.trim()) {
      const tries = el('div', 'pal-tries');
      tries.append(el('span', 'pal-try-label', 'Try'));
      for (const query of TRIES) {
        const chip = el('button', 'pal-try', query);
        chip.type = 'button';
        chip.addEventListener('click', () => { input.value = query; input.focus(); render(); });
        tries.append(chip);
      }
      list.append(tries);
      const seen = recent().map(pageFor).filter((entry): entry is Entry => !!entry);
      const start = START.map(pageFor).filter((entry): entry is Entry => !!entry && !seen.includes(entry));
      groups = [{ label: 'Recent', items: seen }, { label: 'Start here', items: start }].filter((group) => group.items.length);
    } else groups = search(entries, q);
    flat = groups.flatMap((group) => group.items);
    let i = 0;
    for (const group of groups) {
      list.append(el('div', 'pal-group', group.label));
      for (const entry of group.items) {
        const index = i++;
        const row = el('a', 'pal-row');
        row.href = entry.href;
        row.id = `pal-option-${index}`;
        row.setAttribute('role', 'option');
        row.append(el('span', 'pal-tag', TAG[entry.kind]));
        const body = el('span', 'pal-body');
        body.append(el('span', `pal-title${entry.kind === 'api' || entry.kind === 'error' ? ' mono' : ''}`, entry.title));
        if (entry.trail) body.append(el('span', 'pal-trail', entry.trail));
        row.append(body);
        row.addEventListener('mousemove', () => { if (selected !== index) select(index); });
        row.addEventListener('click', (event) => { event.preventDefault(); go(entry.href); });
        list.append(row);
      }
    }
    if (q.trim() && !flat.length) list.append(el('p', 'pal-note', `No match for "${q.trim()}". Try a method name, a page title, or part of the console line.`));
    select(0);
  }

  input.addEventListener('input', render);
  input.addEventListener('keydown', (event) => {
    if (event.key === 'ArrowDown') { event.preventDefault(); select(selected + 1); }
    else if (event.key === 'ArrowUp') { event.preventDefault(); select(selected - 1); }
    else if (event.key === 'Enter' && flat[selected]) { event.preventDefault(); go(flat[selected].href); }
  });

  return {
    // Searches what the box holds: the caller sets the query before opening.
    async open() {
      input.focus();
      try {
        entries = await loadIndex();
        render();
      } catch (error) {
        console.error('Search failed to load.', error);
        list.replaceChildren(el('p', 'pal-note', 'Search could not load. Check the connection and reload this page.'));
      }
    },
  };
}
