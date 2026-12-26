// The site's one deferred script. The inline script in Head.astro has already
// applied the stored language, year, app and zoom to <html>, and CSS draws
// every tab and language-only block from those attributes. This script
// changes them on request, and runs the sidebar filter, copy buttons,
// scroll-spy, keyboard navigation, the phone menu, hover prefetch and the
// search palette, whose code and index load on first use.
const root = document.documentElement;
type Kind = 'lang' | 'year' | 'app' | 'zoom';
const CHOICES: Record<Kind, { key: string; values: string[] }> = {
  lang: { key: 'tempo-docs-lang', values: ['java', 'python', 'cpp'] },
  year: { key: 'tempo-docs-year', values: ['2026', '2027'] },
  app: { key: 'tempo-docs-app', values: ['desktop', 'browser'] },
  zoom: { key: 'tempo-docs-zoom', values: ['80', '90', '100', '110', '125', '150'] },
};
const store = (key: string, value: string) => { try { localStorage.setItem(key, value); } catch {} };
const typing = (target: EventTarget | null) => target instanceof HTMLElement
  && (target.isContentEditable || /^(INPUT|TEXTAREA|SELECT)$/.test(target.tagName));

function syncControls() {
  for (const button of document.querySelectorAll<HTMLElement>('[data-set-lang]')) {
    button.setAttribute('aria-pressed', String(button.dataset.setLang === root.dataset.lang));
  }
  const season = root.dataset.lang === 'python' ? 'RobotPy' : 'WPILib';
  for (const select of document.querySelectorAll<HTMLSelectElement>('[data-year-select]')) {
    select.value = root.dataset.year ?? '2026';
    for (const option of select.options) option.text = `${season} ${option.value}`;
  }
  for (const select of document.querySelectorAll<HTMLSelectElement>('[data-zoom-select]')) select.value = root.dataset.zoom ?? '100';
  // A group with no tab for the chosen value shows its first tab, as CSS does.
  for (const group of document.querySelectorAll<HTMLElement>('.tabs')) {
    const kind = group.dataset.kind as Kind;
    const tabs = [...group.querySelectorAll<HTMLElement>(`:scope > .tabs-row > .tabs-list > .tab`)];
    const chosen = tabs.find((tab) => tab.dataset.tab === root.dataset[kind]) ?? tabs[0];
    for (const tab of tabs) {
      tab.setAttribute('aria-selected', String(tab === chosen));
      tab.tabIndex = tab === chosen ? 0 : -1;
    }
    for (const tab of group.querySelectorAll<HTMLElement>(':scope > .tabs-row > .tabs-lifted > .tab')) {
      const on = tab.dataset.tab === root.dataset.year;
      tab.setAttribute('aria-selected', String(on));
      tab.tabIndex = on ? 0 : -1;
    }
  }
}

// Changes a site-wide choice. The block that was clicked keeps its place on
// screen, so content that appears or disappears above it does not move it.
function choose(kind: Kind, value: string, anchor?: Element | null) {
  if (!CHOICES[kind].values.includes(value)) return;
  const before = anchor?.getBoundingClientRect().top;
  root.dataset[kind] = value;
  store(CHOICES[kind].key, value);
  if (kind === 'zoom') root.style.setProperty('--doc-zoom', String(Number(value) / 100));
  syncControls();
  if (anchor && before !== undefined) window.scrollBy(0, anchor.getBoundingClientRect().top - before);
  spy();
}
addEventListener('storage', (event) => {
  for (const [kind, { key, values }] of Object.entries(CHOICES) as [Kind, typeof CHOICES[Kind]][]) {
    if (event.key === key && event.newValue && values.includes(event.newValue)) choose(kind, event.newValue);
  }
});

// Copy buttons: a code group copies its visible pane, a single block itself.
async function copy(button: HTMLElement) {
  const group = button.closest('.tabs-code');
  const pane = group && [...group.querySelectorAll<HTMLElement>(':scope > .tab-pane')].find((p) => p.offsetParent !== null);
  const pre = (pane ?? button.closest('.cb'))?.querySelector('pre');
  if (!pre) return;
  try {
    await navigator.clipboard.writeText(pre.textContent ?? '');
    button.textContent = 'Copied';
  } catch {
    window.getSelection()?.selectAllChildren(pre);
    button.textContent = 'Copy manually';
  }
  window.setTimeout(() => { button.textContent = 'Copy'; }, 1400);
}

// Section links: the heading's address goes in the address bar and on the
// clipboard, and the link names what happened for a moment.
function copySectionLink(link: HTMLAnchorElement) {
  history.replaceState(history.state, '', link.hash);
  const flash = (text: string) => {
    link.dataset.flash = text;
    window.setTimeout(() => { delete link.dataset.flash; }, 1400);
  };
  const write = navigator.clipboard?.writeText(link.href);
  if (write) write.then(() => flash('Link copied'), () => flash('Link in address bar'));
  else flash('Link in address bar');
}

// Search palette.
const dialog = document.querySelector<HTMLDialogElement>('#search-palette');
let palette: Promise<{ open(): Promise<void> }> | undefined;
const loadSearch = () => import('./search');
function go(href: string) {
  dialog?.close();
  const url = new URL(href, location.href);
  if (url.pathname === location.pathname && url.hash) location.hash = url.hash;
  else location.href = url.href;
}
// The query is set before the search module loads, and the module searches
// whatever the box holds once it arrives, so typing is never lost.
function openSearch(query?: string) {
  if (!dialog) return;
  const input = dialog.querySelector<HTMLInputElement>('[data-search-input]');
  if (input && query !== undefined) input.value = query;
  if (!dialog.open) dialog.showModal();
  input?.focus();
  palette ??= loadSearch().then(({ mountPalette }) => mountPalette(dialog, go));
  palette.then((p) => p.open()).catch((error) => {
    palette = undefined;
    console.error('Search failed to load.', error);
    const status = dialog.querySelector('[data-search-list]');
    if (status) status.innerHTML = '<p class="pal-note">Search could not load. Check the connection and try again.</p>';
  });
}
dialog?.addEventListener('click', (event) => { if (event.target === dialog) dialog.close(); });
for (const trigger of document.querySelectorAll('[data-open-search]')) {
  trigger.addEventListener('pointerenter', () => { loadSearch().then((m) => m.loadIndex()).catch(() => {}); }, { once: true });
}
if (/Mac|iPhone|iPad/.test(navigator.platform)) {
  for (const key of document.querySelectorAll('[data-shortcut]')) key.textContent = '⌘K';
}

// Sidebar filter.
const filter = document.querySelector<HTMLInputElement>('[data-book-filter]');
const book = document.querySelector<HTMLElement>('[data-book]');
function applyFilter() {
  if (!book || !filter) return;
  const q = filter.value.trim().toLowerCase();
  let any = false;
  for (const chapter of book.querySelectorAll<HTMLElement>('[data-chapter]')) {
    const head = chapter.querySelector<HTMLElement>('.book-ch')!;
    const chapterLabel = head.dataset.label ?? '';
    const chapterAt = q ? chapterLabel.toLowerCase().indexOf(q) : -1;
    const chapterHit = chapterAt >= 0;
    const headText = head.querySelector<HTMLElement>('.book-label')!;
    if (chapterHit) {
      headText.replaceChildren(chapterLabel.slice(0, chapterAt), Object.assign(document.createElement('mark'), { textContent: chapterLabel.slice(chapterAt, chapterAt + q.length) }), chapterLabel.slice(chapterAt + q.length));
    } else headText.textContent = chapterLabel;
    let pages = 0;
    let group: HTMLElement | null = null;
    let groupPages = 0;
    const closeGroup = () => { if (group) group.hidden = groupPages === 0; };
    for (const row of chapter.children) {
      if (!(row instanceof HTMLElement) || row === head) continue;
      if (row.dataset.group !== undefined) { closeGroup(); group = row; groupPages = 0; continue; }
      const label = row.dataset.label ?? '';
      const at = label.toLowerCase().indexOf(q);
      const show = !q || at >= 0;
      row.hidden = !show;
      const text = row.querySelector<HTMLElement>('.book-label')!;
      if (q && at >= 0) {
        text.replaceChildren(label.slice(0, at), Object.assign(document.createElement('mark'), { textContent: label.slice(at, at + q.length) }), label.slice(at + q.length));
      } else text.textContent = label;
      if (show) { pages++; groupPages++; }
    }
    closeGroup();
    chapter.hidden = !!q && pages === 0 && !chapterHit;
    if (!chapter.hidden) any = true;
  }
  const empty = book.querySelector<HTMLElement>('[data-book-empty]');
  if (empty) empty.hidden = !q || any;
}
filter?.addEventListener('input', applyFilter);
filter?.addEventListener('keydown', (event) => {
  if (event.key === 'Escape') { filter.value = ''; applyFilter(); filter.blur(); }
  if (event.key === 'Enter') {
    const first = [...(book?.querySelectorAll<HTMLAnchorElement>('.book-page, .book-ch[data-single]') ?? [])]
      .find((row) => !row.hidden && row.offsetParent !== null && (row.classList.contains('book-page') || row.querySelector('mark')));
    if (first) location.href = first.href;
  }
});

// The sidebar keeps its scroll position from page to page and brings the
// current row into view when it is off-screen.
const sidebar = document.querySelector<HTMLElement>('.shell-sidebar');
if (sidebar) {
  try {
    const saved = Number(sessionStorage.getItem('tempo-docs-sidebar'));
    if (Number.isFinite(saved)) sidebar.scrollTop = saved;
  } catch {}
  const current = sidebar.querySelector<HTMLElement>('.book-row.current');
  if (current) {
    const row = current.getBoundingClientRect();
    const box = sidebar.getBoundingClientRect();
    if (row.top < box.top + 20 || row.bottom > box.bottom - 20) sidebar.scrollTop += row.top - box.top - box.height / 3;
  }
  addEventListener('pagehide', () => { try { sessionStorage.setItem('tempo-docs-sidebar', String(sidebar.scrollTop)); } catch {} });
}

// Phone menu: the sidebar slides over the page.
const menuButton = document.querySelector<HTMLButtonElement>('.menu-btn');
const phone = matchMedia('(max-width: 799px)');
function setMenu(open: boolean) {
  document.body.toggleAttribute('data-menu-open', open);
  menuButton?.setAttribute('aria-expanded', String(open));
  const main = document.querySelector<HTMLElement>('.shell-main');
  if (main) main.inert = open;
}
menuButton?.addEventListener('click', () => setMenu(!document.body.hasAttribute('data-menu-open')));
matchMedia('(min-width: 800px)').addEventListener('change', (event) => { if (event.matches) setMenu(false); });

// On a phone a swipe right opens the menu and a swipe left closes it. A swipe
// that starts on something that scrolls sideways (a code block, a wide table)
// scrolls that instead, and one made while text is selected or a dialog is
// open is left alone.
const SWIPE_MIN_PX = 60;
const SWIPE_MAX_MS = 600;
function scrollsSideways(target: EventTarget | null): boolean {
  for (let el = target instanceof Element ? target : null; el && el !== document.body; el = el.parentElement) {
    if (el.scrollWidth > el.clientWidth + 1 && /auto|scroll/.test(getComputedStyle(el).overflowX)) return true;
  }
  return false;
}
let swipe: { x: number; y: number; at: number } | null = null;
addEventListener('touchstart', (event) => {
  swipe = null;
  if (!phone.matches || event.touches.length !== 1 || document.querySelector('dialog[open]')) return;
  if (scrollsSideways(event.target)) return;
  const touch = event.touches[0];
  swipe = { x: touch.clientX, y: touch.clientY, at: event.timeStamp };
}, { passive: true });
addEventListener('touchmove', (event) => { if (event.touches.length !== 1) swipe = null; }, { passive: true });
addEventListener('touchcancel', () => { swipe = null; }, { passive: true });
addEventListener('touchend', (event) => {
  const from = swipe;
  swipe = null;
  if (!from || !phone.matches || event.timeStamp - from.at > SWIPE_MAX_MS) return;
  if (!getSelection()?.isCollapsed) return;
  const touch = event.changedTouches[0];
  const dx = touch.clientX - from.x;
  const dy = touch.clientY - from.y;
  if (Math.abs(dx) < SWIPE_MIN_PX || Math.abs(dx) < 2 * Math.abs(dy)) return;
  const open = document.body.hasAttribute('data-menu-open');
  if (dx > 0 && !open) setMenu(true);
  else if (dx < 0 && open) setMenu(false);
}, { passive: true });

// Scroll-spy: a heading becomes current once it is within 100px of the top of
// the article area, and the last heading is current at the bottom of the page.
const tocLinks = [...document.querySelectorAll<HTMLAnchorElement>('.toc .rail-item')];
const tocTargets = tocLinks.map((link) => document.getElementById(decodeURIComponent(link.hash.slice(1))));
let spyFrame = 0;
function spy() {
  if (!tocLinks.length || spyFrame) return;
  spyFrame = requestAnimationFrame(() => {
    spyFrame = 0;
    const top = 46 + 100;
    let active = -1;
    tocTargets.forEach((target, i) => {
      if (target && target.offsetParent !== null && target.getBoundingClientRect().top <= top) active = i;
    });
    if (innerHeight + scrollY >= document.documentElement.scrollHeight - 4) {
      for (let i = tocTargets.length - 1; i >= 0; i--) if (tocTargets[i]?.offsetParent) { active = i; break; }
    }
    tocLinks.forEach((link, i) => link.classList.toggle('active', i === active));
  });
}
addEventListener('scroll', spy, { passive: true });
addEventListener('resize', spy, { passive: true });

// Clicks.
document.addEventListener('click', (event) => {
  const target = event.target instanceof Element ? event.target : null;
  if (!target) return;
  const lang = target.closest<HTMLElement>('[data-set-lang]');
  if (lang) { choose('lang', lang.dataset.setLang!, lang.closest('.hero, .lang-controls') ? null : lang); return; }
  const tab = target.closest<HTMLElement>('.tab[data-kind]');
  if (tab) { choose(tab.dataset.kind as Kind, tab.dataset.tab!, tab.closest('.tabs')); return; }
  const sectionLink = target.closest<HTMLAnchorElement>('.h-anchor');
  if (sectionLink) { event.preventDefault(); copySectionLink(sectionLink); return; }
  const copyButton = target.closest<HTMLElement>('[data-copy]');
  if (copyButton) { void copy(copyButton); return; }
  if (target.closest('[data-open-search]')) { setMenu(false); openSearch(); return; }
  if (target.closest('[data-search-filter]')) {
    const query = filter?.value ?? '';
    if (filter) { filter.value = ''; applyFilter(); }
    openSearch(query);
  }
});
document.addEventListener('change', (event) => {
  const target = event.target;
  if (!(target instanceof HTMLSelectElement)) return;
  if (target.matches('[data-year-select]')) choose('year', target.value);
  if (target.matches('[data-zoom-select]')) choose('zoom', target.value);
});

// Tab rows: arrow keys move between the tabs of one kind.
document.addEventListener('keydown', (event) => {
  const tab = event.target instanceof HTMLElement ? event.target.closest<HTMLElement>('.tab[data-kind]') : null;
  if (!tab || !['ArrowLeft', 'ArrowRight', 'Home', 'End'].includes(event.key)) return;
  const tabs = [...tab.parentElement!.querySelectorAll<HTMLElement>(`.tab[data-kind="${tab.dataset.kind}"]`)].filter((t) => t.offsetParent !== null);
  const i = tabs.indexOf(tab);
  const next = event.key === 'Home' ? 0 : event.key === 'End' ? tabs.length - 1
    : (i + (event.key === 'ArrowRight' ? 1 : tabs.length - 1)) % tabs.length;
  event.preventDefault();
  event.stopPropagation();
  tabs[next].click();
  tabs[next].focus();
}, true);

// Keys: Ctrl K or Cmd K opens search, / focuses the sidebar filter, and the
// left and right arrows move to the previous and next page.
addEventListener('keydown', (event) => {
  if (event.isComposing) return;
  const key = event.key.toLowerCase();
  if ((event.ctrlKey || event.metaKey) && !event.altKey && key === 'k') {
    event.preventDefault();
    if (dialog?.open) dialog.close(); else openSearch();
    return;
  }
  if (dialog?.open || typing(event.target) || event.ctrlKey || event.metaKey || event.altKey) return;
  if (event.key === 'Escape' && document.body.hasAttribute('data-menu-open')) { setMenu(false); menuButton?.focus(); return; }
  if (event.key === '/' && filter) {
    event.preventDefault();
    if (phone.matches) setMenu(true);
    filter.focus();
    filter.select();
    return;
  }
  const from = event.target;
  if ((event.key === 'ArrowLeft' || event.key === 'ArrowRight')
    && (from === document.body || from === root || from instanceof HTMLAnchorElement)) {
    const link = document.querySelector<HTMLAnchorElement>(`.pn a[rel="${event.key === 'ArrowLeft' ? 'prev' : 'next'}"]`);
    if (link) location.href = link.href;
  }
});

// Hover prefetch for browsers without speculation rules.
if (!HTMLScriptElement.supports?.('speculationrules')) {
  const fetched = new Set<string>();
  const prefetch = (event: Event) => {
    const link = event.target instanceof Element ? event.target.closest<HTMLAnchorElement>('a[href]') : null;
    if (!link || link.origin !== location.origin || link.pathname === location.pathname || fetched.has(link.pathname)) return;
    fetched.add(link.pathname);
    document.head.append(Object.assign(document.createElement('link'), { rel: 'prefetch', href: link.pathname }));
  };
  for (const type of ['pointerover', 'touchstart', 'focusin']) document.addEventListener(type, prefetch, { passive: true });
}

// Recently read pages, for the search palette.
if (location.pathname !== '/' && document.querySelector('.title-block')) {
  try {
    const recent = (JSON.parse(localStorage.getItem('tempo-docs-recent') ?? '[]') as string[]).filter((p) => p !== location.pathname);
    localStorage.setItem('tempo-docs-recent', JSON.stringify([location.pathname, ...recent].slice(0, 5)));
  } catch {}
}

// A link to a heading inside a hidden tab pane or language-only block selects
// the tabs and language that show it.
function revealTarget() {
  const id = decodeURIComponent(location.hash.slice(1));
  const target = id ? document.getElementById(id) : null;
  if (!target || target.offsetParent !== null) return;
  const panes: HTMLElement[] = [];
  for (let node = target.parentElement; node; node = node.parentElement) if (node.classList.contains('tab-pane')) panes.unshift(node);
  for (const pane of panes) {
    const kind = pane.parentElement?.dataset.kind as Kind | undefined;
    if (kind && kind in CHOICES && pane.dataset.pane) choose(kind, pane.dataset.pane);
  }
  const lang = target.closest<HTMLElement>('[data-lang-only]')?.dataset.langOnly?.split(' ')[0];
  if (target.offsetParent === null && lang) choose('lang', lang);
  if (target.offsetParent !== null) target.scrollIntoView();
}
addEventListener('hashchange', revealTarget);

syncControls();
revealTarget();
spy();
