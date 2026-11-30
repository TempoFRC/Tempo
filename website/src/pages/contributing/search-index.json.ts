// The Contributing book's search index, fetched by the search palette on a
// /contributing/ page. Entries use the user index's shape, [kind, title, trail,
// href, detail, extra search text]: one per guide and one per H2 or H3, whose
// extra text holds the inline code under it (file paths, function names,
// commands), so a search for a symbol finds the section that cites it.
import type { APIRoute } from 'astro';
import { getCollection, render } from 'astro:content';
import { contributingPages, contributingHref, contributingBookPages } from '../../nav';

type Entry = ['page' | 'heading', string, string, string, string, string];
const MAX_EXTRA = 600;

export const GET: APIRoute = async () => {
  const entries: Entry[] = [];
  const guides = await getCollection('contributing');
  for (const { file, label } of contributingPages) {
    const guide = guides.find((entry) => entry.id === file);
    if (!guide) continue;
    const href = contributingHref(file);
    const book = contributingBookPages.find((page) => page.href === href);
    const title = guide.body?.match(/^# (.+)$/m)?.[1].trim() ?? label;
    const trail = book ? [book.section.label, book.group?.label].filter(Boolean).join(' › ') : 'Contributing';
    entries.push(['page', book ? `${book.num} ${title}` : title, trail, href, '', label]);
    const { headings } = await render(guide);
    const kept = headings.filter((heading) => heading.depth === 2 || heading.depth === 3);
    // Inline code under each heading, in source order.
    const code = new Map<string, Set<string>>();
    let index = -1;
    let fence = false;
    for (const line of (guide.body ?? '').split('\n')) {
      if (/^\s*(```|~~~)/.test(line)) { fence = !fence; continue; }
      if (fence) continue;
      const h = line.match(/^(#{2,6})\s/);
      if (h) { if (h[1].length <= 3) index++; continue; }
      const heading = kept[index];
      if (!heading) continue;
      const words = code.get(heading.slug) ?? new Set<string>();
      for (const m of line.matchAll(/`([^`]{2,80})`/g)) words.add(m[1]);
      code.set(heading.slug, words);
    }
    for (const heading of kept) {
      const extra = [...(code.get(heading.slug) ?? [])].join(' ').slice(0, MAX_EXTRA);
      entries.push(['heading', heading.text, title, `${href}#${heading.slug}`, '', extra]);
    }
  }
  return new Response(JSON.stringify(entries), { headers: { 'Content-Type': 'application/json' } });
};
