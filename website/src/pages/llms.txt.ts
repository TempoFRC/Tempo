// /llms.txt in the llmstxt.org format: the site's name and summary, the pages
// that come before the first chapter, then one
// section per sidebar chapter listing its pages with their descriptions, and
// an Optional section linking the whole docs in one file (llms-full.txt.ts).
// The Contributing book is left out.
import type { APIRoute } from 'astro';
import { getCollection } from 'astro:content';
import { chapters, frontDocs, pageUrl, SITE } from '../flatDocs';

export const GET: APIRoute = async () => {
  const docs = await getCollection('docs');
  const home = docs.find((doc) => doc.id === 'index');
  const lines = [
    '# Tempo',
    '',
    `> ${home?.data.description ?? ''}`,
    '',
    'The docs cover Java, Python and C++, and code samples are given in all three languages.',
  ];
  const row = (page: (typeof docs)[number]) =>
    `- [${page.data.title}](${pageUrl(page.id)})${page.data.description ? `: ${page.data.description}` : ''}`;
  const front = frontDocs(docs);
  if (front.length) lines.push('', ...front.map(row));
  for (const { section, pages } of chapters(docs)) {
    lines.push('', `## ${section.label}`, '', ...pages.map(row));
  }
  lines.push('', '## Optional', '',
    `- [All pages in one file](${SITE}/llms-full.txt): Every page above in sidebar order as plain Markdown, with the code in each language`);
  return new Response(lines.join('\n') + '\n', { headers: { 'Content-Type': 'text/plain; charset=utf-8' } });
};
