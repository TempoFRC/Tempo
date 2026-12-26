// /llms-full.txt: the Introduction, then every user page in sidebar order (front pages first),
// each flattened to Markdown by flatDocs.ts and headed by its title and URL.
// The Contributing book is left out.
import type { APIRoute } from 'astro';
import { getCollection } from 'astro:content';
import { chapters, flatPage, frontDocs } from '../flatDocs';

export const GET: APIRoute = async () => {
  const docs = await getCollection('docs');
  const home = docs.filter((doc) => doc.id === 'index');
  const pages = [...home, ...frontDocs(docs), ...chapters(docs).flatMap(({ pages }) => pages)];
  return new Response(pages.map(flatPage).join('\n'), { headers: { 'Content-Type': 'text/plain; charset=utf-8' } });
};
