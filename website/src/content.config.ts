import { defineCollection, z } from 'astro:content';
import { glob } from 'astro/loaders';
import { docsLoader } from '@astrojs/starlight/loaders';
import { docsSchema } from '@astrojs/starlight/schema';

export const collections = {
  docs: defineCollection({ loader: docsLoader(), schema: docsSchema({
    extend: z.object({
      pageLayout: z.enum(['article', 'guide', 'overview']).default('article'),
      compatibility: z.string().optional(),
      // false shows every language's single-language code blocks, on a page
      // written for one language.
      langFilter: z.boolean().optional(),
    }),
  }) }),
  // Contributor guides, read in place from docs/contributing/. Ids are the file
  // names; the Contributing route publishes only the files nav.ts lists.
  contributing: defineCollection({
    loader: glob({ pattern: '*.md', base: '../docs/contributing', generateId: ({ entry }) => entry.replace(/\.md$/, '') }),
    schema: z.object({}),
  }),
};
