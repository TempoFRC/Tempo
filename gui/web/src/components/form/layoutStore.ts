import type { PageSchema } from "./Schema";

/** code-authored page structures, registered by each page module. */
const defaults = new Map<string, PageSchema>();

export function registerDefaultSchema(schema: PageSchema): void {
  defaults.set(schema.page, schema);
}

export function defaultSchema(page: string): PageSchema | null {
  return defaults.get(page) ?? null;
}

export type { PageSchema, Section, Item } from "./Schema";
