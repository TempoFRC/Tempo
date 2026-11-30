// code-authored page structure. Value bindings live in registry.ts.

/** how a value is presented. A registry entry declares which of these it allows. */
export type ControlKind = "number" | "length" | "mass" | "text" | "select" | "toggle" | "segmented";

/** per-item presentation, applied by overriding the design system's own tokens
 *  on the item, so a resized field still draws in the theme's family, spacing
 *  and colours. Absent means the theme's own values, the default for
 *  everything. */
export interface ItemStyle {
  /** multiplies this item's text sizes. 1 is the theme's size. */
  scale?: number;
  /** overrides the item's text colour with one of the theme's own inks. */
  tone?: "ink" | "muted" | "faint" | "accent";
  align?: "left" | "center" | "right";
  /** draws the item in the theme's mono family (values, ids, coordinates). */
  mono?: boolean;
}

/** A bound control: `key` names a registry entry, which owns read/write. */
export interface FieldItem {
  kind: "field";
  id: string;
  key: string;
  /** overrides the registry label when set. */
  label?: string;
  /** overrides the registry's default control when set. */
  control?: ControlKind;
  hint?: string;
  span: number;
  visible: boolean;
  style?: ItemStyle;
}

/** static explanatory text or a heading. */
export interface NoteItem {
  kind: "note";
  id: string;
  text: string;
  /** `heading` renders as a section-ish title, `body` as prose. */
  tone: "heading" | "body";
  span: number;
  visible: boolean;
  style?: ItemStyle;
}

/** Panes that are not field lists: the module picker, command editor and generated code.
 *  The schema controls their ordering and visibility. */
export interface CustomItem {
  kind: "custom";
  id: string;
  key: string;
  span: number;
  visible: boolean;
  style?: ItemStyle;
}

export type Item = FieldItem | NoteItem | CustomItem;

export interface Section {
  id: string;
  title: string;
  collapsed: boolean;
  items: Item[];
}

export interface PageSchema {
  /** structure version for code-authored page definitions. */
  version: number;
  page: string;
  /** grid width every span is measured against. */
  columns: number;
  sections: Section[];
}

/** every field key the schema places, in order. Used to find unplaced keys. */
export function placedKeys(schema: PageSchema): string[] {
  const keys: string[] = [];
  for (const section of schema.sections)
    for (const item of section.items)
      if (item.kind === "field") keys.push(item.key);
  return keys;
}

/** bound keys omitted by the page schema, rendered in a fallback section. */
export function unplacedKeys(schema: PageSchema, knownKeys: string[]): string[] {
  const placed = new Set(placedKeys(schema));
  return knownKeys.filter((k) => !placed.has(k));
}
