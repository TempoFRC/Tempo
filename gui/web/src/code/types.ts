import type { QuantityText } from "../units/measurements";
// the shapes shared by the emitters (which split their output into regions)
// and the parsers (which turn the authored region back into a document).

export type CodeLang = "java" | "python" | "cpp";

/** inclusive, 0-based line span relative to the start of the region it belongs to. */
export interface LineRange {
  from: number;
  to: number;
}

/**
 * one slice of a generated file. `scaffold` is rendered read-only (imports,
 * enums, bindings, the Composer definitions a file refers to);
 * the single `authored` region is the fluent chain the document owns, and
 * its `lines` map every node id the document expresses to the lines that
 * express it. Joining every region's text in order reproduces the file.
 */
export interface CodeRegion {
  kind: "scaffold" | "authored";
  text: string;
  lines?: Record<string, LineRange>;
}

export type ParseOutcome<T> =
  | { ok: true; doc: T; lines: Record<string, LineRange>; authored?: string }
  | {
      ok: false;
      /** 0-based line within the parsed text. */
      line: number;
      message: QuantityText;
      /** the text is well formed but names a construct the editor cannot model. */
      unsupported?: boolean;
    };
