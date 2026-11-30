import type { QuantityText } from "../units/measurements";
import type { CodeLang } from "./types";

/** one reason a generator refused to write source, linked to the definition that caused it. */
export interface GenerationIssue {
  readonly code: string;
  readonly severity: "blocking" | "warning";
  readonly ownerId: string;
  readonly path: string;
  readonly message: QuantityText;
  readonly language?: CodeLang;
  /** on a driven path's own check: the same key auto validation gives it. */
  readonly key?: string;
}

export type GenerationResult<T> =
  | { readonly ok: true; readonly value: T }
  | { readonly ok: false; readonly issues: readonly GenerationIssue[] };
