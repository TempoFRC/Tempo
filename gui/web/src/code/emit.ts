import type { QuantityText } from "../units/measurements";
// one door to every generator, returning the region split the editor renders.
import type { AutoProject, PathProject } from "../workspace/projectStore";
import { emitAutoAuthored, emitAutoCodegenIr, emitPathAuthored, generatePathSource } from "./codegen";
import { buildAutoCodegenIr, type AutoCodegenLookup } from "./autoIr";
import type { CommandCallMap, EffectMap } from "../features/bindings/extensionResolve";
import type { SensorLookup } from "../features/bindings/sensorLookup";
import type { GenerationIssue } from "./generation";
import { DEFAULT_WPILIB_YEAR, type WpilibYear } from "./wpilibNames";
import type { CodeLang, CodeRegion } from "./types";
import { PathCheckError } from "../features/paths/pathChecks";

import type { SourceFormat } from "./sourceFormat";

export interface EmitLookups extends SourceFormat {
  /** command footprint effects, for a path's inferred `.extension(...)` calls. */
  readonly effects?: EffectMap;
  /** method-call code names, for a path's events and fail cases. */
  readonly calls?: CommandCallMap;
  /** the sensors a path's legs end early on. */
  readonly sensors?: SensorLookup;
  /** definition registries and robot bindings, for an auto. */
  readonly auto?: AutoCodegenLookup;
  readonly year?: WpilibYear;
}

export type EmitOutcome =
  | { readonly ok: true; readonly regions: CodeRegion[]; readonly full: string }
  | { readonly ok: false; readonly issues: readonly GenerationIssue[]; readonly authored?: CodeRegion };

export type DocumentKind = "path" | "auto";

function issue(code: string, ownerId: string, message: QuantityText, language: CodeLang): GenerationIssue {
  return { code, severity: "blocking", ownerId, path: "source", message, language };
}

export function emitDocumentCode(kind: "path", doc: PathProject, lang: CodeLang, lookups?: EmitLookups): EmitOutcome;
export function emitDocumentCode(kind: "auto", doc: AutoProject, lang: CodeLang, lookups: EmitLookups): EmitOutcome;
export function emitDocumentCode(
  kind: DocumentKind,
  doc: PathProject | AutoProject,
  lang: CodeLang,
  lookups: EmitLookups = {},
): EmitOutcome {
  const year = lookups.year ?? DEFAULT_WPILIB_YEAR;
  if (kind === "path") {
    try {
      const generated = generatePathSource(doc as PathProject, lang, lookups.effects, lookups.calls, lookups.sensors, lookups);
      return { ok: true, regions: [...generated.regions], full: generated.source };
    } catch (error) {
      const message = error instanceof PathCheckError ? error.check.message : error instanceof Error ? error.message : String(error);
      let authored: CodeRegion | undefined;
      try { authored = emitPathAuthored(doc as PathProject, lang, lookups.effects, lookups.calls, lookups.sensors, lookups); }
      catch { /* Some document structures cannot be represented as source. */ }
      return { ok: false, authored, issues: [{ ...issue("path-source-error", doc.id, message, lang),
        ...(error instanceof PathCheckError ? { path: error.check.path } : {}) }] };
    }
  }
  if (lookups.auto == null) return { ok: false, issues: [issue("missing_lookup", doc.id, "Emitting an auto needs the definition registries (lookups.auto).", lang)] };
  const ir = buildAutoCodegenIr(doc as AutoProject, lookups.auto, lang);
  if (!ir.ok) return { ok: false, issues: ir.issues };
  const generated = emitAutoCodegenIr(ir.value, lang, year, lookups);
  if (generated.ok) return { ok: true, regions: [...generated.value.regions], full: generated.value.source };
  return { ok: false, issues: generated.issues, authored: emitAutoAuthored(ir.value, lang, year, lookups.chooser !== false, lookups) };
}

/** the one region the editor edits. */
export function authoredRegion(regions: readonly CodeRegion[]): CodeRegion {
  const found = regions.find((region) => region.kind === "authored");
  if (found == null) throw new Error("generated code has no authored region");
  return found;
}
