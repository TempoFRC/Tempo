import { inspectManagedSource, type ManagedRegion, type ManagedSection, type SourceLanguage } from "./managedSource";
import { inspectPlainSource, withoutPlainSource, type PlainSlice } from "./plainSource";
import { findSourceDestinations, isAutosMemberRegion, validateAutosMemberNames } from "./sourceDestinations";
import { javaAutoMembers } from "./javaAutoMembers";
import { adaptSyncImports, identifiers } from "./sourceImports";
import { importedNames, importStatements, missingImports } from "../robotCode/setupEdit";
import { validateSourceDefinitions } from "./sourceValidation";
import { strayImportLines } from "../robotCode/setupBlock";

/** Where generated code already sits in a file: its tracked blocks and how they were placed. */
export interface SourcePlacement {
  slices?: readonly PlainSlice[];
  autosPlacement?: "members";
}

/**
 * `source` with the lines of each marked config and waypoints block blanked.
 * Those blocks are Tempo's, each with imports of its own, so the autos
 * neither lean on their imports nor read their code as the team's. An import
 * of the team's that a formatter moved between their markers stays.
 */
function withoutMarkedBlocks(source: string, language: SourceLanguage): string {
  let regions: ManagedRegion[];
  try { regions = inspectManagedSource(source, language).filter((region) => /^(?:config|poses)/.test(region.id)); } catch { return source; }
  if (!regions.length) return source;
  const stray = strayImportLines(source, language);
  return source.split(/(?<=\n)/).map((line, index) => !stray.has(index)
    && regions.some((region) => index >= region.startLine && index <= region.endLine) ? line.replace(/[^\r\n]/g, "") : line).join("");
}

/**
 * `sections` with the imports Tempo last wrote for the autos (`previous`)
 * that the file's own code names and does not import itself, which stay in
 * the autos' imports while the new imports don't bring those names in. A
 * Python statement keeps only such names. Wildcards stay out: the autos
 * import Tempo's packages whole on every write. C++ is left as it is.
 */
function withReliedImports(outside: string, language: SourceLanguage, sections: ManagedSection[], previous: string): ManagedSection[] {
  const imports = sections.find((section) => section.id === "autos-imports");
  // a C++ include names no symbols to tell its uses by.
  if (!imports || language === "cpp" || !previous.trim()) return sections;
  const fresh = new Set(importStatements(imports.text, language).flatMap((entry) => importedNames(entry.text, language)));
  const used = new Set(identifiers(outside, language).map((identifier) => identifier.name));
  const relied = importStatements(previous, language).flatMap((entry) => {
    const kept = importedNames(entry.text, language).filter((name) => name !== "*" && used.has(name) && !fresh.has(name));
    if (!kept.length) return [];
    const module = language === "python" ? /^from[\t ]+([\w.]+)/.exec(entry.text)?.[1] : undefined;
    const line = module ? `from ${module} import ${kept.join(", ")}` : entry.text.trim();
    return missingImports(outside, language, line).length ? [line] : [];
  });
  return relied.length ? sections.map((section) => section === imports ? { ...section, text: [section.text, ...relied].filter(Boolean).join("\n") } : section) : sections;
}

/**
 * Adapts generated sections to the file they go into: imports the file already
 * has are dropped, and its other code must not define the same paths and autos.
 */
export function prepareSyncSections(source: string, language: SourceLanguage, sections: ManagedSection[], target?: SourcePlacement): ManagedSection[] {
  const outside = withoutMarkedBlocks(target?.slices ? withoutPlainSource(source, language, target.slices) : source, language);
  const previous = target?.slices?.find((slice) => slice.id === "autos-imports")?.text ?? "";
  const prepared = withReliedImports(outside, language, adaptSyncImports(outside, language, sections), previous);
  validateSourceDefinitions(outside, language, prepared);
  if (target?.autosPlacement !== "members" || language !== "java") return prepared;
  const members = prepared.map((section) => section.id === "autos" ? { ...section, text: javaAutoMembers(section.text) } : section);
  const body = target.slices && inspectPlainSource(source, language, target.slices).find((region) => region.id === "autos");
  const destination = body && findSourceDestinations(source, language, "autos").find((entry) =>
    isAutosMemberRegion(source, language, entry, body.start, body.end));
  if (!destination) throw new Error("Connected auto fields must remain directly inside their class.");
  validateAutosMemberNames(outside, destination, members.find((section) => section.id === "autos")?.text ?? "");
  return members;
}
