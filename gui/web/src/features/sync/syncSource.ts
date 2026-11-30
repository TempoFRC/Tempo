import { inspectManagedSource, type ManagedRegion, type ManagedSection, type SourceLanguage } from "./managedSource";
import { inspectPlainSource, withoutPlainSource, type PlainSlice } from "./plainSource";
import { findSourceDestinations, isAutosMemberRegion, validateAutosMemberNames } from "./sourceDestinations";
import { javaAutoMembers } from "./javaAutoMembers";
import { adaptSyncImports } from "./sourceImports";
import { validateSourceDefinitions } from "./sourceValidation";

/** Where generated code already sits in a file: its tracked blocks and how they were placed. */
export interface SourcePlacement {
  slices?: readonly PlainSlice[];
  autosPlacement?: "members";
}

/**
 * `source` with the lines of each marked config and waypoints block blanked.
 * Those blocks are Tempo's, each with imports of its own, so the autos
 * neither lean on their imports nor read their code as the team's.
 */
function withoutMarkedBlocks(source: string, language: SourceLanguage): string {
  let regions: ManagedRegion[];
  try { regions = inspectManagedSource(source, language).filter((region) => /^(?:config|poses)/.test(region.id)); } catch { return source; }
  if (!regions.length) return source;
  return source.split(/(?<=\n)/).map((line, index) => regions.some((region) => index >= region.startLine && index <= region.endLine) ? line.replace(/[^\r\n]/g, "") : line).join("");
}

/**
 * Adapts generated sections to the file they go into: imports the file already
 * has are dropped, and its other code must not define the same paths and autos.
 */
export function prepareSyncSections(source: string, language: SourceLanguage, sections: ManagedSection[], target?: SourcePlacement): ManagedSection[] {
  const outside = withoutMarkedBlocks(target?.slices ? withoutPlainSource(source, language, target.slices) : source, language);
  const prepared = adaptSyncImports(outside, language, sections);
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
