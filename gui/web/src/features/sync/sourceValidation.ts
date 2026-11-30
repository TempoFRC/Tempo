import { definedSymbols, sourceMask } from "../../code/existing";
import { inspectManagedSource, type ManagedSection, type SourceLanguage } from "./managedSource";

export function declaredSourceSymbols(source: string, language: SourceLanguage): Set<string> {
  const known = definedSymbols(source, language);
  const result = new Set(known.composers);
  // a Setlist created by its constructor or by its named factory,
  // and in C++ also one declared in place.
  const patterns = language === "java" ? [/\bSetlist\s+([A-Za-z_]\w*)\s*=/g]
    : language === "python" ? [/^\s*([A-Za-z_]\w*)\s*=\s*\(?\s*(?:tempo(?:\.wpi)?\.)?Setlist\s*(?:\(|\.\s*named\s*\()/gm]
    : [/\b(?:auto|tempo::Setlist)\s+([A-Za-z_]\w*)\s*=\s*tempo::(?:wpi::)?Setlist\s*(?:\(|\{|::\s*named\s*\()/g,
      /\btempo::Setlist\s+([A-Za-z_]\w*)\s*[({]/g];
  const code = sourceMask(source, language).code;
  for (const pattern of patterns) {
    for (const match of code.matchAll(pattern)) result.add(match[1]);
  }
  return result;
}

/** Duplicate robot definitions outside owned sections require an explicit source edit. */
export function validateSourceDefinitions(source: string, language: SourceLanguage, sections: ManagedSection[]): void {
  const regions = inspectManagedSource(source, language).filter((region) => sections.some((section) => section.id === region.id));
  const handwritten = source.split(/\r\n|\n|\r/).map((line, index) =>
    regions.some((region) => index >= region.startLine && index <= region.endLine) ? "" : line).join("\n");
  const existing = declaredSourceSymbols(handwritten, language);
  const generated = declaredSourceSymbols(sections.map((section) => section.text).join("\n"), language);
  const duplicates = [...generated].filter((symbol) => existing.has(symbol));
  if (duplicates.length) throw new Error(`Definitions already exist outside Tempo sections: ${duplicates.join(", ")}. Remove or rename them before syncing.`);
}
