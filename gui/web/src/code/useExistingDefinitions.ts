import { useEffect, useMemo, useState } from "react";
import { useSettingsStore } from "../features/settings/settingsStore";
import { fileLocation, placement } from "../features/robotCode/where";
import { readCodeFile } from "../features/sync/sourceFiles";
import { isTauri } from "../platform/tauriBridge";
import { definedSymbols, definitionSources, definitionStatements, type CodeLang, type DefinedSymbols } from "./";

const EMPTY: DefinedSymbols = { composers: new Set() };
const NO_STATEMENTS: ReadonlyMap<string, string> = new Map();
const NO_SOURCES: ReadonlyMap<string, { start: number; end: number; text: string }> = new Map();

/** File detection uses the same root and relative destination as desktop writes. */
export function useExistingDefinitions(lang: CodeLang, active: boolean) {
  const dir = useSettingsStore((state) => state.codebaseDir);
  const destinations = useSettingsStore((state) => state.robotCode[lang]);
  const file = placement("autos", lang, destinations);
  const [source, setSource] = useState<{ path: string; text: string } | null>(null);
  const [revision, refresh] = useState(0);
  const path = file?.path;
  const beside = !!file?.beside;
  useEffect(() => {
    if (!active || !path || !isTauri()) { setSource(null); return; }
    let current = true;
    setSource(null);
    const location = fileLocation(dir, lang, { path, beside });
    void readCodeFile(location.root, location.path).then((text) => { if (current) setSource({ path, text }); }, () => { if (current) setSource(null); });
    return () => { current = false; };
  }, [active, dir, lang, path, beside, revision]);
  const readable = source !== null && source.path === path;
  const defined = useMemo(() => readable ? definedSymbols(source.text, lang) : EMPTY, [readable, source, lang]);
  const statements = useMemo(() => readable ? definitionStatements(source.text, lang) : NO_STATEMENTS, [readable, source, lang]);
  // each definition's text as the file has it, for a line diff against the generated one.
  const sources = useMemo(() => readable ? definitionSources(source.text, lang) : NO_SOURCES, [readable, source, lang]);
  // the browser build has no robot project, so it names no file.
  return { defined, statements, sources, fileName: isTauri() ? file?.file ?? null : null, spot: file?.spot ?? null, readable,
    refresh: () => refresh((value) => value + 1) };
}
