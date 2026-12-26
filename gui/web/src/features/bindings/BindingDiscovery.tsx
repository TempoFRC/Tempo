import { createContext, useContext, useEffect, useState } from "react";
import { Icon } from "../../components/Icon";
import { navigate } from "../../app/router";
import { InfoHint } from "../../components/InfoHint";
import { isTauri } from "../../platform/tauriBridge";
import { openLink } from "../../platform/externalLink";
import { useWorkspaceActivity } from "../../workspace/activity";
import { fileLocation, insertedAutosFile, placement } from "../robotCode/where";
import { trackingKey, writtenFile } from "../robotCode/writtenFiles";
import { useCodeActivity } from "../robotCode/codeActivity";
import { readCodeFile } from "../sync/sourceFiles";
import type { Lang } from "../../planner/types";
import { autosBlock, spotCommands, spottedBindings, type SpottedCommand } from "./spottedCommands";
import { useSettingsStore } from "../settings/settingsStore";
import { uniqueDiscovered, type BindingKind, type DiscoveredBinding } from "./codeDiscovery";
import { ANNOTATION_SETUP_URL, desktopCodeReader, discoverFromCode, MissingAnnotationList, type Discovery } from "./codeImport";

export const discoveredReference = (entry: Pick<DiscoveredBinding, "name" | "call">) => entry.call ? `${entry.name}()` : entry.name;

type ProjectDiscovery = {
  desktop: boolean;
  state: "unconfigured" | "reading" | "ready" | "error";
  found: DiscoveredBinding[];
  problems: string[];
  /** the read failed because the project has no annotation list to read. */
  setup: boolean;
  /** command members Tempo's autos block uses, marked or not, in `spottedFile`. */
  spotted: SpottedCommand[];
  /** the autos file, relative to the code folder, that `spotted` was read from. */
  spottedFile: string;
  folder: string;
  refresh: () => void;
};

export const BindingDiscoveryContext = createContext<ProjectDiscovery | null>(null);

type DiscoveryResult = { discovery?: Discovery; error?: string; setup?: boolean; spotted: SpottedCommand[] };

/** the commands Tempo's autos block in `file` uses; none when Tempo hasn't written the block or can't find it. */
async function readSpotted(codebaseDir: string, file: string, beside: boolean, lang: Lang): Promise<SpottedCommand[]> {
  if (!file) return [];
  const { root, path } = fileLocation(codebaseDir, lang, { path: file, beside });
  const slices = writtenFile(trackingKey(root, lang, path), "autos")?.slices;
  if (!slices) return [];
  const source = await readCodeFile(root, path);
  const block = autosBlock(source, lang, slices);
  return block ? spotCommands(source, lang, block) : [];
}

/** one read per robot project, folder file and language, shared by the Commands, Sensors and
 *  Extensions screens. Refresh and the window regaining focus drop it; a read started
 *  before that never stores. */
const discoveries = new Map<string, DiscoveryResult>();
const reads = new Map<string, symbol>();
const listeners = new Set<() => void>();
const announce = () => { for (const listener of listeners) listener(); };

/** forgets every stored read, so the next screen reads the project again. */
export function clearProjectDiscovery() {
  discoveries.clear();
  reads.clear();
  announce();
}

export function useProjectDiscovery(): ProjectDiscovery {
  const activity = useWorkspaceActivity();
  const desktop = isTauri() && activity === "workspace";
  const codebaseDir = useSettingsStore((state) => state.codebaseDir);
  const codebaseFile = useSettingsStore((state) => insertedAutosFile(state.defaultLang, state.robotCode[state.defaultLang]));
  const beside = useSettingsStore((state) => !!placement("autos", state.defaultLang, state.robotCode[state.defaultLang])?.beside);
  const lang = useSettingsStore((state) => state.defaultLang);
  // each write the Code screen logs changes Tempo's block, so the commands it uses are read again.
  const written = useCodeActivity((state) => state.entries[0]?.id ?? 0);
  const key = JSON.stringify([codebaseDir, codebaseFile, lang, written]);
  const [tick, rerender] = useState(0);
  useEffect(() => {
    const listener = () => rerender((value) => value + 1);
    listeners.add(listener);
    return () => { listeners.delete(listener); };
  }, []);
  // a build or an edit made in another program shows up once the editor's window
  // has focus again.
  useEffect(() => {
    if (!desktop) return;
    window.addEventListener("focus", clearProjectDiscovery);
    return () => window.removeEventListener("focus", clearProjectDiscovery);
  }, [desktop]);
  const ready = discoveries.get(key);
  useEffect(() => {
    if (!desktop || !codebaseDir.trim() || ready || reads.has(key)) return;
    const token = Symbol(key);
    reads.set(key, token);
    const store = (result: DiscoveryResult) => {
      if (reads.get(key) !== token) return;
      reads.delete(key);
      // a read for the same project before a later write is superseded.
      const project = key.slice(0, key.lastIndexOf(","));
      for (const old of discoveries.keys()) if (old.startsWith(project)) discoveries.delete(old);
      discoveries.set(key, result);
      announce();
    };
    void Promise.all([
      discoverFromCode({ codebaseDir, codebaseFile, lang }, desktopCodeReader).then(
        (discovery): Omit<DiscoveryResult, "spotted"> => ({ discovery }),
        (error: unknown) => ({ error: error instanceof Error ? error.message : String(error), setup: error instanceof MissingAnnotationList })),
      readSpotted(codebaseDir, codebaseFile, beside, lang).catch(() => []),
    ]).then(([result, spotted]) => store({ ...result, spotted }));
  }, [desktop, codebaseDir, codebaseFile, beside, lang, key, ready, tick]);
  return {
    desktop,
    state: !codebaseDir.trim() ? "unconfigured" : !ready ? "reading" : ready.error ? "error" : "ready",
    found: desktop ? uniqueDiscovered(ready?.discovery?.found ?? []) : [],
    setup: Boolean(ready?.setup),
    spotted: desktop ? ready?.spotted ?? [] : [],
    spottedFile: codebaseFile,
    problems: ready?.error ? [ready.error] : ready?.discovery?.unreadable.map((entry) => `${entry.file}: ${entry.reason}`) ?? [],
    folder: codebaseDir.replace(/[\\/]src[\\/]main[\\/](java|cpp)[\\/]*$/, "").replace(/[\\/]+$/, "").split(/[\\/]/).at(-1) ?? "",
    refresh: () => {
      discoveries.delete(key);
      reads.delete(key);
      announce();
    },
  };
}

/** where the Library read robot code from, with a link to the Code screen, which chooses the project. */
export function DiscoveryStatus({ discovery }: { discovery: ProjectDiscovery }) {
  if (!discovery.desktop) return null;
  const { state, folder, problems } = discovery;
  const label = state === "unconfigured" ? "No robot project" : state === "reading" ? "Reading robot project"
    : state === "error" ? "Robot project unavailable" : `Read from ${folder}`;
  return <div className="binding-discovery">
    <span role="status" className="binding-discovery__state">{state === "ready" && <Icon name="check" size={14} className="binding-discovery__ok" />}{label}</span>
    {(state === "unconfigured" || problems.length > 0) && <InfoHint text={problems.join("\n") || "Choose the robot project on the Code screen."} />}
    {discovery.setup && <a className="binding-discovery__link" href={ANNOTATION_SETUP_URL} target="_blank" rel="noreferrer"
      onClick={(event) => { event.preventDefault(); openLink(event.currentTarget.href); }}>Setup guide</a>}
    <a className="binding-discovery__link" href="#code" title="The Code screen chooses the robot project Tempo reads"
      onClick={(event) => { event.preventDefault(); navigate({ view: "code" }); }}>Scan settings</a>
  </div>;
}

/** where a code name can be found in robot code: what code marks, then the commands Tempo's autos use. */
const codeEntries = (discovery: ProjectDiscovery) => [...discovery.found, ...spottedBindings(discovery)];

/** the robot code entry a code name matches, and how far the read has got. */
export function useCodeLocation(kind: BindingKind, reference: string): { entry?: DiscoveredBinding; state: ProjectDiscovery["state"] | "browser" } {
  const discovery = useContext(BindingDiscoveryContext);
  if (!discovery?.desktop) return { state: "browser" };
  const matches = codeEntries(discovery).filter((entry) => entry.kind === kind && discoveredReference(entry) === reference);
  return { entry: matches.find((match) => !match.unusable) ?? matches[0], state: discovery.state };
}

/** where a code name was found in robot code: its file (with the line in the details panel), or why not. */
export function BindingCodeLocation({ id, kind, reference, inspector = false }: {
  id?: string; kind: BindingKind; reference: string; inspector?: boolean;
}) {
  const discovery = useContext(BindingDiscoveryContext);
  if (!discovery?.desktop) return null;
  const matches = codeEntries(discovery).filter((entry) => entry.kind === kind && discoveredReference(entry) === reference);
  const entry = matches.find((match) => !match.unusable) ?? matches[0];
  const location = entry?.file ?? entry?.where;
  const label = entry ? location?.split(/[\\/]/).at(-1)
    : !reference ? "No code name" : discovery.state === "ready" ? "Not in robot code"
      : discovery.state === "reading" ? "Reading robot project" : "Not checked";
  return <span id={id} className={`binding-location${entry ? " binding-location--found" : " binding-location--missing"}`} title={inspector ? location : undefined}>
    <Icon name={entry ? "check" : "warning"} size={13} />
    <span>{label}{entry?.line && inspector ? `:${entry.line}` : ""}</span>
    {entry?.unusable && <InfoHint text={entry.unusable} />}
  </span>;
}
