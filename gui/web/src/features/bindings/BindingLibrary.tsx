import { useMeasurements } from "../../units/useMeasurements";
import { plural } from "../../vocabulary/text";
import { formatMeasurement, type UnitPreferences } from "../../units/measurements";
import { useContext, useEffect, useId, useMemo, useRef, useState, type ReactNode } from "react";
import { navigate } from "../../app/router";
import { innerNodes, type RunStep, type SetlistNode } from "../autos/tree";
import { DIRECTIONS } from "./bindingsModel";
import { Button } from "../../components/Button";
import { InfoHint } from "../../components/InfoHint";
import { RightPanel } from "../../components/panel/RightPanel";
import { useAppUiStore } from "../../app/appUiStore";
import { usePracticeStage } from "../../app/shellMain";
import { rememberLibraryView } from "./libraryView";
import { useProjectStore } from "../../workspace/projectStore";
import { useBindingsStore } from "./bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useRobotStore, type CommandEffect, type NamedRobotExtension } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingEditorStore, type BindingKind } from "./bindingEditorStore";
import "./bindingLibrary.css";
import { languageLabel } from "./commandLookup";
import { bindingReferenceIssue } from "./BindingReference";
import { BindingCodeLocation, BindingDiscoveryContext, discoveredReference, DiscoveryStatus, useProjectDiscovery } from "./BindingDiscovery";
import { mergeDiscovered, type DiscoveredBinding } from "./codeDiscovery";
import { foundEntries, foundIssue, useAutoAddFound } from "./foundInCode";
import type { Lang } from "../../planner/types";

/** a step with its own run commands: a path drive or a drive to a target. */
const isRunStep = (node: SetlistNode): node is RunStep => node.kind === "composer" || node.kind === "to";

export function useBindingUses(id: string | undefined, pathAlias?: string) {
  const autos = useProjectStore((state) => state.autos);
  const paths = useProjectStore((state) => state.paths);
  const draftPathId = useEditorStore((state) => state.pathId);
  const draftWaypoints = useEditorStore((state) => state.waypoints);
  const commands = useBindingsStore((state) => state.bindings.commands);
  return useMemo(() => {
    const uses: { id: string; name: string; view: "auto" | "path" }[] = [];
    if (!id) return uses;
    // a code-only step runs this command while its code is the command's code name.
    const library = commands.find((command) => command.id === id);
    if (pathAlias?.trim()) {
      const hasAlias = (waypoints: typeof draftWaypoints) => waypoints.some((waypoint) =>
        waypoint.events?.some((event) => event.name.trim() === pathAlias.trim())
        || waypoint.failCase?.command.trim() === pathAlias.trim()
        || waypoint.arriveWith?.command.trim() === pathAlias.trim());
      for (const path of Object.values(paths)) {
        if (hasAlias(path.waypoints) || (draftPathId === path.id && hasAlias(draftWaypoints))) {
          uses.push({ id: path.id, name: path.name, view: "path" });
        }
      }
    }
    for (const auto of Object.values(autos)) {
      const stack: SetlistNode[] = [auto.root];
      let found = false;
      while (stack.length > 0) {
        const node = stack.pop()!;
        if (node.kind === "command" && (node.commandId === id || node.code && library?.codeRefs?.[node.code.lang] === node.code.text)) found = true;
        if (isRunStep(node) && node.commands?.some((entry) => entry.commandId === id)) found = true;
        stack.push(...innerNodes(node));
      }
      if (found) uses.push({ id: auto.id, name: auto.name, view: "auto" });
    }
    return uses;
  }, [id, pathAlias, autos, paths, draftPathId, draftWaypoints, commands]);
}

/** the paths with a leg that ends early on the sensor `id`, and the autos that check it. */
export function useSensorUses(id: string | undefined) {
  const paths = useProjectStore((state) => state.paths);
  const autos = useProjectStore((state) => state.autos);
  const draftPathId = useEditorStore((state) => state.pathId);
  const draftWaypoints = useEditorStore((state) => state.waypoints);
  return useMemo(() => {
    const uses: ReturnType<typeof useBindingUses> = [];
    if (!id) return uses;
    const checks = (waypoints: typeof draftWaypoints) => waypoints.some((waypoint) => waypoint.untilSensor?.trim() === id);
    for (const path of Object.values(paths)) {
      if (checks(path.waypoints) || (draftPathId === path.id && checks(draftWaypoints))) {
        uses.push({ id: path.id, name: path.name, view: "path" });
      }
    }
    // a Check, or the end when or at command of a path drive, that reads the sensor.
    const reads = (node: SetlistNode): boolean =>
      (node.kind === "check" && node.condition.kind === "sensor" && node.condition.sensorId === id)
      || (isRunStep(node) && (node.commands ?? []).some((entry) => entry.untilSensor === id
        || (entry.at?.kind === "sensor" && entry.at.sensorId === id)))
      || innerNodes(node).some(reads);
    for (const auto of Object.values(autos)) {
      if (reads(auto.root)) uses.push({ id: auto.id, name: auto.name, view: "auto" });
    }
    return uses;
  }, [id, paths, autos, draftPathId, draftWaypoints]);
}

/** a path command name that matches no command's name, with the paths that use it. */
export interface UnlinkedAlias { alias: string; paths: string[] }

/** path command names that match no command's name, each with the names of the paths that use it. */
export function useUnlinkedAliases(): UnlinkedAlias[] {
  const paths = useProjectStore((state) => state.paths);
  const commands = useBindingsStore((state) => state.bindings.commands);
  const draftPathId = useEditorStore((state) => state.pathId);
  const draftWaypoints = useEditorStore((state) => state.waypoints);
  return useMemo(() => {
    const linked = new Set(commands.map((command) => (command.name ?? command.label).trim()));
    const users = new Map<string, Map<string, string>>();
    for (const path of Object.values(paths)) {
      const waypoints = draftPathId === path.id ? [...path.waypoints, ...draftWaypoints] : path.waypoints;
      for (const waypoint of waypoints) {
        for (const raw of [...(waypoint.events ?? []).map((event) => event.name), waypoint.failCase?.command, waypoint.arriveWith?.command]) {
          const alias = raw?.trim();
          if (!alias || linked.has(alias)) continue;
          users.set(alias, (users.get(alias) ?? new Map()).set(path.id, path.name));
        }
      }
    }
    return [...users].map(([alias, ids]) => ({ alias, paths: [...ids.values()].sort((a, b) => a.localeCompare(b)) }))
      .sort((a, b) => a.alias.localeCompare(b.alias));
  }, [paths, commands, draftPathId, draftWaypoints]);
}


/** where an item is used, as the details panel says it: "2 autos and 1 path", or "Not used". */
export function usesText(uses: ReturnType<typeof useBindingUses>): string {
  const autos = uses.filter((use) => use.view === "auto").length, paths = uses.length - autos;
  if (uses.length === 0) return "Not used";
  return [autos ? plural(autos, "auto") : "", paths ? plural(paths, "path") : ""].filter(Boolean).join(" and ");
}

/** a reference count as a row shows it. */
export const usageLabel = (count: number) => count === 0 ? "Not used" : `Used in ${count}`;

/** the details panel's Used in row. */
export function BindingUses({ uses, label = "Used in" }: { uses: ReturnType<typeof useBindingUses>; label?: string }) {
  return <section aria-label="Where used"><DetailRow label={label}>
    <span className="binding-detail__text" title="Paths and autos that name this directly. Several references in one path or auto count once.">{usesText(uses)}</span>
  </DetailRow></section>;
}

/** a labelled group inside the details panel, such as an inline extension. */
export function BindingSection({ title, hint, children }: { title: string; hint?: string; children: ReactNode }) {
  return <section className="binding-section" aria-label={title}>
    <h3>{title}{hint && <InfoHint text={hint} />}</h3>
    <div className="binding-section__body">{children}</div>
  </section>;
}

/** a row of the details panel: the label at the left, the control at the right. */
export function DetailRow({ label, htmlFor, children, className }: { label: ReactNode; htmlFor?: string; children: ReactNode; className?: string }) {
  return <div className={`binding-detail__row${className ? ` ${className}` : ""}`}>
    {htmlFor ? <label htmlFor={htmlFor}>{label}</label> : <span className="binding-detail__label">{label}</span>}
    <div className="binding-detail__control">{children}</div>
  </div>;
}

const KIND_NAME = { command: "Command", sensor: "Sensor", extension: "Extension" } as const;

/**
 * The details panel's content for one item: its kind over its name, the rows,
 * then `context` (the footprint) and a bottom bar with `actions` (Delete, or
 * Cancel and Add while creating).
 */
export function BindingDetail({ kind, label, creating, actions, context, children, pending = false, codeReference = "" }: {
  kind: "command" | "sensor" | "extension"; label: string; creating: boolean;
  actions: ReactNode; context: ReactNode; children: ReactNode; pending?: boolean; codeReference?: string;
}) {
  useEffect(() => {
    if (creating) useBindingEditorStore.setState({ draftLabel: label, draftCode: codeReference });
  }, [creating, label, codeReference]);
  return <div className="binding-detail">
    <header className="binding-detail__header">
      <span className="binding-detail__kind">{creating ? `New ${kind}` : KIND_NAME[kind]}</span>
      <h2>{label || (creating ? `New ${kind}` : `Unnamed ${kind}`)}</h2>
    </header>
    <div className="binding-detail__body">
      {pending && <div role="status" className="binding-library__issues">Extension selection not saved</div>}
      {children}
    </div>
    {context}
    <div className="binding-detail__bar">{actions}</div>
  </div>;
}

const KIND_TEXT = {
  command: { plural: "commands", label: "Commands", view: "commands" },
  sensor: { plural: "sensors", label: "Sensors", view: "sensors" },
  extension: { plural: "extensions", label: "Extensions", view: "extensions" },
} as const;

export function BindingEmpty({ kind, missing = false }: { kind: BindingKind; missing?: boolean }) {
  return <div className="binding-library__empty"><h2 className="tempo-empty__title">
    {missing ? `${kind[0].toUpperCase()}${kind.slice(1)} not found` : `No ${KIND_TEXT[kind].plural} yet`}
  </h2></div>;
}

/** opens a new draft of `kind` in the details panel, named `label` when given. */
export function startBindingAdd(kind: BindingKind, keep?: string, label?: string) {
  navigate({ view: VIEWS[kind], ...(keep ? { id: keep } : {}) });
  useBindingEditorStore.getState().start(kind, label);
}

const VIEWS = { command: "commands", sensor: "sensors", extension: "extensions" } as const;

/**
 * Delete at the bottom of the details panel. It asks first, saying how many
 * paths and autos the item leaves unresolved.
 */
export function BindingDelete({ label, uses, onDelete }: {
  label: string; uses: ReturnType<typeof useBindingUses>; onDelete: () => void;
}) {
  const [confirming, setConfirming] = useState(false);
  const cancel = useRef<HTMLButtonElement>(null);
  const trigger = useRef<HTMLButtonElement>(null);
  useEffect(() => { if (confirming) cancel.current?.focus(); }, [confirming]);
  const dismiss = () => { setConfirming(false); trigger.current?.focus(); };
  const title = uses.length > 0
    ? `Delete. ${usesText(uses)} ${uses.length === 1 ? "uses" : "use"} it; deleting this link leaves those references unresolved.`
    : "Delete. Anything that uses it is left unresolved.";
  return <div className="binding-library__delete">
    <Button ref={trigger} size="sm" variant="danger" aria-label={`Delete ${label}`} title={title} onClick={() => setConfirming(true)}>Delete</Button>
    {confirming && <section role="alertdialog" aria-label={`Delete ${label}`} aria-describedby="binding-delete-warning"
      onKeyDown={(event) => { if (event.key === "Escape") dismiss(); }}>
      <p id="binding-delete-warning">{uses.length > 0
        ? `“${label}” is used by ${uses.length} ${uses.some((use) => use.view === "path") ? (uses.length === 1 ? "document" : "documents") : (uses.length === 1 ? "auto" : "autos")}. Deleting this link leaves those references unresolved.`
        : `Delete the link “${label}”?`}</p>
      <div className="binding-library__actions">
        <Button ref={cancel} size="sm" onClick={dismiss}>Cancel</Button>
        <Button size="sm" variant="danger" aria-label="Delete link permanently" onClick={() => { setConfirming(false); onDelete(); }}>Delete</Button>
      </div>
    </section>}
  </div>;
}

/** focus after a draft is canceled: the toolbar's New. */
export function focusBindingAdd(_kind: "command" | "sensor" | "extension") {
  document.querySelector<HTMLButtonElement>(".binding-library__new")?.focus();
}

interface LibraryEntry {
  id: string;
  label: string;
  codeRefs?: { java: string; python: string; cpp: string };
  name?: string;
  driveOwnership?: string;
  effect?: CommandEffect;
  extension?: { frontM: number; backM: number; leftM: number; rightM: number };
}

/** the extra space an extension adds, side by side: "Front 0.30 m · Left 0.10 m". */
function extraSpace(extension: NonNullable<LibraryEntry["extension"]>, preferences: UnitPreferences): string {
  const sides = DIRECTIONS.filter(([key]) => extension[key] > 0).map(([key, label]) => `${label} ${formatMeasurement(extension[key], "m", preferences)}`);
  return sides.length ? sides.join(" · ") : "None";
}

const DRIVES: Record<string, string> = { drivetrain: "Yes", none: "No", unknown: "Not specified" };

/** a command's footprint effect in a few words: "Intake out while running", "Back to bumpers". */
export function footprintSummary(effect: CommandEffect | undefined, extensions: readonly NamedRobotExtension[]): string {
  if (!effect || effect.kind === "none") return "—";
  if (effect.kind === "clear") return "Back to bumpers";
  const target = effect.target;
  const name = !target ? "No extension" : "inline" in target ? "Custom size"
    : extensions.find((entry) => entry.id === target.ref)?.name || "Missing extension";
  return `${name} ${effect.kind === "set" ? "until changed" : "while running"}`;
}

function BindingRow({ kind, entry, selected, issue, onSelect }: {
  kind: BindingKind; entry: LibraryEntry; selected: boolean; issue: boolean; onSelect: () => void;
}) {
  const language = useSettingsStore((state) => state.defaultLang);
  const measure = useMeasurements();
  const commands = useBindingsStore((state) => state.bindings.commands);
  const extensions = useRobotStore((state) => state.config.extensions) ?? [];
  const commandUses = useBindingUses(kind === "command" ? entry.id : undefined, entry.name ?? entry.label);
  const sensorUses = useSensorUses(kind === "sensor" ? entry.id : undefined);
  const uses = kind === "extension"
    ? commands.filter((command) => command.effect.target && "ref" in command.effect.target && command.effect.target.ref === entry.id).length
    : (kind === "command" ? commandUses : sensorUses).length;
  const desktop = useContext(BindingDiscoveryContext)?.desktop ?? false;
  const ids = useId();
  const label = entry.label || `Unnamed ${kind}`;
  const code = kind === "extension" ? "" : entry.codeRefs?.[language] || "";
  const problem = issue && kind !== "extension"
    ? (code ? bindingReferenceIssue(code, language, kind) ?? undefined : `Needs a ${languageLabel(language)} code name.`) : undefined;
  const described = [`${ids}-column`, `${ids}-code`, ...(kind !== "extension" && desktop ? [`${ids}-where`] : []), `${ids}-uses`,
    ...(problem ? [`${ids}-problem`] : [])].join(" ");
  return <div className="binding-row" role="option" aria-selected={selected} aria-labelledby={`${ids}-name`}
    aria-describedby={described} data-entry-id={entry.id} data-issue={problem ? true : undefined} tabIndex={0}
    onClick={onSelect} onKeyDown={(event) => {
      if (event.target !== event.currentTarget) return;
      if (event.key === "Enter" || event.key === " ") { event.preventDefault(); onSelect(); }
    }}>
    <span className="binding-row__name"><span id={`${ids}-name`}>{label}</span>{problem && !code ? <span aria-hidden="true"> · no {languageLabel(language)} name</span> : null}</span>
    {kind === "extension" ? <>
      {DIRECTIONS.map(([key]) => <span key={key} className="binding-row__number" aria-hidden="true">{measure.value(entry.extension![key], "m", 2)}</span>)}
      <span id={`${ids}-code`} className="binding-library__sr-only">{extraSpace(entry.extension!, measure.preferences)}</span>
    </> : <>
      <span id={`${ids}-code`} className={`binding-row__code${problem && code ? " binding-row__code--issue" : ""}${code ? "" : " binding-row__code--empty"}`} title={problem}>
        {code || "No code name"}
      </span>
      {kind === "command" && <>
        <span>{DRIVES[entry.driveOwnership ?? "unknown"] ?? "Not specified"}</span>
        <span>{footprintSummary(entry.effect, extensions)}</span>
      </>}
      {desktop && <BindingCodeLocation id={`${ids}-where`} kind={kind} reference={code} />}
    </>}
    <span className="binding-row__number" title={usageLabel(uses)} aria-hidden="true">{uses}</span>
    <span id={`${ids}-column`} className="binding-library__sr-only">{kind === "extension" ? "Beyond the bumpers" : "Code name"}</span>
    <span id={`${ids}-uses`} className="binding-library__sr-only">{usageLabel(uses)}</span>
    {problem && <span id={`${ids}-problem`} className="binding-library__sr-only">{problem}</span>}
  </div>;
}

const MARKERS: Record<Lang, Record<"command" | "sensor", string>> = {
  java: { command: "@TempoCommand", sensor: "@TempoSensor" },
  python: { command: "tempo_command", sensor: "tempo_sensor" },
  cpp: { command: "TEMPO_COMMAND", sensor: "TEMPO_SENSOR" },
};

function FoundBindingRow({ entry, onAdd }: { entry: DiscoveredBinding; onAdd: () => void }) {
  const language = useSettingsStore((state) => state.defaultLang);
  const bindings = useBindingsStore((state) => state.bindings);
  const reference = discoveredReference(entry);
  const issue = foundIssue(entry, bindings, language);
  const source = entry.spotted ? "Used in Tempo's autos, not marked" : (entry.file ?? entry.where).split(/[\\/]/).at(-1);
  return <div className="binding-found" role="group" aria-label={`Found ${entry.kind} ${entry.name}`}>
    <span className="binding-found__signature">{entry.spotted ? reference : `${MARKERS[language][entry.kind]} ${reference}`}</span>
    <span className="binding-found__source">{source}</span>
    {issue && <span className="binding-found__issue">{issue}</span>}
    <Button size="sm" disabled={Boolean(issue)} aria-label={`Add ${entry.kind} ${entry.name}`} onClick={onAdd}>Add</Button>
  </div>;
}

/**
 * The Library screen: a header across its full width, and under it one table
 * of commands, sensors or extensions, chosen by its tabs, with what robot
 * code offers under it and the selected item's details on the right. `children` fills the details panel.
 */
export function BindingLibrary({ singular, activeId, children }: {
  title?: string; singular: BindingKind; help?: string; activeId?: string; children: ReactNode;
}) {
  const discovery = useProjectDiscovery();
  const draftLabel = useBindingEditorStore((state) => state.draftLabel);
  const draftCode = useBindingEditorStore((state) => state.draftCode);
  const [query, setQuery] = useState("");
  const bindings = useBindingsStore((state) => state.bindings);
  const extensions = useRobotStore((state) => state.config.extensions) ?? [];
  const language = useSettingsStore((state) => state.defaultLang);
  const creating = useBindingEditorStore((state) => state.creating);
  const persistenceError = useBindingsStore((state) => state.migrationError);
  const unlinkedAliases = useUnlinkedAliases();
  const practice = usePracticeStage();
  const view = VIEWS[singular];
  useEffect(() => rememberLibraryView(view), [view]);
  const entries: Record<BindingKind, readonly LibraryEntry[]> = {
    command: bindings.commands as readonly LibraryEntry[],
    sensor: bindings.sensors as readonly LibraryEntry[],
    extension: extensions.map((entry): LibraryEntry => ({ id: entry.id, label: entry.name, extension: entry.extension })),
  };
  const kind = singular;
  const search = query.trim().toLowerCase();
  const filtered = entries[kind].filter((entry) => entry.label.toLowerCase().includes(search)
    || (entry.codeRefs?.[language] ?? "").toLowerCase().includes(search));
  useAutoAddFound(discovery, language);
  // marked entries Library lacks, then commands Tempo's autos use that nothing marks.
  const unadded = kind === "extension" ? [] : foundEntries(discovery, bindings, language, discovery.state === "ready").missing
    .filter((entry) => entry.kind === kind);
  const found = unadded.filter((entry) => entry.name.toLowerCase().includes(search) || entry.where.toLowerCase().includes(search));
  const addable = unadded.filter((entry) => !foundIssue(entry, bindings, language));
  const unlinked = kind === "command" ? unlinkedAliases.filter(({ alias }) => alias.toLowerCase().includes(search)) : [];
  const length = useMeasurements().preferences.units;
  const columns = kind === "extension" ? ["Name", ...DIRECTIONS.map(([, label]) => `${label} (${length})`), "Used"]
    : ["Name", "Code name", ...(kind === "command" ? ["Drives", "Footprint"] : []), ...(discovery.desktop ? ["In robot code"] : []), "Used"];
  const select = (id: string) => navigate({ view, id });
  const add = (entry: DiscoveredBinding) => {
    let id: string | undefined;
    useBindingsStore.getState().setBindings((current) => {
      const merged = mergeDiscovered(current, [entry], language).bindings;
      id = (entry.kind === "command" ? merged.commands : merged.sensors).find((item) => item.codeRefs[language] === discoveredReference(entry))?.id;
      return merged;
    });
    if (id) navigate({ view: VIEWS[entry.kind], id });
  };
  return <BindingDiscoveryContext.Provider value={discovery}><main className={`binding-library${discovery.desktop ? " binding-library--desktop" : ""}`}
    data-testid={`${KIND_TEXT[kind].plural}-screen`} data-kind={kind}>
    <header className="binding-library__toolbar tempo-page-header">
      {practice && <span className="practice-bar__label">Practice</span>}
      <h1 className="binding-library__title">Library</h1>
      <DiscoveryStatus discovery={discovery} />
      <span className="binding-library__spacer" />
      <input type="search" className="binding-library__search" placeholder="Search" aria-label="Search library"
        value={query} onChange={(event) => setQuery(event.target.value)} />
      {discovery.desktop && <Button disabled={discovery.state === "reading" || discovery.state === "unconfigured"}
        onClick={discovery.refresh}>Rescan code</Button>}
      <Button variant="primary" className="binding-library__new" aria-label={`New ${kind}`} aria-pressed={creating === kind}
        disabled={creating === kind} onClick={() => { setQuery(""); startBindingAdd(kind, activeId); }}>New</Button>
    </header>
    <div className="binding-library__body">
      <div className="binding-library__main">
        <LibraryTabs kind={kind} counts={{ command: entries.command.length, sensor: entries.sensor.length, extension: entries.extension.length }} />
        <div className="binding-library__scroll" role="tabpanel" aria-label={KIND_TEXT[kind].label}>
          <div className="binding-library__table" data-columns={columns.length}>
            <div className="binding-library__columns" aria-hidden="true">
              {columns.map((column) => <span key={column}>{column}</span>)}
            </div>
            <div role="listbox" aria-label={KIND_TEXT[kind].label} className="binding-library__rows">
              {filtered.map((entry) => <BindingRow key={entry.id} kind={kind} entry={entry}
                selected={!creating && activeId === entry.id}
                issue={kind !== "extension" && (!entry.codeRefs?.[language] || Boolean(bindingReferenceIssue(entry.codeRefs[language], language, kind)))}
                onSelect={() => select(entry.id)} />)}
              {creating === kind && <div className="binding-row" role="option" aria-selected="true" aria-label={`New ${kind}`}>
                <span className="binding-row__name">{draftLabel || `New ${kind}`}</span>
                {kind !== "extension" && <span className="binding-row__code">{draftCode}</span>}
              </div>}
            </div>
            {search && filtered.length === 0 && entries[kind].length > 0 && <p className="binding-library__no-matches">No matches</p>}
            {!search && entries[kind].length === 0 && creating !== kind && <p className="binding-library__none">{`No ${KIND_TEXT[kind].plural} yet`}</p>}
          </div>
          {found.length > 0 && <section className="binding-library__found" aria-label="Found in robot code">
            <div className="binding-library__section-head">
              <h2>Found in robot code</h2>
              <a className="binding-discovery__link" href="#settings" title="Settings › Robot code › Commands and sensors"
                onClick={(event) => { event.preventDefault(); useAppUiStore.getState().openSettings("robot-code"); }}>Auto-add settings</a>
              {addable.length > 0 && <Button size="sm" aria-label={`Add all found ${KIND_TEXT[kind].plural}`}
                onClick={() => useBindingsStore.getState().setBindings((current) => mergeDiscovered(current, addable, language).bindings)}>Add all</Button>}
            </div>
            {found.map((entry) => <FoundBindingRow key={`${entry.kind}:${discoveredReference(entry)}:${entry.unusable ?? ""}`} entry={entry} onAdd={() => add(entry)} />)}
          </section>}
          {unlinked.length > 0 && <section className="binding-library__unlinked" aria-label="Not linked">
            <div className="binding-library__section-head"><h2>Not linked</h2></div>
            {unlinked.map(({ alias, paths }) => <div key={alias} className="binding-unlinked" role="group" aria-label={`Not linked ${alias}`}>
              <span className="binding-found__signature">{alias}</span>
              <span className="binding-found__source">Used in {plural(paths.length, "path")} · {paths.join(", ")}</span>
              <Button size="sm" aria-label={`Link ${alias}`} title={`Add a command named ${alias}`}
                onClick={() => { setQuery(""); startBindingAdd("command", undefined, alias); }}>Link</Button>
            </div>)}
          </section>}
        </div>
      </div>
      <RightPanel label="Details">
        {persistenceError && <div role="alert" className="binding-library__issues binding-library__alert">Bindings could not be saved: {persistenceError}</div>}
        {children}
      </RightPanel>
    </div>
  </main></BindingDiscoveryContext.Provider>;
}

/** Commands, Sensors and Extensions, each a route of its own so a selection survives switching. */
function LibraryTabs({ kind, counts }: { kind: BindingKind; counts: Record<BindingKind, number> }) {
  const kinds: BindingKind[] = ["command", "sensor", "extension"];
  const move = (event: React.KeyboardEvent<HTMLDivElement>) => {
    const at = kinds.indexOf(kind);
    const next = event.key === "ArrowRight" ? at + 1 : event.key === "ArrowLeft" ? at - 1 : event.key === "Home" ? 0 : event.key === "End" ? kinds.length - 1 : null;
    if (next === null) return;
    event.preventDefault();
    const target = kinds[(next + kinds.length) % kinds.length];
    navigate({ view: VIEWS[target] });
    requestAnimationFrame(() => document.querySelector<HTMLElement>(`.binding-library__tabs [data-value="${VIEWS[target]}"]`)?.focus());
  };
  return <div className="binding-library__tabs" role="tablist" aria-label="Library" onKeyDown={move}>
    {kinds.map((entry) => <button key={entry} type="button" role="tab" data-value={VIEWS[entry]} aria-selected={entry === kind}
      tabIndex={entry === kind ? 0 : -1} className="binding-library__tab"
      onClick={() => { if (entry !== kind) navigate({ view: VIEWS[entry] }); }}>
      {KIND_TEXT[entry].label}<span className="binding-library__tab-count">{counts[entry]}</span>
    </button>)}
  </div>;
}
