import { useEffect, useId, useMemo, useState, type KeyboardEvent, type ReactNode } from "react";
import { changeWpilibYear } from "./writtenFiles";
import type { Lang } from "../../planner/types";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { Switch } from "../../components/form/Switch";
import { Select } from "../../components/form/Select";
import { Modal } from "../../components/layout/Modal";
import { useCopyText } from "../../components/code/useCopyText";
import type { IconName } from "../../icons";
import { navigate } from "../../app/router";
import { openLink } from "../../platform/externalLink";
import { useSettingsStore } from "../settings/settingsStore";
import { disconnectRobotConstants } from "../robot/constantStore";
import { ChangeConstantsFiles } from "../robot/ConstantsFilesDialog";
import { isConstantsFile } from "./constantsFiles";
import { ANNOTATION_SETUP_URL } from "../bindings/codeImport";
import { selectActivePack, selectActivePackDoc, usePackStore } from "../packs/packStore";
import { packName } from "../packs/packDoc";
import { bundledPackLabel, sameDeployText, useRobotPackOverride } from "../packs/deployPack";
import { readBackOf, useCodeSyncStore } from "../sync/syncStore";
import { setLiveUpdate } from "../sync/liveUpdate";
import { useDraftInvalid } from "../sync/draftHold";
import type { CodeBackup, CodeBackupEntry } from "../sync/sourceFiles";
import { destinationIssue } from "./destinations";
import { removeHome } from "./homes";
import { readCodeFile } from "../sync/sourceFiles";
import { restorable, restoreRemoved, useReadBackStore } from "./readBack";
import { undoableImport, useImportStore } from "./importEvents";
import { undoImport } from "./codeImports";
import { activityProject, projectEntries, useCodeActivity, type ActivityEntry } from "./codeActivity";
import { listBackups, readBackup, restoreBackup } from "./codeProject";
import { setReadEditsBack } from "./fileControl";
import { blockLabel, blockRanges, restoreArea } from "./codeRows";
import { CodeAreaView } from "./CodeFileView";
import { spotWords } from "./blockPlacement";
import { useCodeScreenStore, type CodeFileId } from "./codeScreenStore";
import type { BindingsState, CardAction, CodeFile, DeployState, Tone } from "./codeFiles";
import { useRobotFolderPicker } from "./useRobotFolderPicker";
import { undoLibraryAdd } from "../bindings/foundInCode";
import { processorDescriptor, processorState } from "./buildGradle";
import { connectionCheck } from "./ConnectDrivetrain";
import { allianceCheck, configureSnippet } from "./configureCall";
import { useRobotStore } from "../robot/robotStore";
import { libraryCheck } from "./vendordep";
import { packOriginProblem, type ProjectFacts } from "./projectFacts";

const LANGS = [{ value: "java", label: "Java" }, { value: "python", label: "Python" }, { value: "cpp", label: "C++" }];

/** a row of the panel: a label with an optional hint under it, and its control on the right. */
function DetailRow({ label, hint, hintTone, children, labelId }: { label: string; hint?: ReactNode; hintTone?: Tone; children?: ReactNode; labelId?: string }) {
  return <div className="rcode-row">
    <span className="rcode-row__label"><span id={labelId}>{label}</span>
      {hint && <span className="rcode-row__hint" data-tone={hintTone}>{hint}</span>}</span>
    {children}
  </div>;
}

/** when a backup was saved: "today 9:41 PM", or the date. */
function savedWhen(at: number): string {
  const date = new Date(at);
  const today = new Date();
  const time = date.toLocaleTimeString(undefined, { hour: "numeric", minute: "2-digit" });
  return date.toDateString() === today.toDateString() ? `today ${time}` : `${date.toLocaleDateString(undefined, { month: "short", day: "numeric" })} ${time}`;
}

/** "12 KB" or "840 B". */
const sizeText = (bytes: number) => bytes < 1024 ? `${bytes} B` : `${Math.round(bytes / 1024)} KB`;

/** The kept backups of a file, newest first, each with when it was saved and its diff against the file now; Restore writes the chosen one back. */
function RestoreDialog({ file, backups, onClose }: { file: CodeFile; backups: readonly CodeBackupEntry[]; onClose: () => void }) {
  const [chosen, setChosen] = useState(backups[0]?.id);
  const [backup, setBackup] = useState<CodeBackup | null>(null);
  const [current, setCurrent] = useState<string | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [unfolded, setUnfolded] = useState(false);
  const listId = useId();
  useEffect(() => {
    if (!file.location) return;
    void readCodeFile(file.location.root, file.location.path).then(setCurrent, (cause: unknown) => setError(String(cause)));
  }, [file.location]);
  useEffect(() => {
    if (!file.location || !chosen) return;
    let live = true;
    setBackup(null);
    void readBackup(file.location, chosen).then((value) => { if (live) setBackup(value); },
      (cause: unknown) => { if (live) setError(cause instanceof Error ? cause.message : String(cause)); });
    return () => { live = false; };
  }, [file.location, chosen]);
  const restore = async () => {
    if (!file.location || !backup) return;
    setBusy(true); setError(null);
    try { await restoreBackup({ ...file.location, id: backup.id }, file.name, current === null ? undefined : { current, backup: backup.contents }); onClose(); }
    catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setBusy(false); }
  };
  return <Modal title={`Restore ${file.name}`} width={720} onClose={busy ? undefined : onClose}
    footer={<><Button disabled={busy} onClick={onClose}>Cancel</Button>
      <Button variant="primary" disabled={busy || current === null || !backup} onClick={() => void restore()}>Restore</Button></>}>
    <p className="rcode-muted" id={listId}>The chosen backup replaces the file. The file as it is now becomes a backup of its own.</p>
    <div className="rcode-backups" role="radiogroup" aria-labelledby={listId}>
      {backups.map((entry, index) => <button key={entry.id} type="button" role="radio" aria-checked={entry.id === chosen} className="rcode-backup"
        onClick={() => { setChosen(entry.id); setUnfolded(false); }}>
        <span>{savedWhen(entry.savedAt)}</span>
        <span className="rcode-muted">{index === 0 ? "Latest · " : ""}{sizeText(entry.size)}</span>
      </button>)}
    </div>
    <div className="rcode-restore">
      {current !== null && backup && <CodeAreaView area={restoreArea(current, backup.contents, !unfolded, () => setUnfolded(true))} language={file.language}
        label={`Changes restoring ${file.name}`} />}
    </div>
    {error && <p className="rcode-error" role="alert">{error}</p>}
  </Modal>;
}

function BackupRow({ file }: { file: CodeFile }) {
  const [backups, setBackups] = useState<readonly CodeBackupEntry[] | undefined>(undefined);
  const [open, setOpen] = useState(false);
  const entries = useCodeActivity((state) => state.entries);
  const location = file.location;
  useEffect(() => {
    if (!location || file.before === null) { setBackups([]); return; }
    let current = true;
    void listBackups(location).then((value) => { if (current) setBackups(value); }, () => { if (current) setBackups([]); });
    return () => { current = false; };
  }, [location?.root, location?.path, file.before, entries.length]);
  const latest = backups?.[0];
  return <DetailRow label="Backups" hint={backups === undefined ? "Checking…" : latest ? `${backups.length} kept · last ${savedWhen(latest.savedAt)}` : "None yet"}>
    <Button size="sm" disabled={!latest} onClick={() => setOpen(true)}>Restore…</Button>
    {open && backups && latest && <RestoreDialog file={file} backups={backups} onClose={() => setOpen(false)} />}
  </DetailRow>;
}

/** the file's own Live update switch, off while the switch for every file is off. */
function LiveRow({ file }: { file: CodeFile }) {
  const master = useCodeSyncStore((state) => state.master);
  const entry = useCodeSyncStore((state) => file.sync ? state.live[file.sync] : undefined);
  const root = useSettingsStore((state) => state.codebaseDir);
  const held = useDraftInvalid();
  const id = useId();
  if (!file.sync) return null;
  const sync = file.sync;
  const hint = !master ? "Off for every file" : entry?.paused ? "Paused" : undefined;
  return <DetailRow label="Live update" hint={hint} labelId={id}>
    <span data-tutorial={`sync-live-${sync}`}>
      <Switch checked={master && !!entry?.enabled} labelledBy={id} disabled={held || !root && !entry?.enabled}
        onChange={(next) => void setLiveUpdate(sync, next)} />
    </span>
  </DetailRow>;
}

/** Read edits back, for the setup file. */
function ReadBackRow({ file }: { file: CodeFile }) {
  const on = useCodeSyncStore((state) => file.sync ? state.live[file.sync]?.readBack !== false : true);
  const id = useId();
  if (!file.sync) return null;
  const sync = file.sync;
  return <DetailRow label="Read edits back" labelId={id}
    hint={on ? "Edits to the config update Robot" : "The next write replaces edits and keeps a backup"}>
    <Switch checked={on} labelledBy={id} onChange={(next) => setReadEditsBack(sync, next)} />
  </DetailRow>;
}

/** Stop writing: the piece gives up its file and is shown to copy again. */
function StopRow({ file }: { file: CodeFile }) {
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  if (!file.piece || file.copyOnly) return null;
  const piece = file.piece;
  const stop = () => {
    setBusy(true); setError(null);
    void removeHome(piece).catch((cause: unknown) => setError(cause instanceof Error ? cause.message : String(cause))).finally(() => setBusy(false));
  };
  return <>
    <DetailRow label="Stop writing this file" hint="Leaves the code that is there">
      <Button size="sm" variant="danger" disabled={busy} onClick={stop}>Stop</Button>
    </DetailRow>
    {error && <p className="rcode-error" role="alert">{error}</p>}
  </>;
}

/** the spot a block goes, as the Where it goes hint names it. */
function spotHint(file: CodeFile, lang: Lang): string {
  // New code tracking on: the spot the block is in, or that the next write moves it.
  const tracked = file.moves ? "moves on the next write" : spotWords(file.spot?.next, lang)?.replace(/^(?:at the |as )/, "");
  if (tracked) return tracked[0].toUpperCase() + tracked.slice(1);
  const main = blockRanges(file.after ?? "", file.slices ?? []).find((range) => !range.slice.id.endsWith("imports"));
  const where = blockLabel(main?.slice.id ?? "autos", lang, file.generated?.destination.spot).where;
  return where[0].toUpperCase() + where.slice(1);
}

/** the Commands & sensors scan settings: auto-add, and the offer to mark. */
function ScanRows({ lang, bindings, onSelect }: { lang: Lang; bindings: BindingsState | null; onSelect: (id: CodeFileId) => void }) {
  const processor = bindings?.processor ?? null;
  return <>
    <DetailRow label="Looks for"><span className="rcode-muted rcode-mono">{lang === "java" ? "@TempoCommand, @TempoSensor"
      : lang === "python" ? "tempo_command, tempo_sensor" : "TEMPO_COMMAND, TEMPO_SENSOR"}</span></DetailRow>
    <DetailRow label="Also spots"><span className="rcode-muted">commands used in Tempo's code</span></DetailRow>
    {lang === "java" && <DetailRow label="Annotation processor" hint={processor === "missing" ? "Not in build.gradle yet" : undefined}>
      {processor === "tempo" || processor === "present" ? <span className="rcode-muted">{"✓"} in build.gradle</span>
        : processor === "missing" ? <Button size="sm" onClick={() => onSelect("gradle")}>Set up</Button>
          : bindings?.setup ? <Button size="sm" onClick={() => openLink(ANNOTATION_SETUP_URL)}>Setup guide</Button>
            : <span className="rcode-muted">{"✓"} list found</span>}
    </DetailRow>}
  </>;
}

const BOTH_CHANGE = { ask: "ask me", code: "my code wins" } as const;

/**
 * If both change: the file's own choice when the file and Tempo both changed a
 * definition, or the project's. Only files Tempo reads edits back from have it.
 */
function BothChangeRow({ file }: { file: CodeFile }) {
  const id = useId();
  const project = useSettingsStore((state) => state.bothChange);
  const own = useCodeSyncStore((state) => file.sync ? state.live[file.sync]?.wins : undefined);
  if (!file.sync || !readBackOf(file.sync)) return null;
  const sync = file.sync;
  const wins = own ?? project;
  const choose = (value: string) => {
    const { wins: _wins, ...entry } = useCodeSyncStore.getState().live[sync] ?? { enabled: false, scope: "" };
    useCodeSyncStore.getState().put(sync, value === "ask" || value === "code" ? { ...entry, wins: value } : entry);
  };
  return <DetailRow label="If both change" labelId={id}
    hint={wins === "code" ? "The file's version is imported, with Undo" : "Tempo stops and asks you to pick a version"}>
    <Select aria-labelledby={id} value={own ?? "project"} onChange={choose}
      options={[{ value: "project", label: `Project setting: ${BOTH_CHANGE[project]}` }, { value: "ask", label: "Ask me" }, { value: "code", label: "My code wins" }]} />
  </DetailRow>;
}

/** the file a piece is written to and how: every line of it, or one block in it. */
function HomeRow({ file }: { file: CodeFile }) {
  return <DetailRow label="Written to" hint={file.whole ? "Tempo writes the whole file" : "One block in your file"}>
    <span className="rcode-muted rcode-mono">{file.dir}{file.name}</span>
  </DetailRow>;
}

function FileDetails({ file, lang, bindings, facts, onSelect, browser }: {
  file: CodeFile; lang: Lang; bindings: BindingsState | null;
  facts: ProjectFacts | null; onSelect: (id: CodeFileId) => void;
  /** the browser build keeps the settings that shape the code and drops the ones about writing it. */
  browser: boolean;
}) {
  const year = useSettingsStore((state) => state.wpilibYear);
  const setView = useCodeScreenStore((state) => state.setView);
  const pack = usePackStore(selectActivePackDoc);
  const place = <DetailRow label="Where it goes" hint={spotHint(file, lang)}>
    {!browser && <Button size="sm" onClick={() => setView("place")}>Place…</Button>}
  </DetailRow>;
  const policy = browser ? null : <BothChangeRow file={file} />;
  let rows: ReactNode;
  if (file.piece) {
    rows = <>
      <HomeRow file={file} />
      {file.id === "autos" && !file.whole && place}
      {policy}
    </>;
  } else if (file.id === "deploy") {
    rows = <>
      <DetailRow label="Destination"><span className="rcode-muted rcode-mono">{file.dir}{file.name}</span></DetailRow>
      <DetailRow label="Pack"><span className="rcode-muted">{pack ? `${packName(pack.toml)} · Active field` : "None"}</span></DetailRow>
    </>;
  } else if (isConstantsFile(file.id)) {
    rows = <>
      <DetailRow label="File"><span className="rcode-muted rcode-mono">{file.dir}{file.name}</span></DetailRow>
      <DetailRow label="Bound"><span className="rcode-muted">{file.what?.replace(/^Feeds Robot · /, "")}</span></DetailRow>
      <DetailRow label="Bindings"><Button size="sm" onClick={() => navigate({ view: "robot" })}>Open Robot</Button></DetailRow>
      <DetailRow label="Source files"><ChangeConstantsFiles /></DetailRow>
      <DetailRow label="Disconnect" hint="Bound settings keep their last values">
        <Button size="sm" variant="danger" onClick={() => disconnectRobotConstants()}>Disconnect</Button>
      </DetailRow>
    </>;
  } else if (file.id === "gradle") {
    const state = facts?.gradle ? processorState(facts.gradle.text, facts.gradle.path) : "missing";
    const descriptor = facts && processorDescriptor(facts, year);
    rows = <>
      <DetailRow label="Lines"><span className="rcode-muted">{state === "tempo" ? "2 · added" : state === "present" ? "Your own" : "2 · not added"}</span></DetailRow>
      {descriptor && state !== "present" && <DetailRow label="Version">
        <span className="rcode-muted rcode-mono">from vendordeps/{descriptor}</span></DetailRow>}
    </>;
  } else {
    rows = <>
      <ScanRows lang={lang} bindings={bindings} onSelect={onSelect} />
      <DetailRow label="Results"><Button size="sm" onClick={() => navigate({ view: "commands" })}>Open Library</Button></DetailRow>
    </>;
  }
  // code that is only shown has nothing to set.
  if (file.copyOnly) return null;
  return <div className="rcode-details" aria-label={`${file.name} settings`} role="group">
    <p className="rcode-heading">{file.name}</p>
    {rows}
    {!browser && <>
      {file.sync === "setup" && <ReadBackRow file={file} />}
      {file.group === "writes" && file.id !== "gradle" && <LiveRow file={file} />}
      {file.group === "writes" && <BackupRow file={file} />}
      {file.sync && <StopRow file={file} />}
    </>}
    {file.id === "deploy" && <p className="rcode-note">The robot reads the field only when it boots.</p>}
    {file.id === "gradle" && <p className="rcode-note">Tempo adds these 2 lines once and changes nothing else in {file.name}.</p>}
  </div>;
}

const CHIP_TONE: Record<Tone, Tone> = { danger: "danger", info: "info", accent: "accent", success: "success", muted: "muted" };
/** what a file row's dot says about the file, by its tone. */
export const DOT_TITLE: Record<Tone, string> = { danger: "Needs attention", info: "Imported from the robot code", accent: "Has changes to write",
  success: "Up to date", muted: "Not written to the robot project" };

export function FilesTab({ files, selected, onSelect, lang, bindings, facts, browser = false }: {
  files: readonly CodeFile[]; selected: CodeFile | undefined; onSelect: (id: CodeFileId) => void;
  lang: Lang; bindings: BindingsState | null; facts: ProjectFacts | null; browser?: boolean;
  onAction?: (file: CodeFile, action: CardAction) => void;
}) {
  const groups = [{ id: "writes", title: browser ? "Generated code" : "Tempo's code" }, { id: "reads", title: "Tempo reads" }] as const;
  // the arrow keys move through both lists as one.
  const onKey = (event: KeyboardEvent<HTMLDivElement>) => {
    const at = files.findIndex((file) => file.id === selected?.id);
    const next = event.key === "ArrowDown" ? at + 1 : event.key === "ArrowUp" ? at - 1 : event.key === "Home" ? 0 : event.key === "End" ? files.length - 1 : null;
    if (next === null || !files.length) return;
    event.preventDefault();
    const target = files[Math.max(0, Math.min(files.length - 1, next))];
    onSelect(target.id);
    document.querySelector<HTMLElement>(`[data-code-section="${target.id === "poses" ? "waypoints" : target.id}"]`)?.focus();
  };
  return <>
    <div className="rcode-files" onKeyDown={onKey}>
      {groups.map((group) => {
        const entries = files.filter((file) => file.group === group.id);
        if (!entries.length) return null;
        return <div key={group.id}>
          <p className="rcode-heading" id={`rcode-group-${group.id}`}>{group.title}</p>
          <div role="listbox" aria-labelledby={`rcode-group-${group.id}`}>
            {entries.map((file) => <div key={file.id} role="option" tabIndex={file.id === selected?.id ? 0 : -1} aria-selected={file.id === selected?.id}
              className="rcode-frow" data-code-section={file.id === "poses" ? "waypoints" : file.id}
              onClick={() => onSelect(file.id)} onKeyDown={(event) => { if (event.key === "Enter" || event.key === " ") { event.preventDefault(); onSelect(file.id); } }}>
              <span className="rcode-dot" data-tone={CHIP_TONE[file.chip.tone]} title={DOT_TITLE[file.chip.tone]} aria-hidden="true" />
              <span className="rcode-frow__main">
                <span className={file.copyOnly ? "rcode-frow__name" : "rcode-mono rcode-frow__name"}>{file.name}</span>
                {file.what && <span className="rcode-muted rcode-frow__what">{file.what}</span>}
              </span>
              {file.chip.text && <span className="rcode-chip" data-tone={CHIP_TONE[file.chip.tone]}>{file.chip.text}</span>}
            </div>)}
          </div>
        </div>;
      })}
    </div>
    {selected && <FileDetails file={selected} lang={lang} bindings={bindings} facts={facts} onSelect={onSelect} browser={browser} />}
  </>;
}

function ago(at: number): string {
  return new Date(at).toLocaleTimeString(undefined, { hour: "numeric", minute: "2-digit" });
}

export function ActivityTab({ onResolve }: { onResolve: (id: CodeFileId) => void }) {
  const all = useCodeActivity((state) => state.entries);
  const root = useSettingsStore((state) => state.codebaseDir);
  // the log keeps every robot project's entries; the open project's show.
  const entries = useMemo(() => projectEntries(all, activityProject()), [all, root]); // eslint-disable-line react-hooks/exhaustive-deps
  const [undone, setUndone] = useState<ReadonlySet<number>>(new Set());
  // read-back keeps only its latest removal, so only the newest entry can restore it.
  const removable = !!restorable(useReadBackStore((state) => state.removed));
  // an undone import loses its Undo.
  useImportStore((state) => state.events);
  const [error, setError] = useState<string | null>(null);
  const undo = (entry: ActivityEntry) => {
    if (entry.importId === undefined) return;
    setError(null);
    void undoImport(entry.importId).catch((cause: unknown) => setError(cause instanceof Error ? cause.message : String(cause)));
  };
  const restore = (entry: ActivityEntry) => {
    if (!entry.backup) return;
    setError(null);
    void restoreBackup(entry.backup, entry.backup.path.split("/").at(-1)!).catch((cause: unknown) =>
      setError(cause instanceof Error ? cause.message : String(cause)));
  };
  return <div className="rcode-activity">
    {!entries.length && <p className="rcode-muted rcode-activity__empty">No activity yet</p>}
    {entries.map((entry) => <div key={entry.id} className="rcode-activity__entry" data-tone={entry.tone}>
      <Icon name={entry.icon} className="rcode-activity__icon" />
      <div className="rcode-activity__body">
        <span className="rcode-activity__head"><b>{entry.title}</b><span className="rcode-muted rcode-mono">{ago(entry.at)}</span></span>
        {entry.detail && <span className="rcode-muted rcode-activity__detail">{entry.detail}</span>}
        {entry.actions.length > 0 && <span className="rcode-activity__actions">
          {entry.actions.includes("resolve") && entry.file && <Button size="sm" onClick={() => onResolve(entry.file!)}>Resolve</Button>}
          {entry.actions.includes("restore-removed") && removable && entries.find((item) => item.actions.includes("restore-removed")) === entry
            && <Button size="sm" onClick={() => restoreRemoved()}>Restore</Button>}
          {entry.actions.includes("undo-import") && undoableImport(entry.importId) && <Button size="sm"
            title={undoableImport(entry.importId)!.resolved ? "Puts the Tempo edit back and shows the conflict" : "Puts back what Tempo had; the next write rewrites the file"}
            onClick={() => undo(entry)}>{undoableImport(entry.importId)!.resolved ? "Undo" : "Undo import"}</Button>}
          {entry.actions.includes("restore-backup") && entry.backup
            && <Button size="sm" title="Writes the backup this entry kept back over the file; the file as it is now is backed up first"
              onClick={() => restore(entry)}>Restore backup</Button>}
          {entry.actions.includes("undo-library") && entry.library && !undone.has(entry.id) && <Button size="sm"
            title="Takes these back out of Library" onClick={() => { undoLibraryAdd(entry.library!); setUndone(new Set([...undone, entry.id])); }}>Undo</Button>}
        </span>}
      </div>
    </div>)}
    {error && <p className="rcode-error" role="alert">{error}</p>}
    <p className="rcode-note">Every write that replaces code keeps a backup you can restore from here. Each file keeps its three newest.</p>
  </div>;
}

interface Check {
  icon: IconName; tone: Tone; text: string; value: string; action?: { label: string; run: () => void }; note?: string;
  open?: { label: string; id: CodeFileId };
}

/** Copies the configure call; the Checks tab offers it while the project has no call. */
function useCopyCall(lang: Lang) {
  const year = useSettingsStore((state) => state.wpilibYear);
  const destinations = useSettingsStore((state) => state.robotCode[lang]);
  const check = allianceCheck(useRobotStore((state) => state.config), lang);
  const checkKey = JSON.stringify(check ?? null);
  // eslint-disable-next-line react-hooks/exhaustive-deps
  return useCopyText(useMemo(() => configureSnippet(lang, year, destinations, undefined, check).text, [lang, year, destinations, checkKey]));
}

/** the robot project's checks; its settings are in Settings > Robot code. */
export function ChecksTab({ files, deploy, bindings, facts, onRefresh, onSelect, onLibrary, onMigrate }: {
  files: readonly CodeFile[]; deploy: DeployState | null; bindings: BindingsState | null; facts: ProjectFacts | null;
  onRefresh: () => void; onSelect: (id: CodeFileId) => void;
  /** opens the migration of an old setup block. */
  onMigrate?: () => void;
  /** adds the Tempo library the project lacks. */
  onLibrary?: () => void;
}) {
  const settings = useSettingsStore();
  const lang = settings.defaultLang;
  const destinations = settings.robotCode[lang];
  const folder = useRobotFolderPicker();
  const root = settings.codebaseDir;
  const ok = (text: string, value: string): Check => ({ icon: "check", tone: "success", text, value });
  const warn = (text: string, value: string, action?: Check["action"]): Check => ({ icon: "warning", tone: "accent", text, value, action });
  const bad = (text: string, value: string, action?: Check["action"]): Check => ({ icon: "error", tone: "danger", text, value, action });
  // the files Tempo generates; build.gradle and the field copy are not destinations.
  const written = files.filter((file) => file.group === "writes" && !!file.piece && !file.copyOnly);
  const homed = written.length;
  const blocks = written.filter((file) => !file.whole);
  const found = blocks.filter((file) => (file.slices ?? []).some((slice) => !slice.id.endsWith("imports")));
  const needs = files.filter((file) => file.needs).length;
  const issue = destinationIssue(destinations, lang);
  const library = facts ? libraryCheck(facts, settings.wpilibYear) : null;
  const processor = lang === "java" && facts?.gradle ? processorState(facts.gradle.text, facts.gradle.path) : null;
  const copyCall = useCopyCall(lang);
  const connected = root && facts?.configure ? connectionCheck(facts.configure, lang) : null;
  // the autos class of a whole autos file, which robot code creates.
  const create = files.find((file) => file.id === "create" && !!file.chip.text);
  const copyCreate = useCopyText(create?.after ?? "");
  const oldSetup = files.find((file) => file.id === "setup")?.oldSetup;
  const override = useRobotPackOverride();
  const origin = packOriginProblem(facts, usePackStore(selectActivePack));
  const checks: Check[] = [
    root ? ok("Robot project found", `${lang === "python" ? "RobotPy" : "Gradle"} · ${LANGS.find((entry) => entry.value === lang)!.label}`
      + (facts?.year ? ` · WPILib ${facts.year}` : ""))
      : bad("Robot project found", "none chosen", { label: "Choose", run: () => void folder.browse() }),
    ...facts?.year && facts.year !== settings.wpilibYear ? [warn("WPILib year", `the project builds for ${facts.year}`,
      { label: `Use ${facts.year}`, run: () => changeWpilibYear(facts.year!) })] : [],
    ...library ? [library.state === "installed" ? ok("Tempo library installed", library.value)
      : library.state === "unsupported" ? warn("Tempo library installed", library.reason)
      : warn("Tempo library installed", library.state === "mismatch" ? `${library.value}, needs ${library.file}` : `${library.file === "pyproject.toml" ? "robotpy-tempo" : library.file} missing`,
        onLibrary && library.state === "missing" && library.bundled && !library.reason ? { label: "Add", run: onLibrary } : undefined)] : [],
    ...connected ? [connected.state === "connected" ? ok("Drivetrain connected", connected.value)
      : connected.state === "other" ? { ...warn("Drivetrain connected", connected.value), note: connected.fix }
        : { ...warn("Drivetrain connected", connected.value, { label: copyCall.copied ? "Copied" : "Copy the call", run: () => void copyCall.copy() }),
          open: { label: "Open call", id: "call" as const } }] : [],
    ...create ? [create.needs ? { ...warn("Autos created", create.what ?? "", { label: copyCreate.copied ? "Copied" : "Copy the line", run: () => void copyCreate.copy() }),
      open: { label: "Open line", id: "create" as const } }
      : ok("Autos created", create.what ?? "")] : [],
    ...oldSetup ? [warn("Old setup block", `in ${oldSetup.name}`, onMigrate && { label: "Split the block…", run: onMigrate })] : [],
    issue ? bad("Files for Tempo's code", issue) : ok("Files for Tempo's code", `${homed} of 3`),
    ...root && blocks.length ? [found.length === blocks.length ? ok("Tempo's blocks found", `${found.length} of ${blocks.length}`)
      : warn("Tempo's blocks found", `${found.length} of ${blocks.length}`)] : [],
    ...lang === "java" && library?.state === "unsupported" ? [warn("Annotation processor", library.reason)]
      : processor ? [processor === "missing" ? warn("Annotation processor", "not set up", { label: "Set up", run: () => onSelect("gradle") })
      : ok("Annotation processor", "in build.gradle")]
      : lang === "java" && bindings && bindings.state !== "unconfigured" ? [bindings.setup
        ? warn("Annotation processor", "not set up", { label: "Set up", run: () => openLink(ANNOTATION_SETUP_URL) })
        : ok("Annotation processor", "list found")] : [],
    ...deploy ? [override ? warn("Robot's field copy", `unused, the config loads ${bundledPackLabel(override)}`, { label: "Show", run: () => navigate({ view: "robot" }) })
      : deploy.copy === undefined ? ok("Robot's field copy", "reading") : deploy.copy !== null && sameDeployText(deploy.copy, deploy.contents) ? ok("Robot's field copy", "matches")
      : warn("Robot's field copy", deploy.copy === null ? "missing" : "differs", { label: "Show", run: () => onSelect("deploy") })] : [],
    ...origin ? [{ ...bad("Field origin", "doesn't match the project", { label: "Choose a field", run: () => navigate({ view: "packs" }) }), note: origin }] : [],
    needs ? bad("Files that need you", String(needs)) : ok("Files that need you", "0"),
  ];
  return <div className="rcode-project">
    {folder.choices && <div className="rcode-choices" role="group" aria-label="Robot projects found">
      <span>Several robot projects found:</span>
      {folder.choices.projects.map((project) => <Button key={project.path} size="sm" onClick={() => folder.choose(folder.choices!.from, project)}>{project.path}</Button>)}
    </div>}
    {folder.error && <p className="rcode-error" role="alert">{folder.error}</p>}
    {checks.map((check) => <div key={check.text} className="rcode-check" data-tone={check.tone}>
      <Icon name={check.icon} className="rcode-check__icon" />
      <span className="rcode-check__text">{check.text}{check.note && <span className="rcode-row__hint">{check.note}</span>}</span>
      <span className="rcode-muted">{check.value}</span>
      {(check.open || check.action) && <span className="rcode-code-actions">
        {check.open && <Button size="sm" onClick={() => { if (check.open) onSelect(check.open.id); }}>{check.open.label}</Button>}
        {check.action && <Button size="sm" onClick={check.action.run}>{check.action.label}</Button>}
      </span>}
    </div>)}
    {copyCall.error && <p className="rcode-error" role="alert">{copyCall.error}</p>}
    {copyCreate.error && <p className="rcode-error" role="alert">{copyCreate.error}</p>}
    <div className="rcode-project__buttons">
      <Button size="sm" onClick={onRefresh}>Run checks again</Button>
      <Button size="sm" onClick={() => useCodeScreenStore.getState().toggleSetup()}>Run setup again</Button>
    </div>
  </div>;
}
