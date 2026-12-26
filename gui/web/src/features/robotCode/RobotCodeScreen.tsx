import { useContext, useEffect, useId, useMemo, useRef, useState, type KeyboardEvent } from "react";
import { useMeasurements } from "../../units/useMeasurements";
import { navigate } from "../../app/router";
import { useMedia } from "../../app/editorPanels";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { desktopHost, isTauri } from "../../platform/tauriBridge";
import { openLink } from "../../platform/externalLink";
import { useProjectStore } from "../../workspace/projectStore";
import { useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useSettingsStore } from "../settings/settingsStore";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { usePoseStore } from "../poses/poseStore";
import { pathLimitsForCode } from "../robot/defaultLimits";
import { ANNOTATION_SETUP_URL, robotProjectRoot } from "../bindings/codeImport";
import { discoveredReference, useProjectDiscovery } from "../bindings/BindingDiscovery";
import { liveOn, readBackOf, useCodeSyncStore } from "../sync/syncStore";
import { setLiveUpdate, updateFile } from "../sync/liveUpdate";
import { addFoundToLibrary, dismissMark, foundEntries, foundIssue, markCommand, useAutoAddFound, useMarkOffers, useScanSettings } from "../bindings/foundInCode";
import { useWorkspaceActivity } from "../../workspace/activity";
import { usePracticeStage } from "../../app/shellMain";
import { spottedBindings } from "../bindings/spottedCommands";
import { DRAFT_HOLD } from "../../code/useCodeBuffer";
import { useDraftInvalid } from "../sync/draftHold";
import { workspaceRobotFiles } from "./workspaceFiles";
import { checkReadBack, forgetWritten, forgettable, restorable, restoreRemoved, takeFileVersion, useReadBackStore } from "./readBack";
import { codeFiles, changesText, type BindingsState, type CardAction, type CodeFile, type ImportView } from "./codeFiles";
import { changeText, undoableImport, useImportStore } from "./importEvents";
import { undoImport } from "./codeImports";
import { copyField, useCodeProject, writeCodeFileNow, writeCodeFiles, writeReportText } from "./codeProject";
import { removeHome } from "./homes";
import { useHomeActions } from "./CodeHomes";
import { allianceCheck, configureSnippet } from "./configureCall";
import { autosCreation } from "./autosCreation";
import { downloadTextFile } from "../../platform/saveFile";
import { packName } from "../packs/packDoc";
import { packFilename } from "../packs/PackCreator";
import { normalizeTomlComments } from "../packs/toml/tomlSyntax";
import { fileOfRoute, routeOfFile, useCodeScreenStore, type CodeFileId, type CodePanelTab } from "./codeScreenStore";
import { CodeFileView } from "./CodeFileView";
import { changedDraft, draftKey, generatedDraftText, useCodeDrafts } from "./codeDrafts";
import { ActivityTab, ChecksTab, FilesTab } from "./CodePanel";
import { SetupGuide } from "./SetupGuide";
import { useAppUiStore } from "../../app/appUiStore";
import { refreshProjectFacts, useProjectFacts } from "./projectFacts";
import { MigrateSetupDialog } from "./ConnectDrivetrain";
import { migrateOldSetup } from "./setupMigration";
import { trackedOldSetup, useSetupMigration } from "./oldSetup";
import { useWorkspaceTracking } from "./writtenFiles";
import { addProcessor, dismissProcessorOffer, gradleFile, processorDescriptor, processorState, undoProcessor, useGradleOffer } from "./buildGradle";
import { offerSetupGuideOnce } from "./setupGuideOffer";
import { addTempoLibrary } from "./vendordep";
import { PlannerContext } from "../../planner/plannerContext";
import "./codeActivity";
import "./robotCode.css";

/** the pieces lesson links open by route id. */
export const ROBOT_CODE_SECTIONS = [{ id: "setup" }, { id: "autos" }, { id: "waypoints" }] as const;

const LANG_NAME = { java: "Java", python: "Python", cpp: "C++" } as const;
const TABS: { value: CodePanelTab; label: string }[] = [{ value: "files", label: "Code" }, { value: "activity", label: "Activity" }, { value: "checks", label: "Checks" }];

/**
 * The Code screen: the pieces of generated code and every other file Tempo
 * writes or reads in the robot project. A piece with a file is shown as what
 * the next write changes, with the file's state; a piece without one is
 * shown to copy, with the two ways to give it a file. The session's activity
 * and the project's checks are in the panel on the right, and the robot
 * project's settings in Settings > Robot code. The browser build has no
 * robot project, so every piece there is shown to copy.
 */
export function RobotCodeScreen({ section }: { section?: string }) {
  const settings = useSettingsStore();
  const measure = useMeasurements();
  const lang = settings.defaultLang;
  const year = settings.wpilibYear;
  const destinations = settings.robotCode[lang];
  const robot = useRobotStore((s) => s.config);
  useProjectStore((s) => s.generation);
  const paths = useProjectStore((s) => s.paths);
  const autos = useProjectStore((s) => s.autos);
  const bindingStore = useBindingsStore((s) => s.bindings);
  const pack = usePackStore(selectActivePack);
  const packId = usePackStore((s) => s.activePackId);
  const poses = usePoseStore((s) => s.poses);
  const desktop = isTauri();
  // the browser build: no robot project to write, check or keep up to date.
  const browser = !desktopHost();
  const master = useCodeSyncStore((s) => s.master);
  const live = useCodeSyncStore((s) => s.live);
  const status = useCodeSyncStore((s) => s.status);
  const pending = useCodeSyncStore((s) => s.pending);
  const readBack = useReadBackStore((s) => s.status);
  const removed = restorable(useReadBackStore((s) => s.removed));
  const importEvents = useImportStore((s) => s.events);
  const limits = useMemo(() => pathLimitsForCode(settings, robot), [settings, robot]);
  const planner = useContext(PlannerContext);
  // the stores the generated files read; any change regenerates them.
  const generated = useMemo(() => workspaceRobotFiles(),
    [robot, lang, year, destinations, paths, autos, bindingStore, pack, poses, limits, settings.angularUnit]);
  const project = useCodeProject(generated.files);
  const discovery = useProjectDiscovery();
  const facts = useProjectFacts();
  const dismissedGradle = useGradleOffer((s) => !!facts && !!s.dismissed[facts.root]);
  const gradle = desktop && facts ? gradleFile(facts, year, dismissedGradle) : null;
  const processorBlocked = lang === "java" && !!facts && !processorDescriptor(facts, year);
  const processor = !processorBlocked && lang === "java" && facts?.gradle ? processorState(facts.gradle.text, facts.gradle.path) : null;
  const offerMark = useScanSettings((s) => s.offerMark);
  const marksDismissed = useMarkOffers((s) => s.dismissed);
  useAutoAddFound(discovery, lang);
  const bindings: BindingsState | null = desktop && settings.codebaseDir ? (() => {
    // the processor writes no list until something is marked, so a missing list still lets marking start.
    const finds = foundEntries(discovery, bindingStore, lang, discovery.state === "ready" || discovery.setup);
    const inLibrary = (kind: "command" | "sensor", reference: string) =>
      (kind === "command" ? bindingStore.commands : bindingStore.sensors).some((item) => item.codeRefs[lang] === reference);
    // marking is offered once the processor is in build.gradle, and only while the setting is on.
    const marking = offerMark && (processor === "tempo" || processor === "present");
    return {
      state: discovery.state, setup: !processorBlocked && discovery.setup, problems: discovery.problems, processor,
      found: [...discovery.found, ...spottedBindings(discovery)].map((entry) => ({ ...entry, inLibrary: inLibrary(entry.kind, discoveredReference(entry)) })),
      markable: marking ? finds.unmarked.filter((entry) => !marksDismissed[entry.name])
        .map((entry) => ({ name: entry.name, call: entry.call, line: entry.line, file: discovery.spottedFile })) : [],
    };
  })() : null;
  const importView = (id: number | undefined): ImportView | null => {
    const event = id === undefined || !importEvents[id] ? null : undoableImport(id);
    return event && { id: event.id, resolved: event.resolved?.by, names: event.names,
      changes: event.changes.map((change) => ({ text: changeText(change, measure.text), card: change.card,
        before: change.before === "" ? "" : measure.text(change.before) })) };
  };
  // a setup block marked with comments in a file Tempo tracks nothing in; a tracked one comes with the setup file's preview.
  const marked = facts?.configure?.marked[0];
  // an old block Tempo tracks without comments is found in its record instead; the config's own row offers the split while the config has no file.
  const tracked = useWorkspaceTracking((s) => s.files);
  const markedSetup = useMemo(() => facts?.configure && marked ? { root: facts.configure.root, path: marked, name: marked.split("/").at(-1)! }
    : desktop && settings.codebaseDir ? trackedOldSetup() : null,
  [facts, marked, desktop, settings.codebaseDir, lang, tracked, project.previews]); // eslint-disable-line react-hooks/exhaustive-deps
  const unreadSetup = useSetupMigration((s) => s.unread);
  // the call names the config's class as its file declares it, which the config's home stores.
  const check = allianceCheck(robot, lang);
  const checkKey = JSON.stringify(check ?? null);
  // eslint-disable-next-line react-hooks/exhaustive-deps
  const call = useMemo(() => configureSnippet(lang, year, destinations, undefined, check).text, [lang, year, destinations, checkKey]);
  const creation = autosCreation(generated.files.find((file) => file.id === "autos"), lang);
  const files = codeFiles({
    desktop, browser, root: settings.codebaseDir, lang, markedSetup, unreadSetup, generated: generated.files, pieces: generated.pieces, call,
    creation, created: facts?.lang === lang ? facts.configure?.creations : undefined,
    pack: project.pack, packId,
    generationError: generated.error ? measure.text(generated.error) : null, previews: project.previews,
    master, live, status, pending, statusText: (entry) => measure.text(entry.message), readBack, removed, forgettable,
    deploy: project.deploy, constants: project.constants, bindings, gradle, paths, autos, imports: (id) => importView(id),
  });
  const named = fileOfRoute(section);
  const [own, setOwn] = useState<CodeFileId | null>(null);
  const [migrating, setMigrating] = useState(false);
  // a row picked here keeps the panel's tab; a route from elsewhere shows Files.
  const picked = useRef<CodeFileId | null>(null);
  useEffect(() => {
    if (!named) return;
    setOwn(named);
    // a link from another screen (Setup code, Open in Code) shows the file it names, with its settings.
    if (named !== picked.current) {
      useCodeScreenStore.getState().setTab("files");
      useCodeScreenStore.getState().closeSetup();
    }
  }, [named]);
  const selected = files.find((file) => file.id === (own ?? named)) ?? files.find((file) => file.needs) ?? files[0];
  const stored = useCodeScreenStore((s) => s.tab);
  // the browser build has no robot project, so no activity or checks.
  const tab = browser ? "files" : stored;
  const compact = useMedia("(max-width: 1000px)");
  const tabId = useId();
  const panelTabs = browser ? TABS.slice(0, 1) : TABS;
  const moveTab = (event: KeyboardEvent<HTMLDivElement>) => {
    const at = panelTabs.findIndex((entry) => entry.value === tab);
    const n = panelTabs.length;
    const next = event.key === "ArrowRight" ? (at + 1) % n : event.key === "ArrowLeft" ? (at + n - 1) % n
      : event.key === "Home" ? 0 : event.key === "End" ? n - 1 : null;
    if (next === null) return;
    event.preventDefault();
    const value = panelTabs[next].value;
    useCodeScreenStore.getState().setTab(value);
    event.currentTarget.querySelector<HTMLButtonElement>(`[data-value="${value}"]`)?.focus();
  };
  const setupOpen = useCodeScreenStore((s) => s.setupOpen);
  const practice = usePracticeStage();
  const realm = useWorkspaceActivity();
  // a desktop app with no robot project opens the setup guide, once.
  useEffect(() => {
    if (desktop && realm === "workspace" && !practice && !settings.codebaseDir) offerSetupGuideOnce();
  }, [desktop, realm, practice, settings.codebaseDir]);
  const [working, setBusy] = useState(false);
  // a Code view holding a draft that has not parsed would be written over; writes wait for it.
  const held = useDraftInvalid();
  const busy = working || held;
  const [message, setMessage] = useState<{ text: string; error: boolean } | null>(null);
  const select = (id: CodeFileId) => {
    setOwn(id);
    picked.current = id;
    useCodeScreenStore.getState().closeSetup();
    useCodeScreenStore.getState().setTab("files");
    if (useCodeScreenStore.getState().view === "place" && !files.find((file) => file.id === id && file.group === "writes" && !file.copyOnly)) {
      useCodeScreenStore.getState().setView("changes");
    }
    navigate({ view: "code", id: routeOfFile(id) });
  };
  const homes = useHomeActions(() => project.refresh());
  const drafts = useCodeDrafts((s) => s.drafts);
  const pendingDraft = (file: CodeFile) => changedDraft(drafts[draftKey(file)], generatedDraftText(file));
  const waiting = files.filter((file) => file.generated && !file.needs && !pendingDraft(file) && file.changes > 0);
  const run = async (work: () => Promise<string | void>) => {
    setBusy(true); setMessage(null);
    try {
      const done = await work();
      if (done) setMessage({ text: done, error: false });
    } catch (cause) { setMessage({ text: cause instanceof Error ? cause.message : String(cause), error: true }); }
    finally { setBusy(false); project.refresh(); }
  };
  // files with changes that need attention are named as skipped, so the report says why they were left.
  const skipped = files.filter((file) => file.generated && (file.needs || pendingDraft(file)) && file.changes > 0);
  const writeAll = () => run(async () => {
    const report = await writeCodeFiles([...waiting, ...skipped].map((file) => file.generated!), skipped.map((file) => file.generated!.id));
    const text = writeReportText(report);
    if (report.failed.length) throw new Error(text);
    useReadBackStore.getState().clear();
    return text;
  });
  const onAction = (file: CodeFile, action: CardAction) => {
    if (pendingDraft(file) && ["write-now", "overwrite", "copy-field", "live-on", "create-file", "add-to-file"].includes(action.id)) {
      setMessage({ text: file.id === "setup" ? "Review and apply the Robot config draft, or discard it before writing."
        : "Copy, download, or discard the draft before writing generated code.", error: true });
      return;
    }
    switch (action.id) {
      case "write-now": return void run(async () => {
        if (file.sync && liveOn({ master, live }, file.sync)) { await updateFile(file.sync, true); return; }
        await writeCodeFileNow(file.generated!);
      });
      case "overwrite": return void run(async () => {
        await writeCodeFileNow(file.generated!, { overwrite: file.location?.path ?? file.generated!.destination.path! });
        // the conflict the write settled goes; the file reads back as Tempo's now.
        const kind = file.sync && readBackOf(file.sync);
        if (kind) await checkReadBack([kind]);
      });
      case "use-file": return void run(async () => {
        const kind = file.sync && readBackOf(file.sync);
        if (kind) await takeFileVersion(kind);
      });
      case "always-code": return void run(async () => {
        settings.update({ bothChange: "code" });
        // this file follows the project from now on.
        const entry = file.sync && useCodeSyncStore.getState().live[file.sync];
        if (file.sync && entry?.wins) { const { wins: _wins, ...rest } = entry; useCodeSyncStore.getState().put(file.sync, rest); }
        const kind = file.sync && readBackOf(file.sync);
        if (kind) await takeFileVersion(kind);
        return "My code wins is on for this project.";
      });
      case "undo-import": return void run(() => action.importId === undefined ? Promise.resolve() : undoImport(action.importId));
      case "forget": return void run(async () => {
        await forgetWritten();
      });
      case "migrate-setup": return setMigrating(true);
      case "confirm-setup": return void run(async () => {
        if (!file.oldSetup || !unreadSetup) return;
        await migrateOldSetup(file.oldSetup, true);
        void refreshProjectFacts(true);
      });
      case "copy-call": return void run(async () => {
        if (!unreadSetup) return;
        if (!navigator.clipboard?.writeText) throw new Error("Copy failed. Copy the call from the setup guide's drivetrain step.");
        await navigator.clipboard.writeText(unreadSetup.call);
        return "Copied the call.";
      });
      case "place": return useCodeScreenStore.getState().setView("place");
      case "restore-removed": return restoreRemoved();
      case "copy-field": return void run(() => liveOn({ master, live }, "deploy") ? updateFile("deploy", true) : copyField(project.deploy!, planner));
      case "live-on": return void run(async () => { if (file.sync) await setLiveUpdate(file.sync, true); });
      case "keep-code": return void run(() => removeHome("setup"));
      case "create-file": return file.piece && homes.create(file.piece);
      case "add-to-file": return file.piece && homes.add(file.piece);
      case "export-pack": return void run(async () => {
        if (file.after !== null) {
          const draft = useCodeDrafts.getState().drafts[draftKey(file)];
          const contents = draft?.text ?? normalizeTomlComments(file.after);
          downloadTextFile(packFilename(packName(contents)), contents);
        }
      });
      case "open-doc": return action.doc && navigate(action.doc.view === "auto" ? { view: "auto", id: action.doc.id } : { view: "path", id: action.doc.id });
      case "open-robot": return navigate({ view: "robot" });
      case "open-library": return navigate({ view: "commands" });
      case "rescan": return discovery.refresh();
      case "choose-project": return useAppUiStore.getState().openSettings("robot-code");
      case "setup-docs": return openLink(ANNOTATION_SETUP_URL);
      case "add-library": {
        const current = useBindingsStore.getState().bindings;
        const missing = foundEntries(discovery, current, lang, discovery.state === "ready").missing
          .filter((entry) => !foundIssue(entry, current, lang) && (!action.name || entry.name === action.name));
        addFoundToLibrary(missing, lang, false);
        return;
      }
      case "add-processor": return void run(async () => { if (facts) await addProcessor(facts, year); });
      case "undo-processor": return void run(async () => { if (facts) await undoProcessor(facts); });
      case "dismiss-processor": return facts && dismissProcessorOffer(facts.root);
      case "show-gradle": return select("gradle");
      case "mark-command": return void run(async () => { if (action.name) await markCommand(settings.codebaseDir, discovery.spottedFile, action.name); });
      case "dismiss-mark": return action.name && dismissMark(action.name);
    }
  };
  const oldSetup = files.find((file) => file.id === "setup")?.oldSetup;
  const folderName = settings.codebaseDir ? robotProjectRoot(settings.codebaseDir).split(/[\\/]/).at(-1) : null;
  const needsBadge = files.filter((file) => file.needs).length;
  const resultText = homes.error ?? message?.text;
  const resultError = !!homes.error || !!message?.error;
  return <main className="robot-code" data-testid="robot-code">
    <header className="robot-code__header tempo-page-header">
      <h1 className="robot-code__title">Robot code</h1>
      <button type="button" className="robot-code__chip" title="Robot code settings"
        onClick={() => useAppUiStore.getState().openSettings("robot-code")}>
        {!browser && <Icon name="folder" size={15} />}
        {desktop && <span className="robot-code__folder" title={folderName ?? undefined}>{folderName ?? "Connect robot project"}</span>}
        <span className="rcode-muted">{LANG_NAME[lang]} · WPILib {year}</span>
      </button>
      {desktop && <Button variant={setupOpen ? "primary" : "default"} title="Walk through connecting Tempo to a robot project"
        onClick={() => useCodeScreenStore.getState().toggleSetup()}>{setupOpen ? "Back to files" : "Setup guide"}</Button>}
      <span className="rcode-spacer" />
      {desktop && <Button variant="primary" data-tutorial="robot-code-write" title={held ? DRAFT_HOLD.settings : "Writes every file with waiting changes. Files that need you are skipped."}
        disabled={busy || !waiting.length} onClick={() => void writeAll()}>
        Write {changesText(waiting.reduce((sum, file) => sum + file.changes, 0))}
      </Button>}
    </header>
    {resultText && <p className="robot-code__message" role={resultError ? "alert" : "status"}
      data-tone={resultError ? "danger" : undefined}>{resultText}</p>}
    {compact && selected && <label className="robot-code__compact-file">File
      <select className="rcode-input" value={selected.id} onChange={(event) => select(event.currentTarget.value as CodeFileId)}>
        {files.map((file) => <option key={file.id} value={file.id}>{file.name}{file.chip.text ? ` · ${file.chip.text}` : ""}</option>)}
      </select>
    </label>}
    <div className="robot-code__body">
      <section className="robot-code__center" aria-label={setupOpen ? "Setup guide" : browser ? "Generated code" : "File changes"}>
        {setupOpen && desktop ? <SetupGuide generated={generated.files} files={files} deploy={project.deploy} facts={facts} onMigrate={() => setMigrating(true)} />
          : selected ? <CodeFileView file={selected} lang={lang} desktop={desktop} browser={browser} busy={busy}
            bindings={bindings} constants={project.constants} onAction={(action) => onAction(selected, action)}
            onApplied={() => { setMessage({ text: "Robot settings updated. No robot files were written.", error: false }); project.refresh(); }} />
            : <p className="rcode-muted rcode-file__empty">{generated.error ? measure.text(generated.error) : "No code"}</p>}
      </section>
      <aside className="robot-code__panel" aria-label="Code and settings">
        <div className="robot-code__tabs" role="tablist" aria-label="Robot code panel" onKeyDown={moveTab}>
          {panelTabs.map((entry) => <button key={entry.value} id={`${tabId}-${entry.value}`} aria-controls={`${tabId}-panel`}
            type="button" role="tab" data-value={entry.value} aria-selected={tab === entry.value} tabIndex={tab === entry.value ? 0 : -1}
            className="robot-code__tab" onClick={() => useCodeScreenStore.getState().setTab(entry.value)}>
            {entry.label}
            {entry.value === "files" && needsBadge > 0 && <span className="robot-code__badge" aria-label={`${needsBadge} need you`}>{needsBadge}</span>}
          </button>)}
        </div>
        <div className="robot-code__panel-body" id={`${tabId}-panel`} role="tabpanel" aria-labelledby={`${tabId}-${tab}`}>
          {tab === "files" && <FilesTab files={files} selected={selected} onSelect={select} lang={lang} bindings={bindings} browser={browser}
            facts={facts} onAction={(file, action) => onAction(file, action)} />}
          {tab === "activity" && <ActivityTab onResolve={select} />}
          {tab === "checks" && <ChecksTab files={files} deploy={project.deploy} bindings={bindings} facts={facts}
            onLibrary={() => void run(() => addTempoLibrary(facts, year))} onMigrate={() => setMigrating(true)}
            onRefresh={() => { project.refresh(); discovery.refresh(); void refreshProjectFacts(true); }} onSelect={select} />}
        </div>
      </aside>
    </div>
    {homes.dialog}
    {migrating && oldSetup && <MigrateSetupDialog old={oldSetup} onClose={(done) => {
      setMigrating(false);
      if (done) { project.refresh(); void refreshProjectFacts(true); }
      // a migration that stopped at a block it could not read asks for the call on the setup file's card.
      else if (useSetupMigration.getState().unread) { useCodeScreenStore.getState().closeSetup(); select("setup"); }
    }} />}
  </main>;
}
