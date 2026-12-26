import type { QuantityText } from "../../units/measurements";
import { desktopHost } from "../../platform/tauriBridge";
import { useBindingsStore } from "../bindings/bindingsStore";
// the auto's Code tab: what keeps Live update from writing the file, what
// stops the code, the file the code goes to with what writing it would add
// and remove, and the auto's Setlist, editable. useCodeBuffer applies valid
// edits to the document and keeps a draft that does not parse. The caret and
// the selected step follow each other.
import { useCallback, useEffect, useId, useLayoutEffect, useMemo, useRef } from "react";
import { useAutoEditorStore } from "./autoEditorStore";
import { sortedPoses, usePoseStore } from "../poses/poseStore";
import type { PoseLibrary } from "../../code/poseReferences";
import { useProjectStore, type AutoProject } from "../../workspace/projectStore";
import type { Waypoint } from "../paths/pathEditorStore";
import { usePackStore, selectActivePack } from "../packs/packStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { autosRegister } from "../robotCode/destinations";
import { navigate } from "../../app/router";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { buildEffectMap } from "../bindings/extensionResolve";
import type { AutoCodegenLookup } from "../../code/autoIr";
import { emitDocumentCode, parseAutoCode } from "../../code";
import { FOOTPRINTS_HEADER } from "../../code/codegen";
import { waitExample } from "../../code/lowerSetlist";
import type { AutoError } from "./validate";
import { findNode, type SetlistNode } from "./tree";
import { blocksLanguage, isCodeBindingIssue } from "../../code/exportIssues";
import { type CodeViewIssue } from "../../components/code/CodeView";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { SyntaxText } from "../../components/code/SyntaxText";
import { CodeEditor } from "../../components/code/CodeEditor";
import { useCopyText } from "../../components/code/useCopyText";
import { useCodeBuffer } from "../../code/useCodeBuffer";
import { useExistingDefinitions } from "../../code/useExistingDefinitions";
import { definitionStatements, type CodeLang, type CodeRegion } from "../../code";
import { codeDiff } from "../paths/pathCodeDiff";
import { liveOn, useCodeSyncStore } from "../sync/syncStore";
import { useReadBackStore } from "../robotCode/readBack";
import { usePracticeControl } from "../../tutorial/controlState";
import { useMeasurements } from "../../units/useMeasurements";
import "../paths/pathCode.css";

const LANGUAGE_NAMES = { java: "Java", python: "Python", cpp: "C++" } as const;


export function AutoCodeMode({ issues, active, onFix }: { issues: readonly AutoError[]; active: boolean; onFix?: (nodeId: string) => void }) {
  const measure = useMeasurements();
  const auto = useAutoEditorStore((s) => s.auto);
  const selectedId = useAutoEditorStore((s) => s.selectedNodeId);
  const paths = useProjectStore((s) => s.paths);
  const autos = useProjectStore((s) => s.autos);
  const pack = usePackStore(selectActivePack);
  const robot = useRobotStore((s) => s.config);
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const bindingSensors = useBindingsStore((s) => s.bindings.sensors);
  const wpilibYear = useSettingsStore((s) => s.wpilibYear);
  const simpleNames = useSettingsStore((s) => s.simpleNames);
  const lang = useSettingsStore((s) => s.defaultLang);
  const angleUnit = useSettingsStore((s) => s.angularUnit);
  // the auto as the robot project writes it: unnamed when autos stay out of the chooser.
  const chooser = useSettingsStore((s) => autosRegister(s.robotCode[s.defaultLang], s.defaultLang));
  const commandsVersion = useSettingsStore((s) => s.commandsVersion);
  const pathDefaultsKey = useSettingsStore((s) => `${JSON.stringify(s.autoPathLimits)}|${s.maxV}|${s.maxA}|${s.maxC}`);
  const namedCommands = useMemo(() => buildNamedCommandLookup(bindingCommands), [bindingCommands]);
  const sensors = useMemo(() => buildSensorLookup(bindingSensors), [bindingSensors]);
  // a step linked to a saved waypoint is written by the waypoint's constant in the poses class.
  const savedPoses = usePoseStore((s) => s.poses);
  const destinations = useSettingsStore((s) => s.robotCode);
  const poses: PoseLibrary = useMemo(() => ({ poses: sortedPoses(savedPoses), destinations }), [savedPoses, destinations]);
  const posesKey = useMemo(() => JSON.stringify([poses.poses.map((pose) => [pose.id, pose.kind, pose.name]),
    destinations[lang].homes]), [poses, destinations, lang]);
  // a path's legs carry the footprint its own commands give them, as the path's own code and the autos file write them,
  // and a run whose own commands give it other legs binds their footprints.
  const effects = useMemo(() => buildEffectMap(bindingCommands, robot.extensions ?? []), [bindingCommands, robot.extensions]);
  const codegenLookup: AutoCodegenLookup = useMemo(() => ({
    allianceGeometry: pack ?? undefined,
    composer: (id: string) => paths[id],
    setlist: (id: string) => autos[id],
    namedCommands,
    sensors,
    poses,
    effects,
  }), [paths, autos, namedCommands, sensors, pack, poses, effects]);

  // anything that changes the emitted text: the document, the language, the
  // robot configuration, path defaults, bindings, and referenced paths and autos.
  const emitKey = useMemo(() => [
    lang, wpilibYear, commandsVersion, angleUnit, chooser, auto?.id, auto?.semanticRevision, pack?.id, pack?.updatedAt,
    JSON.stringify(robot), pathDefaultsKey, JSON.stringify(bindingCommands), JSON.stringify(bindingSensors), posesKey,
    JSON.stringify(Object.values(paths).map((p) => [p.id, p.updatedAt, p.name, p.codeName])),
    JSON.stringify(Object.values(autos).filter((a) => a.id !== auto?.id).map((a) => [a.id, a.semanticRevision, a.name, a.codeName])),
  ].join("|"), [lang, wpilibYear, commandsVersion, angleUnit, chooser, auto?.id, auto?.semanticRevision, pack, robot, pathDefaultsKey, bindingCommands, bindingSensors, paths, autos, posesKey]);

  const emitNow = useCallback(() => auto ? emitDocumentCode("auto", auto, lang, { auto: codegenLookup, year: wpilibYear, angleUnit, effects,
    commands: commandsVersion, ...(chooser ? {} : { chooser: false }) }) : null,
  [auto, lang, codegenLookup, wpilibYear, angleUnit, chooser, effects, commandsVersion]);
  const emitted = useMemo(emitNow, [emitKey]); // eslint-disable-line react-hooks/exhaustive-deps
  // Changing Simple names refreshes the emitter's messages without replacing
  // the typed code in the buffer.
  const emittedNames = useMemo(() => simpleNames, [emitKey]); // eslint-disable-line react-hooks/exhaustive-deps
  const checked = useMemo(() => emittedNames === simpleNames ? emitted : emitNow(), [emitted, emittedNames, simpleNames, emitNow]);
  const emit = useCallback(() => emitted?.ok ? { regions: emitted.regions }
    : emitted?.authored ? { regions: [emitted.authored] } : null, [emitted]);
  // a `.at(n)` on a path whose waypoints have no ids gives them ids; they are saved with the auto the parse makes.
  const pathWaypoints = useRef<Readonly<Record<string, Waypoint[]>> | undefined>(undefined);
  const parse = useCallback((text: string) => {
    if (!auto || auto.id !== useAutoEditorStore.getState().auto?.id) return { ok: false as const, line: 0, message: "The auto is no longer open." };
    const outcome = parseAutoCode(text, lang, { current: auto, paths, autos, commands: namedCommands, sensors, year: wpilibYear, poses });
    pathWaypoints.current = outcome.ok ? outcome.pathWaypoints : undefined;
    return outcome;
  }, [auto, lang, paths, autos, namedCommands, sensors, poses]);
  const apply = useCallback((doc: AutoProject) => {
    const projects = useProjectStore.getState();
    for (const [pathId, waypoints] of Object.entries(pathWaypoints.current ?? {})) {
      if (projects.paths[pathId]) projects.updatePath(pathId, { waypoints });
    }
    pathWaypoints.current = undefined;
    useAutoEditorStore.getState().replaceAuto(doc);
  }, []);
  const onFlush = useCallback(() => {
    const editor = useAutoEditorStore.getState();
    if (editor.auto?.id === auto?.id && editor.dirty) editor.save();
  }, [auto?.id]);
  const buffer = useCodeBuffer<AutoProject>({ active, emitKey, emit, parse, apply, onFlush,
    practice: auto ? { document: auto.id, language: lang } : undefined });

  // edits wait out the debounce too; the hold shows only once a parse fails.
  useLayoutEffect(() => {
    useAutoEditorStore.getState().setCodeBlocked(buffer.pending || !buffer.valid, !buffer.valid);
  }, [buffer.pending, buffer.valid]);
  useLayoutEffect(() => () => useAutoEditorStore.getState().setCodeBlocked(false), []);

  const rootId = auto?.root.id;
  const activeLines = selectedId && selectedId !== rootId ? buffer.lines[selectedId] ?? null : null;
  const onCursorLine = (line: number) => {
    let best: { id: string; size: number } | null = null;
    for (const [id, r] of Object.entries(buffer.lines)) {
      if (id === rootId || line < r.from || line > r.to) continue;
      const size = r.to - r.from;
      if (!best || size < best.size) best = { id, size };
    }
    // the caret on another step shows that step beside the code, in place of an open waypoint command.
    if (best && best.id !== selectedId) {
      const store = useAutoEditorStore.getState();
      store.selectNode(best.id);
      store.selectRunCommand(null);
    }
  };

  // the view lists what stops the selected language's file; Copy and Save
  // stay off while it lists anything.
  // a driven path's own check reaches this view twice, from validation (named by the
  // nested auto it sits in, if any) and from export. It is listed once by its key, as
  // validation names it; path names repeat, so its message cannot stand in for the key.
  // An issue without a key is listed once by its message.
  const viewIssues: CodeViewIssue[] = [];
  const listed = new Set<string>();
  const firstListing = (issue: { key?: string; message: QuantityText }): boolean => {
    const id = issue.key ? `key\u0000${issue.key}` : `message\u0000${JSON.stringify(issue.message)}`;
    if (listed.has(id)) return false;
    listed.add(id);
    return true;
  };
  for (const i of issues) {
    if (!blocksLanguage(i, lang) || !firstListing(i)) continue;
    // a driven path's own check (it has a key) opens its step, or Sensors for a
    // sensor's code name; it is never a robot-configuration binding.
    const action = i.path?.startsWith("commands.") ? "commands" as const : i.path?.startsWith("sensors.") ? "sensors" as const
      : isCodeBindingIssue(i) && !i.key ? "robot-config" as const : undefined;
    viewIssues.push({
      message: i.message, path: i.path, action, line: buffer.lines[i.nodeId]?.from,
      fix: !action && onFix && auto && findNode(auto.root, i.nodeId) && i.nodeId !== auto.root.id ? () => onFix(i.nodeId) : undefined,
    });
  }
  if (checked && !checked.ok) {
    for (const i of checked.issues) {
      if (!firstListing(i)) continue;
      const node = auto && Object.keys(buffer.lines).map((id) => findNode<SetlistNode>(auto.root, id)).find((node) =>
        node?.id === i.ownerId || node?.kind === "composer" && node.composerId === i.ownerId
        || node?.kind === "command" && node.commandId === i.ownerId);
      viewIssues.push({ message: i.message, path: i.path, line: node ? buffer.lines[node.id]?.from : undefined,
        action: i.path?.startsWith("commands.") ? "commands" : i.path?.startsWith("sensors.") ? "sensors"
          : i.ownerId === "robot-config" ? "robot-config" : undefined,
        fix: node && onFix ? () => onFix(node.id) : undefined });
    }
  }

  const openBinding = (path: string) => {
    useAutoEditorStore.getState().save();
    const owner = path.replace(/\.(?:id|label|name|codeRefs(?:\.(?:java|python|cpp))?)$/, "");
    if (path.startsWith("commands.")) navigate({ view: "commands", id: owner.slice(9) });
    else if (path.startsWith("sensors.")) navigate({ view: "sensors", id: owner.slice(8) });
    else navigate({ view: "robot" });
  };

  // the destination file and what it holds now: an import from it changes what the file and the workspace agree on.
  const existing = useExistingDefinitions(lang, active);
  const readBack = useReadBackStore((s) => s.status.autos);
  const { refresh } = existing;
  useEffect(() => { if (readBack) refresh(); }, [readBack]); // eslint-disable-line react-hooks/exhaustive-deps
  const fileName = existing.fileName?.split("/").at(-1) ?? null;
  const diff = useMemo(() => fileName && existing.readable ? codeDiff(buffer.authored, existing.sources, lang, true) : null,
    [fileName, existing.readable, existing.sources, buffer.authored, lang]);
  const sync = useCodeSyncStore((s) => s.status.autos);
  const live = useCodeSyncStore((s) => liveOn(s, "autos"));
  const due = useCodeSyncStore((s) => s.pending.autos !== undefined);
  const waiting = due || sync?.state === "pending" || sync?.state === "blocked";
  // the paths and autos the auto runs that the file does not have yet are copied with it.
  const referenced = buffer.regions ? referencedBlocks(buffer.regions, lang) : [];
  const missing = referenced.filter((block) => block.symbol != null && !(existing.readable && existing.statements.has(block.symbol)));
  // the footprints the auto's runs bind go with it, after the definitions they name and before the Setlists.
  const footprints = referenced.filter((block) => block.symbol == null).map((block) => block.text);
  const copyText = [...missing.map((block) => block.text), ...footprints, buffer.authored].join("\n\n");
  const errors = viewIssues.length > 0 || buffer.error != null;
  const usable = emitted?.ok === true && !errors && !buffer.pending;
  const copy = useCopyText(usable ? copyText : null);
  // Copy's title says what holds it: each problem, else the parse still running.
  const blockedReason = usable ? undefined : [
    ...(buffer.error ? [`Line ${buffer.error.line + 1}: ${measure.text(buffer.error.message)}`] : []),
    ...viewIssues.map((issue) => measure.text(issue.message)),
  ].join("\n") || (buffer.pending ? "Checking code…" : "No generated code");
  const copyControl = usePracticeControl<HTMLButtonElement>({ active: !!copy.copied });
  const problemsId = useId(), helpId = useId();
  const errorLine = buffer.error?.line ?? viewIssues.map((issue) => issue.line).find((line) => line != null) ?? null;

  const empty = auto?.root.children.length === 0;
  const unavailable = emitted && !emitted.ok && !buffer.authored.trim();
  return (
    <div className="path-code auto-code" data-testid="code-view">
      {live && sync?.state === "blocked" && <div className="path-code__banner" role="status" data-testid="sync-banner">
        <span className="path-code__dot" aria-hidden="true" />
        <span className="path-code__banner-text">
          {readBack?.state === "conflict"
            ? `${fileName ?? "The autos file"} has a conflict, so Live update is skipping it. This auto's changes write once it is resolved.`
            : `Live update is skipping ${fileName ?? "the autos file"}: ${measure.text(sync.message)} This auto's changes write once it is resolved.`}
        </span>
        <Button size="sm" className="path-code__banner-button" onClick={() => navigate({ view: "code", id: "autos" })}>Resolve</Button>
      </div>}
      {(viewIssues.length > 0 || buffer.error) && <ul id={problemsId} className="path-code__problems" aria-label="Problems" data-testid="auto-problems">
        {buffer.error && <li className="path-code__problem" role="alert">
          <Icon name="error" size={14} label="Error" className="path-code__problem-icon path-code__problem-icon--error" />
          <span className="path-code__problem-text">{`Line ${buffer.error.line + 1}: ${measure.text(buffer.error.message)}`}</span>
        </li>}
        {viewIssues.map((issue, index) => <li key={index} className="path-code__problem">
          <Icon name="error" size={14} label="Error" className="path-code__problem-icon path-code__problem-icon--error" />
          <span className="path-code__problem-text">{measure.text(issue.message)}</span>
          {issue.action && issue.path ? <Button size="sm" className="path-code__problem-action" onClick={() => openBinding(issue.path!)}>
            {issue.action === "commands" || issue.action === "sensors" ? "Open in Library" : "Open Robot"}</Button>
            : issue.fix ? <Button size="sm" className="path-code__problem-action" onClick={issue.fix}>Fix</Button> : null}
        </li>)}
      </ul>}
      <div className="path-code__file" data-testid="code-file">
        {fileName ? <code className="path-code__file-name">{fileName}</code>
          : desktopHost() && <button type="button" className="path-code__file-link" onClick={() => navigate({ view: "code", id: "autos" })}>Give autos a file</button>}
        <span className="path-code__muted">{fileName || desktopHost() ? "· " : ""}{LANGUAGE_NAMES[lang]}</span>
        <span className="path-code__spacer" />
        {diff && <>
          <span className="path-code__added" aria-label={`${diff.counts.added} added`}>+{diff.counts.added}</span>
          <span className="path-code__removed" aria-label={`${diff.counts.removed} removed`}>−{diff.counts.removed}</span>
        </>}
        {waiting && <span className="path-code__muted">not written yet</span>}
      </div>
      {(empty || unavailable) && <div className="auto-code__guidance">
        <p>{empty ? <SyntaxText language={lang} text={`Add a step in Steps, or extend this Setlist with \`.drive(path)\`, \`${waitExample(lang, wpilibYear)}\` or \`.then(command)\`.`} />
          : "The saved steps cannot be rendered yet. Choose their missing paths or commands in Steps, or enter a complete Setlist definition below."}</p>
      </div>}
      <div className="path-code__source" data-testid="code-authored">
        <CodeEditor ariaLabel={`${auto?.name ?? "Auto"} code, editable`} value={buffer.authored} onChange={buffer.setAuthored}
          ariaDescribedBy={[errors ? problemsId : "", helpId].filter(Boolean).join(" ")} ariaInvalid={buffer.error != null}
          language={lang} autoHeight softWrap errorLine={errorLine}
          activeLines={activeLines} activeMark="border" revealLine={activeLines?.from ?? null} onCursorLine={onCursorLine} diff={diff} />
      </div>
      {missing.length > 0 && <p className="path-code__help" data-testid="code-referenced">
        {`Copy also takes ${missing.map((block) => block.name).join(", ")}, which ${fileName ? `${missing.length === 1 ? "is" : "are"} not in the file yet` : "this auto runs"}.`}</p>}
      <p id={helpId} className="path-code__help">
        Type in the code to edit the auto. The selected step's lines are marked on the left.{fileName ? " Green is what Tempo will add to the file, red what it will remove." : ""}
      </p>
      <div className="path-code__actions">
        <Button ref={copyControl} size="sm" data-tutorial="code-copy" disabled={!usable}
          title={blockedReason} onClick={() => void copy.copy()}>Copy</Button>
        <Button size="sm" onClick={() => navigate({ view: "code", id: "autos" })}>Open in Code</Button>
        <span className="path-code__status" role="status">{copy.copied ? "Copied" : ""}</span>
        {copy.error && <span className="path-code__status path-code__status--error" role="alert">{copy.error}</span>}
      </div>
    </div>
  );
}

const HEADER = new RegExp(`^(?://|#) (?:(Composer|Setlist): "(.*)"|(${FOOTPRINTS_HEADER}))[ \\t]*$`);

/**
 * the definitions an auto file repeats ahead of its own, one per `// Composer: "Name"` header,
 * and the footprints its runs bind (FOOTPRINTS_HEADER), which have no symbol
 * and are always copied. Imports stay out.
 */
function referencedBlocks(regions: readonly CodeRegion[], lang: CodeLang) {
  const blocks: { name: string; symbol: string | null; text: string }[] = [];
  for (const region of regions) {
    if (region.kind !== "scaffold") continue;
    let current: { name: string; footprints: boolean; lines: string[] } | null = null;
    const flush = () => {
      const text = current?.lines.join("\n").trim();
      const symbol = text && !current?.footprints ? [...definitionStatements(text, lang).keys()][0] : undefined;
      if (current && text && (symbol || current.footprints)) blocks.push({ name: current.name, symbol: symbol ?? null, text });
    };
    for (const line of region.text.split("\n")) {
      const header = HEADER.exec(line);
      if (header) { flush(); current = { name: header[2] ?? header[3], footprints: header[3] != null, lines: [] }; }
      else current?.lines.push(line);
    }
    flush();
  }
  return blocks;
}
