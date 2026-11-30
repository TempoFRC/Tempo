import { useBindingsStore } from "../bindings/bindingsStore";
import { desktopHost } from "../../platform/tauriBridge";
// the path's Code tab: what keeps Live update from writing the file, the
// path's problems, the file the code goes to with what writing it would add
// and remove, and the Composer statement, editable. Line ranges are keyed by
// waypoint index, so the caret and the selected waypoint follow each other.
import { useCallback, useEffect, useId, useLayoutEffect, useMemo } from "react";
import { useEditorStore } from "./pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { buildCommandCallMap, buildEffectMap } from "../bindings/extensionResolve";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { emitDocumentCode, parsePathCode } from "../../code";
import { useCodeBuffer } from "../../code/useCodeBuffer";
import { useExistingDefinitions } from "../../code/useExistingDefinitions";
import { CodeEditor } from "../../components/code/CodeEditor";
import { useCopyText } from "../../components/code/useCopyText";
import { usePracticeControl } from "../../tutorial/controlState";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { navigate, openCommands, openSensors } from "../../app/router";
import { liveOn, useCodeSyncStore } from "../sync/syncStore";
import { useReadBackStore } from "../robotCode/readBack";
import { useMeasurements } from "../../units/useMeasurements";
import { usePathProblems, type PathProblem, type ProblemSource } from "./pathProblems";
import { pathCodeDiff } from "./pathCodeDiff";
import type { PathIssue } from "./pathIssues";
import "./pathCode.css";

const LANGUAGE_NAMES = { java: "Java", python: "Python", cpp: "C++" } as const;
const NO_EMITTER: readonly ProblemSource[] = [];

export function PathCodeMode({ issues, active, onShowProperties }: {
  issues: readonly PathIssue[]; active: boolean;
  /** Show on a waypoint's problem selects it; this then shows its properties. */
  onShowProperties?: () => void;
}) {
  const measure = useMeasurements();
  const pathId = useEditorStore((s) => s.pathId);
  const selected = useEditorStore((s) => s.selected);
  const waypoints = useEditorStore((s) => s.waypoints);
  const rotTargets = useEditorStore((s) => s.rotTargets);
  const constraintZones = useEditorStore((s) => s.constraintZones);
  const avoidance = useEditorStore((s) => JSON.stringify([s.avoidZones, s.disableZones, s.enableZones]));
  const limits = useEditorStore((s) => `${s.maxV}|${s.maxA}|${s.maxC}|${s.maxOmega}|${s.maxAlpha}|${s.endVel}|${s.resetOdometry}|${s.robotLimits}`);
  const revision = useEditorStore((s) => s.past.length + s.future.length);
  const name = useEditorStore((s) => s.pathName);
  const codeName = useEditorStore((s) => s.codeName);
  const origin = useProjectStore((s) => (pathId ? s.paths[pathId]?.origin : undefined));
  const cmds = useBindingsStore((s) => s.bindings.commands);
  const sensorBindings = useBindingsStore((s) => s.bindings.sensors);
  const robot = useRobotStore((s) => s.config);
  const exts = robot.extensions ?? [];
  const configuredLimits = useSettingsStore((s) => `${JSON.stringify(s.autoPathLimits)}|${s.maxV}|${s.maxA}|${s.maxC}`);
  const lang = useSettingsStore((s) => s.defaultLang);
  const year = useSettingsStore((s) => s.wpilibYear);
  const angleUnit = useSettingsStore((s) => s.angularUnit);
  const simpleNames = useSettingsStore((s) => s.simpleNames);
  const effects = useMemo(() => buildEffectMap(cmds, exts), [cmds, exts]);
  const calls = useMemo(() => buildCommandCallMap(cmds, sensorBindings), [cmds, sensorBindings]);
  const sensors = useMemo(() => buildSensorLookup(sensorBindings), [sensorBindings]);

  // the emitted text depends on everything the Composer statement says.
  const emitKey = useMemo(() => [lang, year, angleUnit, pathId, name, codeName, origin, limits, configuredLimits, revision, waypoints, rotTargets, constraintZones, avoidance, cmds, sensorBindings, robot]
    .map((v) => (typeof v === "object" ? JSON.stringify(v) : String(v))).join("|"),
  [lang, year, angleUnit, pathId, name, codeName, origin, limits, configuredLimits, revision, waypoints, rotTargets, constraintZones, avoidance, cmds, sensorBindings, robot]);

  const emitNow = useCallback(() => {
    const current = useEditorStore.getState().currentProject();
    return current && current.waypoints.length > 0 ? emitDocumentCode("path", current, lang, { effects, calls, sensors, year, angleUnit }) : null;
  }, [lang, effects, calls, sensors, year, angleUnit]);
  const emitted = useMemo(emitNow, [emitKey]); // eslint-disable-line react-hooks/exhaustive-deps
  // the messages follow Simple names, the text does not: a change of the setting reads the
  // emitter's messages again and leaves the buffer, and anything typed in it, as it is.
  const emittedNames = useMemo(() => simpleNames, [emitKey]); // eslint-disable-line react-hooks/exhaustive-deps
  const checked = useMemo(() => emittedNames === simpleNames ? emitted : emitNow(), [emitted, emittedNames, simpleNames, emitNow]);
  const emit = useCallback(() => emitted?.ok ? { regions: emitted.regions }
    : emitted?.authored ? { regions: [emitted.authored] } : null, [emitted]);
  const parse = useCallback((text: string) => {
    const current = useEditorStore.getState().currentProject();
    if (!current || current.id !== pathId) return { ok: false as const, line: 0, message: "The path is no longer open." };
    return parsePathCode(text, lang, { current, effects, calls, sensors });
  }, [pathId, lang, effects, calls, sensors]);
  const apply = useCallback((doc: PathProject) => useEditorStore.getState().replaceFromProject(doc), []);
  const onFlush = useCallback(() => {
    const editor = useEditorStore.getState();
    if (editor.pathId === pathId && editor.dirty) editor.saveProject();
  }, [pathId]);
  const buffer = useCodeBuffer<PathProject>({ active, emitKey, emit, parse, apply, onFlush, practice: { document: pathId ?? "", language: lang } });

  // edits wait out the debounce too; the hold shows only once a parse fails.
  useLayoutEffect(() => {
    useEditorStore.getState().setCodeBlocked(buffer.pending || !buffer.valid, !buffer.valid);
  }, [buffer.pending, buffer.valid]);
  useLayoutEffect(() => () => useEditorStore.getState().setCodeBlocked(false), []);

  const activeLines = selected != null ? buffer.lines[String(selected)] ?? null : null;
  const onCursorLine = (line: number) => {
    for (const [key, r] of Object.entries(buffer.lines)) {
      if (line >= r.from && line <= r.to) {
        const index = Number(key);
        if (Number.isInteger(index) && index !== selected) useEditorStore.getState().select(index);
        return;
      }
    }
  };

  const emitter = useMemo(() => checked && !checked.ok
    ? checked.issues.map((issue): ProblemSource => ({ id: `emit:${issue.code}:${issue.path}`, message: issue.message, path: issue.path,
      soft: issue.severity === "warning" })) : NO_EMITTER, [checked]);
  const problems = usePathProblems(issues, { parseError: buffer.error, emitter });
  const errors = problems.filter((problem) => problem.kind === "error");
  // a parse error marks its own line; otherwise the first error on a waypoint marks that waypoint's first line.
  const errorLine = buffer.error?.line ?? errors.map((problem) => problem.waypoint == null ? undefined : buffer.lines[String(problem.waypoint)]?.from)
    .find((line) => line != null) ?? null;

  // the destination file and what it holds now: an import from it changes what the file and the workspace agree on.
  const existing = useExistingDefinitions(lang, active);
  const readBack = useReadBackStore((s) => s.status.autos);
  const { refresh } = existing;
  useEffect(() => { if (readBack) refresh(); }, [readBack]); // eslint-disable-line react-hooks/exhaustive-deps
  const fileName = existing.fileName?.split("/").at(-1) ?? null;
  const diff = useMemo(() => fileName && existing.readable ? pathCodeDiff(buffer.authored, existing.sources, lang) : null,
    [fileName, existing.readable, existing.sources, buffer.authored, lang]);
  const sync = useCodeSyncStore((s) => s.status.autos);
  const live = useCodeSyncStore((s) => liveOn(s, "autos"));
  const due = useCodeSyncStore((s) => s.pending.autos !== undefined);
  const waiting = due || sync?.state === "pending" || sync?.state === "blocked";

  const usable = emitted?.ok === true && errors.length === 0 && !buffer.pending;
  const copy = useCopyText(emitted?.ok ? buffer.authored : null);
  const copyControl = usePracticeControl<HTMLButtonElement>({ active: !!copy.copied });
  const blockedReason = usable ? undefined : errors.map((problem) => problem.text).join("\n") || (buffer.pending ? "Checking code…" : "No generated code");
  const problemsId = useId(), helpId = useId();

  const act = (problem: PathProblem) => {
    const action = problem.action;
    if (!action) return;
    if (action.kind === "show") {
      useEditorStore.getState().select(action.waypoint);
      onShowProperties?.();
      return;
    }
    const owner = action.path.replace(/\.(?:id|label|name|codeRefs(?:\.(?:java|python|cpp))?)$/, "");
    if (action.path.startsWith("commands.")) openCommands(owner.slice("commands.".length));
    else if (action.path.startsWith("sensors.")) openSensors(owner.slice("sensors.".length));
    else if (action.path.endsWith(".untilSensor")) openSensors();
    else openCommands();
  };

  return (
    <div className="path-code" data-testid="code-view">
      {live && sync?.state === "blocked" && <div className="path-code__banner" role="status" data-testid="sync-banner">
        <span className="path-code__dot" aria-hidden="true" />
        <span className="path-code__banner-text">
          {readBack?.state === "conflict"
            ? `${fileName ?? "The autos file"} has a conflict, so Live update is skipping it. This path's changes write once it is resolved.`
            : `Live update is skipping ${fileName ?? "the autos file"}: ${measure.text(sync.message)} This path's changes write once it is resolved.`}
        </span>
        <Button size="sm" className="path-code__banner-button" onClick={() => navigate({ view: "code", id: "autos" })}>Resolve</Button>
      </div>}
      {problems.length > 0 && <ul id={problemsId} className="path-code__problems" aria-label="Problems" data-testid="path-problems">
        {problems.map((problem) => <li key={problem.id} className="path-code__problem" role={problem.id === "parse" ? "alert" : undefined}>
          <Icon name={problem.kind === "error" ? "error" : "warning"} size={14} label={problem.kind === "error" ? "Error" : "Warning"}
            className={`path-code__problem-icon path-code__problem-icon--${problem.kind}`} />
          <span className="path-code__problem-text">{problem.text}</span>
          {problem.action && <Button size="sm" className="path-code__problem-action" onClick={() => act(problem)}>
            {problem.action.kind === "show" ? "Show" : "Fix"}</Button>}
        </li>)}
      </ul>}
      <div className="path-code__file" data-testid="code-file">
        {fileName ? <code className="path-code__file-name">{fileName}</code>
          : desktopHost() && <button type="button" className="path-code__file-link" onClick={() => navigate({ view: "code", id: "autos" })}>Give paths a file</button>}
        <span className="path-code__muted">{fileName || desktopHost() ? "· " : ""}{LANGUAGE_NAMES[lang]}</span>
        <span className="path-code__spacer" />
        {diff && <>
          <span className="path-code__added" aria-label={`${diff.counts.added} added`}>+{diff.counts.added}</span>
          <span className="path-code__removed" aria-label={`${diff.counts.removed} removed`}>−{diff.counts.removed}</span>
        </>}
        {waiting && <span className="path-code__muted">not written yet</span>}
      </div>
      <div className="path-code__source" data-testid="code-authored">
        <CodeEditor ariaLabel="path code" value={buffer.authored} onChange={buffer.setAuthored}
          ariaDescribedBy={[errors.length ? problemsId : "", helpId].filter(Boolean).join(" ")} ariaInvalid={errors.length > 0}
          language={lang} autoHeight softWrap errorLine={errorLine}
          activeLines={activeLines} activeMark="border" revealLine={activeLines?.from ?? null} onCursorLine={onCursorLine} diff={diff} />
      </div>
      <p id={helpId} className="path-code__help">
        Type in the code to edit the path; it updates when the code parses. The selected waypoint's lines are marked on the left.
        {fileName ? " Green lines are what Tempo will add to the file, red what it will remove." : ""}
      </p>
      <div className="path-code__actions">
        <Button ref={copyControl} size="sm" data-tutorial="code-copy" disabled={!usable} title={blockedReason} onClick={() => void copy.copy()}>Copy</Button>
        <Button size="sm" onClick={() => navigate({ view: "code", id: "autos" })}>Open in Code</Button>
        <span className="path-code__status" role="status">{copy.copied ? "Copied" : ""}</span>
        {copy.error && <span className="path-code__status path-code__status--error" role="alert">{copy.error}</span>}
      </div>
    </div>
  );
}

