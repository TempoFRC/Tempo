import { useMeasurements } from "../../units/useMeasurements";
import { capital } from "../../vocabulary/text";
// a drive step's Waypoint commands, in its inspector: the commands this auto
// adds to its run of the drive's path, and no other auto runs. They are
// grouped under Whole drive, then under each waypoint in path order, the
// waypoint's number on a dot as the waypoint list shows it. A waypoint's
// group is its way there, as `.to(n)` writes it and the path editor lists it:
// a command runs at the previous waypoint before leaving for it, on the way
// there, at a share of the way there, or after arriving there. The start has
// no way there and no group. A group also lists the commands the path
// itself runs at that waypoint, dimmed and tagged Path, with a way to open the
// path, since every auto that drives the path runs them. Each group keeps its
// commands in the order they were added, and the open entry's editor sits
// right under it.
//
// A command at waypoint n is stored on the leg that ends there, the form the
// Setlist bindings read (runCommands.ts).
import { nameIn, useNames, type NameKey } from "../../vocabulary/names";
import { useLayoutEffect, useMemo, useRef, type CSSProperties, type ReactNode, type RefObject } from "react";
import { ENDING_PHASES, isRunEnding } from "./DriveEnding";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { usePoseStore } from "../poses/poseStore";
import { useSettingsStore } from "../settings/settingsStore";
import { fmtXY } from "../paths/pathFormat";
import { InspectorRow, InspectorSection } from "../../components/inspector/InspectorSection";
import { Select } from "../../components/form/Select";
import { NumberField } from "../../components/form/NumberField";
import { Button } from "../../components/Button";
import { IconButton } from "../../components/IconButton";
import { InfoHint } from "../../components/InfoHint";
import { Icon } from "../../components/Icon";
import { Menu, type MenuItem } from "../../components/navigation/Menu";
import { useStepDescriber, useStepStyles } from "./stepDescribe";
import { EndConditionPicker } from "../paths/EndConditionPicker";
import { openPathFromAuto } from "./openScreen";
import {
  COMMAND_PHASES, SINGLE_PHASES, commandWaypoint, newRunCommand, runCommandLanding, runPath, secondsText,
  sortRunCommands, stretchAt, waypointWord, withLeg, withPhase, type RunPath,
} from "./runCommands";
import { RUN_PHASES, TO_LEG_ID, innerNodes, isKnownRunCommand, isRunStep, nodeId, type RunCommand, type RunCondition, type RunPhase, type RunStep, type SetlistNode } from "./tree";
import { toRunPath } from "./toStep";
import type { AutoError } from "./validate";
import type { EventMarker } from "../paths/pathEditorStore";
import { DRAFT_HOLD } from "../../code/useCodeBuffer";
import "../../components/navigation/sidebarEntries.css";
import "./runCommands.css";

type DriveStep = RunStep;

/** the phases in the order the When control offers them. */
const WHEN_ORDER: readonly RunPhase[] = ["before", "during", "at", "after", "endWhen", "giveUpAfter", "onFailure"];

/** what each phase does at a waypoint, for its option's tooltip and screen readers. */
const WHEN_HINT: Record<RunPhase, string> = {
  before: "Runs at the previous waypoint before the robot leaves for this one; the drive waits for it.",
  during: "Starts as the robot leaves for the waypoint and runs until it finishes or the drive ends.",
  after: "Runs once the robot arrives at the waypoint, and the drive waits for it.",
  at: "Starts part of the way to the waypoint, at a match time, or once a sensor reads true.",
  endWhen: "Stops the way to the waypoint early, once a sensor reads true or a condition in code holds.",
  giveUpAfter: "Stops the way to the waypoint once the robot has driven it this long.",
  onFailure: "Runs this command and moves on if the robot stalls on the way to the waypoint or reaches its time limit.",
};

/** what each phase does on the whole drive. */
const WHOLE_HINT: Partial<Record<RunPhase, string>> = {
  before: "Runs before the robot leaves the start, and the drive waits for it. It also covers the drive to the path's start.",
  during: "Runs while the robot drives, the drive to the path's start included.",
  after: "Runs once the robot arrives at the end of the drive, and the auto waits for it.",
  at: "Starts at a match time, or once a sensor reads true.",
};

/** what a group holds at most one of, as a sentence names it. */
const ONE_OF: Readonly<Partial<Record<RunPhase, string>>> = {
  endWhen: "an end condition", giveUpAfter: "a time limit", onFailure: "a fallback command",
};

const WAYPOINT_HINT = "Whole drive covers the drive from start to end. A waypoint's commands run on the way there: before leaving the waypoint before it, while driving there, part of the way there, or after arriving.";
const SECTION_HINT = "Commands for this auto's run of the path only, on the whole drive or at one waypoint. The path keeps its own commands, which every auto that drives it runs; they show here dimmed and tagged Path.";
const IN_AUTO_HINT = "Commands this auto runs at this waypoint. Other autos that drive the path do not run them. The path's own commands show dimmed and tagged Path.";

/** what an entry is, in the words the list, a chip and a tooltip use. */
export interface RunCommandWords {
  /** what the entry runs or tests: a command's name, an end condition, or Time limit. */
  readonly name: string;
  /** "Whole drive", "Waypoint 2" or "Missing waypoint". */
  readonly scope: string;
  /** when it applies: "After arriving", "50% of the way here", "At match time 12 s", "End when", "6 s". */
  readonly when: string;
  /** its line under the name, inside its waypoint's group: when it runs. */
  readonly summary: string;
  /** all of it on one line: "Waypoint 2 · After arriving Stow". */
  readonly phrase: string;
}

/** when a command phase runs, at a waypoint or on the whole drive. */
function whenWords(phase: "before" | "during" | "after", whole: boolean): string {
  return phase === "before" ? "Before leaving" : phase === "after" ? "After arriving" : whole ? "While driving" : "On the way here";
}

export function useRunCommandWords(): (step: DriveStep, entry: RunCommand) => RunCommandWords {
  const paths = useProjectStore((s) => s.paths);
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const sensors = useBindingsStore((s) => s.bindings.sensors);
  const commands = useMemo(() => buildNamedCommandLookup(bindingCommands).byId, [bindingCommands]);
  const simple = useSettingsStore((s) => s.simpleNames);
  return useMemo(() => {
    const name = (key: NameKey) => nameIn(key, simple);
    const sensorName = (id: string | undefined) => {
      if (!id) return undefined;
      const sensor = sensors.find((candidate) => candidate.id === id);
      return sensor ? sensor.label.trim() || "Unnamed sensor" : "Missing sensor";
    };
    return (step, entry) => {
      const at = commandWaypoint(entry, runPath(step, paths));
      const scope = at === null ? "Whole drive" : at === undefined ? "Missing waypoint" : waypointWord(at);
      const whole = at === null;
      const words = (subject: string, when: string) => ({ name: subject, scope, when, summary: when, phrase: `${scope} · ${when} ${subject}` });
      if (!RUN_PHASES.has(entry.phase)) return { ...words("Unknown command", "Unknown kind"), phrase: `${scope} · Unknown command` };
      const command = entry.commandId ? commands[entry.commandId]?.label ?? "Missing command" : "Unassigned command";
      switch (entry.phase) {
        case "before": case "after":
          return words(command, whenWords(entry.phase, whole));
        case "during": {
          const windowed = (entry.from ?? 0) !== 0 || (entry.to ?? 1) !== 1;
          const span = windowed ? `, ${Math.round((entry.from ?? 0) * 100)}% to ${Math.round((entry.to ?? 1) * 100)}%` : "";
          return words(command, `${whenWords(entry.phase, whole)}${span}`);
        }
        case "at": {
          const condition = entry.at;
          const when = condition?.kind === "progress" ? `${Math.round(condition.fraction * 100)}% of the way here`
            : condition?.kind === "matchTime" ? `At match time ${secondsText(condition.seconds)}`
            : condition?.kind === "sensor" ? condition.sensorId ? `At ${sensorName(condition.sensorId)}` : "At"
            : condition ? "At an unknown condition" : "At";
          return words(command, when);
        }
        case "onFailure":
          return words(command, name("end.fallback"));
        case "endWhen":
          return words(sensorName(entry.untilSensor) ?? (entry.until?.trim() || "Unassigned condition"), name("end.until"));
        case "giveUpAfter": {
          const seconds = secondsText(entry.seconds ?? 0);
          return { ...words(name("end.limit"), seconds), phrase: `${scope} · ${name("end.limit")} ${seconds}` };
        }
      }
    };
  }, [paths, commands, sensors, simple]);
}

/** a waypoint as a picker names it: "Start", or its number and its pose's name or its place. */
export function useWaypointName(): (path: RunPath, index: number) => string {
  const poses = usePoseStore((s) => s.poses);
  const units = useSettingsStore((s) => s.units);
  return useMemo(() => (path, index) => {
    const waypoint = path.waypoints[index];
    if (!waypoint) return waypointWord(index);
    // a drive-to step's one waypoint is its target.
    if (waypoint.id === TO_LEG_ID) return `Target · ${fmtXY(waypoint.x, waypoint.y, units)}`;
    const pose = waypoint.poseId ? poses[waypoint.poseId] : undefined;
    return `${waypointWord(index)} · ${pose?.name ?? fmtXY(waypoint.x, waypoint.y, units)}`;
  }, [poses, units]);
}

/** a waypoint's own name for a group's heading: its pose's name, else Start or Waypoint and its number. */
function useWaypointTitle(): (path: RunPath, index: number) => string {
  const poses = usePoseStore((s) => s.poses);
  return (path, index) => {
    const poseId = path.waypoints[index]?.poseId;
    if (path.waypoints[index]?.id === TO_LEG_ID) return "Target";
    return (poseId ? poses[poseId]?.name : undefined) ?? waypointWord(index);
  };
}

/** a command the path itself runs at a waypoint, listed beside the auto's own. */
interface PathCommand { readonly event: EventMarker; readonly when: string }

interface Group {
  readonly key: string;
  /** null for the whole drive, the waypoint's index, or undefined for commands on a stretch the path lost. */
  readonly index: number | null | undefined;
  readonly entries: RunCommand[];
  readonly path: PathCommand[];
}

/** the order of a waypoint's commands, the way there in time: before leaving, on the way, after arriving, then the endings. The whole drive keeps the order they were added. */
const PHASE_RANK: Record<RunPhase, number> = { before: 0, during: 1, at: 2, after: 3, endWhen: 4, giveUpAfter: 5, onFailure: 6 };

/** the path's own commands at each waypoint, in the order the way there runs them, as an auto's commands are listed. */
function pathCommandsAt(path: Pick<PathProject, "waypoints"> | undefined): Map<number, PathCommand[]> {
  const out = new Map<number, PathCommand[]>();
  path?.waypoints.forEach((waypoint, leg) => {
    if (leg === 0) return;
    for (const event of waypoint.events ?? []) {
      if (!event.name.trim()) continue;
      const when = event.phase === "at" ? `${Math.round((event.fraction ?? 0) * 100)}% of the way here` : whenWords(event.phase, false);
      out.set(leg, [...out.get(leg) ?? [], { event, when }]);
    }
  });
  for (const [at, list] of out) out.set(at, list.map((command, order) => ({ command, order }))
    .sort((a, b) => PHASE_RANK[a.command.event.phase] - PHASE_RANK[b.command.event.phase] || a.order - b.order).map(({ command }) => command));
  return out;
}

/** a drive step's commands under Whole drive, then each waypoint in path order, then any on a lost stretch. */
function groupsOf(step: DriveStep, path: RunPath | undefined): Group[] {
  const own = sortRunCommands((step.commands ?? []).filter((entry) => !isRunEnding(entry)), path);
  const byIndex = new Map<number | null | undefined, RunCommand[]>();
  for (const entry of own) {
    const at = commandWaypoint(entry, path);
    byIndex.set(at, [...byIndex.get(at) ?? [], entry]);
  }
  const fromPath = pathCommandsAt(path);
  const groups: Group[] = [];
  const whole = byIndex.get(null);
  if (whole) groups.push({ key: "whole", index: null, entries: whole, path: [] });
  const count = path?.waypoints.length ?? 0;
  for (let index = 0; index < count; index++) {
    const rank = (phase: RunPhase) => PHASE_RANK[phase] ?? WHEN_ORDER.length;
    const entries = [...byIndex.get(index) ?? []].map((entry, order) => ({ entry, order }))
      .sort((a, b) => rank(a.entry.phase) - rank(b.entry.phase) || a.order - b.order).map(({ entry }) => entry);
    const pathOwn = fromPath.get(index) ?? [];
    if (entries.length || pathOwn.length) groups.push({ key: `wp:${index}`, index, entries, path: pathOwn });
  }
  const lost = byIndex.get(undefined);
  if (lost) groups.push({ key: "missing", index: undefined, entries: lost, path: [] });
  return groups;
}

/**
 * focus for a list of entries: after a delete, the next entry, else the one
 * before, else Add; an entry whose editor closes while focus is in it takes
 * focus back. Returns what a delete calls first.
 */
function useEntryFocus(rootRef: RefObject<HTMLElement>, addRef: RefObject<HTMLElement>): (order: readonly string[], id: string) => void {
  const selectedId = useAutoEditorStore((s) => s.selectedRunCommandId);
  const lastOpen = useRef<string | null>(selectedId);
  const afterDelete = useRef<{ entry: string | null } | null>(null);
  useLayoutEffect(() => {
    const previous = lastOpen.current;
    lastOpen.current = selectedId;
    const deleted = afterDelete.current;
    if (deleted) {
      afterDelete.current = null;
      const next = deleted.entry ? rootRef.current?.querySelector<HTMLElement>(`[data-run-entry="${deleted.entry}"]`) : null;
      (next ?? addRef.current?.querySelector<HTMLButtonElement>("button"))?.focus({ preventScroll: true });
      return;
    }
    if (previous && previous !== selectedId && (document.activeElement == null || document.activeElement === document.body)) {
      rootRef.current?.querySelector<HTMLElement>(`[data-run-entry="${previous}"]`)?.focus({ preventScroll: true });
    }
  });
  return (order, id) => {
    const at = order.indexOf(id);
    afterDelete.current = { entry: order[at + 1] ?? order[at - 1] ?? null };
  };
}

/** whether `holder` already has a command other than `entry` with `phase` on `leg`: a stretch holds one of each single phase. */
function takenOn(holder: DriveStep, entry: RunCommand, leg: string | undefined, phase = entry.phase): boolean {
  return (holder.commands ?? []).some((other) => other.id !== entry.id && (other.leg ?? "") === (leg ?? "") && other.phase === phase);
}

/** the legs a drive step's commands name: its path's, or a drive-to step's one leg. */
function useStepPath(step: DriveStep): RunPath | undefined {
  const saved = useProjectStore((s) => step.kind === "composer" ? s.paths[step.composerId] : undefined);
  return useMemo(() => step.kind === "to" ? toRunPath(step) : saved, [step, saved]);
}

/** every drive of the auto, a Check's sides included, in list order: the steps a command can move to. */
function driveSteps(root: SetlistNode): DriveStep[] {
  const out: DriveStep[] = [];
  const visit = (node: SetlistNode) => {
    if (isRunStep(node)) out.push(node);
    else innerNodes(node).forEach(visit);
  };
  visit(root);
  return out;
}

/** the id of the waypoint at `index` of the step's path, giving the path waypoint ids first when it has none. */
function waypointIdAt(step: DriveStep, index: number): string | undefined {
  const read = () => runPath(step, useProjectStore.getState().paths)?.waypoints[index]?.id;
  const known = read();
  if (known) return known;
  if (step.kind === "composer") useAutoEditorStore.getState().ensureWaypointIds(step.composerId);
  return read();
}

/**
 * a new command for the step at waypoint `index`, or on the whole drive for
 * null: after arriving at a waypoint, and while driving on the whole drive.
 * Null when the path has no such waypoint after its start.
 */
function newCommandAt(step: DriveStep, index: number | null, count: number): RunCommand | null {
  if (index === null) return newRunCommand();
  const stretch = stretchAt(index, count);
  const leg = stretch == null ? undefined : waypointIdAt(step, stretch);
  return leg ? { id: nodeId(), phase: "after", commandId: "", leg } : null;
}

/** adds `entry` to the step and opens it with focus in its editor. */
function addCommand(step: DriveStep, entry: RunCommand | null) {
  if (entry) useAutoEditorStore.getState().addRunCommand(step.id, entry);
}

/**
 * moves an entry to another drive step of the auto, with its settings, onto
 * the waypoint runCommandLanding finds there; the item's hint names what the
 * move changes. A path without waypoint ids gets them on the move. A step
 * that already holds one of a single phase there, or with no waypoint after
 * its start for a point part of the way, is disabled with the reason as its hint.
 */
function MoveCommand({ step, entry, name }: { step: DriveStep; entry: RunCommand; name: string }) {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const paths = useProjectStore((s) => s.paths);
  const styles = useStepStyles();
  const describe = useStepDescriber();
  const drives = root ? driveSteps(root as SetlistNode).filter((drive) => drive.id !== step.id) : [];
  if (drives.length === 0 || codeInvalid) return null;
  const from = runPath(step, paths);
  const move = (drive: DriveStep, leg: number | null) => {
    const store = useAutoEditorStore.getState();
    if (leg == null) { store.putRunCommand(drive.id, withLeg(entry, undefined)); return; }
    const id = waypointIdAt(drive, leg);
    if (id) store.putRunCommand(drive.id, withLeg(entry, id));
  };
  const items: MenuItem[] = drives.map((drive) => {
    const landing = runCommandLanding(entry, from, runPath(drive, paths));
    const legId = landing.leg != null ? runPath(drive, paths)?.waypoints[landing.leg]?.id : undefined;
    const number = styles?.byId.get(drive.id)?.number ?? "?";
    // a waypoint without an id yet holds no command.
    const taken = SINGLE_PHASES.has(entry.phase) && (landing.leg == null || legId != null) && takenOn(drive, entry, legId);
    const refused = landing.refused ?? (taken ? `Step ${number} already has ${ONE_OF[entry.phase]} there.` : undefined);
    return {
      label: `Step ${number} · ${describe(drive).summary}`,
      disabled: refused != null,
      hint: refused ?? landing.change,
      onClick: () => move(drive, landing.leg),
    };
  });
  const label = `Move ${name} to another step`;
  return <Menu items={items} align="right" label={label} trigger={(open, toggle) => <IconButton size="sm" variant="ghost"
    aria-label={label} title="Move to another step" aria-haspopup="menu" aria-expanded={open} onClick={toggle}><Icon name="more" size={14} /></IconButton>} />;
}

/** one entry: its name and when it runs, its issue dot, a move to another step and its delete. A press opens its editor under it. */
function RunCommandEntry({ step, entry, position, issues, onDelete, children }: {
  step: DriveStep; entry: RunCommand; position: number; issues: readonly AutoError[]; onDelete: () => void; children?: ReactNode;
}) {
  const measure = useMeasurements();
  const selectedId = useAutoEditorStore((s) => s.selectedRunCommandId);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const words = useRunCommandWords();
  const store = useAutoEditorStore.getState();
  const { name, summary, phrase } = words(step, entry);
  const removeLabel = `Remove ${name} (command ${position})`;
  const open = entry.id === selectedId;
  const own = issues.filter((issue) => issue.runCommand === entry.id);
  const editorId = `run-command-editor-${entry.id}`;
  return <li className="run-cmds__entry" data-testid={`run-command-${entry.id}`}>
    <div className="sidebar-entry-list__item run-cmds__item"
      onMouseEnter={() => { if (entry.leg != null) store.setLegHover({ stepId: step.id, leg: entry.leg }); }}
      onMouseLeave={() => store.setLegHover(null)}>
      <span className="run-cmds__icon" aria-hidden="true"><Icon name="command" size={14} /></span>
      <button type="button" className="sidebar-entry-list__select" data-run-entry={entry.id} title={phrase}
        aria-label={`Edit ${name}`} aria-describedby={`${editorId}-summary`}
        aria-expanded={open} aria-controls={open ? editorId : undefined}
        onClick={() => store.selectRunCommand(open ? null : entry.id, !open)}>
        <span className="sidebar-entry-list__name">{name}</span>
        <span id={`${editorId}-summary`} className="sidebar-entry-list__summary">{summary}</span>
      </button>
      {own.length > 0 && <span className="step__issue" role="img" aria-label={own.map((issue) => measure.text(issue.message)).join(" ")}
        title={own.map((issue) => measure.text(issue.message)).join("\n")} />}
      <MoveCommand step={step} entry={entry} name={name} />
      <IconButton size="sm" variant="ghost" aria-label={removeLabel} title={removeLabel} disabled={codeInvalid}
        onClick={() => {
          onDelete();
          store.setLegHover(null);
          store.removeRunCommand(entry.id);
        }}><Icon name="close" size={14} /></IconButton>
    </div>
    {/* while the code does not parse, the editor stays open to read and takes no edits. */}
    {open && <fieldset id={editorId} className="run-cmds__editor" data-run-editor={entry.id} disabled={codeInvalid}
      aria-label={`${name}, ${summary}`} title={codeInvalid ? DRAFT_HOLD.edit : undefined}
      aria-describedby={codeInvalid ? `${editorId}-hold` : undefined}>{children}</fieldset>}
    {open && codeInvalid && <span id={`${editorId}-hold`} hidden>{DRAFT_HOLD.edit}</span>}
  </li>;
}

/** a command the path itself runs at the waypoint: dimmed, tagged Path, with a way to open the path. */
function PathCommandEntry({ path, command }: { path: PathProject; command: PathCommand }) {
  const name = command.event.name.trim();
  return <li className="run-cmds__entry run-cmds__entry--path" data-testid={`path-command-${command.event.id}`}>
    <div className="sidebar-entry-list__item run-cmds__item" title={`${path.name} runs ${name} in every auto that drives it.`}>
      <span className="run-cmds__icon" aria-hidden="true"><Icon name="command" size={14} /></span>
      <span className="run-cmds__path-text">
        <span className="sidebar-entry-list__name">{name}</span>
        <span className="sidebar-entry-list__summary">{command.when}</span>
      </span>
      <span className="run-cmds__tag">Path</span>
      <IconButton size="sm" variant="ghost" aria-label={`Open ${path.name} to edit ${name}`} title="Open the path"
        onClick={() => openPathFromAuto(path.id)}><Icon name="open" size={14} /></IconButton>
    </div>
  </li>;
}

/** a group's heading: the whole drive's icon, or the waypoint's number on its dot, its name, and an add for it. */
function GroupHead({ step, path, group, title }: { step: DriveStep; path: RunPath | undefined; group: Group; title: string }) {
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const color = useStepStyles()?.byId.get(step.id)?.color;
  const { index } = group;
  const add = index === undefined ? null
    : <IconButton size="sm" variant="ghost" aria-label={index === null ? "add command to the whole drive" : `add command at ${title}`}
      title={index === null ? "Add a command to the whole drive" : `Add a command at ${title}`} disabled={codeInvalid}
      onClick={() => addCommand(step, newCommandAt(step, index, path?.waypoints.length ?? 0))}><Icon name="plus" size={14} /></IconButton>;
  return <div className="run-cmds__group-head">
    {index === null ? <span className="run-cmds__marker" aria-hidden="true"><Icon name="drive" size={14} /></span>
      : index === undefined ? <span className="run-cmds__marker" aria-hidden="true"><Icon name="warning" size={14} /></span>
      : <span className="run-cmds__dot" aria-hidden="true" style={color ? { "--step-color": color } as CSSProperties : undefined}>{index}</span>}
    <h4 className="run-cmds__scope" title={title}>{title}</h4>
    {add}
  </div>;
}

/**
 * the Waypoint commands of one drive step, in its inspector: Whole drive and
 * each waypoint with commands, each with its add, the open entry's editor
 * right under it, and Add to a waypoint at the end. With `waypoint` it lists
 * only that waypoint's commands, as Commands in this auto beside the
 * waypoint's own settings.
 */
export function StepRunCommands({ step, issues, waypoint, bare = false }: {
  step: DriveStep; issues: readonly AutoError[]; waypoint?: number;
  /** the list alone, for a panel section that heads it. */
  bare?: boolean;
}) {
  const auto = useAutoEditorStore((s) => s.auto);
  const selectedId = useAutoEditorStore((s) => s.selectedRunCommandId);
  const focusId = useAutoEditorStore((s) => s.focusRunCommandId);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const saved = useProjectStore((s) => step.kind === "composer" ? s.paths[step.composerId] : undefined);
  const path = useStepPath(step);
  const waypointName = useWaypointName();
  const waypointTitle = useWaypointTitle();
  const rootRef = useRef<HTMLDivElement>(null);
  const addRef = useRef<HTMLSpanElement>(null);
  const onDelete = useEntryFocus(rootRef, addRef);

  // an entry just added, or opened from elsewhere, takes focus in its editor's first control.
  useLayoutEffect(() => {
    if (!focusId || focusId !== selectedId) return;
    const editor = rootRef.current?.querySelector(`[data-run-editor="${focusId}"]`);
    if (!editor) return;
    editor.querySelector<HTMLElement>('[role="combobox"]:not([disabled]), input:not([disabled]), button:not([disabled])')?.focus();
    useAutoEditorStore.getState().clearFocusRunCommand();
  }, [focusId, selectedId]);

  if (!auto) return null;
  const single = waypoint != null;
  const all = groupsOf(step, path);
  const groups = single ? all.filter((group) => group.index === waypoint) : all;
  const count = groups.reduce((sum, group) => sum + group.entries.length, 0);
  const order = groups.flatMap(({ entries }) => entries.map((entry) => entry.id));
  const positions = new Map(order.map((id, index) => [id, index + 1]));
  const titleOf = (group: Group) => group.index === null ? "Whole drive" : group.index === undefined ? "Missing waypoint"
    : path ? waypointTitle(path, group.index) : waypointWord(group.index);
  const waypoints = path?.waypoints.length ?? 0;
  // the start has no way there, so commands start at waypoint 1.
  const addTo: MenuItem[] = path ? path.waypoints.slice(1).map((_, at) => ({
    label: waypointName(path, at + 1),
    onClick: () => addCommand(step, newCommandAt(step, at + 1, waypoints)),
  })) : [];
  const list = (group: Group) => <ul className="run-cmds__list" aria-label={titleOf(group)}>
    {group.entries.map((entry) => <RunCommandEntry key={entry.id} step={step} entry={entry} position={positions.get(entry.id)!} issues={issues}
      onDelete={() => onDelete(order, entry.id)}>
      <RunCommandEditor key={entry.id} step={step} entry={entry}
        issues={issues.filter((issue) => issue.runCommand === entry.id)} />
    </RunCommandEntry>)}
    {saved && group.path.map((command) => <PathCommandEntry key={command.event.id} path={saved} command={command} />)}
  </ul>;
  const body = <div ref={rootRef} data-testid={bare ? "step-run-commands" : undefined} className={`run-cmds run-cmds--step${single ? " run-cmds--waypoint" : ""}`}>
      {count === 0 && groups.every((group) => group.path.length === 0) && <p className="run-cmds__empty" data-testid="step-run-commands-empty">No waypoint commands.</p>}
      {groups.map((group) => single ? <div key={group.key}>{list(group)}</div>
        : <div key={group.key} className="run-cmds__group" data-group={group.key}>
          <GroupHead step={step} path={path} group={group} title={titleOf(group)} />
          {list(group)}
        </div>)}
      <div className="run-cmds__foot">
        <span ref={addRef}>
          {single
            ? <Button size="sm" iconLeft={<Icon name="plus" size={14} />} aria-label="add command at this waypoint" disabled={codeInvalid || waypoints < 2}
              onClick={() => addCommand(step, newCommandAt(step, waypoint, waypoints))}>Add</Button>
            : <>
              {!all.some((group) => group.index === null) && <Button size="sm" iconLeft={<Icon name="plus" size={14} />} disabled={codeInvalid}
                aria-label="add command to the whole drive" title="Add a command to the whole drive"
                onClick={() => addCommand(step, newRunCommand())}>Whole drive</Button>}
              <Menu items={addTo} align="left" label="Add to a waypoint" trigger={(open, toggle) => <Button size="sm"
                iconLeft={<Icon name="plus" size={14} />} disabled={codeInvalid || waypoints < 2} aria-haspopup="menu" aria-expanded={open}
                onClick={toggle}>Add to a waypoint</Button>} />
            </>}
        </span>
      </div>
    </div>;
  if (bare) return body;
  return <InspectorSection title={single ? "Commands in this auto" : "Waypoint commands"} testid="step-run-commands"
    hint={single ? IN_AUTO_HINT : SECTION_HINT}
    right={<span className="path-properties__scope">{count}<span className="step__sr"> command{count === 1 ? "" : "s"}</span></span>}>
    {body}
  </InspectorSection>;
}

/** how many of a drive step's own commands its Waypoint commands list shows. */
export function useStepCommandCount(step: DriveStep): number {
  const path = useStepPath(step);
  return groupsOf(step, path).reduce((sum, group) => sum + group.entries.length, 0);
}

function RunCommandEditor({ step, entry, issues }: { step: DriveStep; entry: RunCommand; issues: readonly AutoError[] }) {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const paths = useProjectStore((s) => s.paths);
  const bindingCommands = useBindingsStore((s) => s.bindings.commands);
  const sensors = useBindingsStore((s) => s.bindings.sensors);
  const codeBlocked = useAutoEditorStore((s) => s.codeBlocked);
  const commands = useMemo(() => Object.values(buildNamedCommandLookup(bindingCommands).byId), [bindingCommands]);
  const waypointName = useWaypointName();
  const name = useNames();
  const measure = useMeasurements();
  const store = useAutoEditorStore.getState();
  const messages = [...new Set(issues.map((issue) => measure.text(issue.message)))];
  const alerts = messages.map((message) => <p key={message} className="isec__error" role="alert">{message}</p>);
  if (!isKnownRunCommand(entry) || !root) return <>{alerts}</>;

  const path = runPath(step, paths);
  const count = path?.waypoints.length ?? 0;
  const put = (next: RunCommand, typing = false) => { if (!codeBlocked) store.putRunCommand(step.id, next, typing); };
  const at = commandWaypoint(entry, path);
  const whole = at === null;
  const single = SINGLE_PHASES.has(entry.phase);
  /** the stored leg, by its end waypoint's id, for waypoint `index`; undefined when none holds it. */
  const legAt = (index: number) => {
    const stretch = stretchAt(index, count);
    return stretch == null ? undefined : path?.waypoints[stretch]?.id ?? `index:${stretch}`;
  };
  const taken = (leg: string | undefined, phase = entry.phase) => takenOn(step, entry, leg, phase);
  const here = whole ? "the whole drive" : at === undefined ? "a missing waypoint" : waypointWord(at).toLowerCase();
  /** writes `next` on the stretch `leg`, an id or the index form of a path still without ids. */
  const putOn = (next: RunCommand, leg: string | undefined) => {
    if (leg == null || !leg.startsWith("index:")) { put(withLeg(next, leg)); return; }
    const id = waypointIdAt(step, Number(leg.slice("index:".length)));
    if (id) put(withLeg(next, id));
  };

  // Waypoint: the whole drive, or one waypoint after the start.
  const wholeBlocked = single && entry.leg != null && taken(undefined);
  const lost = at === undefined;
  const waypointOptions = [
    { value: "", label: "Whole drive", disabled: wholeBlocked, hint: wholeBlocked ? `The whole drive already has ${ONE_OF[entry.phase]}.` : undefined },
    ...(lost ? [{ value: "lost", label: "Missing waypoint", disabled: true, hint: "The path no longer has this waypoint." }] : []),
    ...(path ? path.waypoints.flatMap((_, index) => {
      const leg = legAt(index);
      if (leg == null) return [];
      const blocked = single && leg !== entry.leg && taken(leg);
      return [{ value: `wp:${index}`, label: waypointName(path, index), disabled: blocked,
        hint: blocked ? `${waypointWord(index)} already has ${ONE_OF[entry.phase]}.` : undefined }];
    }) : []),
  ];
  const chooseWaypoint = (value: string) => {
    if (!value) { put(withLeg(entry, undefined)); return; }
    putOn(entry, legAt(Number(value.slice("wp:".length))));
  };
  const hoverWaypoint = (value: string | null) => {
    if (!value || value === "lost") { store.setLegHover(null); return; }
    const leg = legAt(Number(value.slice("wp:".length)));
    store.setLegHover(leg ? { stepId: step.id, leg } : null);
  };

  const commandOptions = [
    { value: "", label: "Pick a command", disabled: true },
    ...(entry.commandId && !commands.some((command) => command.id === entry.commandId)
      ? [{ value: entry.commandId, label: "Missing command", disabled: true }] : []),
    ...commands.map((command) => ({ value: command.id, label: command.label })),
  ];
  // the whole drive's ending entries belong to the step's Ending early rows.
  const whenOptions = WHEN_ORDER.filter((phase) => !whole || phase === entry.phase || !ENDING_PHASES.has(phase)).map((phase) => {
    const label = phase === "before" || phase === "during" || phase === "after" ? whenWords(phase, whole)
      : phase === "at" ? "At" : name(phase === "endWhen" ? "end.until" : phase === "giveUpAfter" ? "end.limit" : "end.fallback");
    const leg = whole ? undefined : entry.leg;
    const blocked = phase !== entry.phase && SINGLE_PHASES.has(phase) && taken(leg, phase);
    return { value: phase, label, disabled: blocked,
      hint: blocked ? `${capital(here)} already has ${ONE_OF[phase]}.` : whole ? WHOLE_HINT[phase] ?? WHEN_HINT[phase] : WHEN_HINT[phase] };
  });
  const choosePhase = (phase: RunPhase) => put(withPhase(entry, phase));

  return <>
    {alerts}
    <InspectorRow label={<>Waypoint<InfoHint text={WAYPOINT_HINT} /></>} stack>
      <Select aria-label="waypoint" value={whole ? "" : lost ? "lost" : `wp:${at}`} onChange={chooseWaypoint} options={waypointOptions}
        onActiveChange={hoverWaypoint} />
    </InspectorRow>
    {COMMAND_PHASES.has(entry.phase) && <InspectorRow label="Command" stack>
      <Select aria-label="command" value={entry.commandId ?? ""} options={commandOptions}
        onChange={(commandId) => put({ ...entry, commandId })} />
    </InspectorRow>}
    <InspectorRow label="When" stack>
      <Select aria-label="when" value={entry.phase} options={whenOptions} onChange={(phase) => choosePhase(phase as RunPhase)} />
    </InspectorRow>
    {entry.phase === "at" && <AtFields entry={entry} onChange={put} sensors={sensors} />}
    {entry.phase === "during" && <WindowFields entry={entry} onChange={put} commands={commands} whole={whole} />}
    {entry.phase === "endWhen" && <div data-row="run-end-until"><InspectorRow label={name("end.until")} stack>
      <EndConditionPicker allowNone={false} sensorId={entry.untilSensor} typed={entry.until}
        ariaLabel={name("end.until")} inputLabel={`${name("end.until")} code name`}
        onChange={({ untilSensor, until, commit }) => {
          const next: RunCommand = { ...entry };
          delete next.untilSensor;
          if (untilSensor) { next.untilSensor = untilSensor; delete next.until; }
          else next.until = until === undefined ? entry.until ?? "" : until ?? "";
          put(next, !commit);
        }} />
    </InspectorRow></div>}
    {entry.phase === "giveUpAfter" && <div data-row="run-end-limit"><InspectorRow label={<>{name("end.limit")}<InfoHint text="Stops the way to the waypoint, or the whole drive, and moves on after this many seconds, even if the robot has not arrived. Code writes it to the millisecond." /></>}>
      <NumberField value={entry.seconds ?? 0} step={0.1} si="s" width={72} ariaLabel={`${name("end.limit")} seconds`}
        onChange={(seconds) => put({ ...entry, seconds: Math.max(0, seconds) })} />
    </InspectorRow></div>}
  </>;
}

/**
 * a while-driving command's window: the share of the way it starts and stops
 * at, and an optional command that runs as it stops.
 */
function WindowFields({ entry, onChange, commands, whole }: {
  entry: RunCommand;
  onChange: (next: RunCommand) => void;
  commands: readonly { id: string; label: string }[];
  whole: boolean;
}) {
  const way = whole ? "the whole drive" : "the way to this waypoint";
  const setBound = (key: "from" | "to", percent: number) => {
    const fraction = Math.min(1, Math.max(0, percent / 100));
    const next: RunCommand = { ...entry };
    if (fraction === (key === "from" ? 0 : 1)) delete next[key]; else next[key] = fraction;
    onChange(next);
  };
  const endOptions = [
    { value: "", label: "Nothing" },
    ...(entry.onEnd && !commands.some((command) => command.id === entry.onEnd)
      ? [{ value: entry.onEnd, label: "Missing command", disabled: true }] : []),
    ...commands.map((command) => ({ value: command.id, label: command.label })),
  ];
  return <>
    <div data-row="run-window" style={{ display: "contents" }}>
      <InspectorRow label={<>From<InfoHint text={`The share of ${way} at which the command starts.`} /></>}>
        <NumberField value={Math.round((entry.from ?? 0) * 100)} step={5} si="%" width={56} ariaLabel="window from"
          onChange={(percent) => setBound("from", percent)} />
      </InspectorRow>
      <InspectorRow label={<>To<InfoHint text={`The share of ${way} at which the command stops. It also stops when the robot arrives, gives up, or ends the way early.`} /></>}>
        <NumberField value={Math.round((entry.to ?? 1) * 100)} step={5} si="%" width={56} ariaLabel="window to"
          onChange={(percent) => setBound("to", percent)} />
      </InspectorRow>
    </div>
    <InspectorRow label={<>When it stops<InfoHint text="A command to run once as this one stops." /></>} stack>
      <Select aria-label="stop command" value={entry.onEnd ?? ""} options={endOptions}
        onChange={(onEnd) => {
          const next: RunCommand = { ...entry };
          if (onEnd) next.onEnd = onEnd; else delete next.onEnd;
          onChange(next);
        }} />
    </InspectorRow>
  </>;
}

/** an at command's moment: part of the way to its waypoint, a match time, or a sensor reading true. */
function AtFields({ entry, onChange, sensors }: {
  entry: RunCommand; onChange: (next: RunCommand, typing?: boolean) => void; sensors: readonly { id: string; label: string }[];
}) {
  const name = useNames();
  const at: RunCondition = entry.at ?? { kind: "sensor", sensorId: "" };
  const value = at.kind === "sensor" ? `sensor:${at.sensorId}` : at.kind;
  const missing = at.kind === "sensor" && at.sensorId !== "" && !sensors.some((sensor) => sensor.id === at.sensorId);
  const options = [
    { value: "progress", label: name("at.progress") },
    { value: "matchTime", label: "Match time" },
    ...(at.kind === "sensor" && !at.sensorId ? [{ value: "sensor:", label: "Pick a sensor", disabled: true }] : []),
    ...(missing ? [{ value, label: "Missing sensor", disabled: true }] : []),
    ...sensors.map((sensor) => ({ value: `sensor:${sensor.id}`, label: sensor.label.trim() || "Unnamed sensor" })),
  ];
  const choose = (next: string) => {
    const condition: RunCondition = next === "progress" ? { kind: "progress", fraction: 0.5 }
      : next === "matchTime" ? { kind: "matchTime", seconds: 10 } : { kind: "sensor", sensorId: next.slice("sensor:".length) };
    const updated: RunCommand = { ...entry, at: condition };
    onChange(updated);
  };
  const percent = at.kind === "progress" ? Math.round(at.fraction * 100) : 0;
  // a drag of the slider is one undo step, released wherever the pointer is, and so
  // is a run of arrow keys while the slider keeps focus.
  const settle = () => useAutoEditorStore.getState().settleTyping();
  const drag = () => {
    settle();
    const release = () => {
      settle();
      window.removeEventListener("pointerup", release);
      window.removeEventListener("pointercancel", release);
    };
    window.addEventListener("pointerup", release);
    window.addEventListener("pointercancel", release);
  };
  return <>
    <InspectorRow label={<>At<InfoHint text={`${name("at.progress")} is a fraction of path distance, along the whole drive, or along the way to the chosen waypoint. A match time counts from the start of the auto. A sensor starts the command once it reads true.`} /></>}>
      <Select aria-label="at" value={value} options={options} onChange={choose} />
    </InspectorRow>
    {at.kind === "progress" && <InspectorRow label={`${percent}% of the way here`} stack>
      <input type="range" min={0} max={100} aria-label="command position" value={percent}
        onChange={(event) => onChange({ ...entry, at: { kind: "progress", fraction: Number(event.target.value) / 100 } }, true)}
        onPointerDown={drag} onBlur={settle}
        style={{ width: "100%", accentColor: "var(--tempo-purple)" }} />
    </InspectorRow>}
    {at.kind === "matchTime" && <InspectorRow label="Match time">
      <NumberField value={at.seconds} step={0.5} si="s" width={72} ariaLabel="match time seconds"
        onChange={(seconds) => onChange({ ...entry, at: { kind: "matchTime", seconds: Math.max(0, seconds) } })} />
    </InspectorRow>}
  </>;
}

