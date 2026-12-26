import { insertAtSlot, moveToSlot, type StepSlot } from "./stepSlots";
import { prunedLayout, type StepLayout } from "./stepCanvasLayout";
import { createQuantizedStore } from "../../units/quantizedStore";
import { record, undo as undoStep, redo as redoStep, type History } from "../../workspace/history";
import {
  addChild,
  findNode,
  findParent,
  indentNode,
  innerNodes,
  isRunStep,
  migrateSetlistTree,
  moveNode,
  moveNodeAfter,
  moveNodeBefore,
  nodeId,
  withFreshIds,
  outdentNode,
  removeNode,
  setLane,
  sideOf,
  toLegacyAutoNode,
  updateNode,
  wrapInGroup,
  type AutoNode,
  type CheckLane,
  type CheckSide,
  type GroupType,
  type RunCommand,
  type RunStep,
  type SetlistGroupType,
  type SetlistNode,
} from "./tree";
import { runCommandStep, runPath, sortRunCommands } from "./runCommands";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { isPathOpen, uid, useEditorStore } from "../paths/pathEditorStore";
import { planFlip } from "./flip";
import { detachToPose, followToPose, linkedToSteps, relinkToPose, toPoseUses, type LinkedPose } from "./toLinks";
import { usePoseStore } from "../poses/poseStore";
import { buildTimeline, type AutoTimeline, type TimelineLookups } from "./playbackTimeline";
import type { PlanResult } from "../../planner/types";
import type { AssumedJoin, RouteConnection } from "./routeSummary";
import { connectionFinder } from "./connectors";
import { useBindingsStore } from "../bindings/bindingsStore";
import { commandEstimates } from "./stepEstimate";
import { autoPreviewAlliance, pathInAlliance } from "../../planner/allianceFrame";

const EMPTY_TIMELINE: AutoTimeline = {
  totalS: 0, drives: [], connectors: [], commands: [], alternates: { drives: [], connectors: [] }, poseAt: () => null, activeLeafAt: () => null,
};
const NO_CONNECTIONS: readonly RouteConnection[] = Object.freeze([]);
const NO_TO_PATHS: ReadonlyMap<string, PathProject> = new Map();

export interface AutoEditorState {
  auto: AutoProject | null;
  selectedNodeId: string | null;
  /** the drive step whose path is edited in place on the field; only startPathEditing sets it. */
  editingStepId: string | null;
  /** select the drive step `stepId` and edit its path in place on the field. */
  startPathEditing: (stepId: string) => void;
  finishPathEditing: () => void;
  /**
   * the side of each Check the preview follows, by the Check's id; a Check
   * not listed follows its Yes side. The timeline, the field and the drives
   * planned after a Check follow the chosen side. Not saved with the auto.
   */
  branchPreview: Readonly<Record<string, CheckLane>>;
  setBranchPreview: (checkId: string, lane: CheckLane) => void;
  dirty: boolean;
  semanticRevision: number;
  /**
   * the plans the preview shows: path plans by path id and connecting-drive
   * plans by connectorKey(). A path with a live plan (setLivePlan) shows that
   * one.
   */
  plans: Map<string, PlanResult>;
  /** what the preview planned for each path a live plan covers, null where it had none; read it through plannedPlan. */
  livePlanned: ReadonlyMap<string, PlanResult | null>;
  /**
   * the path each live plan was made from, as edited and in its own frame,
   * where the editor that pushed the plan gave it. The drives planned beside
   * it (the drive to its start, the one from its end) plan from this in place
   * of the saved path.
   */
  livePaths: ReadonlyMap<string, PathProject>;
  /**
   * the path the preview drives each drive-to step along, by toPathId, in the
   * preview's alliance frame; a step whose start is unknown has none
   * (toStep.ts).
   */
  toPaths: ReadonlyMap<string, PathProject>;
  setToPaths: (paths: ReadonlyMap<string, PathProject>) => void;
  /** the connecting drives the robot inserts before routes that start away from where the robot is. */
  connections: readonly RouteConnection[];
  /** routes that join the previous one only if the unspecified commands between them stay put. */
  assumedJoins: readonly AssumedJoin[];
  timeline: AutoTimeline;
  cursorS: number;
  seekVersion: number;
  playing: boolean;
  /**
   * open the saved auto `id`, with nothing selected and no history. With
   * `resume`, an auto parked by `park` and unchanged since keeps its
   * selection and history instead.
   */
  loadAuto: (id: string, options?: { resume?: boolean }) => void;
  /** the auto saved by `park`, as the workspace held it then. */
  parked: { id: string; saved: AutoProject } | null;
  /** save the open auto and remember it, so a `resume` load keeps its selection and history. Returns its id. */
  park: () => string | null;
  addComposer: (parentId: string, composerId: string) => string | null;
  addSetlist: (parentId: string, setlistId: string) => string | null;
  addCommand: (parentId: string, commandId: string, estDurationS?: number) => string | null;
  addWait: (parentId: string, seconds: number) => string | null;
  addGroup: (parentId: string, type: SetlistGroupType) => string | null;
  /**
   * add a step next to the open one: at the end of the auto when nothing is
   * open, at the end of an open group, right after an open step in its group,
   * or right after an open step on a Check's side, on that side. One undo
   * step. Returns the new step's id.
   */
  insertStep: (node: SetlistNode, anchorId: string | null) => string | null;
  /** add a step at `slot`, with the step canvas's offsets `layout` when given. One undo step. Returns the new step's id. */
  placeStep: (node: SetlistNode, slot: StepSlot, layout?: StepLayout) => string | null;
  /**
   * move step `id` to `slot`, or leave it where it runs for null, and store
   * the step canvas's offsets `layout`. One undo step either way.
   */
  moveStep: (id: string, slot: StepSlot | null, layout?: StepLayout) => boolean;
  /** store the step canvas's offsets; undefined goes back to the step graph's arrangement. One undo step. */
  setStepLayout: (layout: StepLayout | undefined) => boolean;
  /** generic action for the typed Setlist UI. */
  addNode: (parentId: string, node: SetlistNode | AutoNode) => boolean;
  wrap: (nodeId: string, type: SetlistGroupType | GroupType) => boolean;
  setGroupType: (nodeId: string, type: SetlistGroupType | GroupType) => boolean;
  /** `typing` edits of one step in a row, such as the moves of a drag, are one undo step (settleTyping ends the run). */
  updateTyped: (nodeId: string, patch: Partial<SetlistNode>, typing?: boolean) => boolean;
  /** alias accepting the legacy leaf shape alongside SetlistNode. */
  updateLeaf: (nodeId: string, patch: Partial<SetlistNode> | Partial<AutoNode>) => boolean;
  move: (nodeId: string, dir: -1 | 1) => boolean;
  reorderNear: (nodeId: string, targetId: string, position: "before" | "after") => boolean;
  /**
   * make a child of a deadline group its leader by moving it first. Every other
   * move keeps a deadline group's leader in place.
   */
  setLeader: (groupId: string, childId: string) => boolean;
  indent: (nodeId: string) => boolean;
  outdent: (nodeId: string) => boolean;
  removeNodeAt: (nodeId: string) => boolean;
  /** copy a step (with fresh ids for it and everything inside) right after itself and select the copy. One undo step. */
  duplicateStep: (nodeId: string) => string | null;
  /**
   * select a step, or none for null. An open waypoint command closes unless it
   * is the selected step's own. Another step ends the path editing in place.
   */
  selectNode: (id: string | null) => void;
  /** a step just added: open it and move focus into its first control. */
  focusStepId: string | null;
  openNewStep: (id: string) => void;
  clearFocusStep: () => void;
  /** row hovered in the outline or drive hovered on the canvas; the other side lights up. */
  hoverNodeId: string | null;
  setHover: (id: string | null) => void;
  /**
   * the step whose row has keyboard focus in the outline. The field lights it
   * as it lights a hovered step, whatever the pointer does, so a drive's
   * number stays reachable from the keyboard.
   */
  focusedNodeId: string | null;
  setFocusedNode: (id: string | null) => void;
  setAutoField: (patch: Partial<AutoProject>) => void;
  /**
   * flip the drive steps under a node left/right, or the whole auto for null.
   * Returns how many steps changed path, or the mirror's error message. A
   * flip back from a mirrored copy that no longer mirrors its original
   * exactly changes nothing and returns those copies, unless
   * `leaveChangedCopies`.
   */
  flip: (nodeId: string | null, options?: { leaveChangedCopies?: boolean }) =>
    { flipped: number } | { error: string } | { changedCopies: readonly ChangedCopy[] };
  save: () => void;
  /** what the preview planned for `pathId`; under a live plan, it waits until the live plan is cleared. */
  setPlan: (pathId: string, plan: PlanResult | null) => void;
  /**
   * a preview pass's results, applied in order as the matching setPlan and
   * setPlaying(false) calls apply them, and committed at once: one store
   * change and one timeline rebuild.
   */
  setPlans: (writes: readonly PlanWrite[]) => void;
  /**
   * show `plan` for the path `pathId`, edited and not yet saved, in place of
   * the planned one, or the planned one again for null. The plan is in the
   * preview's alliance frame (planInAlliance). The timeline follows it. The
   * Autos page drops live plans when its preview frame changes, and loading
   * an auto afresh drops them too; the editor that pushed one pushes again.
   * `path` is the path the plan was made from (livePaths).
   */
  setLivePlan: (pathId: string, plan: PlanResult | null, path?: PathProject | null) => void;
  setConnections: (connections: readonly RouteConnection[], assumedJoins?: readonly AssumedJoin[]) => void;
  setCursorS: (s: number) => void;
  setPlaying: (b: boolean) => void;
  rebuildTimeline: () => void;
  past: AutoProject[];
  future: AutoProject[];
  /** step the document back; nothing while `codeBlocked`. */
  undo: () => void;
  /** step the document forward; nothing while `codeBlocked`. */
  redo: () => void;
  /** replace the whole document (the code editor parsed a new one). One undo step. */
  replaceAuto: (next: AutoProject) => void;
  /**
   * the saved waypoint `id` is about to change: an auto with a drive-to step
   * linked to it takes an undo step, and one waypoint's changes in a row,
   * such as the moves of a drag, are one step (settleTyping ends the run).
   */
  recordPoseChange: (id: string) => void;
  /** a saved waypoint moved or turned: the drive-to steps linked to it follow. */
  applyPose: (pose: LinkedPose) => void;
  /** a saved waypoint is gone or is a landmark now: the drive-to steps linked to it keep their position and heading. */
  clearPose: (poseId: string) => void;
  /** a saved waypoint is back: the drive-to steps `stepIds` that were linked to it are linked again. */
  relinkPose: (pose: LinkedPose, stepIds: readonly string[]) => void;
  /** true while the code buffer waits to parse or does not parse. Every edit but the code's own does nothing
   *  then, since it would emit the code again over the user's text. */
  codeBlocked: boolean;
  /** true while the code buffer does not parse, and so `codeBlocked` too. The editor shows the hold only
   *  then, so nothing changes look through the debounce before each parse. */
  codeInvalid: boolean;
  /** `invalid` is `blocked` unless given. */
  setCodeBlocked: (blocked: boolean, invalid?: boolean) => void;
  /** put `step` in lane `lane` of the Check `checkId`, or empty the lane for null. One undo step. */
  setCheckLane: (checkId: string, lane: CheckLane, step: CheckSide | null) => boolean;
  /** the run command open in the selected step's Waypoint commands; it always belongs to the selected step. */
  selectedRunCommandId: string | null;
  /**
   * open a run command and select the step that holds it, or close the open
   * one for null; `focus` moves focus into its editor.
   */
  selectRunCommand: (id: string | null, focus?: boolean) => void;
  /** a run command just added or opened from elsewhere, whose editor takes focus once it shows. */
  focusRunCommandId: string | null;
  clearFocusRunCommand: () => void;
  /** a leg a leg picker points at: the field lights it on the drive step `stepId`. */
  legHover: { stepId: string; leg: string } | null;
  setLegHover: (hover: { stepId: string; leg: string } | null) => void;
  /** end a run of edits that `typing` joins into one undo step, such as a slider's drag. */
  settleTyping: () => void;
  /** add a command to the run the drive step `stepId` makes, select the step and open the command. Returns its id. */
  addRunCommand: (stepId: string, command: RunCommand) => string | null;
  /**
   * replace a run command with `next`, on the drive step `stepId`, which may be another step than the one holding it.
   * The open command moved to another step takes the selection with it.
   * `typing` edits of one command in a row, such as the keystrokes of a code name, are one undo step.
   */
  putRunCommand: (stepId: string, next: RunCommand, typing?: boolean) => boolean;
  removeRunCommand: (id: string) => boolean;
  /**
   * give the path `pathId` an id on every waypoint, so a leg can be stored by
   * its end waypoint: the workspace's ensureWaypointIds, which the path editor
   * loads through too. Nothing while `codeBlocked`.
   */
  ensureWaypointIds: (pathId: string) => void;
}

type Root = Extract<SetlistNode, { kind: "group" }>;

/** one change a preview pass makes to what the auto shows (setPlans). */
export type PlanWrite =
  | { kind: "plan"; key: string; plan: PlanResult | null }
  /** clear every plan whose key `drop` names. */
  | { kind: "dropPlans"; drop: (key: string) => boolean }
  | { kind: "stop" };

/** a mirrored copy a flip would point steps away from, by name, with the original they would drive instead. */
export interface ChangedCopy { copy: string; original: string }

export const useAutoEditorStore = createQuantizedStore<AutoEditorState>(["auto", "past", "future", "parked"], (set, get) => {
  // the edit that typing continues: the next edit with the same key joins its undo step.
  let typing: string | null = null;
  // the open waypoint command closes once its command is gone from `root`:
  // deleted with its step, undone, or edited out in the code. One that is now
  // on another step, after an undo or redo of a move, takes the selection to
  // that step, as a move does. Otherwise the selection clears once its step
  // is gone.
  const closedCommand = { selectedRunCommandId: null, focusRunCommandId: null, legHover: null } as const;
  const selectionIn = (root: SetlistNode): Partial<AutoEditorState> => {
    const { selectedRunCommandId: id, selectedNodeId: stepId, editingStepId, branchPreview } = get();
    const holder = id != null ? runCommandStep(root, id) : null;
    if (holder && holder.id !== stepId) return { selectedNodeId: holder.id, editingStepId: null };
    const gone = Object.keys(branchPreview).filter((checkId) => findNode(root, checkId)?.kind !== "check");
    return {
      ...(gone.length > 0 ? { branchPreview: Object.fromEntries(Object.entries(branchPreview).filter(([checkId]) => !gone.includes(checkId))) } : {}),
      ...(editingStepId != null && findNode(root, editingStepId)?.kind !== "composer" ? { editingStepId: null } : {}),
      ...(stepId != null && findNode(root, stepId) == null ? { selectedNodeId: null } : {}),
      ...(id != null && !holder ? closedCommand : {}),
    };
  };
  const applyRoot = (
    transform: (root: Root) => SetlistNode,
    preserveDeadlineLeaders = false,
    typingKey: string | null = null,
    layout?: StepLayout,
  ): boolean => {
    const state = get();
    if (!state.auto || state.codeBlocked) return false;
    const before = state.auto.root;
    const candidate = transform(before);
    if (sameTree(before, candidate)) return false;
    const migrated = migrateSetlistTree(candidate);
    if (!migrated.root || migrated.root.kind !== "group") return false;
    if (preserveDeadlineLeaders && !deadlineLeadersPreserved(before, migrated.root)) return false;
    const semanticRevision = state.semanticRevision + 1;
    const joins = typingKey != null && typingKey === typing && state.past.length > 0;
    typing = typingKey;
    const stepLayout = prunedLayout(layout ?? state.auto.stepLayout, migrated.root);
    const { stepLayout: _previous, ...auto } = state.auto;
    set({
      auto: { ...auto, root: migrated.root, semanticRevision, ...(stepLayout ? { stepLayout } : {}) },
      semanticRevision,
      dirty: true,
      ...(joins ? {} : record({ past: state.past, future: state.future }, state.auto)),
      ...selectionIn(migrated.root),
    });
    get().rebuildTimeline();
    return true;
  };
  // a flip reads paths from the workspace, so the path open in the path
  // editor (a drive step's path edited in place) writes its edits that wait
  // for the autosave first.
  const savePendingPath = () => {
    const editor = useEditorStore.getState();
    if (editor.dirty && isPathOpen(editor)) editor.saveProject();
  };
  // mirrored copies made by flips in the open auto's history. Undoing a flip
  // removes a copy nothing uses any more, unless it was edited since it was
  // made; redo brings it back.
  const flipCopies = new Map<string, PathProject>();
  const reconcileFlipCopies = () => {
    if (flipCopies.size === 0) return;
    savePendingPath();
    const state = get();
    const projects = useProjectStore.getState();
    const used = new Set<string>();
    const collect = (node: SetlistNode) => {
      if (node.kind === "composer") used.add(node.composerId);
      else innerNodes(node).forEach(collect);
    };
    if (state.auto) collect(state.auto.root);
    for (const other of Object.values(projects.autos)) if (other.id !== state.auto?.id) collect(other.root);
    for (const [id, copy] of flipCopies) {
      const current = projects.paths[id];
      if (!used.has(id) && current && JSON.stringify(current) === JSON.stringify(copy)) projects.deletePath(id);
      else if (used.has(id) && !current) projects.addPath(copy);
    }
  };
  // true while an undo or redo writes its steps' positions back to the saved
  // waypoints they follow, so those writes record no step of their own.
  let syncingPoses = false;
  const syncPoses = (root: SetlistNode) => {
    syncingPoses = true;
    try {
      for (const step of linkedToSteps(root)) {
        const pose = usePoseStore.getState().poses[step.poseId!];
        if (pose?.kind !== "waypoint" || (pose.x === step.x && pose.y === step.y && pose.headingRad === step.headingRad)) continue;
        usePoseStore.getState().updatePose(pose.id, { x: step.x, y: step.y, headingRad: step.headingRad });
      }
    } finally { syncingPoses = false; }
  };
  // a saved waypoint's change reaches the open auto outside its own edits: no undo step, and it stands while the code holds edits.
  const followPoses = (root: Root) => {
    const state = get();
    if (!state.auto || root === state.auto.root) return;
    const semanticRevision = state.semanticRevision + 1;
    set({ auto: { ...state.auto, root, semanticRevision }, semanticRevision, dirty: true });
    get().rebuildTimeline();
  };
  const restore = (step: (h: History<AutoProject>, cur: AutoProject) => { state: AutoProject; history: History<AutoProject> } | null) => {
    const s = get();
    if (!s.auto || s.codeBlocked) return;
    typing = null;
    const r = step({ past: s.past, future: s.future }, s.auto);
    if (!r) return;
    const semanticRevision = s.semanticRevision + 1;
    set({ auto: { ...r.state, semanticRevision }, semanticRevision, dirty: true, past: r.history.past, future: r.history.future,
      ...selectionIn(r.state.root) });
    // a step linked to a saved waypoint puts the waypoint back where the step was, as the path editor's undo does.
    syncPoses(r.state.root);
    reconcileFlipCopies();
    get().rebuildTimeline();
  };

  const add = (parentId: string, node: SetlistNode): string | null =>
    applyRoot((root) => addChild(root, parentId, node), true) ? node.id : null;

  // a run's commands are kept in the order code writes them, so reading the code back changes nothing.
  const withCommands = (root: Root, stepId: string, commands: readonly RunCommand[]): Root => {
    const step = runStepAt(root, stepId);
    if (!step) return root;
    const sorted = sortRunCommands(commands, runPath(step, useProjectStore.getState().paths));
    const patch: Partial<SetlistNode> = sorted.length > 0 ? { commands: sorted } : { commands: undefined };
    const next = updateNode(root as SetlistNode, stepId, patch) as Root;
    return sorted.length > 0 ? next : stripEmptyCommands(next, stepId);
  };
  const withRunCommands = (stepId: string, commands: readonly RunCommand[]): boolean =>
    applyRoot((root) => withCommands(root, stepId, commands));
  const removeRunCommandFrom = (root: Root, stepId: string, id: string): Root => {
    const step = runStepAt(root, stepId);
    if (!step) return root;
    return withCommands(root, stepId, (step.commands ?? []).filter((entry) => entry.id !== id));
  };

  return {
    auto: null,
    selectedNodeId: null,
    editingStepId: null,
    branchPreview: {},
    setBranchPreview: (checkId, lane) => {
      const state = get();
      const check = state.auto ? findNode(state.auto.root as SetlistNode, checkId) : null;
      if (check?.kind !== "check" || (state.branchPreview[checkId] ?? "yes") === lane) return;
      const branchPreview = { ...state.branchPreview, [checkId]: lane };
      set({ branchPreview, timeline: timelineOf(state.auto, state.plans, state.connections, branchPreview, state.toPaths) });
    },
    dirty: false,
    semanticRevision: 0,
    plans: new Map(),
    livePlanned: new Map(),
    livePaths: new Map(),
    toPaths: NO_TO_PATHS,
    setToPaths: (toPaths) => {
      const held = get().toPaths;
      if (held.size === toPaths.size && [...toPaths].every(([id, path]) => JSON.stringify(held.get(id)) === JSON.stringify(path))) return;
      set({ toPaths });
      get().rebuildTimeline();
    },
    connections: NO_CONNECTIONS,
    assumedJoins: [],
    timeline: EMPTY_TIMELINE,
    cursorS: 0,
    seekVersion: 0,
    playing: false,
    past: [],
    future: [],
    undo: () => restore(undoStep),
    redo: () => restore(redoStep),
    replaceAuto: (next) => {
      const state = get();
      if (!state.auto || next.id !== state.auto.id) return;
      typing = null;
      const semanticRevision = state.semanticRevision + 1;
      set({
        auto: { ...next, semanticRevision }, semanticRevision, dirty: true,
        ...record({ past: state.past, future: state.future }, state.auto),
        ...selectionIn(next.root),
      });
      get().rebuildTimeline();
    },
    recordPoseChange: (id) => {
      const state = get();
      if (syncingPoses || !state.auto || toPoseUses(state.auto.root, id) === 0) return;
      const key = `pose:${id}`;
      if (key === typing && state.past.length > 0) return;
      typing = key;
      set(record({ past: state.past, future: state.future }, state.auto));
    },
    applyPose: (pose) => {
      const auto = get().auto;
      if (auto) followPoses(followToPose(auto.root, pose));
    },
    clearPose: (poseId) => {
      const auto = get().auto;
      if (auto) followPoses(detachToPose(auto.root, poseId));
    },
    relinkPose: (pose, stepIds) => {
      const auto = get().auto;
      if (auto) followPoses(relinkToPose(auto.root, stepIds, pose));
    },
    codeBlocked: false,
    codeInvalid: false,
    setCodeBlocked: (codeBlocked, codeInvalid = codeBlocked) => set((s) =>
      s.codeBlocked === codeBlocked && s.codeInvalid === codeInvalid ? s : { codeBlocked, codeInvalid }),
    setCheckLane: (checkId, lane, step) => applyRoot((root) => setLane(root, checkId, lane, step) as Root, true),
    selectedRunCommandId: null,
    selectRunCommand: (selectedRunCommandId, focus = false) => {
      const root = get().auto?.root;
      const holder = root && selectedRunCommandId ? runCommandStep(root, selectedRunCommandId) : null;
      if (selectedRunCommandId != null && !holder) return;
      const path = useEditorStore.getState();
      if (focus && holder && path.screen.view === "auto") {
        path.select(null); path.selectRot(null); path.selectZone(null); path.selectHook(null);
      }
      set({ ...(holder ? { selectedNodeId: holder.id } : {}), selectedRunCommandId, focusRunCommandId: focus ? selectedRunCommandId : null,
        ...(selectedRunCommandId == null ? { legHover: null } : {}) });
    },
    focusRunCommandId: null,
    clearFocusRunCommand: () => set({ focusRunCommandId: null }),
    legHover: null,
    setLegHover: (legHover) => set((s) => s.legHover?.stepId === legHover?.stepId && s.legHover?.leg === legHover?.leg ? s : { legHover }),
    settleTyping: () => { typing = null; },
    addRunCommand: (stepId, command) => {
      const step = get().auto ? runStepAt(get().auto!.root, stepId) : null;
      if (!step) return null;
      if (!withRunCommands(stepId, [...(step.commands ?? []), command])) return null;
      set({ selectedNodeId: stepId, selectedRunCommandId: command.id, focusRunCommandId: command.id });
      return command.id;
    },
    putRunCommand: (stepId, next, typed = false) => {
      const root = get().auto?.root;
      const target = root ? runStepAt(root, stepId) : null;
      if (!root || !target) return false;
      const holder = runCommandStep(root, next.id);
      if (holder && holder.id !== stepId) {
        const moved = removeRunCommandFrom(root, holder.id, next.id);
        const changed = applyRoot(() => withCommands(moved, stepId, [...(target.commands ?? []), next]));
        if (changed && get().selectedRunCommandId === next.id) set({ selectedNodeId: stepId, focusRunCommandId: next.id });
        return changed;
      }
      // a command moved to another scope is the newest there, so it goes last in its scope.
      const current = (target.commands ?? []).find((entry) => entry.id === next.id);
      const others = (target.commands ?? []).filter((entry) => entry.id !== next.id);
      const commands = current && (current.leg ?? null) === (next.leg ?? null)
        ? (target.commands ?? []).map((entry) => entry.id === next.id ? next : entry)
        : [...others, next];
      return applyRoot((root) => withCommands(root, stepId, commands), false, typed ? `run:${next.id}` : null);
    },
    removeRunCommand: (id) => {
      const root = get().auto?.root;
      const holder = root ? runCommandStep(root, id) : null;
      if (!root || !holder) return false;
      const changed = applyRoot(() => removeRunCommandFrom(root, holder.id, id));
      if (changed && get().selectedRunCommandId === id) set({ selectedRunCommandId: null });
      return changed;
    },
    ensureWaypointIds: (pathId) => {
      if (get().codeBlocked) return;
      useProjectStore.getState().ensureWaypointIds(pathId);
    },

    parked: null,
    park: () => {
      const auto = get().auto;
      if (!auto) return null;
      get().save();
      const saved = useProjectStore.getState().autos[auto.id];
      set({ parked: saved ? { id: auto.id, saved } : null });
      return auto.id;
    },
    loadAuto: (id, options) => {
      const auto = useProjectStore.getState().autos[id];
      if (!auto) return;
      typing = null;
      const held = get();
      // the workspace still holds what `park` saved, so the editor's copy, selection and history are current.
      if (options?.resume && held.parked?.id === id && held.parked.saved === auto && held.auto?.id === id) {
        set({ dirty: false, hoverNodeId: null, focusedNodeId: null, legHover: null, focusStepId: null, focusRunCommandId: null, playing: false });
        return;
      }
      // a flip's copies belong to the history this load starts over.
      flipCopies.clear();
      // a live plan belongs to the auto a path was edited beside; the next auto shows what was planned.
      const plans = new Map(held.plans);
      for (const [pathId, planned] of held.livePlanned) {
        if (planned) plans.set(pathId, planned);
        else plans.delete(pathId);
      }
      set({
        parked: null,
        plans,
        livePlanned: new Map(),
        livePaths: new Map(),
        auto: structuredClone(auto),
        selectedNodeId: null,
        editingStepId: null,
        branchPreview: {},
        playing: false,
        cursorS: 0,
        selectedRunCommandId: null,
        focusRunCommandId: null,
        legHover: null,
        dirty: false,
        semanticRevision: auto.semanticRevision ?? 0,
        connections: NO_CONNECTIONS,
        toPaths: NO_TO_PATHS,
        assumedJoins: [],
        past: [],
        future: [],
      });
      get().rebuildTimeline();
    },
    addComposer: (parentId, composerId) => add(parentId, { kind: "composer", id: nodeId(), composerId }),
    addSetlist: (parentId, setlistId) => add(parentId, { kind: "setlist", id: nodeId(), setlistId }),
    addCommand: (parentId, commandId, estDurationS) => add(parentId, {
      kind: "command", id: nodeId(), commandId, ...(estDurationS === undefined ? {} : { estDurationS }),
    }),
    addWait: (parentId, seconds) => add(parentId, { kind: "wait", id: nodeId(), seconds }),
    addGroup: (parentId, type) => add(parentId, { kind: "group", id: nodeId(), type, children: [] }),
    insertStep: (node, anchorId) => {
      const root = get().auto?.root;
      if (!root) return null;
      const anchor = anchorId ? findNode(root as SetlistNode, anchorId) : null;
      // a step that is a Check's whole side becomes the first of the side's steps.
      const holder = anchor ? findParent(root as SetlistNode, anchor.id) : null;
      if (anchor && holder?.kind === "check") {
        const lane = holder.yes?.id === anchor.id ? "yes" : "no";
        return applyRoot((current) => setLane(current, holder.id, lane, sideOf([anchor, node])) as Root, true) ? node.id : null;
      }
      if (!anchor || anchor.kind === "group") return add(anchor?.id ?? root.id, node);
      const parent = findParent(root as SetlistNode, anchor.id);
      if (!parent) return add(root.id, node);
      return applyRoot((current) => moveNodeAfter(addChild(current, parent.id, node), node.id, anchor.id), true) ? node.id : null;
    },
    placeStep: (node, slot, layout) =>
      applyRoot((root) => insertAtSlot(root, node, slot), true, null, layout) ? node.id : null,
    moveStep: (id, slot, layout) => {
      if (slot && applyRoot((root) => moveToSlot(root, id, slot), true, null, layout)) return true;
      return layout ? get().setStepLayout(layout) : false;
    },
    setStepLayout: (layout) => {
      const state = get();
      if (!state.auto || state.codeBlocked) return false;
      const next = prunedLayout(layout, state.auto.root);
      if (JSON.stringify(next) === JSON.stringify(state.auto.stepLayout)) return false;
      typing = null;
      const { stepLayout: _previous, ...auto } = state.auto;
      // offsets are not part of what the auto runs, so the code's revision stays.
      set({ auto: { ...auto, ...(next ? { stepLayout: next } : {}) }, dirty: true,
        ...record({ past: state.past, future: state.future }, state.auto) });
      return true;
    },
    addNode: (parentId, node) => {
      const migrated = migrateSetlistTree(node);
      return migrated.root ? applyRoot((root) => addChild(root, parentId, migrated.root!), true) : false;
    },
    wrap: (id, type) => applyRoot((root) => wrapInGroup(root, id, currentGroupType(type)), true),
    setGroupType: (id, type) => get().updateTyped(
      id, { kind: "group", type: currentGroupType(type) } as Partial<SetlistNode>,
    ),
    updateTyped: (id, patch, typed = false) => applyRoot((root) => updateTypedNode(root, id, patch), false, typed ? `step:${id}` : null),
    updateLeaf: (id, patch) => {
      const root = get().auto?.root;
      const current = root ? findNode(root, id) : null;
      return current ? get().updateTyped(id, currentPatch(current, patch)) : false;
    },
    move: (id, direction) => applyRoot((root) => moveNode(root, id, direction), true),
    reorderNear: (id, targetId, position) => applyRoot(
      (root) => position === "after" ? moveNodeAfter(root, id, targetId) : moveNodeBefore(root, id, targetId),
      true,
    ),
    setLeader: (groupId, childId) => {
      const root = get().auto?.root;
      const group = root ? findNode(root, groupId) : null;
      if (group?.kind !== "group" || group.type !== "deadline") return false;
      const leader = group.children[0];
      if (!leader || leader.id === childId || !group.children.some((child) => child.id === childId)) return false;
      return applyRoot((current) => moveNodeBefore(current, childId, leader.id));
    },
    indent: (id) => applyRoot((root) => indentNode(root, id), true),
    outdent: (id) => applyRoot((root) => outdentNode(root, id), true),
    duplicateStep: (id) => {
      const root = get().auto?.root;
      const node = root ? findNode(root as SetlistNode, id) : null;
      if (!node) return null;
      const copy = withFreshIds(node);
      const parent = findParent(root as SetlistNode, id);
      if (!parent) return null;
      // a step that is a Check's whole side and its copy become the side's steps.
      const copied = parent.kind === "check"
        ? applyRoot((current) => setLane(current, parent.id, parent.yes?.id === id ? "yes" : "no", sideOf([node, copy])) as Root, true)
        : applyRoot((current) => moveNodeAfter(addChild(current, parent.id, copy), copy.id, id), true);
      if (!copied) return null;
      get().selectNode(copy.id);
      return copy.id;
    },
    removeNodeAt: (id) => {
      const changed = applyRoot((root) => removeNode(root, id));
      if (changed && get().selectedNodeId === id) set({ selectedNodeId: null });
      return changed;
    },
    selectNode: (selectedNodeId) => set((s) => {
      const open = s.selectedRunCommandId && s.auto ? runCommandStep(s.auto.root, s.selectedRunCommandId)?.id ?? null : null;
      const selection = { selectedNodeId, editingStepId: s.editingStepId != null && s.editingStepId === selectedNodeId ? s.editingStepId : null };
      return s.selectedRunCommandId != null && open !== selectedNodeId ? { ...selection, ...closedCommand } : selection;
    }),
    startPathEditing: (stepId) => {
      const node = get().auto ? findNode(get().auto!.root as SetlistNode, stepId) : null;
      if (node?.kind !== "composer") return;
      get().selectNode(stepId);
      set({ editingStepId: stepId });
    },
    finishPathEditing: () => set({ editingStepId: null }),
    focusStepId: null,
    openNewStep: (id) => set({ selectedNodeId: id, focusStepId: id }),
    clearFocusStep: () => set({ focusStepId: null }),
    hoverNodeId: null,
    setHover: (hoverNodeId) => set((s) => (s.hoverNodeId === hoverNodeId ? s : { hoverNodeId })),
    focusedNodeId: null,
    setFocusedNode: (focusedNodeId) => set((s) => (s.focusedNodeId === focusedNodeId ? s : { focusedNodeId })),
    setAutoField: (patch) => {
      const state = get();
      if (!state.auto || state.codeBlocked) return;
      typing = null;
      const semanticRevision = state.semanticRevision + 1;
      set({
        auto: { ...state.auto, ...patch, semanticRevision }, semanticRevision, dirty: true,
        ...record({ past: state.past, future: state.future }, state.auto),
      });
    },
    flip: (nodeId, options) => {
      const state = get();
      if (!state.auto || state.codeBlocked) return { flipped: 0 };
      savePendingPath();
      const projects = useProjectStore.getState();
      let result;
      try {
        result = planFlip({
          root: state.auto.root, paths: projects.paths, pack: selectActivePack(usePackStore.getState()), now: Date.now(), newId: () => uid("path"),
        }, nodeId);
      } catch (error) {
        return { error: error instanceof Error ? error.message : String(error) };
      }
      if (result.flipped === 0) return { flipped: 0 };
      if (result.changedCopies.length > 0 && !options?.leaveChangedCopies) {
        return { changedCopies: result.changedCopies.map((id) => {
          const copy = projects.paths[id];
          return { copy: copy.name, original: projects.paths[copy.mirrorOf!].name };
        }) };
      }
      typing = null;
      for (const path of result.created) { projects.addPath(path); flipCopies.set(path.id, useProjectStore.getState().paths[path.id]); }
      for (const path of result.withIds) projects.updatePath(path.id, { waypoints: path.waypoints });
      const semanticRevision = state.semanticRevision + 1;
      set({
        auto: { ...state.auto, root: result.root, semanticRevision },
        semanticRevision, dirty: true,
        ...record({ past: state.past, future: state.future }, state.auto),
      });
      get().rebuildTimeline();
      return { flipped: result.flipped };
    },
    save: () => {
      const auto = get().auto;
      if (!auto) return;
      useProjectStore.getState().updateAuto(auto.id, {
        root: auto.root,
        semanticRevision: get().semanticRevision,
        startPose: auto.startPose,
        resetOdometry: auto.resetOdometry,
        name: auto.name,
        codeName: auto.codeName,
        origin: auto.origin,
        avoidZones: auto.avoidZones,
        disableZones: auto.disableZones,
        stepLayout: auto.stepLayout,
      });
      set({ dirty: false });
    },
    setPlan: (pathId, plan) => {
      const { livePlanned } = get();
      if (livePlanned.has(pathId)) {
        set({ livePlanned: new Map(livePlanned).set(pathId, plan) });
        return;
      }
      const plans = new Map(get().plans);
      if (plan) plans.set(pathId, plan);
      else plans.delete(pathId);
      set({ plans });
      get().rebuildTimeline();
    },
    setLivePlan: (pathId, plan, path) => {
      const { plans: shown, livePlanned: held, livePaths: heldPaths } = get();
      if (!plan && !held.has(pathId)) return;
      const plans = new Map(shown), livePlanned = new Map(held), livePaths = new Map(heldPaths);
      if (plan) {
        if (!livePlanned.has(pathId)) livePlanned.set(pathId, shown.get(pathId) ?? null);
        plans.set(pathId, plan);
        if (path) livePaths.set(pathId, path);
        else livePaths.delete(pathId);
      } else {
        const planned = livePlanned.get(pathId);
        livePlanned.delete(pathId);
        livePaths.delete(pathId);
        if (planned) plans.set(pathId, planned);
        else plans.delete(pathId);
      }
      set({ plans, livePlanned, livePaths });
      get().rebuildTimeline();
    },
    setPlans: (writes) => {
      const state = get();
      let plans = state.plans, livePlanned = state.livePlanned;
      let playing = state.playing, changed = false, planned = false;
      const putPlan = (key: string, plan: PlanResult | null) => {
        if (livePlanned.has(key)) {
          if (livePlanned.get(key) === plan) return;
          livePlanned = new Map(livePlanned).set(key, plan);
          changed = true;
          return;
        }
        if (plan ? plans.get(key) === plan : !plans.has(key)) return;
        if (plans === state.plans) plans = new Map(plans);
        if (plan) plans.set(key, plan);
        else plans.delete(key);
        changed = planned = true;
      };
      for (const write of writes) {
        if (write.kind === "plan") putPlan(write.key, write.plan);
        else if (write.kind === "dropPlans") { for (const key of [...plans.keys()]) if (write.drop(key)) putPlan(key, null); }
        else if (playing) { playing = false; changed = true; }
      }
      if (!changed) return;
      set({ plans, livePlanned, playing,
        ...(planned ? { timeline: timelineOf(state.auto, plans, state.connections, state.branchPreview, state.toPaths) } : {}) });
    },
    setConnections: (connections, assumedJoins = []) => {
      if (JSON.stringify(assumedJoins) !== JSON.stringify(get().assumedJoins)) set({ assumedJoins });
      if (JSON.stringify(connections) === JSON.stringify(get().connections)) return;
      set({ connections });
      get().rebuildTimeline();
    },
    setCursorS: (cursorS) => set((s) => ({ cursorS, seekVersion: s.seekVersion + 1 })),
    setPlaying: (playing) => {
      if (playing) {
        savePendingPath();
        if (get().dirty) get().save();
      }
      const state = get();
      set({ playing, ...(playing ? { timeline: timelineOf(state.auto, state.plans, state.connections, state.branchPreview, state.toPaths) } : {}) });
    },
    rebuildTimeline: () => set({ timeline: timelineOf(get().auto, get().plans, get().connections, get().branchPreview, get().toPaths) }),
  };
});

/** Saved paths supply hooks; plans supply drive timing; each Check plays the side `branches` picks. */
function timelineOf(auto: AutoProject | null, plans: ReadonlyMap<string, PlanResult>, connections: readonly RouteConnection[],
  branches: Readonly<Record<string, CheckLane>>, toPaths: ReadonlyMap<string, PathProject>): AutoTimeline {
  if (!auto) return EMPTY_TIMELINE;
  const { autos, paths } = useProjectStore.getState();
  const pathById = (id: string) => toPaths.get(id) ?? paths[id];
  const alliance = autoPreviewAlliance(auto.root, { pathById, setlistRoot: (id) => autos[id]?.root });
  const pack = selectActivePack(usePackStore.getState());
  const look: TimelineLookups = {
    initialPose: auto.startPose ?? undefined,
    plan: (id) => plans.get(id),
    autoRoot: (id) => autos[id] ? toLegacyAutoNode(autos[id].root) : undefined,
    connection: connectionFinder(connections),
    path: (id) => { const path = pathById(id); return path && pathInAlliance(path, alliance, pack ?? path); },
    branch: (checkId) => branches[checkId] ?? "yes",
    commandEstimate: commandEstimates(useBindingsStore.getState().bindings.commands),
    codeCommand: (code) => useBindingsStore.getState().bindings.commands.find((command) => command.codeRefs[code.lang] === code.text)?.id,
  };
  return buildTimeline(toLegacyAutoNode(auto.root), look);
}

/** what the preview planned for `key`, under any live plan shown in its place. */
export function plannedPlan(state: Pick<AutoEditorState, "plans" | "livePlanned">, key: string): PlanResult | undefined {
  return state.livePlanned.has(key) ? state.livePlanned.get(key) ?? undefined : state.plans.get(key);
}

/** the path drive `stepId`, whose own commands the editor edits. */
function runStepAt(root: SetlistNode, stepId: string): RunStep | null {
  const step = findNode(root, stepId);
  return step && isRunStep(step) ? step : null;
}

/** the path drive `stepId` without a `commands` key, the way a drive with no commands of its own is stored. */
function stripEmptyCommands(root: Root, stepId: string): Root {
  const strip = (node: SetlistNode): SetlistNode => {
    if (node.id === stepId && isRunStep(node)) {
      const { commands: _commands, ...rest } = node;
      return rest;
    }
    if (node.kind === "group") return { ...node, children: node.children.map(strip) };
    if (node.kind === "check") return { ...node, yes: node.yes && strip(node.yes) as CheckSide, no: node.no && strip(node.no) as CheckSide };
    return node;
  };
  return strip(root) as Root;
}

function updateTypedNode(root: Root, id: string, patch: Partial<SetlistNode>): Root {
  const current = findNode(root, id);
  if (!current || !validPatchFor(current, patch)) return root;
  return updateNode(root, id, patch) as Root;
}

function validPatchFor(current: SetlistNode, patch: Partial<SetlistNode>): boolean {
  if (!isPlainRecord(patch)) return false;
  if (Object.hasOwn(patch, "kind") && patch.kind !== current.kind) return false;
  const allowed = new Set<string>(["kind"]);
  if (current.kind === "composer") ["composerId", "extensionMode", "extension", "commands"].forEach((key) => allowed.add(key));
  else if (current.kind === "to") ["x", "y", "headingRad", "poseId", "bias", "code", "commands"].forEach((key) => allowed.add(key));
  else if (current.kind === "setlist") allowed.add("setlistId");
  else if (current.kind === "command") ["commandId", "estDurationS", "code"].forEach((key) => allowed.add(key));
  else if (current.kind === "wait") allowed.add("seconds");
  else if (current.kind === "check") ["condition", "yes", "no"].forEach((key) => allowed.add(key));
  else allowed.add("type");
  return Object.keys(patch).every((key) => allowed.has(key));
}

function deadlineLeadersPreserved(before: SetlistNode, after: SetlistNode): boolean {
  const leaders = new Map<string, string>();
  collectDeadlineLeaders(before, leaders);
  for (const [groupId, leaderId] of leaders) {
    const current = findNode(after, groupId);
    if (current?.kind === "group" && current.type === "deadline" && current.children.length > 0
        && current.children[0].id !== leaderId) return false;
  }
  return true;
}

function collectDeadlineLeaders(node: SetlistNode, output: Map<string, string>): void {
  if (node.kind !== "group") return;
  if (node.type === "deadline" && node.children.length > 0) output.set(node.id, node.children[0].id);
  node.children.forEach((child) => collectDeadlineLeaders(child, output));
}

function sameTree(left: SetlistNode, right: SetlistNode): boolean {
  return left === right || JSON.stringify(left) === JSON.stringify(right);
}

function isPlainRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null && !Array.isArray(value)
    && (Object.getPrototypeOf(value) === Object.prototype || Object.getPrototypeOf(value) === null)
    && Object.values(Object.getOwnPropertyDescriptors(value)).every((descriptor) =>
      descriptor.get === undefined && descriptor.set === undefined);
}

function currentGroupType(type: SetlistGroupType | GroupType): SetlistGroupType {
  return type === "sequential" ? "sequence" : type;
}

function currentPatch(
  current: SetlistNode,
  patch: Partial<SetlistNode> | Partial<AutoNode>,
): Partial<SetlistNode> {
  const raw = patch as Record<string, unknown>;
  if (current.kind === "composer") return {
    kind: "composer",
    ...(Object.hasOwn(raw, "composerId") ? { composerId: raw.composerId as string } : {}),
    ...(Object.hasOwn(raw, "pathId") ? { composerId: raw.pathId as string } : {}),
    ...(Object.hasOwn(raw, "extensionMode") ? { extensionMode: raw.extensionMode as never } : {}),
    ...(Object.hasOwn(raw, "extension") ? { extension: raw.extension as never } : {}),
  } as Partial<SetlistNode>;
  if (current.kind === "setlist") return {
    kind: "setlist",
    ...(Object.hasOwn(raw, "setlistId") ? { setlistId: raw.setlistId as string } : {}),
    ...(Object.hasOwn(raw, "autoId") ? { setlistId: raw.autoId as string } : {}),
  } as Partial<SetlistNode>;
  if (current.kind === "command") return {
    kind: "command",
    ...(Object.hasOwn(raw, "commandId") ? { commandId: raw.commandId as string } : {}),
    ...(Object.hasOwn(raw, "name") ? { commandId: raw.name as string } : {}),
    ...(Object.hasOwn(raw, "estDurationS") ? { estDurationS: raw.estDurationS as number } : {}),
  } as Partial<SetlistNode>;
  if (current.kind === "group") return {
    kind: "group",
    ...(Object.hasOwn(raw, "type") ? { type: currentGroupType(raw.type as SetlistGroupType | GroupType) } : {}),
  } as Partial<SetlistNode>;
  return { ...patch, kind: current.kind } as Partial<SetlistNode>;
}
