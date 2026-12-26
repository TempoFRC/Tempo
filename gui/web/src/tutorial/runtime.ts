import { stepInUnits } from "./stepModel";
import { useAppUiStore } from "../app/appUiStore";
import { useCodeScreenStore } from "../features/robotCode/codeScreenStore";
import type { QuantityText } from "../units/measurements";
import { createStore } from "zustand/vanilla";
import { flushCodeBuffers } from "../code/useCodeBuffer";
import { currentEditorPlanStamp, useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import type { PlannerService } from "../planner/types";
import { practiceRealm } from "../workspace/activity";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { practiceControls, practiceViews, controlState } from "./controlState";
import { goalSatisfied, playbackTarget } from "./goals";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { usePoseStore } from "../features/poses/poseStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { useColorStore } from "../features/colors/colorStore";
import { useKeybindStore } from "../features/keybinds/keybindStore";
import { capturePractice, restorePractice, seedPractice, practiceStamp } from "./practiceWorkspace";
import { decodeUndo, encodeStarts, restoreStarts, type StepSnapshot, type StepStart } from "./stepHistory";
import { extendedIssue } from "./extendedChecks";
import { captureCodeDrafts, restoreCodeDrafts, practiceCodeState } from "./codeDrafts";
import { lessonAvailable, lessonById, type Lesson } from "./lessons";
import { endPracticeProject, practiceProject, practiceProjectLive, readPracticeProject, ROBOT_PROJECT_LESSON, startPracticeProject } from "./practiceProject";
import { useCodeSyncStore } from "../features/sync/syncStore";
import { useReadBackStore } from "../features/robotCode/readBack";
import { checkIssue } from "./checks";
import { attemptCompleted, freshRecord, TutorialProgress, type LessonRecord } from "./progress";
import { invalidatePractice, observePractice, practiceGeneration, practiceSignal, practiceState, type PracticeSignal } from "./signals";
import { fieldsEqual, observeFields, observeSlice } from "./subscriptions";
import { canonicalQuantity, completedQuantities, readEnteredQuantity } from "./quantityEvidence";
import { practiceForms } from "./formDrafts";

const pathInputs = ["pathId", "planEpoch", "waypoints", "rotTargets", "constraintZones", "resetOdometry", "pathName", "codeName",
  "robotLimits", "fieldLen", "fieldWid", "maxV", "maxA", "maxC", "maxOmega", "maxAlpha", "endVel", "avoidZones", "disableZones", "enableZones"] as const;
const pathGoals = ["plan", "planStamp", "codeBlocked", "screen", "selected", "historyAction", "editKey", "_gesture", "selectedRot", "selectedZone", "selectedHook", "selectedItem", "tool"] as const;
const resultFields = ["passed", "planning", "error", "feedback"] as const;

interface RuntimeState {
  lesson: Lesson | null;
  finishedLesson: Lesson | null;
  record: LessonRecord | null;
  planning: boolean;
  passed: boolean;
  feedback: QuantityText;
  error: string | null;
  sessionOnly: boolean;
  mount: number;
}
export class TutorialRuntime {
  readonly state = createStore<RuntimeState>(() => ({ lesson: null, finishedLesson: null, record: null, planning: false, passed: false,
    feedback: "", error: null, sessionOnly: false, mount: 0 }));
  private unsubscribers: (() => void)[] = [];
  private readonly stopProgress: () => void;
  private readonly stopSignals: () => void;
  private readonly stopStep: () => void;
  private starts: StepStart[] = [];
  private stamp = "";
  private workspaceStamp = "";
  private pathThreshold = Infinity;
  private autoThreshold = Infinity;
  private pathStarts = false;
  private playbackInputs: { step: Lesson["steps"][number]; plan: ReturnType<typeof useEditorStore.getState>["plan"];
    waypoints: ReturnType<typeof useEditorStore.getState>["waypoints"] } | null = null;
  private get step() { const { lesson, record } = this.state.getState(); return lesson?.steps.find((item) => item.id === record?.stepId); }

  constructor(_planner: PlannerService, readonly progress = new TutorialProgress()) {
    if (!practiceRealm()) throw new Error("Tutorial runtime requires a practice realm.");
    this.stopStep = this.state.subscribe((next, previous) => {
      if (next.lesson !== previous.lesson || next.record?.stepId !== previous.record?.stepId) this.refreshPlayback();
    });
    this.stopSignals = observePractice((signal) => this.observe(signal));
    this.stopProgress = progress.subscribe((changed) => {
      const lesson = this.state.getState().lesson;
      if (lesson && changed.includes(lesson.id)) {
        this.stop();
        progress.notice = "Another tab updated this lesson. Resume loads the latest saved draft.";
        this.state.setState({ lesson: null, record: null, passed: false, planning: false, error: null });
      }
      this.state.setState({ sessionOnly: progress.sessionOnly });
    });
  }

  open(id: string, reset = false, screen = { view: "home" } as ReturnType<typeof useEditorStore.getState>["screen"]): void {
    const lesson = lessonById(id);
    if (!lesson || !lessonAvailable(lesson)) { this.progress.notice = "That lesson is not available. Choose a lesson below."; return; }
    flushCodeBuffers(); this.stop();
    const project = lesson.id === ROBOT_PROJECT_LESSON;
    // The practice robot project exists only while its lesson runs, so a lesson resumed without it starts over.
    if (project && !practiceProjectLive()) reset = true;
    if (project && reset) void startPracticeProject(true);
    if (!project) void endPracticeProject();
    if (!this.progress.sessionOnly) this.progress.notice = null;
    const saved = this.progress.value.lessons[lesson.id];
    const record = structuredClone(!reset && saved ? saved : freshRecord(lesson));
    if (reset || !saved) record.attempt = (saved?.attempt ?? 0) + 1;
    record.completed = saved?.completed ?? false;
    this.starts = record.workspace ? restoreStarts(decodeUndo(record.stepUndo, lesson.steps.map((step) => step.id)), {
      workspace: record.workspace, codeDrafts: record.codeDrafts ?? {}, document: "tutorial-route", selected: record.selected,
    }) : [];
    const requested = record.stepId;
    const resumeAt = lesson.id === "packs-and-zones" && !record.workspace?.forms?.zone && /^(avoid-(?:min|max)-|add-zone)/.test(record.stepId) ? "avoid"
      : lesson.id === "save-and-deploy" && !record.workspace?.forms?.folder && ["folder-name", "folder-create"].includes(record.stepId) ? "organize"
      : lesson.id === "robot-actions" && ["extension-menu", "extension"].includes(record.stepId) ? "effect-menu"
      : lesson.id === "editor-tools" && ["undo", "redo"].includes(record.stepId) ? "nudge"
      : lesson.id === "editor-tools" && ["second-chord", "record-chord"].includes(record.stepId)
        ? record.workspace?.forms?.keybindQuery ? "second-chord" : "search" : null;
    if (saved && resumeAt) {
      const earlier = lesson.steps.slice(0, lesson.steps.findIndex((step) => step.id === resumeAt)).map((step) => step.id);
      record.stepId = resumeAt;
      record.checkpoints = Object.fromEntries(Object.entries(record.checkpoints).filter(([id]) => earlier.includes(id)));
      record.checkpointRevisions = Object.fromEntries(Object.entries(record.checkpointRevisions ?? {}).filter(([id]) => earlier.includes(id)));
    }
    const start = this.starts.find((item) => item.id === record.stepId);
    if (requested !== record.stepId && start) {
      record.workspace = structuredClone(start.snapshot.workspace);
      record.draft = record.workspace.bundle.paths["tutorial-route"];
      record.codeDrafts = start.snapshot.codeDrafts;
      record.selected = start.snapshot.selected;
      record.revision++;
    }
    this.starts = this.starts.filter((item) => lesson.steps.findIndex((step) => step.id === item.id)
      <= lesson.steps.findIndex((step) => step.id === record.stepId));
    record.quantities = completedQuantities(lesson, record.checkpoints, record.quantities, record.workspace, this.starts);
    practiceState.setState({}, true);
    seedPractice(structuredClone(record.draft), lesson.id);
    if (record.workspace) restorePractice(record.workspace);
    restoreCodeDrafts(record.codeDrafts);
    useSettingsStore.setState({ defaultLang: record.workspace?.settings.defaultLang ?? this.progress.value.language });
    useEditorStore.getState().loadProject(record.draft);
    useEditorStore.setState({ selected: record.selected, multi: [], hover: null, _gesture: false,
      planStamp: null, screen });
    if (!this.starts.some((item) => item.id === record.stepId)) this.starts.push({ id: record.stepId, snapshot: this.snapshot() });
    this.stamp = currentEditorPlanStamp();
    this.workspaceStamp = practiceStamp();
    this.state.setState({ lesson, finishedLesson: null, record, passed: false, error: null, feedback: "Preparing the route…", planning: true, mount: this.state.getState().mount + 1 });
    this.progress.value.location = lesson.id;
    this.persist();
    if (!this.state.getState().record) return;
    this.unsubscribers.push(useEditorStore.subscribe((next, previous) => {
      if (!fieldsEqual(pathInputs, next, previous)) {
        this.stamp = currentEditorPlanStamp();
        this.workspaceStamp = practiceStamp();
        this.edited();
        return;
      }
      if (!fieldsEqual(pathGoals, next, previous)) this.evaluate();
      if (next.selected !== previous.selected) this.persist();
    }), observeFields(useEditorStore, ["playing"], () => {
      const step = this.step;
      if (step?.action.kind === "play" || step?.check === "pause" || step?.check === "play-start") this.evaluate();
    }), observeSlice(useEditorStore, (state) => state.cursorT >= this.pathThreshold, () => this.evaluate()));
    const contextChanged = () => {
      const stamp = currentEditorPlanStamp(), workspace = practiceStamp();
      if (stamp !== this.stamp || workspace !== this.workspaceStamp) {
        this.stamp = stamp; this.workspaceStamp = workspace; this.edited();
      } else this.evaluate();
    };
    this.unsubscribers.push(observeSlice(useRobotStore, (state) => state.config, contextChanged),
      observeFields(usePackStore, ["packs", "activePackId"], contextChanged),
      observeFields(useProjectStore, ["paths", "autos", "folders"], contextChanged),
      observeSlice(useBindingsStore, (state) => state.bindings, contextChanged),
      observeSlice(usePoseStore, (state) => state.poses, contextChanged),
      observeSlice(usePoseEditorStore, (state) => state.selectedId, () => this.evaluate()),
      observeFields(useSettingsStore, ["units", "angularUnit", "massUnit", "speedUnit", "accelerationUnit", "robotUnits", "simpleNames",
        "defaultLang", "wpilibYear", "defaultFieldFocus", "homeLayout", "showFieldOverlays", "showLearn", "showDonate", "team",
        "maxV", "maxA", "maxC", "autoPathLimits", "codebaseDir", "codebaseFile", "robotCode"], contextChanged),
      observeSlice(usePackEditorStore, (state) => state.revision, contextChanged),
      observeFields(usePackEditorStore, ["id", "derivedToml", "parseError"], () => this.evaluate()),
      observeFields(useColorStore, ["active", "customs"], contextChanged),
      observeSlice(useKeybindStore, (state) => state.overrides, contextChanged),
      observeSlice(useAutoEditorStore, (state) => state.auto, contextChanged),
      observeFields(useAutoEditorStore, ["timeline", "codeBlocked", "selectedNodeId", "editingStepId"], () => this.evaluate()),
      observeFields(useAppUiStore, ["settingsOpen"], () => this.evaluate()),
      observeFields(useCodeScreenStore, ["tab"], () => this.evaluate()),
      observeSlice(useAutoEditorStore, (state) => state.playing, () => {
        if (this.step?.screen === "auto" && this.step.action.kind === "play") this.evaluate();
      }), observeSlice(useAutoEditorStore, (state) => state.cursorS >= this.autoThreshold, () => this.evaluate()),
      observeSlice(practiceCodeState, (state) => state.drafts, () => this.evaluate()),
      practiceForms.subscribe(() => this.persist()),
      observeFields(practiceState, ["plan", "auto", "exported", "imported"], () => this.evaluate()),
      practiceControls.subscribe((next, previous) => {
        const authored = this.step;
        const step = authored && stepInUnits(authored, useSettingsStore.getState());
        if (step && (controlState(step.target, next.entries, false) !== controlState(step.target, previous.entries, false)
          || step.choice && controlState(step.choice.target, next.entries, false) !== controlState(step.choice.target, previous.entries, false)
          || controlState('[data-panel-state="outline"]', next.entries, false) !== controlState('[data-panel-state="outline"]', previous.entries, false))) this.evaluate();
      }), observeFields(practiceViews, ["home", "robotView", "fieldZoom", "path-rotations", "packBackdrop", "zoneForm",
        "keybindRecording", "path-commands", "deployPreview"], () => this.evaluate()),
      observeSlice(practiceViews, (views) => Object.entries(views).filter(([key, value]) => key.startsWith("inlineEdit:") && value).length,
        () => this.evaluate()));
    if (project) {
      // checks read the practice project's files, which change outside the editor's stores.
      const files = setInterval(() => void readPracticeProject(), 700);
      this.unsubscribers.push(() => clearInterval(files), practiceProject.subscribe(() => this.evaluate()),
        observeSlice(useCodeSyncStore, (state) => state.live, () => this.evaluate()),
        observeSlice(useReadBackStore, (state) => state.status, () => this.evaluate()));
    }
    this.evaluate();
  }

  private edited(): void {
    const { record } = this.state.getState();
    if (!record) return;
    invalidatePractice();
    useAutoEditorStore.setState({ playing: false, cursorS: 0 });
    useEditorStore.setState({ playing: false, cursorT: 0 });
    this.state.setState({ record: { ...record, revision: record.revision + 1, cursorT: 0 },
      passed: false, planning: true, error: null });
    this.evaluate();
    this.persist();
  }

  private observe(signal: PracticeSignal): void {
    if (signal.kind === "retry") return;
    if (["code", "workspace-export", "workspace-import"].includes(signal.kind)) this.persist();
  }

  private refreshPlayback(): void {
    const step = this.step, editor = useEditorStore.getState();
    if (!step || step.action.kind !== "play") {
      this.pathThreshold = this.autoThreshold = Infinity; this.playbackInputs = null; return;
    }
    if (step.screen === "auto") {
      this.pathThreshold = Infinity;
      this.playbackInputs = null;
      this.autoThreshold = useAutoEditorStore.getState().timeline.totalS || Infinity;
      return;
    }
    this.autoThreshold = Infinity;
    if (this.playbackInputs?.step !== step || this.playbackInputs.plan !== editor.plan || this.playbackInputs.waypoints !== editor.waypoints) {
      this.playbackInputs = { step, plan: editor.plan, waypoints: editor.waypoints };
      const target = editor.plan ? playbackTarget(step, editor.plan) : null;
      this.pathStarts = target === null;
      this.pathThreshold = editor.plan ? target ?? editor.plan.duration : Infinity;
    }
  }

  private publish(result: Pick<RuntimeState, typeof resultFields[number]>): void {
    if (!fieldsEqual(resultFields, result, this.state.getState())) this.state.setState(result);
  }

  /** Every check is a fresh projection of the editor, documents and mounted controls. */
  evaluate(): void {
    const { lesson, record } = this.state.getState();
    if (!lesson || !record) return;
    this.refreshPlayback();
    const authoredStep = this.step!;
    const step = stepInUnits(authoredStep, useSettingsStore.getState());
    if (step.action.kind === "wrap") { this.publish({ passed: true, feedback: "", planning: false, error: null }); return; }
    const editor = useEditorStore.getState(), activePath = editor.currentProject();
    const path = step.document && activePath?.id !== step.document
      ? useProjectStore.getState().paths[step.document] ?? activePath : activePath;
    if (!path) return;
    const auto = useAutoEditorStore.getState(), snapshot = practiceState.getState();
    const accepted = snapshot.plan;
    const validPath = editor.pathId === path.id && !!accepted?.routed && accepted.generation === practiceGeneration()
      && accepted.stamp === currentEditorPlanStamp() && editor.planStamp === accepted.stamp && editor.plan === accepted.plan;
    const acceptedAuto = snapshot.auto;
    const validAuto = auto.auto?.id === step.document && !!acceptedAuto?.routed && acceptedAuto.generation === practiceGeneration()
      && acceptedAuto.stamp === practiceStamp() && acceptedAuto.timeline === auto.timeline;
    const isAuto = step.screen === "auto";
    const draft = Object.values(practiceCodeState.getState().drafts).find((item) => item.document === (isAuto ? auto.auto?.id : path.id));
    const blocked = (isAuto ? auto.codeBlocked : editor.codeBlocked) || !!draft;
    const replay = step.action.kind === "play";
    const evidence = { exported: snapshot.exported, imported: snapshot.imported };
    const issue = extendedIssue(step, path, evidence, record.quantities) ?? checkIssue(path, step.check, replay && validPath ? editor.plan : null, record.quantities);
    const target = !isAuto && editor.plan ? this.pathThreshold : null;
    const played = isAuto ? validAuto && (auto.playing || auto.cursorS >= auto.timeline.totalS && auto.timeline.totalS > 0)
      : validPath && (this.pathStarts
        ? editor.playing || editor.cursorT >= editor.plan!.duration : editor.cursorT >= (target ?? Infinity));
    const report = isAuto ? acceptedAuto : accepted;
    const error = report?.generation === practiceGeneration()
      && report.stamp === (isAuto ? practiceStamp() : currentEditorPlanStamp()) ? report.error || null : null;
    const passed = step.check === "invalid-code" ? !!draft && !draft.valid && !draft.pending
      && draft.language === step.language && step.action.kind === "replace" && new RegExp(step.action.result, "m").test(draft.text)
      : !issue && (replay ? !blocked && !!played
        : step.check === "play-start" ? editor.playing
        : step.check === "pause" ? !editor.playing
        : (step.action.kind !== "replace" || !blocked) && goalSatisfied(lesson.id, step, path));
    this.publish({ passed, planning: replay && !(isAuto ? validAuto : validPath), error,
      feedback: passed ? "" : error ?? issue ?? (replay && (isAuto ? auto.playing : editor.playing) ? "Watch the robot reach the point." : "") });
    if (step.action.kind === "type" && !passed) {
      const control = controlState(step.target);
      if (control?.draft?.trim() === step.action.value && control.commit) {
        queueMicrotask(() => {
          if (this.step === authoredStep && controlState(step.target) === control) control.commit?.();
        });
      }
    }
  }

  hint(): void {
    const record = this.state.getState().record;
    if (!record) return;
    this.state.setState({ record: { ...record, hints: Math.min(3, record.hints + 1) } });
    this.persist();
  }

  advance(skip = false): void {
    this.evaluate();
    const { lesson, record, passed } = this.state.getState();
    if (!lesson || !record || !skip && !passed) return;
    const checkpoints = { ...record.checkpoints, [record.stepId]: skip ? "skipped" as const : "passed" as const };
    const step = stepInUnits(this.step!, useSettingsStore.getState());
    const quantities = { ...record.quantities };
    if (!skip && step.action.kind === "type" && step.action.quantity) {
      const entered = controlState(step.target)?.quantity ?? readEnteredQuantity(lesson.id, step.id, capturePractice());
      quantities[step.id] = canonicalQuantity(entered ?? step.action.quantity);
    }
    const next = lesson.steps[lesson.steps.findIndex((step) => step.id === record.stepId) + 1];
    this.state.setState({ record: { ...record, checkpoints, quantities,
      checkpointRevisions: { ...record.checkpointRevisions, [record.stepId]: record.revision },
      completed: record.completed || attemptCompleted(lesson, { ...record, checkpoints }),
      stepId: next?.id ?? record.stepId, hints: 0, cursorT: 0 }, passed: false });
    if (next) this.starts.push({ id: next.id, snapshot: this.snapshot() });
    this.persist();
    if (next) this.evaluate();
    else this.picker(!skip && attemptCompleted(lesson, { ...record, checkpoints }) ? lesson : null);
  }

  back(): void {
    flushCodeBuffers();
    const { lesson, record } = this.state.getState();
    if (!lesson || !record) return;
    const index = lesson.steps.findIndex((step) => step.id === record.stepId);
    if (index < 1) return;
    const target = lesson.steps[index - 1].id;
    const start = this.starts.find((item) => item.id === target);
    if (!start) { this.open(lesson.id, true, useEditorStore.getState().screen); return; }
    const earlier = lesson.steps.slice(0, index - 1).map((step) => step.id);
    const snapshot = start.snapshot;
    this.starts = this.starts.filter((item) => earlier.includes(item.id) || item.id === target);
    this.progress.value.lessons[lesson.id] = { ...record, stepId: target, hints: 0, revision: record.revision + 1,
      workspace: structuredClone(snapshot.workspace), draft: structuredClone(snapshot.workspace.bundle.paths["tutorial-route"]),
      codeDrafts: structuredClone(snapshot.codeDrafts), selected: snapshot.selected, cursorT: 0,
      stepUndo: encodeStarts(this.starts, { ...snapshot, document: "tutorial-route" }),
      checkpointRevisions: Object.fromEntries(Object.entries(record.checkpointRevisions ?? {}).filter(([id]) => earlier.includes(id))),
      quantities: Object.fromEntries(Object.entries(record.quantities ?? {}).filter(([id]) => earlier.includes(id))),
      checkpoints: Object.fromEntries(Object.entries(record.checkpoints).filter(([id]) => earlier.includes(id))) };
    this.open(lesson.id, false, useEditorStore.getState().screen);
  }

  retry(): void {
    this.edited();
    practiceSignal({ kind: "retry" });
  }

  private snapshot(): StepSnapshot {
    const editor = useEditorStore.getState();
    return structuredClone({ workspace: capturePractice(), codeDrafts: captureCodeDrafts(), document: editor.pathId, selected: editor.selected });
  }

  private persist(): void {
    const { lesson, record } = this.state.getState();
    if (lesson && record) {
      const editor = useEditorStore.getState();
      const snapshot = capturePractice();
      this.progress.value.lessons[lesson.id] = { ...record, draft: { ...(snapshot.bundle.paths["tutorial-route"] ?? record.draft), thumb: null },
        workspace: snapshot, codeDrafts: captureCodeDrafts(),
        stepUndo: encodeStarts(this.starts, { workspace: snapshot, codeDrafts: captureCodeDrafts(), document: "tutorial-route", selected: editor.selected }),
        selected: editor.selected, cursorT: editor.cursorT };
    }
    this.progress.save();
    this.state.setState({ sessionOnly: this.progress.sessionOnly });
  }

  private stop(): void {
    invalidatePractice();
    this.unsubscribers.splice(0).forEach((unsubscribe) => unsubscribe());
    useEditorStore.getState().setPlaying(false);
    useAutoEditorStore.getState().setPlaying(false);
  }
  picker(finishedLesson: Lesson | null = null): void {
    flushCodeBuffers(); this.persist(); this.stop();
    void endPracticeProject();
    this.progress.value.location = null;
    this.progress.save();
    this.state.setState({ lesson: null, finishedLesson, record: null, passed: false, planning: false, error: null });
  }
  dispose(): void { flushCodeBuffers(); this.persist(); this.stopProgress(); this.stopSignals(); this.stopStep(); this.stop(); void endPracticeProject(); }
}
