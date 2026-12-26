import { withDestinationFiles } from "../features/robotCode/where";
import type { QuantityText } from "../units/measurements";
import { stepInUnits } from "./stepModel";
import { useMeasurements } from "../units/useMeasurements";
import { useEffect, useId, useLayoutEffect, useMemo, useRef, useState, useSyncExternalStore } from "react";
import { useStore } from "zustand";
import { createStore } from "zustand/vanilla";
import { createPortal } from "react-dom";
import { Button } from "../components/Button";
import { Icon } from "../components/Icon";
import { IconButton } from "../components/IconButton";
import { Modal, onModalPortalKeyDown } from "../components/layout/Modal";
import { availableLessons } from "./lessons";
import { openPracticeFile, practiceCodeFile, practiceProject } from "./practiceProject";
import { attemptCompleted, decodeProgress } from "./progress";
import type { TutorialRuntime } from "./runtime";
import { revealControl, resolveControl, scrollControl, type ActiveControl } from "./revealControl";
import type { LessonAction } from "./stepModel";
import type { LessonStep } from "./lessons";
import { useSettingsStore } from "../features/settings/settingsStore";
import { withNames } from "../vocabulary/names";
import { useShallow } from "zustand/react/shallow";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { practiceControls, practiceViews } from "./controlState";
import { observeFields } from "./subscriptions";

interface Box { left: number; top: number; width: number; height: number }
const COACH_WIDTH = 340;
const box = (element: Element): Box => {
  const r = element.getBoundingClientRect();
  return { left: r.left, top: r.top, width: r.width, height: r.height };
};
const clips = (overflow: string) => overflow !== "" && overflow !== "visible";
/** the part of a target that shows: its box inside every ancestor that scrolls or clips it, such as a code line wider than its editor. */
function shownBox(element: Element): Box {
  let { left, top, right, bottom } = element.getBoundingClientRect();
  for (let parent = element.parentElement; parent; parent = parent.parentElement) {
    const style = getComputedStyle(parent), across = clips(style.overflowX), down = clips(style.overflowY);
    if (!across && !down) continue;
    const frame = parent.getBoundingClientRect();
    if (across) { left = Math.max(left, frame.left); right = Math.min(right, frame.right); }
    if (down) { top = Math.max(top, frame.top); bottom = Math.min(bottom, frame.bottom); }
  }
  return { left, top, width: Math.max(0, right - left), height: Math.max(0, bottom - top) };
}
const sameBox = (a: Box | null, b: Box | null) => a === b || !!a && !!b
  && a.left === b.left && a.top === b.top && a.width === b.width && a.height === b.height;
// the field areas stay undimmed during a lesson: the path, auto and Waypoints
// fields with the view controls inside them, and the pack editor's field.
const FIELD_AREAS = ".editor__canvas, .field-viewport, .pack-editor__canvas";
/** the on-screen boxes of the field areas outside an open modal. */
function fieldAreas(dialog: Element | null): Box[] {
  if (dialog) return [];
  return [...document.querySelectorAll(FIELD_AREAS)].map(box).filter((area) => area.width > 0 && area.height > 0);
}
const sameBoxes = (a: Box[], b: Box[]) => a.length === b.length && a.every((item, index) => sameBox(item, b[index]));
const overlap = (a: Box, b: Box) => Math.max(0, Math.min(a.left + a.width, b.left + b.width) - Math.max(a.left, b.left))
  * Math.max(0, Math.min(a.top + a.height, b.top + b.height) - Math.max(a.top, b.top));

/** a card of `width` x `height` beside `target`, clear of it where the viewport allows. */
export function coachPlacement(target: Box, width: number, height: number, viewport: { width: number; height: number }): Box {
  const gap = 18;
  const clamp = (left: number, top: number) => ({ left: Math.max(8, Math.min(viewport.width - width - 8, left)),
    top: Math.max(50, Math.min(viewport.height - height - 8, top)), width, height });
  const candidates = [clamp(target.left + target.width + gap, target.top), clamp(target.left - width - gap, target.top),
    clamp(target.left, target.top + target.height + gap), clamp(target.left, target.top - height - gap)];
  return candidates.find((candidate) => overlap(candidate, target) === 0)
    ?? candidates.sort((a, b) => overlap(a, target) - overlap(b, target))[0];
}

/** The practice file a step edits outside Tempo: its full path, and a button that opens it in the system's editor. */
function PracticeFile({ action }: { action: Extract<LessonAction, { kind: "edit-file" }> }) {
  const folder = useStore(practiceProject, (state) => state.folder);
  // the practice project is Java, so a piece's file is the Java home.
  const home = useSettingsStore((state) => "piece" in action ? state.robotCode.java.homes[action.piece] : undefined);
  const [error, setError] = useState<string | null>(null);
  const file = "piece" in action ? home && practiceCodeFile(home.path) : action.file;
  if (!folder || !file) return null;
  const path = [folder.replace(/[\\/]+$/, ""), ...file.split("/")].join(folder.includes("\\") && !folder.includes("/") ? "\\" : "/");
  return <div className="tutorial-coach__file">
    <code>{path}</code>
    <Button size="sm" data-tutorial="practice-open-file" onClick={() => {
      setError(null);
      void openPracticeFile(file).catch((reason: unknown) => setError(reason instanceof Error ? reason.message : String(reason)));
    }}>Open file</Button>
    {error && <p className="tutorial-notice" role="alert">{error}</p>}
  </div>;
}

export function Coach({ runtime }: { runtime: TutorialRuntime }) {
  const { lesson, record, passed, feedback, error, sessionOnly } = useStore(runtime.state, useShallow(
    ({ lesson, record, passed, feedback, error, sessionOnly }) => ({ lesson, record, passed, feedback, error, sessionOnly })));
  const say = useSay(lesson?.steps.find((item) => item.id === record?.stepId)?.unitsScope);
  const authoredStep = lesson?.steps.find((item) => item.id === record?.stepId);
  const measure = useMeasurements(authoredStep?.unitsScope ?? "editor");
  const card = useRef<HTMLElement>(null);
  const pill = useRef<HTMLDivElement>(null);
  const coachHeading = useRef<HTMLHeadingElement>(null);
  // the pill moves to the stage's bottom while it would cover the target.
  const [pillLow, setPillLow] = useState(false);
  const request = useRef<AbortController | null>(null);
  const current = useRef<ActiveControl | null>(null);
  const [control, setControl] = useState<ActiveControl | null>(null);
  const [controlError, setControlError] = useState<string | null>(null);
  const [target, setTarget] = useState<Box | null>(null);
  const [fields, setFields] = useState<Box[]>([]);
  const maskId = `tutorial-dim-${useId().replace(/[^A-Za-z0-9_-]/g, "")}`;
  const [placement, setPlacement] = useState<Box>({ left: 16, top: 80, width: COACH_WIDTH, height: 220 });
  const [collapsed, setCollapsed] = useState(false);
  const [dialog, setDialog] = useState<HTMLElement | null>(null);
  const step = useMemo(() => authoredStep && stepInUnits(authoredStep, useSettingsStore.getState()), [authoredStep, measure]);
  const stepIndex = lesson && authoredStep ? lesson.steps.indexOf(authoredStep) : 0;
  const wrap = step?.action.kind === "wrap";

  useEffect(() => {
    if (lesson) coachHeading.current?.focus();
  }, [lesson?.id]);
  useEffect(() => {
    const url = new URL(location.href);
    if (lesson) url.searchParams.set("lesson", lesson.id); else url.searchParams.delete("lesson");
    history.replaceState(history.state, "", url);
    if (window.parent !== window) window.parent.postMessage({ type: "tempo-practice-location", version: 1, lesson: lesson?.id ?? null }, location.origin);
  }, [lesson?.id]);
  useEffect(() => {
    setCollapsed(false); setControlError(null);
    return () => request.current?.abort();
  }, [lesson?.id, step?.id, record?.attemptId]);
  useEffect(() => {
    if (!passed || wrap) return;
    const timer = setTimeout(() => runtime.advance(), 180);
    return () => clearTimeout(timer);
  }, [passed, wrap, runtime, step?.id]);

  useLayoutEffect(() => {
    if (!step) return;
    let previous: HTMLElement | null = null;
    // the target is scrolled back into view whenever it is cut off, until the learner scrolls
    // with the wheel, a touch, the pointer or a scrolling key outside a text field. A layout
    // that settles after the target appears, such as the step graph after a reload, can carry
    // it out of view again.
    let learnerScrolled = false;
    const scrolledByLearner = () => { learnerScrolled = true; };
    const learnerScrolls = ["wheel", "touchmove", "pointerdown"] as const;
    const scrollKeys = new Set(["PageUp", "PageDown", "Home", "End", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", " "]);
    const scrollKey = (event: KeyboardEvent) => {
      const field = event.target instanceof Element && event.target.closest('input, textarea, select, [contenteditable="true"]');
      if (scrollKeys.has(event.key) && !field) learnerScrolled = true;
    };
    let frame = 0;
    let settleUntil = 0;
    let settleFrames = 0;
    const schedule = () => {
      if (!frame) frame = requestAnimationFrame(() => {
        frame = 0;
        update();
        if (--settleFrames > 0 && performance.now() < settleUntil) schedule();
      });
    };
    // Transforms can move a target without resizing it or crossing the viewport edge.
    const settle = () => { settleUntil = performance.now() + 400; settleFrames = 24; schedule(); };
    const resize = new ResizeObserver(schedule);
    const intersection = typeof IntersectionObserver === "undefined" ? null : new IntersectionObserver(schedule,
      { threshold: [0, 0.25, 0.5, 0.75, 1] });
    const mutation = new MutationObserver(settle);
    const watch = (element: HTMLElement | null) => {
      resize.disconnect(); intersection?.disconnect(); mutation.disconnect();
      if (card.current) resize.observe(card.current);
      resize.observe(document.documentElement);
      if (element) {
        resize.observe(element); intersection?.observe(element);
        mutation.observe(element, { attributes: true, attributeFilter: ["hidden", "class", "aria-expanded", "aria-selected", "aria-checked", "aria-pressed", "aria-label"] });
      }
      // Only ancestors' direct children can replace the target or its containers.
      for (let parent: HTMLElement | null = element?.parentElement ?? document.body; parent; parent = parent.parentElement) {
        resize.observe(parent);
        mutation.observe(parent, { childList: true, attributes: true, attributeFilter: ["class", "hidden",
          "data-mode", "data-inspector-open", "data-outline-open", "data-inspector-hidden", "data-outline-hidden", "data-details-open"] });
      }
    };
    const update = () => {
      const openDialog = [...document.querySelectorAll<HTMLElement>('.tempo-modal[role="dialog"]:not(.tutorial-reset *)')].at(-1) ?? null;
      setDialog(openDialog);
      const areas = fieldAreas(openDialog);
      setFields((old) => sameBoxes(old, areas) ? old : areas);
      if (runtime.state.getState().passed && !wrap && previous) return;
      const resolved = resolveControl(step);
      const changed = previous !== resolved.element;
      const rect = resolved.element ? shownBox(resolved.element) : null;
      const height = card.current?.offsetHeight ?? 0;
      // the card sits at the stage's bottom right, and moves beside a target it would cover.
      const corner = coachCorner(height);
      const next = innerWidth < 900 ? null : rect && !wrap && overlap(corner, rect) > 0
        ? coachPlacement(rect, COACH_WIDTH, height, { width: innerWidth, height: innerHeight }) : corner;
      if (changed) learnerScrolled = false;
      if (!learnerScrolled && resolved.element && !wrap) scrollControl(resolved.element);
      if (changed) {
        previous?.removeAttribute("data-tutorial-target");
        previous = resolved.element;
        previous?.setAttribute("data-tutorial-target", "true");
        watch(previous);
        settle();
      }
      for (const area of document.querySelectorAll(FIELD_AREAS)) resize.observe(area);
      current.current = resolved;
      setControl((old) => old?.element === resolved.element && old?.goal === resolved.goal && old.recovery === resolved.recovery ? old : resolved);
      setTarget((old) => sameBox(old, rect) ? old : rect);
      if (next) setPlacement((old) => sameBox(old, next) ? old : next);
      const pillBox = pill.current && !pill.current.hasAttribute("data-low") ? box(pill.current) : null;
      if (pillBox) setPillLow(!!rect && overlap(pillBox, rect) > 0);
      else if (pill.current && rect) {
        // the pill's place when not low: centred in the header, or under it below 900px (tutorial.css).
        const head = document.querySelector('[data-testid="app-main"]')?.getBoundingClientRect().top ?? 48;
        const own = box(pill.current);
        const top = { ...own, top: window.matchMedia?.("(max-width: 899px)").matches ? head + 52 : (head - own.height) / 2 };
        setPillLow(overlap(top, rect) > 0);
      } else setPillLow(false);
    };
    watch(null);
    update();
    const stops = [practiceControls.subscribe(schedule), practiceViews.subscribe(schedule),
      observeFields(useEditorStore, ["screen", "selected", "playing"], schedule)];
    window.addEventListener("resize", settle);
    window.addEventListener("scroll", schedule, true);
    for (const event of learnerScrolls) window.addEventListener(event, scrolledByLearner, { capture: true, passive: true });
    window.addEventListener("keydown", scrollKey, true);
    const events = ["click", "input", "change", "keydown"] as const;
    for (const event of events) document.addEventListener(event, settle, true);
    const motion = (event: Event) => {
      const container = previous?.closest(".editor, .tempo-modal");
      if (event.target instanceof Element && (event.target.contains(previous) || container?.contains(event.target))) {
        if (event.type === "transitionrun" || event.type === "animationstart") settle();
        else schedule();
      }
    };
    const motionEvents = ["transitionrun", "transitionend", "transitioncancel", "animationstart", "animationend", "animationcancel"] as const;
    for (const event of motionEvents) document.addEventListener(event, motion, true);
    return () => {
      cancelAnimationFrame(frame);
      resize.disconnect(); intersection?.disconnect(); mutation.disconnect();
      stops.forEach((stop) => stop()); previous?.removeAttribute("data-tutorial-target");
      window.removeEventListener("resize", settle); window.removeEventListener("scroll", schedule, true);
      for (const event of learnerScrolls) window.removeEventListener(event, scrolledByLearner, true);
      window.removeEventListener("keydown", scrollKey, true);
      for (const event of events) document.removeEventListener(event, settle, true);
      for (const event of motionEvents) document.removeEventListener(event, motion, true);
    };
  }, [runtime, step, wrap, collapsed, record?.attemptId, dialog]);

  const show = async () => {
    if (!step) return;
    request.current?.abort();
    const pending = new AbortController(); request.current = pending;
    setControlError(null);
    try { await revealControl(step, (next) => { current.current = next; setControl(next); }, pending.signal); }
    catch (error) { if (!pending.signal.aborted) setControlError(error instanceof Error ? error.message : String(error)); }
  };
  const action: LessonAction | undefined = control?.recovery ? { kind: "click" } : step?.action;
  const goal = say(control?.goal ?? step?.goal ?? "");
  const ring = target && { left: target.left - 3, top: target.top - 3, width: target.width + 6, height: target.height + 6 };
  const [resetLesson, setResetLesson] = useState<string | null>(null);
  const overlay = lesson && record && step ? <>
      {!collapsed && !wrap && ring && <>
        {/* the shade covers the window except the field areas and the target, which stay bright and take the pointer. */}
        <svg className="tutorial-dim" aria-hidden="true">
          <mask id={maskId}>
            <rect width="100%" height="100%" fill="white" />
            {[...fields, ring].map((hole, index) => <rect key={index} className="tutorial-dim__hole" fill="black" rx={4}
              x={hole.left} y={hole.top} width={hole.width} height={hole.height} />)}
          </mask>
          <rect className="tutorial-dim__shade" width="100%" height="100%" mask={`url(#${maskId})`} />
        </svg>
        <div className="tutorial-spotlight" aria-hidden="true" style={ring} />
      </>}
      <section ref={card} onKeyDown={onModalPortalKeyDown} className="tutorial-coach" style={{ left: placement.left, top: placement.top }} aria-label="Lesson coach"
        data-lesson={lesson.id} data-step={step.id} data-screen={step.screen} data-action={JSON.stringify(action)} data-recovery={control?.recovery || undefined} data-collapsed={collapsed || undefined}>
        <div className="tutorial-coach__top">
          <span className="tutorial-coach__count">{control?.recovery ? "Return to step" : `Step ${stepIndex + 1} of ${lesson.steps.length}`}</span>
          <IconButton size="sm" aria-label={collapsed ? "Expand coach" : "Minimize coach"} title={collapsed ? "Expand coach" : "Minimize coach"}
            onClick={() => setCollapsed(!collapsed)}><Icon name={collapsed ? "plus" : "minus"} size={14} /></IconButton>
        </div>
        <p className="tutorial-announcement" role="status" aria-live="polite" aria-atomic="true">
          Step {stepIndex + 1} of {lesson.steps.length}. {goal} {!control?.recovery && step.why && say(step.why)}
        </p>
        {!collapsed && <div className="tutorial-coach__body">
          <h2 ref={coachHeading} tabIndex={-1}>{goal}</h2>
          {!control?.recovery && step.why && <p className="tutorial-coach__why">{say(step.why)}</p>}
          {step.action.kind === "edit-file" && <PracticeFile action={step.action} />}
          {feedback && <p className="tutorial-coach__feedback" data-passed={passed || undefined} role={passed ? undefined : "status"}>{say(feedback)}</p>}
          {error && step.action.kind === "play" && <Button size="sm" onClick={() => runtime.retry()}>Retry plan</Button>}
          {sessionOnly && <p className="tutorial-notice">Progress is session only. <button onClick={() => downloadPractice(runtime)}>Download practice</button></p>}
          {controlError && <p className="tutorial-notice" role="alert">{controlError}</p>}
          <div className="tutorial-coach__bar" role="progressbar" aria-label="Lesson steps" aria-valuemin={0} aria-valuemax={lesson.steps.length} aria-valuenow={stepIndex + 1}>
            <span style={{ width: `${((stepIndex + 1) / lesson.steps.length) * 100}%` }} />
          </div>
          <div className="tutorial-coach__actions">
            <Button size="sm" disabled={stepIndex === 0} onClick={() => runtime.back()}>Back</Button>
            {wrap ? <Button size="sm" variant="primary" data-tutorial="finish" onClick={() => runtime.advance()}>Finish lesson</Button>
              : <Button size="sm" variant="primary" onClick={show}>Show me</Button>}
            <span className="tutorial-coach__hint">Moves on when you do it</span>
          </div>
          <div className="tutorial-coach__links"><button onClick={() => setResetLesson(lesson.id)}>Reset lesson</button><button onClick={() => runtime.advance(true)}>Skip step</button></div>
        </div>}
      </section>
    </> : null;
  // with no lesson open, the header's Back to Tempo is the way out.
  return <>
    {lesson && <div ref={pill} role="group" className="tutorial-pill" aria-label="Lesson" data-low={pillLow || undefined}>
      <span>Lesson · <strong>{say(lesson.title)}</strong></span>
      <Button size="sm" onClick={() => runtime.picker()}>Lessons</Button>
      <Button size="sm" onClick={() => exitLearn(runtime)}>Exit lesson</Button>
    </div>}
    {dialog?.isConnected ? createPortal(overlay, dialog) : overlay}
    {lesson && lesson.id === resetLesson && <div className="tutorial-reset"><Modal title="Reset lesson?" message="This clears the current attempt."
      onClose={() => setResetLesson(null)} footer={<>
        <Button onClick={() => setResetLesson(null)}>Cancel</Button>
        <Button variant="danger" onClick={() => { setResetLesson(null); runtime.open(lesson.id, true); }}>Reset lesson</Button>
      </>} /></div>}
  </>;
}

/** the coach's place at the stage's bottom right, above the footer and left of the lesson list. */
function coachCorner(height: number): Box {
  const stage = document.querySelector('[data-testid="app-main"]')?.getBoundingClientRect();
  const right = stage && stage.width > 0 ? stage.right : innerWidth;
  const bottom = stage && stage.height > 0 ? stage.bottom : innerHeight;
  return { left: Math.max(8, right - COACH_WIDTH - 20), top: Math.max(50, bottom - height - 20), width: COACH_WIDTH, height };
}

/** lesson text in the units and names the practice settings pick. */
function useSay(scope: LessonStep["unitsScope"] = "editor") {
  const measure = useMeasurements(scope);
  // lesson text writes the editor's names as {key} tokens, read in the names Simple names picks.
  const simple = useSettingsStore((s) => s.simpleNames);
  const robotCode = useSettingsStore((state) => state.robotCode[state.defaultLang]);
  const lang = useSettingsStore((state) => state.defaultLang);
  return (text: QuantityText) => withNames(withDestinationFiles(measure.text(text), lang, robotCode), simple);
}

function downloadPractice(runtime: TutorialRuntime): void {
  const url = URL.createObjectURL(new Blob([JSON.stringify(runtime.progress.value, null, 2)], { type: "application/json" }));
  const link = document.createElement("a"); link.href = url; link.download = "tempo-practice.json"; link.click();
  setTimeout(() => URL.revokeObjectURL(url), 0);
}

function exitLearn(runtime: TutorialRuntime): void {
  runtime.dispose();
  if (window.parent !== window) window.parent.postMessage({ type: "tempo-practice-exit", version: 1 }, location.origin);
  else location.assign("./");
}

/** why the last Restore practice failed, shown in the lesson list's head. */
const restoreState = createStore<{ error: string | null }>(() => ({ error: null }));

/** progress changes outside a store update, such as a save from another tab, still redraw the list. */
function useProgress(runtime: TutorialRuntime) {
  useStore(runtime.state, (state) => state.record);
  return useSyncExternalStore((changed) => runtime.progress.subscribe(changed), () => JSON.stringify(runtime.progress.value.lessons));
}

/** Learn's header: the way back to the editor, the title, how many lessons are done, and the practice backup buttons. */
export function LearnHeader({ runtime }: { runtime: TutorialRuntime }) {
  useProgress(runtime);
  const input = useRef<HTMLInputElement>(null);
  const lessons = availableLessons();
  const done = lessons.filter((item) => runtime.progress.value.lessons[item.id]?.completed).length;
  const lesson = useStore(runtime.state, (state) => state.lesson);
  return <>
    <Button className="learn-header__exit" data-lesson-active={!!lesson || undefined} iconLeft={<Icon name="arrow-left" />}
      onClick={() => exitLearn(runtime)}>Back to Tempo</Button>
    <h1 className="learn-header__title">Learn Tempo</h1>
    <span className="learn-header__count">{done} of {lessons.length} lessons done</span>
    <span className="learn-header__spacer" />
    {lesson && <div className="learn-header__lessons"><Button onClick={() => runtime.picker()}>Lessons</Button></div>}
    <div className="learn-header__backup">
      <Button onClick={() => downloadPractice(runtime)}>Download practice</Button>
      <Button onClick={() => input.current?.click()}>Restore practice</Button>
    </div>
    <input ref={input} type="file" hidden aria-label="Restore practice file" accept=".json,application/json" onChange={async (event) => {
      const file = event.currentTarget.files?.[0]; event.currentTarget.value = "";
      if (!file) return;
      const generation = runtime.state.getState();
      try {
        if (file.size > 256_000) throw new Error("Practice file is too large.");
        const restored = decodeProgress(await file.text());
        if (runtime.state.getState() !== generation) throw new Error("Practice changed while loading.");
        runtime.progress.value = restored; runtime.progress.save();
        if (restored.location) runtime.open(restored.location); else runtime.picker();
        restoreState.setState({ error: null });
      } catch { restoreState.setState({ error: "Choose a valid Tempo practice download. The current practice is unchanged." }); }
    }} />
  </>;
}

/** the lesson list on the right of Learn; a row opens its lesson. */
export function LessonPicker({ runtime }: { runtime: TutorialRuntime }) {
  useProgress(runtime);
  const say = useSay();
  const lesson = useStore(runtime.state, (state) => state.lesson);
  const sessionOnly = useStore(runtime.state, (state) => state.sessionOnly);
  const restoreError = useStore(restoreState, (state) => state.error);
  const notice = runtime.progress.notice ?? (sessionOnly ? "Progress is session only. Download practice keeps a copy." : null);
  const finished = useStore(runtime.state, (state) => state.finishedLesson);
  const lessons = availableLessons();
  const records = runtime.progress.value.lessons;
  const next = finished ? lessons[lessons.findIndex((item) => item.id === finished.id) + 1] : undefined;
  const inProgress = lessons.find((item) => records[item.id] && !attemptCompleted(item, records[item.id]));
  const suggested = inProgress ?? lessons.find((item) => !records[item.id]?.completed);
  const heading = useRef<HTMLHeadingElement>(null);
  const start = useRef<HTMLButtonElement>(null);
  useEffect(() => {
    if (!lesson) (start.current ?? heading.current)?.focus();
  }, [lesson, finished]);
  return <section className="learn-picker" aria-label="Choose a lesson" data-lesson-open={lesson ? true : undefined}>
    <div className="learn-picker__head">
      <h2 ref={heading} tabIndex={-1}>{finished ? "Lesson complete" : "Choose a lesson"}</h2>
      <p>Lessons run in a practice workspace, so your own paths and autos stay untouched.</p>
      {!lesson && (finished ? <div className="learn-picker__actions">
        {next && <Button ref={start} variant="primary" onClick={() => runtime.open(next.id, attemptCompleted(next, records[next.id]))}>Next lesson</Button>}
        <Button onClick={() => exitLearn(runtime)}>Back to your project</Button>
      </div> : suggested && <div className="learn-picker__actions">
        <Button ref={start} variant="primary" onClick={() => runtime.open(suggested.id)}>{inProgress ? "Resume" : "Start here"}: {say(suggested.title)}</Button>
      </div>)}
      {notice && <p className="tutorial-notice" role="status">{notice}</p>}
      {restoreError && <p className="tutorial-notice" role="alert">{restoreError}</p>}
    </div>
    <div className="learn-picker__list">{lessons.map((item, index) => {
      const saved = runtime.progress.value.lessons[item.id];
      const repeat = attemptCompleted(item, saved);
      const state = saved?.completed ? "completed" : saved ? "saved" : "new";
      return <button type="button" className="learn-lesson" key={item.id} data-state={state} aria-current={item.id === lesson?.id ? "true" : undefined}
        onClick={() => runtime.open(item.id, repeat)}>
        <span className="learn-lesson__number" aria-hidden={saved?.completed || undefined}>{saved?.completed ? "✓" : index + 1}</span>
        <span className="learn-lesson__text"><strong>{say(item.title)}</strong><span>{say(item.description)}</span>
          {saved?.completed && <span className="tutorial-announcement">Completed</span>}</span>
        <span className="learn-lesson__action">{repeat ? "Practice again" : saved ? "Resume" : "Start"}</span>
      </button>;
    })}</div>
  </section>;
}
