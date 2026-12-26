import { useSettingsStore } from "../features/settings/settingsStore";
import { act, cleanup, fireEvent, render, screen, within } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { Coach, LearnHeader, LessonPicker } from "./Coach";
import { TutorialRuntime } from "./runtime";
import { freshRecord, TutorialProgress } from "./progress";
import { LESSONS } from "./lessons";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";

const planner = () => ({ init: vi.fn(), parsePack: vi.fn(), planPreview: vi.fn(), loadPack: vi.fn(), planRouted: vi.fn() });
let runtime: TutorialRuntime;
beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg", speedUnit: undefined, accelerationUnit: undefined, robotUnits: "editor" }); localStorage.clear(); setWorkspaceActivity("practice"); });
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); });
it.each([false, true])("resumes an unfinished repeat with its completion badge (session only: %s)", (sessionOnly) => {
  const progress = sessionOnly ? new TutorialProgress(() => { throw new Error("Storage blocked"); }) : new TutorialProgress();
  const record = freshRecord(LESSONS[0]);
  record.checkpoints = Object.fromEntries(LESSONS[0].steps.map((step) => [step.id, "passed"])); record.completed = true;
  progress.value.lessons[LESSONS[0].id] = record; progress.save();
  runtime = new TutorialRuntime(planner(), progress); render(<><LessonPicker runtime={runtime} /><Coach runtime={runtime} /></>);
  fireEvent.click(screen.getByRole("button", { name: /First motion.*Practice again/ }));
  const attempt = runtime.state.getState().record!.attemptId; expect(attempt).not.toBe(record.attemptId);
  act(() => { useEditorStore.getState().moveWaypoint(1, 13.5, 5.8); });
  fireEvent.click(screen.getByRole("button", { name: "Lessons" }));
  expect(screen.getByRole("button", { name: /First motion.*Completed.*Resume/ })).toBeVisible();
  if (!sessionOnly) { cleanup(); runtime.dispose(); runtime = new TutorialRuntime(planner(), new TutorialProgress()); render(<><LessonPicker runtime={runtime} /><Coach runtime={runtime} /></>); }
  fireEvent.click(screen.getByRole("button", { name: /First motion.*Resume/ }));
  expect(useEditorStore.getState().waypoints[1].x).toBe(13.5);
  expect(runtime.state.getState().record).toMatchObject({ completed: true, attemptId: attempt, checkpoints: {} });
  expect(runtime.state.getState().passed).toBe(false);
});
it("resets practice and document history without changing another lesson", () => {
  runtime = new TutorialRuntime(planner()); runtime.open("first-motion"); runtime.advance(true); runtime.open("draw-route");
  render(<Coach runtime={runtime} />);
  act(() => { useEditorStore.getState().addWaypoint(9.5, 6); });
  fireEvent.click(screen.getByRole("button", { name: "Reset lesson" }));
  expect(useEditorStore.getState().waypoints).toHaveLength(3);
  fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
  expect(useEditorStore.getState().waypoints).toHaveLength(3);
  fireEvent.click(screen.getByRole("button", { name: "Reset lesson" }));
  fireEvent.click(within(screen.getByRole("dialog", { name: "Reset lesson?" })).getByRole("button", { name: "Reset lesson" }));
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
  expect(useEditorStore.getState().past).toHaveLength(0);
  expect(runtime.progress.value.lessons["first-motion"].checkpoints["open-tutorial-route"]).toBe("skipped");
});

it("marks the lesson list while a lesson runs, so it narrows and the field keeps its width", () => {
  runtime = new TutorialRuntime(planner());
  const view = render(<LessonPicker runtime={runtime} />);
  expect(screen.getByRole("region", { name: "Choose a lesson" })).not.toHaveAttribute("data-lesson-open");
  view.unmount();
  runtime.open("first-motion");
  render(<LessonPicker runtime={runtime} />);
  expect(screen.getByRole("region", { name: "Choose a lesson" })).toHaveAttribute("data-lesson-open");
});

it("leaves Learn from its header with or without a lesson, and shows the lesson pill only during a lesson", () => {
  const parent = Object.getOwnPropertyDescriptor(window, "parent");
  const postMessage = vi.fn();
  Object.defineProperty(window, "parent", { configurable: true, value: { postMessage } });
  try {
    runtime = new TutorialRuntime(planner());
    const view = render(<><LearnHeader runtime={runtime} /><Coach runtime={runtime} /></>);
    expect(screen.queryByRole("group", { name: "Lesson" })).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "Back to Tempo" }));
    expect(postMessage).toHaveBeenCalledWith({ type: "tempo-practice-exit", version: 1 }, location.origin);
    view.unmount(); runtime.dispose(); postMessage.mockClear();
    runtime = new TutorialRuntime(planner()); runtime.open("first-motion");
    render(<><LearnHeader runtime={runtime} /><Coach runtime={runtime} /></>);
    expect(screen.getByRole("group", { name: "Lesson" })).toHaveTextContent("First motion");
    fireEvent.click(screen.getByRole("button", { name: "Back to Tempo" }));
    expect(postMessage).toHaveBeenCalledWith({ type: "tempo-practice-exit", version: 1 }, location.origin);
  } finally {
    if (parent) Object.defineProperty(window, "parent", parent);
  }
});
