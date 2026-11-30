import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { RobotCodeScreen, ROBOT_CODE_SECTIONS } from "../features/robotCode/RobotCodeScreen";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { goalSatisfied } from "./goals";
import { LESSONS, seedPath } from "./lessons";
import { practiceStamp, seedPractice } from "./practiceWorkspace";
import { AutoBuilder } from "../features/autos/AutoBuilder";
import { PlannerContext } from "../planner/plannerContext";
import { TutorialRuntime } from "./runtime";
import type { PlannerService } from "../planner/types";
import { practiceState } from "./signals";
import { withDestinationFiles } from "../features/robotCode/where";
import { useSettingsStore } from "../features/settings/settingsStore";

const platform = vi.hoisted(() => ({ desktop: false }));
vi.mock("../platform/tauriBridge", async (load) => ({ ...await load<typeof import("../platform/tauriBridge")>(), isTauri: () => platform.desktop }));

const routePlan = (start: { x: number; y: number }, end: { x: number; y: number }) => {
  return { samples: new Float64Array([0, start.x, start.y, 0, 0, 2, end.x, end.y, 0, 0]), stride: 5, count: 2, duration: 2 };
};

const planner: PlannerService = {
  init: async () => {}, parsePack: async () => ({ length: 16.541, width: 8.0693, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }),
  planPreview: async ({ xs, ys }) => routePlan({ x: xs[0], y: ys[0] }, { x: xs.at(-1)!, y: ys.at(-1)! }),
  planRouted: async ({ start, targets }) => routePlan(start, targets.at(-1)!),
};

const lesson = LESSONS.find((lesson) => lesson.id === "save-and-deploy")!;
const sections = lesson.steps.filter((step) => step.target.includes("data-code-section"));
const copies = [
  { id: "copy-setup", section: "setup", right: "Copy" },
  { id: "copy-autos", section: "autos", right: "Copy" },
];
beforeEach(() => {
  localStorage.clear();
  setWorkspaceActivity("practice");
  seedPractice(seedPath(lesson.id), lesson.id);
  useEditorStore.getState().loadProject(seedPath(lesson.id));
  Object.defineProperty(navigator, "clipboard", { configurable: true, value: { writeText: vi.fn().mockResolvedValue(undefined) } });
});

it.each(["play", "rebuild", "done"])("keeps current auto planning evidence through %s without accepting new plans", async (action) => {
  const runtime = new TutorialRuntime(planner);
  try {
    runtime.open("autos", true, { view: "auto", id: "tutorial-auto" });
    runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "replay-auto" } }));
    render(<PlannerContext.Provider value={planner}><AutoBuilder /></PlannerContext.Provider>);
    const auto = useAutoEditorStore.getState();
    act(() => {
      auto.updateTyped("practice-return", { composerId: "tutorial-return" });
      auto.updateTyped("practice-wait", { seconds: 1.5 });
      auto.updateTyped("practice-run", { commandId: "practice-stow", estDurationS: 0.8 });
      auto.save();
    });
    const ready = () => waitFor(() => {
      expect(practiceState.getState().auto).toMatchObject({ stamp: practiceStamp(), routed: true });
      expect(practiceState.getState().auto!.timeline).toBe(useAutoEditorStore.getState().timeline);
    });
    await ready();
    if (action === "done") {
      act(() => auto.startPathEditing("practice-return"));
      await ready();
      fireEvent.click(screen.getByRole("button", { name: "Done" }));
      await ready();
    } else if (action === "rebuild") {
      act(() => auto.rebuildTimeline());
      await ready();
    }
    act(() => auto.setPlaying(true));
    await waitFor(() => expect(runtime.state.getState().passed).toBe(true));
    expect(practiceState.getState().auto!.timeline).toBe(useAutoEditorStore.getState().timeline);
    act(() => auto.setPlan("tutorial-route", { ...useAutoEditorStore.getState().plans.get("tutorial-route")!, duration: 3 }));
    expect(runtime.state.getState().passed).toBe(false);
    expect(practiceState.getState().auto!.timeline).not.toBe(useAutoEditorStore.getState().timeline);
  } finally { cleanup(); runtime.dispose(); }
});

afterEach(() => { cleanup(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });

describe.each([["web", false], ["desktop", true]] as const)("on the %s build", (_build, desktop) => {
  beforeEach(() => { platform.desktop = desktop; });
  afterEach(() => { platform.desktop = false; });

  it.each(sections)("$id completes only in its instructed Robot Code section", (step) => {
    render(<RobotCodeScreen />);
    for (const section of ROBOT_CODE_SECTIONS) {
      fireEvent.click(document.querySelector(`[data-code-section="${section.id}"]`)!);
      expect(goalSatisfied(lesson.id, step, seedPath(lesson.id))).toBe(step.target.includes(`"${section.id}"`));
    }
  });

  it.each(lesson.steps.filter((step) => step.access?.some((control) => control.target.includes("data-code-section"))))(
    "$id names the Robot Code tab it asks for", (step) => {
      render(<RobotCodeScreen />);
      const { lang, robotCode } = { lang: useSettingsStore.getState().defaultLang, robotCode: useSettingsStore.getState().robotCode };
      for (const control of step.access!.filter((entry) => entry.target.includes("data-code-section"))) {
        const tab = document.querySelector(control.target)!;
        const name = tab.querySelector(".rcode-frow__name")?.textContent ?? tab.textContent;
        expect(withDestinationFiles(control.goal, lang, robotCode[lang])).toBe(`Click ${name}.`);
      }
    });

  it.each(copies)("$id credits only its own Copy button among the unified code views", async ({ id, section, right }) => {
    const wrong = undefined as string | undefined;
    const step = lesson.steps.find((step) => step.id === id)!;
    useEditorStore.getState().setScreen({ view: "code", id: section });
    render(<RobotCodeScreen section={section} />);
    const passed = () => goalSatisfied(lesson.id, step, seedPath(lesson.id));
    expect(passed()).toBe(false);
    if (wrong) {
      await act(async () => fireEvent.click(screen.getByRole("button", { name: wrong })));
      expect(passed()).toBe(false);
    }
    await act(async () => fireEvent.click(screen.getByRole("button", { name: right })));
    expect(passed()).toBe(true);
  });
});

it.each(LESSONS.flatMap((lesson) => lesson.steps.filter((step) => step.target.includes('data-tutorial="path-done"'))
  .map((step) => ({ lesson: lesson.id, step }))))("$lesson Done keeps the instructed drive selected after path editing ends", ({ lesson, step }) => {
  seedPractice(seedPath(lesson), lesson);
  const editor = useAutoEditorStore.getState();
  editor.loadAuto(step.document!);
  useEditorStore.getState().setScreen({ view: "auto", id: step.document! });
  const passed = () => goalSatisfied(lesson, step, seedPath(lesson));
  expect(passed()).toBe(false);
  editor.selectNode(step.node!);
  expect(passed()).toBe(false);
  editor.finishPathEditing();
  expect(passed()).toBe(true);
  expect(useAutoEditorStore.getState().selectedNodeId).toBe(step.node);
  editor.selectNode(null);
  expect(passed()).toBe(false);
});
