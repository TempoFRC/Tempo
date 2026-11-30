import { formatQuantityText, SI_UNITS } from "../units/measurements";
import { act, cleanup, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { Coach } from "./Coach";
import { TutorialRuntime } from "./runtime";
import { LESSONS } from "./lessons";
import { setWorkspaceActivity } from "../workspace/activity";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { NAMES, withNames } from "../vocabulary/names";
import { applyPracticePreferences } from "./practicePreferences";

const TOKEN = /\{[a-zA-Z]+\.[a-zA-Z]+(:lower)?\}/;

const planner = () => ({ init: vi.fn(), parsePack: vi.fn(), planPreview: vi.fn(), loadPack: vi.fn(), planRouted: vi.fn() });
let runtime: TutorialRuntime;
beforeEach(() => { localStorage.clear(); setWorkspaceActivity("practice"); useSettingsStore.setState({ simpleNames: false }); });
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); useSettingsStore.setState({ simpleNames: false }); });

it("reads lesson text in the parent's naming mode and follows changes while the course is open", () => {
  runtime = new TutorialRuntime(planner());
  runtime.open("auto-control");
  useAutoEditorStore.getState().loadAuto("tutorial-auto");
  useEditorStore.setState({ screen: { view: "auto", id: "tutorial-auto" } });
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "select-practice-check" } }));
  Element.prototype.scrollIntoView = vi.fn();
  render(<><div data-testid="step-practice-check"><button className="step__row">Check</button></div><Coach runtime={runtime} /></>);
  const { simple, code } = NAMES["check.step"];
  expect(screen.getByRole("heading", { level: 2 })).toHaveTextContent(`Click ${code} in Steps.`);
  act(() => applyPracticePreferences("?names=simple"));
  expect(screen.getByRole("heading", { level: 2 })).toHaveTextContent(`Click ${simple} in Steps.`);
});


it("leaves no token unread in any lesson or check message, in either form", () => {
  const text = LESSONS.flatMap((lesson) => [lesson.title, lesson.description, ...lesson.steps.flatMap((step) =>
    [step.title, step.why, step.goal, ...(step.access ?? []).map((control) => control.goal)])]);
  for (const simple of [false, true]) for (const line of text) expect(withNames(formatQuantityText(line, SI_UNITS), simple)).not.toMatch(TOKEN);
  for (const file of ["checks.ts", "extendedChecks.ts"]) {
    const source = readFileSync(join(dirname(fileURLToPath(import.meta.url)), file), "utf8");
    for (const [, key] of source.matchAll(/\{([a-zA-Z]+\.[a-zA-Z]+)(?::lower)?\}/g)) expect(Object.keys(NAMES), `${file} names {${key}}`).toContain(key);
  }
  runtime = new TutorialRuntime(planner());
});
