import { UNIT_CHOICES } from "../test/quantityDrafts";
import { act, cleanup, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { PathCodeMode } from "../features/paths/PathCodeMode";
import { useSettingsStore } from "../features/settings/settingsStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { changeCode, codeValue } from "../test/codeView";
import { TutorialRuntime } from "./runtime";

let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice"); vi.useFakeTimers();
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.useRealTimers(); });

it.each(UNIT_CHOICES.flatMap((preferences) => (["java", "python", "cpp"] as const).map((language) => ({ language, preferences }))))(
  "detects parsed $language CodeMirror edits under $preferences without an input receipt", ({ language, preferences }) => {
  useSettingsStore.setState(preferences);
  runtime.open("code-round-trip");
  useSettingsStore.setState({ defaultLang: language });
  const x = language === "java" ? 8.5 : language === "python" ? 9 : 9.5;
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: language } }));
  render(<PathCodeMode issues={[]} active />);
  const editor = screen.getByRole("textbox", { name: "path code" });
  expect(editor).toHaveAttribute("contenteditable", "true");
  const source = codeValue(editor);
  changeCode(editor, source.replace(/\.to\(8,/, ".to(?,"));
  act(() => vi.advanceTimersByTime(150));
  expect(runtime.state.getState().passed).toBe(false);
  expect(useEditorStore.getState().waypoints[1].x).toBe(8);
  changeCode(editor, source.replace(/\.to\(8,/, `.to(${x},`));
  expect(runtime.state.getState().passed).toBe(false);
  act(() => vi.advanceTimersByTime(150));
  expect(useEditorStore.getState().waypoints[1].x).toBe(x);
  expect(runtime.state.getState().passed).toBe(true);
});

it.each(UNIT_CHOICES)("keeps the invalid-code instruction through deletion and retyping under %j", (preferences) => {
  useSettingsStore.setState(preferences);
  runtime.open("code-round-trip");
  useSettingsStore.setState({ defaultLang: "java" });
  useEditorStore.getState().moveWaypoint(1, 8.5, 4);
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "invalid" } }));
  render(<PathCodeMode issues={[]} active />);
  const editor = screen.getByRole("textbox", { name: "path code" });
  const source = codeValue(editor);
  for (const x of ["8.", "8", "", "7", "", "?"]) {
    changeCode(editor, source.replace(/\.to\(8\.5,/, `.to(${x},`));
    act(() => vi.advanceTimersByTime(400));
    expect(runtime.state.getState().passed, `argument ${JSON.stringify(x)}`).toBe(x === "?");
  }
  runtime.advance();
  expect(runtime.state.getState().record?.stepId).toBe("repair");
  expect(codeValue(editor)).toContain(".to(?, 4)");
});
