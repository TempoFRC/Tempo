import { codeValue } from "../test/codeView";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ROBOT } from "./testFixtures";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useProjectStore, type AutoProject } from "../workspace/projectStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { AutoCodeMode } from "../features/autos/AutoCodeMode";

beforeEach(() => {
  vi.useFakeTimers();
  localStorage.clear();
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), defaultLang: "java" }, true);
  useRobotStore.setState({ config: { ...structuredClone(ROBOT), commands: [] }, hydrated: true });
  useBindingsStore.setState({
    ...useBindingsStore.getInitialState(), hydrated: true,
    bindings: { version: 1, sensors: [], commands: [
      { id: "score", label: "Score", effect: { kind: "none" }, driveOwnership: "none",
        codeRefs: { java: "scoreCommand", python: "score_command", cpp: "makeScore" } },
      { id: "unused", label: "Unused", effect: { kind: "none" }, driveOwnership: "none",
        codeRefs: { java: "", python: "bad()x", cpp: "" } },
    ] },
  }, true);
  const auto: AutoProject = {
    id: "auto", name: "Auto", createdAt: 0, updatedAt: 0, semanticRevision: 0,
    root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "command", id: "step", commandId: "score" }] },
  };
  useProjectStore.setState({ paths: {}, autos: { auto }, hydrated: true });
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useAutoEditorStore.getState().loadAuto("auto");
});

afterEach(() => vi.useRealTimers());

describe("auto code mode with workspace command bindings", () => {
  it("exports used command code names while incomplete unused bindings do not block it", () => {
    render(<AutoCodeMode issues={[]} active />);
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    expect(codeValue((screen.getByLabelText("Auto code, editable") as HTMLElement))).toContain(".then(scoreCommand)");
    expect(screen.getByTestId("code-view")).not.toHaveTextContent("Unused");
  });

  it("re-emits after a code name edit without changing the auto revision", () => {
    render(<AutoCodeMode issues={[]} active />);
    act(() => useBindingsStore.setState((state) => ({ bindings: {
      ...state.bindings, commands: state.bindings.commands.map((command) => command.id === "score"
        ? { ...command, label: "Score high", codeRefs: { ...command.codeRefs, java: "scoreHigh" } } : command),
    } })));
    expect(codeValue((screen.getByLabelText("Auto code, editable") as HTMLElement))).toContain(".then(scoreHigh)");
    expect(useAutoEditorStore.getState().auto?.semanticRevision).toBe(0);
    expect(useAutoEditorStore.getState().auto?.root.children[0]).toEqual({ kind: "command", id: "step", commandId: "score" });
  });

  it("blocks only the selected language and navigates code name issues to the exact command", () => {
    useBindingsStore.setState((state) => ({ bindings: { ...state.bindings,
      commands: state.bindings.commands.map((command) => ({ ...command, codeRefs: { ...command.codeRefs, python: "" } })),
    } }));
    render(<AutoCodeMode issues={[]} active />);
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    // the code's language is set on the Code screen.
    act(() => useSettingsStore.getState().update({ defaultLang: "python" }));
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.queryByRole("button", { name: "Open Robot" })).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "Open in Library" }));
    expect(useEditorStore.getState().screen).toEqual({ view: "commands", id: "score" });
  });

  it("removes stale generated output after a used command is deleted", () => {
    render(<AutoCodeMode issues={[]} active />);
    act(() => useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] } }));
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.queryByTestId("code-scaffold")).toBeNull();
    expect(useProjectStore.getState().autos.auto.root.children[0]).toEqual({ kind: "command", id: "step", commandId: "score" });
  });
});
