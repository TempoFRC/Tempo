import { UNIT_CHOICES } from "../../test/quantityDrafts";
import { codeValue, changeCode } from "../../test/codeView";
import { describe, it, expect, beforeEach, afterEach, vi } from "vitest";
import { render, screen, fireEvent, act, cleanup } from "@testing-library/react";
import { PathCodeMode } from "./PathCodeMode";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useEditorStore } from "./pathEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { generatePathSource } from "../../code/codegen";
import { setWorkspaceActivity } from "../../workspace/activity";
import { restoreCodeDrafts, captureCodeDrafts } from "../../tutorial/codeDrafts";
import { TutorialRuntime } from "../../tutorial/runtime";
import { PROGRESS_KEY } from "../../tutorial/progress";
import { EditorShell } from "../../app/EditorShell";

const path: PathProject = {
  id: "depot-run", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 1.55, y: 6.7, heading: { fixedRad: 0 } }, { x: 3.45, y: 6.65, heading: { fixedRad: 0 } }, { x: 4.7, y: 5.05, heading: { fixedRad: -0.7 } }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
};

describe("the path's Code mode", () => {
  const savedSettings = useSettingsStore.getState();
  let runtime: TutorialRuntime | undefined;
  beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "rad" });
    vi.useFakeTimers();
    localStorage.clear();
    setWorkspaceActivity("workspace");
    Object.defineProperty(navigator, "clipboard", { configurable: true, value: { writeText: vi.fn().mockResolvedValue(undefined) } });
    useProjectStore.setState({ paths: { [path.id]: path }, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState(useBindingsStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useEditorStore.getState().loadProject(path);
  });
  afterEach(() => {
    cleanup(); runtime?.dispose(); runtime = undefined;
    vi.unstubAllGlobals();
    setWorkspaceActivity("workspace");
    act(() => useSettingsStore.setState(savedSettings));
    vi.useRealTimers();
  });

  it("refreshes cached export diagnostics while retaining authored code across unit changes", () => {
    useEditorStore.getState().updateWaypoint(1, { x: 25.4 });
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: "path code" });
    const authored = codeValue(editor) + " // outside field";
    changeCode(editor, authored);
    act(() => vi.advanceTimersByTime(200));
    for (const preferences of [...UNIT_CHOICES, ...[...UNIT_CHOICES].reverse()]) {
      act(() => useSettingsStore.setState({ ...preferences, angularUnit: "rad" }));
      const quantity = preferences.units === "in" ? "1000 in" : "25.4 m";
      expect(screen.getByTestId("path-problems")).toHaveTextContent(`off the field (x = ${quantity})`);
      for (const name of ["Copy"]) {
        expect(screen.getByRole("button", { name })).toHaveAttribute("title", expect.stringContaining(`x = ${quantity}`));
      }
      expect(codeValue(editor)).toBe(authored);
    }
  });

  it("shows the Composer statement as the editable region", () => {
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    expect(codeValue(editor)).toContain("Composer depotRun = Composer\n    .startAt(new Pose2d(1.55, 6.7, new Rotation2d(0)))");
    expect(codeValue(editor)).toContain(".to(4.7, 5.05, new Rotation2d(-0.7))");
  });

  it.each(["invalid", "pending repair", "pending edit"])("keeps the %s draft in Java until accepted, then regenerates and exports Python", async (phase) => {
    useSettingsStore.setState({ defaultLang: "java", codebaseDir: "" });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
      id: "intake", label: "Intake", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "intakeCommand()", python: "intake_command()", cpp: "makeIntakeCommand" },
    }] } });
    useEditorStore.getState().updateWaypoint(1, { events: [{ id: "event", name: "Intake", phase: "during" }] });
    const writeText = vi.fn().mockResolvedValue(undefined);
    vi.stubGlobal("navigator", { clipboard: { writeText } });
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: "path code" }) as HTMLElement;
    const valid = codeValue(editor).replace(".to(3.45,", ".to(3.9,");
    expect(valid).toContain(".run(0, 1, intakeCommand())");
    const broken = valid + "\n.invalidCall(";
    if (phase !== "pending edit") {
      changeCode(editor, broken);
      act(() => vi.advanceTimersByTime(200));
    }
    if (phase !== "invalid") changeCode(editor, valid);
    expect(codeValue(editor)).toBe(phase === "invalid" ? broken : valid);
    for (const name of ["Copy"]) {
      const button = screen.getByRole("button", { name });
      expect(button).toBeDisabled();
      fireEvent.click(button);
    }
    expect(writeText).not.toHaveBeenCalled();
    if (phase === "invalid") changeCode(editor, valid);
    act(() => vi.advanceTimersByTime(200));
    expect(codeValue(editor)).toBe(valid);
    expect(screen.queryByRole("alert")).not.toBeInTheDocument();
    expect(useEditorStore.getState().waypoints[1].x).toBe(3.9);
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(writeText.mock.lastCall?.[0]).toContain(".run(0, 1, intakeCommand())");
    act(() => useSettingsStore.getState().update({ defaultLang: "python" }));
    expect(codeValue(editor)).toContain(".run(0, 1, intake_command())");
    expect(codeValue(editor)).not.toContain("intakeCommand");
    expect(codeValue(editor)).toContain(".to(3.9,");
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    await act(async () => {
      fireEvent.click(screen.getByRole("button", { name: "Copy" }));
      fireEvent.click(screen.getByRole("button", { name: "Copy" }));
    });
    expect(writeText.mock.lastCall?.[0]).toBe(codeValue(editor));
    expect(navigator.clipboard.writeText).toHaveBeenLastCalledWith(codeValue(editor));
  });

  it.each(["java", "python", "cpp"])("keeps off-field %s code editable across Waypoints and repairs export", (lang) => {
    act(() => useSettingsStore.setState({ defaultLang: lang as "java" | "python" | "cpp" }));
    const mode = (active: boolean) => <EditorShell header={null} mode={active ? "code" : "list"}
      onModeChange={vi.fn()} listLabel="Waypoints" properties={<p>Waypoints</p>} canvas={null}
      code={<PathCodeMode issues={[]} active={active} />} />;
    const view = render(mode(true));
    const editor = screen.getByRole("textbox", { name: "path code" }) as HTMLElement;
    const valid = codeValue(editor);
    const invalid = valid.replace(".to(3.45,", ".to(85,");
    changeCode(editor, invalid);
    act(() => vi.advanceTimersByTime(200));
    expect(screen.getByRole("textbox", { name: "path code" })).toBe(editor);
    expect(editor).toBeVisible();
    expect(editor).toBeEnabled();
    expect(editor).not.toHaveAttribute("readonly");
    expect(codeValue(editor)).toBe(invalid);
    expect(screen.getByTestId("path-problems")).toHaveTextContent("off the field (x = 85 m)");
    expect(screen.getByTestId("gutter-error")).toHaveTextContent(String(invalid.split("\n").findIndex((line) => line.includes(".to(85,")) + 1));
    for (const name of ["Copy"]) {
      expect(screen.getByRole("button", { name })).toBeDisabled();
      expect(screen.getByRole("button", { name })).toHaveAttribute("title", expect.stringContaining("off the field"));
    }
    view.rerender(mode(false));
    view.rerender(mode(true));
    expect(screen.getByRole("textbox", { name: "path code" })).toBe(editor);
    expect(codeValue(editor)).toBe(invalid);
    changeCode(editor, valid);
    act(() => vi.advanceTimersByTime(200));
    expect(useEditorStore.getState().waypoints[1].x).toBe(3.45);
    expect(screen.queryByTestId("path-problems")).not.toBeInTheDocument();
    expect(screen.queryByTestId("gutter-error")).not.toBeInTheDocument();
    for (const name of ["Copy"]) expect(screen.getByRole("button", { name })).toBeEnabled();
    changeCode(editor, invalid);
    act(() => vi.advanceTimersByTime(200));
    act(() => useEditorStore.getState().undo());
    expect(codeValue(editor)).toBe(valid);
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
  });

  it("keeps an authored comment when Simple names changes, and reads the export's messages in the new names", () => {
    useSettingsStore.setState({ defaultLang: "java", simpleNames: false });
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: "path code" }) as HTMLElement;
    const authored = codeValue(editor).replace(".to(3.45,", "// the wide line around the hub\n    .to(3.45,");
    changeCode(editor, authored);
    act(() => vi.advanceTimersByTime(200));
    expect(codeValue(editor)).toBe(authored);
    act(() => useSettingsStore.getState().update({ simpleNames: true }));
    expect(codeValue(editor)).toBe(authored);
    act(() => useSettingsStore.getState().update({ simpleNames: false }));
    expect(codeValue(editor)).toBe(authored);
    // a keep-in the export cannot write names it in the form Simple names picks, and follows a change.
    act(() => useEditorStore.getState().updateWaypoint(1, { keepIn: { kind: "near", id: "hub", distM: 1 } }));
    expect(screen.getByTestId("path-problems")).toHaveTextContent("Stay within 'near zone'");
    const text = codeValue(editor);
    act(() => useSettingsStore.getState().update({ simpleNames: true }));
    expect(screen.getByTestId("path-problems")).toHaveTextContent("Keep-in 'near zone'");
    expect(codeValue(editor)).toBe(text);
  });

  it("preserves a syntax-error draft when switching to Waypoints and back", () => {
    const view = render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: "path code" }) as HTMLElement;
    const invalid = codeValue(editor) + "\n.invalidCall(";
    changeCode(editor, invalid);
    view.rerender(<PathCodeMode issues={[]} active={false} />);
    view.rerender(<PathCodeMode issues={[]} active />);
    expect(codeValue(editor)).toBe(invalid);
    expect(screen.getByRole("alert")).toBeVisible();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
  });

  it.each(["java", "python", "cpp"] as const)("renders the off-field document after undo, redo and reopening in %s", (lang) => {
    act(() => useSettingsStore.setState({ defaultLang: lang }));
    const view = render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: "path code" }) as HTMLElement;
    changeCode(editor, codeValue(editor).replace(".to(3.45,", ".to(85,"));
    act(() => vi.advanceTimersByTime(200));
    expect(useEditorStore.getState().waypoints[1].x).toBe(85);
    act(() => useEditorStore.getState().undo());
    expect(codeValue(editor)).toContain(".to(3.45,");
    act(() => useEditorStore.getState().redo());
    expect(useEditorStore.getState().waypoints[1].x).toBe(85);
    expect(codeValue(editor)).toContain(".to(85,");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.getByTestId("gutter-error")).toBeInTheDocument();
    view.rerender(<PathCodeMode issues={[]} active={false} />);
    view.rerender(<PathCodeMode issues={[]} active />);
    expect(codeValue(editor)).toContain(".to(85,");
    view.unmount();
    render(<PathCodeMode issues={[]} active />);
    const reopened = screen.getByRole("textbox", { name: "path code" }) as HTMLElement;
    expect(codeValue(reopened)).toContain(".to(85,");
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
    changeCode(reopened, codeValue(reopened).replace(".to(85,", ".to(3.45,"));
    act(() => vi.advanceTimersByTime(200));
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
  });

  it("refreshes waypoint edits after a pending code edit settles on leaving Code", () => {
    const view = render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: "path code" }) as HTMLElement;
    changeCode(editor, codeValue(editor).replace(".to(3.45,", ".to(8.5,"));
    view.rerender(<PathCodeMode issues={[]} active={false} />);
    expect(useEditorStore.getState().waypoints[1].x).toBe(8.5);
    act(() => useEditorStore.getState().updateWaypoint(1, { x: 4 }));
    view.rerender(<PathCodeMode issues={[]} active />);
    expect(codeValue(editor)).toContain(".to(4,");
    expect(codeValue(editor)).not.toContain(".to(8.5,");
  });

  it.each([true, false])("applies a valid saved practice draft before enabling Copy (pending: %s)", async (pending) => {
    setWorkspaceActivity("practice");
    const draft = generatePathSource(path, "java").source.replace(".to(3.45, 6.65", ".to(8.5, 6.65");
    restoreCodeDrafts({ [`${path.id}:java`]: { document: path.id, language: "java", text: draft, valid: !pending, pending } });
    const writeText = vi.fn().mockResolvedValue(undefined);
    vi.stubGlobal("navigator", { clipboard: { writeText } });
    render(<PathCodeMode issues={[]} active />);
    expect(codeValue((screen.getByLabelText("path code") as HTMLElement))).toContain(".to(8.5, 6.65");
    expect(useEditorStore.getState().waypoints[1].x).toBe(8.5);
    expect(useEditorStore.getState().codeBlocked).toBe(false);
    expect(captureCodeDrafts()).toEqual({});
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(writeText.mock.calls[0][0]).toContain(".to(8.5, 6.65");
  });

  it.each(["exit", "reload"])("flushes a pending lesson edit before %s saves progress and resumes the same geometry", (exit) => {
    setWorkspaceActivity("practice");
    runtime = new TutorialRuntime({ init: vi.fn(), loadPack: vi.fn(), parsePack: vi.fn(), planRouted: vi.fn(), planPreview: vi.fn() });
    runtime.open("code-round-trip");
    const view = render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    changeCode(editor, codeValue(editor).replace(".to(8, 4)", ".to(8.5, 4)"));
    expect(useEditorStore.getState().waypoints[1].x).toBe(8);
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    act(() => {
      if (exit === "reload") window.dispatchEvent(new Event("pagehide"));
      runtime!.dispose();
    });
    const saved = JSON.parse(localStorage.getItem(PROGRESS_KEY)!).lessons["code-round-trip"];
    expect(saved.draft.waypoints[1].x).toBe(8.5);
    expect(saved.codeDrafts).toEqual({});
    view.unmount();
    runtime = new TutorialRuntime({ init: vi.fn(), loadPack: vi.fn(), parsePack: vi.fn(), planRouted: vi.fn(), planPreview: vi.fn() });
    runtime.open("code-round-trip");
    render(<PathCodeMode issues={[]} active />);
    expect(codeValue((screen.getByLabelText("path code") as HTMLElement))).toContain(".to(8.5, 4)");
    expect(useEditorStore.getState().waypoints[1].x).toBe(8.5);
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    expect(Object.keys(localStorage)).toEqual([PROGRESS_KEY]);
  });

  it("resumes an invalid pending lesson draft with Copy and document editing still blocked", () => {
    setWorkspaceActivity("practice");
    const text = generatePathSource(path, "java").source + "\n.invalidCall(";
    restoreCodeDrafts({ [`${path.id}:java`]: { document: path.id, language: "java", text, valid: false, pending: true } });
    render(<PathCodeMode issues={[]} active />);
    expect(useEditorStore.getState().waypoints[1].x).toBe(3.45);
    expect(codeValue((screen.getByLabelText("path code") as HTMLElement))).toBe(text);
    expect(useEditorStore.getState().codeBlocked).toBe(true);
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(captureCodeDrafts()[`${path.id}:java`]).toMatchObject({ text, valid: false });
  });

  it("does not apply an old pending draft to a different path loaded before unmount", () => {
    const view = render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    changeCode(editor, codeValue(editor).replace(".to(3.45, 6.65", ".to(8.5, 6.65"));
    act(() => {
      const next = { ...path, id: "another-path" };
      useProjectStore.getState().addPath(next);
      useEditorStore.getState().loadProject(next);
      view.unmount();
    });
    expect(useEditorStore.getState().pathId).toBe("another-path");
    expect(useEditorStore.getState().waypoints[1].x).toBe(3.45);
  });

  it.each(["pagehide", "unmount"].flatMap((exit) => [false, true].map((settled) => ({ exit, settled }))))(
    "flushes normal code on $exit (parsed: $settled) and reloads matching text, geometry and Copy output", async ({ exit, settled }) => {
    const writeText = vi.fn().mockResolvedValue(undefined);
    vi.stubGlobal("navigator", { clipboard: { writeText } });
    const view = render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    changeCode(editor, codeValue(editor).replace(".to(3.45, 6.65", ".to(8.5, 6.65"));
    expect(useEditorStore.getState().waypoints[1].x).toBe(3.45);
    if (settled) act(() => vi.advanceTimersByTime(120));
    if (exit === "pagehide") {
      act(() => window.dispatchEvent(new Event("pagehide")));
      expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!)[path.id].waypoints[1].x).toBe(8.5);
    }
    view.unmount();
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useProjectStore.setState({ paths: {}, hydrated: false });
    await useProjectStore.getState().hydrate();
    expect(useProjectStore.getState().paths[path.id]?.waypoints[1].x).toBe(8.5);
    useEditorStore.getState().loadProject(useProjectStore.getState().paths[path.id]);
    render(<PathCodeMode issues={[]} active />);
    expect(codeValue((screen.getByLabelText("path code") as HTMLElement))).toContain(".to(8.5, 6.65");
    expect(useEditorStore.getState().waypoints[1].x).toBe(8.5);
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(writeText.mock.calls[0][0]).toContain(".to(8.5, 6.65");
    expect(localStorage.getItem(PROGRESS_KEY)).toBeNull();
  });

  it("refreshes code when only robot-default inheritance changes", () => {
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    expect(codeValue(editor)).toContain(".limits(4.5, 3, 8.1)");
    act(() => useEditorStore.setState({ robotLimits: true }));
    expect(codeValue(editor)).not.toContain(".limits(");
    act(() => useEditorStore.setState({ robotLimits: false }));
    expect(codeValue(editor)).toContain(".limits(4.5, 3, 8.1)");
  });

  it("refreshes preset code when robot hardware or configured caps change", () => {
    const presetPath: PathProject = { ...path, waypoints: path.waypoints.map((w, index) => index === 0 ? w
      : { ...w, preset: "CAREFUL", inheritLimits: index > 1 }) };
    useSettingsStore.setState({ autoPathLimits: true });
    useEditorStore.getState().loadProject(presetPath);
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    expect(codeValue(editor)).toContain(".limits(4.79, 7.937, 7.937)");
    // CAREFUL takes 95% of the 12 V speed
    act(() => useRobotStore.setState({ config: { ...useRobotStore.getState().config, driveSpeedAt12V: "4.8" } }));
    expect(codeValue(editor)).toContain(".limits(4.56, 7.937, 7.937)");
    expect(codeValue(editor)).toBe(generatePathSource(useEditorStore.getState().currentProject()!, "java").source);
    // under 1 / 1 / 1 defaults the level is the robot's own CAREFUL to the digit, and is named
    act(() => useSettingsStore.setState({ autoPathLimits: false, maxV: 1, maxA: 1, maxC: 1 }));
    expect(codeValue(editor)).toContain(".speed(Speed.CAREFUL)");
    expect(codeValue(editor)).not.toContain(".limits(");
    expect(codeValue(editor)).toBe(generatePathSource(useEditorStore.getState().currentProject()!, "java").source);
  });

  it("refreshes limits when only one default source changes", () => {
    // a path on the robot's defaults writes them where a leg without limits follows one with its own
    useSettingsStore.setState({ autoPathLimits: { maxV: false, maxA: false, maxC: false }, maxV: 4, maxA: 3, maxC: 5 });
    useEditorStore.getState().loadProject({ ...path, robotLimits: true, waypoints: path.waypoints.map((w, index) => index === 1 ? { ...w, maxVel: 1 } : w) });
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    expect(codeValue(editor)).toContain(".limits(4, 3, 5)");

    act(() => useSettingsStore.setState({ autoPathLimits: { maxV: false, maxA: false, maxC: true } }));

    expect(useSettingsStore.getState()).toMatchObject({ maxV: 4, maxA: 3, maxC: 5 });
    // with a custom acceleration, the calculated centripetal limit is that acceleration
    expect(codeValue(editor)).toContain(".limits(4, 3, 3)");
    expect(codeValue(editor)).not.toContain(", 5)");
    expect(codeValue(editor)).toBe(generatePathSource(useEditorStore.getState().currentProject()!, "java").source);
  });

  it("writes no limits for a path on the robot's defaults and keeps the entered defaults in the document", () => {
    // a 20 m/s^2 centripetal default is above grip: the path runs the robot's Speed.FULL
    useSettingsStore.setState({ autoPathLimits: { maxV: false, maxA: false, maxC: false }, maxV: 4, maxA: 3, maxC: 20 });
    useEditorStore.getState().loadProject({ ...path, robotLimits: true });
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    expect(codeValue(editor)).not.toContain(".limits(");
    expect(useEditorStore.getState().currentProject()).toMatchObject({ maxV: 4, maxA: 3, maxC: 20, robotLimits: true });
    act(() => useSettingsStore.setState({ maxV: 2.5 }));
    expect(codeValue(editor)).not.toContain(".limits(");
    expect(useEditorStore.getState().currentProject()).toMatchObject({ maxV: 2.5, maxA: 3, maxC: 20, robotLimits: true });
  });

  it.each(["java", "python", "cpp"])("saves a %s declaration name without renaming the saved path", (language) => {
    act(() => useSettingsStore.setState({ defaultLang: language as "java" | "python" | "cpp" }));
    render(<PathCodeMode issues={[]} active />);
    expect(screen.queryByRole("button", { name: "Export options" })).not.toBeInTheDocument();
    const editor = screen.getByLabelText("path code") as HTMLElement;
    changeCode(editor, codeValue(editor).replace(/\w+ =/, "My_Depot ="));
    act(() => vi.advanceTimersByTime(200));
    expect(useEditorStore.getState().codeName).toBe("My_Depot");
    expect(useEditorStore.getState().pathName).toBe("Depot Run");
    expect(useEditorStore.getState().past).toHaveLength(1);
    for (const lang of ["java", "python", "cpp"]) {
      act(() => useSettingsStore.getState().update({ defaultLang: lang as "java" | "python" | "cpp" }));
      expect(codeValue((screen.getByLabelText("path code") as HTMLElement))).toContain("My_Depot =");
    }
    act(() => useEditorStore.getState().saveProject());
    expect(useProjectStore.getState().paths[path.id]).toMatchObject({ name: "Depot Run", codeName: "My_Depot" });
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().codeName).toBeUndefined();
    expect(codeValue((screen.getByLabelText("path code") as HTMLElement))).toContain("depotRun =");
    act(() => useEditorStore.getState().redo());
    expect(codeValue(editor)).toContain("My_Depot =");
    act(() => useEditorStore.getState().loadProject(useProjectStore.getState().paths[path.id]));
    expect(codeValue(editor)).toContain("My_Depot =");
  });

  it("does not apply a declaration rename while the code is pending or invalid", () => {
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    const valid = codeValue(editor).replace("depotRun =", "My_Depot =");
    const invalid = `${valid}\n.invalidCall(`;
    changeCode(editor, invalid);
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(useEditorStore.getState().codeName).toBeUndefined();
    act(() => vi.advanceTimersByTime(200));
    expect(useEditorStore.getState().codeName).toBeUndefined();
    expect(codeValue(editor)).toBe(invalid);
    changeCode(editor, valid);
    act(() => vi.advanceTimersByTime(200));
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    expect(useEditorStore.getState().codeName).toBe("My_Depot");
  });

  it("restores the collision-free default by editing the declaration", () => {
    const named = structuredClone(path);
    named.name = "Intake";
    named.codeName = "Opening";
    named.waypoints[1].events = [{ id: "before", phase: "before", name: "intake" }];
    useProjectStore.setState({ paths: { [named.id]: named } });
    useEditorStore.getState().loadProject(named);
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    changeCode(editor, codeValue(editor).replace("Opening =", "intake_2 ="));
    act(() => vi.advanceTimersByTime(200));
    expect(codeValue(editor)).toContain("Composer intake_2 =");
    expect(useEditorStore.getState().codeName).toBeUndefined();
  });

  it("quantizes sub-millimeter crossing depth on load", () => {
    const broken = structuredClone(path);
    broken.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: Number.MIN_VALUE }];
    const unrelated = { ...structuredClone(path), id: "unrelated" };
    useProjectStore.setState({ paths: { [broken.id]: broken, unrelated } });
    useEditorStore.getState().loadProject(broken);
    render(<PathCodeMode issues={[]} active />);
    expect(screen.queryByText(/cannot be represented as a crossing depth/i)).toBeNull();
    expect(useEditorStore.getState().waypoints[1].crossings?.[0].allowanceM).toBe(0);
    expect(useProjectStore.getState().paths.unrelated).toEqual(unrelated);
  });

  it("moving a leg in code moves the waypoint, as one undo step", () => {
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    changeCode(editor, codeValue(editor).replace(".to(3.45, 6.65, new Rotation2d(0))", ".to(3.9, 6.2, new Rotation2d(0))"));
    act(() => { vi.advanceTimersByTime(200); });
    const wps = useEditorStore.getState().waypoints;
    expect(wps[1]).toMatchObject({ x: 3.9, y: 6.2 });
    expect(wps).toHaveLength(3);
    expect(useEditorStore.getState().past.length).toBe(1);
    act(() => useEditorStore.getState().undo());
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 3.45, y: 6.65 });
  });

  it("the caret follows the selected waypoint and vice versa", () => {
    render(<PathCodeMode issues={[]} active />);
    act(() => useEditorStore.getState().select(2));
    // the highlight layer tints the selected leg's line; the last `.to(` is leg 2.
    const editor = screen.getByLabelText("path code") as HTMLElement;
    const legLine = codeValue(editor).split("\n").findIndex((l) => l.includes(".to(4.7, 5.05"));
    expect(legLine).toBeGreaterThan(0);
  });

  it("a broken leg pins the line and leaves the path alone", () => {
    render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    changeCode(editor, codeValue(editor).replace(".to(4.7, 5.05, new Rotation2d(-0.7))", ".to(4.7, 5.05, new Rotation2d(-0.7)"));
    act(() => { vi.advanceTimersByTime(200); });
    expect(useEditorStore.getState().waypoints[2]).toMatchObject({ x: 4.7, y: 5.05 });
    expect(screen.getByRole("alert")).toHaveTextContent(/Line \d+/);
    expect(screen.getByTestId("gutter-error")).toBeInTheDocument();
  });

  it("tracks an invalid code draft until repaired and clears the guard on unmount", () => {
    const { unmount } = render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    const valid = codeValue(editor);
    changeCode(editor, valid + "\n.invalidCall(");
    act(() => { vi.advanceTimersByTime(200); });
    expect(useEditorStore.getState().codeBlocked).toBe(true);
    changeCode(editor, valid);
    act(() => { vi.advanceTimersByTime(200); });
    expect(useEditorStore.getState().codeBlocked).toBe(false);
    changeCode(editor, valid + "\n.invalidCall(");
    act(() => { vi.advanceTimersByTime(200); });
    expect(useEditorStore.getState().codeBlocked).toBe(true);
    unmount();
    expect(useEditorStore.getState().codeBlocked).toBe(false);
  });

  it("blocks through the debounce, and marks the draft invalid only once a parse fails", () => {
    const { unmount } = render(<PathCodeMode issues={[]} active />);
    const editor = screen.getByLabelText("path code") as HTMLElement;
    const valid = codeValue(editor);
    const flags = () => { const { codeBlocked, codeInvalid } = useEditorStore.getState(); return { codeBlocked, codeInvalid }; };
    changeCode(editor, valid + "\n.invalidCall(");
    expect(flags()).toEqual({ codeBlocked: true, codeInvalid: false });
    act(() => { vi.advanceTimersByTime(200); });
    expect(flags()).toEqual({ codeBlocked: true, codeInvalid: true });
    // a fix still waiting to parse keeps the draft invalid until the parse succeeds.
    changeCode(editor, valid);
    expect(flags()).toEqual({ codeBlocked: true, codeInvalid: true });
    act(() => { vi.advanceTimersByTime(200); });
    expect(flags()).toEqual({ codeBlocked: false, codeInvalid: false });
    changeCode(editor, valid + "\n.invalidCall(");
    act(() => { vi.advanceTimersByTime(200); });
    unmount();
    expect(flags()).toEqual({ codeBlocked: false, codeInvalid: false });
  });

  it("reports clipboard failures and clears them after a successful copy", async () => {
    vi.mocked(navigator.clipboard.writeText).mockRejectedValueOnce(new Error("denied"));
    render(<PathCodeMode issues={[]} active />);
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(screen.getByRole("alert")).toHaveTextContent("Copy failed");
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(screen.queryByRole("alert")).not.toBeInTheDocument();
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
  });
});
