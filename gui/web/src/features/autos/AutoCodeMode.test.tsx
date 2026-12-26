import { changeCode, codeValue, selectCode, codeSelection } from "../../test/codeView";

import { describe, it, expect, beforeEach, afterEach, vi } from "vitest";
import { render, screen, fireEvent, act, cleanup, within } from "@testing-library/react";
import { AutoCodeMode } from "./AutoCodeMode";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useSettingsStore } from "../settings/settingsStore";
import type { AutoError } from "./validate";
import { EditorShell } from "../../app/EditorShell";
import { insertedDestinations } from "../../test/destinations";
import { defaultDestinations } from "../robotCode/destinations";
import * as router from "../../app/router";

const preview = () => screen.getByTestId("code-view");
/** the editable code's label: the auto's name. */
const EDITOR = "Depot Sweep code, editable";
/** the code's language, which the Code screen sets for every document. */
const setLanguage = (lang: string) => act(() => useSettingsStore.getState().update({ defaultLang: lang as "java" | "python" | "cpp" }));
/** what Copy puts on the clipboard: the auto with every definition the file does not have yet. */
const copied = (): string => {
  fireEvent.click(screen.getByRole("button", { name: "Copy" }));
  return vi.mocked(navigator.clipboard.writeText).mock.calls.at(-1)?.[0] as string;
};

const path = (id: string, name: string): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: { fixedRad: 0 } }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
});

/** a default definition name: snake_case in Python, lowerCamel elsewhere. */
const S = (language: string, camel: string) => language === "python" ? camel.replace(/[A-Z]/g, (c) => `_${c.toLowerCase()}`) : camel;

describe("the auto's Code mode", () => {
  beforeEach(() => {
    vi.useFakeTimers();
    localStorage.clear();
    useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), defaultLang: "java", codebaseDir: "", codebaseFile: "" }, true);
    Object.defineProperty(navigator, "clipboard", { configurable: true, value: { writeText: vi.fn().mockResolvedValue(undefined) } });
    const p1 = path("depot-run", "Depot Run"), p2 = path("collect", "Collect Balls");
    useProjectStore.setState({ paths: { [p1.id]: p1, [p2.id]: p2 }, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState(useBindingsStore.getInitialState(), true);
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    const a = useProjectStore.getState().newAuto("Depot Sweep");
    useProjectStore.getState().updateAuto(a.id, {
      root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "s1", composerId: p1.id }] },
    });
    useSettingsStore.setState({ units: "m", angularUnit: "rad", massUnit: "kg" });
    useAutoEditorStore.getState().loadAuto(a.id);
  });
  afterEach(() => { cleanup(); vi.unstubAllGlobals(); vi.useRealTimers(); });

  it("keeps an authored comment when Simple names changes", () => {
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    const authored = codeValue(editor).replace(".drive(depotRun)", ".drive(depotRun) // the long way round the hub\n    .wait(Seconds.of(1.5))");
    expect(authored).not.toBe(codeValue(editor));
    changeCode(editor, authored);
    act(() => vi.advanceTimersByTime(200));
    expect(codeValue(editor)).toBe(authored);
    act(() => useSettingsStore.getState().update({ simpleNames: true }));
    expect(codeValue(editor)).toBe(authored);
    act(() => useSettingsStore.getState().update({ simpleNames: false }));
    expect(codeValue(editor)).toBe(authored);
  });

  it.each(["pagehide", "unmount"].flatMap((exit) => [false, true].map((settled) => ({ exit, settled }))))(
    "flushes Setlist code on $exit (parsed: $settled) before reloading and copying the auto", async ({ exit, settled }) => {
    const id = useAutoEditorStore.getState().auto!.id;
    const writeText = vi.fn().mockResolvedValue(undefined);
    vi.stubGlobal("navigator", { clipboard: { writeText } });
    const view = render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    changeCode(editor, codeValue(editor).replace(".drive(depotRun)", ".drive(depotRun)\n    .wait(Seconds.of(1.5))"));
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    if (settled) act(() => vi.advanceTimersByTime(120));
    if (exit === "pagehide") {
      act(() => window.dispatchEvent(new Event("pagehide")));
      expect(JSON.parse(localStorage.getItem("tempo.autos.v2")!)[id].root.children[1]).toMatchObject({ kind: "wait", seconds: 1.5 });
    }
    view.unmount();
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useProjectStore.setState({ autos: {}, hydrated: false });
    await useProjectStore.getState().hydrate();
    useAutoEditorStore.getState().loadAuto(id);
    render(<AutoCodeMode issues={[]} active />);
    expect(useAutoEditorStore.getState().auto!.root.children[1]).toMatchObject({ kind: "wait", seconds: 1.5 });
    expect(codeValue((screen.getByLabelText(EDITOR) as HTMLElement))).toContain(".wait(Seconds.of(1.5))");
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(writeText.mock.calls[0][0]).toContain(".wait(Seconds.of(1.5))");
  });

  it("shows the auto's Setlist editable under the file bar, and names the paths Copy takes with it", () => {
    render(<AutoCodeMode issues={[]} active />);
    expect(screen.queryByTestId("code-scaffold")).not.toBeInTheDocument();
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    expect(codeValue(editor)).toContain('Setlist.named("Depot Sweep")');
    expect(codeValue(editor)).toContain(".drive(depotRun)");
    expect(codeValue(editor)).not.toContain("Composer depotRun");
    // the browser build has no robot project: the bar names the language and no file.
    expect(screen.getByTestId("code-file")).toHaveTextContent("Java");
    expect(screen.getByTestId("code-file")).not.toHaveTextContent(/·|\.java|RobotContainer|Give autos a file/);
    expect(screen.getByTestId("code-file").querySelector(".path-code__file-name")).toBeNull();
    expect(screen.getByTestId("code-referenced")).toHaveTextContent("Depot Run");
    expect(screen.queryByRole("combobox")).not.toBeInTheDocument();
    expect(screen.queryByRole("button", { name: "Write" })).not.toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Open in Code" })).toBeEnabled();
    expect(screen.getByRole("button", { name: "Copy" })).not.toBeDisabled();
  });

  it.each(["java", "python", "cpp"])("keeps %s code referencing an off-field path editable across Steps and repairs export", (lang) => {
    const collect = useProjectStore.getState().paths.collect;
    useProjectStore.getState().updatePath(collect.id, { waypoints: collect.waypoints.map((wp, i) => i === 1 ? { ...wp, x: 85 } : wp) });
    const mode = (active: boolean) => <EditorShell header={null} mode={active ? "code" : "list"}
      onModeChange={vi.fn()} listLabel="Steps" outline={<p>Steps</p>} canvas={null} inspectorTitle="Step" inspector={null}
      code={<AutoCodeMode issues={[]} active={active} />} />;
    const view = render(mode(true));
    setLanguage(lang);
    const editor = screen.getByRole("textbox", { name: EDITOR }) as HTMLElement;
    const valid = codeValue(editor);
    const invalid = valid.replace(`.drive(${S(lang, "depotRun")})`, `.drive(${S(lang, "collectBalls")})`);
    changeCode(editor, invalid);
    act(() => vi.advanceTimersByTime(200));
    expect(screen.getByRole("textbox", { name: EDITOR })).toBe(editor);
    expect(editor).toBeVisible();
    expect(editor).toBeEnabled();
    expect(editor).not.toHaveAttribute("readonly");
    expect(codeValue(editor)).toBe(invalid);
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("off the field (x = 85 m)");
    expect(screen.getByTestId("gutter-error")).toHaveTextContent(String(invalid.split("\n").findIndex((line) => line.includes(`.drive(${S(lang, "collectBalls")})`)) + 1));
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.getByRole("button", { name: "Copy" })).toHaveAttribute("title", expect.stringMatching(/off the field/));
    view.rerender(mode(false));
    view.rerender(mode(true));
    expect(screen.getByRole("textbox", { name: EDITOR })).toBe(editor);
    expect(codeValue(editor)).toBe(invalid);
    changeCode(editor, valid);
    act(() => vi.advanceTimersByTime(200));
    expect(screen.queryByTestId("auto-problems")).not.toBeInTheDocument();
    expect(screen.queryByTestId("gutter-error")).not.toBeInTheDocument();
    for (const name of ["Copy"]) expect(screen.getByRole("button", { name })).toBeEnabled();
    changeCode(editor, invalid);
    act(() => vi.advanceTimersByTime(200));
    act(() => useAutoEditorStore.getState().undo());
    expect(codeValue(editor)).toBe(valid);
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
  });

  it("preserves a syntax-error draft when switching to Steps and back", () => {
    const view = render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: EDITOR }) as HTMLElement;
    const invalid = codeValue(editor) + "\n.invalidCall(";
    changeCode(editor, invalid);
    view.rerender(<AutoCodeMode issues={[]} active={false} />);
    view.rerender(<AutoCodeMode issues={[]} active />);
    expect(codeValue(editor)).toBe(invalid);
    expect(screen.getByRole("alert")).toBeVisible();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
  });

  it.each(["java", "python", "cpp"])("opens an auto with an invalid referenced path as editable %s code", (lang) => {
    const depot = useProjectStore.getState().paths["depot-run"];
    useProjectStore.getState().updatePath(depot.id, { waypoints: depot.waypoints.map((wp, i) => i === 1 ? { ...wp, x: 85 } : wp) });
    useSettingsStore.setState({ defaultLang: lang as "java" | "python" | "cpp" });
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: EDITOR }) as HTMLElement;
    expect(codeValue(editor)).toContain(`.drive(${S(lang, "depotRun")})`);
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("off the field (x = 85 m)");
    expect(screen.getByTestId("gutter-error")).toHaveTextContent("2");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    changeCode(editor, codeValue(editor).replace(`.drive(${S(lang, "depotRun")})`, `.drive(${S(lang, "collectBalls")})`));
    act(() => vi.advanceTimersByTime(200));
    expect(screen.queryByTestId("auto-problems")).not.toBeInTheDocument();
    expect(screen.queryByTestId("gutter-error")).not.toBeInTheDocument();
    for (const name of ["Copy"]) expect(screen.getByRole("button", { name })).toBeEnabled();
  });

  it.each(["java", "python", "cpp"] as const)("links individual %s group members and waits before and after code edits", (lang) => {
    useSettingsStore.setState({ defaultLang: lang });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: ["Intake", "Shoot"].map((label) => ({
      id: label.toLowerCase(), label, effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: label.toLowerCase(), python: label.toLowerCase(), cpp: label.toLowerCase() },
    })) } });
    useAutoEditorStore.getState().setAutoField({ root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "group", id: "parallel", type: "parallel", children: [
        { kind: "command", id: "intake-step", commandId: "intake" },
        { kind: "command", id: "shoot-step", commandId: "shoot" },
      ] }, { kind: "wait", id: "pause", seconds: 0.5 },
    ] } });
    const { container } = render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: EDITOR }) as HTMLElement;
    const wait = (seconds: number) => lang === "java" ? `.wait(Seconds.of(${seconds}))` : lang === "python" ? `.wait(${seconds})` : `.wait(units::second_t{${seconds}})`;
    for (const edited of [false, true]) {
      if (edited) {
        changeCode(editor, codeValue(editor).replace(wait(0.5), wait(1)));
        act(() => vi.advanceTimersByTime(200));
      }
      for (const name of ["intake", "shoot"]) {
        const needle = lang === "cpp" ? `std::move(${name}Command)` : `        ${name}`;
        const cursor = codeValue(editor).indexOf(needle);
        expect(cursor).toBeGreaterThan(-1);
        selectCode(editor, cursor, cursor);
        fireEvent.click(editor);
        expect(useAutoEditorStore.getState().selectedNodeId).toBe(`${name}-step`);
      }
      act(() => useAutoEditorStore.getState().selectNode("pause"));
      const line = codeValue(editor).split("\n").findIndex((text) => text.includes(".wait("));
      const paint = container.querySelector('[data-testid="code-authored"] .cm-content')!;
      // the selected step's lines carry the accent mark at their left.
      expect(paint.children[line]).toHaveClass("source-editor__marked-line");
    }
  });

  it.each([["2026", "units::second_t{0.5}"], ["2027", "wpi::units::second_t{0.5}"]] as const)(
    "spells the C++ wait in an empty auto's guidance for WPILib %s", (year, time) => {
      useSettingsStore.setState({ defaultLang: "cpp", wpilibYear: year });
      useAutoEditorStore.getState().setAutoField({ root: { kind: "group", id: "root", type: "sequence", children: [] } });
      render(<AutoCodeMode active issues={[]} />);
      expect(screen.getByText(/Add a step in Steps/)).toHaveTextContent(`.wait(${time})`);
    });

  it("guides an empty auto into its first typed step", () => {
    useAutoEditorStore.getState().setAutoField({ root: { kind: "group", id: "root", type: "sequence", children: [] } });
    const onFix = vi.fn();
    const { rerender } = render(<AutoCodeMode active issues={[{ nodeId: "root", code: "empty_auto", message: "This auto has no steps. Add a step before exporting." }]} onFix={onFix} />);
    const editor = screen.getByRole("textbox", { name: EDITOR }) as HTMLElement;
    expect(screen.getByText(/Add a step in Steps/)).toHaveTextContent(".wait(Seconds.of(0.5))");
    changeCode(editor, codeValue(editor).replace(/;$/, "\n    .wait(Seconds.of(1));"));
    act(() => vi.advanceTimersByTime(200));
    expect(useAutoEditorStore.getState().auto?.root.children).toEqual([expect.objectContaining({ kind: "wait", seconds: 1 })]);
    rerender(<AutoCodeMode active issues={[]} onFix={onFix} />);
    expect(screen.queryByText(/Add a step in Steps/)).not.toBeInTheDocument();
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
  });

  it("guides a missing saved reference to Steps and accepts a replacement definition", () => {
    useAutoEditorStore.getState().setAutoField({ root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "missing", composerId: "deleted" },
    ] } });
    const onFix = vi.fn();
    render(<AutoCodeMode active issues={[]} onFix={onFix} />);
    const editor = screen.getByRole("textbox", { name: EDITOR }) as HTMLElement;
    expect(screen.getByText(/The saved steps cannot be rendered/)).toBeVisible();
    changeCode(editor, 'Setlist depotSweep = Setlist.named("Depot Sweep")\n    .drive(depotRun);');
    act(() => vi.advanceTimersByTime(200));
    expect(screen.queryByText(/The saved steps cannot be rendered/)).not.toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
  });

  it("clears stale Setlist source after an unrenderable document revision and restores the current source on undo", () => {
    render(<AutoCodeMode active issues={[]} />);
    const editor = screen.getByRole("textbox", { name: EDITOR }) as HTMLElement;
    const valid = codeValue(editor);
    act(() => useAutoEditorStore.getState().setAutoField({ root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "missing", composerId: "deleted" },
    ] } }));
    expect(codeValue(editor)).toBe("");
    expect(editor).toBeEnabled();
    expect(screen.getByText(/The saved steps cannot be rendered/)).toBeVisible();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    act(() => useAutoEditorStore.getState().undo());
    expect(codeValue(editor)).toBe(valid);
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    act(() => useAutoEditorStore.getState().redo());
    expect(codeValue(editor)).toBe("");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
  });

  it.each(["java", "python", "cpp"])("saves and undoes a %s code name independently of the auto title", (lang) => {
    render(<AutoCodeMode issues={[]} active />);
    setLanguage(lang);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    changeCode(editor, codeValue(editor).replace(`${S(lang, "depotSweep")} =`, "My_Auto ="));
    act(() => vi.advanceTimersByTime(200));
    expect(codeValue((screen.getByLabelText(EDITOR) as HTMLElement))).toContain("My_Auto =");
    expect(useAutoEditorStore.getState().auto?.name).toBe("Depot Sweep");
    act(() => useAutoEditorStore.getState().save());
    const id = useAutoEditorStore.getState().auto!.id;
    expect(useProjectStore.getState().autos[id].codeName).toBe("My_Auto");
    act(() => useAutoEditorStore.getState().undo());
    expect(codeValue(editor)).toContain(`${S(lang, "depotSweep")} =`);
    act(() => useAutoEditorStore.getState().redo());
    expect(codeValue(editor)).toContain("My_Auto =");
    act(() => useAutoEditorStore.getState().loadAuto(id));
    expect(codeValue(editor)).toContain("My_Auto =");
    preview();
    expect(screen.queryByRole("textbox", { name: "Code name" })).not.toBeInTheDocument();
    fireEvent.click(screen.getByRole("button", { name: "Copy" }));
    expect(vi.mocked(navigator.clipboard.writeText).mock.calls.at(-1)?.[0]).toContain("My_Auto =");
  });

  it.each(["java", "python", "cpp"])("renames the auto when its %s Setlist's name is edited, and keeps the code as typed", (lang) => {
    render(<AutoCodeMode issues={[]} active />);
    setLanguage(lang);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    const typed = codeValue(editor).replace('"Depot Sweep"', '"Two Piece"');
    changeCode(editor, typed);
    act(() => vi.advanceTimersByTime(200));
    expect(useAutoEditorStore.getState().auto?.name).toBe("Two Piece");
    expect(codeValue(screen.getByLabelText("Two Piece code, editable") as HTMLElement)).toBe(typed);
    act(() => useAutoEditorStore.getState().save());
    const id = useAutoEditorStore.getState().auto!.id;
    expect(useProjectStore.getState().autos[id]).toMatchObject({ name: "Two Piece", codeName: S(lang, "depotSweep") });
    act(() => useAutoEditorStore.getState().undo());
    expect(useAutoEditorStore.getState().auto?.name).toBe("Depot Sweep");
    expect(codeValue(screen.getByLabelText(EDITOR) as HTMLElement)).toContain('"Depot Sweep"');
  });

  it.each(["pending", "invalid"])("keeps a %s code draft when the auto's code name is saved", (phase) => {
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    changeCode(editor, codeValue(editor).replace("depotSweep =", "My_Auto ="));
    act(() => vi.advanceTimersByTime(200));
    const typed = codeValue(editor).replace(".drive(depotRun)", ".drive(missingPath)");
    changeCode(editor, typed);
    if (phase === "invalid") act(() => { vi.advanceTimersByTime(200); });
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();

    act(() => useAutoEditorStore.getState().save());

    const saved = useProjectStore.getState().autos[useAutoEditorStore.getState().auto!.id];
    expect(saved.codeName).toBe("My_Auto");
    expect(codeValue(editor)).toBe(typed);
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    act(() => { vi.advanceTimersByTime(200); });
    expect(codeValue(editor)).toBe(typed);
    expect(screen.getByRole("alert")).toHaveTextContent("missingPath");
    expect(useAutoEditorStore.getState().codeBlocked).toBe(true);
    expect(useAutoEditorStore.getState().auto!.root.children).toEqual(saved.root.children);
  });

  it.each(["path", "auto"] as const)("refreshes referenced %s names without a timestamp or revision change", (kind) => {
    vi.setSystemTime(0);
    let referenceId = "depot-run";
    let beforeSymbol = "depotRun";
    const verb = kind === "path" ? "drive" : "then";
    let renamedSymbol = "renamedPath";
    if (kind === "auto") {
      const nested = useProjectStore.getState().newAuto("Nested Auto");
      referenceId = nested.id;
      beforeSymbol = "nestedAuto";
      renamedSymbol = "renamedAuto";
      useProjectStore.getState().updateAuto(nested.id, { root: { ...nested.root,
        children: [{ kind: "composer", id: "nested-path", composerId: "depot-run" }] } });
      useAutoEditorStore.getState().setAutoField({ root: { kind: "group", id: "root", type: "sequence",
        children: [{ kind: "setlist", id: "nested", setlistId: nested.id }] } });
    }
    const reference = () => kind === "path" ? useProjectStore.getState().paths[referenceId]
      : useProjectStore.getState().autos[referenceId];
    const updateCodeName = (codeName: string | undefined) => {
      if (kind === "path") useProjectStore.getState().updatePath(referenceId, { codeName });
      else useProjectStore.getState().updateAuto(referenceId, { codeName });
    };
    const initial = reference();
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    expect(codeValue(editor)).toContain(`.${verb}(${beforeSymbol})`);

    act(() => {
      if (kind === "path") useProjectStore.getState().renamePath(referenceId, "Renamed Path");
      else useProjectStore.getState().renameAuto(referenceId, "Renamed Auto");
    });

    expect(reference().updatedAt).toBe(initial.updatedAt);
    if ("semanticRevision" in initial) expect(reference()).toHaveProperty("semanticRevision", initial.semanticRevision);
    expect(codeValue(editor)).toContain(`.${verb}(${renamedSymbol})`);
    expect(codeValue(editor)).not.toContain(`.${verb}(${beforeSymbol})`);
    act(() => updateCodeName("My_Reference"));
    expect(codeValue(editor)).toContain(`.${verb}(My_Reference)`);
    const full = copied();
    expect(full).toContain("My_Reference =");
    expect(full).toContain(`.${verb}(My_Reference)`);
    act(() => updateCodeName(undefined));
    expect(codeValue(editor)).toContain(`.${verb}(${renamedSymbol})`);
  });

  it("applies a typed step to the document and keeps the text as typed", () => {
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    const typed = 'Setlist depotSweep = Setlist.named("Depot Sweep")\n    .drive(depotRun)\n    .wait(Seconds.of(0.5))\n    .drive(collectBalls);';
    changeCode(editor, typed);
    act(() => { vi.advanceTimersByTime(200); });
    const root = useAutoEditorStore.getState().auto!.root;
    expect(root.children.map((c) => c.kind)).toEqual(["composer", "wait", "composer"]);
    expect(root.children[0].id).toBe("s1");                      // existing step keeps its id
    expect(root.children[1]).toMatchObject({ kind: "wait", seconds: 0.5 });
    expect(root.children[2]).toMatchObject({ kind: "composer", composerId: "collect" });
    expect(codeValue((screen.getByLabelText(EDITOR) as HTMLElement))).toBe(typed);
    expect(useAutoEditorStore.getState().past.length).toBe(1);   // one undo step
  });

  it("blocks through the debounce, and marks the draft invalid only once a parse fails", () => {
    const { unmount } = render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    const valid = codeValue(editor);
    const broken = valid.replace(".drive(depotRun)", ".drive(missingPath)");
    const flags = () => { const { codeBlocked, codeInvalid } = useAutoEditorStore.getState(); return { codeBlocked, codeInvalid }; };
    changeCode(editor, broken);
    expect(flags()).toEqual({ codeBlocked: true, codeInvalid: false });
    act(() => { vi.advanceTimersByTime(200); });
    expect(flags()).toEqual({ codeBlocked: true, codeInvalid: true });
    // a fix still waiting to parse keeps the draft invalid until the parse succeeds.
    changeCode(editor, valid);
    expect(flags()).toEqual({ codeBlocked: true, codeInvalid: true });
    act(() => { vi.advanceTimersByTime(200); });
    expect(flags()).toEqual({ codeBlocked: false, codeInvalid: false });
    changeCode(editor, broken);
    act(() => { vi.advanceTimersByTime(200); });
    unmount();
    expect(flags()).toEqual({ codeBlocked: false, codeInvalid: false });
  });

  it("pins a bad edit to its line, lists the valid names, and holds the field", () => {
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    changeCode(editor, 'Setlist depotSweep = Setlist.named("Depot Sweep")\n    .drive(depotRunn);');
    act(() => { vi.advanceTimersByTime(200); });
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
    // lines count in the auto's own code, which the editor shows alone.
    expect(screen.getByRole("alert")).toHaveTextContent(/Line 2/);
    expect(screen.getByRole("alert")).toHaveTextContent(/depotRun, collectBalls/);
    expect(screen.getByTestId("gutter-error")).toBeInTheDocument();
    expect(useAutoEditorStore.getState().codeBlocked).toBe(true);
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
  });

  it("keeps a renamed run step editable and names then", () => {
    render(<AutoCodeMode issues={[]} active />);
    const stored = useAutoEditorStore.getState().auto!.root;
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    const typed = codeValue(editor).replace(".drive(depotRun)", ".run(depotRun)");
    changeCode(editor, typed);
    act(() => { vi.advanceTimersByTime(200); });
    expect(screen.getByRole("alert")).toHaveTextContent("`.run(` was renamed to `.then(`");
    expect(screen.getByLabelText(EDITOR)).toBe(editor);
    expect(codeValue(editor)).toBe(typed);
    expect(useAutoEditorStore.getState().auto!.root).toEqual(stored);
    changeCode(editor, typed.replace(".run(depotRun)", ".drive(depotRun)"));
    act(() => { vi.advanceTimersByTime(200); });
    expect(screen.queryByRole("alert")).not.toBeInTheDocument();
  });

  it("re-emits when the document changes from the list", () => {
    render(<AutoCodeMode issues={[]} active />);
    act(() => { useAutoEditorStore.getState().addWait("root", 2); });
    expect(codeValue((screen.getByLabelText(EDITOR) as HTMLElement))).toContain(".wait(Seconds.of(2))");
  });

  // A path on the robot's defaults runs the robot's Speed.FULL and writes no limits of its
  // own. A leg at Half is written as half of each limit the robot runs, which is where a
  // default shows in the text.
  const onRobotDefaults = () => {
    const depot = useProjectStore.getState().paths["depot-run"];
    const referenced = { ...depot, robotLimits: true, waypoints: depot.waypoints.map((w, index) => index === 1 ? { ...w, preset: "HALF" as const } : w) };
    useProjectStore.setState((state) => ({ paths: { ...state.paths, [referenced.id]: referenced } }));
    return referenced;
  };

  it("refreshes path helpers when only one default source changes", () => {
    const referenced = onRobotDefaults();
    useSettingsStore.setState({ autoPathLimits: { maxV: false, maxA: false, maxC: false }, maxV: 4, maxA: 3, maxC: 5 });
    render(<AutoCodeMode issues={[]} active />);
    const code = copied;
    expect(code()).toContain(".limits(2, 1.5, 2.5,");

    act(() => useSettingsStore.setState({ autoPathLimits: { maxV: false, maxA: false, maxC: true } }));

    expect(useSettingsStore.getState()).toMatchObject({ maxV: 4, maxA: 3, maxC: 5 });
    // with a custom acceleration, the calculated centripetal limit is that acceleration
    expect(code()).toContain(".limits(2, 1.5, 1.5,");
    expect(useProjectStore.getState().paths[referenced.id]).toBe(referenced);
  });

  it("refreshes inherited path limits when default settings change without editing the path", () => {
    const referenced = onRobotDefaults();
    // a 20 m/s^2 centripetal default is above the 8.819 m/s^2 of grip, which the robot holds it to
    useSettingsStore.setState({ autoPathLimits: false, maxV: 4, maxA: 3, maxC: 20 });
    render(<AutoCodeMode issues={[]} active />);
    const code = copied;
    expect(code()).toContain(".limits(2, 1.5, 4.41,");

    act(() => useSettingsStore.setState({ maxV: 2.5 }));
    expect(code()).toContain(".limits(1.25, 1.5, 4.41,");
    act(() => useSettingsStore.setState({ maxA: 2 }));
    expect(code()).toContain(".limits(1.25, 1, 4.41,");
    act(() => useSettingsStore.setState({ maxC: 6 }));
    expect(code()).toContain(".limits(1.25, 1, 3,");
    act(() => useSettingsStore.setState({ autoPathLimits: true }));
    expect(code()).toContain(".limits(2.521, 4.41, 4.41,");
    expect(useProjectStore.getState().paths[referenced.id]).toBe(referenced);
  });

  it("writes no limits for a path on the robot's defaults, whatever the defaults are", () => {
    const referenced = { ...useProjectStore.getState().paths["depot-run"], robotLimits: true };
    useProjectStore.setState((state) => ({ paths: { ...state.paths, [referenced.id]: referenced } }));
    useSettingsStore.setState({ autoPathLimits: false, maxV: 4, maxA: 3, maxC: 20 });
    render(<AutoCodeMode issues={[]} active />);
    expect(copied()).not.toContain(".limits(");
    act(() => useSettingsStore.setState({ maxV: 2.5 }));
    expect(copied()).not.toContain(".limits(");
    expect(useProjectStore.getState().paths[referenced.id]).toBe(referenced);
  });

  it("refreshes inherited path helpers when robot grip changes without editing the path", () => {
    const referenced = onRobotDefaults();
    useSettingsStore.setState({ autoPathLimits: false, maxV: 4, maxA: 3, maxC: 8 });
    render(<AutoCodeMode issues={[]} active />);
    const code = copied;
    expect(code()).toContain(".limits(2, 1.5, 4,");

    // 0.5 x 9.81 m/s^2 of grip is under the 8 m/s^2 default
    act(() => useRobotStore.setState((state) => ({ config: { ...state.config, cof: "0.5" } })));

    expect(code()).toContain(".limits(2, 1.5, 2.45");
    expect(useProjectStore.getState().paths[referenced.id]).toBe(referenced);
  });

  it("holds Copy and Save only in the language an issue belongs to", () => {
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
      id: "shoot", label: "Shoot", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "", python: "shoot", cpp: "makeShoot" },
    }] }, hydrated: true });
    act(() => useAutoEditorStore.getState().setAutoField({ root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "depot-run" }, { kind: "command", id: "c1", commandId: "shoot" },
    ] } }));
    const javaName: AutoError = {
      nodeId: "c1", code: "invalid_command_ref", language: "java", path: "commands.shoot.codeRefs.java",
      message: "This command is missing its Java code name, or the name has characters that aren't allowed. Set it in Commands.",
    };
    const { rerender } = render(<AutoCodeMode issues={[javaName]} active />);
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("missing its Java code name");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
    for (const lang of ["python", "cpp"]) {
      setLanguage(lang);
      expect(screen.queryByTestId("auto-problems")).toBeNull();
      expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
      expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
    }
    // an issue that names no language holds every language.
    const everywhere: AutoError = { nodeId: "s1", code: "route_frame_mismatch", message: "These paths use different runtime alliance sources." };
    rerender(<AutoCodeMode issues={[javaName, everywhere]} active />);
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("different runtime alliance sources");
    expect(screen.getByTestId("auto-problems")).not.toHaveTextContent("Java code name");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
  });

  it("links to the Code screen while the autos have no file in the desktop app", () => {
    vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn().mockResolvedValue(undefined) } });
    useSettingsStore.setState({ robotCode: defaultDestinations() });
    render(<AutoCodeMode issues={[]} active />);
    const bar = screen.getByTestId("code-file");
    expect(bar).toHaveTextContent("· Java");
    expect(bar.querySelector(".path-code__file-name")).toBeNull();
    const go = vi.spyOn(router, "navigate").mockImplementation(() => true);
    fireEvent.click(within(bar).getByRole("button", { name: "Give autos a file" }));
    expect(go).toHaveBeenCalledWith({ view: "code", id: "autos" });
    go.mockRestore();
  });

  it("re-emits in the language the Code screen sets", () => {
    render(<AutoCodeMode issues={[]} active />);
    setLanguage("python");
    expect(codeValue((screen.getByLabelText(EDITOR) as HTMLElement))).toContain('depot_sweep = (Setlist.named("Depot Sweep")');
    expect(screen.getByTestId("code-file")).toHaveTextContent("Python");
    expect(copied()).toMatch(/Composer\s+\.start_at/);
  });

  it.each(["invalid", "pending repair", "pending edit"])("keeps the %s draft in Java until accepted, then regenerates and exports Python", async (phase) => {
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
      id: "intake", label: "Intake", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "intakeCommand", python: "intake_command", cpp: "makeIntakeCommand" },
    }] } });
    useAutoEditorStore.getState().setAutoField({ root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "command", id: "command", commandId: "intake" },
    ] } });
    const writeText = vi.fn().mockResolvedValue(undefined);
    vi.stubGlobal("navigator", { clipboard: { writeText } });
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByRole("textbox", { name: EDITOR }) as HTMLElement;
    const valid = codeValue(editor).replace(/;$/, "\n    .wait(Seconds.of(1.5));");
    expect(valid).toContain(".then(intakeCommand)");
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
    expect(screen.getByTestId("code-file")).toHaveTextContent("Java");
    expect(codeValue(editor)).toBe(valid);
    expect(screen.queryByRole("alert")).not.toBeInTheDocument();
    expect(useAutoEditorStore.getState().auto?.root.children).toContainEqual(expect.objectContaining({ kind: "wait", seconds: 1.5 }));
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(writeText.mock.lastCall?.[0]).toContain(".then(intakeCommand)");
    setLanguage("python");
    expect(codeValue(editor)).toContain(".then(intake_command)");
    expect(codeValue(editor)).not.toContain("intakeCommand");
    expect(codeValue(editor)).toContain(".wait(1.5)");
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    await act(async () => {
      fireEvent.click(screen.getByRole("button", { name: "Copy" }));
      fireEvent.click(screen.getByRole("button", { name: "Copy" }));
    });
    const full = writeText.mock.lastCall?.[0] as string;
    expect(full).toContain(codeValue(editor));
    expect(full).not.toContain("intakeCommand");
    expect(full).not.toContain("from tempo import");
    expect(navigator.clipboard.writeText).toHaveBeenLastCalledWith(full);
  });

  it("copies the auto after the paths the file does not have yet, without imports", async () => {
    const writeText = vi.fn().mockResolvedValue(undefined);
    Object.defineProperty(navigator, "clipboard", { configurable: true, value: { writeText } });
    render(<AutoCodeMode issues={[]} active />);
    expect(screen.queryByTestId("code-scaffold")).not.toBeInTheDocument();
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Copy" })));
    const full = writeText.mock.calls.at(-1)![0] as string;
    expect(full).not.toContain("import com.tempo.wpi.Setlist;");
    expect(full).toContain("Composer depotRun = Composer");
    expect(full.indexOf("Composer depotRun")).toBeLessThan(full.indexOf('Setlist.named("Depot Sweep")'));
    expect(full.endsWith(codeValue(screen.getByLabelText(EDITOR) as HTMLElement))).toBe(true);
  });

  it("copies a path whose own command extends the robot with the extension its leg plans with, as the autos file writes it", async () => {
    const depot = useProjectStore.getState().paths["depot-run"];
    useProjectStore.getState().updatePath(depot.id, { waypoints: [depot.waypoints[0],
      { ...depot.waypoints[1], events: [{ id: "e", name: "Intake", phase: "before" }] }] });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "intake", label: "Intake",
      effect: { kind: "set", target: { inline: { frontM: 0.5, backM: 0, leftM: 0, rightM: 0 } } },
      codeRefs: { java: "intake", python: "intake", cpp: "MakeIntake" }, driveOwnership: "none" }] } });
    render(<AutoCodeMode issues={[]} active />);
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Copy" })));
    const full = vi.mocked(navigator.clipboard.writeText).mock.calls.at(-1)![0] as string;
    expect(full).toContain(".runBefore(intake)");
    expect(full).toContain(".extension(RobotExtension.rect(0.5, 0, 0, 0))");
  });

  it("copies the footprint a command the auto runs on a drive is bound to, before the auto", async () => {
    useAutoEditorStore.getState().putRunCommand("s1", { id: "c", phase: "before", commandId: "intake" });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "intake", label: "Intake",
      effect: { kind: "set", target: { inline: { frontM: 0.5, backM: 0, leftM: 0, rightM: 0 } } },
      codeRefs: { java: "intake", python: "intake", cpp: "MakeIntake" }, driveOwnership: "none" }] } });
    render(<AutoCodeMode issues={[]} active />);
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Copy" })));
    const full = vi.mocked(navigator.clipboard.writeText).mock.calls.at(-1)![0] as string;
    const bind = 'Tempo.commands().bind("Intake", intake, CommandEffect.set(RobotExtension.rect(0.5, 0, 0, 0)));';
    expect(full).toContain(bind);
    expect(full.indexOf("Composer depotRun")).toBeLessThan(full.indexOf(bind));
    expect(full.indexOf(bind)).toBeLessThan(full.indexOf('Setlist.named("Depot Sweep")'));
    expect(full).not.toContain("// Footprints");
  });

  it("copies every referenced definition on the web despite a saved exclusion preference", async () => {
    localStorage.setItem("tempo-code-only-own", "1");
    render(<AutoCodeMode issues={[]} active />);
    expect(screen.queryByRole("checkbox", { name: "Include referenced paths" })).not.toBeInTheDocument();
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Copy" })));
    expect(vi.mocked(navigator.clipboard.writeText).mock.calls.at(-1)?.[0]).toContain("Composer depotRun = Composer");
  });

  it("selects the step under the caret and keeps the caret when focus leaves the code", () => {
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    const step = codeValue(editor).indexOf(".drive(depotRun)");
    preview();
    selectCode(editor, step, step);
    fireEvent.click(editor);
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("s1");
    fireEvent.focus(screen.getByRole("button", { name: "Open in Code" }));
    act(() => { vi.advanceTimersByTime(0); });
    expect(screen.queryByTestId("code-scaffold")).not.toBeInTheDocument();
    expect(screen.getByLabelText(EDITOR)).toBe(editor);
    expect(codeSelection(editor).from).toBe(step);
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("s1");
  });

  describe("with a drive command open", () => {
    beforeEach(() => {
      useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "aim", label: "Aim", effect: { kind: "none" },
        driveOwnership: "none", codeRefs: { java: "aimCommand", python: "aim_command", cpp: "makeAimCommand" } }] }, hydrated: true });
      const id = useAutoEditorStore.getState().auto!.id;
      useProjectStore.getState().updateAuto(id, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "s1", composerId: "depot-run", commands: [{ id: "c1", phase: "during", commandId: "aim" }] },
        { kind: "composer", id: "s2", composerId: "collect" },
      ] } });
      useAutoEditorStore.getState().loadAuto(id);
      useAutoEditorStore.getState().selectNode("s1");
      useAutoEditorStore.getState().selectRunCommand("c1");
    });

    it("closes it when the caret moves to another step", () => {
      render(<AutoCodeMode issues={[]} active />);
      const editor = screen.getByLabelText(EDITOR) as HTMLElement;
      const other = codeValue(editor).indexOf(".drive(collectBalls)");
      selectCode(editor, other, other);
      fireEvent.click(editor);
      expect(useAutoEditorStore.getState().selectedNodeId).toBe("s2");
      expect(useAutoEditorStore.getState().selectedRunCommandId).toBeNull();
    });

    it("closes it when an edit in the code deletes its command", () => {
      render(<AutoCodeMode issues={[]} active />);
      const editor = screen.getByLabelText(EDITOR) as HTMLElement;
      expect(codeValue(editor)).toContain(".run(0, 1, aimCommand)");
      changeCode(editor, codeValue(editor).replace(/\n\s*\.run\(0, 1, aimCommand\)/, ""));
      act(() => vi.advanceTimersByTime(200));
      expect(useAutoEditorStore.getState().auto!.root.children[0]).not.toHaveProperty("commands");
      expect(useAutoEditorStore.getState().selectedRunCommandId).toBeNull();
    });
  });

  it("does not discard an invalid edit when destination settings change", () => {
    render(<AutoCodeMode issues={[]} active />);
    const editor = screen.getByLabelText(EDITOR) as HTMLElement;
    const typed = codeValue(editor).replace(".drive(depotRun)", ".drive(missingPath)");
    changeCode(editor, typed);
    act(() => { vi.advanceTimersByTime(200); });
    expect(screen.getByRole("alert")).toBeVisible();
    preview();
    act(() => { const state = useSettingsStore.getState(); state.update({ robotCode: { ...state.robotCode, java: { ...state.robotCode.java,
      homes: { ...state.robotCode.java.homes, autos: { path: "frc/robot/TeamAutos.java", kind: "file", scope: "frc.robot" } } } } }); });
    expect(codeValue(editor)).toBe(typed);
    expect(screen.getByRole("alert")).toBeVisible();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(useAutoEditorStore.getState().codeBlocked).toBe(true);
  });

  describe("a run's commands and checks typed into the code", () => {
    const INTAKE = { id: "intake", label: "Intake", effect: { kind: "none" as const }, driveOwnership: "none" as const,
      codeRefs: { java: "intakeCommand", python: "intake_command", cpp: "makeIntakeCommand" } };
    const NOTE = { id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "hasNote" } };
    beforeEach(() => { useBindingsStore.setState({ bindings: { version: 1, commands: [INTAKE], sensors: [NOTE] }, hydrated: true }); });
    const type = (from: string, to: string) => {
      const editor = screen.getByLabelText(EDITOR) as HTMLElement;
      changeCode(editor, codeValue(editor).replace(from, to));
      act(() => { vi.advanceTimersByTime(200); });
      return editor;
    };

    it("reads them into the auto, and gives the path's waypoints ids for a waypoint", () => {
      render(<AutoCodeMode issues={[]} active />);
      const editor = type(".drive(depotRun)", ".drive(depotRun)\n        .at(1)\n            .run(0, 1, intakeCommand)\n    .when(hasNote, collectBalls)");
      expect(screen.queryByRole("alert")).not.toBeInTheDocument();
      expect(editor).toHaveAttribute("aria-readonly", "false");
      const [drive, check] = useAutoEditorStore.getState().auto!.root.children;
      const waypoints = useProjectStore.getState().paths["depot-run"].waypoints;
      expect(waypoints.every((waypoint) => typeof waypoint.id === "string")).toBe(true);
      expect(drive).toMatchObject({ kind: "composer", commands: [{ leg: waypoints[1].id, phase: "during", commandId: "intake" }] });
      expect(check).toMatchObject({ kind: "check", condition: { kind: "sensor", sensorId: "note" }, yes: { kind: "composer", composerId: "collect" }, no: null });
    });

    it.each([
      [".at(4)", "which has 1 waypoint"],
      [".at(0)", "counts waypoints from 1; got 0"],
      [".run(Condition.passed(\"reef\"), intakeCommand)", "measured along the drive to one waypoint"],
    ])("leaves the stored auto and paths untouched, and the code editable, when %s does not read", (call, message) => {
      const before = JSON.stringify([useAutoEditorStore.getState().auto, useProjectStore.getState().paths, useProjectStore.getState().autos]);
      render(<AutoCodeMode issues={[]} active />);
      const editor = type(".drive(depotRun)", `.drive(depotRun)${call}`);
      expect(screen.getByRole("alert")).toHaveTextContent(message);
      expect(editor).toHaveAttribute("aria-readonly", "false");
      expect(JSON.stringify([useAutoEditorStore.getState().auto, useProjectStore.getState().paths, useProjectStore.getState().autos])).toBe(before);
    });
  });

  it("reports clipboard failures and clears them after a successful copy", async () => {
    vi.mocked(navigator.clipboard.writeText).mockRejectedValueOnce(new Error("denied"));
    render(<AutoCodeMode issues={[]} active />);
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(screen.getByRole("alert")).toHaveTextContent("Copy failed");
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(screen.queryByRole("alert")).not.toBeInTheDocument();
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
  });
});
