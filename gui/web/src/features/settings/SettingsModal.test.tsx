import { afterEach, beforeEach, vi } from "vitest";
import { act, render, screen, fireEvent, within } from "@testing-library/react";
import { SettingsModal } from "./SettingsModal";
import { useSettingsStore } from "./settingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useCodeScreenStore } from "../robotCode/codeScreenStore";
import { defaultDestinations } from "../robotCode/destinations";
import { downloadWorkspace, pickWorkspaceFile } from "../../workspace/workspaceIo";

vi.mock("../../workspace/workspaceIo", () => ({
  downloadWorkspace: vi.fn(),
  pickWorkspaceFile: vi.fn(),
}));

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  vi.clearAllMocks();
});
afterEach(() => { vi.unstubAllGlobals(); delete (window as unknown as { __TAURI__?: unknown }).__TAURI__; });
/** the desktop app's bridge, which the editor reads from the window. */
const desktop = () => Object.assign(window, { __TAURI__: { core: { invoke: vi.fn().mockResolvedValue(undefined) } } });

const openTab = (name: string) => fireEvent.click(screen.getByRole("tab", { name }));

test("editing team number writes through the settings store", () => {
  render(<SettingsModal onClose={() => {}} />);
  expect(screen.queryByText("Edit layout")).toBeNull();
  fireEvent.change(screen.getByDisplayValue("10219"), { target: { value: "9764" } });
  expect(useSettingsStore.getState().team).toBe("9764");
});

test("length unit controls write through without opening a section", () => {
  render(<SettingsModal onClose={() => {}} />);
  openTab("Units");
  fireEvent.click(within(screen.getByRole("region", { name: "Paths and field" })).getByRole("radio", { name: "m" }));
  expect(useSettingsStore.getState().units).toBe("m");
});

test.each([false, true])("mass unit controls persist both choices on desktop=%s", (desktop) => {
  if (desktop) vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn().mockResolvedValue(undefined) } });
  useSettingsStore.setState({ massUnit: "kg" });
  render(<SettingsModal onClose={() => {}} />);
  openTab("Units");
  const units = within(screen.getByRole("region", { name: "Paths and field" }));
  const mass = within(units.getByRole("radiogroup", { name: "Mass units" }));
  expect(mass.getByRole("radio", { name: "kg" })).toHaveAttribute("aria-checked", "true");
  fireEvent.click(mass.getByRole("radio", { name: "lb" }));
  expect(useSettingsStore.getState()).toMatchObject({ massUnit: "lb", units: "m" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).massUnit).toBe("lb");
  expect(mass.getByRole("radio", { name: "lb" })).toHaveAttribute("aria-checked", "true");
  fireEvent.click(mass.getByRole("radio", { name: "kg" }));
  expect(useSettingsStore.getState().massUnit).toBe("kg");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).massUnit).toBe("kg");
});

test("Open the field on is visible under Editor and writes through both choices", () => {
  render(<SettingsModal onClose={() => {}} />);
  const editor = within(screen.getByRole("region", { name: "Editor" }));
  const focus = within(editor.getByRole("radiogroup", { name: "Open the field on" }));
  expect(focus.getByRole("radio", { name: "Full field" })).toHaveAttribute("aria-checked", "true");
  expect(focus.getByRole("radio", { name: "Alliance side" })).toHaveAttribute("aria-checked", "false");

  fireEvent.click(focus.getByRole("radio", { name: "Alliance side" }));
  expect(focus.getByRole("radio", { name: "Alliance side" })).toHaveAttribute("aria-checked", "true");
  expect(useSettingsStore.getState()).toMatchObject({ defaultFieldFocus: "alliance", units: "m", origin: "alwaysBlue" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).defaultFieldFocus).toBe("alliance");

  fireEvent.click(focus.getByRole("radio", { name: "Full field" }));
  expect(focus.getByRole("radio", { name: "Full field" })).toHaveAttribute("aria-checked", "true");
  expect(useSettingsStore.getState().defaultFieldFocus).toBe("full");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).defaultFieldFocus).toBe("full");
});

test("explanations sit behind a \"?\" beside the label, never as captions", () => {
  render(<SettingsModal onClose={() => {}} />);
  expect(screen.getByRole("note", { name: "Drawn on the robot's bumpers in every field view." })).toBeInTheDocument();
  expect(screen.getByRole("note", { name: "How the path and auto editors first show the field." })).toBeInTheDocument();
  expect(document.querySelector(".app-settings-row__help, .tempo-setting__help")).toBeNull();
  expect(screen.getByRole("textbox", { name: "Team number" })).not.toHaveAccessibleDescription();
});

test("General groups its settings in the order a team sets them up", () => {
  render(<SettingsModal onClose={() => {}} />);
  const panel = screen.getByRole("tabpanel", { name: "General" });
  const headings = within(panel).getAllByRole("heading", { level: 3 }).map((heading) => heading.textContent);
  expect(headings).toEqual(["Team", "Editor", "Home screen"]);
  const rows = (name: string) => within(screen.getByRole("region", { name })).getAllByText((_, element) =>
    !!element?.classList.contains("app-settings-row__label")).map((label) => label.textContent);
  expect(rows("Team")).toEqual(["Team number"]);
  expect(rows("Editor")).toEqual(["Open the field on", "Simple names"]);
  expect(rows("Home screen")).toEqual(["Paths and autos", "Learn button", "Donate button"]);
});

test("the palette remains fixed without style controls", () => {
  render(<SettingsModal onClose={() => {}} />);
  expect(screen.queryByText("Style")).toBeNull();
  expect(screen.queryByText(/RadioActive Roaches/i)).toBeNull();
  expect(screen.queryByRole("combobox", { name: /theme|style/i })).toBeNull();
  expect(screen.queryByRole("radiogroup", { name: /theme|style/i })).toBeNull();
  expect(screen.queryByRole("button", { name: "10219" })).toBeNull();
  expect(screen.getByLabelText("Team number")).toBeTruthy();
});

test("settings stay available without font selection", () => {
  render(<SettingsModal onClose={() => {}} />);
  for (const name of ["Team", "Editor", "Home screen"]) {
    expect(screen.getByRole("region", { name })).toBeTruthy();
  }
  expect(screen.queryByRole("combobox", { name: "Interface font" })).toBeNull();
  expect(screen.queryByRole("region", { name: "Font preview" })).toBeNull();
  for (const label of ["Team number", "Open the field on", "Paths and autos", "Learn button"]) {
    expect(screen.getAllByLabelText(label)).toHaveLength(1);
  }
  openTab("Units");
  // Robot configuration follows the paths units by default and lists only its mass and inertia.
  for (const label of ["Length units", "Rotation units"]) expect(screen.getAllByLabelText(label)).toHaveLength(1);
  expect(screen.getAllByLabelText("Mass units")).toHaveLength(2);
  expect(screen.queryByRole("button", { name: /Expand|Collapse/ })).toBeNull();
});

test.each([false, true])("language, WPILib year and the robot folder live only on the Robot code tab on desktop=%s", (onDesktop) => {
  if (onDesktop) desktop();
  render(<SettingsModal onClose={() => {}} />);
  for (const tab of within(screen.getByRole("tablist", { name: "Settings sections" })).getAllByRole("tab")) {
    fireEvent.click(tab);
    const robotCode = tab.textContent === "Robot code";
    expect(screen.queryAllByRole("radiogroup", { name: "Robot code language" })).toHaveLength(robotCode ? 1 : 0);
    expect(screen.queryAllByRole("radiogroup", { name: "WPILib year" })).toHaveLength(robotCode ? 1 : 0);
    expect(screen.queryAllByRole("button", { name: /^(Choose|Change)…$/ })).toHaveLength(robotCode && onDesktop ? 1 : 0);
    expect(screen.queryByText("Robot constants")).toBeNull();
    expect(screen.queryByText(/Deploy game pack|Copy field to robot project/)).toBeNull();
  }
});

test("the Commands choice shows for Java on WPILib 2027 alone, starts on v2 and sets the framework the autos use", () => {
  render(<SettingsModal onClose={() => {}} />);
  openTab("Robot code");
  expect(screen.queryByRole("radiogroup", { name: "Command framework" })).toBeNull();
  act(() => useSettingsStore.getState().update({ wpilibYear: "2027" }));
  const framework = screen.getByRole("radiogroup", { name: "Command framework" });
  expect(within(framework).getByRole("radio", { name: "v2" })).toBeChecked();
  fireEvent.click(within(framework).getByRole("radio", { name: "v3" }));
  expect(useSettingsStore.getState().commandsVersion).toBe("v3");
  act(() => useSettingsStore.getState().update({ defaultLang: "python" }));
  expect(screen.queryByRole("radiogroup", { name: "Command framework" })).toBeNull();
});

test("workspace export stays available and reports completion", () => {
  render(<SettingsModal onClose={() => {}} />);
  openTab("Workspace");
  fireEvent.click(screen.getByRole("button", { name: "Export" }));
  expect(downloadWorkspace).toHaveBeenCalledOnce();
  expect(screen.getByRole("status").textContent).toBe("Workspace file downloaded.");
});

test("workspace import requires confirmation and can be cancelled", () => {
  render(<SettingsModal onClose={() => {}} />);
  openTab("Workspace");
  fireEvent.click(screen.getByRole("button", { name: "Import" }));
  expect(pickWorkspaceFile).not.toHaveBeenCalled();
  expect(screen.getByRole("group", { name: "Replace workspace" })).toBeTruthy();
  expect(screen.getByText("Importing replaces all current paths, autos, waypoints, commands, sensors, robot configuration, and game packs.")).toBeVisible();
  fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
  expect(screen.queryByRole("group", { name: "Replace workspace" })).toBeNull();
  expect(pickWorkspaceFile).not.toHaveBeenCalled();
});

test("confirmed import surfaces failures", async () => {
  vi.mocked(pickWorkspaceFile).mockResolvedValueOnce({ ok: false, error: "Invalid workspace file." });
  render(<SettingsModal onClose={() => {}} />);
  openTab("Workspace");
  fireEvent.click(screen.getByRole("button", { name: "Import" }));
  fireEvent.click(screen.getByRole("button", { name: "Choose replacement file…" }));
  expect(pickWorkspaceFile).toHaveBeenCalledOnce();
  expect((await screen.findByRole("status")).textContent).toBe("Invalid workspace file.");
});

test("confirmed import reports the paths, autos and packs it replaced", async () => {
  vi.mocked(pickWorkspaceFile).mockResolvedValueOnce({ ok: true, counts: { paths: 3, autos: 2, packs: 1, poses: 4 } });
  render(<SettingsModal onClose={() => {}} />);
  openTab("Workspace");
  fireEvent.click(screen.getByRole("button", { name: "Import" }));
  fireEvent.click(screen.getByRole("button", { name: "Choose replacement file…" }));
  expect((await screen.findByRole("status")).textContent).toBe("Imported 3 path(s), 2 auto(s), 1 pack(s).");
});

test("Done calls onClose", () => {
  const fn = vi.fn();
  render(<SettingsModal onClose={fn} />);
  fireEvent.click(screen.getByText("Done"));
  expect(fn).toHaveBeenCalled();
});

test("constraint defaults live in Robot Config, not App Settings", () => {
  render(<SettingsModal onClose={() => {}} />);
  expect(screen.queryByText(/Max accel/i)).toBeNull();
  expect(screen.queryByText(/Max centrip/i)).toBeNull();
});

test.each([false, true])("browser settings keep the code's settings and no robot project folder or Live update with file pickers=%s", (filePickers) => {
  const directoryPicker = vi.fn();
  const filePicker = vi.fn();
  if (filePickers) {
    vi.stubGlobal("showDirectoryPicker", directoryPicker);
    vi.stubGlobal("showOpenFilePicker", filePicker);
  }
  useSettingsStore.setState({ codebaseDir: "/saved-robot", codebaseFile: "Autos.java" });
  render(<SettingsModal onClose={() => {}} />);
  expect(within(screen.getByRole("tablist", { name: "Settings sections" })).getAllByRole("tab").map((tab) => tab.textContent))
    .toEqual(["General", "Units", "Robot code", "Appearance", "Shortcuts", "Workspace"]);
  openTab("Robot code");
  expect(screen.getByRole("switch", { name: "Add autos to the chooser" })).toBeInTheDocument();
  expect(screen.queryByRole("button", { name: "Open Code" })).toBeNull();
  expect(screen.queryByRole("button", { name: /Choose…|Change…/ })).toBeNull();
  expect(screen.queryByRole("switch", { name: "Live update" })).toBeNull();
  expect(screen.queryByRole("region", { name: "Edits in the robot code" })).toBeNull();
  openTab("Workspace");
  expect(screen.getByRole("button", { name: "Export" })).toBeEnabled();
  expect(screen.getByRole("button", { name: "Import" })).toBeEnabled();
  expect(useSettingsStore.getState()).toMatchObject({ codebaseDir: "/saved-robot", codebaseFile: "Autos.java" });
  expect(directoryPicker).not.toHaveBeenCalled();
  expect(filePicker).not.toHaveBeenCalled();
});

test("desktop settings hold the robot project, Live update and the way to each piece's file under Robot code", () => {
  desktop();
  render(<SettingsModal onClose={() => {}} />);
  openTab("Robot code");
  expect(screen.getByRole("button", { name: /^(Choose|Change)…$/ })).toBeInTheDocument();
  expect(screen.getByRole("switch", { name: "Live update" })).not.toBeChecked();
  for (const name of ["Package", "Setup class", "Autos class", "Waypoints class"]) {
    expect(screen.queryByRole("textbox", { name })).toBeNull();
  }
  const generated = within(screen.getByRole("region", { name: "Generated code" }));
  expect(generated.getByText("3 of 3")).toBeInTheDocument();
  expect(generated.getByRole("switch", { name: "Add autos to the chooser" })).toBeChecked();
  expect(screen.getByRole("region", { name: "Edits in the robot code" })).toBeInTheDocument();
  useCodeScreenStore.getState().setTab("activity");
  fireEvent.click(generated.getByRole("button", { name: "Open Code" }));
  expect(useEditorStore.getState().screen).toEqual({ view: "code" });
  expect(useCodeScreenStore.getState().tab).toBe("files");
});

test.each([
  [{}, "0 of 3"],
  [{ autos: { path: "frc/robot/RobotContainer.java", kind: "block" as const } }, "1 of 3"],
])("the Files row counts the pieces that have a file: %#", (homes, note) => {
  desktop();
  const robotCode = defaultDestinations();
  robotCode.java.homes = homes;
  useSettingsStore.setState({ defaultLang: "java", robotCode });
  render(<SettingsModal onClose={() => {}} />);
  openTab("Robot code");
  expect(within(screen.getByRole("region", { name: "Generated code" })).getByText(note)).toBeInTheDocument();
});

test("the footer offers no Cancel, because every setting has already applied", () => {
  // settings write through on change, so a Cancel beside Done would close the
  // sheet with the change kept.
  render(<SettingsModal onClose={() => {}} />);
  expect(screen.queryByRole("button", { name: "Cancel" })).toBeNull();
  expect(screen.getByRole("button", { name: "Done" })).toBeTruthy();
});

test.each([false, true])("rotation units persist both choices on desktop=%s", (desktop) => {
  if (desktop) vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn().mockResolvedValue(undefined) } });
  render(<SettingsModal onClose={() => {}} />);
  openTab("Units");
  const section = within(screen.getByRole("region", { name: "Paths and field" }));
  const units = within(section.getByRole("radiogroup", { name: "Rotation units" }));
  expect(units.getByRole("radio", { name: "rad" })).toHaveAttribute("aria-checked", "true");
  fireEvent.click(units.getByRole("radio", { name: "deg" }));
  expect(units.getByRole("radio", { name: "deg" })).toHaveAttribute("aria-checked", "true");
  expect(useSettingsStore.getState()).toMatchObject({ angularUnit: "deg", units: "m", massUnit: "kg" });
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).angularUnit).toBe("deg");
  fireEvent.click(units.getByRole("radio", { name: "rad" }));
  expect(units.getByRole("radio", { name: "rad" })).toHaveAttribute("aria-checked", "true");
  expect(useSettingsStore.getState().angularUnit).toBe("rad");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).angularUnit).toBe("rad");
  expect(section.getByRole("note", { name: /^Headings, rotation targets, turn rates and angular limits\. Generated code writes angles in this unit\.$/ })).toBeInTheDocument();
});

const otherRadio = (name: string) => within(within(screen.getByRole("region", { name: "Paths and field" }))
  .getByRole("radiogroup", { name })).getAllByRole("radio")
  .find((radio) => radio.getAttribute("aria-checked") !== "true")!;

test.each(["path", "auto"] as const)("holds every setting while the open %s Code view's draft does not parse", (page) => {
  const store = page === "path" ? useEditorStore : useAutoEditorStore;
  act(() => {
    useEditorStore.getState().setScreen({ view: page, id: "open" });
    // an open path is one its editor holds open.
    if (page === "path") useEditorStore.setState({ pathId: "open", openPathId: "open" });
    store.getState().setCodeBlocked(true);
  });
  render(<SettingsModal onClose={() => {}} />);
  const hold = "Fix the code before changing settings";
  expect(screen.getByText(hold)).toBeVisible();
  const general = screen.getByRole("group", { name: "Settings" });
  expect(general).toBeDisabled();
  expect(general).toHaveAttribute("title", hold);
  expect(general).toHaveAccessibleDescription(hold);
  expect(screen.getByRole("switch", { name: "Learn button" })).toBeDisabled();
  expect(screen.getByRole("switch", { name: "Donate button" })).toBeDisabled();
  openTab("Units");
  const settings = screen.getByRole("group", { name: "Settings" });
  expect(settings).toBeDisabled();
  const angle = useSettingsStore.getState().angularUnit;
  const other = otherRadio("Rotation units");
  expect(other).toBeDisabled();
  fireEvent.click(other);
  expect(useSettingsStore.getState().angularUnit).toBe(angle);
  openTab("Workspace");
  expect(screen.getByRole("button", { name: "Import" })).toBeDisabled();
  expect(screen.getByRole("tab", { name: "Appearance" })).toBeEnabled();
  openTab("Units");
  // the draft parses: everything is back.
  act(() => store.getState().setCodeBlocked(false));
  expect(screen.getByRole("group", { name: "Settings" })).toBeEnabled();
  expect(screen.getByRole("group", { name: "Settings" })).not.toHaveAttribute("title");
  expect(screen.queryByText(hold)).toBeNull();
  fireEvent.click(otherRadio("Rotation units"));
  expect(useSettingsStore.getState().angularUnit).not.toBe(angle);
});

test("takes no setting through the debounce before a parse, and does not change look", () => {
  act(() => {
    useEditorStore.getState().setScreen({ view: "path", id: "open" });
    useEditorStore.setState({ pathId: "open", openPathId: "open" });
    useEditorStore.getState().setCodeBlocked(true, false);
  });
  render(<SettingsModal onClose={() => {}} />);
  openTab("Units");
  const settings = screen.getByRole("group", { name: "Settings" });
  expect(settings).toBeEnabled();
  expect(screen.queryByText("Fix the code before changing settings")).toBeNull();
  const angle = useSettingsStore.getState().angularUnit;
  fireEvent.click(otherRadio("Rotation units"));
  expect(useSettingsStore.getState().angularUnit).toBe(angle);
});

test.each([
  ["Learn button", "showLearn"], ["Donate button", "showDonate"],
] as const)("%s toggles and persists through General settings", async (label, key) => {
  render(<SettingsModal onClose={() => {}} />);
  const toggle = screen.getByRole("switch", { name: label });
  expect(toggle).toBeChecked();
  expect(within(screen.getByRole("region", { name: "Home screen" })).getByRole("switch", { name: label })).toBe(toggle);
  fireEvent.click(toggle);
  expect(useSettingsStore.getState()[key]).toBe(false);
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)[key]).toBe(false);
  await act(async () => {
    useSettingsStore.setState(useSettingsStore.getInitialState(), true);
    await useSettingsStore.getState().hydrate();
  });
  expect(toggle).not.toBeChecked();
  fireEvent.click(toggle);
  expect(useSettingsStore.getState()[key]).toBe(true);
});

test("the help beside Team number is keyboard-focusable", () => {
  render(<SettingsModal onClose={() => {}} />);
  const hint = within(screen.getByRole("region", { name: "Team" })).getByRole("note", {
    name: "Drawn on the robot's bumpers in every field view.",
  });
  expect(hint).toHaveTextContent("?");
  hint.focus();
  expect(hint).toHaveFocus();
});

test("stored preferences keep their keys and come back after a reload", async () => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({
    team: "254", defaultLang: "python", wpilibYear: "2027", units: "m", massUnit: "lb", angularUnit: "rad",
    defaultFieldFocus: "alliance", homeLayout: "tabs", showLearn: false,
  }));
  await act(async () => { await useSettingsStore.getState().hydrate(); });
  render(<SettingsModal onClose={() => {}} />);
  expect(screen.getByRole("textbox", { name: "Team number" })).toHaveValue("254");
  const checked = (name: string) => within(screen.getByRole("radiogroup", { name })).getAllByRole("radio")
    .find((radio) => radio.getAttribute("aria-checked") === "true")?.textContent;
  expect(checked("Open the field on")).toBe("Alliance side");
  expect(checked("Paths and autos")).toBe("Separate tabs");
  expect(screen.getByRole("switch", { name: "Learn button" })).not.toBeChecked();
  openTab("Units");
  const editor = within(screen.getByRole("region", { name: "Paths and field" }));
  const unit = (name: string) => within(editor.getByRole("radiogroup", { name })).getAllByRole("radio")
    .find((radio) => radio.getAttribute("aria-checked") === "true")?.textContent;
  expect(unit("Length units")).toBe("m");
  expect(unit("Mass units")).toBe("lb");
  expect(unit("Rotation units")).toBe("rad");
  expect(useSettingsStore.getState()).toMatchObject({ defaultLang: "python", wpilibYear: "2027" });
});
