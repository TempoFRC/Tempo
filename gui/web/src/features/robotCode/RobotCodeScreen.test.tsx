import { beforeEach, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { RobotCodeScreen } from "./RobotCodeScreen";
import { useCodeScreenStore } from "./codeScreenStore";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../bindings/bindingsModel";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { usePoseStore } from "../poses/poseStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { desktopHost } from "../../platform/tauriBridge";
import { RobotCodeSettings } from "./RobotCodeSettings";
import { useAppUiStore } from "../../app/appUiStore";
import { defaultDestinations } from "./destinations";
import { PACK_GOES } from "./codeFiles";
import { PACK_TOML } from "../../test/itemsPack";
import { DEPOT_RUN, DEPOT_SWEEP } from "../../code/testFixtures";
import { changeCode, codeValue } from "../../test/codeView";
import { useCodeDrafts } from "./codeDrafts";
import { downloadTextFile } from "../../platform/saveFile";
import { useCodeSyncStore } from "../sync/syncStore";

vi.mock("../../platform/tauriBridge", async (original) => ({ ...await original<typeof import("../../platform/tauriBridge")>(), desktopHost: vi.fn(() => false) }));

vi.mock("../../platform/saveFile", async (original) => ({ ...await original<typeof import("../../platform/saveFile")>(), downloadTextFile: vi.fn() }));

const writeText = vi.fn().mockResolvedValue(undefined);

beforeEach(() => {
  localStorage.clear();
  vi.clearAllMocks();
  Object.defineProperty(navigator, "clipboard", { configurable: true, value: { writeText } });
  useProjectStore.setState({ paths: {}, autos: {} });
  // the browser build has no robot project, so no piece has a file.
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: defaultDestinations() }, true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT) } });
  useBindingsStore.setState({ bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS) });
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePoseStore.setState({ poses: {} });
  useCodeScreenStore.setState(useCodeScreenStore.getInitialState(), true);
  useCodeDrafts.setState({ drafts: {} });
  useCodeSyncStore.setState({ master: false, live: {} });
  useAppUiStore.getState().closeSettings();
  useEditorStore.setState({ screen: { view: "code" } });
  vi.mocked(desktopHost).mockReturnValue(false);
});

const rows = () => screen.getAllByRole("option").map((row) => row.querySelector(".rcode-frow__name")!.textContent);
const file = (name: string) => screen.getAllByRole("option").find((row) => row.querySelector(".rcode-frow__name")!.textContent === name)!;
const code = (name: string) => screen.getByRole("region", { name: `${name} code` });
const PIECES = ["Autos and paths", "Waypoints", "Robot config", "Configure call"];
/** the Code screen beside Settings > Robot code. */
const withSettings = (section?: string) => render(<><RobotCodeScreen section={section} /><RobotCodeSettings /></>);

it.each(["java", "python", "cpp"] as const)("shows the %s robot config as a member to paste, with no file around it", (lang) => {
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: defaultDestinations(), defaultLang: lang }, true);
  render(<RobotCodeScreen />);
  expect(rows()).toEqual(PIECES);
  expect(document.querySelector(".rcode-file__path")).toHaveTextContent(/^Autos and paths$/);
  fireEvent.click(file("Robot config"));
  expect(code("Robot config")).toHaveTextContent(lang === "python" ? "CONFIG = (TempoConfig()" : lang === "cpp" ? "inline static const tempo::TempoConfig kConfig = tempo::TempoConfig{}" : "public static final TempoConfig CONFIG = new TempoConfig()");
  expect(code("Robot config")).not.toHaveTextContent("Tempo's GUI writes this");
  expect(code("Robot config")).not.toHaveTextContent(/(?:Tempo\.|wpi::)configure\(/);
  // a piece shown to copy is its code and Copy: no chip, card or settings.
  expect(file("Robot config").querySelector(".rcode-chip")).toBeNull();
  expect(document.querySelector(".rcode-card")).toBeNull();
  expect(document.querySelector(".rcode-details")).toBeNull();
});

it.each(["java", "python", "cpp"] as const)("names no file or path on the %s Code screen but the one the robot reads its game pack from, and gives each piece a Copy button", async (lang) => {
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: defaultDestinations(), defaultLang: lang }, true);
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [DEPOT_SWEEP.id]: structuredClone(DEPOT_SWEEP) } });
  usePoseStore.setState({ poses: { hub: { id: "hub", name: "Hub shot", kind: "waypoint", x: 3, y: 4, headingRad: 0.5, createdAt: 1, updatedAt: 1 } } });
  usePackStore.getState().setActivePack(usePackStore.getState().addPackToml(PACK_TOML).id);
  render(<RobotCodeScreen />);
  expect(rows()).toEqual([...PIECES, "Game pack"]);
  /** everything a row shows and copies, less the library headers C++ code includes. */
  const shown: string[] = [];
  const add = (text: string) => shown.push(text.replace(/#include <[^>\n]+>/g, ""));
  /** a source or data file's name, with the folders written before it. */
  const PATH = /(?:[\w-]+\/)*[\w-]+\.(?:java|py|h|hpp|cpp|toml|json)\b/g;
  for (const name of PIECES) {
    fireEvent.click(file(name));
    expect(file(name)).toHaveAttribute("aria-selected", "true");
    add(document.body.textContent!);
    writeText.mockClear();
    await act(async () => fireEvent.click(screen.getByRole("button", { name: "Copy" })));
    expect(writeText).toHaveBeenCalledTimes(1);
    const copied = writeText.mock.calls[0][0] as string;
    expect(copied.trim(), name).not.toBe("");
    add(copied);
  }
  fireEvent.click(file("Game pack"));
  expect(screen.getByRole("button", { name: "Export TOML" })).toBeEnabled();
  // the one exception: the Game pack row's card says where the robot reads its pack, once, and that title holds the only path on the screen.
  const pack = document.body.textContent!;
  expect(PACK_GOES).toBe("The robot reads this from deploy/tempo/game.toml");
  const titles = [...document.querySelectorAll("p, span, div")].filter((element) => element.children.length === 0 && element.textContent === PACK_GOES);
  expect(titles).toHaveLength(1);
  expect(titles[0].closest(".rcode-card__title")).not.toBeNull();
  expect(pack.split(PACK_GOES)).toHaveLength(2);
  expect(PACK_GOES.match(PATH)).toEqual(["deploy/tempo/game.toml"]);
  expect(pack.replace(PACK_GOES, "\n").match(PATH)).toBeNull();
  for (const text of shown) {
    expect(text.match(PATH)).toBeNull();
    expect(text).not.toContain(PACK_GOES);
    expect(text).not.toMatch(/\.(java|py|h|hpp|cpp)\b/);
    for (const name of ["TempoSetup", "TempoPaths", "FieldPoses", "RobotContainer", "frc/robot", "tempo_setup", "tempo_paths", "robotcontainer"]) expect(text).not.toContain(name);
  }
  // the pieces are generated from the workspace: the path, the saved waypoint and the config are all there to copy.
  expect(shown.join("\n")).toContain(lang === "cpp" ? "kHubShot" : "HUB_SHOT");
  expect(shown.join("\n")).toContain("Depot Sweep");
  expect(shown.join("\n")).toContain(lang === "cpp" ? "tempo::wpi::configure(" : "Tempo.configure(");
});

it("names where an empty piece's content is made, and titles each row's dot with what it means", () => {
  render(<RobotCodeScreen />);
  expect(document.querySelector(".rcode-file__empty")).toHaveTextContent(/^Nothing to generate yet\?$/);
  expect(screen.getByRole("note", { name: "Make a path or an auto on Home." })).toBeInTheDocument();
  expect(screen.queryByRole("region", { name: "Autos and paths code" })).toBeNull();
  expect(file("Robot config").querySelector(".rcode-dot")).toHaveAttribute("title", "Not written to the robot project");
});

it("lists the pieces of generated code and, on the web, only copies them", async () => {
  render(<RobotCodeScreen />);
  expect(screen.getByRole("heading", { level: 1, name: "Robot code" })).toBeInTheDocument();
  expect(rows()).toEqual(PIECES);
  // a piece's row names the piece and nothing under it.
  expect(file("Autos and paths").querySelector(".rcode-frow__what")).toBeNull();
  expect(screen.queryByRole("button", { name: /^Write/ })).toBeNull();
  expect(screen.queryByRole("switch", { name: "Live update for every file" })).toBeNull();
  expect(screen.queryByRole("button", { name: "Setup guide" })).toBeNull();
  expect(screen.queryByRole("button", { name: "Create a file…" })).toBeNull();
  expect(screen.queryByRole("button", { name: "Add to a file…" })).toBeNull();
  expect(screen.getByTitle("Robot code settings")).toHaveTextContent("Java · WPILib 2026");
  expect(screen.getByText("Generated code")).toBeInTheDocument();
  expect(screen.queryByText("Tempo's code")).toBeNull();
  fireEvent.click(file("Robot config"));
  expect(file("Robot config")).toHaveAttribute("aria-selected", "true");
  expect(useEditorStore.getState().screen).toEqual({ view: "code", id: "setup" });
  expect(code("Robot config")).toHaveTextContent("public static final TempoConfig CONFIG = new TempoConfig() .withModule(");
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Copy" })));
  expect(writeText).toHaveBeenLastCalledWith(expect.stringContaining("public static final TempoConfig CONFIG = new TempoConfig()"));
});

it("in the browser build, shows the code alone, with no robot project, Live update or note about the desktop app", () => {
  useCodeScreenStore.setState({ tab: "activity", view: "place" });
  render(<RobotCodeScreen section="setup" />);
  expect(screen.queryByText(/desktop app/)).toBeNull();
  expect(screen.getAllByRole("tab").map((tab) => tab.textContent)).toEqual(["Code"]);
  expect(screen.getByRole("tab", { name: "Code" })).toHaveAttribute("aria-selected", "true");
  expect(screen.queryByRole("group", { name: "View" })).toBeNull();
  expect(code("Robot config")).toHaveTextContent("import com.tempo.config.TempoConfig;");
  expect(screen.queryByRole("group", { name: "Robot config settings" })).toBeNull();
  for (const label of ["Copied by hand", "Written to", "Destination", "Where it goes", "Live update", "Backups", "Stop writing this file", "If both change", "Read edits back"]) {
    expect(screen.queryByText(label)).toBeNull();
  }
});

it("opens Settings at Robot code from the header", () => {
  render(<RobotCodeScreen section="autos" />);
  fireEvent.click(screen.getByTitle("Robot code settings"));
  expect(useAppUiStore.getState()).toMatchObject({ settingsOpen: true, settingsTab: "robot-code" });
});

it("opens the piece a route names, and the waypoints by their route id", () => {
  render(<RobotCodeScreen section="waypoints" />);
  expect(file("Waypoints")).toHaveAttribute("aria-selected", "true");
  expect(code("Waypoints")).toHaveTextContent("Field poses in meters, blue-alliance origin.");
});

it("opens the robot config from Robot's Setup code", () => {
  const view = render(<RobotCodeScreen section="autos" />);
  view.rerender(<RobotCodeScreen section="setup" />);
  expect(file("Robot config")).toHaveAttribute("aria-selected", "true");
});

it.each(["java", "python", "cpp"] as const)("sets the %s language and year in Settings > Robot code", (lang) => {
  withSettings();
  act(() => useSettingsStore.getState().update({ defaultLang: lang, wpilibYear: "2027" }));
  expect(screen.getByRole("radio", { name: lang === "java" ? "Java" : lang === "cpp" ? "C++" : "Python" })).toHaveAttribute("aria-checked", "true");
  expect(screen.getByRole("radio", { name: "2027" })).toHaveAttribute("aria-checked", "true");
  expect(screen.getByTitle("Robot code settings")).toHaveTextContent("WPILib 2027");
  fireEvent.click(screen.getByRole("radio", { name: "2026" }));
  expect(useSettingsStore.getState().wpilibYear).toBe("2026");
});

it("shows the call that connects the drivetrain on the Code screen and not in Settings > Robot code, with Copy and nothing to fill in", async () => {
  withSettings("call");
  // the call is code to copy, not a setting.
  expect(screen.queryByRole("region", { name: "The call that connects the drivetrain" })).toBeNull();
  expect(screen.queryByText("Add this once to your robot code")).toBeNull();
  expect(file("Configure call")).toHaveAttribute("aria-selected", "true");
  const call = code("Configure call");
  expect(call).toHaveTextContent("Tempo.configure(");
  expect(call).toHaveTextContent("this::getRobotRelativeSpeeds,");
  // the config has no file, so the call names its member alone, under one comment line that says where it is.
  expect(call).toHaveTextContent(/this::driveRobotRelative,\s*CONFIG,/);
  expect(call).toHaveTextContent("// CONFIG is in the Robot config code.");
  expect(document.body.textContent).not.toMatch(/drive subsystem|constructor/);
  for (const name of ["Drivetrain class", "Read pose", "Reset pose", "Read robot-relative speeds", "Drive robot-relative", "Package", "Setup class", "Autos class", "Waypoints class"]) {
    expect(screen.queryByRole("textbox", { name })).toBeNull();
    expect(screen.queryByLabelText(name)).toBeNull();
  }
  expect(screen.queryByRole("combobox", { name: "Setup goes in" })).toBeNull();
  expect(screen.queryByRole("button", { name: "Open Code" })).toBeNull();
  // with no robot project to read, as in the browser, there is no check of the project.
  expect(screen.queryByText("In your project")).toBeNull();
  const copied = /^import com\.tempo\.Tempo;\n\n\/\/ CONFIG is in the Robot config code\.\nTempo\.configure\(\n    this::getPose,/;
  await act(async () => fireEvent.click(within(document.querySelector(".rcode-file__bar") as HTMLElement).getByRole("button", { name: "Copy" })));
  expect(writeText).toHaveBeenLastCalledWith(expect.stringMatching(copied));
});

it("moves through the list of pieces with the arrow keys", () => {
  render(<RobotCodeScreen />);
  const first = file("Autos and paths");
  expect(first).toHaveAttribute("tabindex", "0");
  fireEvent.keyDown(first, { key: "ArrowDown" });
  expect(file("Waypoints")).toHaveAttribute("aria-selected", "true");
  expect(document.activeElement).toBe(file("Waypoints"));
  fireEvent.keyDown(file("Waypoints"), { key: "End" });
  expect(file("Configure call")).toHaveAttribute("aria-selected", "true");
});

it("in the desktop build without its shell, lists Tempo's code to copy, with no view switch and nothing to place", () => {
  vi.mocked(desktopHost).mockReturnValue(true);
  useCodeScreenStore.setState({ view: "place" });
  render(<RobotCodeScreen />);
  expect(screen.getAllByRole("tab").map((tab) => tab.textContent)).toEqual(["Code", "Activity", "Checks"]);
  expect(screen.getByText("Tempo's code")).toBeInTheDocument();
  expect(rows()).toEqual(PIECES);
  expect(screen.queryByRole("group", { name: "View" })).toBeNull();
  expect(screen.queryByRole("region", { name: "Place Tempo's code" })).toBeNull();
  expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
  fireEvent.click(screen.getByRole("option", { name: /Robot config/ }));
  expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
  expect(screen.queryByRole("button", { name: "Create a file…" })).toBeNull();
});

it("shows the chooser on by default, and turning it off leaves the autos out of it", () => {
  withSettings("autos");
  const chooser = screen.getByRole("switch", { name: "Add autos to the chooser" });
  expect(chooser).toBeChecked();
  expect(chooser).toBeEnabled();
  fireEvent.click(chooser);
  const lang = useSettingsStore.getState().defaultLang;
  expect(useSettingsStore.getState().robotCode[lang].chooser).toBe(false);
  expect(screen.getByRole("switch", { name: "Add autos to the chooser" })).not.toBeChecked();
});

it("keeps the chooser on for Python autos, which are pasted into a constructor", () => {
  useSettingsStore.getState().update({ defaultLang: "python" });
  withSettings("autos");
  const chooser = screen.getByRole("switch", { name: "Add autos to the chooser" });
  expect(chooser).toBeChecked();
  expect(chooser).toBeDisabled();
});


it("edits, copies, reviews and applies the Robot config without writing a robot file", async () => {
  render(<RobotCodeScreen section="setup" />);
  fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
  const editor = () => screen.getByRole("textbox", { name: "Robot config draft editor" });
  const original = codeValue(editor());
  expect(original).toContain(".withMass(54)");
  const next = original.replace(".withMass(54)", ".withMass(61)");
  changeCode(editor(), next);
  expect(useRobotStore.getState().config.mass).toBe("54 kg");
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Copy draft" })));
  expect(writeText).toHaveBeenLastCalledWith(next);
  const apply = () => screen.getByRole("button", { name: "Apply to Robot" });
  expect(apply()).toBeDisabled();
  fireEvent.click(screen.getByRole("button", { name: "Review draft" }));
  expect(codeValue(screen.getByRole("region", { name: "Robot config draft review" }))).toBe(next);
  await act(async () => fireEvent.click(apply()));
  expect(await screen.findByText("Robot settings updated. No robot files were written.")).toBeInTheDocument();
  expect(useRobotStore.getState().config.mass).toBe("61 kg");
});

it("keeps a draft when the model regenerates and requires review before changing its base", () => {
  render(<RobotCodeScreen section="setup" />);
  fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
  const editor = () => screen.getByRole("textbox", { name: "Robot config draft editor" });
  const next = codeValue(editor()).replace(".withMass(54)", ".withMass(61)");
  changeCode(editor(), next);
  act(() => useRobotStore.getState().setRobot({ mass: "57 kg" }));
  expect(codeValue(editor())).toBe(next);
  fireEvent.click(screen.getByRole("button", { name: "Review draft" }));
  expect(screen.getByRole("button", { name: "Apply to Robot" })).toBeDisabled();
  fireEvent.click(screen.getByRole("button", { name: "Keep draft against new code" }));
  expect(screen.getByRole("button", { name: "Apply to Robot" })).toBeEnabled();
  fireEvent.click(screen.getByRole("button", { name: "Reset to generated…" }));
  fireEvent.click(screen.getByRole("button", { name: "Discard draft" }));
  expect(codeValue(editor())).toContain(".withMass(57)");
});

it("exports each game pack with its own draft and filename", async () => {
  const packs = usePackStore.getState();
  const first = packs.addPackToml(PACK_TOML);
  const second = packs.addPackToml(PACK_TOML.replace('"Items"', '"Other field"'));
  packs.setActivePack(first.id);
  render(<RobotCodeScreen />);
  fireEvent.click(file("Game pack"));
  fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
  const editor = () => screen.getByRole("textbox", { name: "Game pack draft editor" });
  const draft = codeValue(editor()).replace('"Items"', '"Draft field"');
  changeCode(editor(), draft);
  fireEvent.click(screen.getByRole("button", { name: "Back to generated" }));
  const exportPack = () => act(async () => fireEvent.click(screen.getByRole("button", { name: "Export TOML" })));
  await exportPack();
  expect(downloadTextFile).toHaveBeenLastCalledWith("draft-field.toml", draft);
  act(() => packs.setActivePack(second.id));
  expect(screen.queryByRole("button", { name: "Copy draft" })).toBeNull();
  await exportPack();
  expect(downloadTextFile).toHaveBeenLastCalledWith("other-field.toml", expect.stringContaining('name = "Other field"'));
  act(() => {
    packs.setPackToml(first.id, PACK_TOML.replace("lengthM = 16", "lengthM = 17"));
    packs.setActivePack(first.id);
  });
  fireEvent.click(screen.getByRole("button", { name: "Edit draft" }));
  expect(codeValue(editor())).toBe(draft);
  fireEvent.click(screen.getByRole("button", { name: "Back to generated" }));
  await exportPack();
  expect(downloadTextFile).toHaveBeenLastCalledWith("draft-field.toml", draft);
});

it("does not show a language or workspace's draft in another scope", () => {
  render(<RobotCodeScreen section="setup" />);
  const edit = () => fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
  const editor = () => screen.getByRole("textbox", { name: "Robot config draft editor" });
  edit();
  const draft = codeValue(editor()).replace(".withMass(54)", ".withMass(61)");
  changeCode(editor(), draft);
  act(() => useSettingsStore.setState({ defaultLang: "python" }));
  expect(screen.queryByRole("button", { name: "Copy draft" })).toBeNull();
  expect(codeValue(code("Robot config"))).toContain("from tempo");
  act(() => useSettingsStore.setState({ defaultLang: "java" }));
  expect(screen.getByRole("button", { name: "Copy draft" })).toBeInTheDocument();
  expect(codeValue(editor())).toBe(draft);
  act(() => useProjectStore.setState((state) => ({ generation: state.generation + 1 })));
  expect(screen.queryByRole("button", { name: "Copy draft" })).toBeNull();
  expect(codeValue(code("Robot config"))).toContain(".withMass(54)");
});

it("retains invalid or out-of-scope Robot config drafts rather than applying them", async () => {
  render(<RobotCodeScreen section="setup" />);
  fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
  const editor = screen.getByRole("textbox", { name: "Robot config draft editor" });
  changeCode(editor, `${codeValue(editor).replace(".withMass(54)", ".withMass(61)")}
void extra() {}
`);
  fireEvent.click(screen.getByRole("button", { name: "Review draft" }));
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Apply to Robot" })));
  await waitFor(() => expect(screen.getByRole("alert")).toHaveTextContent("Apply can change only the TempoConfig declaration."));
  expect(useRobotStore.getState().config.mass).toBe("54 kg");
  expect(screen.getByRole("region", { name: "Robot config draft review" })).toHaveTextContent("extra");
});
