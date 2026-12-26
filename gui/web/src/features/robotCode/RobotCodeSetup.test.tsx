import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { act, cleanup, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join } from "node:path";
import { fakeDesktop, type FakeDesktop } from "../../test/fakeDesktop";
import { bundledFieldPath } from "../../test/paths";
import { PRACTICE_ROBOT, PRACTICE_TEMPLATE } from "../../tutorial/practiceProject";
import { RobotCodeScreen } from "./RobotCodeScreen";
import { RobotCodeSettings } from "./RobotCodeSettings";
import { useCodeScreenStore } from "./codeScreenStore";
import { useCodeActivity } from "./codeActivity";
import { useReadBackStore } from "./readBack";
import { insertProcessor } from "./buildGradle";
import { useProjectFactsStore } from "./projectFacts";
import { applyWorkspace, buildWorkspace } from "../../workspace/workspace";
import { usePackStore } from "../packs/packStore";
import { writeCodeFiles, type WriteReport } from "./codeProject";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../bindings/bindingsModel";
import { clearProjectDiscovery } from "../bindings/BindingDiscovery";
import { useMarkOffers, useScanSettings } from "../bindings/foundInCode";
import { useCodeSyncStore } from "../sync/syncStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { DEPOT_RUN } from "../../code/testFixtures";
import type { AutoProject } from "../../workspace/projectStore";
import { CommandsScreen } from "../bindings/CommandsScreen";
import { openCommands } from "../../app/router";
import { insertedDestinations, ownFileDestinations } from "../../test/destinations";

vi.mock("./codeProject", async (load) => {
  const actual = await load<typeof import("./codeProject")>();
  return { ...actual, writeCodeFiles: vi.fn(actual.writeCodeFiles) };
});

vi.mock("../sync/liveUpdate", async (load) => ({ ...await load<typeof import("../sync/liveUpdate")>(), setLiveUpdate: vi.fn(async () => {}) }));
vi.mock("virtual:tempo-vendordeps", () => ({ default: { version: "1.0.0", pythonVersion: "1.0.0", wpilib2026Version: "2026.2.1", defaultBundle: "alpha7",
  bundles: [{ id: "alpha7", wpilibVersion: "2027.0.0-alpha-7", fileName: "Tempo-wpilib2027-alpha7.json" }],
  descriptors: { "Tempo.json": '{\n  "fileName": "Tempo.json",\n  "version": "1.0.0"\n}\n' } } }));

const TWO_PIECE: AutoProject = {
  id: "two-piece", name: "Two Piece", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "n-root", type: "sequence", children: [
    { kind: "composer", id: "n-1", composerId: DEPOT_RUN.id },
    { kind: "command", id: "n-2", commandId: "cmd-spin" },
  ] },
};

let desktop: FakeDesktop;
let folder: string;
let project: string;
let code: string;

beforeEach(() => {
  localStorage.clear();
  folder = mkdtempSync(join(tmpdir(), "tempo-code-setup-"));
  for (const file of PRACTICE_TEMPLATE) {
    mkdirSync(dirname(join(folder, file.path)), { recursive: true });
    writeFileSync(join(folder, file.path), file.contents);
  }
  project = join(folder, PRACTICE_ROBOT);
  code = join(project, "src/main/java");
  // the team's own command fields, which the autos can name.
  const container = join(code, "frc/robot/RobotContainer.java");
  writeFileSync(container, readFileSync(container, "utf8").replace("public class RobotContainer {\n",
    "public class RobotContainer {\n  private final Command spinUp = Commands.none();\n  private final Command feed = Commands.none();\n"));
  desktop = fakeDesktop();
  vi.stubGlobal("__TAURI__", { core: { invoke: desktop.invoke } });
  useProjectStore.setState({ paths: { [DEPOT_RUN.id]: structuredClone(DEPOT_RUN) }, autos: { [TWO_PIECE.id]: structuredClone(TWO_PIECE) } });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations(), codebaseDir: code }, true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useBindingsStore.setState({ bindings: { ...structuredClone(EMPTY_WORKSPACE_BINDINGS),
    commands: [{ id: "cmd-spin", label: "spinUp", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "spinUp", python: "", cpp: "" } }] },
    migrationError: null, replacementPending: false, recoveryRequired: false });
  usePoseStore.setState({ poses: {} });
  useCodeSyncStore.setState({ live: {}, status: {}, notices: [] });
  useReadBackStore.setState({ status: {}, removed: null });
  useCodeScreenStore.setState(useCodeScreenStore.getInitialState(), true);
  useCodeActivity.setState({ entries: [] });
  useProjectFactsStore.setState({ facts: null, key: "", reading: false });
  useScanSettings.setState({ autoAdd: false, offerMark: true });
  useMarkOffers.setState({ dismissed: {} });
  useEditorStore.setState({ screen: { view: "code" } });
  clearProjectDiscovery();
});
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  desktop.dispose();
  rmSync(folder, { recursive: true, force: true });
});

const row = (name: string) => screen.getAllByRole("option").find((entry) => entry.textContent?.includes(name))!;
const chip = (name: string) => row(name)?.querySelector(".rcode-chip")?.textContent;
const read = (path: string) => readFileSync(join(project, path), "utf8");
const gradle = PRACTICE_TEMPLATE.find((file) => file.path.endsWith("/build.gradle"))!.contents;
const manifest = (commands: { name: string; owner: string }[] = []) => {
  mkdirSync(join(project, "build/classes/java/main/META-INF/tempo"), { recursive: true });
  writeFileSync(join(project, "build/classes/java/main/META-INF/tempo/bindings.json"),
    JSON.stringify({ schema: "tempo.bindings/v1", language: "java", commands, sensors: [] }));
};

it.each([true, false])("stops pending Setup field and processor writes after a same-folder workspace import, failed report %s", async (failed) => {
  mkdirSync(join(project, "vendordeps"), { recursive: true });
  writeFileSync(join(project, "vendordeps/Tempo.json"), "{}");
  const pack = usePackStore.getState().getActivePackToml;
  const workspaceFiles = new Map<string, string>();
  const invoke = vi.fn(async (name: string, args?: Record<string, unknown>) => {
    if (name === "write_file") { workspaceFiles.set(String(args?.path), String(args?.contents)); return; }
    if (name === "read_file") return workspaceFiles.get(String(args?.path)) ?? null;
    return desktop.invoke(name, args);
  });
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  const toml = readFileSync(bundledFieldPath, "utf8");
  usePackStore.setState({ getActivePackToml: () => toml });
  let finish!: (report: WriteReport) => void;
  vi.mocked(writeCodeFiles).mockImplementationOnce(() => new Promise((resolve) => { finish = resolve; }));
  try {
    render(<RobotCodeScreen />);
    fireEvent.click(screen.getByRole("button", { name: "Setup guide" }));
    fireEvent.click(within(screen.getByRole("list", { name: "Setup steps" })).getByRole("button", { name: /Field & sensors/ }));
    await screen.findByRole("switch", { name: "Add Tempo's annotation processor to build.gradle" });
    fireEvent.click(within(screen.getByRole("list", { name: "Setup steps" })).getByRole("button", { name: /Review/ }));
    expect(screen.getByText("annotation processor, 2 lines")).toBeInTheDocument();
    expect(screen.getByText("src/main/deploy/tempo/game.toml")).toBeInTheDocument();
    fireEvent.click(screen.getByRole("button", { name: /^Write \d+ files$/ }));
    expect(finish).toBeTypeOf("function");
    await act(async () => {
      await applyWorkspace(buildWorkspace(1));
      finish({ written: [], skipped: [], failed: failed ? [{ id: "poses", file: "FieldPoses.java", message: "The project changed." }] : [] });
    });
    expect(screen.getByRole("alert")).toHaveTextContent("The project changed");
    expect(invoke.mock.calls.some(([name]) => name === "write_deploy_pack" || name === "write_code_file")).toBe(false);
    expect(read("build.gradle")).toBe(gradle);
  } finally {
    usePackStore.setState({ getActivePackToml: pack });
  }
});

it("adds the vendordep from the copy it carries, then the annotation processor's 2 lines, and takes them out again", async () => {
  render(<RobotCodeScreen />);
  await waitFor(() => expect(chip("build.gradle")).toBe("Offer"));
  fireEvent.click(row("build.gradle"));
  const card = () => screen.getByText("Add Tempo's annotation processor?").closest(".rcode-card") as HTMLElement;
  expect(within(card()).getByRole("button", { name: "Add the 2 lines" })).toBeDisabled();
  expect(card()).toHaveTextContent("vendordeps/Tempo.json, which this project doesn't have yet");

  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  const library = screen.getByText("Tempo library installed").closest(".rcode-check") as HTMLElement;
  expect(library).toHaveTextContent("Tempo.json missing");
  await act(async () => fireEvent.click(within(library).getByRole("button", { name: "Add" })));
  expect(read("vendordeps/Tempo.json")).toBe('{\n  "fileName": "Tempo.json",\n  "version": "1.0.0"\n}\n');
  await waitFor(() => expect(screen.getByText("Tempo library installed").closest(".rcode-check")).toHaveTextContent("vendordeps/Tempo.json"));

  fireEvent.click(screen.getByRole("tab", { name: "Code" }));
  await waitFor(() => expect(within(card()).getByRole("button", { name: "Add the 2 lines" })).toBeEnabled());
  await act(async () => fireEvent.click(within(card()).getByRole("button", { name: "Add the 2 lines" })));
  expect(read("build.gradle")).toBe(insertProcessor(gradle, "build.gradle", "Tempo.json").text);
  await waitFor(() => expect(screen.getByText("Annotation processor added")).toBeInTheDocument());
  expect(chip("build.gradle")).toBe("Up to date");

  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Undo" })));
  expect(read("build.gradle")).toBe(gradle);
  await waitFor(() => expect(chip("build.gradle")).toBe("Offer"));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Added vendordeps/Tempo.json")).toBeInTheDocument();
  expect(screen.getByText("Added the annotation processor to build.gradle")).toBeInTheDocument();
  expect(screen.getByText("Removed the annotation processor from build.gradle")).toBeInTheDocument();
});

const gradle2027 = (version: string) => gradle.replace("edu.wpi.first.GradleRIO", "org.wpilib.GradleRIO").replace("2026.2.1", version);
const gradleRioLine = (request: string) => gradle.replace(/^    id "edu\.wpi\.first\.GradleRIO" version "2026\.2\.1"$/m, "    " + request);
const unresolvedGradle = "Tempo can't determine this project's GradleRIO version.";
const alphaDescriptor = "Tempo-wpilib2027-alpha7.json";
const putAlphaDescriptor = () => {
  mkdirSync(join(project, "vendordeps"), { recursive: true });
  writeFileSync(join(project, "vendordeps", alphaDescriptor), "{}");
};
const checkRow = (label: string) => screen.getByText(label, { exact: true }).closest(".rcode-check") as HTMLElement;

it.each([
  [gradle2027("2027.1-1.0"), "This build of Tempo doesn't support GradleRIO 2027.1-1.0."],
  [gradleRioLine('id("org.wpilib.GradleRIO").version("2027.1-1.0")'), "This build of Tempo doesn't support GradleRIO 2027.1-1.0."],
  [gradleRioLine('id "org.wpilib.GradleRIO" version wpilibVersion'), unresolvedGradle],
])("won't install a vendordep from a stale Checks offer (%#)", async (changed, reason) => {
  render(<RobotCodeScreen />);
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  await screen.findByText("Tempo library installed");
  const add = within(checkRow("Tempo library installed")).getByRole("button", { name: "Add" });
  writeFileSync(join(project, "build.gradle"), changed);
  await act(async () => fireEvent.click(add));
  expect(screen.getByText(reason)).toBeInTheDocument();
  expect(existsSync(join(project, "vendordeps", "Tempo.json"))).toBe(false);
  expect(read("build.gradle")).toBe(changed);
});

it.each([
  [gradle2027("2027.1-1.0"), "This build of Tempo doesn't support GradleRIO 2027.1-1.0."],
  [gradleRioLine('id("org.wpilib.GradleRIO") version(wpilibVersion)'), unresolvedGradle],
  [gradleRioLine("alias(libs.plugins.wpilib)"), unresolvedGradle],
])("won't add a processor from a stale Alpha offer (%#)", async (changed, reason) => {
  const alpha = gradle2027("2027.0.0-alpha-7");
  writeFileSync(join(project, "build.gradle"), alpha);
  putAlphaDescriptor();
  render(<RobotCodeScreen />);
  await waitFor(() => expect(chip("build.gradle")).toBe("Offer"));
  fireEvent.click(row("build.gradle"));
  const add = screen.getByRole("button", { name: "Add the 2 lines" });
  expect(add).toBeEnabled();
  writeFileSync(join(project, "build.gradle"), changed);
  await act(async () => fireEvent.click(add));
  expect(screen.getByText(reason)).toBeInTheDocument();
  expect(read("build.gradle")).toBe(changed);
  expect(read(`vendordeps/${alphaDescriptor}`)).toBe("{}");
});

const settingsImport = 'apply from: "configure-plugins.gradle"';

it("won't add a vendordep from stale Checks after settings applies another script", async () => {
  render(<RobotCodeScreen />);
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  await screen.findByText("Tempo library installed");
  const add = within(checkRow("Tempo library installed")).getByRole("button", { name: "Add" });

  writeFileSync(join(project, "settings.gradle"), settingsImport);
  await act(async () => fireEvent.click(add));

  expect(existsSync(join(project, "vendordeps", "Tempo.json"))).toBe(false);
  expect(read("build.gradle")).toBe(gradle);
  expect(screen.getByText(unresolvedGradle)).toBeInTheDocument();
});

it("won't add a processor from a stale Alpha offer after settings applies another script", async () => {
  const alpha = gradle2027("2027.0.0-alpha-7");
  writeFileSync(join(project, "build.gradle"), alpha);
  putAlphaDescriptor();
  render(<RobotCodeScreen />);
  await waitFor(() => expect(chip("build.gradle")).toBe("Offer"));
  fireEvent.click(row("build.gradle"));
  const add = screen.getByRole("button", { name: "Add the 2 lines" });
  expect(add).toBeEnabled();

  writeFileSync(join(project, "settings.gradle"), settingsImport);
  await act(async () => fireEvent.click(add));

  expect(read("build.gradle")).toBe(alpha);
  expect(read(`vendordeps/${alphaDescriptor}`)).toBe("{}");
  expect(screen.getByText(unresolvedGradle)).toBeInTheDocument();
});

it("rechecks settings.gradle before adding a vendordep to a versionless project", async () => {
  const versionless = gradleRioLine('id("org.wpilib.GradleRIO")');
  writeFileSync(join(project, "build.gradle"), versionless);
  render(<RobotCodeScreen />);
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  await screen.findByText("Tempo library installed");
  const add = within(checkRow("Tempo library installed")).getByRole("button", { name: "Add" });
  writeFileSync(join(project, "settings.gradle"),
    'pluginManagement { plugins { id("org.wpilib.GradleRIO").version("2027.1-1.0") } }');
  await act(async () => fireEvent.click(add));
  expect(screen.getByText("This build of Tempo doesn't support GradleRIO 2027.1-1.0.")).toBeInTheDocument();
  expect(existsSync(join(project, "vendordeps", "Tempo.json"))).toBe(false);
  expect(read("build.gradle")).toBe(versionless);
});

it("rechecks a settings pin before adding an Alpha project's processor", async () => {
  const versionless = gradleRioLine('id("org.wpilib.GradleRIO")');
  writeFileSync(join(project, "build.gradle"), versionless);
  writeFileSync(join(project, "settings.gradle"), 'pluginManagement { plugins { id("org.wpilib.GradleRIO") version "2027.0.0-alpha-7" } }');
  putAlphaDescriptor();
  render(<RobotCodeScreen />);
  await waitFor(() => expect(chip("build.gradle")).toBe("Offer"));
  fireEvent.click(row("build.gradle"));
  const add = screen.getByRole("button", { name: "Add the 2 lines" });
  expect(add).toBeEnabled();
  writeFileSync(join(project, "settings.gradle"), 'pluginManagement { plugins { id("org.wpilib.GradleRIO") version wpilibVersion } }');
  await act(async () => fireEvent.click(add));
  expect(screen.getByText(unresolvedGradle)).toBeInTheDocument();
  expect(read("build.gradle")).toBe(versionless);
});

it("doesn't write an old Gradle file after the project gains a different build file", async () => {
  const alpha = gradle2027("2027.0.0-alpha-7");
  rmSync(join(project, "build.gradle"));
  writeFileSync(join(project, "build.gradle.kts"), alpha);
  putAlphaDescriptor();
  render(<RobotCodeScreen />);
  await waitFor(() => expect(chip("build.gradle.kts")).toBe("Offer"));
  fireEvent.click(row("build.gradle.kts"));
  const add = screen.getByRole("button", { name: "Add the 2 lines" });
  expect(add).toBeEnabled();
  const changed = gradle2027("2027.1-1.0");
  writeFileSync(join(project, "build.gradle"), changed);
  await act(async () => fireEvent.click(add));
  expect(screen.getByText("The Gradle build file changed. Run checks again before writing.")).toBeInTheDocument();
  expect(read("build.gradle")).toBe(changed);
  expect(read("build.gradle.kts")).toBe(alpha);
});

it.each([
  [gradle2027("2027.1-1.0"), "This build of Tempo doesn't support GradleRIO 2027.1-1.0."],
  [gradle2027("2028.0.0"), "This build of Tempo doesn't support GradleRIO 2028.0.0."],
  [gradleRioLine('id("org.wpilib.GradleRIO").version("${wpilibVersion}")'), unresolvedGradle],
  [gradleRioLine("alias(libs.plugins.wpilib)"), unresolvedGradle],
  [gradle2027("2027.0.0-alpha-7"), unresolvedGradle, settingsImport],
])("refreshes Checks and Setup for an unsupported or unresolved pin with older files present (%#)", async (gradleAfter: string, unsupported: string, settingsAfter?: string) => {
  const alpha = gradle2027("2027.0.0-alpha-7");
  writeFileSync(join(project, "build.gradle"), insertProcessor(alpha, "build.gradle", alphaDescriptor).text);
  putAlphaDescriptor();
  render(<RobotCodeScreen />);
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  await waitFor(() => expect(checkRow("Tempo library installed")).toHaveTextContent(alphaDescriptor));
  expect(checkRow("Annotation processor")).toHaveTextContent("in build.gradle");

  const changed = insertProcessor(gradleAfter, "build.gradle", alphaDescriptor).text;
  writeFileSync(join(project, "build.gradle"), changed);
  if (settingsAfter) writeFileSync(join(project, "settings.gradle"), settingsAfter);
  fireEvent.click(screen.getByRole("button", { name: "Run checks again" }));
  await waitFor(() => expect(checkRow("Tempo library installed")).toHaveTextContent(unsupported));
  expect(within(checkRow("Tempo library installed")).queryByRole("button", { name: "Add" })).toBeNull();
  expect(checkRow("Annotation processor")).toHaveTextContent(unsupported);
  fireEvent.click(screen.getByRole("tab", { name: "Code" }));
  expect(chip("build.gradle")).toBe("Unavailable");
  fireEvent.click(screen.getByRole("button", { name: "Setup guide" }));
  expect(screen.getAllByText(unsupported).length).toBeGreaterThan(0);
  expect(screen.queryByRole("button", { name: "Add it" })).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: /Field & sensors/ }));
  expect(screen.getAllByText(unsupported).length).toBeGreaterThan(0);
  expect(screen.queryByRole("switch", { name: "Add Tempo's annotation processor to build.gradle" })).toBeNull();
  expect(read("build.gradle")).toBe(changed);
  expect(read(`vendordeps/${alphaDescriptor}`)).toBe("{}");
});

it("reads the WPILib year from GradleRIO and checks whether the project connects the drivetrain", async () => {
  useSettingsStore.setState({ wpilibYear: "2027" });
  render(<><RobotCodeScreen section="setup" /><RobotCodeSettings /></>);
  // no call in the project yet: the call is offered to copy, and nothing is blocked.
  await screen.findByRole("tab", { name: "Checks" });
  expect(screen.queryByRole("region", { name: "The call that connects the drivetrain" })).toBeNull();
  expect(screen.queryByRole("textbox", { name: "Read pose" })).toBeNull();
  expect(screen.queryByRole("textbox", { name: "Drivetrain class" })).toBeNull();
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  expect(screen.getByText("GradleRIO 2026.2.1 in the project")).toBeInTheDocument();
  const check = () => screen.getByText("Drivetrain connected").closest(".rcode-check") as HTMLElement;
  expect(check()).toHaveTextContent("not found");
  expect(check()).toHaveAttribute("data-tone", "accent");
  expect(within(check()).getByRole("button", { name: "Copy the call" })).toBeInTheDocument();
  expect(screen.queryByText("Drivetrain methods found")).toBeNull();

  // a call that builds its own config: found, with what to change.
  const path = join(code, "frc/robot/Drivetrain.java");
  const original = readFileSync(path, "utf8");
  const withCall = (config: string) => original.replace("    // Motors, gyro and pose estimator are created here.\n",
    `    // Motors, gyro and pose estimator are created here.\n    Tempo.configure(RobotState.getInstance()::getEstimatedPose, pose -> m_pose = pose,\n        () -> m_speeds, this::driveRobotRelative, ${config}, this);\n`);
  writeFileSync(path, withCall("new TempoConfig().withMass(54)"));
  const line = withCall("x").split("\n").findIndex((text) => text.includes("Tempo.configure(")) + 1;
  act(() => { window.dispatchEvent(new Event("focus")); });
  await waitFor(() => expect(check()).toHaveTextContent(`Drivetrain.java, line ${line} · passes a TempoConfig built in the call`));
  expect(check()).toHaveTextContent("Change the fifth argument to TempoSetup.CONFIG.");
  expect(check()).toHaveAttribute("data-tone", "accent");
  expect(within(check()).queryByRole("button")).toBeNull();

  // the call with Tempo's config, with lambdas and another object's getter for the drivetrain: connected.
  writeFileSync(path, withCall("TempoSetup.CONFIG"));
  act(() => { window.dispatchEvent(new Event("focus")); });
  await waitFor(() => expect(check()).toHaveTextContent(`Drivetrain.java, line ${line}`));
  expect(check()).toHaveAttribute("data-tone", "success");

  const year = screen.getByText("WPILib year").closest(".rcode-check") as HTMLElement;
  fireEvent.click(within(year).getByRole("button", { name: "Use 2026" }));
  expect(useSettingsStore.getState().wpilibYear).toBe("2026");
});

it("offers to mark a command Tempo's autos use once the processor is in, and marks it outside Tempo's block", async () => {
  // the processor is in, but with nothing marked yet it has written no list.
  writeFileSync(join(project, "build.gradle"), insertProcessor(gradle, "build.gradle", "Tempo.json").text);
  render(<RobotCodeScreen />);
  await waitFor(() => expect(screen.getByRole("button", { name: /^Write \d+ changes?$/ })).toBeEnabled());
  await act(async () => fireEvent.click(screen.getByRole("button", { name: /^Write \d+ changes?$/ })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  fireEvent.click(row("Commands & sensors"));
  const offer = await screen.findByText("Mark spinUp so a rename can't break your autos?");
  const card = offer.closest(".rcode-card") as HTMLElement;
  expect(card).toHaveTextContent("Tempo adds @TempoCommand to the spinUp field in RobotContainer.java.");
  expect(screen.getByRole("button", { name: "Mark it @TempoCommand" })).toBeInTheDocument();
  await act(async () => fireEvent.click(within(card).getByRole("button", { name: "Mark spinUp" })));
  const container = readFileSync(join(code, "frc/robot/RobotContainer.java"), "utf8");
  expect(container).toContain("  @TempoCommand private final Command spinUp = Commands.none();");
  // the import goes with the team's own imports, after Tempo's.
  expect(container).toContain("\nimport com.tempo.TempoCommand;\nimport frc.robot.Constants.OperatorConstants;\n");
  await waitFor(() => expect(screen.queryByText("Mark spinUp so a rename can't break your autos?")).toBeNull());
  // Tempo's block is still found where it was, so the file stays up to date.
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  const entry = screen.getByText("Marked spinUp @TempoCommand").closest(".rcode-activity__entry") as HTMLElement;
  // the mark's backup restores from its own Activity entry.
  await act(async () => fireEvent.click(within(entry).getByRole("button", { name: "Restore backup" })));
  await waitFor(() => expect(readFileSync(join(code, "frc/robot/RobotContainer.java"), "utf8")).not.toContain("@TempoCommand private final Command spinUp"));
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  expect(screen.getByText("Tempo's blocks found").closest(".rcode-check")).toHaveTextContent("1 of 1");
});

it("lists a command used in Tempo's autos that Library lacks, adds it, and undoes the add", async () => {
  manifest();
  render(<RobotCodeScreen />);
  await waitFor(() => expect(screen.getByRole("button", { name: /^Write \d+ changes?$/ })).toBeEnabled());
  await act(async () => fireEvent.click(screen.getByRole("button", { name: /^Write \d+ changes?$/ })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  const path = join(code, "frc/robot/RobotContainer.java");
  const written = readFileSync(path, "utf8");
  const use = written.lastIndexOf("spinUp");
  writeFileSync(path, `${written.slice(0, use)}feed${written.slice(use + "spinUp".length)}`);
  act(() => { clearProjectDiscovery(); window.dispatchEvent(new Event("focus")); });
  await waitFor(() => expect(chip("Commands & sensors")).toBe("1 new"));
  fireEvent.click(row("Commands & sensors"));
  const card = screen.getByText("1 found that Library doesn't have yet").closest(".rcode-card") as HTMLElement;
  expect(card).toHaveTextContent("feed used in Tempo's autos, not marked yet");
  fireEvent.click(within(card).getByRole("button", { name: "Add to Library" }));
  expect(useBindingsStore.getState().bindings.commands.map((command) => command.codeRefs.java)).toEqual(["spinUp", "feed"]);
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Added a command to Library")).toBeInTheDocument();
  expect(screen.getByText("feed (used in Tempo's autos).")).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Undo" }));
  expect(useBindingsStore.getState().bindings.commands.map((command) => command.codeRefs.java)).toEqual(["spinUp"]);
  expect(useBindingsStore.getState().migrationError).toBeNull();
});

it("lists a command Tempo's autos use in Library's Found section, unmarked, with a link to the auto-add settings", async () => {
  manifest();
  const first = render(<RobotCodeScreen />);
  await waitFor(() => expect(screen.getByRole("button", { name: /^Write \d+ changes?$/ })).toBeEnabled());
  await act(async () => fireEvent.click(screen.getByRole("button", { name: /^Write \d+ changes?$/ })));
  await waitFor(() => expect(chip("RobotContainer.java")).toBe("Up to date"));
  first.unmount();
  const path = join(code, "frc/robot/RobotContainer.java");
  const written = readFileSync(path, "utf8");
  const use = written.lastIndexOf("spinUp");
  writeFileSync(path, `${written.slice(0, use)}feed${written.slice(use + "spinUp".length)}`);
  clearProjectDiscovery();
  openCommands();
  render(<CommandsScreen />);
  const found = await screen.findByRole("region", { name: "Found in robot code" });
  const entry = within(found).getByLabelText("Found command feed");
  expect(entry).toHaveTextContent("feed");
  expect(entry).toHaveTextContent("Used in Tempo's autos, not marked");
  expect(entry).not.toHaveTextContent("@TempoCommand");
  expect(within(found).getByRole("link", { name: "Auto-add settings" })).toBeInTheDocument();
  fireEvent.click(within(entry).getByRole("button", { name: "Add command feed" }));
  expect(useBindingsStore.getState().bindings.commands.map((command) => command.codeRefs.java)).toEqual(["spinUp", "feed"]);
});

it("opens the setup guide by itself once, the first time it shows with no robot project", () => {
  useSettingsStore.setState({ codebaseDir: "" });
  const first = render(<RobotCodeScreen />);
  expect(screen.getByRole("list", { name: "Setup steps" })).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
  expect(screen.queryByRole("list", { name: "Setup steps" })).toBeNull();
  first.unmount();
  render(<RobotCodeScreen />);
  expect(screen.queryByRole("list", { name: "Setup steps" })).toBeNull();
});

function RoutedCodeScreen() {
  const current = useEditorStore((state) => state.screen);
  return <RobotCodeScreen section={current.view === "code" ? current.id : undefined} />;
}

it.each([
  ["Files", "Open full code", "autos", "TempoPaths.java"],
  ["Drivetrain", "Open configure code", "call", "Configure call"],
  ["Drivetrain", "Open autos creation code", "create", "Create the autos"],
])("opens the full code from Setup's %s step without writing files", async (step, button, id, name) => {
  useSettingsStore.setState({ robotCode: ownFileDestinations() });
  const before = read("src/main/java/frc/robot/RobotContainer.java");
  render(<RoutedCodeScreen />);
  fireEvent.click(screen.getByRole("button", { name: "Setup guide" }));
  fireEvent.click(within(screen.getByRole("list", { name: "Setup steps" })).getByRole("button", { name: new RegExp(step) }));
  fireEvent.click(await screen.findByRole("button", { name: button }));
  expect(screen.queryByRole("list", { name: "Setup steps" })).toBeNull();
  expect(useEditorStore.getState().screen).toEqual({ view: "code", id });
  expect(useCodeScreenStore.getState().view).toBe("whole");
  expect(row(name)).toHaveAttribute("aria-selected", "true");
  fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
  expect(screen.getByRole("textbox", { name: new RegExp(`^${name}.*draft editor$`) })).toBeInTheDocument();
  expect(read("src/main/java/frc/robot/RobotContainer.java")).toBe(before);
  expect(existsSync(join(code, "frc/robot/TempoPaths.java"))).toBe(false);
});

it("opens configure code from Checks alongside its quick copy", async () => {
  render(<RoutedCodeScreen />);
  fireEvent.click(screen.getByRole("tab", { name: "Checks" }));
  const edit = await screen.findByRole("button", { name: "Open call" });
  expect(screen.getByRole("button", { name: "Copy the call" })).toBeInTheDocument();
  fireEvent.click(edit);
  expect(useEditorStore.getState().screen).toEqual({ view: "code", id: "call" });
  expect(row("Configure call")).toHaveAttribute("aria-selected", "true");
});

it("adds what it finds by itself with auto-add on, logging it with Undo", async () => {
  useScanSettings.setState({ autoAdd: true });
  manifest([{ name: "intake", owner: "frc.robot.RobotContainer" }]);
  render(<RobotCodeScreen />);
  await waitFor(() => expect(useBindingsStore.getState().bindings.commands.map((command) => command.codeRefs.java)).toEqual(["spinUp", "intake"]));
  fireEvent.click(screen.getByRole("tab", { name: "Activity" }));
  expect(screen.getByText("Added a command to Library")).toBeInTheDocument();
  expect(screen.getByText(/Auto-add is on\.$/)).toBeInTheDocument();
  expect(existsSync(join(project, "vendordeps/Tempo.json"))).toBe(false);
});
