import { act, cleanup, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { invoke, isTauri } from "../../platform/tauriBridge";
import { pickProjectPath } from "../../platform/projectPicker";
import { readCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "./robotStore";
import { connectRobotConstants, disconnectRobotConstants, useConstantStore } from "./constantStore";
import { MeasurementScope } from "../../units/useMeasurements";
import { ALL_ROBOT_UNIT_CHOICES, INERTIA_FACTORS } from "../../test/quantityDrafts";
import { RobotConstantBindings } from "./RobotConstants";

vi.mock("../sync/sourceFiles", () => ({ readCodeFile: vi.fn(), writeCodeFile: vi.fn() }));
vi.mock("../../platform/projectPicker", () => ({ pickProjectPath: vi.fn() }));
vi.mock("../../platform/tauriBridge", () => ({ isTauri: vi.fn(), invoke: vi.fn(), readFile: vi.fn(), writeFile: vi.fn() }));
vi.mock("../../workspace/persist", () => ({ save: vi.fn(), loadPersisted: vi.fn() }));

const ROOT = "/robot", PATH = "src/Constants.java";
const SOURCE = `package frc.robot;
public class Constants {
  public static final double pounds = 120;
  public static final Mass mass = Kilograms.of(60);
  public static final Distance width = Inches.of(26);
  public static final AngularAcceleration acceleration = RadiansPerSecondPerSecond.of(90);
  public static final double runtime = hardware.value();
}`;

beforeEach(() => {
  vi.resetAllMocks();
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  vi.mocked(isTauri).mockReturnValue(true);
  vi.mocked(readCodeFile).mockResolvedValue(SOURCE);
  vi.mocked(pickProjectPath).mockResolvedValue(PATH);
  useSettingsStore.setState({ codebaseDir: ROOT, defaultLang: "java" });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  disconnectRobotConstants();
  useConstantStore.setState({ connection: null, catalog: null, error: null, loading: false });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); });

function choose(label: string, option: string | RegExp): void {
  fireEvent.click(screen.getByRole("combobox", { name: label }));
  fireEvent.click(screen.getByRole("option", { name: option }));
}

async function picker(): Promise<void> {
  await connectRobotConstants({ root: ROOT, path: PATH });
  render(<RobotConstantBindings />);
  fireEvent.click(screen.getByRole("button", { name: "Add binding" }));
}

describe("robot constants file and binding controls", () => {
  it("connects the files found in the project, and names them all", async () => {
    const TUNER_PATH = "src/generated/TunerConstants.java";
    vi.mocked(invoke).mockResolvedValue(["src/Robot.java", PATH, TUNER_PATH]);
    vi.mocked(readCodeFile).mockImplementation(async (_root, path) => path === TUNER_PATH
      ? "package frc.robot.generated;\npublic class TunerConstants {\n  public static final double kDriveGearRatio = 6.75;\n  private static final double kSteerGearRatio = 21.4;\n}" : SOURCE);
    render(<RobotConstantBindings />);
    fireEvent.click(screen.getByRole("button", { name: "Choose files…" }));
    const dialog = within(await screen.findByRole("dialog", { name: "Constants files" }));
    expect(await dialog.findByRole("status")).toHaveTextContent("Found 2 files in the robot project");
    expect(dialog.getByRole("checkbox", { name: PATH })).toBeChecked();
    expect(dialog.getByRole("checkbox", { name: TUNER_PATH })).toBeChecked();
    expect(dialog.getByText("1 constant, 1 private")).toBeInTheDocument();
    fireEvent.click(dialog.getByRole("button", { name: "Use 2 files" }));
    await waitFor(() => expect(useConstantStore.getState().connection).toEqual({ root: ROOT, paths: [PATH, TUNER_PATH], auto: true }));
    expect(await screen.findByText("Found Constants.java, TunerConstants.java · 5 constants")).toBeInTheDocument();
    expect(invoke).toHaveBeenCalledWith("list_code_files", { root: ROOT, extensions: ["java"] });
    expect(writeCodeFile).not.toHaveBeenCalled();
  });

  it("connects a file added by hand and keeps the choice as made", async () => {
    vi.mocked(invoke).mockResolvedValue([]);
    render(<RobotConstantBindings />);
    fireEvent.click(screen.getByRole("button", { name: "Choose files…" }));
    const dialog = within(await screen.findByRole("dialog", { name: "Constants files" }));
    expect(await dialog.findByText("No constants files found")).toBeInTheDocument();
    fireEvent.click(dialog.getByRole("button", { name: "Add file…" }));
    expect(await dialog.findByRole("checkbox", { name: PATH })).toBeChecked();
    expect(pickProjectPath).toHaveBeenCalledWith(false, ROOT);
    fireEvent.click(dialog.getByRole("button", { name: "Use file" }));
    await waitFor(() => expect(useConstantStore.getState().connection).toEqual({ root: ROOT, paths: [PATH], auto: false }));
    expect(readCodeFile).toHaveBeenCalledWith(ROOT, PATH);
  });

  it("cancels file selection without creating a connection", async () => {
    vi.mocked(invoke).mockResolvedValue([PATH]);
    render(<RobotConstantBindings />);
    fireEvent.click(screen.getByRole("button", { name: "Choose files…" }));
    const dialog = within(await screen.findByRole("dialog", { name: "Constants files" }));
    fireEvent.click(dialog.getByRole("button", { name: "Cancel" }));
    await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
    expect(useConstantStore.getState().connection).toBeNull();
  });

  it("requires an explicit source unit for numeric constants and converts pounds", async () => {
    await picker();
    choose("Source constant", /^Constants\.pounds/);
    expect(screen.getByRole("button", { name: "Use constant" })).toBeDisabled();
    fireEvent.click(screen.getByRole("radio", { name: "lb" }));
    expect(screen.getByLabelText("Resolved constant value")).toHaveTextContent("54.43 kg");
    fireEvent.click(screen.getByRole("button", { name: "Use constant" }));
    await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
    expect(useRobotStore.getState().config.mass).toBe("54.431 kg");
    expect(useRobotStore.getState().config.constantBindings!.mass).toEqual({ expression: "(frc.robot.Constants.pounds * 0.45359237)", value: 54.4310844 });
    expect(writeCodeFile).not.toHaveBeenCalled();
    fireEvent.click(screen.getByRole("button", { name: /Robot mass.*Constants.pounds/ }));
    expect(screen.getByRole("combobox", { name: "Source constant" })).toHaveTextContent("pounds");
    expect(screen.getByRole("radio", { name: "lb" })).toHaveAttribute("aria-checked", "true");
    expect(screen.getByLabelText("Resolved constant value")).toHaveTextContent("54.43 kg");
  });

  it("uses typed SI constants without asking for a raw unit", async () => {
    await picker();
    choose("Source constant", /^Constants\.mass/);
    expect(screen.queryByRole("radiogroup", { name: "Source unit" })).toBeNull();
    expect(screen.getByLabelText("Resolved constant value")).toHaveTextContent("60 kg");
    fireEvent.click(screen.getByRole("button", { name: "Use constant" }));
    await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
    expect(useRobotStore.getState().config.constantBindings!.mass.expression).toBe("frc.robot.Constants.mass.in(edu.wpi.first.units.Units.Kilograms)");
    expect(useRobotStore.getState().config.mass).toBe("60 kg");
  });

  it("offers compatible typed angular acceleration constants", async () => {
    await picker();
    choose("Robot property", /Angular acceleration/);
    choose("Source constant", /^Constants\.acceleration/);
    expect(screen.getByRole("button", { name: "Use constant" })).toBeEnabled();
    fireEvent.click(screen.getByRole("button", { name: "Use constant" }));
    await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
    expect(useRobotStore.getState().config.maxAngularAccelerationRadS2).toBe(90);
  });

  it("keeps unresolved constants disabled and excludes incompatible measure dimensions", async () => {
    await picker();
    fireEvent.click(screen.getByRole("combobox", { name: "Source constant" }));
    const unavailable = screen.getByRole("option", { name: /^Constants\.runtime/ });
    expect(unavailable).toHaveAttribute("aria-disabled", "true");
    fireEvent.click(unavailable);
    expect(screen.getByRole("button", { name: "Use constant" })).toBeDisabled();
    expect(screen.queryByRole("option", { name: /^Constants\.width/ })).toBeNull();
  });

  it("requires another review if the source changes while binding", async () => {
    await picker();
    choose("Source constant", /^Constants\.mass/);
    vi.mocked(readCodeFile).mockResolvedValue(SOURCE.replace("Kilograms.of(60)", "Kilograms.of(65)"));
    fireEvent.click(screen.getByRole("button", { name: "Use constant" }));
    expect(await screen.findByRole("alert")).toHaveTextContent("constants file changed");
    expect(useRobotStore.getState().config.constantBindings).toBeUndefined();
    expect(useRobotStore.getState().config.mass).toBe(DEFAULT_ROBOT.mass);
  });

  it("reports source read failures without creating a binding", async () => {
    await picker();
    choose("Source constant", /^Constants\.mass/);
    vi.mocked(readCodeFile).mockRejectedValue(new Error("File disappeared"));
    fireEvent.click(screen.getByRole("button", { name: "Use constant" }));
    await waitFor(() => expect(screen.getAllByRole("alert").length).toBeGreaterThan(0));
    expect(useRobotStore.getState().config.constantBindings).toBeUndefined();
  });

  it("disconnects the selected file through its control", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    render(<RobotConstantBindings />);
    fireEvent.click(screen.getByRole("button", { name: "Disconnect" }));
    expect(useConstantStore.getState().connection).toBeNull();
    expect(screen.getByRole("button", { name: "Choose files…" })).toBeInTheDocument();
    expect(writeCodeFile).not.toHaveBeenCalled();
  });

  it("disables bindings when the active project differs", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    render(<RobotConstantBindings />);
    act(() => useSettingsStore.setState({ codebaseDir: "/other-robot" }));
    expect(screen.getByRole("button", { name: "Add binding" })).toBeDisabled();
  });

  it("shows for every language on the desktop and hides in browser sessions", () => {
    useSettingsStore.setState({ defaultLang: "python" });
    const result = render(<RobotConstantBindings />);
    expect(screen.getByRole("region", { name: "Robot constants" })).toBeInTheDocument();
    result.unmount();
    useSettingsStore.setState({ defaultLang: "java" });
    vi.mocked(isTauri).mockReturnValue(false);
    expect(render(<RobotConstantBindings />).container).toBeEmptyDOMElement();
  });
});

it.each(ALL_ROBOT_UNIT_CHOICES)("resolved MOI constants follow robot units under %j", async (robotUnits) => {
  vi.mocked(readCodeFile).mockResolvedValue(SOURCE.replace("public static final double pounds", "public static final MomentOfInertia inertia = KilogramSquareMeters.of(3.925);\n  public static final double pounds"));
  useSettingsStore.setState({ units: robotUnits.units === "m" ? "in" : "m", robotUnits });
  await connectRobotConstants({ root: ROOT, path: PATH });
  render(<MeasurementScope value="robot"><RobotConstantBindings /></MeasurementScope>);
  fireEvent.click(screen.getByRole("button", { name: "Add binding" }));
  choose("Robot property", "Robot MOI");
  choose("Source constant", /^Constants\.inertia/);
  expect(screen.getByLabelText("Resolved constant value")).toHaveTextContent(
    `${Number(Number((3.925 / INERTIA_FACTORS[robotUnits.inertiaUnit]).toFixed(3)).toPrecision(6))} ${robotUnits.inertiaUnit}`);
  expect(screen.queryByRole("radiogroup", { name: "Source unit" })).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "Use constant" }));
  await waitFor(() => expect(screen.queryByRole("dialog")).toBeNull());
  expect(useRobotStore.getState().config.momentOfInertiaKgM2).toBe(3.925);
  expect(useRobotStore.getState().config.constantBindings!.momentOfInertiaKgM2.expression)
    .toBe("frc.robot.Constants.inertia.in(edu.wpi.first.units.Units.KilogramSquareMeters)");
  expect(writeCodeFile).not.toHaveBeenCalled();
});

it("points to the Code screen while no robot code folder is chosen", () => {
  useSettingsStore.setState({ codebaseDir: "" });
  render(<RobotConstantBindings />);
  const choose = screen.getByRole("button", { name: "Choose files…" });
  expect(choose).toBeDisabled();
  expect(choose).toHaveAttribute("title", "Choose the robot project on the Code screen first");
});

describe("suggested constants", () => {
  const TUNER = `package frc.robot;
public class Constants {
  public static final double robotMassLbs = 119;
  public static final double wheelRadiusInches = 2;
  public static final LinearVelocity kSpeedAt12Volts = MetersPerSecond.of(4.73);
  private static final double kDriveGearRatio = 6.75;
  public static final double armLengthMeters = 0.5;
}`;

  it("suggests public constants by name and unit, lists private ones greyed, and binds on Use", async () => {
    vi.mocked(readCodeFile).mockResolvedValue(TUNER);
    await connectRobotConstants({ root: ROOT, path: PATH });
    render(<RobotConstantBindings />);
    const suggested = within(screen.getByRole("group", { name: "Suggested constants" }));
    expect(suggested.getByRole("group", { name: "Robot mass: Constants.robotMassLbs" })).toHaveTextContent("119 lb");
    expect(suggested.getByRole("group", { name: "Wheel radius (all modules): Constants.wheelRadiusInches" })).toHaveTextContent("wheel + radius, inches");
    expect(suggested.getByRole("group", { name: "Drive speed at 12 V: Constants.kSpeedAt12Volts" })).toBeInTheDocument();
    const gear = suggested.getByRole("group", { name: "Drive reduction (all modules): Constants.kDriveGearRatio" });
    expect(gear).toHaveTextContent("Private: can't be read from robot code");
    expect(within(gear).queryByRole("button", { name: /^Use/ })).toBeNull();
    // an arm length is not the frame's.
    expect(suggested.queryByRole("group", { name: /Frame length/ })).toBeNull();
    expect(screen.getByRole("button", { name: "Use all 3" })).toBeInTheDocument();
    fireEvent.click(suggested.getByRole("button", { name: "Use Constants.wheelRadiusInches for Wheel radius (all modules)" }));
    await waitFor(() => expect(useRobotStore.getState().config.constantBindings?.wheelRadius)
      .toEqual({ expression: "(frc.robot.Constants.wheelRadiusInches * 0.0254)", value: 0.0508 }));
    // the bound row shows the value in its source unit.
    expect(await screen.findByRole("button", { name: /Wheel radius \(all modules\).*Constants.wheelRadiusInches.*2 in/ })).toBeInTheDocument();
  });

  it("Use all binds every public suggestion, and a skipped one stays skipped for the project", async () => {
    vi.mocked(readCodeFile).mockResolvedValue(TUNER);
    await connectRobotConstants({ root: ROOT, path: PATH });
    const view = render(<RobotConstantBindings />);
    fireEvent.click(screen.getByRole("button", { name: "Skip Robot mass" }));
    expect(screen.queryByRole("group", { name: /^Robot mass:/ })).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "Use all 2" }));
    await waitFor(() => expect(Object.keys(useRobotStore.getState().config.constantBindings ?? {}).sort()).toEqual(["driveSpeedAt12V", "wheelRadius"]));
    expect(useRobotStore.getState().config.constantBindings?.mass).toBeUndefined();
    view.unmount();
    render(<RobotConstantBindings />);
    expect(screen.queryByRole("group", { name: /^Robot mass:/ })).toBeNull();
  });
});

it("binds a raw constant to a property with a single unit without asking for one", async () => {
  vi.mocked(readCodeFile).mockResolvedValue(SOURCE.replace("public static final double pounds = 120;", "public static final double friction = 1.2;\n  public static final double pounds = 120;"));
  await connectRobotConstants({ root: ROOT, path: PATH });
  render(<RobotConstantBindings />);
  fireEvent.click(screen.getByRole("button", { name: "Add binding" }));
  fireEvent.click(screen.getByRole("combobox", { name: "Robot property" }));
  fireEvent.click(screen.getByRole("option", { name: "Wheel COF" }));
  fireEvent.click(screen.getByRole("combobox", { name: "Source constant" }));
  fireEvent.click(screen.getByRole("option", { name: /^Constants\.friction/ }));
  expect(screen.queryByRole("radiogroup", { name: "Source unit" })).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "Use constant" }));
  await waitFor(() => expect(useRobotStore.getState().config.constantBindings?.cof).toEqual({ expression: "frc.robot.Constants.friction", value: 1.2 }));
});

it("does not bind a suggestion the file no longer makes the same way", async () => {
  vi.mocked(readCodeFile).mockResolvedValue(SOURCE.replace("public static final double pounds = 120;", "public static final double wheelRadiusInches = 2;"));
  await connectRobotConstants({ root: ROOT, path: PATH });
  render(<RobotConstantBindings />);
  // the constant turns private before Use is clicked.
  vi.mocked(readCodeFile).mockResolvedValue(SOURCE.replace("public static final double pounds = 120;", "private static final double wheelRadiusInches = 2;"));
  fireEvent.click(screen.getByRole("button", { name: "Use Constants.wheelRadiusInches for Wheel radius (all modules)" }));
  expect(await screen.findByRole("alert")).toHaveTextContent("constants file changed");
  expect(useRobotStore.getState().config.constantBindings).toBeUndefined();
});
