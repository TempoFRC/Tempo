import { selectOption } from "../../test/select";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { DEFAULT_ROBOT, useRobotStore } from "./robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useProjectStore } from "../../workspace/projectStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { configuredRobotLimits } from "../paths/pathLimits";
import { deriveConstraints } from "./deriveConstraints";
import { robotConfigCode } from "./code/robotCodegen";
import { RobotConfig } from "./RobotConfig";
import { RobotDiagram, type RobotDiagramProps } from "./RobotDiagram";
import { equationText } from "../../components/math/expression";
import { equationInUnits } from "../../units/calculationUnits";
import { lengthConversionStep, massConversionStep } from "../../units/conversionCalculation";

vi.mock("./RobotDiagram", () => ({ RobotDiagram: vi.fn(({ cfg, readOnly, onPick, onPickPart, onPickFrame }: RobotDiagramProps) => <div data-testid="robot-diagram">
  <button type="button" disabled={readOnly || cfg.drivetrainType === "differential"} onClick={() => onPick("BR")}>Pick BR on diagram</button>
  <button type="button" disabled={readOnly} onClick={() => onPickPart?.("corner:fl")}>Pick front-left corner on diagram</button>
  <button type="button" disabled={readOnly} onClick={() => onPickPart?.("side:right")}>Pick right side on diagram</button>
  <button type="button" disabled={readOnly} onClick={onPickFrame}>Pick frame on diagram</button>
</div>) }));

const commitInput = (input: HTMLElement, event: { target: { value: string } }) => {
  fireEvent.change(input, event);
  fireEvent.blur(input);
};

beforeEach(() => {
  localStorage.clear(); sessionStorage.clear();
  vi.clearAllMocks();
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), defaultLang: "java", units: "in", angularUnit: "deg", massUnit: "kg", maxV: 4, maxA: 3, maxC: 2, autoPathLimits: true });
});
afterEach(() => { vi.restoreAllMocks(); vi.unstubAllGlobals(); });

describe("Robot configuration workflow", () => {
  it("shows current bumper arithmetic and selected-side conversions without editing the robot", () => {
    const before = useRobotStore.getState().config;
    render(<RobotConfig />);
    fireEvent.mouseEnter(screen.getByRole("button", { name: "Bumper footprint calculation" }));
    const equations = () => [...screen.getByRole("tooltip").querySelectorAll("math")].map((math) => math.getAttribute("aria-label"));
    expect(equations()[0]).toContain("L = L_frame+b_front+b_back = 25.98\u00a0in+3.27\u00a0in+3.27\u00a0in = 32.52\u00a0in");
    expect(equations()[2]).toContain("32.52\u00a0in");
    expect(screen.getByRole("tooltip").querySelectorAll("mfrac").length).toBeGreaterThan(0);
    expect(useRobotStore.getState().config).toBe(before);
    act(() => useRobotStore.getState().setRobot({ bumper: { ...before.bumper, front: "4 in" } }));
    expect(equations()[0]).toContain("25.98\u00a0in+4.02\u00a0in+3.27\u00a0in = 33.27\u00a0in");
    fireEvent.keyDown(document.body, { key: "Escape" });
    fireEvent.click(screen.getByRole("button", { name: "Pick right side on diagram" }));
    const configured = useRobotStore.getState().config;
    fireEvent.mouseEnter(screen.getByRole("button", { name: "Thickness conversion calculation" }));
    expect(equations()).toEqual([equationText(equationInUnits(lengthConversionStep("0.083 m")!, useSettingsStore.getState()))]);
    expect(useRobotStore.getState().config).toBe(configured);
  });

  it("edits measured 12 V speed independently of the velocity override", () => {
    useSettingsStore.setState({ units: "m" });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "100 kg", slip: "120", cof: "1.2",
      modules: DEFAULT_ROBOT.modules.map((m) => ({ ...m, motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m" })) } });
    render(<RobotConfig />);
    const measured = screen.getByLabelText("Measured speed at 12 V");
    expect(measured).toHaveValue("");
    commitInput(measured, { target: { value: "5.45" } });
    const readout = screen.getByRole("region", { name: "Calculated performance" });
    expect(readout).toHaveTextContent("9.62 m/s²motor-limited");
    expect(readout).toHaveTextContent("12 V speed (measured)");
    commitInput(screen.getByLabelText("default max velocity"), { target: { value: "3" } });
    fireEvent.blur(screen.getByLabelText("default max velocity"));
    expect(screen.getByRole("region", { name: "Calculated performance" })).toHaveTextContent("9.62 m/s²motor-limited");
    expect(useRobotStore.getState().config.driveSpeedAt12V).toBe("5.45 m/s");
    commitInput(screen.getByLabelText("Measured speed at 12 V"), { target: { value: "0.1" } });
    expect(screen.getByRole("alert")).toHaveTextContent("Drive current cannot overcome");
    expect(screen.getByRole("region", { name: "Calculated performance" })).toHaveTextContent("Unavailable");
  });

  it("warns when mixed module settings cannot be represented by the shared module model", () => {
    const cfg = structuredClone(DEFAULT_ROBOT);
    cfg.modules[0].motor = "Kraken X60";
    useRobotStore.setState({ config: cfg });
    render(<RobotConfig />);
    expect(screen.getByRole("alert")).toHaveTextContent("Module hardware differs");
    expect(screen.getByRole("region", { name: "Calculated performance" })).toHaveTextContent("Unavailable");
    fireEvent.click(screen.getByRole("button", { name: "Review Modules" }));
    expect(screen.getByRole("region", { name: "Calculated performance" })).toHaveTextContent("Unavailable");
    expect(screen.queryByText("Theoretical free speed")).toBeNull();
    expect(screen.getByRole("table", { name: "Stored module hardware" })).toHaveTextContent("Kraken X60 (FOC)");
    expect(screen.queryByLabelText("Drive motor")).toBeNull();
    const positions = cfg.modules.map(({ id, x, y }) => ({ id, x, y }));
    expect(useRobotStore.getState().config).toEqual(cfg);
    fireEvent.click(screen.getByRole("button", { name: "Use FL hardware for all" }));
    expect(useRobotStore.getState().config.modules.every((module) => module.motor === "Kraken X60")).toBe(true);
    expect(useRobotStore.getState().config.modules.map(({ id, x, y }) => ({ id, x, y }))).toEqual(positions);
    expect(screen.queryByRole("alert")).toBeNull();
    expect(screen.getByLabelText("Drive motor")).toBeVisible();
  });

  it("converts a pound input to the selected mass unit and exports kilograms", () => {
    useSettingsStore.setState({ units: "m" });
    useSettingsStore.setState({ autoPathLimits: true });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), cof: "1.2", slip: "120",
      modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, gearing: "5.27" })) } });
    render(<RobotConfig />);
    const mass = screen.getByLabelText("Mass");
    commitInput(mass, { target: { value: "135 lbs" } });
    fireEvent.blur(mass);
    expect(mass).toHaveValue("61.24");
    expect(screen.getByRole("combobox", { name: "Mass unit" })).toHaveValue("kg");
    expect(useRobotStore.getState().config.mass).toBe("61.235 kg");
    expect(screen.queryByText("= 61.235 kg")).toBeNull();
    const massHint = screen.getByRole("button", { name: "Robot mass units" });
    act(() => massHint.focus());
    const conversion = screen.getByRole("tooltip");
    expect(conversion).toBeVisible();
    expect(conversion.querySelector("math")?.getAttribute("aria-label")).toBe(equationText(massConversionStep("61.235 kg")!));
    expect(conversion).toHaveTextContent("Total robot mass including battery and bumpers.");
    expect(massHint).toHaveAttribute("aria-describedby", conversion.id);
    fireEvent.keyDown(massHint, { key: "Escape" });
    expect(screen.queryByRole("tooltip")).toBeNull();
    expect(useRobotStore.getState().config.mass).toBe("61.235 kg");
    const acceleration = screen.getByLabelText("default max acceleration") as HTMLInputElement;
    expect(Number(acceleration.value)).toBeCloseTo(11.772, 2);
    expect(screen.getByRole("region", { name: "Calculated performance" })).toHaveTextContent("11.8 m/s²");
    expect(robotConfigCode(useRobotStore.getState().config, "java")).toContain(".withMass(61.235)");
  });

  it("converts the mass display between pounds and kilograms without changing physical limits or generated code", () => {
    const initial = { ...structuredClone(DEFAULT_ROBOT), mass: "61.235 kg" };
    useRobotStore.setState({ config: initial });
    useSettingsStore.setState({ massUnit: "lb" });
    const limits = deriveConstraints(initial);
    const languages = ["java", "python", "cpp"] as const;
    const code = languages.map((language) => robotConfigCode(initial, language));
    render(<RobotConfig />);
    const mass = screen.getByLabelText("Mass");
    const unit = screen.getByRole("combobox", { name: "Mass unit" });
    expect(mass).toHaveValue("135");
    expect(unit).toHaveValue("lb");
    for (const [nextUnit, magnitude] of [["kg", "61.24"], ["lb", "135"]]) {
      selectOption(unit, nextUnit);
      expect(mass).toHaveValue(magnitude);
      const config = useRobotStore.getState().config;
      expect(config.mass).toBe(initial.mass);
      expect(deriveConstraints(config)).toEqual(limits);
      languages.forEach((language, index) => expect(robotConfigCode(config, language)).toBe(code[index]));
    }
    commitInput(mass, { target: { value: "140" } });
    expect(mass).toHaveValue("140");
    expect(useRobotStore.getState().config.mass).toBe("63.503 kg");
  });
  it("identifies grip and motor limits without reducing the independent lateral limit", () => {
    useSettingsStore.setState({ units: "m" });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "135 lbs", cof: "1.2", slip: "120",
      modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, gearing: "5.27" })) } });
    render(<RobotConfig />);
    const readout = screen.getByRole("region", { name: "Calculated performance" });
    expect(readout).toHaveTextContent("11.77 m/s²grip-limited");
    expect(readout).toHaveTextContent("Centripetal acceleration");
    expect(screen.getByText("A per motor")).toBeInTheDocument();
    commitInput(screen.getByLabelText("Stator limit"), { target: { value: "20" } });
    expect(readout).toHaveTextContent("2.59 m/s²motor-limited");
    expect(readout).toHaveTextContent("11.8 m/s²");
  });
  it("displays the same defaults a path uses and switches between hardware and custom defaults", () => {
    useSettingsStore.setState({ units: "m" });
    useSettingsStore.setState({ autoPathLimits: true });
    useEditorStore.getState().loadProject(useProjectStore.getState().newPath("Defaults"));
    render(<RobotConfig />);
    const acceleration = screen.getByLabelText("default max acceleration") as HTMLInputElement;
    expect(Number(acceleration.value)).toBeCloseTo(configuredRobotLimits().maxA, 2);
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Custom" }));
    commitInput(acceleration, { target: { value: "6" } }); fireEvent.blur(acceleration);
    expect(useEditorStore.getState().maxA).toBe(6);
    expect(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Calculated" })).not.toBeChecked();
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Calculated" }));
    expect(useEditorStore.getState().maxA).toBeCloseTo(configuredRobotLimits().maxA);
    expect(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Calculated" })).toBeChecked();
  });
  it("opens an initial Path limits target and consumes its session request", () => {
    const before = useRobotStore.getState().config;
    sessionStorage.setItem("tempo-robot-section", "limits");
    render(<RobotConfig />);
    expect(screen.getByRole("heading", { name: "Path limits", level: 2 })).toHaveFocus();
    expect(screen.getByLabelText("Mass")).toBeVisible();
    expect(screen.getByLabelText("default max acceleration")).toBeVisible();
    expect(sessionStorage.getItem("tempo-robot-section")).toBeNull();
    expect(useRobotStore.getState().config).toBe(before);
  });

  it("changes preview dimensions explicitly and retains them while scrolling", () => {
    render(<RobotConfig />);
    const properties = screen.getByRole("region", { name: "Robot properties" });
    const scroll = properties.querySelector<HTMLElement>(".robot-config__controls-scroll")!;
    let position = 0;
    Object.defineProperties(scroll, {
      clientHeight: { configurable: true, value: 600 },
      scrollHeight: { configurable: true, value: 2000 },
      scrollTop: { configurable: true, get: () => position, set: (value: number) => { position = Math.max(0, Math.min(1400, value)); } },
    });
    vi.spyOn(scroll, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 80, 400, 600));
    const offsets = [0, 400, 850, 1200, 1650];
    [...properties.querySelectorAll<HTMLElement>("[data-robot-section]")].forEach((section, index) => {
      vi.spyOn(section, "getBoundingClientRect").mockImplementation(() => new DOMRect(0, 80 + offsets[index] - position, 400, 350));
    });

    fireEvent.scroll(scroll, { target: { scrollTop: 1400 } });
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].dimensionMode).toBe("footprint");
    fireEvent.scroll(scroll, { target: { scrollTop: 0 } });
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].dimensionMode).toBe("footprint");
    const dimensions = within(screen.getByRole("radiogroup", { name: "Preview dimensions" }));
    fireEvent.click(dimensions.getByRole("radio", { name: "Frame" }));
    fireEvent.scroll(scroll, { target: { scrollTop: 1400 } });
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].dimensionMode).toBe("frame");
    fireEvent.click(dimensions.getByRole("radio", { name: "Bumpers" }));
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].dimensionMode).toBe("footprint");
  });

  it.each([true, false])("keeps module selection while scrolling after a diagram pick (queued event: %s)", async (emitQueuedEvent) => {
    const before = useRobotStore.getState().config;
    render(<RobotConfig />);
    const properties = screen.getByRole("region", { name: "Robot properties" });
    const scroll = properties.querySelector<HTMLElement>(".robot-config__controls-scroll")!;
    let position = 0;
    Object.defineProperties(scroll, {
      clientHeight: { configurable: true, value: 1200 },
      scrollHeight: { configurable: true, value: 3000 },
      scrollTop: { configurable: true, get: () => position, set: (value: number) => { position = Math.max(0, Math.min(1800, value)); } },
    });
    vi.spyOn(scroll, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 80, 400, 1200));
    const offsets = [0, 500, 1100, 2100, 2550];
    [...properties.querySelectorAll<HTMLElement>("[data-robot-section]")].forEach((section, index) => {
      vi.spyOn(section, "getBoundingClientRect").mockImplementation(() => new DOMRect(0, 80 + offsets[index] - position, 400, 450));
    });
    const x = screen.getByLabelText("Back right X");
    vi.spyOn(x, "getBoundingClientRect").mockImplementation(() => new DOMRect(0, 1980 - position, 200, 32));

    fireEvent.click(screen.getByRole("button", { name: "Pick BR on diagram" }));
    await waitFor(() => expect(x).toHaveFocus());
    expect(position).toBe(756);
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].sel).toBe("BR");
    if (emitQueuedEvent) {
      fireEvent.scroll(scroll);
      expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0]).toMatchObject({ sel: "BR", bumperMode: false });
      expect(x).toHaveFocus();
    }
    fireEvent.scroll(scroll, { target: { scrollTop: 776 } });
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0]).toMatchObject({ sel: "BR", bumperMode: false });
    expect(x).toHaveFocus();
    expect(useRobotStore.getState().config).toBe(before);
  });

  it.each([
    { clientHeight: 600, scrollHeight: 600 },
    { clientHeight: 0, scrollHeight: 0 },
  ])("keeps preview dimensions with non-overflow geometry $clientHeight/$scrollHeight", (geometry) => {
    render(<RobotConfig />);
    const properties = screen.getByRole("region", { name: "Robot properties" });
    const scroll = properties.querySelector<HTMLElement>(".robot-config__controls-scroll")!;
    fireEvent.scroll(scroll);
    Object.defineProperties(scroll, {
      clientHeight: { configurable: true, value: geometry.clientHeight },
      scrollHeight: { configurable: true, value: geometry.scrollHeight },
    });
    vi.spyOn(scroll, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 80, 400, geometry.clientHeight));
    [...properties.querySelectorAll<HTMLElement>("[data-robot-section]")].forEach((section, index) => {
      vi.spyOn(section, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 80 + index * 100, 400, 100));
    });
    fireEvent.scroll(scroll, { target: { scrollTop: 0 } });
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].dimensionMode).toBe("footprint");
  });

  it("retains edited settings and the properties scroll position", () => {
    render(<RobotConfig />);
    commitInput(screen.getByLabelText("Mass"), { target: { value: "64" } });
    commitInput(screen.getByLabelText("Front"), { target: { value: "4" } });
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Wheel COF source" })).getByRole("radio", { name: "Custom" }));
    commitInput(screen.getByLabelText("Wheel COF"), { target: { value: "1.6" } });
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Custom" }));
    const acceleration = screen.getByLabelText("default max acceleration");
    commitInput(acceleration, { target: { value: "6.25" } });
    fireEvent.blur(acceleration);
    act(() => screen.getByLabelText("Front left X").focus());
    const properties = screen.getByRole("region", { name: "Robot properties" });
    const scroll = properties.querySelector<HTMLElement>(".robot-config__controls-scroll")!;
    const sections = [...properties.querySelectorAll<HTMLElement>("[data-robot-section]")];
    sections.forEach((section, index) => {
      vi.spyOn(section, "getBoundingClientRect").mockReturnValue(new DOMRect(0, (index - 2) * 200, 400, 200));
    });
    fireEvent.scroll(scroll, { target: { scrollTop: 640 } });
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].sel).toBe("FL");
    const configured = useRobotStore.getState().config;
    expect(configured).toMatchObject({ mass: "64 kg", cof: "1.6", bumper: { front: "0.102 m" } });
    // the Setup code link leaves for the Code screen; the robot keeps every edit.
    fireEvent.click(screen.getByRole("button", { name: "Setup code" }));
    expect(screen.getByLabelText("Mass")).toHaveValue("64");
    expect(screen.getByLabelText("Front")).toHaveValue("4.02");
    expect(screen.getByLabelText("Wheel COF")).toHaveValue("1.6");
    expect(screen.getByLabelText("default max acceleration")).toHaveValue("6.25");
    expect(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Calculated" })).not.toBeChecked();
    expect(screen.getByRole("region", { name: "Robot properties" })
      .querySelector<HTMLElement>(".robot-config__controls-scroll")!.scrollTop).toBe(640);
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].sel).toBe("FL");
    expect(useRobotStore.getState().config).toBe(configured);
    expect(useSettingsStore.getState()).toMatchObject({ autoPathLimits: { maxV: true, maxA: false, maxC: true } });
    expect(useSettingsStore.getState().maxA).toBeCloseTo(6.25 * 0.3048, 12);
  });

  it("shares module hover between the preview and position rows without selecting or scrolling", () => {
    const config = useRobotStore.getState().config;
    render(<RobotConfig />);
    const properties = screen.getByRole("region", { name: "Robot properties" });
    const scroll = properties.querySelector<HTMLElement>(".robot-config__controls-scroll")!;
    fireEvent.scroll(scroll, { target: { scrollTop: 200 } });
    const front = screen.getByRole("group", { name: "Front right module position" });
    const back = screen.getByRole("group", { name: "Back right module position" });
    const diagram = () => vi.mocked(RobotDiagram).mock.calls.at(-1)![0];
    const selected = diagram().sel;
    const focus = document.activeElement;

    fireEvent.pointerEnter(front);
    expect(front).toHaveAttribute("data-highlighted", "true");
    expect(diagram().hoveredModule).toBe("FR");
    expect(diagram().sel).toBe(selected);
    fireEvent.pointerLeave(front);
    expect(front).not.toHaveAttribute("data-highlighted");
    expect(diagram().hoveredModule).toBeNull();

    act(() => diagram().onModuleHover?.("BR"));
    expect(back).toHaveAttribute("data-highlighted", "true");
    expect(back).not.toHaveAttribute("data-selected");
    act(() => diagram().onModuleHover?.(null));
    expect(back).not.toHaveAttribute("data-highlighted");
    expect(document.activeElement).toBe(focus);
    expect(scroll.scrollTop).toBe(200);
    expect(useRobotStore.getState().config).toBe(config);
  });

  it("clears temporary module hover across drivetrain changes", () => {
    render(<RobotConfig />);
    const diagram = () => vi.mocked(RobotDiagram).mock.calls.at(-1)![0];
    act(() => diagram().onModuleHover?.("BR"));
    act(() => useRobotStore.getState().setRobot({ drivetrainType: "differential" }));
    expect(diagram().hoveredModule).toBeNull();
  });

  it("updates the single hardware readout from visible chassis and wheel fields without opening another view", () => {
    useSettingsStore.setState({ massUnit: "lb" });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "135 lbs", cof: "1.2", slip: "20",
      modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, gearing: "5.27" })) } });
    render(<RobotConfig />);
    const readout = screen.getByRole("region", { name: "Calculated performance" });
    expect(readout).toHaveTextContent(`${Number((deriveConstraints(useRobotStore.getState().config)!.maxAccelerationMps2 / 0.3048).toFixed(2))} ft/s²motor-limited`);
    commitInput(screen.getByLabelText("Mass"), { target: { value: "270" } });
    expect(readout).toHaveTextContent(`${Number((deriveConstraints(useRobotStore.getState().config)!.maxAccelerationMps2 / 0.3048).toFixed(2))} ft/s²motor-limited`);
    commitInput(screen.getByLabelText("Wheel COF"), { target: { value: "1.8" } });
    expect(readout).toHaveTextContent(`${(1.8 * 9.81 / 0.3048).toFixed(1)} ft/s²`);
    expect(readout).toHaveTextContent(`${Number((deriveConstraints(useRobotStore.getState().config)!.maxAccelerationMps2 / 0.3048).toFixed(2))} ft/s²motor-limited`);
    const hardwareLimits = readout.textContent;
    // a bumper grows the outline the estimated inertia covers
    commitInput(screen.getByLabelText("Front"), { target: { value: "4" } });
    expect(readout.textContent).not.toBe(hardwareLimits);
    const bumperedLimits = readout.textContent;
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Velocity source" })).getByRole("radio", { name: "Custom" }));
    commitInput(screen.getByLabelText("default max velocity"), { target: { value: "3" } });
    fireEvent.blur(screen.getByLabelText("default max velocity"));
    expect(readout.textContent).toBe(bumperedLimits);
    expect(screen.getAllByRole("region", { name: "Calculated performance" })).toEqual([readout]);
    expect(screen.getByTestId("robot-diagram")).toBeVisible();
  });

  it("keeps frame, grip and default path limit changes bound to the original stores", () => {
    render(<RobotConfig />);
    for (const [label, value] of [["Length", "30"], ["Mass", "58"]]) {
      commitInput(screen.getByLabelText(label), { target: { value } });
    }
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Wheel COF source" })).getByRole("radio", { name: "Custom" }));
    for (const [label, value] of [["Wheel COF", "1.2"], ["Stator limit", "85"]]) {
      commitInput(screen.getByLabelText(label), { target: { value } });
    }
    expect(useRobotStore.getState().config).toMatchObject({ drivetrain: { length: "0.762 m" }, mass: "58 kg", cof: "1.2", slip: "85" });
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Custom" }));
    const maxA = screen.getByLabelText("default max acceleration");
    commitInput(maxA, { target: { value: "2.5" } }); fireEvent.blur(maxA);
    expect(useSettingsStore.getState().maxA).toBeCloseTo(2.5 * 0.3048, 12);
    expect(screen.getByRole("region", { name: "Calculated performance" })).toHaveTextContent("Starting acceleration");
  });

  it("edits the swerve drive supply limit without moving the calculated limits", () => {
    render(<RobotConfig />);
    const readout = screen.getByRole("region", { name: "Calculated performance" });
    const before = readout.textContent;
    commitInput(screen.getByLabelText("Supply limit"), { target: { value: "50" } });
    expect(useRobotStore.getState().config.supplyCurrentLimit).toBe("50");
    expect(readout.textContent).toBe(before);
    commitInput(screen.getByLabelText("Supply limit"), { target: { value: "" } });
    expect(useRobotStore.getState().config.supplyCurrentLimit).toBe("");
    act(() => useRobotStore.getState().setRobot({ drivetrainType: "differential" }));
    expect(screen.queryByLabelText("Supply limit")).toBeNull();
  });

  it("opens and edits the selected module from the robot diagram", async () => {
    render(<RobotConfig />);
    const before = useRobotStore.getState().config.modules;
    fireEvent.click(screen.getByRole("button", { name: "Pick BR on diagram" }));
    expect(screen.getByRole("heading", { name: "Modules" })).toBeInTheDocument();
    await waitFor(() => expect(screen.getByLabelText("Back right X")).toHaveFocus());
    expect(screen.getByRole("group", { name: "Back right module position" })).toHaveAttribute("data-selected", "true");
    commitInput(screen.getByLabelText("Back right X"), { target: { value: "-12" } });
    expect(useRobotStore.getState().config.modules.find((module) => module.id === "BR")?.x).toBe("-0.305 m");
    expect(useRobotStore.getState().config.modules.filter((module) => module.id !== "BR"))
      .toEqual(before.filter((module) => module.id !== "BR"));
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].sel).toBe("BR");
  });

  it("focuses the existing X field again when the selected module is picked repeatedly", async () => {
    const before = useRobotStore.getState().config;
    render(<RobotConfig />);
    fireEvent.click(screen.getByRole("button", { name: "Pick BR on diagram" }));
    await waitFor(() => expect(screen.getByLabelText("Back right X")).toHaveFocus());
    const x = screen.getByLabelText("Back right X");
    act(() => screen.getByLabelText("Mass").focus());
    expect(x).not.toHaveFocus();
    fireEvent.click(screen.getByRole("button", { name: "Pick BR on diagram" }));
    await waitFor(() => expect(screen.getByLabelText("Back right X")).toHaveFocus());
    expect(screen.getByLabelText("Back right X")).toBe(x);
    expect(screen.getByLabelText("Length")).toBeVisible();
    expect(screen.getByLabelText("Wheel COF")).toBeVisible();
    expect(screen.getByRole("group", { name: "Back right module position" })).toHaveAttribute("data-selected", "true");
    expect(useRobotStore.getState().config).toBe(before);
  });

  it("focuses the mounted chassis length from the diagram without hiding other fields", async () => {
    const before = useRobotStore.getState().config;
    render(<RobotConfig />);
    const length = screen.getByLabelText("Length");
    act(() => screen.getByLabelText("Wheel COF").focus());
    fireEvent.click(screen.getByRole("button", { name: "Pick frame on diagram" }));
    await waitFor(() => expect(screen.getByLabelText("Length")).toHaveFocus());
    expect(screen.getByLabelText("Length")).toBe(length);
    expect(screen.getByLabelText("Wheel COF")).toBeVisible();
    expect(screen.queryByRole("button", { name: /^Collapse / })).toBeNull();
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].dimensionMode).toBe("frame");
    expect(useRobotStore.getState().config).toBe(before);
  });

  it("edits shared hardware across all modules while retaining independent positions", () => {
    render(<RobotConfig />);
    const positions = useRobotStore.getState().config.modules.map(({ id, x, y }) => ({ id, x, y }));
    act(() => screen.getByLabelText("Back right X").focus());
    commitInput(screen.getByLabelText("Drive reduction"), { target: { value: "7.5" } });
    expect(useRobotStore.getState().config.modules.every((module) => module.gearing === "7.5")).toBe(true);
    expect(useRobotStore.getState().config.modules.map(({ id, x, y }) => ({ id, x, y }))).toEqual(positions);
    selectOption(screen.getByLabelText("Drive motor"), "NEO");
    commitInput(screen.getByLabelText("Wheel radius"), { target: { value: "1.9" } });
    expect(useRobotStore.getState().config.modules.every((module) => module.motor === "NEO" && module.wheel === "0.0483 m")).toBe(true);
    expect(useRobotStore.getState().config.modules.map(({ id, x, y }) => ({ id, x, y }))).toEqual(positions);
  });

  it("retains the shared hardware editor while a value is incomplete", () => {
    render(<RobotConfig />);
    const gearing = screen.getByLabelText("Drive reduction");
    fireEvent.change(gearing, { target: { value: "" } });
    expect(useRobotStore.getState().config.modules.every((module) => module.gearing === "6.12")).toBe(true);
    fireEvent.blur(gearing);
    expect(gearing).toBeVisible();
    expect(screen.queryByRole("table", { name: "Stored module hardware" })).toBeNull();
    expect(useRobotStore.getState().config.modules.every((module) => module.gearing === "")).toBe(true);
    expect(screen.getByRole("alert")).toHaveTextContent("gearing");
    for (const label of ["Mass", "Front", "Wheel COF"]) {
      act(() => screen.getByLabelText(label).focus());
      expect(screen.getByLabelText("Drive reduction")).toBe(gearing);
      expect(gearing).toHaveValue("");
      expect(screen.getByRole("alert")).toHaveTextContent("gearing");
    }
    commitInput(gearing, { target: { value: "7.5" } });
    expect(screen.queryByRole("alert")).toBeNull();
    expect(useRobotStore.getState().config.modules.every((module) => module.gearing === "7.5")).toBe(true);
  });

  it("hides invalid robot-derived defaults without replacing stored custom values", () => {
    const cfg = structuredClone(DEFAULT_ROBOT);
    cfg.modules[0].motor = "Kraken X60";
    useRobotStore.setState({ config: cfg });
    render(<RobotConfig />);
    expect(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Calculated" })).toBeDisabled();
    expect(screen.queryByLabelText("default max acceleration")).toBeNull();
    expect(screen.getByRole("region", { name: "Default path limits" })).toHaveTextContent("Unavailable");
    expect(useSettingsStore.getState()).toMatchObject({ autoPathLimits: true, maxV: 4, maxA: 3, maxC: 2 });
    fireEvent.click(screen.getByRole("button", { name: "Review Modules" }));
    fireEvent.click(screen.getByRole("button", { name: "Use FL hardware for all" }));
    expect(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Calculated" })).toBeEnabled();
    expect(screen.getByLabelText("default max acceleration")).toBeVisible();
  });

  it("keeps existing custom defaults editable while the hardware is invalid", () => {
    useSettingsStore.setState({ units: "m" });
    useSettingsStore.setState({ autoPathLimits: false });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "" } });
    render(<RobotConfig />);
    expect(within(screen.getByRole("radiogroup", { name: "Acceleration source" })).getByRole("radio", { name: "Calculated" })).toBeDisabled();
    const acceleration = screen.getByLabelText("default max acceleration");
    expect(acceleration).toHaveValue("3");
    commitInput(acceleration, { target: { value: "6" } }); fireEvent.blur(acceleration);
    expect(useSettingsStore.getState()).toMatchObject({ autoPathLimits: { maxV: false, maxA: false, maxC: false }, maxA: 6 });
    expect(screen.getByRole("region", { name: "Calculated performance" })).toHaveTextContent("Unavailable");
  });

  it.each([
    { field: "cof", label: "Wheel COF", value: "0", repaired: "1.2" },
    { field: "slip", label: "Stator limit", value: "0", repaired: "60" },
    { field: "driveSpeedAt12V", label: "Measured speed at 12 V", value: "0", repaired: "" },
    { field: "driveSpeedAt12V", label: "Measured speed at 12 V", value: "0.1", repaired: "" },
  ] as const)("routes Review Wheels to invalid $field=$value without changing the draft", ({ field, label, value, repaired }) => {
    useSettingsStore.setState({ units: "m" });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), [field]: value } });
    render(<RobotConfig />);
    const configured = useRobotStore.getState().config;
    fireEvent.click(screen.getByRole("button", { name: "Review Wheels" }));
    expect(screen.getByRole("heading", { name: "Wheels", level: 2 })).toHaveFocus();
    expect(screen.getByLabelText(label)).toHaveValue(value);
    expect(useRobotStore.getState().config).toBe(configured);
    expect(screen.getByRole("region", { name: "Calculated performance" })).toHaveTextContent("Unavailable");
    if (field === "driveSpeedAt12V") fireEvent.click(screen.getByRole("button", { name: "Use motor estimate" }));
    else commitInput(screen.getByLabelText(label), { target: { value: repaired } });
    expect(screen.queryByRole("button", { name: "Review Wheels" })).toBeNull();
    expect(screen.queryByRole("alert")).toBeNull();
    expect(screen.getByRole("region", { name: "Calculated performance" })).not.toHaveTextContent("Unavailable");
  });

  it("preserves independent tank gearbox controls and disables module picking for a tank", () => {
    render(<RobotConfig />);
    fireEvent.click(screen.getByRole("radio", { name: "Differential" }));
    commitInput(screen.getByLabelText("Track width"), { target: { value: "25" } });
    expect(screen.getByRole("heading", { name: "Left gearbox" })).toBeInTheDocument();
    expect(screen.getByRole("heading", { name: "Right gearbox" })).toBeInTheDocument();
    commitInput(screen.getByLabelText("left drive reduction"), { target: { value: "8.5" } });
    commitInput(screen.getByLabelText("right drive reduction"), { target: { value: "9.5" } });
    expect(useRobotStore.getState().config).toMatchObject({ trackWidth: "0.635 m", differential: { left: { gearing: "8.5" }, right: { gearing: "9.5" } } });
    expect(screen.getByRole("button", { name: "Pick BR on diagram" })).toBeDisabled();
    expect(screen.getByRole("button", { name: "Pick front-left corner on diagram" })).not.toBeDisabled();
  });

  it("keeps bumper corner and side selection connected to the quick editor and focuses its controls", async () => {
    const before = useRobotStore.getState().config;
    render(<RobotConfig />);
    fireEvent.click(screen.getByRole("button", { name: "Pick front-left corner on diagram" }));
    expect(useRobotStore.getState().config).toBe(before);
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].bumperMode).toBe(true);
    expect(screen.queryByLabelText("Front")).toBeNull();
    expect(screen.queryByLabelText("Corner shape")).toBeNull();
    expect(screen.getAllByRole("radio", { name: "Round" })).toHaveLength(1);
    await waitFor(() => expect(within(screen.getByRole("group", { name: "Selected bumper corner" }))
      .getByRole("radio", { name: "Square" })).toHaveFocus());
    expect(screen.getByLabelText("Mass")).toBeVisible();
    expect(screen.getByLabelText("Drive reduction")).toBeVisible();
    expect(screen.getByLabelText("Wheel COF")).toBeVisible();
    fireEvent.click(within(screen.getByRole("group", { name: "Selected bumper corner" })).getByRole("radio", { name: "Round" }));
    expect(useRobotStore.getState().config.bumper).toMatchObject({ perCorner: true, corners: { fl: "round" } });
    const radius = within(screen.getByRole("group", { name: "Selected bumper corner" })).getByLabelText("Shared radius");
    commitInput(radius, { target: { value: "2" } });
    expect(useRobotStore.getState().config.bumper.radius).toBe("0.051 m");
    const cornerConfig = useRobotStore.getState().config;
    fireEvent.click(screen.getByRole("button", { name: "Pick right side on diagram" }));
    expect(useRobotStore.getState().config).toBe(cornerConfig);
    expect(screen.queryByRole("group", { name: "Selected bumper corner" })).toBeNull();
    expect(screen.queryByLabelText("Right")).toBeNull();
    expect(screen.getAllByLabelText("Thickness")).toHaveLength(1);
    await waitFor(() => expect(within(screen.getByRole("group", { name: "Selected bumper side" }))
      .getByLabelText("Thickness")).toHaveFocus());
    commitInput(within(screen.getByRole("group", { name: "Selected bumper side" })).getByLabelText("Thickness"), { target: { value: "4" } });
    expect(useRobotStore.getState().config.bumper.right).toBe("0.102 m");
    fireEvent.click(screen.getByRole("button", { name: "All bumpers" }));
    expect(screen.queryByRole("group", { name: "Selected bumper side" })).not.toBeInTheDocument();
    expect(screen.getByLabelText("Right")).toHaveValue("4.02");
    expect(screen.getByLabelText("Corner radius")).toHaveValue("2.01");
  });

  it("initializes per-corner shapes from the current shared shape", () => {
    render(<RobotConfig />);
    fireEvent.click(screen.getByRole("radio", { name: "Round" }));
    fireEvent.click(screen.getByRole("radio", { name: "Per corner" }));
    expect(useRobotStore.getState().config.bumper.corners).toEqual({ fl: "round", fr: "round", bl: "round", br: "round" });
    selectOption(screen.getByLabelText("Back-right corner shape"), "chamfer");
    expect(useRobotStore.getState().config.bumper.corners).toEqual({ fl: "round", fr: "round", bl: "round", br: "chamfer" });
    expect(screen.getByLabelText("Corner radius")).toBeVisible();
    expect(screen.getByLabelText("Chamfer")).toBeVisible();
  });

});
