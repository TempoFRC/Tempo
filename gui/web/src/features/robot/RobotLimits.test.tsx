import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { beforeEach, describe, expect, it } from "vitest";
import { resolvedPathLimits } from "../paths/pathLimits";
import { useSettingsStore } from "../settings/settingsStore";
import { RobotLimits, RobotMetrics } from "./RobotLimits";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig } from "./robotStore";
import { robotCalculations } from "./robotCalculations";
import { equationText, type EquationStep } from "../../components/math/expression";
import { calculatedPathLimits } from "./defaultLimits";
import { configuredAngularLimits } from "./angularLimits";
import { plannedAngularLimits } from "./runtimeLimits";
import { equationInUnits } from "../../units/calculationUnits";
import { deriveConstraints } from "./deriveConstraints";
import { useProjectFactsStore, type ProjectFacts } from "../robotCode/projectFacts";

const LINEAR_FIELDS = [
  { key: "maxV", label: "Velocity", input: "default max velocity", suffix: "/s" },
  { key: "maxA", label: "Acceleration", input: "default max acceleration", suffix: "/s²" },
  { key: "maxC", label: "Centripetal acceleration", input: "default max centripetal", suffix: "/s²" },
] as const;

function expectEquations(popup: HTMLElement, steps: EquationStep[]) {
  expect([...popup.querySelectorAll("math")].map((math) => math.getAttribute("aria-label"))).toEqual(steps.map((step) => equationText(equationInUnits(step, useSettingsStore.getState()))));
}

function LimitsWorkspace({ showMetrics = true }: { showMetrics?: boolean }) {
  const cfg = useRobotStore((state) => state.config);
  return <RobotLimits cfg={cfg} showMetrics={showMetrics} />;
}

function editDefault(name: string, value: string) {
  const label = ({ "default max velocity": "Velocity", "default max acceleration": "Acceleration", "default max centripetal": "Centripetal acceleration" } as Record<string, string>)[name] ?? name;
  fireEvent.click(sourceControl(label, "Custom"));
  const input = screen.getByLabelText(name);
  fireEvent.change(input, { target: { value } });
  fireEvent.blur(input);
}

function sourceControl(label: string, source: "Calculated" | "Custom") {
  return within(screen.getByRole("radiogroup", { name: `${label} source` })).getByRole("radio", { name: source });
}

beforeEach(() => {
  localStorage.clear();
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ maxV: 2, maxA: 3, maxC: 4, autoPathLimits: true, angularUnit: "deg" });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});

describe("Robot limits workspace", () => {
  it("updates both angular limits from the app preference without changing the robot", () => {
    const cfg = useRobotStore.getState().config;
    const limits = configuredAngularLimits(cfg);
    render(<LimitsWorkspace showMetrics={false} />);
    for (const angularUnit of ["rad", "deg", "rad"] as const) {
      act(() => useSettingsStore.setState({ angularUnit }));
      for (const [label, key, suffix] of [
        ["Angular velocity", "maxAngularVelocityRadS", "/s"],
        ["Angular acceleration", "maxAngularAccelerationRadS2", "/s²"],
      ] as const) {
        const value = screen.getByLabelText(label);
        expect(value.parentElement).toHaveTextContent(`${angularUnit === "rad" ? "rad" : "°"}${suffix}`);
        expect(value).toHaveValue(String(Number((limits[key] * (angularUnit === "rad" ? 1 : 180 / Math.PI)).toFixed(angularUnit === "rad" ? 2 : 1))));
      }
      expect(useRobotStore.getState().config).toBe(cfg);
    }
  });

  it("uses the rotation unit preference for calculated performance without changing the robot", () => {
    const cfg = useRobotStore.getState().config;
    const values = deriveConstraints(cfg);
    render(<RobotMetrics cfg={cfg} />);
    const velocity = metric("angularVelocity");
    const acceleration = metric("angularAcceleration");
    expect(velocity).toHaveTextContent(`${Number((values.maxAngularVelocityRadS * 180 / Math.PI).toFixed(1))} °/s`);
    expect(acceleration).toHaveTextContent(`${Number((values.maxAngularAccelerationRadS2 * 180 / Math.PI).toFixed(1))} °/s²`);
    act(() => useSettingsStore.getState().update({ angularUnit: "rad" }));
    expect(velocity).toHaveTextContent(`${Number(values.maxAngularVelocityRadS.toFixed(2))} rad/s`);
    expect(acceleration).toHaveTextContent(`${Number(values.maxAngularAccelerationRadS2.toFixed(2))} rad/s²`);
    expect(useRobotStore.getState().config).toBe(cfg);
  });

  it("keeps all calculated limits readonly and follows inertia until an angular limit becomes custom", () => {
    render(<LimitsWorkspace showMetrics={false} />);
    for (const name of ["default max velocity", "default max acceleration", "default max centripetal", "Angular velocity", "Angular acceleration"]) {
      const input = screen.getByLabelText(name) as HTMLInputElement;
      const before = input.value;
      expect(input).toHaveAttribute("readonly");
      fireEvent.change(input, { target: { value: "1" } });
      fireEvent.blur(input);
      expect(input).toHaveValue(before);
    }
    const before = configuredAngularLimits(useRobotStore.getState().config);
    act(() => useRobotStore.getState().setRobot({ momentOfInertiaKgM2: 10 }));
    expect(configuredAngularLimits(useRobotStore.getState().config).maxAngularAccelerationRadS2).toBeLessThan(before.maxAngularAccelerationRadS2);
    editDefault("Angular acceleration", "180");
    act(() => useRobotStore.getState().setRobot({ momentOfInertiaKgM2: 5 }));
    expect(screen.getByLabelText("Angular acceleration")).toHaveValue("180");
    fireEvent.click(sourceControl("Angular acceleration", "Calculated"));
    expect(screen.getByLabelText("Angular acceleration")).toHaveAttribute("readonly");
    expect(screen.getByLabelText("Angular acceleration")).not.toHaveValue("180");
  });

  it("sets robot-wide angular limits in degrees or radians and clears them without changing linear defaults", () => {
    render(<LimitsWorkspace showMetrics={false} />);
    const linear = resolvedPathLimits({ robotLimits: true, maxV: 1, maxA: 1, maxC: 1 });
    expect(screen.getByLabelText("Angular velocity")).toHaveAttribute("readonly");
    expect(screen.getByLabelText("Angular acceleration")).toHaveAttribute("readonly");
    editDefault("Angular velocity", "180");
    editDefault("Angular acceleration", "360");
    expect(useRobotStore.getState().config.maxAngularVelocityRadS).toBeCloseTo(Math.PI);
    expect(useRobotStore.getState().config.maxAngularAccelerationRadS2).toBeCloseTo(2 * Math.PI);
    act(() => useSettingsStore.setState({ angularUnit: "rad" }));
    expect(screen.getByLabelText("Angular velocity")).toHaveValue("3.14");
    expect(screen.getByLabelText("Angular acceleration")).toHaveValue("6.28");
    act(() => useSettingsStore.setState({ angularUnit: "rad" }));
    editDefault("Angular acceleration", "12");
    expect(useRobotStore.getState().config.maxAngularAccelerationRadS2).toBe(12);
    editDefault("Angular acceleration", "-1");
    expect(useRobotStore.getState().config.maxAngularAccelerationRadS2).toBe(12);
    editDefault("Angular acceleration", "");
    expect(useRobotStore.getState().config.maxAngularAccelerationRadS2).toBe(0);
    expect(resolvedPathLimits({ robotLimits: true, maxV: 1, maxA: 1, maxC: 1 })).toMatchObject({ maxV: linear.maxV, maxA: linear.maxA, maxC: linear.maxC });
  });

  it.each(LINEAR_FIELDS)("converts custom $label values using the app length unit", ({ key, label, input, suffix }) => {
    render(<LimitsWorkspace showMetrics={false} />);
    act(() => useSettingsStore.setState({ units: "in" }));
    editDefault(input, "120");
    expect(useSettingsStore.getState()[key]).toBeCloseTo(36.576, 12);
    expect(screen.getByLabelText(input).parentElement).toHaveTextContent(`ft${suffix}`);
    act(() => useSettingsStore.setState({ units: "m" }));
    expect(screen.getByLabelText(input)).toHaveValue("36.58");
    editDefault(input, "4.56789");
    expect(useSettingsStore.getState()[key]).toBe(4.568);
    expect(sourceControl(label, "Custom")).toBeChecked();
    for (const other of LINEAR_FIELDS.filter((field) => field.key !== key)) {
      expect(screen.getByLabelText(other.input).parentElement).toHaveTextContent(`m${other.suffix}`);
      expect(sourceControl(other.label, "Calculated")).toBeChecked();
    }
  });

  it("converts calculated readouts while preserving stored limits and sources", () => {
    render(<LimitsWorkspace showMetrics={false} />);
    const cfg = useRobotStore.getState().config;
    const limits = resolvedPathLimits({ robotLimits: true, maxV: 1, maxA: 1, maxC: 1 });
    act(() => useSettingsStore.setState({ units: "in", angularUnit: "rad" }));
    for (const { key, label, input } of LINEAR_FIELDS) {
      expect(Number((screen.getByLabelText(input) as HTMLInputElement).value)).toBeCloseTo(limits[key] / 0.3048, 2);
      expect(screen.getByLabelText(input)).toHaveAttribute("readonly");
      expect(sourceControl(label, "Calculated")).toBeChecked();
    }
    expect(useRobotStore.getState().config).toBe(cfg);
    expect(resolvedPathLimits({ robotLimits: true, maxV: 1, maxA: 1, maxC: 1 })).toEqual(limits);
  });

  it("preserves exact custom SI values through unedited focus, blur and preference changes", () => {
    useSettingsStore.setState({ maxV: 4.567891234, maxA: 7.123456789, maxC: 8.901234567, autoPathLimits: false });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), maxAngularVelocityRadS: 2.718281828,
      maxAngularAccelerationRadS2: 6.123456789, autoAngularLimits: { velocity: false, acceleration: false } } });
    const cfg = useRobotStore.getState().config;
    const limits = resolvedPathLimits({ robotLimits: true, maxV: 1, maxA: 1, maxC: 1 });
    render(<LimitsWorkspace showMetrics={false} />);
    for (const units of ["in", "m", "in"] as const) for (const angularUnit of ["rad", "deg"] as const) {
      act(() => useSettingsStore.setState({ units, angularUnit }));
      for (const name of [...LINEAR_FIELDS.map((field) => field.input), "Angular velocity", "Angular acceleration"]) {
        const input = screen.getByLabelText(name); fireEvent.focus(input); fireEvent.blur(input);
      }
      expect(useRobotStore.getState().config).toBe(cfg);
      expect(resolvedPathLimits({ robotLimits: true, maxV: 1, maxA: 1, maxC: 1 })).toEqual(limits);
    }
  });

  it.each([
    ["Angular velocity", "maxAngularVelocityRadS"], ["Angular acceleration", "maxAngularAccelerationRadS2"],
  ] as const)("converts custom %s both ways, and a blank one shows the limit the robot calculates", (label, key) => {
    render(<LimitsWorkspace showMetrics={false} />);
    editDefault(label, "180");
    expect(useRobotStore.getState().config[key]).toBe(3.1416);
    act(() => useSettingsStore.setState({ angularUnit: "rad" }));
    expect(screen.getByLabelText(label)).toHaveValue("3.14");
    editDefault(label, "2");
    expect(useRobotStore.getState().config[key]).toBe(2);
    act(() => useSettingsStore.setState({ angularUnit: "deg" }));
    expect(screen.getByLabelText(label)).toHaveValue("114.6");
    editDefault(label, "");
    const unlimited = useRobotStore.getState().config;
    act(() => useSettingsStore.setState({ angularUnit: "rad" }));
    expect(screen.getByLabelText(label)).toHaveValue("");
    // robot code takes the drivetrain's own cap where the config states none
    expect(screen.getByLabelText(label)).toHaveAttribute("placeholder", key === "maxAngularVelocityRadS" ? "12.78" : "30.6");
    expect(plannedAngularLimits(unlimited, useSettingsStore.getState())[key]).toBe(key === "maxAngularVelocityRadS" ? 12.7776 : 30.6012);
    expect(unlimited[key]).toBe(0);
    expect(useRobotStore.getState().config).toBe(unlimited);
  });

  it("shows the rotation limits the robot runs where the default path limits lower the calculated ones", () => {
    // robot code turns at Speed.FULL's velocity over the farthest module and at the angular
    // acceleration Speed.FULL's acceleration gives: 7.6033 rad/s and 8.6746 rad/s^2 here
    useSettingsStore.setState({ maxV: 3, maxA: 2.5, maxC: 4, autoPathLimits: { maxV: false, maxA: false, maxC: false }, angularUnit: "rad" });
    render(<LimitsWorkspace showMetrics={false} />);
    expect(screen.getByLabelText("Angular velocity")).toHaveValue("12.78");
    expect(screen.getByTestId("planned-maxAngularVelocityRadS")).toHaveTextContent("Plans at 7.6 rad/s, from the default path limits");
    expect(screen.getByTestId("planned-maxAngularAccelerationRadS2")).toHaveTextContent("Plans at 8.67 rad/s², from the default path limits");
    act(() => useSettingsStore.setState({ autoPathLimits: { maxV: true, maxA: true, maxC: true } }));
    expect(screen.queryByTestId("planned-maxAngularVelocityRadS")).toBeNull();
    expect(screen.queryByTestId("planned-maxAngularAccelerationRadS2")).toBeNull();
  });

  it("shows the ceiling the robot holds a custom rotation limit or a set inertia's acceleration to", () => {
    useSettingsStore.setState({ angularUnit: "rad" });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), momentOfInertiaKgM2: 3 } });
    render(<LimitsWorkspace showMetrics={false} />);
    expect(screen.getByLabelText("Angular acceleration")).toHaveValue("62.64");
    expect(screen.getByTestId("planned-maxAngularAccelerationRadS2")).toHaveTextContent("Plans at 30.6 rad/s², the hardware ceiling");
    act(() => useRobotStore.getState().setRobot({ momentOfInertiaKgM2: 0, maxAngularVelocityRadS: 40, autoAngularLimits: { velocity: false, acceleration: true } }));
    expect(screen.getByLabelText("Angular velocity")).toHaveValue("40");
    expect(screen.getByTestId("planned-maxAngularVelocityRadS")).toHaveTextContent("Plans at 12.78 rad/s, the hardware ceiling");
    expect(screen.queryByTestId("planned-maxAngularAccelerationRadS2")).toBeNull();
  });

  it("shows the measured limits the robot plans with", () => {
    useSettingsStore.setState({ angularUnit: "rad" });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), tuning: { measured: { maxVelocity: 1.5, maxAcceleration: 1, maxAngularVelocity: 3 } } } });
    render(<LimitsWorkspace showMetrics={false} />);
    expect(screen.getByLabelText("default max velocity")).toHaveValue("5.04");
    expect(screen.getByTestId("planned-maxV")).toHaveTextContent("Plans at 1.5 m/s, the measured limit");
    expect(screen.getByTestId("planned-maxA")).toHaveTextContent("Plans at 1 m/s², the measured limit");
    expect(screen.queryByTestId("planned-maxC")).toBeNull();
    expect(screen.getByTestId("planned-maxAngularVelocityRadS")).toHaveTextContent("Plans at 3 rad/s, the measured limit");
  });

  it("hides independent angular limits for differential drivetrains", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "differential" } });
    render(<LimitsWorkspace showMetrics={false} />);
    expect(screen.queryByRole("region", { name: "Robot rotation limits" })).toBeNull();
  });

  it("embeds editable limits without duplicating the robot metrics", () => {
    render(<LimitsWorkspace showMetrics={false} />);
    expect(screen.queryByRole("region", { name: "Calculated performance" })).toBeNull();
    expect(screen.getAllByRole("radio", { name: "Calculated" })).toHaveLength(5);
    expect(sourceControl("Velocity", "Calculated")).toBeChecked();
    expect(screen.queryByRole("region", { name: "Velocity cap" })).toBeNull();
    const velocity = screen.getByLabelText("default max velocity");
    act(() => velocity.focus());
    expectEquations(screen.getByRole("tooltip"), robotCalculations(DEFAULT_ROBOT)!.velocityLimit.steps!);
    editDefault("default max velocity", "2.3");
    expect(sourceControl("Velocity", "Custom")).toBeChecked();
    expect(sourceControl("Acceleration", "Calculated")).toBeChecked();
    expect(sourceControl("Centripetal acceleration", "Calculated")).toBeChecked();
    expect(velocity).toHaveValue("2.3");
    fireEvent.click(sourceControl("Velocity", "Calculated"));
    expect(sourceControl("Velocity", "Calculated")).toBeChecked();
    expect(velocity).toHaveValue("5.04");
    expect(screen.queryByLabelText("Maximum velocity")).toBeNull();
  });

  it.each([
    ["Theoretical free speed", "freeSpeed"],
    ["12 V speed (estimated)", "driveSpeed"],
    ["Starting acceleration", "acceleration"],
    ["Centripetal acceleration", "centripetal"],
    ["Angular velocity", "angularVelocity"],
    ["Starting angular acceleration", "angularAcceleration"],
  ] as const)("shows the current math for %s on a click, one at a time", (label, key) => {
    const before = useRobotStore.getState().config;
    render(<LimitsWorkspace />);
    const button = metric(key);
    expect(button).toHaveAttribute("title", "Show the math");
    fireEvent.click(button);
    expect(button).toHaveAttribute("aria-expanded", "true");
    const box = screen.getByRole("region", { name: `${label} math` });
    expectEquations(box, robotCalculations(before)![key].steps!);
    expect(useRobotStore.getState().config).toBe(before);
    fireEvent.click(metric(key === "freeSpeed" ? "centripetal" : "freeSpeed"));
    expect(screen.queryByRole("region", { name: `${label} math` })).toBeNull();
    fireEvent.click(metric(key === "freeSpeed" ? "centripetal" : "freeSpeed"));
    expect(screen.queryByRole("region", { name: /math$/ })).toBeNull();
  });

  it("updates an open calculation when hardware changes", () => {
    render(<LimitsWorkspace />);
    fireEvent.click(metric("acceleration"));
    act(() => useRobotStore.getState().setRobot({ mass: "200 kg", slip: "20" }));
    const popup = screen.getByRole("region", { name: "Starting acceleration math" });
    expectEquations(popup, robotCalculations(useRobotStore.getState().config)!.acceleration.steps!);
    expect(popup).toHaveTextContent("200 kg");
  });

  it("explains automatic defaults and preserves editing and custom limit sources", () => {
    render(<LimitsWorkspace />);
    const velocity = screen.getByLabelText("default max velocity");
    act(() => velocity.focus());
    const popup = screen.getByRole("tooltip");
    expect(velocity).toHaveAttribute("aria-describedby", popup.id);
    expectEquations(popup, robotCalculations(DEFAULT_ROBOT)!.velocityLimit.steps!);
    editDefault("default max velocity", "2.3");
    fireEvent.click(velocity);
    expect(screen.getByRole("tooltip").querySelector("math")?.getAttribute("aria-label")).toBe("Authored velocity: v_max = 2.3\u00a0(m) / (s)");
    expect(sourceControl("Velocity", "Calculated")).not.toBeChecked();
    expect(velocity).toHaveValue("2.3");
  });

  it("separates calculated hardware from editable defaults without a second velocity cap", () => {
    render(<LimitsWorkspace />);
    const metrics = within(screen.getByRole("region", { name: "Calculated performance" }));
    expect(metrics.getByText("Theoretical free speed")).toBeVisible();
    expect(metrics.getByText("12 V speed (estimated)")).toBeVisible();
    expect(metrics.getByText("Starting acceleration")).toBeVisible();
    expect(metrics.getByText("Centripetal acceleration")).toBeVisible();
    expect(metrics.queryByRole("textbox")).toBeNull();
    expect(screen.queryByTestId("robot-diagram")).toBeNull();
    expect(screen.getByLabelText("default max velocity")).toHaveValue("5.04");
    expect(screen.getByLabelText("default max centripetal")).toHaveValue("8.82");
    expect(screen.queryByRole("region", { name: "Velocity cap" })).toBeNull();
  });

  it("edits default velocity without changing measured speed or calculated acceleration", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "100 kg", slip: "120", cof: "1.2", driveSpeedAt12V: "5.45",
      modules: DEFAULT_ROBOT.modules.map((module) => ({ ...module, motor: "Kraken X60", gearing: "5.143", wheel: "0.048 m" })) } });
    render(<LimitsWorkspace />);
    const readout = screen.getByRole("region", { name: "Calculated performance" });
    expect(readout).toHaveTextContent("12 V speed (measured)");
    expect(readout).toHaveTextContent("9.62 m/s²motor-limited");
    editDefault("default max velocity", "3");
    expect(useRobotStore.getState().config.driveSpeedAt12V).toBe("5.45");
    expect(readout).toHaveTextContent("9.62 m/s²motor-limited");
    expect(screen.getByLabelText("default max velocity")).toHaveValue("3");
    expect(calculatedPathLimits(useSettingsStore.getState().autoPathLimits)).toEqual({ maxV: false, maxA: true, maxC: true });
  });

  it("inherits custom defaults in default paths and resets to the current hardware", () => {
    render(<LimitsWorkspace />);
    const inheritedPath = { robotLimits: true, maxV: 1, maxA: 1, maxC: 1 };
    const authoredPath = { robotLimits: false, maxV: 1, maxA: 1, maxC: 1 };
    const initial = resolvedPathLimits(inheritedPath);
    editDefault("default max acceleration", "6");
    expect(sourceControl("Acceleration", "Custom")).toBeChecked();
    expect(sourceControl("Velocity", "Calculated")).toBeChecked();
    // robot code takes a stated acceleration as the centripetal limit too where none is stated
    expect(resolvedPathLimits(inheritedPath)).toEqual({ ...initial, maxA: 6, maxC: 6 });
    expect(screen.getByTestId("planned-maxC")).toHaveTextContent("Plans at 6 m/s², the acceleration limit");
    expect(resolvedPathLimits(authoredPath)).toMatchObject({ maxV: 1, maxA: 1, maxC: 1 });
    act(() => useRobotStore.getState().setRobot({ driveSpeedAt12V: "4.75" }));
    expect(screen.getByLabelText("default max velocity")).toHaveValue("4.75");
    expect(resolvedPathLimits(inheritedPath).maxA).toBe(6);
    fireEvent.click(sourceControl("Acceleration", "Calculated"));
    expect(sourceControl("Acceleration", "Calculated")).toBeChecked();
    expect(resolvedPathLimits(inheritedPath)).toMatchObject({ maxV: 4.75, maxC: initial.maxC });
    expect(resolvedPathLimits(inheritedPath).maxA).not.toBe(6);
  });

  it("snapshots only the selected default while the other limits follow hardware", () => {
    render(<LimitsWorkspace />);
    const inherited = { robotLimits: true, maxV: 1, maxA: 1, maxC: 1 };
    const before = resolvedPathLimits(inherited);
    fireEvent.click(sourceControl("Centripetal acceleration", "Custom"));
    expect(useSettingsStore.getState()).toMatchObject({ maxC: before.maxC, autoPathLimits: { maxV: true, maxA: true, maxC: false } });
    act(() => useRobotStore.getState().setRobot({ cof: "0.8" }));
    // the custom centripetal limit is now above grip, which the robot holds it to
    expect(screen.getByLabelText("default max centripetal")).toHaveValue("8.82");
    expect(screen.getByTestId("planned-maxC")).toHaveTextContent("Plans at 7.85 m/s², the hardware ceiling");
    expect(resolvedPathLimits(inherited)).toMatchObject({ maxV: before.maxV, maxC: 7.848 });
    expect(resolvedPathLimits(inherited).maxA).toBeCloseTo(7.848);
    fireEvent.click(sourceControl("Centripetal acceleration", "Calculated"));
    expect(screen.getByLabelText("default max centripetal")).toHaveValue("7.85");
  });

  it("restores calculated velocity without resetting other overrides or authored paths", () => {
    render(<LimitsWorkspace showMetrics={false} />);
    const inheritedPath = { robotLimits: true, maxV: 9, maxA: 3, maxC: 4 };
    const authoredPath = { ...inheritedPath, robotLimits: false };
    editDefault("default max velocity", "7");
    editDefault("default max acceleration", "6");
    act(() => useRobotStore.getState().setRobot({ driveSpeedAt12V: "4.75" }));
    // a custom velocity above the wheel free speed plans at it
    expect(screen.getByLabelText("default max velocity")).toHaveValue("7");
    expect(screen.getByTestId("planned-maxV")).toHaveTextContent("Plans at 5.04 m/s, the hardware ceiling");
    expect(resolvedPathLimits(inheritedPath).maxV).toBe(5.042);
    expect(resolvedPathLimits(authoredPath).maxV).toBe(9);
    expect(sourceControl("Velocity", "Custom")).toBeChecked();
    fireEvent.click(sourceControl("Velocity", "Calculated"));
    expect(resolvedPathLimits(inheritedPath)).toMatchObject({ maxV: 4.75, maxA: 6 });
    expect(resolvedPathLimits(authoredPath).maxV).toBe(9);
    expect(calculatedPathLimits(useSettingsStore.getState().autoPathLimits)).toEqual({ maxV: true, maxA: false, maxC: true });
  });

  it.each([
    ["invalid mass", (config: RobotConfig) => ({ ...config, mass: "54kg?" })],
    ["invalid gearing", (config: RobotConfig) => ({ ...config, modules: config.modules.map((module) => ({ ...module, gearing: "" })) })],
    ["unavailable motor force", (config: RobotConfig) => ({ ...config, driveSpeedAt12V: "0.1" })],
  ])("does not display fallback calculations for %s", (_label, invalidConfig) => {
    useRobotStore.setState({ config: invalidConfig(structuredClone(DEFAULT_ROBOT)) });
    render(<LimitsWorkspace />);
    const metrics = within(screen.getByRole("region", { name: "Calculated performance" }));
    expect(metrics.getByText("Unavailable")).toBeVisible();
    expect(metrics.queryByText("Theoretical free speed")).toBeNull();
    for (const control of screen.getAllByRole("radio")) expect(control).toBeDisabled();
    expect(screen.getAllByText("Unavailable")).toHaveLength(6);
    expect(screen.queryByLabelText("default max velocity")).toBeNull();
  });

  it("keeps custom defaults editable when hardware is invalid", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "invalid" } });
    useSettingsStore.setState({ autoPathLimits: false });
    render(<LimitsWorkspace />);
    for (const control of screen.getAllByRole("radio", { name: "Calculated" })) expect(control).toBeDisabled();
    for (const control of within(screen.getByRole("region", { name: "Default path limits" })).getAllByRole("radio", { name: "Custom" })) expect(control).toBeEnabled();
    expect(screen.getByLabelText("default max velocity")).toHaveValue("2");
    editDefault("default max velocity", "2.25");
    editDefault("default max centripetal", "5");
    expect(useSettingsStore.getState()).toMatchObject({ maxV: 2.25, maxA: 3, maxC: 5, autoPathLimits: { maxV: false, maxA: false, maxC: false } });
    act(() => useRobotStore.getState().setRobot({ mass: "54 kg" }));
    for (const control of screen.getAllByRole("radio")) expect(control).toBeEnabled();
    expect(screen.getByRole("region", { name: "Calculated performance" })).not.toHaveTextContent("Unavailable");
  });

  it("keeps mixed custom limits editable without displaying invalid calculated values", () => {
    useSettingsStore.setState({ autoPathLimits: { maxV: false, maxA: true, maxC: false } });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "invalid" } });
    render(<LimitsWorkspace />);
    expect(screen.getByLabelText("default max velocity")).toHaveValue("2");
    expect(screen.getByLabelText("default max centripetal")).toHaveValue("4");
    expect(screen.queryByLabelText("default max acceleration")).toBeNull();
    expect(screen.getAllByText("Unavailable")).toHaveLength(4);
    expect(sourceControl("Acceleration", "Custom")).toBeDisabled();
    expect(sourceControl("Velocity", "Custom")).toBeEnabled();
    editDefault("default max velocity", "2.25");
    expect(calculatedPathLimits(useSettingsStore.getState().autoPathLimits)).toEqual({ maxV: false, maxA: true, maxC: false });
    act(() => useRobotStore.getState().setRobot({ mass: "54 kg" }));
    expect(screen.getByLabelText("default max acceleration")).toHaveValue("8.82");
    expect(screen.getByLabelText("default max velocity")).toHaveValue("2.25");
    expect(screen.getByLabelText("default max centripetal")).toHaveValue("4");
  });

  it.each(["default max velocity", "default max acceleration", "default max centripetal"])("refuses nonpositive %s", (name) => {
    render(<LimitsWorkspace />);
    const before = (screen.getByLabelText(name) as HTMLInputElement).value;
    editDefault(name, "0");
    expect(screen.getByLabelText(name)).toHaveValue(before);
    editDefault(name, "-5");
    expect(screen.getByLabelText(name)).toHaveValue(before);
    expect(screen.getByLabelText(name)).not.toHaveAttribute("readonly");
  });
});

describe("Robot metrics warnings", () => {
  it("warns for measured speed above the motor free speed without a legacy cap warning", () => {
    render(<RobotMetrics cfg={{ ...structuredClone(DEFAULT_ROBOT), maxV: "10", driveSpeedAt12V: "10" }} />);
    expect(screen.getByText(/is at or above the motor model's free speed/)).toBeVisible();
    expect(screen.queryByText(/Velocity cap exceeds the theoretical free speed/)).toBeNull();
  });

  it("warns when the entered 12 V speed infers a drivetrain loss no measurement explains", () => {
    const cfg = { ...structuredClone(DEFAULT_ROBOT), slip: "80" };
    cfg.modules = cfg.modules.map((module) => ({ ...module, motor: "Kraken X60", gearing: "6.75", wheel: "2.25 in" }));
    const { rerender } = render(<RobotMetrics cfg={{ ...cfg, driveSpeedAt12V: "4.5" }} />);
    expect(screen.getByText(/infers 58.09 A of drivetrain loss from the 80 A drive current budget/)).toBeVisible();
    // a plausible measurement leaves the loss at 21.3% of the budget and says nothing.
    rerender(<RobotMetrics cfg={{ ...cfg, driveSpeedAt12V: "5.1" }} />);
    expect(screen.queryByText(/drivetrain loss/)).toBeNull();
  });

  it("warns about asymmetric tank estimates until a measured speed is provided", () => {
    const cfg = structuredClone(DEFAULT_ROBOT);
    cfg.drivetrainType = "differential";
    cfg.differential.left.gearing = "8.5";
    cfg.differential.right.gearing = "8.6";
    const { rerender } = render(<RobotMetrics cfg={cfg} />);
    expect(screen.getByText(/Gearbox speeds differ/)).toBeVisible();
    rerender(<RobotMetrics cfg={{ ...cfg, driveSpeedAt12V: "5.2" }} />);
    expect(screen.queryByText(/Gearbox speeds differ/)).toBeNull();
    expect(screen.getByText("12 V speed (measured)")).toBeVisible();
  });
});


it("edits the preferred gap in meters and permits the zero override", () => {
  useSettingsStore.setState({ units: "m" });
  render(<LimitsWorkspace showMetrics={false} />);
  const input = screen.getByLabelText("Preferred obstacle gap");
  expect(input).toHaveValue("0.1");
  fireEvent.change(input, { target: { value: "0" } });
  fireEvent.blur(input);
  expect(useRobotStore.getState().config.obstacleMarginM).toBe(0);
});

function metric(key: string): HTMLElement {
  return document.querySelector<HTMLElement>(`[data-metric="${key}"]`)!;
}

describe("the line under Is red alliance", () => {
  const LINE = "Your configure call passes something else. Copy the new call.";
  const showCall = (alliance: NonNullable<ProjectFacts["configure"]>["calls"][number]["alliance"]) => {
    const settings = useSettingsStore.getState();
    const facts = { root: "", lang: settings.defaultLang, gradle: null, gradleRio: null, robotpy: null, year: null, vendordeps: [], pyproject: null,
      configure: { root: "", marked: [], calls: [{ path: "Drive.java", file: "Drive.java", line: 3, config: { kind: "gui" as const }, alliance }] } } satisfies ProjectFacts;
    useProjectFactsStore.setState({ facts, reading: false, key: JSON.stringify([settings.codebaseDir, settings.defaultLang, settings.robotCode[settings.defaultLang]]) });
  };
  const field = () => screen.getByLabelText("Is red alliance");
  // the call is read from another project than the one open, so reading it back does not fill the field.
  beforeEach(() => {
    useSettingsStore.setState({ codebaseDir: "/team/Robot/src/main/java" });
    useProjectFactsStore.setState({ facts: null, key: "", reading: false });
  });

  it("shows when the field and the call differ, and goes when they agree", () => {
    render(<LimitsWorkspace />);
    act(() => showCall({ kind: "check", code: "() -> true" }));
    expect(screen.getByText(LINE)).toBeTruthy();
    fireEvent.change(field(), { target: { value: "() -> true" } });
    expect(screen.queryByText(LINE)).toBeNull();
  });

  it("shows for an emptied field while the call still passes a check", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), isRedAlliance: "() -> true" } });
    render(<LimitsWorkspace />);
    act(() => showCall({ kind: "check", code: "() -> true" }));
    fireEvent.change(field(), { target: { value: "" } });
    expect(screen.getByText(LINE)).toBeTruthy();
  });

  it("stays away with no call read", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), isRedAlliance: "() -> true" } });
    render(<LimitsWorkspace />);
    expect(screen.queryByText(LINE)).toBeNull();
  });
});
