import { formatQuantityText, SI_UNITS } from "../../units/measurements";
import { selectOption } from "../../test/select";
import { describe, it, expect, beforeEach } from "vitest";
import { act, render, screen, fireEvent, within } from "@testing-library/react";
import { RobotConfig } from "./RobotConfig";
import { useRobotStore, DEFAULT_ROBOT, migrateRobot } from "./robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { SWERVE_PRESETS } from "./swervePresets";
import { WHEEL_TREADS, WHEEL_TREAD_HINT } from "./wheelTreads";
import { deriveConstraints } from "./deriveConstraints";
import { robotCalculations } from "./robotCalculations";
import { robotConfigCode } from "./code/robotCodegen";
import { usePackStore } from "../packs/packStore";
import { DEFAULT_BUNDLED_PACK } from "../packs/bundledRegistry";

const commitInput = (input: HTMLElement, event: { target: { value: string } }) => {
  fireEvent.change(input, event);
  fireEvent.blur(input);
};

beforeEach(() => {
  localStorage.clear();
  sessionStorage.clear();
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), defaultLang: "java", units: "in", massUnit: "kg", autoPathLimits: true, maxV: 4, maxA: 3, maxC: 2 });
});

describe("RobotConfig", () => {
  it("shows estimated Robot MOI and accepts a custom SI value", () => {
    useSettingsStore.setState({ units: "m" });
    render(<RobotConfig />);
    const inertia = screen.getByLabelText("Robot MOI");
    expect(screen.getByText("Robot MOI")).toBeVisible();
    expect(inertia).toHaveAttribute("readonly");
    expect(inertia).toHaveValue("6.14");
    act(() => inertia.focus());
    expect(within(screen.getByRole("tooltip")).getByText("Robot MOI")).toBeVisible();
    expect(screen.getByRole("tooltip")).toHaveTextContent("Uniform bumper outline estimate");
    expect(screen.getByRole("tooltip")).toHaveTextContent("Actual mass distribution");
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Robot MOI source" })).getByRole("radio", { name: "Custom" }));
    expect(inertia).not.toHaveAttribute("readonly");
    commitInput(inertia, { target: { value: "6.883" } });
    fireEvent.blur(inertia);
    expect(useRobotStore.getState().config.momentOfInertiaKgM2).toBe(6.883);
    expect(robotCalculations(useRobotStore.getState().config)!.inertia.lines.map((line) => formatQuantityText(line, SI_UNITS))).toEqual(["Configured robot MOI = 6.883 kg·m²."]);
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Robot MOI source" })).getByRole("radio", { name: "Estimated" }));
    expect(useRobotStore.getState().config.momentOfInertiaKgM2).toBe(0);
    expect(inertia).toHaveAttribute("readonly");
  });

  it("keeps the robot workspace free of layout customization controls", () => {
    render(<RobotConfig />);
    expect(screen.queryByText("Edit layout")).toBeNull();
    expect(screen.queryByText("Not placed in your layout")).toBeNull();
  });
  it("renders with data-testid robot-config", () => {
    render(<RobotConfig />);
    expect(screen.getByTestId("robot-config")).toBeTruthy();
  });

  it("uses the app units beside every default-limit value", () => {
    render(<RobotConfig />);
    for (const [input, display] of [
      ["default max velocity", "ft/s"], ["default max acceleration", "ft/s²"],
      ["default max centripetal", "ft/s²"], ["Angular velocity", "rad/s"], ["Angular acceleration", "rad/s²"],
    ]) expect(screen.getByLabelText(input).parentElement).toHaveTextContent(display);
  });

  it("uses the mass display preference without changing stored mass or calculated limits", () => {
    const config = { ...structuredClone(DEFAULT_ROBOT), mass: "61.235 kg" };
    useRobotStore.setState({ config });
    useSettingsStore.setState({ massUnit: "lb" });
    const limits = deriveConstraints(config);
    render(<RobotConfig />);
    const mass = screen.getByLabelText("Mass");
    const unit = screen.getByRole("combobox", { name: "Mass unit" });
    const performance = screen.getByRole("region", { name: "Calculated performance" }).textContent;
    expect(mass).toHaveValue("135");
    expect(unit).toHaveValue("lb");
    expect(useRobotStore.getState().config).toBe(config);
    expect(deriveConstraints(useRobotStore.getState().config)).toEqual(limits);

    act(() => useSettingsStore.getState().update({ massUnit: "kg" }));
    expect(mass).toHaveValue("61.24");
    expect(unit).toHaveValue("kg");
    expect(useRobotStore.getState().config).toBe(config);
    expect(deriveConstraints(useRobotStore.getState().config)).toEqual(limits);
    expect(screen.getByRole("region", { name: "Calculated performance" }).textContent).toBe(performance);
  });

  it("is one view: its header holds the title and Setup code, which opens the Code screen", () => {
    const before = useRobotStore.getState().config;
    render(<RobotConfig />);
    expect(screen.getByRole("heading", { level: 1, name: "Robot" })).toBeInTheDocument();
    expect(screen.queryByRole("group", { name: "Robot configuration view" })).toBeNull();
    expect(screen.queryByRole("separator")).toBeNull();
    expect(screen.queryByText(/Drivetrain\.java/)).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "Setup code" }));
    expect(useEditorStore.getState().screen).toEqual({ view: "code", id: "setup" });
    expect(useRobotStore.getState().config).toBe(before);
  });
  it("keeps one preview and hardware readout visible across every robot section", () => {
    render(<RobotConfig />);
    const diagram = screen.getByTestId("robot-diagram");
    const metrics = screen.getByRole("region", { name: "Calculated performance" });
    const properties = screen.getByRole("region", { name: "Robot properties" });
    for (const label of ["Length", "Front", "Back right X", "Wheel COF", "default max acceleration"]) {
      act(() => screen.getByLabelText(label).focus());
      expect(screen.getByTestId("robot-diagram")).toBe(diagram);
      expect(screen.getAllByRole("region", { name: "Calculated performance" })).toEqual([metrics]);
      expect(metrics).toBeVisible();
      expect(screen.getByRole("region", { name: "Robot properties" })).toBe(properties);
    }
  });
  it("keeps every physical and path-limit field mounted while focus moves through the form", () => {
    render(<RobotConfig />);
    const labels = ["Length", "Mass", "Front", "Drive motor", "Drive reduction", "Front left X", "Wheel tread", "Wheel COF", "default max acceleration"];
    const fields = labels.map((label) => screen.getByLabelText(label));
    for (const field of fields) {
      act(() => field.focus());
      expect(field).toHaveFocus();
      labels.forEach((label, index) => {
        expect(screen.getByLabelText(label)).toBe(fields[index]);
        expect(fields[index]).toBeVisible();
      });
    }
    expect(screen.queryByRole("button", { name: /^Collapse / })).toBeNull();
  });

  it("shows all module positions and highlights each row as its coordinates receive focus", () => {
    render(<RobotConfig />);
    const modules = ["Front left", "Front right", "Back left", "Back right"];
    for (const name of modules) {
      const row = screen.getByRole("group", { name: `${name} module position` });
      for (const axis of ["X", "Y"]) {
        const field = within(row).getByLabelText(`${name} ${axis}`);
        expect(field).toBeVisible();
        act(() => field.focus());
        expect(row).toHaveAttribute("data-selected", "true");
        for (const other of modules.filter((module) => module !== name)) {
          expect(screen.getByRole("group", { name: `${other} module position` })).not.toHaveAttribute("data-selected");
        }
      }
    }
    expect(screen.queryByRole("group", { name: "Swerve module selection" })).toBeNull();
    expect(screen.getByText("From frame center")).toBeInTheDocument();
  });

  it("names wheel friction, drive current and hardware overrides explicitly", () => {
    render(<RobotConfig />);
    expect(screen.getByText("Wheel COF")).toBeVisible();
    expect(screen.queryByText("Wheel grip")).toBeNull();
    expect(screen.getByText("Stator limit")).toBeVisible();
    expect(screen.getByText("Gear preset")).toBeVisible();
    expect(screen.getByLabelText("Drive reduction")).toBeVisible();
    for (const name of ["Front left", "Front right", "Back left", "Back right"]) {
      expect(screen.getByRole("group", { name: `${name} module position` })).toBeVisible();
    }
  });

  it("stores the selected COTS module preset and ratio", () => {
    render(<RobotConfig />);
    expect(screen.getByLabelText("swerve module preset")).toBeVisible();
    expect(screen.getByLabelText("drive ratio preset")).toBeVisible();
    const presetIndex = SWERVE_PRESETS.findIndex((p) => p.label === "SDS MK4i");
    const ratioIndex = SWERVE_PRESETS[presetIndex].ratios.findIndex((r) => r.name === "L2");
    selectOption(screen.getByLabelText("swerve module preset"), String(presetIndex));
    selectOption(screen.getByLabelText("drive ratio preset"), String(ratioIndex));
    expect(useRobotStore.getState().config.swervePreset).toEqual({ label: "SDS MK4i", ratio: "L2" });
    expect(screen.getByTestId("robot-config").textContent).not.toContain("Applied SDS MK4i");
  });

  it.each(WHEEL_TREADS)("selects $label without changing wheel radius or module identity", ({ id, label, cof }) => {
    render(<RobotConfig />);
    const before = useRobotStore.getState().config;
    selectOption(screen.getByLabelText("Wheel tread"), id);
    const after = useRobotStore.getState().config;
    expect(after).toMatchObject({ wheelTread: id, cof: String(cof), swervePreset: before.swervePreset });
    expect(after.modules).toEqual(before.modules);
    expect(screen.getByLabelText("Wheel tread")).toHaveTextContent(label);
    expect(screen.getByLabelText("Wheel COF")).toHaveValue(String(cof));
    expect(screen.getByRole("note", { name: WHEEL_TREAD_HINT })).toHaveAttribute("title", WHEEL_TREAD_HINT);
  });

  it("retains the named tread after a manual COF override and preserves grip when selecting Custom", () => {
    render(<RobotConfig />);
    selectOption(screen.getByLabelText("Wheel tread"), "spikeGrip");
    expect(screen.getByLabelText("Wheel COF")).toHaveAttribute("readonly");
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Wheel COF source" })).getByRole("radio", { name: "Custom" }));
    commitInput(screen.getByLabelText("Wheel COF"), { target: { value: "1.87" } });
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: "spikeGrip", cof: "1.87" });
    expect(screen.getByLabelText("Wheel tread")).toHaveTextContent("Spike Grip (SDS) (custom COF)");
    selectOption(screen.getByLabelText("Wheel tread"), "");
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: null, cof: "1.87" });
    expect(screen.getByLabelText("Wheel COF")).toHaveValue("1.87");
  });

  it("sets the new module's default tread and grip when the module preset changes", () => {
    render(<RobotConfig />);
    const pick = (label: string) =>
      selectOption(screen.getByLabelText("swerve module preset"), String(SWERVE_PRESETS.findIndex((preset) => preset.label === label)));
    pick("SDS MK5n");
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: "spikeGrip", cof: "1.6" });
    pick("WCP Swerve X2");
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: null, cof: "1", swervePreset: { label: "WCP Swerve X2" } });
    expect(screen.getByLabelText("Wheel tread")).toHaveTextContent("Preset default");
    expect(screen.getByLabelText("Wheel COF")).toHaveValue("1");
    const code = robotConfigCode(useRobotStore.getState().config, "java");
    expect(code).toContain(".withModule(WCP.SwerveX2(");
    expect(code).not.toContain(".tread(");
    expect(code).not.toContain(".cof(");
    pick("SDS MK4i");
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: "colson", cof: "0.899" });
  });

  it("keeps tread and grip when selecting a different drive ratio", () => {
    render(<RobotConfig />);
    const index = SWERVE_PRESETS.findIndex((preset) => preset.label === "REV MAXSwerve");
    selectOption(screen.getByLabelText("swerve module preset"), String(index));
    expect(useRobotStore.getState().config).toMatchObject({
      wheelTread: null, cof: "1", swervePreset: { label: "REV MAXSwerve", ratio: "12T (Low)" },
    });
    expect(useRobotStore.getState().config.modules.every((module) => module.wheel === "1.5 in" && module.gearing === "5.5")).toBe(true);
    selectOption(screen.getByLabelText("Wheel tread"), "blackNitrile");
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Wheel COF source" })).getByRole("radio", { name: "Custom" }));
    commitInput(screen.getByLabelText("Wheel COF"), { target: { value: "1.42" } });
    selectOption(screen.getByLabelText("drive ratio preset"), "2");
    expect(useRobotStore.getState().config).toMatchObject({
      wheelTread: "blackNitrile", cof: "1.42", swervePreset: { label: "REV MAXSwerve", ratio: "14T (High)" },
    });
    expect(useRobotStore.getState().config.modules.every((module) => module.gearing === "4.71")).toBe(true);
  });

  it.each(["SDS MK5i", "SDS MK5n"])("initializes Spike Grip when selecting %s and preserves later overrides", (label) => {
    render(<RobotConfig />);
    selectOption(screen.getByLabelText("Wheel tread"), "blackNitrile");
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Wheel COF source" })).getByRole("radio", { name: "Custom" }));
    commitInput(screen.getByLabelText("Wheel COF"), { target: { value: "1.42" } });
    const index = SWERVE_PRESETS.findIndex((preset) => preset.label === label);
    selectOption(screen.getByLabelText("swerve module preset"), String(index));
    expect(useRobotStore.getState().config).toMatchObject({
      wheelTread: "spikeGrip", cof: "1.6", swervePreset: { label, ratio: "R1" },
    });
    expect(screen.getByLabelText("Wheel tread")).toHaveTextContent("Spike Grip (SDS)");
    expect(screen.getByLabelText("Wheel COF")).toHaveValue("1.6");
    expect(useRobotStore.getState().config.modules.every((module) => module.wheel === "2 in" && module.gearing === "7.03")).toBe(true);

    selectOption(screen.getByLabelText("Wheel tread"), "vexGripV2");
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Wheel COF source" })).getByRole("radio", { name: "Custom" }));
    commitInput(screen.getByLabelText("Wheel COF"), { target: { value: "1.87" } });
    selectOption(screen.getByLabelText("drive ratio preset"), "1");
    expect(useRobotStore.getState().config).toMatchObject({
      wheelTread: "vexGripV2", cof: "1.87", swervePreset: { label, ratio: "R2" },
    });
    expect(useRobotStore.getState().config.modules.every((module) => module.gearing === "6.03")).toBe(true);
    selectOption(screen.getByLabelText("Drive motor"), "NEO Vortex");
    commitInput(screen.getByLabelText("Drive reduction"), { target: { value: "5.9" } });
    commitInput(screen.getByLabelText("Wheel radius"), { target: { value: "1.9" } });
    expect(useRobotStore.getState().config).toMatchObject({
      wheelTread: "vexGripV2", cof: "1.87", swervePreset: { label, ratio: "R2" },
    });
    expect(screen.getByLabelText("Wheel tread")).toHaveTextContent("VEX Grip V2 (custom COF)");
  });

  it.each(["SDS MK5i", "SDS MK5n"])("does not assign a default tread when loading legacy %s configuration", (label) => {
    const legacy = { ...structuredClone(DEFAULT_ROBOT), cof: "1.17", swervePreset: { label, ratio: "R2" } };
    delete legacy.wheelTread;
    useRobotStore.setState({ config: migrateRobot(legacy) });
    render(<RobotConfig />);
    expect(screen.getByLabelText("Wheel tread")).toHaveTextContent("Custom");
    expect(screen.getByLabelText("Wheel COF")).toHaveValue("1.17");
    expect(useRobotStore.getState().config.wheelTread).toBeNull();
  });

  it("keeps the module preset identity through motor, gearing, radius and position overrides", () => {
    render(<RobotConfig />);
    const preset = useRobotStore.getState().config.swervePreset;
    selectOption(screen.getByLabelText("Drive motor"), "NEO Vortex");
    commitInput(screen.getByLabelText("Drive reduction"), { target: { value: "5.9" } });
    commitInput(screen.getByLabelText("Wheel radius"), { target: { value: "1.9" } });
    commitInput(screen.getByLabelText("Front left X"), { target: { value: "12" } });
    expect(useRobotStore.getState().config.swervePreset).toEqual(preset);
    expect(screen.getByLabelText("swerve module preset")).toHaveTextContent("SDS MK4i");
    expect(screen.getByLabelText("drive ratio preset")).toHaveTextContent("L3 · 6.12:1 (custom gearing)");
    expect(useRobotStore.getState().config.modules.every((module) => module.motor === "NEO Vortex" && module.gearing === "5.9" && module.wheel === "0.0483 m")).toBe(true);
  });

  it("shows legacy matching COF as Custom without replacing its value", () => {
    const legacy = { ...structuredClone(DEFAULT_ROBOT), cof: "1.6" };
    delete legacy.wheelTread;
    useRobotStore.setState({ config: migrateRobot(legacy) });
    render(<RobotConfig />);
    expect(screen.getByLabelText("Wheel tread")).toHaveTextContent("Custom");
    expect(screen.getByLabelText("Wheel COF")).toHaveValue("1.6");
    expect(useRobotStore.getState().config.wheelTread).toBeNull();
  });

  it("keeps wheel tread and editable grip available to differential drivetrains", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "differential" } });
    render(<RobotConfig />);
    const before = useRobotStore.getState().config.differential;
    selectOption(screen.getByLabelText("Wheel tread"), "vexGripV2");
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: "vexGripV2", cof: "1.916" });
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "Wheel COF source" })).getByRole("radio", { name: "Custom" }));
    commitInput(screen.getByLabelText("Wheel COF"), { target: { value: "1.5" } });
    expect(useRobotStore.getState().config).toMatchObject({ wheelTread: "vexGripV2", cof: "1.5" });
    expect(useRobotStore.getState().config.differential).toEqual(before);
  });

  it("leaves extension management to the Robot Library", () => {
    render(<RobotConfig />);
    expect(screen.queryByText("Extensions")).toBeNull();
    expect(screen.queryByRole("button", { name: "Add extension" })).toBeNull();
  });

});

describe("Game pack", () => {
  const editedCopy = `${DEFAULT_BUNDLED_PACK.toml}\n[[obstacles]]\nid = "teamWall"\nshape = "rectangle"\nminM = [6.0, 1.0]\nmaxM = [6.5, 2.0]\n`;
  beforeEach(() => usePackStore.setState({ activePackId: "mine", packs: { mine: { id: "mine", toml: editedCopy, createdAt: 0, updatedAt: 0 } } }));

  it("says the robot plans on a bundled pack that is not the active field, and sets it back to Default", () => {
    render(<RobotConfig />);
    expect(screen.queryByText(/The robot plans on/)).toBeNull();
    selectOption(screen.getByRole("combobox", { name: "Game pack" }), DEFAULT_BUNDLED_PACK.id);
    expect(useRobotStore.getState().config.tuning?.gamePack).toBe(DEFAULT_BUNDLED_PACK.id);
    expect(screen.getByRole("alert")).toHaveTextContent("The robot plans on REBUILT 2026, not the active field in Field.");
    fireEvent.click(screen.getByRole("button", { name: "Set to Default" }));
    expect(useRobotStore.getState().config.tuning?.gamePack).toBeUndefined();
    expect(screen.queryByText(/The robot plans on/)).toBeNull();
  });

  it("says nothing when the named pack is the active field", () => {
    usePackStore.setState({ activePackId: "mine", packs: { mine: { id: "mine", toml: DEFAULT_BUNDLED_PACK.toml, createdAt: 0, updatedAt: 0 } } });
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), tuning: { gamePack: DEFAULT_BUNDLED_PACK.id } } });
    render(<RobotConfig />);
    expect(screen.queryByText(/The robot plans on/)).toBeNull();
  });
});
