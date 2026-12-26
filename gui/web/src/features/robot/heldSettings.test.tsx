import { beforeEach, describe, expect, it } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { RobotConfig } from "./RobotConfig";
import { DEFAULT_ROBOT, useRobotStore } from "./robotStore";
import { robotSetupCode } from "./code/robotSetupCode";
import { importedPathLimits, pathLimitsForCode } from "./defaultLimits";
import { useSettingsStore } from "../settings/settingsStore";
import { discoverRobotConfig } from "../sync/configSource";

const SOURCE = `public static final TempoConfig CONFIG = new TempoConfig()
    .withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60).cof(kCof::get).topSpeed(kTop).statorCurrentLimit(kStator).supplyCurrentLimit(() -> kSupply.get()))
    .withModuleOffsets(new Translation2d(0.279, 0.279), new Translation2d(0.279, -0.279), new Translation2d(-0.279, 0.279), new Translation2d(-0.279, -0.279))
    .withMass(54)
    .withFrame(0.66, 0.66)
    .withBumpers(new BumperConfigs().thickness(0.083))
    .withLimits(new LimitsConfigs().maxVelocity(kMaxV).maxAcceleration(8.5).maxCentripetal(kC).maxAngularVelocity(kW).maxAngularAcceleration(kWa))
    .withPID(kP::get, kR::get)
    .withTolerance(kT::get, kA::get)
    .withLag(kLag)
    .withObstacleMargin(kMargin)
    .withReplanning(new ReplanningConfigs().drift(() -> kDrift.get()).rate(kRate).blend(0.2))
    .withTerrain(new TerrainConfigs().defaultCap(kCap).cap("bumpLeft", kBump::get).cap("trench", 1.5));
`;
const HELD = ["Wheel COF", "Measured speed at 12 V", "Stator limit", "Supply limit", "Velocity", "Centripetal acceleration", "Angular velocity", "Angular acceleration",
  "Translation PID", "Rotation PID", "Position tolerance", "Heading tolerance", "Lag",
  "Preferred gap", "Drift", "Rate", "Default cap", "Terrain bumpLeft cap"];

const code = () => {
  const { config } = useRobotStore.getState();
  return robotSetupCode(config, "java", "2026", pathLimitsForCode(useSettingsStore.getState(), config)).config;
};

describe("settings the team's code owns", () => {
  beforeEach(() => {
    const initial = useSettingsStore.getInitialState();
    const found = discoverRobotConfig(SOURCE, "java", structuredClone(DEFAULT_ROBOT))!;
    useSettingsStore.setState({ ...initial, defaultLang: "java", units: "m", ...importedPathLimits(found.defaults, initial, found.config, found.heldLimits) }, true);
    useRobotStore.setState({ config: found.config });
    render(<RobotConfig />);
  });

  it.each(HELD)("shows %s as set in code", (label) => {
    expect(screen.getByRole("note", { name: `${label} is set in code` })).toHaveTextContent("Set in code");
  });

  it("offers no control for a held setting", () => {
    for (const name of ["default max velocity", "Wheel COF", "Translation kP", "Lag", "Rate", "Default cap", "Preferred obstacle gap"]) {
      expect(screen.queryByRole("textbox", { name })).toBeNull();
    }
  });

  it("edits the plain values beside them and keeps every supplier", () => {
    const acceleration = screen.getByRole("textbox", { name: "default max acceleration" });
    fireEvent.focus(acceleration);
    fireEvent.change(acceleration, { target: { value: "7.5" } });
    fireEvent.blur(acceleration);
    const blend = screen.getByRole("textbox", { name: "Blend" });
    fireEvent.focus(blend);
    fireEvent.change(blend, { target: { value: "0.3" } });
    fireEvent.blur(blend);
    const written = code();
    expect(written).toContain(".maxAcceleration(7.5)");
    expect(written).toContain(".blend(0.3)");
    for (const text of [".cof(kCof::get)", ".topSpeed(kTop)", ".statorCurrentLimit(kStator)", ".supplyCurrentLimit(() -> kSupply.get())", ".maxVelocity(kMaxV)", ".maxCentripetal(kC)",
      ".maxAngularVelocity(kW)", ".maxAngularAcceleration(kWa)", ".withPID(kP::get, kR::get)", ".withTolerance(kT::get, kA::get)", ".withLag(kLag)", ".withObstacleMargin(kMargin)",
      ".drift(() -> kDrift.get())", ".rate(kRate)", ".defaultCap(kCap)", '.cap("bumpLeft", kBump::get)', '.cap("trench", 1.5)']) expect(written).toContain(text);
  });

  it("gives the control back when the team's line is removed", () => {
    act(() => useRobotStore.getState().setRobot((config) => ({ ...config, keptCode: undefined })));
    expect(screen.queryByRole("note", { name: "Lag is set in code" })).toBeNull();
    expect(screen.getByRole("textbox", { name: "Lag" })).toBeInTheDocument();
  });
});

describe("one gain held in code", () => {
  it("keeps the other gains of that axis editable", () => {
    const source = SOURCE.replace(".withPID(kP::get, kR::get)", ".withPID(new PIDConstants(kP, 0, 0.1), new PIDConstants(7, 0, 0))");
    const initial = useSettingsStore.getInitialState();
    const found = discoverRobotConfig(source, "java", structuredClone(DEFAULT_ROBOT))!;
    useSettingsStore.setState({ ...initial, defaultLang: "java", units: "m", ...importedPathLimits(found.defaults, initial, found.config, found.heldLimits) }, true);
    useRobotStore.setState({ config: found.config });
    render(<RobotConfig />);
    expect(screen.getByRole("note", { name: "Translation kP is set in code" })).toBeInTheDocument();
    const gain = screen.getByRole("textbox", { name: "Translation kD" });
    fireEvent.focus(gain);
    fireEvent.change(gain, { target: { value: "0.2" } });
    fireEvent.blur(gain);
    expect(code()).toContain("new PIDConstants(kP, 0, 0.2)");
    expect(screen.getByRole("textbox", { name: "Rotation kP" })).toBeInTheDocument();
  });
});

describe("the tuning cards' number rows", () => {
  beforeEach(() => {
    useSettingsStore.setState({ ...useSettingsStore.getInitialState(), units: "m" }, true);
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
    render(<RobotConfig />);
  });

  it("put every box in a unit slot, empty for a count, so the boxes share one edge", () => {
    const slot = (name: string) => screen.getByRole("textbox", { name }).closest(".robot-tuning__number");
    for (const name of ["Position tolerance", "Heading tolerance", "Lag", "Top speed", "Turn acceleration", "Rate", "Blend", "Default cap"]) {
      expect(slot(name), name).toHaveAttribute("data-unit");
    }
    expect(slot("Preplan ahead")).not.toHaveAttribute("data-unit");
  });
});
