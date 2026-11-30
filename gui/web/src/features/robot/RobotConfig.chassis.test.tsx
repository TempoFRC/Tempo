import { describe, it, expect, beforeEach } from "vitest";
import { render, screen, fireEvent, within } from "@testing-library/react";
import { RobotConfig } from "./RobotConfig";
import { useRobotStore, DEFAULT_ROBOT } from "./robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { drivetrainPlanInputs } from "./mecanum";

const commitInput = (input: HTMLElement, value: string) => {
  fireEvent.change(input, { target: { value } });
  fireEvent.blur(input);
};

const chassis = () => screen.getByRole("region", { name: "Chassis" });
const hardware = () => screen.getByRole("region", { name: "Drive hardware" });
const wheels = () => screen.getByRole("region", { name: "Wheels" });
const layoutSection = (region: HTMLElement, id: string) => region.querySelector<HTMLElement>(`[data-layout-section="${id}"]`)!;
const MOVED = ["Track width", "Wheel radius", "Strafe efficiency", "Planning margin"];
const drivetrainType = () => within(chassis()).getByRole("radiogroup", { name: "Drivetrain type" });
const choose = (label: string) => fireEvent.click(within(drivetrainType()).getByRole("radio", { name: label }));

beforeEach(() => {
  localStorage.clear();
  sessionStorage.clear();
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), defaultLang: "java", units: "in", massUnit: "kg", autoPathLimits: true, maxV: 4, maxA: 3, maxC: 2 });
});

describe("Chassis card per drivetrain", () => {
  it("offers Swerve, Differential and Mecanum in that order", () => {
    render(<RobotConfig />);
    expect(within(drivetrainType()).getAllByRole("radio").map((radio) => radio.textContent)).toEqual(["Swerve", "Differential", "Mecanum"]);
  });

  it("holds only the drivetrain type and frame for every drivetrain", () => {
    render(<RobotConfig />);
    for (const type of ["Swerve", "Mecanum", "Differential"]) {
      choose(type);
      for (const label of MOVED) expect(within(chassis()).queryByLabelText(label)).toBeNull();
      for (const label of ["Length", "Width", "Mass"]) expect(within(chassis()).getByLabelText(label)).toBeInTheDocument();
    }
  });

  it("shows no other chassis fields for swerve; module hardware lives in the Modules section", () => {
    render(<RobotConfig />);
    for (const label of MOVED) expect(within(chassis()).queryByLabelText(label)).toBeNull();
    expect(within(screen.getByRole("region", { name: "Modules" })).getByLabelText("Wheel radius")).toBeInTheDocument();
    for (const label of ["Strafe efficiency", "Planning margin"]) expect(screen.queryByLabelText(label)).toBeNull();
    expect(within(chassis()).queryByRole("button", { name: "Edit modules" })).toBeNull();
  });

  it("places mecanum wheel radius with the drive hardware and strafe efficiency and margin with the wheels", () => {
    render(<RobotConfig />);
    choose("Mecanum");
    expect(useRobotStore.getState().config.drivetrainType).toBe("mecanum");
    expect(screen.queryByLabelText("Track width")).toBeNull();
    const tread = layoutSection(wheels(), "tread");
    const efficiency = within(tread).getByLabelText("Strafe efficiency");
    expect(efficiency).toHaveValue("0.8");
    expect(wheels()).toHaveTextContent("80% of forward speed");
    commitInput(efficiency, "0.72");
    expect(useRobotStore.getState().config.strafeEfficiency).toBe("0.72");
    const margin = within(layoutSection(wheels(), "model")).getByLabelText("Planning margin");
    expect(margin).toHaveValue("0");
    commitInput(margin, "0.1");
    expect(useRobotStore.getState().config.mecanumMargin).toBe("0.1");

    commitInput(within(hardware()).getByLabelText("Wheel radius"), "3");
    expect(useRobotStore.getState().config.modules.map((wheel) => wheel.wheel)).toEqual(Array(4).fill("0.0762 m"));
    expect(screen.getAllByLabelText("Wheel radius")).toHaveLength(1);

    expect(screen.getByRole("heading", { name: "Drive hardware", level: 2 })).toBeInTheDocument();
    expect(screen.getByRole("heading", { name: "Wheel gearboxes" })).toBeInTheDocument();
    expect(screen.getByRole("heading", { name: "Wheel positions" })).toBeInTheDocument();
    expect(screen.queryByLabelText("swerve module preset")).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "Set wheel positions" }));
    expect(screen.getByRole("group", { name: "Front left wheel position" })).toBeInTheDocument();
    commitInput(screen.getByLabelText("Drive reduction"), "12.75");
    expect(useRobotStore.getState().config.modules.map((wheel) => wheel.gearing)).toEqual(Array(4).fill("12.75"));
  });

  it("derives the mecanum lever arm from the bumper footprint until wheel positions are set", () => {
    // a 0.9 m x 0.6 m footprint: k = 0.45 + 0.3 = 0.75 m.
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum",
      drivetrain: { length: "0.7 m", width: "0.5 m" },
      bumper: { ...structuredClone(DEFAULT_ROBOT.bumper), front: "0.1 m", back: "0.1 m", left: "0.05 m", right: "0.05 m" } } });
    useSettingsStore.setState({ units: "m" });
    render(<RobotConfig />);
    const derived = screen.getByRole("group", { name: "Footprint lever arm" });
    expect(derived).toHaveTextContent("Turning lever arm 0.75 m");
    expect(screen.queryByRole("group", { name: "Front left wheel position" })).toBeNull();

    fireEvent.click(within(derived).getByRole("button", { name: "Set wheel positions" }));
    const config = useRobotStore.getState().config;
    expect(config.mecanumWheelOffsets).toBe(true);
    expect(config.modules.map(({ id, x, y }) => [id, x, y])).toEqual([
      ["FL", "0.45 m", "0.3 m"], ["FR", "0.45 m", "-0.3 m"], ["BL", "-0.45 m", "0.3 m"], ["BR", "-0.45 m", "-0.3 m"]]);
    expect(drivetrainPlanInputs(config).mecanum!.turnRadiusM).toBeCloseTo(0.75, 12);
    commitInput(screen.getByLabelText("Front left X"), "0.5");
    expect(drivetrainPlanInputs(useRobotStore.getState().config).mecanum!.turnRadiusM).toBeCloseTo(0.8, 12);

    fireEvent.click(screen.getByRole("button", { name: "Use bumper footprint" }));
    expect(useRobotStore.getState().config.mecanumWheelOffsets).toBe(false);
    expect(drivetrainPlanInputs(useRobotStore.getState().config).mecanum!.turnRadiusM).toBeCloseTo(0.75, 12);
    expect(screen.getByRole("group", { name: "Footprint lever arm" })).toBeInTheDocument();
  });

  it("keeps rotation limits, Robot MOI and angular performance for mecanum", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" } });
    render(<RobotConfig />);
    expect(screen.getByLabelText("Robot MOI")).toBeInTheDocument();
    expect(screen.getByLabelText("Angular velocity")).toBeInTheDocument();
    const performance = screen.getByRole("region", { name: "Calculated performance" });
    expect(within(performance).getByText("Angular velocity")).toBeInTheDocument();
  });

  it("routes an out-of-range strafe efficiency to the Wheels section", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum", strafeEfficiency: "1.4" } });
    render(<RobotConfig />);
    expect(screen.getByRole("alert")).toHaveTextContent("Strafe efficiency must be greater than 0 and at most 1.");
    fireEvent.click(screen.getByRole("button", { name: "Review Wheels" }));
    expect(screen.getByRole("heading", { name: "Wheels", level: 2 })).toHaveFocus();
    commitInput(within(wheels()).getByLabelText("Strafe efficiency"), "0.9");
    expect(screen.queryByRole("alert")).toBeNull();
  });

  it("routes an out-of-range planning margin to the Wheels section", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum", mecanumMargin: "1" } });
    render(<RobotConfig />);
    expect(screen.getByRole("alert")).toHaveTextContent("Mecanum margin must be at least 0 and below 1.");
    fireEvent.click(screen.getByRole("button", { name: "Review Wheels" }));
    commitInput(within(wheels()).getByLabelText("Planning margin"), "0.05");
    expect(screen.queryByRole("alert")).toBeNull();
  });

  it("places differential track width above the gearboxes in Drive hardware", () => {
    render(<RobotConfig />);
    choose("Differential");
    const track = within(hardware()).getByLabelText("Track width");
    const left = within(hardware()).getByRole("heading", { name: "Left gearbox" });
    expect(track.compareDocumentPosition(left) & Node.DOCUMENT_POSITION_FOLLOWING).toBeTruthy();
    commitInput(track, "25");
    expect(useRobotStore.getState().config.trackWidth).toBe("0.635 m");
    for (const label of ["Strafe efficiency", "Planning margin"]) expect(screen.queryByLabelText(label)).toBeNull();
  });

  it("routes an invalid track width to the Drive hardware section", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "differential", trackWidth: "0" } });
    render(<RobotConfig />);
    expect(screen.getByRole("alert")).toHaveTextContent("Track width must be a positive length.");
    fireEvent.click(screen.getByRole("button", { name: "Review Drive hardware" }));
    expect(screen.getByRole("heading", { name: "Drive hardware", level: 2 })).toHaveFocus();
    commitInput(within(hardware()).getByLabelText("Track width"), "24");
    expect(screen.queryByRole("alert")).toBeNull();
  });
});
