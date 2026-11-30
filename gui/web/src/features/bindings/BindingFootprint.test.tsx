import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, render, screen } from "@testing-library/react";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig, type RobotExtensionCfg } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { BindingFootprint } from "./BindingFootprint";
import { RobotDiagram } from "../robot/RobotDiagram";

vi.mock("../robot/RobotDiagram", () => ({
  RobotDiagram: vi.fn(() => <div data-testid="footprint-diagram" />),
}));

const EXTENSION: RobotExtensionCfg = { frontM: 0.45, backM: 0.25, leftM: 0.15, rightM: 0.35 };
const ZERO_EXTENSION: RobotExtensionCfg = { frontM: 0, backM: 0, leftM: 0, rightM: 0 };

function configuredRobot(): RobotConfig {
  const config = structuredClone(DEFAULT_ROBOT);
  config.drivetrain = { length: "1.2 m", width: "80 cm" };
  config.bumper.front = "10 cm";
  config.bumper.back = "200 mm";
  config.bumper.left = "2 in";
  config.bumper.right = "3 in";
  return config;
}

beforeEach(() => {
  localStorage.clear();
  vi.clearAllMocks();
  useRobotStore.setState({ config: configuredRobot(), hydrated: true });
  useSettingsStore.setState({ team: "10219" });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});

describe("BindingFootprint", () => {
  it("adds all four extension dimensions to the configured asymmetric bumper bounds", () => {
    render(<BindingFootprint label="Ground intake" extension={EXTENSION} />);
    expect(screen.getByText("Total length").nextElementSibling).toHaveTextContent("2.2 m");
    expect(screen.getByText("Total width").nextElementSibling).toHaveTextContent("1.427 m");
    expect(screen.getByRole("img", { name: "Ground intake footprint preview" })).toBeInTheDocument();
    for (const label of ["Front", "Back", "Left", "Right"]) expect(screen.getByText(label)).toHaveAttribute("aria-hidden", "true");
  });

  it("passes the real robot configuration and extension to a read-only diagram", () => {
    render(<BindingFootprint label="Ground intake" extension={EXTENSION} />);
    const props = vi.mocked(RobotDiagram).mock.calls.at(-1)![0];
    expect(props.cfg).toBe(useRobotStore.getState().config);
    expect(props.extension).toBe(EXTENSION);
    expect(props.readOnly).toBe(true);
    expect(props.sel).toBe("");
    expect(props.team).toBe("10219");
  });

  it("uses the configured base footprint when every extension dimension is zero", () => {
    render(<BindingFootprint label="Base robot" extension={ZERO_EXTENSION} />);
    expect(screen.getByText("Total length").nextElementSibling).toHaveTextContent("1.5 m");
    expect(screen.getByText("Total width").nextElementSibling).toHaveTextContent("0.927 m");
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].extension).toBe(ZERO_EXTENSION);
  });

  it("refreshes the totals and diagram after robot configuration changes", () => {
    render(<BindingFootprint label="Ground intake" extension={EXTENSION} />);
    act(() => useRobotStore.getState().setRobot((config) => ({
      ...config,
      drivetrain: { ...config.drivetrain, length: "150 cm" },
      bumper: { ...config.bumper, right: "20 cm" },
    })));
    expect(screen.getByText("Total length").nextElementSibling).toHaveTextContent("2.5 m");
    expect(screen.getByText("Total width").nextElementSibling).toHaveTextContent("1.551 m");
    expect(vi.mocked(RobotDiagram).mock.calls.at(-1)![0].cfg).toBe(useRobotStore.getState().config);
  });

  it.each([".. m", "invalid", "0 m", "-0.1 m"])("suppresses invalid drivetrain length %s even when extra space makes the total positive", (length) => {
    const config = configuredRobot();
    config.drivetrain.length = length;
    useRobotStore.setState({ config });
    render(<BindingFootprint label="Ground intake" extension={EXTENSION} />);
    expect(screen.queryByTestId("footprint-diagram")).not.toBeInTheDocument();
    expect(screen.queryByText("Total length")).not.toBeInTheDocument();
    expect(screen.getByText("Set valid robot dimensions in Robot Configuration to show the footprint.")).toBeInTheDocument();
  });

  it("rejects a negative bumper dimension even when the total footprint stays positive", () => {
    const config = configuredRobot();
    config.bumper.left = "-2 cm";
    useRobotStore.setState({ config });
    render(<BindingFootprint label="Ground intake" extension={EXTENSION} />);
    expect(screen.queryByTestId("footprint-diagram")).not.toBeInTheDocument();
    expect(screen.getByText("Set valid robot dimensions in Robot Configuration to show the footprint.")).toBeInTheDocument();
  });

  it("suppresses a malformed bumper dimension instead of treating it as zero", () => {
    const config = configuredRobot();
    config.bumper.left = "invalid";
    useRobotStore.setState({ config });
    render(<BindingFootprint label="Ground intake" extension={EXTENSION} />);
    expect(screen.queryByTestId("footprint-diagram")).not.toBeInTheDocument();
    expect(screen.getByText("Set valid robot dimensions in Robot Configuration to show the footprint.")).toBeInTheDocument();
  });

  it("accepts explicit zero bumper thickness", () => {
    const config = configuredRobot();
    config.bumper.front = config.bumper.back = config.bumper.left = config.bumper.right = "0 m";
    useRobotStore.setState({ config });
    render(<BindingFootprint label="Ground intake" extension={EXTENSION} />);
    expect(screen.getByTestId("footprint-diagram")).toBeInTheDocument();
    expect(screen.getByText("Total length").nextElementSibling).toHaveTextContent("1.9 m");
    expect(screen.getByText("Total width").nextElementSibling).toHaveTextContent("1.3 m");
  });

  it.each(["frontM", "backM", "leftM", "rightM"] as const)("suppresses a negative %s extension without publishing invalid totals", (direction) => {
    render(<BindingFootprint label="Ground intake" extension={{ ...EXTENSION, [direction]: -0.1 }} />);
    expect(screen.queryByTestId("footprint-diagram")).not.toBeInTheDocument();
    expect(screen.queryByText("Total length")).not.toBeInTheDocument();
    expect(screen.queryByText("Total width")).not.toBeInTheDocument();
  });

  it.each([NaN, Infinity])("suppresses a non-finite extension of %s", (value) => {
    render(<BindingFootprint label="Ground intake" extension={{ ...EXTENSION, frontM: value }} />);
    expect(screen.queryByTestId("footprint-diagram")).not.toBeInTheDocument();
    expect(screen.queryByText("Total length")).not.toBeInTheDocument();
    expect(screen.queryByText("Total width")).not.toBeInTheDocument();
  });
});
