import { beforeEach, describe, expect, it } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { RobotConfig } from "./RobotConfig";
import { DEFAULT_ROBOT, useRobotStore } from "./robotStore";
import { robotSetupCode } from "./code/robotSetupCode";
import { useSettingsStore } from "../settings/settingsStore";

const code = () => robotSetupCode(useRobotStore.getState().config, "java", "2026").config;
const field = () => screen.getByRole("textbox", { name: "Wheel radius" }) as HTMLInputElement;
const type = (value: string) => {
  fireEvent.focus(field());
  fireEvent.change(field(), { target: { value } });
  fireEvent.blur(field());
};

describe("the wheel radius field", () => {
  beforeEach(() => {
    useSettingsStore.setState({ ...useSettingsStore.getInitialState(), units: "m" }, true);
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
    render(<RobotConfig />);
  });

  it("shows the stock radius at its stored precision", () => {
    expect(field().value).toBe("0.0508");
  });

  it.each(["m", "in"] as const)("commits nothing when focused and left in %s", (units) => {
    act(() => useSettingsStore.getState().update({ units }));
    expect(field().value).toBe(units === "m" ? "0.0508" : "2");
    const before = useRobotStore.getState().config, generated = code();
    fireEvent.focus(field());
    fireEvent.blur(field());
    expect(useRobotStore.getState().config).toBe(before);
    expect(code()).toBe(generated);
    expect(generated).not.toContain("wheelRadius");
  });

  it("commits nothing when the shown value is typed again", () => {
    const before = useRobotStore.getState().config;
    type("0.0508");
    expect(useRobotStore.getState().config).toBe(before);
    expect(code()).not.toContain("wheelRadius");
  });

  it("keeps a typed radius to a tenth of a millimeter, and leaving it changes nothing", () => {
    type("0.0495");
    expect(field().value).toBe("0.0495");
    expect(code()).toContain(".wheelRadius(0.0495)");
    const held = useRobotStore.getState().config;
    fireEvent.focus(field());
    fireEvent.blur(field());
    expect(useRobotStore.getState().config).toBe(held);
  });

  it("shows inches at the same precision and returns to the stock wheel", () => {
    type("0.0495");
    act(() => useSettingsStore.getState().update({ units: "in" }));
    expect(field().value).toBe("1.9488");
    const held = useRobotStore.getState().config;
    fireEvent.focus(field());
    fireEvent.blur(field());
    expect(useRobotStore.getState().config).toBe(held);
    expect(code()).toContain(".wheelRadius(0.0495)");
    type("2");
    expect(code()).not.toContain("wheelRadius");
  });
});
