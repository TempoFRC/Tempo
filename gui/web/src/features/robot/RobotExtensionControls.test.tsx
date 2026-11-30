import { useSettingsStore } from "../settings/settingsStore";
import { selectOption, selectOptions } from "../../test/select";
import { beforeEach, describe, it, expect, vi } from "vitest";
import { render, screen } from "@testing-library/react";
import { RobotExtensionControls } from "./RobotExtensionControls";
import { DEFAULT_ROBOT, useRobotStore } from "./robotStore";

beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
});

describe("RobotExtensionControls", () => {
  it("offers command-derived extensions when allowAuto and shows their dimensions", () => {
    render(<RobotExtensionControls mode="auto" value={null}
      resolved={{ frontM: 0.2, backM: 0, leftM: 0, rightM: 0 }}
      onChange={() => {}} allowAuto />);
    const select = screen.getByLabelText("robot extension mode") as HTMLButtonElement;
    expect(selectOptions(select).some((o) => o.getAttribute("data-value") === "auto")).toBe(true);
    expect(screen.getByText(/From commands: F 0.2/i)).toBeTruthy();
  });

  it.each(["auto", "none", "named:intake"])("selecting %s emits one complete change", (selection) => {
    const extension = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "intake", name: "Intake", extension }] } });
    const onChange = vi.fn();
    render(<RobotExtensionControls mode={selection === "auto" ? "none" : "auto"} value={null} onChange={onChange} />);
    selectOption(screen.getByLabelText("robot extension mode"), selection);
    expect(onChange).toHaveBeenCalledTimes(1);
    expect(onChange).toHaveBeenCalledWith(selection.startsWith("named:") ? "custom" : selection, selection.startsWith("named:") ? extension : null);
  });

  it("opening compact controls preserves custom dimensions absent from the extension library", () => {
    const extension = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "intake", name: "Intake", extension }] } });
    const onChange = vi.fn();
    render(<RobotExtensionControls compact mode="custom" value={{ ...extension, frontM: 0.4 }} onChange={onChange} />);
    expect(screen.getByLabelText("robot extension mode")).toHaveValue("custom");
    expect(screen.getByText("Custom dimensions")).toBeVisible();
    expect(onChange).not.toHaveBeenCalled();
    selectOption(screen.getByLabelText("robot extension mode"), "none");
    expect(onChange).toHaveBeenCalledWith("none", null);
  });
});
