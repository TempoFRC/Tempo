import { selectOption } from "../test/select";
import { vi } from "vitest";
import { act, render, screen, fireEvent } from "@testing-library/react";
import { Button } from "./Button";
import { IconButton } from "./IconButton";
import { SegmentedControl } from "./form/SegmentedControl";
import { Field } from "./form/Field";
import { Select } from "./form/Select";
import { RobotExtensionControls } from "../features/robot/RobotExtensionControls";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";

test("Button fires onClick", () => {
  const fn = vi.fn();
  render(<Button onClick={fn}>Save</Button>);
  fireEvent.click(screen.getByText("Save"));
  expect(fn).toHaveBeenCalledOnce();
});

test("Button disabled does not fire", () => {
  const fn = vi.fn();
  render(<Button onClick={fn} disabled>X</Button>);
  fireEvent.click(screen.getByText("X"));
  expect(fn).not.toHaveBeenCalled();
});

test("IconButton fires onClick", () => {
  const fn = vi.fn();
  render(<IconButton onClick={fn} title="add">＋</IconButton>);
  fireEvent.click(screen.getByTitle("add"));
  expect(fn).toHaveBeenCalledOnce();
});

test("SegmentedControl reports the chosen value", () => {
  const fn = vi.fn();
  render(<SegmentedControl options={[{ value: "in", label: "inches" }, { value: "m", label: "metres" }]} value="in" onChange={fn} />);
  fireEvent.click(screen.getByText("metres"));
  expect(fn).toHaveBeenCalledWith("m");
});

test("Field reports typed text", () => {
  const fn = vi.fn();
  render(<Field label="Team" value="" onChange={fn} />);
  fireEvent.change(screen.getByRole("textbox"), { target: { value: "10219" } });
  expect(fn).toHaveBeenCalledWith("10219");
});

test("Select reports the chosen value", () => {
  const fn = vi.fn();
  render(<Select value="java" onChange={fn} options={[{ value: "java", label: "Java" }, { value: "cpp", label: "C++" }]} />);
  selectOption(screen.getByRole("combobox"), "cpp");
  expect(fn).toHaveBeenCalledWith("cpp");
});

test("RobotExtensionControls only offers Robot Config named extensions", () => {
  useRobotStore.setState({
    config: {
      ...structuredClone(DEFAULT_ROBOT),
      extensions: [{ id: "front", name: "Front intake", extension: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } }],
    },
    hydrated: true,
  });
  const onChange = vi.fn();
  render(<RobotExtensionControls mode="none" value={null} onChange={onChange} />);

  const select = screen.getByLabelText("robot extension mode");
  expect(screen.queryByText("Custom")).toBeNull();
  expect(screen.queryByLabelText("extension front")).toBeNull();

  selectOption(select, "named:front");
  expect(onChange).toHaveBeenCalledWith("custom", { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 });
  expect(onChange).toHaveBeenCalledTimes(1);
});

// inline dimensions remain valid when the named-extension library is empty.
test("RobotExtensionControls preserves inline custom extension when no named extensions exist", async () => {
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [] }, hydrated: true });
  const onChange = vi.fn();
  render(
    <RobotExtensionControls
      mode="custom"
      value={{ frontM: 0.3, backM: 0, leftM: 0, rightM: 0 }}
      onChange={onChange}
    />,
  );

  // effects flush inside act; nothing may wipe the value.
  await act(async () => {});
  expect(onChange).not.toHaveBeenCalled();
});

test("RobotExtensionControls preserves custom dimensions absent from a populated extension library", () => {
  useRobotStore.setState({
    config: {
      ...structuredClone(DEFAULT_ROBOT),
      extensions: [{ id: "back", name: "Back intake", extension: { frontM: 0, backM: 0.3, leftM: 0, rightM: 0 } }],
    },
    hydrated: true,
  });
  const onChange = vi.fn();
  render(
    <RobotExtensionControls
      mode="custom"
      value={{ frontM: 0.3, backM: 0, leftM: 0, rightM: 0 }} // doesn't match "Back intake"
      onChange={onChange}
    />,
  );

  expect(screen.getByLabelText("robot extension mode")).toHaveValue("custom");
  expect(screen.getByText("Custom dimensions")).toBeVisible();
  expect(onChange).not.toHaveBeenCalled();
});
