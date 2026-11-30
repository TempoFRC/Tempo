import { useState } from "react";
import { fireEvent, render, screen } from "@testing-library/react";
import { Switch } from "./Switch";

function Labelled({ initial = false, disabled = false }: { initial?: boolean; disabled?: boolean }) {
  const [on, setOn] = useState(initial);
  return <div>
    <span id="label">Show Learn button</span>
    <p id="help">Learn opens the lessons.</p>
    <Switch checked={on} onChange={setOn} labelledBy="label" describedBy="help" disabled={disabled} />
  </div>;
}

test("is a switch named and described by the row around it", () => {
  render(<Labelled />);
  const control = screen.getByRole("switch", { name: "Show Learn button" });
  expect(control).toHaveAccessibleDescription("Learn opens the lessons.");
  expect(control).toHaveAttribute("aria-checked", "false");
});

test("a click flips it, and it stays a plain button so Enter and Space press it", () => {
  render(<Labelled />);
  const control = screen.getByRole("switch", { name: "Show Learn button" });
  fireEvent.click(control);
  expect(control).toBeChecked();
  fireEvent.click(control);
  expect(control).not.toBeChecked();
  expect(control.tagName).toBe("BUTTON");
  expect(control).toHaveAttribute("type", "button");
});

test("a disabled switch does not change", () => {
  render(<Labelled initial disabled />);
  const control = screen.getByRole("switch", { name: "Show Learn button" });
  expect(control).toBeDisabled();
  fireEvent.click(control);
  expect(control).toBeChecked();
});
