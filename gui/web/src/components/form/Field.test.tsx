import { fireEvent, render, screen } from "@testing-library/react";
import { vi } from "vitest";
import { Field } from "./Field";

test.each(["row", "stack"] as const)("the visible label names its input in %s layout", (layout) => {
  const change = vi.fn();
  render(<Field label="State name" layout={layout} value="Collect" onChange={change} />);
  const input = screen.getByRole("textbox", { name: "State name" });
  expect(screen.getByLabelText("State name")).toBe(input);
  fireEvent.change(input, { target: { value: "Score" } });
  expect(change).toHaveBeenCalledWith("Score");
});

test("an unlabeled row gives the input the full width instead of the label column", () => {
  render(<Field value="Scoring state" inputProps={{ "aria-label": "State name" }} />);
  expect(screen.getByRole("textbox").parentElement).toHaveStyle({ gridTemplateColumns: "minmax(0,1fr)" });
});

test("explicit input IDs are preserved and generated IDs remain unique", () => {
  render(<><Field label="First" value="" /><Field label="Second" value="" />
    <Field label="Third" value="" inputProps={{ id: "third-field" }} /></>);
  expect(screen.getByLabelText("First").id).not.toBe(screen.getByLabelText("Second").id);
  expect(screen.getByLabelText("Third")).toHaveAttribute("id", "third-field");
});

test.each(["row", "stack"] as const)("code fields preserve labels, validation and focus callbacks in %s layout", (layout) => {
  const change = vi.fn(), focus = vi.fn(), blur = vi.fn(), keyDown = vi.fn();
  const { container } = render(<Field label="Robot command" layout={layout} value="scoreCommand" onChange={change}
    syntaxLanguage="java" bad inputProps={{ onFocus: focus, onBlur: blur, onKeyDown: keyDown, "aria-invalid": true }} />);
  const input = screen.getByLabelText("Robot command");
  expect(input.tagName).toBe("INPUT");
  expect(input).toHaveAttribute("aria-invalid", "true");
  expect(container.querySelector("code")?.textContent).toBe("scoreCommand");
  fireEvent.focus(input); fireEvent.keyDown(input, { key: "Enter" });
  fireEvent.change(input, { target: { value: "otherCommand" } }); fireEvent.blur(input);
  expect(change).toHaveBeenCalledWith("otherCommand");
  for (const handler of [focus, blur, keyDown]) expect(handler).toHaveBeenCalledTimes(1);
});

test("ordinary text and numeric fields stay native without code coloring", () => {
  const { container } = render(<><Field label="Name" value="Hopper full" /><Field label="Count" value="4" type="number" /></>);
  expect(screen.getByLabelText("Name")).toHaveValue("Hopper full");
  expect(screen.getByRole("spinbutton", { name: "Count" })).toHaveValue(4);
  expect(container.querySelector(".code-input")).toBeNull();
});
