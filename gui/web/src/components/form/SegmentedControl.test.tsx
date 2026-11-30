import { useState } from "react";
import { fireEvent, render, screen } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { SegmentedControl } from "./SegmentedControl";
import { ALLIANCE_OPTIONS } from "../../features/autos/labels";

test("the button group is a 4px hairline box that does not clip keyboard focus", () => {
  render(<SegmentedControl ariaLabel="Units" options={["in", "m"]} value="in" />);
  const group = screen.getByRole("radiogroup", { name: "Units" });
  expect(group).toHaveStyle({ border: "1px solid var(--tempo-line)", borderRadius: "var(--radius-md)", padding: "2px", width: "fit-content" });
  expect(group.style.overflow).not.toBe("hidden");
});

test("compact controls keep the same labels, type size, and selection behavior", () => {
  const onChange = vi.fn();
  render(<SegmentedControl size="sm" ariaLabel="Curve" options={["smooth", "straight"]} value="smooth" onChange={onChange} />);
  const button = screen.getByRole("radio", { name: "straight" });
  expect(button).toHaveStyle({ padding: "2px 6px", fontSize: "var(--fs-small)" });
  fireEvent.click(button);
  expect(onChange).toHaveBeenCalledWith("straight");
  expect(screen.getByRole("radiogroup")).toHaveStyle({ border: "1px solid var(--tempo-line)" });
});

test("disabled choices cannot change the selected value", () => {
  const onChange = vi.fn();
  render(<SegmentedControl options={[{ value: "avoid", label: "Avoid" }, { value: "keep", label: "Keep in", disabled: true }]}
    value="avoid" onChange={onChange} />);
  const keep = screen.getByRole("radio", { name: "Keep in" });
  expect(keep).toBeDisabled();
  fireEvent.click(keep);
  expect(onChange).not.toHaveBeenCalled();
  expect(screen.getByRole("radio", { name: "Avoid" })).toHaveAttribute("aria-checked", "true");
});

test.each([["blue", "Blue", "#1f2168"], ["red", "Red", "#692325"]])("the selected %s alliance uses its own color", (value, label, color) => {
  render(<SegmentedControl ariaLabel="Alliance" options={ALLIANCE_OPTIONS} value={value} />);
  const button = screen.getByRole("radio", { name: label });
  expect(button).toHaveAttribute("aria-checked", "true");
  expect(button).toHaveStyle({ background: color, color: "var(--tempo-white)" });
  fireEvent.mouseEnter(button);
  expect(button).toHaveStyle({ background: color });
});

test("changing alliance updates its selected color and reports the unchanged value", () => {
  const onChange = vi.fn();
  const view = render(<SegmentedControl options={ALLIANCE_OPTIONS} value="blue" onChange={onChange} />);
  fireEvent.click(screen.getByRole("radio", { name: "Red" }));
  expect(onChange).toHaveBeenCalledOnce();
  expect(onChange).toHaveBeenCalledWith("red");
  view.rerender(<SegmentedControl options={ALLIANCE_OPTIONS} value="red" onChange={onChange} />);
  expect(screen.getByRole("radio", { name: "Red" })).toHaveStyle({ background: "#692325" });
  expect(screen.getByRole("radio", { name: "Blue" })).toHaveAttribute("aria-checked", "false");
  view.rerender(<SegmentedControl options={ALLIANCE_OPTIONS} value="neutral" onChange={onChange} />);
  expect(screen.getByRole("radio", { name: "Neutral" })).toHaveStyle({ background: "var(--tempo-panel-3)", color: "var(--tempo-white)" });
});

test("the selected option takes the hover surface and full text, and the group keeps its layout overrides", () => {
  render(<SegmentedControl options={["List", "Code"]} value="Code" style={{ flexWrap: "nowrap", flex: "0 0 auto" }} />);
  expect(screen.getByRole("radio", { name: "Code" })).toHaveStyle({ background: "var(--tempo-panel-3)", color: "var(--tempo-white)" });
  expect(screen.getByRole("radio", { name: "List" })).toHaveStyle({ color: "var(--tempo-muted)" });
  expect(screen.getByRole("radiogroup")).toHaveStyle({ flexWrap: "nowrap", flex: "0 0 auto" });
});

function Controlled({ initial, options, onKey }: { initial: string; options: Parameters<typeof SegmentedControl>[0]["options"]; onKey?: () => void }) {
  const [value, setValue] = useState(initial);
  return <div onKeyDown={onKey}><SegmentedControl ariaLabel="Mode" options={options} value={value} onChange={setValue} /></div>;
}

test("the group is one tab stop on the checked option", () => {
  render(<Controlled initial="b" options={["a", "b", "c"]} />);
  expect(screen.getAllByRole("radio").map((radio) => radio.getAttribute("tabindex"))).toEqual(["-1", "0", "-1"]);
});

test("with nothing checked the first enabled option is the tab stop", () => {
  render(<SegmentedControl ariaLabel="Mode" value="" options={[{ value: "a", label: "a", disabled: true }, "b", "c"]} />);
  expect(screen.getAllByRole("radio").map((radio) => radio.getAttribute("tabindex"))).toEqual(["-1", "0", "-1"]);
});

test("arrow keys check the next or previous enabled option, skip disabled ones and wrap; Home and End go to the ends", () => {
  const page = vi.fn();
  render(<Controlled initial="a" onKey={page} options={["a", { value: "b", label: "b", disabled: true }, "c", "d"]} />);
  const radio = (name: string) => screen.getByRole("radio", { name });
  radio("a").focus();
  fireEvent.keyDown(radio("a"), { key: "ArrowRight" });
  expect(radio("c")).toHaveFocus();
  expect(radio("c")).toHaveAttribute("aria-checked", "true");
  expect(radio("c")).toHaveAttribute("tabindex", "0");
  expect(radio("a")).toHaveAttribute("tabindex", "-1");
  fireEvent.keyDown(radio("c"), { key: "ArrowUp" });
  expect(radio("a")).toHaveFocus();
  fireEvent.keyDown(radio("a"), { key: "ArrowLeft" });
  expect(radio("d")).toHaveFocus();
  expect(radio("d")).toHaveAttribute("aria-checked", "true");
  fireEvent.keyDown(radio("d"), { key: "Home" });
  expect(radio("a")).toHaveAttribute("aria-checked", "true");
  fireEvent.keyDown(radio("a"), { key: "End" });
  expect(radio("d")).toHaveAttribute("aria-checked", "true");
  fireEvent.keyDown(radio("d"), { key: "ArrowDown" });
  expect(radio("a")).toHaveFocus();
  // the group's keys stay in the group; others reach the page.
  expect(page).not.toHaveBeenCalled();
  fireEvent.keyDown(radio("a"), { key: "Delete" });
  expect(page).toHaveBeenCalledOnce();
});

test("an arrow key moves from the option it was pressed on", () => {
  render(<Controlled initial="a" options={["a", "b", "c"]} />);
  fireEvent.keyDown(screen.getByRole("radio", { name: "c" }), { key: "ArrowRight" });
  expect(screen.getByRole("radio", { name: "a" })).toHaveAttribute("aria-checked", "true");
  expect(screen.getByRole("radio", { name: "a" })).toHaveFocus();
  fireEvent.keyDown(screen.getByRole("radio", { name: "b" }), { key: "ArrowLeft" });
  expect(screen.getByRole("radio", { name: "a" })).toHaveAttribute("aria-checked", "true");
});

test("modified arrow, Home and End presses pass through for shortcuts", () => {
  const page = vi.fn();
  render(<Controlled initial="a" onKey={page} options={["a", "b", "c"]} />);
  const a = screen.getByRole("radio", { name: "a" });
  a.focus();
  for (const modifier of [{ ctrlKey: true }, { metaKey: true }, { altKey: true }, { shiftKey: true }]) {
    for (const key of ["ArrowRight", "ArrowLeft", "ArrowDown", "Home", "End"]) fireEvent.keyDown(a, { key, ...modifier });
  }
  expect(a).toHaveAttribute("aria-checked", "true");
  expect(a).toHaveFocus();
  expect(page).toHaveBeenCalledTimes(20);
});
