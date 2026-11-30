import { fireEvent, render, screen } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { Tabs } from "./Tabs";

test("tabs mark the current value and report a pick", () => {
  const onChange = vi.fn();
  render(<Tabs tabs={["Field", { value: "code", label: "Code" }]} value="code" onChange={onChange} />);
  expect(screen.getByRole("tab", { name: "Field" })).toHaveAttribute("aria-selected", "false");
  expect(screen.getByRole("tab", { name: "Code" })).toHaveAttribute("aria-selected", "true");
  fireEvent.click(screen.getByRole("tab", { name: "Field" }));
  expect(onChange).toHaveBeenCalledWith("Field");
});

test("only the selected tab is a tab stop and the arrow keys move the selection", () => {
  const onChange = vi.fn();
  render(<Tabs tabs={["Field", "Code", "Notes"]} value="Code" onChange={onChange} />);
  expect(screen.getAllByRole("tab").map((tab) => tab.tabIndex)).toEqual([-1, 0, -1]);
  const list = screen.getByRole("tablist");
  fireEvent.keyDown(list, { key: "ArrowRight" });
  expect(onChange).toHaveBeenLastCalledWith("Notes");
  expect(screen.getByRole("tab", { name: "Notes" })).toHaveFocus();
  fireEvent.keyDown(list, { key: "ArrowLeft" });
  expect(onChange).toHaveBeenLastCalledWith("Field");
  fireEvent.keyDown(list, { key: "End" });
  expect(onChange).toHaveBeenLastCalledWith("Notes");
  fireEvent.keyDown(list, { key: "Home" });
  expect(onChange).toHaveBeenLastCalledWith("Field");
});

test("tabs without a change handler still render as a tablist", () => {
  render(<Tabs tabs={["One", "Two"]} value="One" />);
  fireEvent.click(screen.getByRole("tab", { name: "Two" }));
  expect(screen.getByRole("tablist")).toContainElement(screen.getByRole("tab", { name: "Two" }));
});

test("with an id base, each tab names the panel it controls", () => {
  render(<Tabs tabs={["general", "keys"]} value="general" idBase="prefs" ariaLabel="Settings sections" />);
  expect(screen.getByRole("tablist", { name: "Settings sections" })).toBeInTheDocument();
  const tab = screen.getByRole("tab", { name: "keys" });
  expect(tab).toHaveAttribute("id", "prefs-tab-keys");
  expect(tab).toHaveAttribute("aria-controls", "prefs-panel-keys");
});

test("without an id base, tabs carry no panel link", () => {
  render(<Tabs tabs={["One", "Two"]} value="One" />);
  expect(screen.getByRole("tab", { name: "One" })).not.toHaveAttribute("aria-controls");
});
