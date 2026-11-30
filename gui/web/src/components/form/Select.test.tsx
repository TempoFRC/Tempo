import { useState } from "react";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { afterEach, expect, test, vi } from "vitest";
import { Select } from "./Select";
import { Modal } from "../layout/Modal";

const options = [
  { value: "default", label: "Default" },
  { value: "fast", label: "Fast", disabled: true },
  { value: "smooth", label: "Smooth" },
  { value: "precise", label: "Precise" },
  { value: "gentle", label: "Gentle" },
  { value: "custom", label: "Custom" },
];

afterEach(() => { vi.restoreAllMocks(); });

test("a compact selected value preserves rich options and keyboard selection", () => {
  function Example() {
    const [value, setValue] = useState("smooth");
    return <Select aria-label="Speed" value={value} onChange={setValue} options={options}
      renderValue={(option) => option.label}
      renderOption={(option) => <span>{option.label}<span>Velocity details for {option.value}</span></span>} />;
  }
  render(<Example />);
  const trigger = screen.getByRole("combobox", { name: "Speed" });
  expect(trigger).toHaveTextContent(/^Smooth$/);
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  expect(screen.getByRole("option", { name: "Smooth Velocity details for smooth" })).toBeVisible();
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  fireEvent.keyDown(trigger, { key: "Enter" });
  expect(trigger).toHaveTextContent(/^Precise$/);
  expect(screen.queryByRole("listbox")).toBeNull();
});

test("renders a labelled custom popup and commits a pointer selection once", () => {
  const change = vi.fn();
  render(<><label htmlFor="speed">Speed</label><Select id="speed" value="smooth" options={options} onChange={change} /></>);
  const trigger = screen.getByRole("combobox", { name: "Speed" });
  expect(trigger.tagName).toBe("BUTTON");
  expect(trigger).toHaveTextContent("Smooth");
  expect(trigger).toHaveAttribute("aria-expanded", "false");
  fireEvent.click(trigger);
  const list = screen.getByRole("listbox", { name: "Speed" });
  expect(list.parentElement).toBe(document.body);
  expect(trigger).toHaveFocus();
  expect(trigger).toHaveAttribute("aria-controls", list.id);
  const selected = within(list).getByRole("option", { name: "Smooth", selected: true });
  expect(trigger).toHaveAttribute("aria-activedescendant", selected.id);
  fireEvent.mouseDown(selected);
  expect(trigger).toHaveFocus();
  fireEvent.click(within(list).getByRole("option", { name: "Precise" }));
  expect(change).toHaveBeenCalledOnce();
  expect(change).toHaveBeenCalledWith("precise");
  expect(screen.queryByRole("listbox")).toBeNull();
  expect(trigger).toHaveFocus();
});

test("arrow navigation skips disabled options without changing the value until Enter", () => {
  const change = vi.fn(), shortcut = vi.fn();
  render(<div onKeyDown={shortcut}><Select aria-label="Speed" value="default" options={options} onChange={change} /></div>);
  const trigger = screen.getByRole("combobox");
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  expect(trigger).toHaveAttribute("aria-activedescendant", screen.getByRole("option", { name: "Smooth" }).id);
  expect(change).not.toHaveBeenCalled();
  fireEvent.keyDown(trigger, { key: "End" });
  expect(trigger).toHaveAttribute("aria-activedescendant", screen.getByRole("option", { name: "Custom" }).id);
  fireEvent.keyDown(trigger, { key: "Home" });
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  fireEvent.keyDown(trigger, { key: "Enter" });
  expect(change).toHaveBeenCalledOnce();
  expect(change).toHaveBeenCalledWith("smooth");
  expect(shortcut).not.toHaveBeenCalled();
});

test("Escape cancels and Tab dismisses without committing or preventing focus traversal", () => {
  const change = vi.fn();
  render(<Select value="smooth" options={options} onChange={change} />);
  const trigger = screen.getByRole("combobox");
  for (const key of ["Escape", "Tab"]) {
    fireEvent.click(trigger);
    fireEvent.keyDown(trigger, { key: "ArrowDown" });
    const allowed = fireEvent.keyDown(trigger, { key });
    expect(allowed).toBe(key === "Tab");
    expect(screen.queryByRole("listbox")).toBeNull();
  }
  expect(change).not.toHaveBeenCalled();
});

test("typeahead supports prefixes, spaces, repeated initials, and a fresh search after a pause", () => {
  let time = 1000;
  vi.spyOn(Date, "now").mockImplementation(() => time);
  function Example() {
    const [value, setValue] = useState("Default");
    return <Select value={value} onChange={setValue} options={["Default", "Smooth", "Stop", "Stop and wait", "Custom"]} />;
  }
  render(<Example />);
  const trigger = screen.getByRole("combobox");
  fireEvent.keyDown(trigger, { key: "s" });
  expect(trigger).toHaveTextContent("Smooth");
  fireEvent.keyDown(trigger, { key: "s" });
  expect(trigger).toHaveTextContent("Stop");
  time += 700;
  for (const key of "stop a") fireEvent.keyDown(trigger, { key });
  expect(trigger).toHaveTextContent("Stop and wait");
  time += 700;
  fireEvent.keyDown(trigger, { key: " " });
  expect(trigger).toHaveAttribute("aria-expanded", "true");
  fireEvent.keyDown(trigger, { key: "c" });
  expect(trigger).toHaveTextContent("Stop and wait");
  expect(trigger).toHaveAttribute("aria-activedescendant", screen.getByRole("option", { name: "Custom" }).id);
  fireEvent.keyDown(trigger, { key: "Enter" });
  expect(trigger).toHaveTextContent("Custom");
});

test("disabled, empty, and all-disabled lists never emit a selection", () => {
  const change = vi.fn();
  const view = render(<Select value="smooth" options={options} disabled onChange={change} />);
  const trigger = screen.getByRole("combobox");
  fireEvent.click(trigger);
  expect(screen.queryByRole("listbox")).toBeNull();
  view.rerender(<Select value="" options={[]} onChange={change} />);
  expect(trigger).toBeDisabled();
  view.rerender(<Select value="fast" options={options} onChange={change} />);
  fireEvent.click(trigger);
  const disabled = screen.getByRole("option", { name: "Fast" });
  expect(disabled).toHaveAttribute("aria-disabled", "true");
  expect(disabled).toHaveAttribute("aria-selected", "true");
  fireEvent.pointerMove(disabled);
  fireEvent.click(disabled);
  expect(trigger).toHaveAttribute("aria-expanded", "true");
  view.rerender(<Select value="fast" options={options.map((option) => ({ ...option, disabled: true }))} onChange={change} />);
  expect(trigger).not.toHaveAttribute("aria-activedescendant");
  fireEvent.keyDown(trigger, { key: "Enter" });
  expect(change).not.toHaveBeenCalled();
});

test("keeps its controlled value and recovers when an active option disappears", () => {
  const change = vi.fn();
  const view = render(<Select value="smooth" options={options} onChange={change} />);
  const trigger = screen.getByRole("combobox");
  fireEvent.click(trigger);
  fireEvent.click(screen.getByRole("option", { name: "Smooth" }));
  expect(change).not.toHaveBeenCalled();
  fireEvent.click(trigger);
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  view.rerender(<Select value="gentle" options={options.filter((option) => option.value !== "precise")} onChange={change} />);
  expect(trigger).toHaveTextContent("Gentle");
  expect(trigger).toHaveAttribute("aria-activedescendant", screen.getByRole("option", { name: "Gentle" }).id);
  view.rerender(<Select value="gentle" options={options} disabled onChange={change} />);
  expect(screen.queryByRole("listbox")).toBeNull();
});

test("outside clicks, focus changes, and sidebar scrolling dismiss without stealing focus", () => {
  render(<><Select value="smooth" options={options} /><button>Outside</button></>);
  const trigger = screen.getByRole("combobox"), outside = screen.getByRole("button", { name: "Outside" });
  fireEvent.click(trigger);
  expect(fireEvent.mouseDown(screen.getByRole("listbox"))).toBe(true);
  act(() => trigger.blur());
  expect(screen.getByRole("listbox")).toBeVisible();
  fireEvent.mouseUp(screen.getByRole("listbox"));
  expect(trigger).toHaveFocus();
  fireEvent.scroll(screen.getByRole("listbox"));
  expect(screen.getByRole("listbox")).toBeVisible();
  fireEvent.pointerDown(outside);
  expect(screen.queryByRole("listbox")).toBeNull();
  fireEvent.click(trigger);
  act(() => outside.focus());
  expect(outside).toHaveFocus();
  expect(screen.queryByRole("listbox")).toBeNull();
  fireEvent.click(trigger);
  fireEvent.scroll(window);
  expect(screen.queryByRole("listbox")).toBeNull();
});

test("dialog selection does not close the dialog, submit a form, or break its focus trap", () => {
  const close = vi.fn(), submit = vi.fn();
  render(<Modal title="Settings" onClose={close}><form onSubmit={submit}>
    <Select value="smooth" options={options} />
  </form></Modal>);
  const trigger = screen.getByRole("combobox");
  fireEvent.click(trigger);
  fireEvent.click(screen.getByRole("option", { name: "Precise" }));
  expect(close).not.toHaveBeenCalled();
  expect(submit).not.toHaveBeenCalled();
  expect(trigger).toHaveFocus();
  fireEvent.keyDown(trigger, { key: "Enter" });
  fireEvent.keyDown(trigger, { key: "Escape" });
  expect(close).not.toHaveBeenCalled();
  fireEvent.keyDown(trigger, { key: "Tab" });
  expect(screen.getByRole("button", { name: "Close" })).toHaveFocus();
  fireEvent.keyDown(trigger, { key: "Escape" });
  expect(close).toHaveBeenCalledOnce();
});

test("places the menu above near the bottom edge and clamps it to the viewport", () => {
  vi.spyOn(HTMLElement.prototype, "scrollHeight", "get").mockReturnValue(240);
  render(<Select value="smooth" options={options} />);
  const trigger = screen.getByRole("combobox");
  let rect = new DOMRect(window.innerWidth - 60, window.innerHeight - 50, 150, 30);
  vi.spyOn(trigger, "getBoundingClientRect").mockImplementation(() => rect);
  fireEvent.click(trigger);
  const menu = screen.getByRole("listbox");
  expect(parseFloat(menu.style.left) + parseFloat(menu.style.width)).toBeLessThanOrEqual(window.innerWidth - 8);
  expect(parseFloat(menu.style.top)).toBe(rect.top - 4 - 242);
  rect = new DOMRect(0, 10, 200, 30);
  fireEvent.resize(window);
  expect(menu.style.left).toBe("8px");
  expect(menu.style.top).toBe("44px");
  expect(menu.style.width).toBe("200px");
});

test("scrolls the active option into view without scrolling the editor", () => {
  render(<Select value="default" options={options} />);
  const trigger = screen.getByRole("combobox");
  fireEvent.click(trigger);
  const menu = screen.getByRole("listbox"), last = screen.getByRole("option", { name: "Custom" });
  vi.spyOn(menu, "clientHeight", "get").mockReturnValue(100);
  vi.spyOn(last, "offsetTop", "get").mockReturnValue(200);
  vi.spyOn(last, "offsetHeight", "get").mockReturnValue(32);
  fireEvent.keyDown(trigger, { key: "End" });
  expect(menu.scrollTop).toBe(132);
  fireEvent.keyDown(trigger, { key: "Home" });
  expect(menu.scrollTop).toBe(0);
});
