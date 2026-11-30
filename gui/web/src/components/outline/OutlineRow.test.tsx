import { fireEvent, render, screen, within } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { OutlineRow } from "./OutlineRow";

test.each([{ y: 4, position: "before" }, { y: 28, position: "after" }])("native outline drops retain $position positioning", ({ y, position }) => {
  const onDragStart = vi.fn();
  const onDrop = vi.fn();
  render(<OutlineRow label="Drive" ariaLabel="Drive" drag={{ onDragStart, onDrop }} />);
  const row = screen.getByRole("option", { name: "Drive" });
  const grip = screen.getByLabelText("drag to reorder");
  row.getBoundingClientRect = () => new DOMRect(0, 0, 200, 32);
  expect(grip).toHaveAttribute("draggable", "true");
  const dataTransfer = { setData: vi.fn(), getData: vi.fn() };
  fireEvent.dragStart(grip, { dataTransfer });
  expect(onDragStart).toHaveBeenCalledOnce();
  fireEvent.dragOver(row, { dataTransfer, clientY: y });
  const drop = new MouseEvent("drop", { bubbles: true, cancelable: true, clientY: y });
  Object.defineProperty(drop, "dataTransfer", { value: dataTransfer });
  fireEvent(row, drop);
  expect(onDrop).toHaveBeenCalledWith(expect.objectContaining({ dataTransfer }), position);
});

test("pointer grips expose their own focus and do not select the row", () => {
  const onSelect = vi.fn();
  const onPointerDown = vi.fn();
  const onKeyDown = vi.fn();
  render(<OutlineRow label="Leg 1" ariaLabel="Leg 1" onSelect={onSelect}
    reorder={{ onPointerDown, onKeyDown, dragging: true, dropPosition: "after" }} />);
  const grip = screen.getByRole("button", { name: "Reorder Leg 1" });
  const row = screen.getByRole("option", { name: "Leg 1" });
  expect(grip).not.toHaveAttribute("draggable", "true");
  expect(row).toHaveAttribute("data-dragging", "true");
  expect(row).toHaveAttribute("data-drop-position", "after");
  fireEvent.pointerDown(grip);
  fireEvent.keyDown(grip, { key: "Enter" });
  fireEvent.click(grip);
  expect(onPointerDown).toHaveBeenCalledOnce();
  expect(onKeyDown).toHaveBeenCalledOnce();
  expect(onSelect).not.toHaveBeenCalled();
  fireEvent.keyDown(row, { key: "Enter" });
  expect(onSelect).toHaveBeenCalledOnce();
});

test.each([
  { prop: "dim", check: (row: HTMLElement) => expect(row).toHaveAttribute("data-dim", "true") },
  { prop: "hot", check: (row: HTMLElement) => expect(row).toHaveAttribute("data-hot", "true") },
  { prop: "selected", check: (row: HTMLElement) => expect(row).toHaveAttribute("aria-selected", "true") },
  { prop: "issue", check: (row: HTMLElement) => expect(within(row).getByRole("img", { name: "has an issue" })).toBeInTheDocument() },
  { prop: "missing", check: (row: HTMLElement) => expect(within(row).getByText("Drive").closest(".orow__label")).toHaveClass("orow__label--missing") },
])("$prop marks the row", ({ prop, check }) => {
  render(<OutlineRow label="Drive" ariaLabel="Drive" {...{ [prop]: true }} />);
  check(screen.getByRole("option", { name: "Drive" }));
});

test("a plain row carries none of the state markers", () => {
  render(<OutlineRow label="Drive" ariaLabel="Drive" index={3} sub="2 steps" meta="1.5 s" />);
  const row = screen.getByRole("option", { name: "Drive" });
  for (const marker of ["data-dim", "data-hot", "data-dragging", "data-drop-position"]) expect(row).not.toHaveAttribute(marker);
  expect(row).toHaveAttribute("aria-selected", "false");
  expect(within(row).queryByRole("img")).toBeNull();
  expect(within(row).getByText("3")).toHaveClass("orow__badge");
  expect(within(row).getByText("1.5 s")).not.toHaveClass("orow__meta--yields");
});

test("a readout yields to row actions", () => {
  render(<OutlineRow label="Drive" ariaLabel="Drive" meta="1.5 s" actions={<button>Delete</button>} />);
  expect(screen.getByText("1.5 s")).toHaveClass("orow__meta--yields");
});

test("selection reports the shift key from the pointer and the keyboard", () => {
  const onSelect = vi.fn();
  render(<OutlineRow label="Drive" ariaLabel="Drive" onSelect={onSelect} />);
  const row = screen.getByRole("option", { name: "Drive" });
  fireEvent.click(row, { shiftKey: true });
  fireEvent.keyDown(row, { key: "Enter", shiftKey: true });
  fireEvent.click(row);
  expect(onSelect.mock.calls).toEqual([[{ shift: true }], [{ shift: true }], [{ shift: false }]]);
});

test("a row taken out of the tab order takes its grip with it", () => {
  const reorder = { onPointerDown: vi.fn(), onKeyDown: vi.fn() };
  const view = render(<OutlineRow label="Leg 1" ariaLabel="Leg 1" reorder={reorder} tabIndex={-1} />);
  expect(screen.getByRole("option", { name: "Leg 1" })).toHaveAttribute("tabindex", "-1");
  expect(screen.getByRole("button", { name: "Reorder Leg 1" })).toHaveAttribute("tabindex", "-1");
  view.rerender(<OutlineRow label="Leg 1" ariaLabel="Leg 1" reorder={reorder} />);
  expect(screen.getByRole("option", { name: "Leg 1" })).toHaveAttribute("tabindex", "0");
  expect(screen.getByRole("button", { name: "Reorder Leg 1" })).not.toHaveAttribute("tabindex");
});

test("space selects the row and the pointer reports hover both ways", () => {
  const onSelect = vi.fn(), onHover = vi.fn();
  render(<OutlineRow label="Drive" ariaLabel="Drive" onSelect={onSelect} onHover={onHover} />);
  const row = screen.getByRole("option", { name: "Drive" });
  fireEvent.keyDown(row, { key: " " });
  expect(onSelect).toHaveBeenCalledOnce();
  fireEvent.mouseEnter(row);
  fireEvent.mouseLeave(row);
  expect(onHover.mock.calls).toEqual([[true], [false]]);
});

test("names the issue on the dot when the issue is given as text", () => {
  render(<OutlineRow label="Drive" ariaLabel="Drive" issue="Path is missing" />);
  const dot = screen.getByRole("img", { name: "Path is missing" });
  expect(dot).toHaveAttribute("title", "Path is missing");
});
