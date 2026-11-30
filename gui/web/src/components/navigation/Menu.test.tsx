import { fireEvent, render, screen } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { Menu } from "./Menu";

test("the overflow menu opens from its trigger, runs the picked item and closes", () => {
  const rename = vi.fn(), remove = vi.fn();
  render(<Menu items={[{ label: "Rename", onClick: rename }, { label: "Delete", onClick: remove, danger: true }]} />);
  expect(screen.queryByRole("menu")).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "more actions" }));
  expect(screen.getAllByRole("menuitem").map((item) => item.textContent)).toEqual(["Rename", "Delete"]);
  fireEvent.click(screen.getByRole("menuitem", { name: "Delete" }));
  expect(remove).toHaveBeenCalledOnce();
  expect(rename).not.toHaveBeenCalled();
  expect(screen.queryByRole("menu")).toBeNull();
});

test("Escape and a press outside close it without picking", () => {
  const rename = vi.fn();
  render(<><Menu items={[{ label: "Rename", onClick: rename }]} /><button>Elsewhere</button></>);
  const trigger = screen.getByRole("button", { name: "more actions" });
  fireEvent.click(trigger);
  fireEvent.keyDown(window, { key: "Escape" });
  expect(screen.queryByRole("menu")).toBeNull();
  expect(trigger).toHaveFocus();
  fireEvent.click(trigger);
  fireEvent.pointerDown(screen.getByRole("button", { name: "Elsewhere" }));
  expect(screen.queryByRole("menu")).toBeNull();
  expect(rename).not.toHaveBeenCalled();
});

test("the trigger announces the menu, which takes focus and walks with the arrow keys", () => {
  render(<Menu items={[{ label: "Rename", onClick: () => {} }, { label: "Duplicate", onClick: () => {}, disabled: true },
    { label: "Delete", onClick: () => {} }]} />);
  const trigger = screen.getByRole("button", { name: "more actions" });
  expect(trigger).toHaveAttribute("aria-haspopup", "menu");
  expect(trigger).toHaveAttribute("aria-expanded", "false");
  fireEvent.click(trigger);
  expect(trigger).toHaveAttribute("aria-expanded", "true");
  const item = (name: string) => screen.getByRole("menuitem", { name });
  expect(item("Rename")).toHaveFocus();
  fireEvent.keyDown(item("Rename"), { key: "ArrowDown" });
  expect(item("Delete")).toHaveFocus();
  fireEvent.keyDown(item("Delete"), { key: "ArrowDown" });
  expect(item("Rename")).toHaveFocus();
  fireEvent.keyDown(item("Rename"), { key: "ArrowUp" });
  expect(item("Delete")).toHaveFocus();
  fireEvent.keyDown(item("Delete"), { key: "Home" });
  expect(item("Rename")).toHaveFocus();
  fireEvent.keyDown(item("Rename"), { key: "End" });
  expect(item("Delete")).toHaveFocus();
});

test("picking an item returns focus to the trigger", () => {
  render(<Menu items={[{ label: "Rename", onClick: () => {} }]} />);
  const trigger = screen.getByRole("button", { name: "more actions" });
  fireEvent.click(trigger);
  fireEvent.click(screen.getByRole("menuitem", { name: "Rename" }));
  expect(trigger).toHaveFocus();
});

test("items with the same label stay separate rows", () => {
  const first = vi.fn(), second = vi.fn();
  render(<Menu items={[{ label: "Export", onClick: first }, { label: "Export", onClick: second }]} />);
  fireEvent.click(screen.getByRole("button", { name: "more actions" }));
  fireEvent.click(screen.getAllByRole("menuitem", { name: "Export" })[1]);
  expect(second).toHaveBeenCalledOnce();
  expect(first).not.toHaveBeenCalled();
});

test("a disabled item cannot be picked", () => {
  const archive = vi.fn();
  render(<Menu items={[{ label: "Archive", onClick: archive, disabled: true }]} />);
  fireEvent.click(screen.getByRole("button", { name: "more actions" }));
  const item = screen.getByRole("menuitem", { name: "Archive" });
  expect(item).toBeDisabled();
  fireEvent.click(item);
  expect(archive).not.toHaveBeenCalled();
});

test("an item's hint shows under its label and is read as its description, not its name", () => {
  render(<Menu items={[{ label: "Custom spot", hint: "Beside the last spot", onClick: () => {} }, { label: "Rename", onClick: () => {} }]} />);
  fireEvent.click(screen.getByRole("button", { name: "more actions" }));
  const item = screen.getByRole("menuitem", { name: "Custom spot" });
  expect(item).toHaveTextContent("Custom spotBeside the last spot");
  expect(item).toHaveAccessibleDescription("Beside the last spot");
  expect(screen.getByRole("menuitem", { name: "Rename" })).not.toHaveAttribute("aria-describedby");
});

test("a custom trigger receives the open state and the toggle", () => {
  render(<Menu items={[{ label: "Rename", onClick: () => {} }]}
    trigger={(open, toggle) => <button aria-expanded={open} onClick={toggle}>Actions</button>} />);
  const trigger = screen.getByRole("button", { name: "Actions" });
  expect(trigger).toHaveAttribute("aria-expanded", "false");
  fireEvent.click(trigger);
  expect(trigger).toHaveAttribute("aria-expanded", "true");
  expect(screen.getByRole("menu")).toBeInTheDocument();
});
