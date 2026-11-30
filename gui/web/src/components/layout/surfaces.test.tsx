import { vi } from "vitest";
import { render, screen, fireEvent } from "@testing-library/react";
import { Tabs } from "../navigation/Tabs";
import { Modal } from "./Modal";
import { ProjectCard } from "./ProjectCard";

test("Tabs reports the chosen tab", () => {
  const fn = vi.fn();
  render(<Tabs tabs={[{ value: "a", label: "Alpha" }, { value: "b", label: "Beta" }]} value="a" onChange={fn} />);
  fireEvent.click(screen.getByText("Beta"));
  expect(fn).toHaveBeenCalledWith("b");
});

test("Modal renders when open and hides when closed", () => {
  const { rerender } = render(<Modal open title="Hello">body</Modal>);
  expect(screen.getByRole("dialog")).toBeInTheDocument();
  rerender(<Modal open={false} title="Hello">body</Modal>);
  expect(screen.queryByRole("dialog")).toBeNull();
});

test("Modal scrim click calls onClose", () => {
  const fn = vi.fn();
  render(<Modal open title="X" onClose={fn}>b</Modal>);
  fireEvent.click(screen.getByRole("dialog").parentElement!);
  expect(fn).toHaveBeenCalled();
});

test("ProjectCard fires onOpen and onMenu independently", () => {
  const open = vi.fn(), menu = vi.fn();
  render(<ProjectCard name="Depot Run" meta="3 waypoints" onOpen={open} onMenu={menu} />);
  fireEvent.click(screen.getByLabelText(/^More for /));
  expect(menu).toHaveBeenCalled();
  expect(open).not.toHaveBeenCalled();
  fireEvent.click(screen.getByText("Depot Run"));
  expect(open).toHaveBeenCalled();
});
