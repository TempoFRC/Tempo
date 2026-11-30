import { fireEvent, render, screen } from "@testing-library/react";
import { expect, it, vi } from "vitest";
import { ProjectCard } from "./ProjectCard";

it("provides a native open button separate from the menu button", () => {
  const open = vi.fn(), menu = vi.fn();
  render(<ProjectCard name="Depot run" meta="3 waypoints" thumbnail={<span>Field preview</span>} onOpen={open} onMenu={menu} />);
  const openButton = screen.getByRole("button", { name: "Open Depot run" });
  expect(openButton).toHaveAttribute("type", "button");
  expect(openButton.querySelector("button")).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: /^More for / }));
  expect(menu).toHaveBeenCalledOnce();
  expect(open).not.toHaveBeenCalled();
  fireEvent.click(screen.getByText("Field preview"));
  expect(open).toHaveBeenCalledOnce();
});
