import { fireEvent, render, screen } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { AddButton, EmptyState } from "./AddButton";

test("the add button names its action and forwards the click", () => {
  const onClick = vi.fn();
  render(<AddButton onClick={onClick} title="Add a waypoint">Add waypoint</AddButton>);
  const button = screen.getByRole("button", { name: "Add waypoint" });
  expect(button).toHaveAttribute("title", "Add a waypoint");
  expect(button).not.toHaveClass("oadd--inline");
  fireEvent.click(button);
  expect(onClick).toHaveBeenCalledOnce();
});

test("an inline add button takes the group variant", () => {
  render(<AddButton inline>Add here</AddButton>);
  expect(screen.getByRole("button", { name: "Add here" })).toHaveClass("oadd--inline");
});

test("the empty state announces its title, carries the hint and offers an action", () => {
  render(<EmptyState title="No waypoints yet" hint="Click the field to start." action={<button>Import</button>} />);
  expect(screen.getByRole("status")).toHaveTextContent("No waypoints yet");
  expect(screen.getByRole("note")).toHaveAccessibleName("Click the field to start.");
  expect(screen.getByRole("button", { name: "Import" })).toBeVisible();
});
