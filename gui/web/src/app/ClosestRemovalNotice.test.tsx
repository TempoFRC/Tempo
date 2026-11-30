import { beforeEach, expect, test } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { ClosestRemovalNotice } from "./ClosestRemovalNotice";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { dismissClosestRemovals, noteClosestRemoval, useClosestRemovalStore } from "../workspace/closestRemoval";

beforeEach(dismissClosestRemovals);

test("shows nothing when the load took nothing out", () => {
  const { container } = render(<ClosestRemovalNotice />);
  expect(container).toBeEmptyDOMElement();
});

test("names what the load took out until it is dismissed, and stays dismissed", () => {
  noteClosestRemoval({ kind: "spotSet", id: "shots", name: "Shooting spots" });
  noteClosestRemoval({ kind: "auto", id: "a", name: "Two Piece", steps: 1 });
  noteClosestRemoval({ kind: "path", id: "p", name: "Score Left", waypoints: [3] });
  const { rerender } = render(<ClosestRemovalNotice />);
  expect(screen.getByRole("status", { name: "Closest spot items removed" })).toHaveTextContent(
    "Closest spot was removed from Tempo. This project's closest spot items were taken out: auto \"Two Piece\": 1 closest spot step; "
    + "path \"Score Left\": waypoint 3 now ends at its own pose; spot set \"Shooting spots\".");
  fireEvent.click(screen.getByRole("button", { name: "Dismiss" }));
  expect(screen.queryByRole("status")).toBeNull();
  expect(useClosestRemovalStore.getState().removals).toEqual([]);
  rerender(<ClosestRemovalNotice />);
  expect(screen.queryByRole("status")).toBeNull();
});

test("a second load of the same item replaces its entry", () => {
  noteClosestRemoval({ kind: "auto", id: "a", name: "Two Piece", steps: 1 });
  noteClosestRemoval({ kind: "auto", id: "a", name: "Two Piece", steps: 2 });
  render(<ClosestRemovalNotice />);
  expect(screen.getByRole("status")).toHaveTextContent("taken out: auto \"Two Piece\": 2 closest spot steps.");
});

test("names the step that leads a group now by its path, and by its kind once the path is gone", () => {
  useProjectStore.setState({ paths: { "score-left": { id: "score-left", name: "Score Left" } as PathProject } });
  noteClosestRemoval({ kind: "auto", id: "a", name: "Two Piece", steps: 1, leaders: [{ kind: "composer", ref: "score-left" }] });
  const { rerender } = render(<ClosestRemovalNotice />);
  expect(screen.getByRole("status")).toHaveTextContent(
    "auto \"Two Piece\": 1 closest spot step; a group led by a closest spot step now ends when Drive Score Left finishes.");
  act(() => useProjectStore.setState({ paths: {} }));
  rerender(<ClosestRemovalNotice />);
  expect(screen.getByRole("status")).toHaveTextContent("now ends when a path drive finishes.");
});
