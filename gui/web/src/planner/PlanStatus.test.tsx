import { fireEvent, render, screen } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { PlanStatus } from "./PlanStatus";

const ready = { stale: false, unrouted: false, hasPack: true, onReplan: vi.fn(), onChoosePack: vi.fn() };

test("a current routed preview has no notice", () => {
  render(<PlanStatus {...ready} />);
  expect(screen.queryByTestId("plan-status")).toBeNull();
});

test("a pending update replaces stale and failure notices without a retry button", () => {
  render(<PlanStatus {...ready} planning stale unrouted blockedReason="old failure" />);
  expect(screen.getByRole("status")).toHaveTextContent("Updating preview");
  expect(screen.getByRole("status")).toHaveAttribute("aria-busy", "true");
  expect(screen.queryByRole("button")).toBeNull();
});

test("a stale preview has a separate update action and a focused explanation", () => {
  const update = vi.fn();
  render(<PlanStatus {...ready} stale onReplan={update} />);
  expect(screen.getByRole("status")).toHaveTextContent("Preview needs updating");
  expect(screen.getByRole("note")).toHaveAttribute("title", expect.stringContaining("path changed"));
  fireEvent.click(screen.getByRole("button", { name: "Update" }));
  expect(update).toHaveBeenCalledTimes(1);
});

test("an unrouted preview names the missing obstacle checks and retains the exact diagnostic", () => {
  const retry = vi.fn();
  render(<PlanStatus {...ready} unrouted unroutedReason="Waypoint 2 is inside the hub" onReplan={retry} />);
  expect(screen.getByRole("status")).toHaveTextContent("Preview ignores obstacles");
  expect(screen.getByRole("note")).toHaveAttribute("title", expect.stringContaining("Waypoint 2 is inside the hub"));
  fireEvent.click(screen.getByRole("button", { name: "Try again" }));
  expect(retry).toHaveBeenCalledTimes(1);
});

test("a missing pack offers pack selection instead of retrying without obstacles", () => {
  const choose = vi.fn();
  const retry = vi.fn();
  render(<PlanStatus {...ready} hasPack={false} unrouted onChoosePack={choose} onReplan={retry} />);
  expect(screen.getByRole("status")).toHaveTextContent("No game pack selected");
  fireEvent.click(screen.getByRole("button", { name: "Choose game pack" }));
  expect(choose).toHaveBeenCalledTimes(1);
  expect(retry).not.toHaveBeenCalled();
});

test("a failed required crossing takes precedence over a stale or unrouted preview", () => {
  render(<PlanStatus {...ready} stale unrouted blockedReason="Required terrain target is blocked" />);
  expect(screen.getByRole("status")).toHaveTextContent("Unable to plan route");
  // the reason is text in the pill, with no "?" to open for it.
  expect(screen.getByText("Required terrain target is blocked")).toHaveClass("plan-status__reason");
  expect(screen.queryByRole("note")).toBeNull();
  expect(screen.getByRole("button", { name: "Try again" })).toBeEnabled();
});


test("a certified planning exception names its waypoint without blocking playback", () => {
  const warning = "Leg 2: turning in a narrow spot was needed to reach the required heading; the swept footprint is clear.";
  const { rerender } = render(<PlanStatus {...ready} warnings={[warning]} />);
  expect(screen.getByRole("status")).toHaveTextContent("Waypoint 2: turning in a narrow spot was needed to reach the required heading; the swept footprint is clear.");
  expect(screen.getByRole("status")).toHaveAttribute("data-state", "warning");
  expect(screen.queryByRole("button")).toBeNull();
  rerender(<PlanStatus {...ready} planning warnings={[warning]} />);
  expect(screen.getByRole("status")).toHaveTextContent("Updating preview");
  expect(screen.getByRole("status")).not.toHaveTextContent(warning);
  rerender(<PlanStatus {...ready} warnings={[]} />);
  expect(screen.queryByRole("status")).toBeNull();
});

test("a no-route reason names its waypoints, unrouted or blocked", () => {
  const reason = "no route: legs 2-3 cannot be connected with this robot footprint; check target positions and obstacle clearance";
  const { rerender } = render(<PlanStatus {...ready} unrouted unroutedReason={reason} />);
  const hint = () => screen.getByRole("note").getAttribute("aria-label") ?? "";
  expect(hint()).toContain("no route: Waypoints 2-3 cannot be connected");
  expect(hint()).not.toMatch(/\blegs?\b/);
  // blocked, the pill's label says there is no route, so the printed reason drops the core's own "no route:".
  rerender(<PlanStatus {...ready} blockedReason={reason} />);
  expect(screen.getByRole("status")).toHaveTextContent("Unable to plan routeWaypoints 2-3 cannot be connected with this robot footprint; check target positions and obstacle clearanceTry again");
  rerender(<PlanStatus {...ready} blockedReason={`Score: ${reason}`} />);
  expect(screen.getByRole("status")).toHaveTextContent("Score: Waypoints 2-3 cannot be connected");
  expect(screen.getByRole("status")).not.toHaveTextContent(/no route:|\blegs?\b/);
});

test("no bias warning reaches the banner: the handles and the waypoint's inspector show them", () => {
  const shortened = "Leg 1: the bias at this waypoint was shortened to clear an obstacle.";
  const dropped = "Leg 2: the bias at this waypoint would collide, so the path routes around it without the bias.";
  const stopped = "Leg 3: the bias at this waypoint would collide, so the path routes around it without the bias and stops there.";
  const other = "Leg 2: turning in a narrow spot was needed to reach the required heading; the swept footprint is clear.";
  const { rerender } = render(<PlanStatus {...ready} warnings={[shortened, dropped, stopped]} />);
  expect(screen.queryByRole("status")).toBeNull();
  rerender(<PlanStatus {...ready} warnings={[`Drive 1: ${shortened}`, `Drive 2: ${dropped}`]} />);
  expect(screen.queryByRole("status")).toBeNull();
  rerender(<PlanStatus {...ready} warnings={[dropped, other]} />);
  expect(screen.getByRole("status")).toHaveTextContent("Waypoint 2: turning in a narrow spot");
  expect(screen.getByRole("status")).not.toHaveTextContent("bias");
});
