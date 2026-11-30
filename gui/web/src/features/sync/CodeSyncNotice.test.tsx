import { afterEach, beforeEach, expect, test } from "vitest";
import { fireEvent, render, screen } from "@testing-library/react";
import { CodeSyncNotice } from "./CodeSyncNotice";
import { useCodeSyncStore } from "./syncStore";
import { selectSyncSummary, syncSummaryText } from "./syncSummary";

const removed = "Live update no longer writes Autos.java.";

beforeEach(() => {
  localStorage.clear();
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
});
afterEach(() => useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] }));

test("notices about files Live update no longer writes show in a toast until dismissed", () => {
  useCodeSyncStore.setState({ notices: [removed] });
  render(<CodeSyncNotice />);
  const toast = screen.getByRole("status", { name: "Robot code sync" });
  expect(toast).toHaveClass("tempo-toast");
  expect(toast).toHaveTextContent(removed);
  fireEvent.click(screen.getByRole("button", { name: "Dismiss" }));
  expect(screen.queryByRole("status")).toBeNull();
  expect(useCodeSyncStore.getState().notices).toEqual([]);
});

test("a blocked or paused Live update leaves the corner to the footer's sync link", () => {
  useCodeSyncStore.setState({ status: { autos: { state: "blocked", message: "Changed outside Tempo" } } });
  render(<CodeSyncNotice />);
  expect(screen.queryByRole("status")).toBeNull();
});

test.each([
  [{}, {}, {}, null],
  [{ autos: { state: "blocked" } }, {}, {}, "1 file needs you"],
  [{ autos: { state: "blocked" }, setup: { state: "pending" } }, {}, {}, "1 file needs you"],
  [{ autos: { state: "blocked" }, setup: { state: "blocked" } }, {}, {}, "2 files need you"],
  [{}, { setup: { enabled: false, scope: "", paused: "scope" } }, {}, "1 file needs you"],
  [{ autos: { state: "pending" } }, {}, {}, "1 change waiting"],
  [{ autos: { state: "pending" }, setup: { state: "pending" } }, {}, {}, "2 changes waiting"],
  [{ autos: { state: "synced" }, setup: { state: "idle" } }, {}, {}, null],
  // each file counts on its own: a conflict in the autos file leaves the poses file waiting to be written.
  [{ autos: { state: "blocked" } }, {}, { poses: 1 }, "1 file needs you"],
  [{}, {}, { autos: 1, poses: 1 }, "2 changes waiting"],
] as const)("the sync summary of %j with live %j and pending %j reads %s", (status, live, pending, text) => {
  const withMessages = Object.fromEntries(Object.entries(status).map(([kind, entry]) => [kind, { ...entry, message: "" }]));
  expect(syncSummaryText(selectSyncSummary({ status: withMessages, live, pending } as Parameters<typeof selectSyncSummary>[0]))).toBe(text);
});
