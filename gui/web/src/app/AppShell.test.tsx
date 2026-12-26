import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import App from "./App";
import { navigate } from "./router";
import { registerLeaveGuard } from "./leaveGuard";
import { useRecentDocuments } from "./recentDocuments";
import { focusTabFallback, tabScreen } from "./screenTabs";
import { useAppUiStore } from "./appUiStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useCodeSyncStore } from "../features/sync/syncStore";
import { usePackStore } from "../features/packs/packStore";
import { useProjectStore } from "../workspace/projectStore";

vi.mock("../features/home/HomeScreen", () => ({ HomeScreen: () => <div data-testid="home-stub" /> }));
vi.mock("../features/robot/RobotConfig", () => ({ RobotConfig: () => <div data-testid="robot-stub" /> }));
vi.mock("../features/robotCode/RobotCodeScreen", () => ({ RobotCodeScreen: () => <div data-testid="code-stub" /> }));

const path = (id: string, name: string, updatedAt = 0) => ({ id, name, createdAt: 0, updatedAt, fieldLen: 16.5, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, waypoints: [] });

beforeEach(() => {
  localStorage.clear();
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState({ screen: { view: "home" } });
  useSettingsStore.setState({ showDonate: true });
  useAppUiStore.setState({ settingsOpen: false, settingsTab: undefined, quickSwitchOpen: false });
  useRecentDocuments.setState({ recent: { path: [], auto: [], pack: [] } });
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
  useProjectStore.setState({ paths: {}, autos: {} });
});
afterEach(() => useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] }));

test("the footer lists the eight screens in order and marks the open one", () => {
  render(<App />);
  const nav = within(screen.getByRole("navigation", { name: "Screens" }));
  const links = nav.getAllByRole("link");
  expect(links.map((link) => link.textContent)).toEqual(["Home", "Paths", "Autos", "Waypoints", "Field", "Library", "Robot", "Code"]);
  expect(links.map((link) => link.getAttribute("data-nav"))).toEqual(["home", "paths", "autos", "poses", "packs", "library", "robot", "code"]);
  expect(nav.getByRole("link", { name: "Home" })).toHaveAttribute("aria-current", "page");
  fireEvent.click(nav.getByRole("link", { name: "Robot" }));
  expect(useEditorStore.getState().screen).toEqual({ view: "robot" });
  expect(nav.getByRole("link", { name: "Robot" })).toHaveAttribute("aria-current", "page");
  expect(nav.getByRole("link", { name: "Home" })).toHaveAttribute("aria-current", "false");
  expect(screen.queryByRole("button", { name: /back/i })).toBeNull();
});

test("Library stays the open tab on each of its sections", () => {
  for (const view of ["commands", "sensors", "extensions"] as const) {
    act(() => useEditorStore.setState({ screen: { view } }));
    const { unmount } = render(<App />);
    expect(screen.getByRole("link", { name: "Library" })).toHaveAttribute("aria-current", "page");
    unmount();
  }
});

test("Settings opens from the footer over any screen", () => {
  useEditorStore.setState({ screen: { view: "robot" } });
  render(<App />);
  fireEvent.click(screen.getByRole("button", { name: "Settings" }));
  const dialog = screen.getByRole("dialog");
  expect(within(dialog).getByRole("tab", { name: "General" })).toBeInTheDocument();
  expect(screen.getByTestId("robot-stub")).toBeInTheDocument();
  fireEvent.click(within(dialog).getByRole("button", { name: "Done" }));
  expect(screen.queryByRole("dialog")).toBeNull();
});

test("the donation link shows on Home only", () => {
  render(<App />);
  expect(screen.getByRole("link", { name: "Donate to Team 10219" })).toBeInTheDocument();
  act(() => { navigate({ view: "robot" }); });
  expect(screen.queryByRole("link", { name: "Donate to Team 10219" })).toBeNull();
  act(() => { navigate({ view: "home" }); });
  act(() => useSettingsStore.setState({ showDonate: false }));
  expect(screen.queryByRole("link", { name: "Donate to Team 10219" })).toBeNull();
});

test("the sync link names what needs attention and opens the Code screen", () => {
  vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn().mockResolvedValue(null) } });
  render(<App />);
  expect(screen.queryByTitle("Robot code sync")).toBeNull();
  act(() => useCodeSyncStore.setState({ status: { autos: { state: "pending", message: "Writing changes" } } }));
  expect(screen.getByTitle("Robot code sync")).toHaveTextContent("1 change waiting");
  act(() => useCodeSyncStore.setState({ status: { autos: { state: "blocked", message: "Changed outside Tempo" } } }));
  const link = screen.getByTitle("Robot code sync");
  expect(link).toHaveTextContent("1 file needs you");
  expect(link).toHaveAttribute("data-state", "needs");
  fireEvent.click(link);
  expect(useEditorStore.getState().screen).toEqual({ view: "code" });
  vi.unstubAllGlobals();
});

test("the browser build shows no sync link or sync notice", () => {
  render(<App />);
  act(() => useCodeSyncStore.setState({ status: { autos: { state: "blocked", message: "Changed outside Tempo" } }, notices: ["Live update stopped for autos"] }));
  expect(screen.queryByTitle("Robot code sync")).toBeNull();
  expect(screen.queryByRole("status", { name: "Robot code sync" })).toBeNull();
});

test("a leave guard that refuses keeps the screen open, and the others still run", () => {
  render(<App />);
  const saved = vi.fn(() => true);
  const stopSave = registerLeaveGuard(saved);
  const stopHold = registerLeaveGuard(() => false);
  fireEvent.click(screen.getByRole("link", { name: "Robot" }));
  expect(saved).toHaveBeenCalledOnce();
  expect(useEditorStore.getState().screen).toEqual({ view: "home" });
  stopHold();
  fireEvent.click(screen.getByRole("link", { name: "Robot" }));
  expect(useEditorStore.getState().screen).toEqual({ view: "robot" });
  expect(navigate({ view: "home" }, { leave: false })).toBe(true);
  expect(saved).toHaveBeenCalledTimes(2);
  stopSave();
});

test("Paths and Autos reopen the last document that still exists, else the newest, else Home", () => {
  expect(tabScreen("paths")).toEqual({ view: "home" });
  useProjectStore.setState({ paths: { a: path("a", "A", 1), b: path("b", "B", 5) } });
  expect(tabScreen("paths")).toEqual({ view: "path", id: "b" });
  useRecentDocuments.getState().opened("path", "a");
  expect(tabScreen("paths")).toEqual({ view: "path", id: "a" });
  useRecentDocuments.getState().opened("path", "gone");
  expect(useRecentDocuments.getState().recent.path).toEqual(["gone", "a"]);
  expect(tabScreen("paths")).toEqual({ view: "path", id: "a" });
});

test("Paths or Autos with nothing to open lands on that list's New button on Home", async () => {
  render(<><button type="button" aria-label="new path">New path</button><button type="button" aria-label="new auto">New auto</button></>);
  const frame = () => new Promise((resolve) => requestAnimationFrame(resolve));
  focusTabFallback("autos", tabScreen("autos"));
  await act(frame);
  expect(screen.getByRole("button", { name: "new auto" })).toHaveFocus();
  focusTabFallback("paths", tabScreen("paths"));
  await act(frame);
  expect(screen.getByRole("button", { name: "new path" })).toHaveFocus();
  // a tab that opens a document leaves focus alone.
  focusTabFallback("robot", { view: "robot" });
  await act(frame);
  expect(screen.getByRole("button", { name: "new path" })).toHaveFocus();
});

test("opening a document puts it first in its Recent list, which persists", () => {
  navigate({ view: "path", id: "a" }, { leave: false });
  navigate({ view: "auto", id: "x" }, { leave: false });
  navigate({ view: "path", id: "b" }, { leave: false });
  navigate({ view: "path", id: "a" }, { leave: false });
  expect(useRecentDocuments.getState().recent).toEqual({ path: ["a", "b"], auto: ["x"], pack: [] });
  expect(JSON.parse(localStorage.getItem("tempo-recent-documents")!)).toEqual({ path: ["a", "b"], auto: ["x"], pack: [] });
});

test("Field opens the last pack, else the active one, else the pack list", () => {
  usePackStore.setState({ packs: {}, activePackId: null });
  expect(tabScreen("packs")).toEqual({ view: "packs" });
  const one = usePackStore.getState().newPack("One");
  const two = usePackStore.getState().newPack("Two");
  usePackStore.setState({ activePackId: two.id });
  expect(tabScreen("packs")).toEqual({ view: "packs", id: two.id });
  useRecentDocuments.getState().opened("pack", one.id);
  expect(tabScreen("packs")).toEqual({ view: "packs", id: one.id });
});

test("the frame fits any window height, so the footer and its nav stay on screen", async () => {
  const { readFileSync } = await import("node:fs");
  const { resolve } = await import("node:path");
  const css = readFileSync(resolve(__dirname, "appShell.css"), "utf8");
  const rule = (selector: string) => new RegExp(`\\n${selector.replace(".", "\\.")}\\s*\\{([^}]*)\\}`).exec(css)?.[1] ?? "";
  expect(rule(".app-shell")).toMatch(/inset:\s*0/);
  expect(rule(".app-shell")).not.toMatch(/min-height/);
  expect(rule(".app-footer")).toMatch(/flex:\s*0 0 var\(--footer-h\)/);
});
