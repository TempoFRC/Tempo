import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { render, screen, fireEvent, within, act, waitFor } from "@testing-library/react";
import App from "./App";
import { useProjectStore } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAppUiStore } from "./appUiStore";

// the donation link sits in the footer's left cell on Home.
afterEach(() => {
  act(() => setWorkspaceActivity("workspace"));
  vi.restoreAllMocks(); vi.unstubAllGlobals();
});

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useEditorStore.setState({ screen: { view: "home" } });
  useAppUiStore.setState({ settingsOpen: false, settingsTab: undefined, quickSwitchOpen: false });
});

const renderHome = () => render(<App />);

test("Home shows a keyboard-focusable donation link", () => {
  renderHome();
  const link = screen.getByRole("link", { name: "Donate to Team 10219" });
  expect(link).toHaveAttribute("href", "https://checkout.square.site/merchant/ML0R1476JKAT8/checkout/EMRU53TKKUEYTV6NPYSRLAIT?src=webqr");
  expect(link).toHaveAttribute("target", "_blank");
  expect(link).toHaveAttribute("rel", "noopener noreferrer");
  expect(within(screen.getByRole("contentinfo")).getByRole("link", { name: "Donate to Team 10219" })).toBe(link);
  expect(within(screen.getByRole("main", { name: "Projects" })).queryByRole("link")).toBeNull();
  link.focus();
  expect(link).toHaveFocus();
});

test("Home donation visibility follows App Settings immediately", () => {
  renderHome();
  fireEvent.click(screen.getByRole("button", { name: "Settings" }));
  const toggle = screen.getByRole("switch", { name: "Donate button" });
  fireEvent.click(toggle);
  expect(screen.queryByRole("link", { name: "Donate to Team 10219" })).toBeNull();
  fireEvent.click(toggle);
  expect(screen.getByRole("link", { name: "Donate to Team 10219" })).toBeInTheDocument();
});

test("Home respects a saved disabled donation preference", async () => {
  localStorage.setItem("tempo.settings.v2", JSON.stringify({ showDonate: false }));
  await useSettingsStore.getState().hydrate();
  renderHome();
  expect(screen.queryByRole("link", { name: "Donate to Team 10219" })).toBeNull();
});

test.each(["browser", "desktop"])("%s practice Home hides donations even when enabled", (platform) => {
  const invoke = vi.fn();
  if (platform === "desktop") vi.stubGlobal("__TAURI__", { core: { invoke } });
  setWorkspaceActivity("practice");
  renderHome();
  expect(useSettingsStore.getState().showDonate).toBe(true);
  expect(screen.queryByRole("link", { name: "Donate to Team 10219" })).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "Settings" }));
  const toggle = screen.getByRole("switch", { name: "Donate button" });
  fireEvent.click(toggle);
  fireEvent.click(toggle);
  expect(screen.queryByRole("link", { name: "Donate to Team 10219" })).toBeNull();
  expect(invoke).not.toHaveBeenCalled();
  expect(screen.queryByRole("dialog", { name: "Could not open donation page" })).toBeNull();
});

test.each(["practice", "suspended"] as const)("donation visibility follows %s activity without changing the preference", (activity) => {
  renderHome();
  expect(screen.getByRole("link", { name: "Donate to Team 10219" })).toBeInTheDocument();
  act(() => setWorkspaceActivity(activity));
  expect(screen.queryByRole("link", { name: "Donate to Team 10219" })).toBeNull();
  expect(useSettingsStore.getState().showDonate).toBe(true);
  act(() => setWorkspaceActivity("workspace"));
  expect(screen.getByRole("link", { name: "Donate to Team 10219" })).toBeInTheDocument();
});

test.each([
  ["click", {}], ["click", { detail: 0 }], ["click", { ctrlKey: true }],
  ["click", { metaKey: true }], ["auxclick", { button: 1 }],
] as const)("desktop donation activation %s %j uses the native opener", async (event, options) => {
  const invoke = vi.fn().mockResolvedValue(undefined);
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  const windowOpen = vi.spyOn(window, "open");
  renderHome();
  const link = screen.getByRole("link", { name: "Donate to Team 10219" });
  expect(fireEvent(link, new MouseEvent(event, { bubbles: true, cancelable: true, ...options }))).toBe(false);
  await waitFor(() => expect(invoke).toHaveBeenCalledWith("open_external_url", {
    url: "https://checkout.square.site/merchant/ML0R1476JKAT8/checkout/EMRU53TKKUEYTV6NPYSRLAIT?src=webqr",
  }));
  expect(invoke.mock.calls.filter(([command]) => command === "open_external_url")).toHaveLength(1);
  expect(windowOpen).not.toHaveBeenCalled();
});

test("browser donation activation keeps the normal new-tab link behavior", () => {
  renderHome();
  const link = screen.getByRole("link", { name: "Donate to Team 10219" });
  expect(fireEvent.click(link)).toBe(true);
  expect(fireEvent(link, new MouseEvent("auxclick", { bubbles: true, cancelable: true, button: 1 }))).toBe(true);
  expect(link).toHaveAttribute("target", "_blank");
  expect(link).toHaveAttribute("rel", "noopener noreferrer");
});

test("desktop right clicks do not launch the browser", () => {
  const invoke = vi.fn().mockResolvedValue(undefined);
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  renderHome();
  fireEvent(screen.getByRole("link", { name: "Donate to Team 10219" }), new MouseEvent("auxclick", { bubbles: true, button: 2 }));
  expect(invoke).not.toHaveBeenCalled();
});

test("a desktop opener failure is visible and the link can be retried", async () => {
  const invoke = vi.fn().mockRejectedValueOnce("Could not start the system browser").mockResolvedValue(undefined);
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  renderHome();
  const link = screen.getByRole("link", { name: "Donate to Team 10219" });
  fireEvent.click(link);
  const dialog = await screen.findByRole("dialog", { name: "Could not open donation page" });
  expect(dialog).toHaveTextContent("The system browser could not open the donation link. Try again.");
  fireEvent.click(within(dialog).getByRole("button", { name: "Close" }));
  fireEvent.click(link);
  await waitFor(() => expect(invoke).toHaveBeenCalledTimes(2));
  expect(screen.queryByRole("dialog")).toBeNull();
});

