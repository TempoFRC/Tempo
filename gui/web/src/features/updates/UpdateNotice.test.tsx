import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { UpdateNotice } from "./UpdateNotice";
import { RELEASES_URL, resetUpdateCheck } from "./updateCheck";
import { SettingsModal } from "../settings/SettingsModal";
import { useSettingsStore } from "../settings/settingsStore";

type Reply = unknown | ((args?: Record<string, unknown>) => unknown);

/** The shell's commands as the page sees them through window.__TAURI__. */
function shell(replies: Record<string, Reply>) {
  const invoke = vi.fn(async (cmd: string, args?: Record<string, unknown>) => {
    if (!(cmd in replies)) return undefined;
    const reply = replies[cmd];
    return typeof reply === "function" ? (reply as (a?: Record<string, unknown>) => unknown)(args) : reply;
  });
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  return invoke;
}

const settle = () => act(async () => { await new Promise((resolve) => setTimeout(resolve, 0)); });

beforeEach(() => {
  localStorage.clear();
  resetUpdateCheck();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});
afterEach(() => {
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

test("a newer release shows one notice that restarts into it", async () => {
  const invoke = shell({ check_update: { version: "1.2.0", installs: true } });
  render(<UpdateNotice />);
  await settle();
  expect(screen.getByRole("status")).toHaveTextContent("A new version of Tempo is available");
  fireEvent.click(screen.getByRole("button", { name: "Restart to update" }));
  expect(invoke).toHaveBeenCalledWith("install_update", undefined);
  expect(screen.getByRole("button", { name: "Updating…" })).toBeDisabled();
  expect(screen.queryByRole("button", { name: "Dismiss" })).toBeNull();
});

test("no update, no notice", async () => {
  const invoke = shell({ check_update: null });
  render(<UpdateNotice />);
  await settle();
  expect(invoke).toHaveBeenCalledWith("check_update", undefined);
  expect(screen.queryByRole("status")).toBeNull();
});

test("dismiss hides the notice", async () => {
  shell({ check_update: { version: "1.2.0", installs: true } });
  render(<UpdateNotice />);
  await settle();
  fireEvent.click(screen.getByRole("button", { name: "Dismiss" }));
  expect(screen.queryByRole("status")).toBeNull();
});

test("a failed check stays quiet apart from the console", async () => {
  const log = vi.spyOn(console, "info").mockImplementation(() => {});
  shell({ check_update: () => { throw new Error("offline"); } });
  render(<UpdateNotice />);
  await settle();
  expect(screen.queryByRole("status")).toBeNull();
  expect(log).toHaveBeenCalledWith("Update check failed:", expect.any(Error));
});

test("a failed install removes the notice and logs why", async () => {
  const log = vi.spyOn(console, "warn").mockImplementation(() => {});
  shell({ check_update: { version: "1.2.0", installs: true }, install_update: () => { throw new Error("bad signature"); } });
  render(<UpdateNotice />);
  await settle();
  fireEvent.click(screen.getByRole("button", { name: "Restart to update" }));
  await settle();
  expect(screen.queryByRole("status")).toBeNull();
  expect(log).toHaveBeenCalledWith("Update failed:", expect.any(Error));
});

test("a copy that cannot replace itself links to the releases page", async () => {
  const invoke = shell({ check_update: { version: "1.2.0", installs: false } });
  render(<UpdateNotice />);
  await settle();
  expect(screen.queryByRole("button", { name: "Restart to update" })).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "Download" }));
  expect(invoke).toHaveBeenCalledWith("open_external_url", { url: RELEASES_URL });
  expect(invoke).not.toHaveBeenCalledWith("install_update", undefined);
  expect(screen.queryByRole("status")).toBeNull();
});

test("the setting turns the startup check off", async () => {
  const invoke = shell({ check_update: { version: "1.2.0", installs: true } });
  useSettingsStore.getState().update({ checkUpdates: false });
  render(<UpdateNotice />);
  await settle();
  expect(invoke).not.toHaveBeenCalledWith("check_update", undefined);
  expect(screen.queryByRole("status")).toBeNull();
});

test("the browser build never checks", async () => {
  render(<UpdateNotice />);
  await settle();
  expect(screen.queryByRole("status")).toBeNull();
});

test("one launch checks once, however often the notice mounts", async () => {
  const invoke = shell({ check_update: { version: "1.2.0", installs: true } });
  const first = render(<UpdateNotice />);
  await settle();
  first.unmount();
  render(<UpdateNotice />);
  await settle();
  expect(invoke.mock.calls.filter(([cmd]) => cmd === "check_update")).toHaveLength(1);
  expect(screen.getByRole("status")).toHaveTextContent("A new version of Tempo is available");
});

test("General settings carry the startup check switch on the desktop only", () => {
  const { unmount } = render(<SettingsModal onClose={() => {}} />);
  expect(screen.queryByText("Check for updates on startup")).toBeNull();
  unmount();
  shell({});
  render(<SettingsModal onClose={() => {}} />);
  const toggle = screen.getByRole("switch", { name: "Check for updates on startup" });
  expect(toggle).toBeChecked();
  fireEvent.click(toggle);
  expect(useSettingsStore.getState().checkUpdates).toBe(false);
});
