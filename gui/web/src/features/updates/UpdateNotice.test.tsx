import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { UpdateNotice } from "./UpdateNotice";
import { RELEASES_URL, resetUpdateCheck, SAVE_WAIT_MS, STILL_SAVING } from "./updateCheck";
import { SettingsModal } from "../settings/SettingsModal";
import { useSettingsStore } from "../settings/settingsStore";
import { save } from "../../workspace/persist";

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
  expect(screen.getByRole("button", { name: "Updating…" })).toBeDisabled();
  expect(screen.queryByRole("button", { name: "Dismiss" })).toBeNull();
  await settle();
  expect(invoke).toHaveBeenCalledWith("install_update", undefined);
});

test("an edit still being written is on disk before the install starts", async () => {
  const calls: string[] = [];
  let release!: () => void;
  const invoke = shell({
    check_update: { version: "1.2.0", installs: true },
    write_file: () => { calls.push("write started"); return new Promise<void>((resolve) => { release = () => { calls.push("write finished"); resolve(); }; }); },
    install_update: () => { calls.push("install"); },
  });
  // an editor with an edit inside its autosave delay saves it when the page goes away.
  const pendingEdit = () => save("tempo.paths.v2", "tempo-paths-v2.json", { edited: true });
  window.addEventListener("pagehide", pendingEdit);
  try {
    render(<UpdateNotice />);
    await settle();
    fireEvent.click(screen.getByRole("button", { name: "Restart to update" }));
    await settle();
    expect(calls).toEqual(["write started"]);
    expect(invoke).not.toHaveBeenCalledWith("install_update", undefined);
    expect(screen.getByRole("button", { name: "Updating…" })).toBeDisabled();
    release();
    await settle();
    expect(calls).toEqual(["write started", "write finished", "install"]);
  } finally {
    window.removeEventListener("pagehide", pendingEdit);
  }
});

test("a write that never finishes leaves the update for later instead of hanging the button", async () => {
  let release: (() => void) | undefined;
  const invoke = shell({
    check_update: { version: "1.2.0", installs: true },
    write_file: () => new Promise<void>((resolve) => { release = resolve; }),
  });
  const pendingEdit = () => save("tempo.paths.v2", "tempo-paths-v2.json", { edited: true });
  window.addEventListener("pagehide", pendingEdit);
  try {
    render(<UpdateNotice />);
    await settle();
    vi.useFakeTimers();
    fireEvent.click(screen.getByRole("button", { name: "Restart to update" }));
    await act(async () => { await vi.advanceTimersByTimeAsync(SAVE_WAIT_MS + 10); });
    expect(invoke).not.toHaveBeenCalledWith("install_update", undefined);
    expect(screen.getByRole("alert")).toHaveTextContent(STILL_SAVING);
    expect(screen.getByRole("button", { name: "Restart to update" })).toBeEnabled();
  } finally {
    vi.useRealTimers();
    window.removeEventListener("pagehide", pendingEdit);
    release?.();
    await settle();
  }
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

test.each([
  ["an error", () => { throw new Error("Read-only file system (os error 30)"); }],
  ["the shell's text", () => Promise.reject("Read-only file system (os error 30)")],
])("a failed install stays in the notice with the reason and the download: %s", async (_kind, install_update) => {
  const log = vi.spyOn(console, "warn").mockImplementation(() => {});
  const invoke = shell({ check_update: { version: "1.2.0", installs: true }, install_update });
  render(<UpdateNotice />);
  await settle();
  fireEvent.click(screen.getByRole("button", { name: "Restart to update" }));
  await settle();
  const notice = screen.getByRole("status");
  expect(notice).toHaveTextContent("Tempo could not install the update");
  expect(screen.getByRole("alert")).toHaveTextContent("Read-only file system (os error 30)");
  expect(screen.queryByRole("button", { name: "Restart to update" })).toBeNull();
  expect(screen.queryByRole("button", { name: "Updating…" })).toBeNull();
  expect(log).toHaveBeenCalledWith("Update failed:", expect.anything());
  fireEvent.click(screen.getByRole("button", { name: "Download" }));
  expect(invoke).toHaveBeenCalledWith("open_external_url", { url: RELEASES_URL });
});

test("a failed install can be dismissed", async () => {
  vi.spyOn(console, "warn").mockImplementation(() => {});
  shell({ check_update: { version: "1.2.0", installs: true }, install_update: () => { throw new Error("bad signature"); } });
  render(<UpdateNotice />);
  await settle();
  fireEvent.click(screen.getByRole("button", { name: "Restart to update" }));
  await settle();
  fireEvent.click(screen.getByRole("button", { name: "Dismiss" }));
  expect(screen.queryByRole("status")).toBeNull();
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
