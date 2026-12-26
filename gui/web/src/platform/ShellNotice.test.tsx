import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { ShellNotice } from "./ShellNotice";
import { openLink } from "./externalLink";
import { dismissShellNotices } from "./shellNoticeStore";

const GUIDE = "https://docs.tempofrc.com/getting-started/installation/#java-annotation-processor";
const settle = () => act(async () => { await new Promise((resolve) => setTimeout(resolve, 0)); });

beforeEach(() => { vi.spyOn(console, "warn").mockImplementation(() => {}); });
afterEach(() => {
  act(dismissShellNotices);
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

test("a link the shell opens leaves no notice", async () => {
  const invoke = vi.fn().mockResolvedValue(undefined);
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  render(<ShellNotice />);
  openLink(GUIDE);
  await settle();
  expect(invoke).toHaveBeenCalledWith("open_external_url", { url: GUIDE });
  expect(screen.queryByRole("status")).toBeNull();
});

test.each(["External URL is not allowed.", "The system browser could not open the link."])("a link that does not open shows its address: %s", async (reason) => {
  vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn().mockRejectedValue(reason) } });
  render(<ShellNotice />);
  openLink(GUIDE);
  await settle();
  expect(screen.getByRole("alert")).toHaveTextContent(`Could not open ${GUIDE} in the browser.`);
  openLink(GUIDE);
  await settle();
  expect(screen.getAllByRole("alert")).toHaveLength(1);
  fireEvent.click(screen.getByRole("button", { name: "Dismiss" }));
  expect(screen.queryByRole("status")).toBeNull();
});

/** The shell's event API as the page sees it; `emit` delivers an event to the page's listeners. */
function shellEvents() {
  const handlers = new Map<string, Set<(event: { payload: unknown }) => void>>();
  const listen = vi.fn(async (name: string, handler: (event: { payload: unknown }) => void) => {
    if (!handlers.has(name)) handlers.set(name, new Set());
    handlers.get(name)!.add(handler);
    return () => { handlers.get(name)!.delete(handler); };
  });
  vi.stubGlobal("__TAURI__", { event: { listen } });
  return { listen, emit: (name: string, payload: unknown) => act(() => handlers.get(name)?.forEach((handler) => handler({ payload }))), listeners: (name: string) => handlers.get(name)?.size ?? 0 };
}

test("a file the shell saved from a download is named with its folder", async () => {
  const shell = shellEvents();
  const { unmount } = render(<ShellNotice />);
  await settle();
  expect(shell.listen).toHaveBeenCalledWith("tempo://download", expect.any(Function));
  expect(screen.queryByRole("status")).toBeNull();
  shell.emit("tempo://download", { name: "tempo-workspace-2026-12-02.json", folder: "/home/team/Downloads", saved: true });
  expect(screen.getByRole("status", { name: "Files and links" })).toHaveTextContent("Saved tempo-workspace-2026-12-02.json in /home/team/Downloads");
  expect(screen.queryByRole("alert")).toBeNull();
  shell.emit("tempo://download", { name: "rebuilt-2026.toml", folder: "/home/team/Downloads", saved: true });
  expect(screen.getByRole("status")).toHaveTextContent("Saved rebuilt-2026.toml in /home/team/Downloads");
  unmount();
  expect(shell.listeners("tempo://download")).toBe(0);
});

test("a download the shell could not save is an alert", async () => {
  const shell = shellEvents();
  render(<ShellNotice />);
  await settle();
  shell.emit("tempo://download", { name: "theme.json", folder: "/home/team/Downloads", saved: false });
  expect(screen.getByRole("alert")).toHaveTextContent("Could not save theme.json in /home/team/Downloads");
  shell.emit("tempo://download", { name: "pack.toml", folder: "", saved: false });
  expect(screen.getAllByRole("alert")[1]).toHaveTextContent(/^Could not save pack\.toml$/);
});

test("the browser build listens for nothing", async () => {
  render(<ShellNotice />);
  await settle();
  expect(screen.queryByRole("status")).toBeNull();
});
