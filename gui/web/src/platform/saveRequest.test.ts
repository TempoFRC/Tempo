import { afterEach, expect, test, vi } from "vitest";
import { SAVE_EVENT, savePending, watchSaveRequests } from "./saveRequest";
import { save } from "../workspace/persist";
import { applyWorkspace, buildWorkspace, WORKSPACE_JOURNAL_FILE } from "../workspace/workspace";
import { withSourceLock } from "../features/sync/codeSync";
import { setWorkspaceActivity } from "../workspace/activity";

type Handler = (event: { payload: unknown }) => void;

/** The shell as the page sees it: `request(id)` is the shell asking the page to save, before it closes the window or restarts into an update. */
function shell(writeFile: (path: string) => Promise<void> = async () => {}) {
  const handlers = new Set<Handler>();
  const calls: string[] = [];
  const invoke = vi.fn(async (cmd: string, args?: Record<string, unknown>) => {
    if (cmd === "write_file") {
      calls.push(`write_file ${String(args?.path)} started`);
      await writeFile(String(args?.path));
      calls.push(`write_file ${String(args?.path)} finished`);
      return;
    }
    calls.push(args ? `${cmd} ${JSON.stringify(args)}` : cmd);
  });
  const listen = vi.fn(async (_name: string, handler: Handler) => { handlers.add(handler); return () => { handlers.delete(handler); }; });
  vi.stubGlobal("__TAURI__", { core: { invoke }, event: { listen } });
  return { invoke, listen, calls, listeners: () => handlers.size, request: (id: number) => handlers.forEach((handler) => handler({ payload: id })) };
}

const answered = (calls: string[], id: number) => vi.waitFor(() => expect(calls).toContain(`finish_save {"id":${id}}`));
/** an editor with an edit inside its autosave delay saves it when the page goes away. */
const pendingEdit = () => save("tempo.paths.v2", "tempo-paths-v2.json", { edited: true });

afterEach(() => {
  window.removeEventListener("pagehide", pendingEdit);
  setWorkspaceActivity("workspace");
  localStorage.clear();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

test("a save request writes what the page still holds, waits for the files, then answers with the request's id", async () => {
  let release!: () => void;
  const desktop = shell(() => new Promise<void>((resolve) => { release = resolve; }));
  const stop = await watchSaveRequests();
  expect(desktop.listen).toHaveBeenCalledWith(SAVE_EVENT, expect.any(Function));
  window.addEventListener("pagehide", pendingEdit);
  desktop.request(7);
  await vi.waitFor(() => expect(desktop.calls).toEqual(["write_file tempo-paths-v2.json started"]));
  await new Promise((resolve) => setTimeout(resolve, 20));
  expect(desktop.calls).toHaveLength(1);
  release();
  await answered(desktop.calls, 7);
  expect(desktop.calls).toEqual(["write_file tempo-paths-v2.json started", "write_file tempo-paths-v2.json finished", "finish_save {\"id\":7}"]);
  stop();
  expect(desktop.listeners()).toBe(0);
});

test("the request is answered when a save fails", async () => {
  const desktop = shell(async () => { throw new Error("write tempo-paths-v2.json: No space left on device (os error 28)"); });
  const stop = await watchSaveRequests();
  window.addEventListener("pagehide", pendingEdit);
  desktop.request(1);
  await answered(desktop.calls, 1);
  stop();
});

test("a page with nothing to write answers at once, each request with its own id", async () => {
  const desktop = shell();
  const stop = await watchSaveRequests();
  desktop.request(3);
  desktop.request(4);
  await answered(desktop.calls, 3);
  await answered(desktop.calls, 4);
  expect(desktop.calls).toEqual(["finish_save {\"id\":3}", "finish_save {\"id\":4}"]);
  stop();
});

test("the page saves on its own before a step that ends the app", async () => {
  let release!: () => void;
  const desktop = shell(() => new Promise<void>((resolve) => { release = resolve; }));
  window.addEventListener("pagehide", pendingEdit);
  let saved = false;
  const pending = savePending().then(() => { saved = true; });
  await vi.waitFor(() => expect(desktop.calls).toEqual(["write_file tempo-paths-v2.json started"]));
  await new Promise((resolve) => setTimeout(resolve, 20));
  expect(saved).toBe(false);
  release();
  await pending;
  expect(desktop.calls).toEqual(["write_file tempo-paths-v2.json started", "write_file tempo-paths-v2.json finished"]);
});

test("a close requested during a robot file write waits for its tracking record", async () => {
  const desktop = shell();
  const stop = await watchSaveRequests();
  await withSourceLock(async () => {
    desktop.request(11);
    await new Promise((resolve) => setTimeout(resolve, 0));
    save("tempo.codeTracking.v1", "tempo-code-tracking-v1.json", { updated: true });
  });
  await answered(desktop.calls, 11);
  stop();
  expect(desktop.calls).toEqual([
    "write_file tempo-code-tracking-v1.json started",
    "write_file tempo-code-tracking-v1.json finished",
    'finish_save {"id":11}',
  ]);
});

test("a restart waits for an import to write every section and clear its journal", async () => {
  const desktop = shell();
  const importing = applyWorkspace(buildWorkspace(0));
  const restarting = savePending().then(() => { desktop.calls.push("restart"); });
  await Promise.all([importing, restarting]);
  const journal = `write_file ${WORKSPACE_JOURNAL_FILE} finished`;
  expect(desktop.calls.filter((call) => call === journal)).toHaveLength(2);
  expect(desktop.calls.slice(-2)).toEqual([journal, "restart"]);
});

test("the browser build listens for nothing", async () => {
  const stop = await watchSaveRequests();
  stop();
});
