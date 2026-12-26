import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useSettingsStore } from "../settings/settingsStore";

const KEY = "tempo.codeActivity.v1";

async function reload() {
  vi.resetModules();
  const settings = (await import("../settings/settingsStore")).useSettingsStore;
  settings.setState({ codebaseDir: "/frc/robot-a/src/main/java" });
  return import("./codeActivity");
}

beforeEach(() => localStorage.clear());
afterEach(() => { localStorage.clear(); useSettingsStore.setState(useSettingsStore.getInitialState(), true); });

it("keeps the log across restarts, per robot project, with each entry's backup", async () => {
  const first = await reload();
  first.logActivity({ tone: "success", icon: "pencil", title: "Wrote RobotContainer.java", detail: "Backup kept.", actions: ["restore-backup"],
    backup: { root: "/frc/robot-a/src/main/java", path: "frc/robot/RobotContainer.java", id: "0000000000001-0" } });
  first.logActivity({ tone: "accent", icon: "undo", title: "Removed Depot Run", detail: "", actions: ["restore-removed"] });
  const second = await reload();
  const entries = second.useCodeActivity.getState().entries;
  expect(entries.map((entry) => entry.title)).toEqual(["Removed Depot Run", "Wrote RobotContainer.java"]);
  expect(entries[1]).toMatchObject({ project: "/frc/robot-a", actions: ["restore-backup"],
    backup: { path: "frc/robot/RobotContainer.java", id: "0000000000001-0" } });
  // removed documents are kept only while the editor runs, so their Restore does not come back.
  expect(entries[0].actions).toEqual([]);
  expect(second.projectEntries(entries, "/frc/robot-b")).toEqual([]);
  // new entries number after the stored ones.
  second.logActivity({ tone: "muted", icon: "pause", title: "Live update paused", detail: "", actions: [] });
  expect(second.useCodeActivity.getState().entries[0].id).toBeGreaterThan(entries[0].id);
});

it("keeps a Library add's entry across a restart without its Undo", async () => {
  const first = await reload();
  first.logActivity({ tone: "success", icon: "check", title: "Added a command to Library", detail: "spinUp.", actions: ["undo-library"], library: ["command-1"] });
  expect(first.useCodeActivity.getState().entries[0].actions).toEqual(["undo-library"]);
  const second = await reload();
  expect(second.useCodeActivity.getState().entries[0]).toMatchObject({ title: "Added a command to Library", actions: [] });
});

it("drops malformed stored entries and a Restore backup without a backup", async () => {
  localStorage.setItem(KEY, JSON.stringify([
    { id: 1, at: 1, tone: "success", icon: "pencil", title: "Wrote A", detail: "", actions: ["restore-backup"] },
    { id: 2, at: 2, tone: "loud", icon: "pencil", title: "Bad tone", detail: "", actions: [] },
    "not an entry",
  ]));
  const module = await reload();
  expect(module.useCodeActivity.getState().entries).toEqual([
    { id: 1, at: 1, tone: "success", icon: "pencil", title: "Wrote A", detail: "", actions: [] },
  ]);
  localStorage.setItem(KEY, "not json");
  expect((await reload()).useCodeActivity.getState().entries).toEqual([]);
});
