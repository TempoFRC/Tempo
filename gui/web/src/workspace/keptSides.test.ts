// a Check side of a step kind this version does not know loads empty, is kept
// on the Check, and is written back in its place wherever autos are stored:
// the project's own storage and a workspace file, with no keptSides key.
import { beforeEach, describe, expect, it, vi } from "vitest";
import { useProjectStore } from "./projectStore";
import { applyWorkspace, buildWorkspace, parseWorkspace } from "./workspace";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";

const NEWER = { kind: "orbit", id: "n", targets: ["depot", "outpost"] };
const SAVED_ROOT = { kind: "group", id: "root", type: "sequence", children: [
  { kind: "check", id: "k", condition: { kind: "sensor", sensorId: "note" }, yes: { kind: "command", id: "y", commandId: "aim" }, no: NEWER },
] };
const RECORD = { id: "host", name: "Host", createdAt: 1, updatedAt: 2, root: SAVED_ROOT };

/** the stored autos, as JSON would read them back. */
const stored = () => JSON.parse(localStorage.getItem("tempo.autos.v2")!) as Record<string, { root: unknown }>;

describe("a Check side kept from a newer version", () => {
  beforeEach(() => {
    localStorage.clear();
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    useBindingsStore.setState(useBindingsStore.getInitialState(), true);
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  });

  it("loads empty on the Check, and the storage hydration rewrites keeps it in place", async () => {
    localStorage.setItem("tempo.autos.v2", JSON.stringify({ host: RECORD }));
    const setItem = vi.spyOn(Storage.prototype, "setItem");
    await useProjectStore.getState().hydrate();
    expect(useProjectStore.getState().autos.host.root.children[0]).toMatchObject({ no: null, keptSides: { no: NEWER } });
    // the record gains the fields this version writes, so hydration saves it once.
    expect(setItem.mock.calls.filter(([key]) => key === "tempo.autos.v2")).toHaveLength(1);
    expect(stored().host.root).toEqual(SAVED_ROOT);
    expect(localStorage.getItem("tempo.autos.v2")).not.toContain("keptSides");
    setItem.mockRestore();
  });

  it("is written back in place when the project saves an auto", async () => {
    localStorage.setItem("tempo.autos.v2", JSON.stringify({ host: RECORD }));
    await useProjectStore.getState().hydrate();
    useProjectStore.getState().updateAuto("host", { name: "Host renamed" });
    const saved = stored().host;
    expect(saved.root).toEqual(SAVED_ROOT);
    expect(localStorage.getItem("tempo.autos.v2")).not.toContain("keptSides");
  });

  it("is written back in place in a workspace file and in the storage a workspace import writes", async () => {
    localStorage.setItem("tempo.autos.v2", JSON.stringify({ host: RECORD }));
    await useProjectStore.getState().hydrate();
    const bundle = buildWorkspace(0);
    expect(bundle.autos.host.root).toEqual(SAVED_ROOT);
    expect(JSON.stringify(bundle)).not.toContain("keptSides");

    localStorage.clear();
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    const parsed = parseWorkspace(JSON.stringify(bundle));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.bundle.autos.host.root.children[0]).toMatchObject({ no: null, keptSides: { no: NEWER } });
    await applyWorkspace(parsed.bundle);
    expect(stored().host.root).toEqual(SAVED_ROOT);
    expect(localStorage.getItem("tempo.autos.v2")).not.toContain("keptSides");
  });
});
