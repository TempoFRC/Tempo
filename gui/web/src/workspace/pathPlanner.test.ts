import { beforeEach, describe, it, expect } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore } from "./projectStore";

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
});

describe("constraint zones in the editor store", () => {
  it("add/update/delete with undo", () => {
    const s = () => useEditorStore.getState();
    s().addZone();
    expect(s().constraintZones).toHaveLength(1);
    const id = s().constraintZones[0].id;
    s().updateZone(id, { maxVel: 2 });
    expect(s().constraintZones[0].maxVel).toBe(2);
    s().deleteZone(id);
    expect(s().constraintZones).toHaveLength(0);
    s().undo(); // bring the zone back
    expect(s().constraintZones).toHaveLength(1);
  });
});

describe("folders", () => {
  it("create, move an item in, and delete the folder (removing its items)", () => {
    const p = useProjectStore.getState().newPath("P1");
    useProjectStore.getState().createFolder("paths", "Quals");
    expect(useProjectStore.getState().folders.paths).toContain("Quals");
    useProjectStore.getState().moveToFolder("paths", p.id, "Quals");
    expect(useProjectStore.getState().paths[p.id].folder).toBe("Quals");
    useProjectStore.getState().deleteFolder("paths", "Quals");
    expect(useProjectStore.getState().folders.paths).not.toContain("Quals");
    expect(useProjectStore.getState().paths[p.id]).toBeUndefined(); // contained item deleted
  });
});
