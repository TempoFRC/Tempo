import { beforeEach, expect, it } from "vitest";
import { useBindingsStore } from "./bindingsStore";
import { addFoundToLibrary, undoLibraryAdd } from "./foundInCode";
import { useProjectStore } from "../../workspace/projectStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useCodeActivity } from "../robotCode/codeActivity";

const labels = () => useBindingsStore.getState().bindings.commands.map((command) => command.label);

/** adds spinUp as Auto-add does and returns the ids its Undo takes back. */
function addSpinUp(): string[] {
  addFoundToLibrary([{ kind: "command", name: "spinUp", call: true, where: "RobotContainer.java" }], "java", true);
  return useCodeActivity.getState().entries.find((entry) => entry.actions.includes("undo-library"))!.library!;
}

beforeEach(() => {
  localStorage.clear();
  useCodeActivity.setState({ entries: [] });
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true, migrationError: null });
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
});

it("Undo takes back a command the add made while it is unchanged and unused", () => {
  undoLibraryAdd(addSpinUp());
  expect(labels()).toEqual([]);
});

it("Undo keeps a command edited since the add, and says so", () => {
  const added = addSpinUp();
  useBindingsStore.getState().setBindings((current) => ({ ...current, commands: current.commands.map((command) =>
    ({ ...command, label: "Spin up shooter", effect: { kind: "clear" } })) }));
  undoLibraryAdd(added);
  expect(labels()).toEqual(["Spin up shooter"]);
  expect(useCodeActivity.getState().entries[0]).toMatchObject({ title: "Kept an entry in Library", actions: [] });
  expect(useCodeActivity.getState().entries[0].detail).toContain("Spin up shooter");
});

it("Undo keeps a command an auto runs since the add", () => {
  const added = addSpinUp();
  const auto = useProjectStore.getState().newAuto("Two piece");
  useAutoEditorStore.getState().loadAuto(auto.id);
  useAutoEditorStore.getState().addCommand(auto.root.id, added[0]);
  useAutoEditorStore.getState().save();
  undoLibraryAdd(added);
  expect(labels()).toEqual(["spinUp"]);
});

it("Undo keeps a command a path's command names since the add", () => {
  const added = addSpinUp();
  const path = useProjectStore.getState().newPath("Shoot");
  useProjectStore.getState().updatePath(path.id, { waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } },
    { x: 3, y: 1, heading: "any", events: [{ id: "e", name: "spinUp", phase: "after" }] }] });
  undoLibraryAdd(added);
  expect(labels()).toEqual(["spinUp"]);
});
