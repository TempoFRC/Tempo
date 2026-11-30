import { beforeEach, expect, test } from "vitest";
import { fireEvent, render, screen, within } from "@testing-library/react";
import { DocSwitch } from "../../app/QuickSwitch";
import { useAppUiStore } from "../../app/appUiStore";
import { useRecentDocuments } from "../../app/recentDocuments";
import { useEditorStore } from "../paths/pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { defaultPackCopy, packDocName, usePackStore } from "./packStore";
import { usePackEditorStore } from "./packEditorStore";
import { PRESET_DOCS } from "./presets";

beforeEach(() => {
  localStorage.clear();
  useAppUiStore.setState({ settingsOpen: false, settingsTab: undefined, quickSwitchOpen: false });
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  useRecentDocuments.setState({ recent: { path: [], auto: [], pack: [] } });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});

/** the quick switch of the open pack `id`, opened. */
function openSwitch(id: string) {
  useEditorStore.setState({ screen: { view: "packs", id } });
  const name = packDocName(usePackStore.getState().packs[id]);
  render(<DocSwitch kind="pack" id={id} name={name} />);
  fireEvent.click(screen.getByRole("button", { name }));
  return within(screen.getByRole("dialog", { name: "Switch game pack" }));
}

const menuOf = (dialog: ReturnType<typeof openSwitch>, name: string) => {
  fireEvent.click(dialog.getByRole("button", { name: `Actions for ${name}` }));
  return within(screen.getByRole("menu", { name: `Actions for ${name}` }));
};

test("a pack's menu puts it in use, and the active pack's menu has no Use this pack", () => {
  const one = usePackStore.getState().newPack("One");
  const two = usePackStore.getState().newPack("Two");
  usePackStore.getState().setActivePack(one.id);
  const dialog = openSwitch(one.id);
  expect(menuOf(dialog, "One").queryByRole("menuitem", { name: "Use this pack" })).toBeNull();
  fireEvent.keyDown(screen.getByRole("menu"), { key: "Escape" });
  fireEvent.click(menuOf(dialog, "Two").getByRole("menuitem", { name: "Use this pack" }));
  expect(usePackStore.getState().activePackId).toBe(two.id);
  // the menu closes on its own, leaving the switch open.
  expect(screen.queryByRole("menu")).toBeNull();
  expect(screen.getByRole("dialog", { name: "Switch game pack" })).toBeInTheDocument();
});

test("Rename saves on Enter, and Delete asks first", () => {
  const one = usePackStore.getState().newPack("One");
  const two = usePackStore.getState().newPack("Two");
  const dialog = openSwitch(one.id);
  fireEvent.click(menuOf(dialog, "Two").getByRole("menuitem", { name: "Rename" }));
  const field = screen.getByPlaceholderText("Name…");
  expect(field).toHaveFocus();
  fireEvent.change(field, { target: { value: "Scrims" } });
  // a browser presses the focused button with the Enter keydown's default action.
  expect(fireEvent.keyDown(field, { key: "Enter" })).toBe(false);
  expect(packDocName(usePackStore.getState().packs[two.id])).toBe("Scrims");
  fireEvent.click(menuOf(dialog, "Scrims").getByRole("menuitem", { name: "Delete" }));
  expect(screen.getByRole("dialog", { name: "Delete game pack?" })).toHaveTextContent('"Scrims" will be removed. This cannot be undone.');
  fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
  expect(usePackStore.getState().packs[two.id]).toBeDefined();
  fireEvent.click(menuOf(dialog, "Scrims").getByRole("menuitem", { name: "Delete" }));
  fireEvent.click(screen.getByRole("button", { name: "Delete pack" }));
  expect(usePackStore.getState().packs[two.id]).toBeUndefined();
});

test("renaming the open pack edits its document, so the rename can be undone", () => {
  const one = usePackStore.getState().newPack("One");
  usePackEditorStore.getState().load(one);
  const dialog = openSwitch(one.id);
  fireEvent.click(menuOf(dialog, "One").getByRole("menuitem", { name: "Rename" }));
  fireEvent.change(screen.getByPlaceholderText("Name…"), { target: { value: "Practice" } });
  fireEvent.click(screen.getByRole("button", { name: "Save" }));
  expect(usePackEditorStore.getState().toml).toContain('name = "Practice"');
  usePackEditorStore.getState().undo();
  expect(usePackEditorStore.getState().toml).toContain('name = "One"');
});

test("deleting the open pack opens another", () => {
  const one = usePackStore.getState().newPack("One");
  const two = usePackStore.getState().newPack("Two");
  const dialog = openSwitch(one.id);
  fireEvent.click(menuOf(dialog, "One").getByRole("menuitem", { name: "Delete" }));
  fireEvent.click(screen.getByRole("button", { name: "Delete pack" }));
  expect(useEditorStore.getState().screen).toEqual({ view: "packs", id: two.id });
});

test("Duplicate copies the pack under a new name, with its backdrop, and opens the copy", () => {
  const one = usePackStore.getState().newPack("One");
  usePackStore.getState().setFieldImage(one.id, { dataUrl: "/fields/field-2026.png", align: { p0: [0, 0], p1: [1, 1] } });
  const dialog = openSwitch(one.id);
  fireEvent.click(menuOf(dialog, "One").getByRole("menuitem", { name: "Duplicate" }));
  const copy = Object.values(usePackStore.getState().packs).find((pack) => packDocName(pack) === "One copy")!;
  expect(copy).toBeDefined();
  expect(copy.id).not.toBe(one.id);
  expect(copy.fieldImage?.dataUrl).toBe("/fields/field-2026.png");
  expect(copy.presetSource).toBeUndefined();
  expect(useEditorStore.getState().screen).toEqual({ view: "packs", id: copy.id });
});

test("a default pack is listed by its name with the full menu, and renames and deletes like any pack", () => {
  const preset = PRESET_DOCS[0];
  usePackStore.getState().addPack(defaultPackCopy(preset));
  const one = usePackStore.getState().newPack("One");
  const dialog = openSwitch(one.id);
  const name = packDocName(preset);
  expect(dialog.queryByText(/bundled|Read-only/)).toBeNull();
  const menu = menuOf(dialog, name);
  expect(menu.getAllByRole("menuitem").map((item) => item.textContent)).toEqual(["Use this pack", "Duplicate", "Rename", "Delete"]);
  fireEvent.click(menu.getByRole("menuitem", { name: "Rename" }));
  fireEvent.change(screen.getByLabelText("Name"), { target: { value: "Practice field" } });
  fireEvent.click(screen.getByRole("button", { name: "Save" }));
  expect(packDocName(usePackStore.getState().packs[preset.id])).toBe("Practice field");
  fireEvent.click(menuOf(dialog, "Practice field").getByRole("menuitem", { name: "Delete" }));
  fireEvent.click(screen.getByRole("button", { name: "Delete pack" }));
  expect(usePackStore.getState().packs[preset.id]).toBeUndefined();
});
