// where focus goes when a Home dialog closes after removing or re-creating the control that opened it.
import { beforeEach, expect, test } from "vitest";
import { fireEvent, render, screen, within } from "@testing-library/react";
import { HomeScreen } from "./HomeScreen";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore } from "../packs/packStore";

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
});

/** presses a button the way a pointer or the keyboard does: it takes focus, then activates. */
const press = (button: HTMLElement) => { button.focus(); fireEvent.click(button); };


/** a folder card's menu item, opened from its More button. */
const folderItem = (name: string, item: string) => {
  fireEvent.click(screen.getByRole("button", { name: `More for ${name}` }));
  return screen.getByRole("menuitem", { name: item });
};

test.each(["paths", "autos"] as const)("renaming a folder of %s returns focus to the renamed folder's Rename button", (section) => {
  useProjectStore.getState().createFolder(section, "Practice");
  render(<HomeScreen />);
  press(folderItem("Practice", "Rename"));
  const field = screen.getByRole("textbox", { name: "Folder name" });
  fireEvent.change(field, { target: { value: "Finals" } });
  fireEvent.keyDown(field, { key: "Enter" });
  expect(screen.queryByRole("dialog")).toBeNull();
  expect(screen.getByRole("button", { name: "More for Finals" })).toHaveFocus();
});

test("cancelling a folder rename returns focus to its Rename button", () => {
  useProjectStore.getState().createFolder("paths", "Practice");
  render(<HomeScreen />);
  press(folderItem("Practice", "Rename"));
  fireEvent.click(within(screen.getByRole("dialog")).getByRole("button", { name: "Cancel" }));
  expect(screen.getByRole("button", { name: "More for Practice" })).toHaveFocus();
});

test("deleting a folder hands focus to the next folder, the one before it, then New folder", () => {
  for (const name of ["A", "B", "C"]) useProjectStore.getState().createFolder("paths", name);
  render(<HomeScreen />);
  const remove = (name: string) => {
    press(folderItem(name, "Delete folder"));
    fireEvent.click(screen.getByRole("button", { name: "Delete folder" }));
  };
  remove("B");
  expect(screen.getByRole("button", { name: "Open folder C" })).toHaveFocus();
  remove("C");
  expect(screen.getByRole("button", { name: "Open folder A" })).toHaveFocus();
  remove("A");
  expect(screen.getByRole("button", { name: "new path folder" })).toHaveFocus();
});

test("deleting a card hands focus to the next card's menu, the one before it, then New", () => {
  for (const name of ["One", "Two", "Three"]) useProjectStore.getState().newAuto(name);
  render(<HomeScreen />);
  const card = (name: string) => screen.getByText(name).closest<HTMLElement>("[data-testid^='card-']")!;
  const remove = (name: string) => {
    press(within(card(name)).getByRole("button", { name: /^More for / }));
    fireEvent.click(screen.getByRole("menuitem", { name: "Delete" }));
    fireEvent.click(within(screen.getByRole("dialog")).getByRole("button", { name: "Delete auto" }));
  };
  remove("Two");
  expect(within(card("Three")).getByRole("button", { name: /^More for / })).toHaveFocus();
  remove("Three");
  expect(within(card("One")).getByRole("button", { name: /^More for / })).toHaveFocus();
  remove("One");
  expect(screen.getByRole("button", { name: "new auto" })).toHaveFocus();
});

test("a rename the search no longer matches hands focus to the next shown folder, the one before it, then New folder", () => {
  for (const name of ["Qual 1", "Other", "Qual 2", "Qual 3"]) useProjectStore.getState().createFolder("paths", name);
  render(<HomeScreen />);
  fireEvent.change(screen.getByLabelText("Search paths"), { target: { value: "qual" } });
  const rename = (from: string, to: string) => {
    press(folderItem(from, "Rename"));
    const field = screen.getByRole("textbox", { name: "Folder name" });
    fireEvent.change(field, { target: { value: to } });
    fireEvent.keyDown(field, { key: "Enter" });
  };
  // "Other" is hidden by the search, so the next shown folder after Qual 1 is Qual 2.
  rename("Qual 1", "Finals");
  expect(screen.queryByRole("button", { name: "Open folder Finals" })).toBeNull();
  expect(screen.getByRole("button", { name: "Open folder Qual 2" })).toHaveFocus();
  rename("Qual 3", "Semis");
  expect(screen.getByRole("button", { name: "Open folder Qual 2" })).toHaveFocus();
  rename("Qual 2", "Worlds");
  expect(screen.getByRole("button", { name: "new path folder" })).toHaveFocus();
  // a rename the search still matches keeps focus on the renamed folder.
  fireEvent.change(screen.getByLabelText("Search paths"), { target: { value: "s" } });
  rename("Semis", "Scrims");
  expect(screen.getByRole("button", { name: "More for Scrims" })).toHaveFocus();
});
