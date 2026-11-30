import { beforeEach, expect, test } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { DocSwitch } from "./QuickSwitch";
import { useAppUiStore } from "./appUiStore";
import { useKeybindStore } from "../features/keybinds/keybindStore";
import { useRecentDocuments } from "./recentDocuments";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { usePackStore } from "../features/packs/packStore";
import { PRESET_DOCS } from "../features/packs/presets";
import { useProjectStore } from "../workspace/projectStore";
import { autoMeta, checkCount, formatDuration } from "../features/home/documentSummary";

const path = (id: string, name: string) => ({ id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.5, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}0`, x: 1, y: 1, heading: "any" as const }] });

beforeEach(() => {
  localStorage.clear();
  useAppUiStore.setState({ settingsOpen: false, settingsTab: undefined, quickSwitchOpen: false });
  useEditorStore.setState({ screen: { view: "path", id: "a" } });
  useProjectStore.setState({ paths: { a: path("a", "Alpha"), b: path("b", "Bravo"), c: path("c", "Charlie") }, autos: {} });
  useRecentDocuments.setState({ recent: { path: ["b", "a"], auto: [], pack: [] } });
});

const openSwitch = () => {
  render(<DocSwitch kind="path" id="a" name="Alpha" />);
  fireEvent.click(screen.getByRole("button", { name: "Alpha" }));
  return screen.getByRole("dialog", { name: "Switch path" });
};

test("the switch lists Recent, then every other path by name, and marks the open one", () => {
  const dialog = within(openSwitch());
  expect(dialog.getByRole("textbox", { name: "Search paths" })).toHaveFocus();
  expect(dialog.getByRole("textbox", { name: "Search paths" })).toHaveAttribute("placeholder", "Switch to a path…");
  fireEvent.click(dialog.getByRole("button", { name: "List view" }));
  const region = dialog.getByRole("region", { name: "Recent" });
  const rows = (element: HTMLElement) => [...element.querySelectorAll<HTMLElement>("[data-switch-item]")];
  expect(rows(region).map((row) => row.querySelector(".quick-switch__name")?.textContent)).toEqual(["Bravo", "Alpha"]);
  expect(rows(dialog.getByRole("region", { name: "All paths" }))).toHaveLength(1);
  const open = rows(region)[1];
  expect(open).toHaveAttribute("aria-current", "page");
  expect(within(open).getByRole("img", { name: "Open now" })).toBeInTheDocument();
  // the list names each path, with no thumbnail, no waypoint count and no footer of keys.
  expect(open).not.toHaveTextContent(/waypoint/);
  expect(open.querySelector(".quick-switch__thumb")).toBeNull();
  expect(dialog.queryByText("All paths on Home")).toBeNull();
  expect(dialog.queryByText("move")).toBeNull();
});

test("a search shows one Matches group, or says nothing matches", () => {
  const dialog = within(openSwitch());
  const search = dialog.getByRole("textbox", { name: "Search paths" });
  fireEvent.change(search, { target: { value: "CHAR" } });
  expect(within(dialog.getByRole("region", { name: "Matches" })).getAllByRole("button")).toHaveLength(1);
  fireEvent.change(search, { target: { value: "zulu" } });
  expect(dialog.getByText('No paths match "zulu".')).toBeInTheDocument();
});

test("arrow keys move the highlight, Enter opens it and Escape closes the switch", () => {
  const dialog = openSwitch();
  const search = within(dialog).getByRole("textbox", { name: "Search paths" });
  fireEvent.keyDown(search, { key: "ArrowDown" });
  fireEvent.keyDown(search, { key: "ArrowDown" });
  fireEvent.keyDown(search, { key: "Enter" });
  expect(useEditorStore.getState().screen).toEqual({ view: "path", id: "c" });
  expect(useAppUiStore.getState().quickSwitchOpen).toBe(false);
  act(() => useAppUiStore.getState().setQuickSwitch(true));
  fireEvent.keyDown(screen.getByRole("textbox", { name: "Search paths" }), { key: "Escape" });
  expect(screen.queryByRole("dialog")).toBeNull();
  expect(screen.getByRole("button", { name: "Alpha" })).toHaveFocus();
});

test("Ctrl+B toggles the switch and its view choice is kept", () => {
  render(<DocSwitch kind="path" id="a" name="Alpha" />);
  fireEvent.keyDown(window, { key: "b", code: "KeyB", ctrlKey: true });
  const dialog = within(screen.getByRole("dialog", { name: "Switch path" }));
  expect(dialog.getByRole("button", { name: "Thumbnail view" })).toHaveAttribute("aria-pressed", "true");
  fireEvent.click(dialog.getByRole("button", { name: "List view" }));
  expect(localStorage.getItem("tempo-quick-switch-view:path")).toBe("list");
  fireEvent.keyDown(window, { key: "b", code: "KeyB", ctrlKey: true });
  expect(screen.queryByRole("dialog")).toBeNull();
});

test("a list key bound without Ctrl types into a text field instead of toggling the switch", () => {
  useKeybindStore.setState({ overrides: { "global.toggleList": ["b"] } });
  try {
    render(<><DocSwitch kind="path" id="a" name="Alpha" /><input aria-label="Notes" /></>);
    const notes = screen.getByRole("textbox", { name: "Notes" });
    expect(fireEvent.keyDown(notes, { key: "b", code: "KeyB" })).toBe(true);
    expect(screen.queryByRole("dialog")).toBeNull();
    fireEvent.keyDown(document.body, { key: "b", code: "KeyB" });
    expect(screen.getByRole("dialog", { name: "Switch path" })).toBeInTheDocument();
    // the same key on one of the switch's buttons closes it.
    fireEvent.keyDown(screen.getByRole("button", { name: "List view" }), { key: "b", code: "KeyB" });
    expect(screen.queryByRole("dialog")).toBeNull();
  } finally {
    useKeybindStore.setState({ overrides: {} });
  }
});

test("New path creates a uniquely named path and opens it", () => {
  useProjectStore.setState({ paths: { ...useProjectStore.getState().paths, n: path("n", "New Path") } });
  const dialog = within(openSwitch());
  fireEvent.click(dialog.getByRole("button", { name: "New path" }));
  const created = Object.values(useProjectStore.getState().paths).find((entry) => entry.name === "New Path 2");
  expect(created).toBeDefined();
  expect(useEditorStore.getState().screen).toEqual({ view: "path", id: created!.id });
});

test("the game pack switch is one list with Import and the active field named", () => {
  usePackStore.setState({ packs: {}, activePackId: null });
  const one = usePackStore.getState().newPack("One");
  const two = usePackStore.getState().newPack("Two");
  usePackStore.setState({ activePackId: two.id });
  render(<DocSwitch kind="pack" id={one.id} name="One" />);
  fireEvent.click(screen.getByRole("button", { name: "One" }));
  const dialog = within(screen.getByRole("dialog", { name: "Switch game pack" }));
  expect(dialog.queryByRole("heading")).toBeNull();
  expect(dialog.getByRole("button", { name: "Import" })).toBeInTheDocument();
  expect(dialog.queryByText("Paths and autos use the active field")).toBeNull();
  const rows = dialog.getAllByRole("button").filter((button) => button.classList.contains("quick-switch__row"));
  expect(rows.map((row) => row.querySelector(".quick-switch__name")?.textContent)).toEqual(["One", "Two"]);
  expect(rows[1].querySelector(".quick-switch__meta")).toHaveTextContent(/^Active field/);
  expect(dialog.queryByText(/Read-only|bundled/)).toBeNull();
});

test("Restore default packs shows while a default is missing and adds it back", () => {
  usePackStore.setState({ packs: {}, activePackId: null });
  const one = usePackStore.getState().newPack("One");
  render(<DocSwitch kind="pack" id={one.id} name="One" />);
  fireEvent.click(screen.getByRole("button", { name: "One" }));
  const dialog = within(screen.getByRole("dialog", { name: "Switch game pack" }));
  fireEvent.click(dialog.getByRole("button", { name: "Restore default packs" }));
  expect(Object.keys(usePackStore.getState().packs).sort()).toEqual([one.id, ...PRESET_DOCS.map((doc) => doc.id)].sort());
  expect(dialog.queryByRole("button", { name: "Restore default packs" })).toBeNull();
});

test("auto summaries count checks at any depth and show durations to a tenth of a second", () => {
  const root = { kind: "group" as const, id: "r", type: "sequence" as const, children: [
    { kind: "wait" as const, id: "w", seconds: 1 },
    { kind: "group" as const, id: "g", type: "parallel" as const, children: [
      { kind: "check" as const, id: "c", sensorId: "s", yes: { kind: "wait" as const, id: "y", seconds: 1 }, no: null },
    ] },
  ] };
  expect(checkCount(root as never)).toBe(1);
  expect(autoMeta({ id: "x", name: "X", createdAt: 0, updatedAt: 0, root } as never)).toBe("2 steps · 1 check");
  expect(formatDuration(10.08)).toBe("10.1 s");
});

test("a row's Rename names a closed path in the workspace and the open one through its editor", () => {
  useEditorStore.getState().loadProject(useProjectStore.getState().paths.a);
  const dialog = within(openSwitch());
  fireEvent.click(dialog.getByRole("button", { name: "List view" }));
  const rename = (name: string, to: string) => {
    fireEvent.click(dialog.getByRole("button", { name: `Actions for ${name}` }));
    fireEvent.click(screen.getByRole("menuitem", { name: "Rename" }));
    const field = screen.getByRole("textbox", { name: "Name" });
    expect(field).toHaveValue(name);
    fireEvent.change(field, { target: { value: to } });
    fireEvent.keyDown(field, { key: "Enter" });
  };
  rename("Bravo", "Bravo Two");
  expect(useProjectStore.getState().paths.b.name).toBe("Bravo Two");
  rename("Alpha", "Alpha Two");
  expect(useEditorStore.getState().pathName).toBe("Alpha Two");
});

test("keys pressed in the switch stay in it, so Delete never removes the selected waypoint behind it", () => {
  useEditorStore.getState().loadProject({ ...useProjectStore.getState().paths.a,
    waypoints: [{ id: "w0", x: 1, y: 1, heading: "any" }, { id: "w1", x: 3, y: 1, heading: "any" }] });
  useEditorStore.getState().select(1);
  const seen: string[] = [];
  const listen = (event: KeyboardEvent) => { seen.push(event.key); };
  window.addEventListener("keydown", listen);
  try {
    const dialog = within(openSwitch());
    fireEvent.keyDown(dialog.getByRole("button", { name: "List view" }), { key: "Delete" });
    fireEvent.keyDown(dialog.getByRole("button", { name: "List view" }), { key: "Delete", ctrlKey: true });
    expect(seen).toEqual([]);
    expect(useEditorStore.getState().waypoints).toHaveLength(2);
    // the app's zoom keys still reach the window.
    fireEvent.keyDown(dialog.getByRole("textbox", { name: "Search paths" }), { key: "=", ctrlKey: true });
    expect(seen).toEqual(["="]);
    fireEvent.keyDown(dialog.getByRole("textbox", { name: "Search paths" }), { key: "b", ctrlKey: true });
    expect(useAppUiStore.getState().quickSwitchOpen).toBe(false);
  } finally { window.removeEventListener("keydown", listen); }
});

test("Ctrl+B closing the switch hands focus back to the document name", () => {
  openSwitch();
  expect(screen.getByRole("textbox", { name: "Search paths" })).toHaveFocus();
  fireEvent.keyDown(screen.getByRole("textbox", { name: "Search paths" }), { key: "b", ctrlKey: true });
  expect(useAppUiStore.getState().quickSwitchOpen).toBe(false);
  expect(screen.getByRole("button", { name: "Alpha" })).toHaveFocus();
});
