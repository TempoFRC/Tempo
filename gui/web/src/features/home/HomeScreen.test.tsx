import { afterEach, beforeEach, vi } from "vitest";
import { render, screen, fireEvent, within, act } from "@testing-library/react";
import { HomeScreen } from "./HomeScreen";
import { PracticeStageContext } from "../../app/shellMain";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore, packDocFromGamePack } from "../packs/packStore";
import { PRESETS } from "../packs/presets";
import * as thumbnail from "./FieldThumb";

afterEach(() => {
  act(() => setWorkspaceActivity("workspace"));
  vi.restoreAllMocks(); vi.unstubAllGlobals();
});

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  // seed two paths + one auto directly
  useProjectStore.getState().newPath("Depot Run");
  useProjectStore.getState().newPath("Center Rush");
  useProjectStore.getState().newAuto("Depot Sweep");
});


/** a folder card's menu item, opened from its More button. */
const folderItem = (name: string, item: string) => {
  fireEvent.click(screen.getByRole("button", { name: `More for ${name}` }));
  return screen.getByRole("menuitem", { name: item });
};

test("renders a card per path and per auto", () => {
  render(<HomeScreen />);
  expect(screen.queryByText("Edit layout")).toBeNull();
  expect(screen.getByText("Depot Run")).toBeInTheDocument();
  expect(screen.getByText("Center Rush")).toBeInTheDocument();
  expect(screen.getByText("Depot Sweep")).toBeInTheDocument();
});

test("an empty list names the state, with what its kind of item is and which button makes one behind its \"?\"", () => {
  useProjectStore.setState({ paths: {}, autos: {} });
  render(<HomeScreen />);
  expect(screen.getByText("No paths")).toHaveTextContent(/^No paths\?$/);
  expect(screen.getByText("No autos")).toHaveTextContent(/^No autos\?$/);
  expect(screen.getByRole("note", { name: "A path is one drive across the field. Press New path to draw one." })).toBeInTheDocument();
  expect(screen.getByRole("note", { name: "An auto is the steps the robot runs in autonomous. Press New auto to build one." })).toBeInTheDocument();
});

test("empty paths and autos both show the field", () => {
  render(<HomeScreen />);
  const path = Object.values(useProjectStore.getState().paths)[0];
  const auto = Object.values(useProjectStore.getState().autos)[0];
  for (const project of [path, auto]) {
    expect(within(screen.getByTestId(`card-${project.id}`)).getByRole("img")).toBeInTheDocument();
  }
  expect(screen.queryByText("No steps")).toBeNull();
});

test("home previews do not treat saved samples as current after the field changes", () => {
  const draw = vi.spyOn(thumbnail, "FieldThumb");
  const pathId = idOf("Depot Run");
  useProjectStore.getState().updatePath(pathId, { waypoints: [
    { x: 1, y: 2, heading: "any" }, { x: 4, y: 3, heading: "any" },
  ], thumb: { samples: [0, 1, 2, 0, 0, 1, 3, 7, 0, 0, 2, 4, 3, 0, 0] } });
  const auto = Object.values(useProjectStore.getState().autos)[0];
  useProjectStore.getState().updateAuto(auto.id, {
    root: { ...auto.root, children: [{ kind: "composer", id: "drive", composerId: pathId }] },
  });
  const pack = packDocFromGamePack({ ...PRESETS[0], id: "field" });
  usePackStore.setState({ packs: { field: pack }, activePackId: pack.id });
  render(<HomeScreen />);
  act(() => usePackStore.setState({ packs: { field: { ...pack, updatedAt: pack.updatedAt + 1 } } }));
  const latest = draw.mock.calls.filter(([props]) => props.label === "Paths in Depot Sweep").at(-1)![0];
  expect(latest.routes?.[0].samples).toBeNull();
});

test("the project lists hold only paths and autos", () => {
  render(<HomeScreen />);
  const projects = screen.getByRole("main", { name: "Projects" });
  expect(within(projects).getAllByRole("region").map((region) => region.getAttribute("aria-label"))).toEqual(["Paths", "Autos"]);
  expect(within(projects).getByRole("button", { name: "new path" })).toBeInTheDocument();
  expect(within(projects).getByRole("button", { name: "new auto" })).toBeInTheDocument();
  expect(screen.queryByRole("region", { name: "Reactive autos" })).toBeNull();
  expect(screen.queryByRole("button", { name: /reactive auto/i })).toBeNull();
  expect(screen.queryByText(/reactive/i)).toBeNull();
});

test("search filters the paths section", () => {
  render(<HomeScreen />);
  fireEvent.change(screen.getByLabelText(/search paths/i), { target: { value: "center" } });
  expect(screen.queryByText("Depot Run")).toBeNull();
  expect(screen.getByText("Center Rush")).toBeInTheDocument();
});

// navigation is asserted through the editor store's screen. A spy on the
// destructured `navigate` import would not see the live binding esbuild emits.
const layouts = ["together", "tabs"] as const;
const kinds = [
  { section: "paths", entity: "path", label: "Paths", base: "New Path", field: "Path name" },
  { section: "autos", entity: "auto", label: "Autos", base: "New Auto", field: "Auto name" },
] as const;
type Kind = typeof kinds[number];
const cases = layouts.flatMap((layout) => kinds.map((kind) => [`${kind.entity} in the ${layout} layout`, layout, kind] as const));
/** renders Home in `layout` with the column for `kind` on screen and returns that column. */
const homeShowing = (layout: typeof layouts[number], kind: Kind) => {
  useSettingsStore.getState().update({ homeLayout: layout });
  localStorage.setItem("tempo-home-tab", kind.section);
  render(<HomeScreen />);
  return within(screen.getByRole("region", { name: kind.label }));
};
const projectNames = (kind: Kind) => Object.values<{ name: string }>(useProjectStore.getState()[kind.section]).map((item) => item.name);

test.each(cases)("New %s stays on Home", (_, layout, kind) => {
  const column = homeShowing(layout, kind);
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  expect(projectNames(kind)).toContain(kind.base);
  expect(useEditorStore.getState().screen).toEqual({ view: "home" });
});

test.each(cases)("New %s focuses the new card's name with the default selected", (_, layout, kind) => {
  const column = homeShowing(layout, kind);
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  const field = column.getByRole<HTMLInputElement>("textbox", { name: kind.field });
  expect(field).toHaveFocus();
  expect(field.value).toBe(kind.base);
  expect([field.selectionStart, field.selectionEnd]).toEqual([0, kind.base.length]);
  fireEvent.change(field, { target: { value: "Amp Side" } });
  fireEvent.keyDown(field, { key: "Enter" });
  expect(column.queryByRole("textbox", { name: kind.field })).toBeNull();
  expect(projectNames(kind)).toContain("Amp Side");
  expect(projectNames(kind)).not.toContain(kind.base);
  expect(column.getByRole("button", { name: "Open Amp Side" })).toHaveFocus();
  fireEvent.click(column.getByRole("button", { name: "Open Amp Side" }));
  const created = Object.values<{ id: string; name: string }>(useProjectStore.getState()[kind.section]).find((item) => item.name === "Amp Side")!;
  expect(useEditorStore.getState().screen).toEqual({ view: kind.entity, id: created.id });
});

test.each(cases)("repeated New %s adds uniquely named items, confirming each open name", (_, layout, kind) => {
  const column = homeShowing(layout, kind);
  const add = () => fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  add();
  fireEvent.change(column.getByRole("textbox", { name: kind.field }), { target: { value: "First" } });
  add();
  add();
  add();
  expect(column.getAllByRole("textbox", { name: kind.field })).toHaveLength(1);
  expect(projectNames(kind).filter((name) => name === "First" || name.startsWith(kind.base)).sort())
    .toEqual(["First", kind.base, `${kind.base} 2`, `${kind.base} 3`]);
  expect(column.getByRole("textbox", { name: kind.field })).toHaveValue(`${kind.base} 3`);
  expect(useEditorStore.getState().screen).toEqual({ view: "home" });
});

test.each(cases)("Enter, blur and Escape on the name of a new %s", (_, layout, kind) => {
  const column = homeShowing(layout, kind);
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  const typed = column.getByRole("textbox", { name: kind.field });
  fireEvent.change(typed, { target: { value: "  Blurred  " } });
  fireEvent.blur(typed);
  expect(projectNames(kind)).toContain("Blurred");
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  const escaped = column.getByRole("textbox", { name: kind.field });
  fireEvent.change(escaped, { target: { value: "Discarded" } });
  fireEvent.keyDown(escaped, { key: "Escape" });
  expect(projectNames(kind)).toContain(kind.base);
  expect(projectNames(kind)).not.toContain("Discarded");
  expect(column.getByRole("button", { name: `Open ${kind.base}` })).toHaveFocus();
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  const cleared = column.getByRole("textbox", { name: kind.field });
  fireEvent.change(cleared, { target: { value: "   " } });
  fireEvent.keyDown(cleared, { key: "Enter" });
  expect(projectNames(kind)).toContain(`${kind.base} 2`);
});

test("New clears the column's search so the new card is on screen", () => {
  render(<HomeScreen />);
  fireEvent.change(screen.getByLabelText("Search paths"), { target: { value: "depot" } });
  fireEvent.click(screen.getByRole("button", { name: "new path" }));
  expect(screen.getByLabelText("Search paths")).toHaveValue("");
  expect(screen.getByRole("textbox", { name: "Path name" })).toHaveFocus();
});

const idOf = (name: string) =>
  Object.values(useProjectStore.getState().paths).find((p) => p.name === name)!.id;

test("delete via card menu removes the card and shows empty state at zero", () => {
  render(<HomeScreen />);
  for (const name of ["Depot Run", "Center Rush"]) {
    fireEvent.click(within(screen.getByTestId(`card-${idOf(name)}`)).getByLabelText(/^More for /));
    fireEvent.click(screen.getByText("Delete"));       // menu row
    fireEvent.click(screen.getByText("Delete path"));  // confirm button
  }
  expect(screen.getByText(/^no paths$/i)).toBeInTheDocument();
});

test("duplicate via card menu adds a copy of a path or an auto and stays on the home screen", () => {
  render(<HomeScreen />);
  const trigger = within(screen.getByTestId(`card-${idOf("Depot Run")}`)).getByRole("button", { name: /^More for / });
  fireEvent.click(trigger);
  fireEvent.click(screen.getByRole("menuitem", { name: "Duplicate" }));
  const copy = Object.values(useProjectStore.getState().paths).find((p) => p.name === "Depot Run copy")!;
  expect(copy.waypoints).toEqual(useProjectStore.getState().paths[idOf("Depot Run")].waypoints);
  // the copy's card sits right after the original's.
  expect(screen.getByTestId(`card-${idOf("Depot Run")}`).nextElementSibling).toBe(screen.getByTestId(`card-${copy.id}`));
  expect(screen.queryByRole("menu")).toBeNull();
  expect(trigger).toHaveFocus();
  expect(useEditorStore.getState().screen.view).toBe("home");

  const auto = Object.values(useProjectStore.getState().autos)[0];
  fireEvent.click(within(screen.getByTestId(`card-${auto.id}`)).getByRole("button", { name: /^More for / }));
  fireEvent.click(screen.getByRole("menuitem", { name: "Duplicate" }));
  const autoCopy = Object.values(useProjectStore.getState().autos).find((a) => a.name === `${auto.name} copy`)!;
  expect(autoCopy.root.children.map((c) => c.kind)).toEqual(auto.root.children.map((c) => c.kind));
  expect(screen.getByTestId(`card-${autoCopy.id}`)).toBeInTheDocument();
});

test("select mode checks cards instead of opening them and deletes the checked ones together", () => {
  const sweep = Object.values(useProjectStore.getState().autos)[0];
  useProjectStore.getState().updateAuto(sweep.id, { root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "composer", id: "d", composerId: idOf("Depot Run") },
  ] } });
  useProjectStore.getState().newPath("Spare");
  render(<HomeScreen />);
  const paths = within(screen.getByRole("region", { name: "Paths" }));
  fireEvent.click(paths.getByRole("button", { name: "select paths" }));
  expect(paths.getByRole("button", { name: "Delete" })).toBeDisabled();
  expect(paths.queryByRole("button", { name: /^More for / })).toBeNull();
  fireEvent.click(paths.getByRole("button", { name: "Select Depot Run" }));
  fireEvent.click(paths.getByRole("button", { name: "Select Center Rush" }));
  expect(paths.getByRole("button", { name: "Select Depot Run" })).toHaveAttribute("aria-pressed", "true");
  expect(paths.getByRole("button", { name: "Select Spare" })).toHaveAttribute("aria-pressed", "false");
  expect(useEditorStore.getState().screen.view).toBe("home");
  // the autos column keeps its own mode.
  expect(screen.getByRole("button", { name: "select autos" })).toBeInTheDocument();

  expect(paths.getByRole("status")).toHaveTextContent("2 selected");
  fireEvent.click(paths.getByRole("button", { name: "Delete 2 paths" }));
  const dialog = screen.getByRole("dialog", { name: "Delete 2 paths?" });
  expect(dialog).toHaveTextContent('"Depot Run" and "Center Rush" will be removed. Used by "Depot Sweep".');
  fireEvent.click(within(dialog).getByRole("button", { name: "Delete 2 paths" }));
  expect(Object.values(useProjectStore.getState().paths).map((p) => p.name)).toEqual(["Spare"]);
  expect(paths.getByRole("button", { name: "select paths" })).toBeInTheDocument();
  expect(paths.getByRole("button", { name: "Open Spare" })).toBeInTheDocument();
});

test("select all takes the cards on screen, and Escape leaves select mode", () => {
  render(<HomeScreen />);
  const paths = within(screen.getByRole("region", { name: "Paths" }));
  fireEvent.change(screen.getByLabelText(/search paths/i), { target: { value: "depot" } });
  fireEvent.click(paths.getByRole("button", { name: "select paths" }));
  fireEvent.click(paths.getByRole("button", { name: "Select all" }));
  expect(paths.getByRole("button", { name: "Select all" })).toBeDisabled();
  fireEvent.click(paths.getByRole("button", { name: "Delete 1 path" }));
  const dialog = screen.getByRole("dialog", { name: "Delete 1 path?" });
  expect(dialog).toHaveTextContent('"Depot Run" will be removed. This cannot be undone.');
  fireEvent.click(within(dialog).getByRole("button", { name: "Cancel" }));
  // closing the dialog keeps select mode.
  expect(paths.getByRole("button", { name: "Cancel selecting paths" })).toBeInTheDocument();
  fireEvent.keyDown(document, { key: "Escape" });
  expect(paths.getByRole("button", { name: "select paths" })).toBeInTheDocument();
  expect(Object.keys(useProjectStore.getState().paths)).toHaveLength(2);
});

test("Delete N counts only the checked cards on screen, and a folder starts its selection over", () => {
  useProjectStore.getState().createFolder("paths", "Practice");
  const inside = useProjectStore.getState().newPath("Practice Run");
  useProjectStore.getState().moveToFolder("paths", inside.id, "Practice");
  render(<HomeScreen />);
  const paths = within(screen.getByRole("region", { name: "Paths" }));
  fireEvent.click(paths.getByRole("button", { name: "select paths" }));
  fireEvent.click(paths.getByRole("button", { name: "Select Depot Run" }));
  fireEvent.click(paths.getByRole("button", { name: "Select Center Rush" }));
  // a search that hides a checked card leaves it out of the count.
  fireEvent.change(screen.getByLabelText(/search paths/i), { target: { value: "depot" } });
  expect(paths.getByRole("button", { name: "Delete 1 path" })).toBeInTheDocument();
  fireEvent.change(screen.getByLabelText(/search paths/i), { target: { value: "" } });
  expect(paths.getByRole("button", { name: "Delete 2 paths" })).toBeInTheDocument();
  fireEvent.click(paths.getByRole("button", { name: "Open folder Practice" }));
  expect(paths.getByRole("button", { name: "Delete" })).toBeDisabled();
  fireEvent.click(paths.getByRole("button", { name: "Select Practice Run" }));
  fireEvent.click(paths.getByRole("button", { name: /^Back to all paths|All paths/ }));
  expect(paths.getByRole("button", { name: "Delete" })).toBeDisabled();
  expect(paths.getByRole("button", { name: "Select Depot Run" })).toHaveAttribute("aria-pressed", "false");
});

test("Escape leaves select mode only in the column holding focus", () => {
  render(<HomeScreen />);
  const paths = within(screen.getByRole("region", { name: "Paths" }));
  const autos = within(screen.getByRole("region", { name: "Autos" }));
  fireEvent.click(paths.getByRole("button", { name: "select paths" }));
  fireEvent.click(autos.getByRole("button", { name: "select autos" }));
  fireEvent.keyDown(paths.getByRole("button", { name: "Select Depot Run" }), { key: "Escape" });
  expect(paths.getByRole("button", { name: "select paths" })).toBeInTheDocument();
  expect(autos.getByRole("button", { name: "Cancel selecting autos" })).toBeInTheDocument();
});

test("deleting a folder names the autos that use what is inside it", () => {
  useProjectStore.getState().createFolder("paths", "Practice");
  useProjectStore.getState().moveToFolder("paths", idOf("Depot Run"), "Practice");
  const sweep = Object.values(useProjectStore.getState().autos)[0];
  useProjectStore.getState().updateAuto(sweep.id, { root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "composer", id: "d", composerId: idOf("Depot Run") },
  ] } });
  render(<HomeScreen />);
  fireEvent.click(folderItem("Practice", "Delete folder"));
  expect(screen.getByRole("dialog", { name: "Delete folder?" })).toHaveTextContent('Used by "Depot Sweep".');
});

test("deleting an auto another auto runs names the one that runs it", () => {
  const sweep = Object.values(useProjectStore.getState().autos)[0];
  const host = useProjectStore.getState().newAuto("Host");
  useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "setlist", id: "s", setlistId: sweep.id },
  ] } });
  render(<HomeScreen />);
  fireEvent.click(within(screen.getByTestId(`card-${sweep.id}`)).getByRole("button", { name: /^More for / }));
  fireEvent.click(screen.getByRole("menuitem", { name: "Delete" }));
  expect(screen.getByRole("dialog", { name: "Delete auto?" })).toHaveTextContent('"Depot Sweep" will be removed. Used by "Host".');
});

test("search with no matching paths shows no-matches message, not empty-state CTA", () => {
  render(<HomeScreen />);
  fireEvent.change(screen.getByLabelText(/search paths/i), { target: { value: "xyzzy" } });
  expect(screen.queryByText(/^no paths$/i)).toBeNull();
  expect(screen.getByText(/no matches for "xyzzy"/i)).toBeInTheDocument();
});

test("an auto card counts its steps, so a Wait is not reported as a path", () => {
  // A root child can be a wait, so counting children as paths misreports.
  const auto = Object.values(useProjectStore.getState().autos)[0];
  const [pathId] = Object.keys(useProjectStore.getState().paths);
  useProjectStore.getState().updateAuto(auto.id, {
    root: { ...auto.root, children: [
      { kind: "composer", id: "c1", composerId: pathId },
      { kind: "wait", id: "w1", seconds: 1 },
    ] },
  });
  render(<HomeScreen />);
  expect(screen.getByText("2 steps")).toBeInTheDocument();
  expect(screen.queryByText("2 paths")).toBeNull();
  const preview = within(screen.getByTestId(`card-${auto.id}`));
  expect(preview.getByRole("img", { name: "Paths in Depot Sweep" })).toBeInTheDocument();
});

test("an auto card previews referenced paths and updates when a path is removed", () => {
  const auto = Object.values(useProjectStore.getState().autos)[0];
  const pathId = idOf("Depot Run");
  useProjectStore.getState().updatePath(pathId, { waypoints: [
    { x: 1, y: 2, heading: "any" }, { x: 4, y: 3, heading: "any" },
  ] });
  useProjectStore.getState().updateAuto(auto.id, {
    root: { ...auto.root, children: [{ kind: "composer", id: "drive", composerId: pathId }] },
  });
  render(<HomeScreen />);
  const card = within(screen.getByTestId(`card-${auto.id}`));
  expect(card.getByRole("img", { name: "Paths in Depot Sweep" })).toBeInTheDocument();
  act(() => useProjectStore.getState().deletePath(pathId));
  expect(card.getByRole("img", { name: "Paths in Depot Sweep" })).toBeInTheDocument();
});

test("nested auto thumbnails follow path edits and changes to the referenced auto", () => {
  const draw = vi.spyOn(thumbnail, "FieldThumb");
  const root = Object.values(useProjectStore.getState().autos)[0];
  const child = useProjectStore.getState().newAuto("Collect");
  const pathId = idOf("Depot Run");
  useProjectStore.getState().updatePath(pathId, { waypoints: [
    { x: 1, y: 2, heading: "any" }, { x: 4, y: 3, heading: "any", poseId: "target" },
  ], thumb: { samples: [0, 1, 2, 0, 0, 1, 4, 3, 0, 0] } });
  useProjectStore.getState().updateAuto(child.id, {
    root: { ...child.root, children: [{ kind: "composer", id: "drive", composerId: pathId }] },
  });
  useProjectStore.getState().updateAuto(root.id, {
    root: { ...root.root, children: [{ kind: "setlist", id: "collect", setlistId: child.id }] },
  });
  render(<HomeScreen />);
  const latest = () => draw.mock.calls.filter(([props]) => props.label === "Paths in Depot Sweep").at(-1)![0];
  expect(latest().routes?.[0].samples).toBeNull();
  act(() => useProjectStore.getState().applyPose({ id: "target", x: 6, y: 5, headingRad: 0 }));
  expect(latest().routes?.[0].samples).toBeNull();
  expect(latest().routes?.[0].waypoints[1]).toMatchObject({ x: 6, y: 5 });
  act(() => useProjectStore.getState().updateAuto(child.id, { root: { ...child.root, children: [] } }));
  expect(within(screen.getByTestId(`card-${root.id}`)).getByRole("img")).toBeInTheDocument();
  expect(latest().routes).toEqual([]);
});

test("auto thumbnails follow the app's active pack", () => {
  const draw = vi.spyOn(thumbnail, "FieldThumb");
  const active = packDocFromGamePack({ ...PRESETS[0], id: "active" });
  const selected = packDocFromGamePack({ ...PRESETS[0], id: "selected", fieldLen: 20, fieldWid: 10 });
  usePackStore.setState({ packs: { active, selected }, activePackId: active.id });
  render(<HomeScreen />);
  const latest = () => draw.mock.calls.filter(([props]) => props.label === "Paths in Depot Sweep").at(-1)![0];
  expect(latest()).toMatchObject({ fieldLen: PRESETS[0].fieldLen, fieldWid: PRESETS[0].fieldWid, pack: { id: active.id } });
  act(() => usePackStore.getState().setActivePack(selected.id));
  expect(latest()).toMatchObject({ fieldLen: 20, fieldWid: 10, pack: { id: selected.id } });
  act(() => usePackStore.getState().setPackToml(selected.id, selected.toml.replace("lengthM = 20", "lengthM = 18")));
  expect(latest()).toMatchObject({ fieldLen: 18, fieldWid: 10, pack: { id: selected.id } });
});

test.each(["paths", "autos"] as const)("new projects stay inside the opened %s folder", (section) => {
  useProjectStore.getState().createFolder(section, "Practice");
  render(<HomeScreen />);
  const label = section === "paths" ? "Paths" : "Autos";
  const noun = section === "paths" ? "path" : "auto";
  const collection = within(screen.getByRole("region", { name: label }));
  fireEvent.click(collection.getByRole("button", { name: "Open folder Practice" }));
  expect(collection.getByText(`No ${label.toLowerCase()} in this folder`)).toBeInTheDocument();
  fireEvent.click(collection.getByRole("button", { name: `new ${noun}` }));
  const projects = Object.values<{ id: string; name: string; folder?: string | null }>(useProjectStore.getState()[section]);
  const created = projects.find((project) => project.name === (section === "paths" ? "New Path" : "New Auto"));
  expect(created?.folder).toBe("Practice");
  expect(useEditorStore.getState().screen).toEqual({ view: "home" });
  expect(collection.getByRole("textbox", { name: section === "paths" ? "Path name" : "Auto name" })).toHaveFocus();
});

test("folder search opens its contents without carrying the folder-name filter", () => {
  useProjectStore.getState().createFolder("paths", "Practice");
  useProjectStore.getState().moveToFolder("paths", idOf("Depot Run"), "Practice");
  render(<HomeScreen />);
  expect(within(screen.getByRole("region", { name: "Paths" })).getByTitle("2 paths")).toBeInTheDocument();
  fireEvent.change(screen.getByLabelText("Search paths"), { target: { value: "Practice" } });
  fireEvent.click(screen.getByRole("button", { name: "Open folder Practice" }));
  expect(screen.getByLabelText("Search paths")).toHaveValue("");
  expect(screen.getByRole("button", { name: "Open Depot Run" })).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "All paths" }));
  expect(screen.getByRole("button", { name: "Open folder Practice" })).toBeInTheDocument();
});

test("folder creation requires a distinct name and does not invent one", () => {
  useProjectStore.getState().createFolder("paths", "Practice");
  render(<HomeScreen />);
  fireEvent.click(screen.getByRole("button", { name: "new path folder" }));
  expect(screen.getByRole("dialog", { name: "New path folder" })).toBeInTheDocument();
  expect(screen.getByRole("button", { name: "Create folder" })).toBeDisabled();
  fireEvent.change(screen.getByLabelText("Folder name"), { target: { value: " Practice " } });
  expect(screen.getByRole("button", { name: "Create folder" })).toBeDisabled();
  expect(screen.getByRole("status")).toHaveTextContent("already exists");
  fireEvent.change(screen.getByLabelText("Folder name"), { target: { value: "Competition" } });
  fireEvent.click(screen.getByRole("button", { name: "Create folder" }));
  expect(useProjectStore.getState().folders.paths).toEqual(["Practice", "Competition"]);
});

test("card menus support keyboard selection and restore focus without opening a project", () => {
  render(<HomeScreen />);
  const card = within(screen.getByTestId(`card-${idOf("Depot Run")}`));
  const trigger = card.getByRole("button", { name: /^More for / });
  fireEvent.click(trigger);
  expect(card.getByRole("menuitem", { name: "Rename" })).toHaveFocus();
  fireEvent.keyDown(card.getByRole("menuitem", { name: "Rename" }), { key: "ArrowDown" });
  expect(card.getByRole("menuitem", { name: "Duplicate" })).toHaveFocus();
  fireEvent.keyDown(card.getByRole("menuitem", { name: "Duplicate" }), { key: "ArrowDown" });
  expect(card.getByRole("menuitem", { name: "Delete" })).toHaveFocus();
  fireEvent.keyDown(card.getByRole("menuitem", { name: "Delete" }), { key: "Escape" });
  expect(card.queryByRole("menu")).toBeNull();
  expect(trigger).toHaveFocus();
  expect(useEditorStore.getState().screen.view).toBe("home");
});

test("auto folders share creation, search and breadcrumb navigation with the path collection", () => {
  const cycle = useProjectStore.getState().newAuto("Center cycle");
  render(<HomeScreen />);
  const collection = within(screen.getByRole("region", { name: "Autos" }));
  fireEvent.click(collection.getByRole("button", { name: "new auto folder" }));
  expect(screen.getByRole("dialog", { name: "New auto folder" })).toBeVisible();
  expect(screen.getByRole("button", { name: "Create folder" })).toBeDisabled();
  fireEvent.change(screen.getByLabelText("Folder name"), { target: { value: " Practice " } });
  fireEvent.click(screen.getByRole("button", { name: "Create folder" }));
  act(() => useProjectStore.getState().moveToFolder("autos", cycle.id, "Practice"));
  expect(collection.getByRole("button", { name: "Open folder Practice" })).toHaveTextContent("1 auto");
  expect(collection.queryByTestId(`card-${cycle.id}`)).not.toBeInTheDocument();
  fireEvent.change(collection.getByLabelText("Search autos"), { target: { value: "Practice" } });
  fireEvent.click(collection.getByRole("button", { name: "Open folder Practice" }));
  expect(collection.getByLabelText("Search autos")).toHaveValue("");
  expect(collection.getByRole("button", { name: "Open Center cycle" })).toBeVisible();
  fireEvent.change(collection.getByLabelText("Search autos"), { target: { value: "no match" } });
  expect(collection.getByText('No matches for "no match".')).toBeVisible();
  fireEvent.click(collection.getByRole("button", { name: "All autos" }));
  expect(collection.getByLabelText("Search autos")).toHaveValue("");
  expect(collection.getByRole("button", { name: "Open folder Practice" })).toBeVisible();
});

test("auto cards drag into folders and back to the root without crossing collections", () => {
  const cycle = useProjectStore.getState().newAuto("Cycle");
  useProjectStore.getState().createFolder("autos", "Practice");
  useProjectStore.getState().createFolder("paths", "Path practice");
  render(<HomeScreen />);
  const transfer = { setData: vi.fn(), getData: vi.fn(() => JSON.stringify({ section: "autos", id: cycle.id })) };
  const card = screen.getByTestId(`card-${cycle.id}`);
  expect(card).toHaveAttribute("draggable", "true");
  fireEvent.dragStart(card, { dataTransfer: transfer });
  expect(transfer.setData).toHaveBeenCalledWith("application/tempo", JSON.stringify({ section: "autos", id: cycle.id }));
  fireEvent.drop(screen.getByTestId("folder-Path practice"), { dataTransfer: transfer });
  expect(useProjectStore.getState().autos[cycle.id].folder).toBeUndefined();
  fireEvent.drop(screen.getByTestId("folder-Practice"), { dataTransfer: transfer });
  expect(useProjectStore.getState().autos[cycle.id].folder).toBe("Practice");
  fireEvent.click(screen.getByRole("button", { name: "Open folder Practice" }));
  fireEvent.drop(screen.getByRole("button", { name: "All autos" }), { dataTransfer: transfer });
  expect(useProjectStore.getState().autos[cycle.id].folder).toBeNull();
  expect(screen.getByText("No autos in this folder")).toBeVisible();
  fireEvent.click(screen.getByRole("button", { name: "All autos" }));
  expect(screen.getByTestId(`card-${cycle.id}`)).toBeVisible();
});

test("saved auto membership remains reachable when the folder registry is missing", () => {
  const recovered = useProjectStore.getState().newAuto("Recovered cycle");
  useProjectStore.getState().updateAuto(recovered.id, { folder: "Recovered" });
  render(<HomeScreen />);
  expect(screen.getByRole("button", { name: "Open folder Recovered" })).toBeVisible();
  fireEvent.click(folderItem("Recovered", "Rename"));
  fireEvent.change(screen.getByLabelText("Folder name"), { target: { value: "Finals" } });
  fireEvent.click(screen.getByRole("button", { name: "Save name" }));
  fireEvent.click(screen.getByRole("button", { name: "Open folder Finals" }));
  expect(screen.getByRole("button", { name: "Open Recovered cycle" })).toBeVisible();
  expect(useProjectStore.getState().autos[recovered.id].folder).toBe("Finals");
});

test.each(["paths", "autos"] as const)("%s folders can be renamed and deleted with their exact contents", (section) => {
  const projects = (): Record<string, { id: string; folder?: string | null }> => useProjectStore.getState()[section];
  const project = Object.values(projects())[0];
  useProjectStore.getState().createFolder(section, "Practice");
  useProjectStore.getState().createFolder(section, "Competition");
  useProjectStore.getState().moveToFolder(section, project.id, "Practice");
  render(<HomeScreen />);
  fireEvent.click(folderItem("Practice", "Rename"));
  fireEvent.change(screen.getByLabelText("Folder name"), { target: { value: "Competition" } });
  expect(screen.getByRole("button", { name: "Save name" })).toBeDisabled();
  fireEvent.change(screen.getByLabelText("Folder name"), { target: { value: "Finals" } });
  fireEvent.click(screen.getByRole("button", { name: "Save name" }));
  expect(projects()[project.id].folder).toBe("Finals");
  expect(screen.queryByRole("button", { name: "Open folder Practice" })).not.toBeInTheDocument();
  expect(screen.getByRole("button", { name: "Open folder Finals" })).toBeVisible();
  fireEvent.click(folderItem("Finals", "Delete folder"));
  expect(screen.getByRole("dialog", { name: "Delete folder?" })).toHaveTextContent(section === "paths" ? "1 path" : "1 auto");
  fireEvent.click(screen.getByRole("button", { name: "Cancel" }));
  expect(projects()[project.id]).toBeDefined();
  fireEvent.click(folderItem("Finals", "Delete folder"));
  fireEvent.click(screen.getByRole("button", { name: "Delete folder" }));
  expect(projects()[project.id]).toBeUndefined();
  expect(useProjectStore.getState().folders[section]).toEqual(["Competition"]);
  expect(screen.getByRole("button", { name: "Open folder Competition" })).toBeVisible();
});

test("filtering the auto list does not rebuild the previews of the autos it keeps", async () => {
  const preview = await import("./homePreview");
  useProjectStore.getState().newAuto("Depot Rush");
  const collect = vi.spyOn(preview, "collectHomePreview");
  render(<HomeScreen />);
  collect.mockClear();
  fireEvent.change(screen.getByLabelText("Search autos"), { target: { value: "Depot" } });
  expect(collect).not.toHaveBeenCalled();
});


test.each(cases)("a blur before the next New saves the open name of a %s, then New adds another", (_, layout, kind) => {
  const column = homeShowing(layout, kind);
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  const field = column.getByRole("textbox", { name: kind.field });
  fireEvent.change(field, { target: { value: "Blurred First" } });
  fireEvent.blur(field);
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  expect(projectNames(kind)).toEqual(expect.arrayContaining(["Blurred First", kind.base]));
  expect(column.getByRole("textbox", { name: kind.field })).toHaveValue(kind.base);
});

test.each(cases)("leaving the default name on a new %s writes nothing more", (_, layout, kind) => {
  const column = homeShowing(layout, kind);
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  const rename = vi.spyOn(useProjectStore.getState(), kind.entity === "path" ? "renamePath" : "renameAuto");
  fireEvent.blur(column.getByRole("textbox", { name: kind.field }));
  expect(rename).not.toHaveBeenCalled();
  rename.mockRestore();
});

test.each(cases)("a %s card is not draggable while its name is being edited", (_, layout, kind) => {
  const column = homeShowing(layout, kind);
  fireEvent.click(column.getByRole("button", { name: `new ${kind.entity}` }));
  const field = column.getByRole("textbox", { name: kind.field });
  expect(field.closest(".tempo-home__card")).toHaveAttribute("draggable", "false");
  fireEvent.keyDown(field, { key: "Enter" });
  expect(column.getByRole("button", { name: `Open ${kind.base}` }).closest(".tempo-home__card")).toHaveAttribute("draggable", "true");
});

test("Home's header carries the brand and a Learn button, with no sidebar beside the lists", () => {
  const onLearn = vi.fn();
  render(<HomeScreen onLearn={onLearn} />);
  expect(screen.queryByRole("heading", { name: "Home" })).toBeNull();
  expect(screen.queryByRole("navigation")).toBeNull();
  expect(screen.queryByRole("separator")).toBeNull();
  const brand = screen.getByLabelText("Tempo").closest(".tempo-home__brand");
  expect(brand).not.toBeNull();
  expect(brand).toHaveTextContent(/^Tempo$/);
  expect(brand!.querySelector(".tempo-brand-icon")).not.toBeNull();
  const projects = screen.getByRole("main", { name: "Projects" });
  expect(within(projects).getByRole("heading", { name: /Paths/ })).toBeInTheDocument();
  const learn = screen.getByRole("button", { name: "Learn" });
  expect(learn.querySelector('[data-icon="book"]')).not.toBeNull();
  fireEvent.click(learn);
  expect(onLearn).toHaveBeenCalledOnce();
  act(() => useSettingsStore.getState().update({ showLearn: false }));
  expect(screen.queryByRole("button", { name: "Learn" })).toBeNull();
  act(() => useSettingsStore.getState().update({ showLearn: true }));
  expect(screen.getByRole("button", { name: "Learn" })).toBeVisible();
});

test("cards show the thumbnail first, a More menu, and the auto's checks in its meta", () => {
  const auto = Object.values(useProjectStore.getState().autos)[0];
  useProjectStore.getState().updateAuto(auto.id, { root: { ...auto.root, children: [
    { kind: "wait", id: "w", seconds: 1 },
    { kind: "check", id: "c", sensorId: "s", yes: { kind: "wait", id: "y", seconds: 1 }, no: null },
  ] } as typeof auto.root });
  render(<HomeScreen />);
  const card = screen.getByTestId(`card-${auto.id}`);
  const open = within(card).getByRole("button", { name: "Open Depot Sweep" });
  expect(open.firstElementChild).toHaveClass("project-card__thumbnail");
  expect(card).toHaveTextContent("2 steps · 1 check");
  const more = within(card).getByRole("button", { name: "More for Depot Sweep" });
  expect(more).toHaveAttribute("title", "More");
  fireEvent.click(more);
  const menu = within(card).getByRole("menu");
  expect(within(menu).getAllByRole("menuitem").map((item) => item.textContent)).toEqual(["Rename", "Duplicate", "Delete"]);
  expect(within(menu).getByRole("menuitem", { name: "Delete" })).toHaveAttribute("data-danger");
});

test("folders are cards before the items, with Rename and Delete folder in their menu", () => {
  useProjectStore.getState().createFolder("paths", "Practice");
  useProjectStore.getState().moveToFolder("paths", idOf("Depot Run"), "Practice");
  render(<HomeScreen />);
  const column = within(screen.getByRole("region", { name: "Paths" }));
  const folder = screen.getByTestId("folder-Practice");
  const cards = folder.parentElement!.children;
  expect(cards[0]).toBe(folder);
  expect(folder).toHaveTextContent("1 path");
  expect(column.getByRole("heading", { name: /Paths/ })).toHaveTextContent("2");
  fireEvent.click(within(folder).getByRole("button", { name: "More for Practice" }));
  expect(within(folder).getAllByRole("menuitem").map((item) => item.textContent)).toEqual(["Rename", "Delete folder"]);
});

test("in Learn's stage the header is the practice bar, with no wordmark or Learn button", () => {
  render(<PracticeStageContext.Provider value><HomeScreen onLearn={vi.fn()} /></PracticeStageContext.Provider>);
  const header = screen.getByText("Practice").parentElement!;
  expect(header).toHaveTextContent("PracticeHome");
  expect(screen.queryByLabelText("Tempo")).toBeNull();
  expect(screen.queryByRole("button", { name: "Learn" })).toBeNull();
});

