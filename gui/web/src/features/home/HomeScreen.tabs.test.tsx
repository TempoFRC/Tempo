import { beforeEach } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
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
  useProjectStore.getState().newPath("Depot Run");
  useProjectStore.getState().newPath("Center Rush");
  useProjectStore.getState().newAuto("Depot Sweep");
  useProjectStore.getState().newAuto("Center Sweep");
});

const regions = () => within(screen.getByRole("main", { name: "Projects" })).getAllByRole("region").map((region) => region.getAttribute("aria-label"));
const nav = () => within(screen.getByRole("radiogroup", { name: "Home list" }));
const separate = () => act(() => useSettingsStore.getState().update({ homeLayout: "tabs" }));

test("together shows both lists with no list switch in the header", () => {
  render(<HomeScreen />);
  expect(regions()).toEqual(["Paths", "Autos"]);
  expect(screen.queryByRole("radiogroup", { name: "Home list" })).toBeNull();
});

test("separate tabs switch Paths and Autos from the header, each showing one list", () => {
  separate();
  render(<HomeScreen />);
  expect(nav().getAllByRole("radio").map((radio) => radio.textContent)).toEqual(["Paths", "Autos"]);
  expect(nav().getByRole("radio", { checked: true })).toHaveTextContent("Paths");
  expect(regions()).toEqual(["Paths"]);
  expect(screen.getByText("Depot Run")).toBeInTheDocument();
  expect(screen.queryByText("Depot Sweep")).toBeNull();
  fireEvent.click(nav().getByRole("radio", { name: "Autos" }));
  expect(nav().getByRole("radio", { checked: true })).toHaveTextContent("Autos");
  expect(regions()).toEqual(["Autos"]);
  expect(screen.getByText("Depot Sweep")).toBeInTheDocument();
  expect(screen.queryByText("Depot Run")).toBeNull();
  expect(screen.getByRole("main", { name: "Projects" })).toHaveClass("tempo-home__projects--single");
});

test("the layout follows the setting while Home is open", () => {
  render(<HomeScreen />);
  expect(regions()).toEqual(["Paths", "Autos"]);
  separate();
  expect(regions()).toEqual(["Paths"]);
  act(() => useSettingsStore.getState().update({ homeLayout: "together" }));
  expect(regions()).toEqual(["Paths", "Autos"]);
  expect(screen.getByRole("main", { name: "Projects" })).not.toHaveClass("tempo-home__projects--single");
});

test.each(["paths", "autos"] as const)("the list switch follows both layouts with %s selected", (tab) => {
  localStorage.setItem("tempo-home-tab", tab);
  render(<HomeScreen />);
  for (const homeLayout of ["together", "tabs", "together"] as const) {
    act(() => useSettingsStore.getState().update({ homeLayout }));
    if (homeLayout === "together") expect(screen.queryByRole("radiogroup", { name: "Home list" })).toBeNull();
    else expect(nav().getByRole("radio", { checked: true })).toHaveTextContent(tab === "paths" ? "Paths" : "Autos");
  }
});

test("Home reopens on the tab it last showed", () => {
  separate();
  const first = render(<HomeScreen />);
  fireEvent.click(nav().getByRole("radio", { name: "Autos" }));
  first.unmount();
  render(<HomeScreen />);
  expect(regions()).toEqual(["Autos"]);
  expect(nav().getByRole("radio", { checked: true })).toHaveTextContent("Autos");
});

test("each tab keeps its own search", () => {
  separate();
  render(<HomeScreen />);
  fireEvent.change(screen.getByLabelText("Search paths"), { target: { value: "center" } });
  expect(screen.queryByText("Depot Run")).toBeNull();
  fireEvent.click(nav().getByRole("radio", { name: "Autos" }));
  fireEvent.change(screen.getByLabelText("Search autos"), { target: { value: "depot" } });
  expect(screen.getByText("Depot Sweep")).toBeInTheDocument();
  expect(screen.queryByText("Center Sweep")).toBeNull();
  fireEvent.click(nav().getByRole("radio", { name: "Paths" }));
  expect(screen.getByLabelText("Search paths")).toHaveValue("center");
  expect(screen.getByText("Center Rush")).toBeInTheDocument();
  expect(screen.queryByText("Depot Run")).toBeNull();
});

test("select mode works on each tab and deletes only that list's checked cards", () => {
  separate();
  render(<HomeScreen />);
  fireEvent.click(screen.getByRole("button", { name: "select paths" }));
  fireEvent.click(screen.getByRole("button", { name: "Select Depot Run" }));
  fireEvent.click(nav().getByRole("radio", { name: "Autos" }));
  fireEvent.click(screen.getByRole("button", { name: "select autos" }));
  fireEvent.click(screen.getByRole("button", { name: "Select all" }));
  fireEvent.click(screen.getByRole("button", { name: "Delete 2 autos" }));
  fireEvent.click(within(screen.getByRole("dialog")).getByRole("button", { name: "Delete 2 autos" }));
  expect(Object.values(useProjectStore.getState().autos)).toEqual([]);
  expect(Object.values(useProjectStore.getState().paths).map((path) => path.name).sort()).toEqual(["Center Rush", "Depot Run"]);
  // the Paths tab is still selecting, with its own card checked.
  fireEvent.click(nav().getByRole("radio", { name: "Paths" }));
  expect(screen.getByRole("button", { name: "Delete 1 path" })).toBeEnabled();
});

test("Escape with focus outside the lists leaves select mode on the shown tab only", () => {
  separate();
  render(<HomeScreen />);
  fireEvent.click(screen.getByRole("button", { name: "select paths" }));
  fireEvent.click(nav().getByRole("radio", { name: "Autos" }));
  fireEvent.click(screen.getByRole("button", { name: "select autos" }));
  (document.activeElement as HTMLElement | null)?.blur();
  fireEvent.keyDown(document.body, { key: "Escape" });
  expect(screen.getByRole("button", { name: "select autos" })).toBeInTheDocument();
  fireEvent.click(nav().getByRole("radio", { name: "Paths" }));
  expect(screen.getByRole("button", { name: "Cancel selecting paths" })).toBeInTheDocument();
});

test.each([
  ["new path folder", "Folder name"],
  ["new auto folder", "Folder name"],
] as const)("Enter in the %s name saves without pressing the button focus returns to", (opener, field) => {
  render(<HomeScreen />);
  fireEvent.click(screen.getByRole("button", { name: opener }));
  const input = screen.getByRole("textbox", { name: field });
  fireEvent.change(input, { target: { value: "Scrims" } });
  // a browser presses the focused button with the Enter keydown's default action.
  expect(fireEvent.keyDown(input, { key: "Enter" })).toBe(false);
  expect(screen.queryByRole("dialog")).toBeNull();
  expect(screen.getByTestId("folder-Scrims")).toBeInTheDocument();
});

test("Enter in the rename field saves without pressing the card menu again", () => {
  render(<HomeScreen />);
  const card = screen.getByText("Depot Run").closest<HTMLElement>("[data-testid^='card-']")!;
  fireEvent.click(within(card).getByRole("button", { name: /^More for / }));
  fireEvent.click(screen.getByRole("menuitem", { name: "Rename" }));
  const input = screen.getByRole("textbox", { name: "Project name" });
  fireEvent.change(input, { target: { value: "Depot Rush" } });
  expect(fireEvent.keyDown(input, { key: "Enter" })).toBe(false);
  expect(screen.queryByRole("dialog")).toBeNull();
  expect(screen.getByText("Depot Rush")).toBeInTheDocument();
});
