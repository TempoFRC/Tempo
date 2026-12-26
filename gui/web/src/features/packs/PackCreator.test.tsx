import { beforeEach, vi } from "vitest";
import { render, screen, fireEvent, waitFor, act, within } from "@testing-library/react";
import { PackCreator } from "./PackCreator";
import { defaultPackCopy, usePackStore } from "./packStore";
import { usePackEditorStore } from "./packEditorStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { PlannerContext } from "../../planner/plannerContext";
import type { PackResult, PlannerService } from "../../planner/types";
import { parsePackToml } from "./toml/parseToml";
import { PRESET_DOCS } from "./presets";
import { packTomlForCore } from "./toml/forCore";

const FIELD = `[meta]\nname = "Test Field"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = "alwaysBlue"\nsymmetry = "rotational"\n`;

function packResult(ids: string[]): PackResult {
  return {
    length: 16, width: 8,
    shapes: ids.map((id) => ({ cat: "obstacle", id, alliance: "Blue", shape: { kind: "rect", min: [1, 1], max: [2, 2] } })),
  };
}

/** A planner whose parsePack answers from the text, so the test drives the real loop. */
function plannerFor(parse: (toml: string) => PackResult): PlannerService {
  return {
    init: async () => {},
    planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
    planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
    loadPack: async () => ({ length: 16, width: 8, fieldCenter: [8, 4] as [number, number], symmetry: 0, shapes: [] }),
    parsePack: async (toml: string) => parse(toml),
  } as unknown as PlannerService;
}

const renderWith = (planner: PlannerService) =>
  render(<PlannerContext.Provider value={planner}><PackCreator /></PlannerContext.Provider>);

beforeEach(() => {
  localStorage.clear();
  vi.useRealTimers();
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useSettingsStore.setState({ packEditorUnit: "in" });
  usePackStore.setState({
    packs: { p1: { id: "p1", toml: FIELD, fieldImage: null, createdAt: 1, updatedAt: 1 } },
    activePackId: null, hydrated: true,
  });
  useEditorStore.setState({ screen: { view: "packs", id: "p1" } });
});

test("the TOML is the editable document", () => {
  renderWith(plannerFor(() => packResult([])));
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  expect(area.value).toContain('name = "Test Field"');
  expect(screen.getByRole("complementary", { name: "Field definition" })).toContainElement(area);
  expect(screen.getByRole("region", { name: "Field preview" })).toContainElement(screen.getByTestId("pack-canvas"));
});

test("comment toggles remove a shape and undo separately from adjacent typing", async () => {
  const block = '[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [1, 1]\nmaxM = [2, 2]\n';
  renderWith(plannerFor(toml => packResult(parsePackToml(toml).shapes.map(shape => shape.id))));
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  const typed = FIELD + block;
  fireEvent.change(area, { target: { value: typed } });
  await waitFor(() => expect(usePackEditorStore.getState().derived?.shapes).toHaveLength(1));
  area.setSelectionRange(FIELD.length, typed.length);
  fireEvent.keyDown(area, { key: "/", code: "Slash", ctrlKey: true });
  const commented = FIELD + block.replace(/^(?=.)/gm, '# ');
  expect(area.value).toBe(commented);
  expect(usePackEditorStore.getState().past).toHaveLength(2);
  await waitFor(() => expect(usePackEditorStore.getState().derived?.shapes).toHaveLength(0));
  fireEvent.keyDown(area, { key: "z", ctrlKey: true });
  expect(area.value).toBe(typed);
  await waitFor(() => expect(usePackEditorStore.getState().derived?.shapes).toHaveLength(1));
  fireEvent.keyDown(area, { key: "z", ctrlKey: true, shiftKey: true });
  expect(area.value).toBe(commented);
  fireEvent.keyDown(area, { key: "z", ctrlKey: true });
  fireEvent.keyDown(area, { key: "z", ctrlKey: true });
  expect(area.value).toBe(FIELD);
});

test("typing after a comment toggle remains a separate undo entry", () => {
  renderWith(plannerFor(() => packResult([])));
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  area.setSelectionRange(0, 0);
  fireEvent.keyDown(area, { key: "/", metaKey: true });
  const commented = area.value;
  fireEvent.change(area, { target: { value: commented + '\n# another edit' } });
  expect(usePackEditorStore.getState().past).toHaveLength(2);
  fireEvent.keyDown(area, { key: "z", ctrlKey: true });
  expect(area.value).toBe(commented);
  fireEvent.keyDown(area, { key: "z", ctrlKey: true });
  expect(area.value).toBe(FIELD);
});

test("the definition panel opens on TOML, then Elements and Reference, with no resize edge", () => {
  renderWith(plannerFor(() => packResult([])));
  const panel = screen.getByRole("complementary", { name: "Field definition" });
  expect(within(panel).getAllByRole("tab").map((tab) => tab.textContent)).toEqual(["TOML", "Elements", "Reference"]);
  expect(within(panel).getByRole("tab", { name: "TOML" })).toHaveAttribute("aria-selected", "true");
  expect(screen.getByLabelText("pack toml")).toBeVisible();
  expect(screen.queryByRole("separator")).toBeNull();
});

test("reference tabs and image settings preserve the mounted editor and its insertion caret", () => {
  renderWith(plannerFor(() => packResult([])));
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  area.focus();
  area.setSelectionRange(7, 7);
  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  expect(area).not.toBeVisible();
  const toggle = screen.getByRole("button", { name: "Image & calibration" });
  fireEvent.click(toggle);
  expect(toggle).toHaveAttribute("aria-expanded", "true");
  fireEvent.click(within(screen.getByRole("dialog", { name: "Image and calibration" })).getByRole("button", { name: "Close" }));
  expect(toggle).toHaveAttribute("aria-expanded", "false");
  fireEvent.click(screen.getByRole("tab", { name: "TOML" }));
  expect(screen.getByLabelText("pack toml")).toBe(area);
  expect(area.selectionStart).toBe(7);
  expect(area.value).toBe(FIELD);
});

test("typing a block reaches the core and the field", async () => {
  const seen: string[] = [];
  const planner = plannerFor((toml) => {
    seen.push(toml);
    return packResult(toml.includes('id = "wall"') ? ["wall"] : []);
  });
  renderWith(planner);
  const area = screen.getByLabelText("pack toml");
  const next = `${FIELD}\n[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n`;
  fireEvent.change(area, { target: { value: next } });

  await waitFor(() => expect(usePackEditorStore.getState().derived?.shapes.map((s) => s.id)).toEqual(["wall"]));
  expect(seen.at(-1)).toBe(next);
  expect(await screen.findByText("Pack OK · 1 shape")).toBeInTheDocument();
});

test("a rejected edit keeps the last good field and says which line is wrong", async () => {
  const planner = plannerFor((toml) => {
    if (toml.includes("lengthM = oops")) throw new Error("invalid value for lengthM at line 6");
    return packResult(["wall"]);
  });
  renderWith(planner);
  await waitFor(() => expect(usePackEditorStore.getState().derived).not.toBeNull());

  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: FIELD.replace("lengthM = 16.0", "lengthM = oops") } });

  await waitFor(() => expect(usePackEditorStore.getState().parseError).toMatch(/lengthM/));
  // the field that parsed is still on screen; the error names its line.
  expect(usePackEditorStore.getState().derived?.shapes.map((s) => s.id)).toEqual(["wall"]);
  expect(usePackEditorStore.getState().errorLine).toBe(5);
  expect(usePackEditorStore.getState().errorExact).toBe(true);
  expect(screen.getByTestId("pack-error").textContent).toMatch(/Line 6/);
  expect(screen.getByTestId("gutter-error")).toBeInTheDocument();
});

test("clearing the TOML reports a parse error and undo restores the field", async () => {
  renderWith(plannerFor((toml) => {
    if (!toml.trim()) throw new Error("Missing field definition");
    return packResult(["wall"]);
  }));
  await waitFor(() => expect(usePackEditorStore.getState().derived).not.toBeNull());
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: "" } });
  await waitFor(() => expect(usePackEditorStore.getState().parseError).toBe("Missing field definition"));
  fireEvent.keyDown(screen.getByLabelText("pack toml"), { key: "z", ctrlKey: true });
  expect(usePackEditorStore.getState().toml).toBe(FIELD);
  await waitFor(() => expect(usePackEditorStore.getState().parseError).toBeNull());
});

test("an error with no line number is placed by key, and says it is a guess", async () => {
  const planner = plannerFor((toml) => {
    if (toml.includes("symmetry = \"sideways\"")) throw new Error('unknown symmetry "sideways"');
    return packResult([]);
  });
  renderWith(planner);
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: FIELD.replace('symmetry = "rotational"', 'symmetry = "sideways"') } });

  await waitFor(() => expect(usePackEditorStore.getState().parseError).toBeTruthy());
  expect(usePackEditorStore.getState().errorExact).toBe(false);
  expect(screen.getByTestId("pack-error").textContent).toMatch(/Near line/);
});

test("parse diagnostics color explicit source snippets without changing the recorded error", async () => {
  const message = 'expected `lengthM = 16.0` at line 6';
  renderWith(plannerFor(() => { throw new Error(message); }));
  const error = await screen.findByTestId("pack-error");
  expect(error).toHaveTextContent("Line 6: expected lengthM = 16.0 at line 6");
  expect(error.querySelector("code")).toHaveAttribute("data-language", "toml");
  expect(error.querySelector("code")?.textContent).toBe("lengthM = 16.0");
  expect(usePackEditorStore.getState().parseError).toBe(message);
  expect(usePackEditorStore.getState().toml).toBe(FIELD);
});

test("a reference snippet lands in the document", async () => {
  renderWith(plannerFor(() => packResult([])));
  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  fireEvent.click(screen.getByRole("button", { name: "Obstacles" }));
  fireEvent.click(screen.getByRole("button", { name: "Insert obstacles example" }));
  await waitFor(() => expect(usePackEditorStore.getState().toml).toContain("[[obstacles]]"));
  // inserting switches to the TOML tab, where the snippet landed.
  expect(screen.getByLabelText("pack toml")).toBeVisible();
});

test("snippet insertion reveals the native editor before focusing and inserting at its caret", () => {
  renderWith(plannerFor(() => packResult([])));
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  area.setSelectionRange(0, 0);
  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  fireEvent.click(screen.getByRole("button", { name: "Circle" }));
  const focus = area.focus.bind(area);
  const visibleAtFocus: boolean[] = [];
  const spy = vi.spyOn(area, "focus").mockImplementation(() => {
    visibleAtFocus.push(area.closest("[hidden]") === null);
    focus();
  });
  try {
    fireEvent.click(screen.getByRole("button", { name: "Insert circle example" }));
    expect(visibleAtFocus).toEqual([true]);
    expect(screen.getByLabelText("pack toml")).toBe(area);
    expect(area).toHaveFocus();
    expect(area.value.startsWith('shape = "circle"')).toBe(true);
    expect(area.value.endsWith(FIELD)).toBe(true);
    expect(area.selectionStart).toBe(area.value.length - FIELD.length);
  } finally { spy.mockRestore(); }
});

test("the reference states the core's actual rule for outlines", () => {
  renderWith(plannerFor(() => packResult([])));
  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  fireEvent.click(screen.getByRole("button", { name: "Polygon" }));
  expect(screen.getByText(/Concave outlines are fine/)).toBeInTheDocument();
});

test("reference browsing preserves the document and remembers its topic and search across tabs", () => {
  renderWith(plannerFor(() => packResult([])));
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  area.setSelectionRange(FIELD.length, FIELD.length);
  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  const search = screen.getByLabelText("Search reference");
  fireEvent.change(search, { target: { value: "circle" } });
  fireEvent.click(screen.getByRole("button", { name: "Circle" }));
  const example = screen.getByLabelText("Circle TOML example");
  fireEvent.click(example);
  expect(area.value).toBe(FIELD);
  expect(area.selectionStart).toBe(FIELD.length);

  fireEvent.click(screen.getByRole("tab", { name: "Elements" }));
  expect(screen.queryByRole("article")).toBeNull();
  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  expect(screen.getByLabelText("Search reference")).toBe(search);
  expect(search).toHaveValue("circle");
  expect(screen.getByRole("article", { name: "Circle" })).toBeVisible();
  const source = example.querySelector("code")!.textContent!;
  fireEvent.click(screen.getByRole("button", { name: "Insert circle example" }));
  expect(screen.getByLabelText("pack toml")).toBe(area);
  expect(area).toHaveFocus();
  expect(area.value).toBe(`${FIELD}\n${source}`);

  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  expect(screen.getByLabelText("Search reference")).toHaveValue("circle");
  expect(screen.getByRole("article", { name: "Circle" })).toBeVisible();
  expect(screen.getByLabelText("Circle TOML example").querySelector("code")?.textContent).toBe(source);
});

test("the element index walks the caret to a block", async () => {
  const withWall = `${FIELD}\n[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n`;
  usePackStore.setState({ packs: { p1: { id: "p1", toml: withWall, fieldImage: null, createdAt: 1, updatedAt: 1 } } });
  renderWith(plannerFor(() => packResult(["wall"])));
  await waitFor(() => expect(usePackEditorStore.getState().derived).not.toBeNull());
  fireEvent.click(screen.getByRole("tab", { name: "Elements" }));
  fireEvent.click(screen.getByText("wall"));
  expect(usePackEditorStore.getState().selectedShape).toEqual({ id: "wall", cat: "obstacle", alliance: "Blue" });
});

test("the caret's block selects its shape on the field", () => {
  const withWall = `${FIELD}\n[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n`;
  usePackStore.setState({ packs: { p1: { id: "p1", toml: withWall, fieldImage: null, createdAt: 1, updatedAt: 1 } } });
  renderWith(plannerFor(() => packResult(["wall"])));
  act(() => usePackEditorStore.getState().setCursorLine(withWall.split("\n").indexOf('id = "wall"')));
  expect(usePackEditorStore.getState().selectedShape).toEqual({ id: "wall", cat: "obstacle", alliance: "blue" });
});

const MIRRORED_BUMP = FIELD + `
[[terrain]]
id = "bumpLeft"
shape = "rectangle"
minM = [4, 5]
maxM = [5, 7]
mirrorH = "bumpRight"
`;
const mirroredResult = (): PackResult => ({ length: 16, width: 8, shapes: [
  { id: "bumpLeft", cat: "terrain", alliance: "Blue", shape: { kind: "rect", min: [4, 5], max: [5, 7] } },
  { id: "bumpRight", cat: "terrain", alliance: "Blue", shape: { kind: "rect", min: [4, 1], max: [5, 3] } },
  { id: "bumpLeft", cat: "terrain", alliance: "Red", shape: { kind: "rect", min: [11, 1], max: [12, 3] } },
  { id: "bumpRight", cat: "terrain", alliance: "Red", shape: { kind: "rect", min: [11, 5], max: [12, 7] } },
] });

function clickToml(area: HTMLTextAreaElement, text: string) {
  area.focus();
  const offset = area.value.indexOf(text) + 2;
  expect(offset).toBeGreaterThan(1);
  area.setSelectionRange(offset, offset);
  fireEvent.click(area);
}

test("clicking a mirrorH name shows that copy's dimensions without editing the pack", async () => {
  usePackStore.setState({ packs: { p1: { id: "p1", toml: MIRRORED_BUMP, createdAt: 1, updatedAt: 1 } } });
  useSettingsStore.setState({ units: "m" });
  renderWith(plannerFor(mirroredResult));
  await waitFor(() => expect(usePackEditorStore.getState().derived).not.toBeNull());
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  // the selection's extents show on Elements; the TOML editor stays mounted behind it.
  fireEvent.click(screen.getByRole("tab", { name: "Elements" }));
  clickToml(area, "bumpRight");
  const readout = screen.getByRole("region", { name: "Selected field element" });
  expect(readout).toHaveTextContent("bumpRight");
  expect(readout).toHaveTextContent("Width (m)1Height (m)2");
  expect(readout).toHaveTextContent("Min X4Min Y1");
  expect(readout).toHaveTextContent("Max X5Max Y3");
  expect(readout).not.toHaveTextContent("11");
  expect(usePackEditorStore.getState().past).toHaveLength(0);
  expect(area.value).toBe(MIRRORED_BUMP);

  clickToml(area, "bumpLeft");
  expect(readout).toHaveTextContent("bumpLeft");
  expect(readout).toHaveTextContent("Min X4Min Y5");
  act(() => useSettingsStore.setState({ units: "in" }));
  expect(readout).toHaveTextContent("Width (in)39.37Height (in)78.74");
  clickToml(area, "lengthM");
  expect(screen.queryByRole("region", { name: "Selected field element" })).toBeNull();
});

test("the element index shows the exact red copy's dimensions", async () => {
  usePackStore.setState({ packs: { p1: { id: "p1", toml: MIRRORED_BUMP, createdAt: 1, updatedAt: 1 } } });
  useSettingsStore.setState({ units: "m" });
  renderWith(plannerFor(mirroredResult));
  await waitFor(() => expect(usePackEditorStore.getState().derived).not.toBeNull());
  fireEvent.click(screen.getByRole("tab", { name: "Elements" }));
  fireEvent.click(screen.getByRole("button", { name: "bumpRight rectangle · Red" }));
  const readout = screen.getByRole("region", { name: "Selected field element" });
  expect(readout).toHaveTextContent("Red");
  expect(readout).toHaveTextContent("Min X11Min Y5");
  expect(readout).toHaveTextContent("Max X12Max Y7");
  // picking an element keeps the Elements tab open.
  expect(screen.getByRole("tab", { name: "Elements" })).toHaveAttribute("aria-selected", "true");
  expect(screen.getByLabelText("pack toml")).not.toBeVisible();
});

test("dimensions never report an older parse as the current text", async () => {
  usePackStore.setState({ packs: { p1: { id: "p1", toml: MIRRORED_BUMP, createdAt: 1, updatedAt: 1 } } });
  useSettingsStore.setState({ units: "m" });
  renderWith(plannerFor(toml => {
    if (toml.includes("broken")) throw new Error("invalid coordinate");
    return mirroredResult();
  }));
  await waitFor(() => expect(usePackEditorStore.getState().derived).not.toBeNull());
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  // the selection's extents show on Elements; the TOML editor stays mounted behind it.
  fireEvent.click(screen.getByRole("tab", { name: "Elements" }));
  clickToml(area, "bumpRight");
  expect(screen.getByRole("region", { name: "Selected field element" })).toHaveTextContent("Min Y1");
  fireEvent.change(area, { target: { value: MIRRORED_BUMP.replace("[4, 5]", "[broken, 5]") } });
  clickToml(area, "bumpRight");
  expect(screen.getByRole("region", { name: "Selected field element" })).not.toHaveTextContent("Min Y1");
  await waitFor(() => expect(usePackEditorStore.getState().parseError).toBeTruthy());
  expect(screen.getByRole("region", { name: "Selected field element" })).toHaveTextContent("Fix the TOML to show dimensions.");
  fireEvent.keyDown(area, { key: "z", ctrlKey: true });
  await waitFor(() => expect(usePackEditorStore.getState().parseError).toBeNull());
  clickToml(area, "bumpRight");
  expect(screen.getByRole("region", { name: "Selected field element" })).toHaveTextContent("Min Y1");
});

test("a pack not in use can be put in use, and the offer goes away once it is", () => {
  renderWith(plannerFor(() => packResult([])));
  fireEvent.click(screen.getByRole("button", { name: "Use this pack" }));
  expect(usePackStore.getState().activePackId).toBe("p1");
  expect(screen.queryByRole("button", { name: "Use this pack" })).toBeNull();
  expect(screen.getByText("Active field")).toBeInTheDocument();
});

test("the fixed pack panel keeps document editing and backdrop controls available", async () => {
  const planner = plannerFor((toml) => packResult(toml.includes('id = "wall"') ? ["wall"] : []));
  renderWith(planner);
  expect(screen.queryByText("Edit layout")).toBeNull();
  for (const pane of ["tomlEditor", "reference", "elementIndex", "statusBar"])
    expect(screen.queryByRole("button", { name: `Hide ${pane}` })).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "Image & calibration" }));
  expect(screen.getByRole("dialog", { name: "Image and calibration" })).toBeInTheDocument();
  expect(screen.queryByRole("button", { name: "Hide backdrop" })).toBeNull();

  fireEvent.change(screen.getByLabelText("pack toml"), {
    target: { value: `${FIELD}\n[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n` },
  });
  await waitFor(() => expect(usePackEditorStore.getState().derived?.shapes.map((s) => s.id)).toEqual(["wall"]));
});

test("edits persist to the store", async () => {
  renderWith(plannerFor(() => packResult([])));
  const next = `${FIELD}\n# edited\n`;
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: next } });
  await waitFor(() => expect(usePackStore.getState().packs.p1.toml).toBe(next), { timeout: 2000 });
});

test("the field and its panel have no help markers and the legend stays outside the canvas", async () => {
  const result = packResult(["wall"]);
  result.shapes.push({ ...result.shapes[0], id: "bump", cat: "terrain" }, { ...result.shapes[0], id: "center", cat: "zone" });
  renderWith(plannerFor(() => result));
  for (const region of [screen.getByRole("complementary", { name: "Field definition" }), screen.getByRole("region", { name: "Field preview" })]) {
    expect(region.querySelector('[role="note"]')).toBeNull();
  }
  const legend = await screen.findByRole("list", { name: "Field legend" });
  expect(within(legend).getAllByRole("listitem").map((item) => item.textContent)).toEqual(["Obstacles", "Terrain", "Regions"]);
  expect(screen.getByTestId("pack-canvas").parentElement).not.toContainElement(legend);
  fireEvent.focus(screen.getByLabelText(/Field length:/));
  expect(usePackEditorStore.getState().hoveredDimension).toBe("length");
  fireEvent.blur(screen.getByLabelText(/Field length:/));
  expect(usePackEditorStore.getState().hoveredDimension).toBeNull();
  fireEvent.click(screen.getByRole("tab", { name: "Elements" }));
  expect(within(screen.getByRole("region", { name: /^Terrain/ })).getByRole("button", { name: "bump rectangle · Blue" })).toBeInTheDocument();
});

test("undo and redo follow image and TOML edits in order from any document tab", () => {
  renderWith(plannerFor(() => packResult([])));
  expect(screen.getByRole("button", { name: "Undo" })).toBeDisabled();
  const area = screen.getByLabelText("pack toml");
  const next = `${FIELD}\n# changed\n`;
  fireEvent.change(area, { target: { value: next } });
  fireEvent.click(screen.getByRole("button", { name: "Image & calibration" }));
  fireEvent.click(screen.getByRole("button", { name: "Use the bundled field" }));
  expect(usePackEditorStore.getState().fieldImage).not.toBeNull();
  fireEvent.click(screen.getByRole("tab", { name: "Elements" }));
  fireEvent.keyDown(window, { key: "z", ctrlKey: true });
  expect(usePackEditorStore.getState().fieldImage).toBeNull();
  expect(usePackEditorStore.getState().toml).toBe(next);
  fireEvent.keyDown(window, { key: "z", metaKey: true });
  expect(usePackEditorStore.getState().toml).toBe(FIELD);
  fireEvent.keyDown(window, { key: "Z", ctrlKey: true, shiftKey: true });
  expect(usePackEditorStore.getState().toml).toBe(next);
  fireEvent.keyDown(window, { key: "y", ctrlKey: true });
  expect(usePackEditorStore.getState().fieldImage).not.toBeNull();
  expect(screen.getByRole("button", { name: "Redo" })).toBeDisabled();
});

test("reference insertion has its own undo step after typing", () => {
  renderWith(plannerFor(() => packResult([])));
  const next = `${FIELD}\n# typed\n`;
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: next } });
  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  fireEvent.click(screen.getByRole("button", { name: "Circle" }));
  fireEvent.click(screen.getByRole("button", { name: "Insert circle example" }));
  expect(usePackEditorStore.getState().toml).toContain('shape = "circle"');
  fireEvent.keyDown(screen.getByLabelText("pack toml"), { key: "z", ctrlKey: true });
  expect(usePackEditorStore.getState().toml).toBe(next);
  fireEvent.click(screen.getByRole("button", { name: "Undo" }));
  expect(usePackEditorStore.getState().toml).toBe(FIELD);
});

test("native history commands use document history while reference search keeps its own undo", () => {
  renderWith(plannerFor(() => packResult([])));
  const area = screen.getByLabelText("pack toml");
  const next = `${FIELD}\n# changed\n`;
  fireEvent.change(area, { target: { value: next } });
  fireEvent(area, new InputEvent("beforeinput", { bubbles: true, cancelable: true, inputType: "historyUndo" }));
  expect(usePackEditorStore.getState().toml).toBe(FIELD);
  fireEvent(area, new InputEvent("beforeinput", { bubbles: true, cancelable: true, inputType: "historyRedo" }));
  expect(usePackEditorStore.getState().toml).toBe(next);
  fireEvent.click(screen.getByRole("tab", { name: "Reference" }));
  const search = screen.getByLabelText("Search reference");
  const key = new KeyboardEvent("keydown", { bubbles: true, cancelable: true, key: "z", ctrlKey: true });
  fireEvent(search, key);
  expect(key.defaultPrevented).toBe(false);
  expect(usePackEditorStore.getState().toml).toBe(next);
});

test("a default pack opens editable and saves its edits under its own id", async () => {
  const preset = PRESET_DOCS[0];
  usePackStore.setState({ packs: { [preset.id]: defaultPackCopy(preset) }, activePackId: preset.id });
  useEditorStore.setState({ screen: { view: "packs", id: preset.id } });
  renderWith(plannerFor(() => packResult(["hub"])));
  expect(screen.queryByText("Read-only")).toBeNull();
  expect(screen.getByRole("button", { name: "Image & calibration" })).toBeEnabled();
  fireEvent.click(screen.getByRole("tab", { name: "TOML" }));
  expect(screen.getByLabelText("pack toml").tagName).not.toBe("PRE");
  await waitFor(() => expect(usePackEditorStore.getState().id).toBe(preset.id));
  const edited = `${preset.toml}\n[[obstacles]]\nid = "mine"\nshape = "rectangle"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n`;
  act(() => usePackEditorStore.getState().setToml(edited));
  await waitFor(() => expect(usePackStore.getState().packs[preset.id].toml).toBe(edited), { timeout: 2000 });
  expect(Object.keys(usePackStore.getState().packs)).toEqual([preset.id]);
});

test("with no pack, Restore default packs adds the defaults and opens one", () => {
  usePackStore.setState({ packs: {}, activePackId: null });
  useEditorStore.setState({ screen: { view: "packs" } });
  renderWith(plannerFor(() => packResult([])));
  fireEvent.click(screen.getByRole("button", { name: "Restore default packs" }));
  expect(Object.keys(usePackStore.getState().packs)).toEqual(PRESET_DOCS.map((doc) => doc.id));
  expect(useEditorStore.getState().screen).toEqual({ view: "packs", id: PRESET_DOCS[0].id });
});

test("with no pack, the Field screen offers New pack and Import", () => {
  usePackStore.setState({ packs: {}, activePackId: null });
  useEditorStore.setState({ screen: { view: "packs" } });
  renderWith(plannerFor(() => packResult([])));
  expect(screen.getByText("No game packs")).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "New pack" }));
  const created = Object.values(usePackStore.getState().packs)[0];
  expect(useEditorStore.getState().screen).toEqual({ view: "packs", id: created.id });
});

test("the Field tab without a pack id opens the active pack", () => {
  usePackStore.setState({ activePackId: "p1" });
  useEditorStore.setState({ screen: { view: "packs" } });
  renderWith(plannerFor(() => packResult([])));
  expect(useEditorStore.getState().screen).toEqual({ view: "packs", id: "p1" });
});

test("Export TOML downloads the text the robot loads: meters, standard comments and no editor links", async () => {
  const authored = `[meta]\nname = "Inch Field"\nyear = 2026\nversion = 1\nfieldImage = "/fields/x.png"\n\n[field]\nlengthIn = 651.22 // the 2026 field\nwidthIn = 317.677\norigin = "alwaysBlue"\nsymmetry = "rotational"\n\n[[obstacles]]\nid = "post"\nshape = "circle"\ncenterIn = [100, 150]\nradiusIn = 10\n`;
  usePackStore.setState({ packs: { p1: { id: "p1", toml: authored, fieldImage: null, createdAt: 1, updatedAt: 1 } } });
  const blobs: Blob[] = [];
  Object.assign(URL, { createObjectURL: (blob: Blob) => { blobs.push(blob); return "blob:pack"; }, revokeObjectURL: () => {} });
  const click = vi.spyOn(HTMLAnchorElement.prototype, "click").mockImplementation(() => {});
  try {
    renderWith(plannerFor(() => packResult(["post"])));
    fireEvent.click(screen.getByRole("button", { name: "Export TOML" }));
    expect(click).toHaveBeenCalledOnce();
    // jsdom's Blob has no text(); FileReader reads it.
    const text = await new Promise<string>((done) => { const reader = new FileReader(); reader.onload = () => done(String(reader.result)); reader.readAsText(blobs[0]); });
    expect(text).toBe(packTomlForCore(authored));
    expect(text).toMatch(/^lengthM = 16\.54/m);
    expect(text).toMatch(/^centerM = \[2\.54, 3\.81\]/m);
    expect(text).toMatch(/^# fieldImage = /m);
    expect(text).not.toMatch(/In = |\/\//);
  } finally {
    click.mockRestore();
    delete (URL as Partial<typeof URL>).createObjectURL; delete (URL as Partial<typeof URL>).revokeObjectURL;
  }
});
