import { quantizeImageEdit } from "./toml/editPrecision";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { PackCreator } from "./PackCreator";
import { PlannerContext } from "../../planner/plannerContext";
import type { PackResult, PlannerService } from "../../planner/types";
import { usePackStore, type FieldImage } from "./packStore";
import { usePackEditorStore } from "./packEditorStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { alignFromFieldCorners } from "./images/fieldCalibration";
import { readImagePixels, type Pixels } from "./images/readImagePixels";

vi.mock("../../canvas/PackCanvas", () => ({ PackCanvas: () => <div />, derivedShapes: () => [] }));
vi.mock("./images/readImagePixels", () => ({ readImagePixels: vi.fn() }));

const FIELD = `[meta]\nname = "Field"\nyear = 2026\nversion = 1\nfieldImage = "/fields/a.png"\nfieldImageCorners = [0, 0, 1600, 800]\n\n[field]\nlengthM = 16\nwidthM = 8\norigin = "alwaysBlue"\nsymmetry = "rotational"\n`;
const parsed: PackResult = { length: 16, width: 8, shapes: [] };
const fullAlign = alignFromFieldCorners({ imgW: 1600, imgH: 800, left: 0, top: 0, right: 1600, bottom: 800 }, 16, 8);
const image = (dataUrl: string): FieldImage => ({ dataUrl, opacity: 0.6, locked: false, align: fullAlign });
const images: TestImage[] = [];
class TestImage {
  naturalWidth = 1600;
  naturalHeight = 800;
  onload: (() => void) | null = null;
  onerror: (() => void) | null = null;
  private source = "";
  get src() { return this.source; }
  set src(source: string) { this.source = source; images.push(this); }
}
function deferred<T>() {
  let resolve!: (value: T) => void;
  let reject!: (error: Error) => void;
  const promise = new Promise<T>((yes, no) => { resolve = yes; reject = no; });
  return { promise, resolve, reject };
}
const planner: PlannerService = {
  init: async () => {},
  parsePack: async () => parsed,
  loadPack: async () => ({ ...parsed, fieldCenter: [8, 4], symmetry: 0 }),
  planPreview: async () => ({ samples: new Float64Array(), count: 0, stride: 5, duration: 0 }),
  planRouted: async () => ({ samples: new Float64Array(), count: 0, stride: 5, duration: 0 }),
};
const renderEditor = () => render(<PlannerContext.Provider value={planner}><PackCreator /></PlannerContext.Provider>);
const loadImages = (source: string) => act(() => { for (const pending of [...images]) if (pending.src === source) pending.onload?.(); });
const tickParse = () => act(async () => { await vi.advanceTimersByTimeAsync(181); });
const switchDocument = () => act(() => useEditorStore.getState().setScreen({ view: "packs", id: "b" }));

beforeEach(() => {
  vi.useFakeTimers();
  vi.stubGlobal("Image", TestImage);
  images.length = 0;
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  usePackStore.setState({ packs: {
    a: { id: "a", toml: FIELD, fieldImage: image("/fields/a.png"), createdAt: 1, updatedAt: 1 },
    b: { id: "b", toml: FIELD.replace("/fields/a.png", "/fields/b.png"), fieldImage: image("/fields/b.png"), createdAt: 2, updatedAt: 2 },
  }, hydrated: true });
  useEditorStore.getState().setScreen({ view: "packs", id: "a" });
});

afterEach(() => { cleanup(); vi.useRealTimers(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

test("autosave preserves complete and incomplete TOML drafts until blur", async () => {
  renderEditor();
  const area = screen.getByLabelText("pack toml") as HTMLTextAreaElement;
  fireEvent.focus(area);
  for (const value of ["", "1", "10", "10.", "10.123456789", "10"]) {
    const draft = FIELD.replace("lengthM = 16", `lengthIn = ${value}`);
    fireEvent.change(area, { target: { value: draft } });
    await act(async () => { await vi.advanceTimersByTimeAsync(601); });
    expect(area.value).toBe(draft);
    expect(usePackStore.getState().packs.a.toml).toBe(draft);
  }
  fireEvent.blur(area);
  expect(area.value).toContain("lengthM = 0.254");
  expect(usePackStore.getState().packs.a.toml).toBe(area.value);
});

test("editing metadata corners recalibrates the same image and remains one undo step", async () => {
  renderEditor();
  await tickParse();
  const before = usePackEditorStore.getState().fieldImage;
  const changed = FIELD.replace("[0, 0, 1600, 800]", "[100, 50, 1500, 750]");
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: changed } });
  loadImages("/fields/a.png");
  const expected = alignFromFieldCorners({ imgW: 1600, imgH: 800, left: 100, top: 50, right: 1500, bottom: 750 }, 16, 8);
  expect(usePackEditorStore.getState().fieldImage?.align).toEqual(expected);
  expect(usePackEditorStore.getState().past).toHaveLength(1);
  act(() => usePackEditorStore.getState().undo());
  loadImages("/fields/a.png");
  expect(usePackEditorStore.getState()).toMatchObject({ toml: FIELD, fieldImage: before });
  act(() => usePackEditorStore.getState().redo());
  loadImages("/fields/a.png");
  expect(usePackEditorStore.getState()).toMatchObject({ toml: changed, fieldImage: { align: expected } });
});

test("undo restores a manually chosen image without reloading the TOML image link", async () => {
  renderEditor();
  await tickParse();
  const chosen = image("/fields/manual.png");
  act(() => usePackEditorStore.getState().setFieldImage(chosen));
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: FIELD.replace("/fields/a.png", "/fields/c.png") } });
  loadImages("/fields/c.png");
  expect(usePackEditorStore.getState().fieldImage?.dataUrl).toBe("/fields/c.png");
  act(() => usePackEditorStore.getState().undo());
  loadImages("/fields/a.png");
  expect(usePackEditorStore.getState()).toMatchObject({ toml: FIELD, fieldImage: chosen });
  act(() => usePackEditorStore.getState().redo());
  expect(usePackEditorStore.getState().fieldImage?.dataUrl).toBe("/fields/c.png");
});

test("undo clears an invalidated field-detection operation and rejects its result", async () => {
  const detection = deferred<Pixels>();
  vi.mocked(readImagePixels).mockReturnValue(detection.promise);
  renderEditor();
  await tickParse();
  fireEvent.click(screen.getByRole("button", { name: "Image & calibration" }));
  loadImages("/fields/a.png");
  fireEvent.click(screen.getByRole("button", { name: "Detect field bounds" }));
  expect(screen.getByText("Reading the picture…")).toBeInTheDocument();
  act(() => usePackEditorStore.getState().setFieldImage({ ...image("/fields/a.png"), opacity: 0.2 }));
  act(() => usePackEditorStore.getState().undo());
  const beforeResult = usePackEditorStore.getState();
  await act(async () => detection.resolve({ width: 1, height: 1, data: new Uint8ClampedArray([0, 0, 0, 255]) }));
  expect(screen.queryByText("Reading the picture…")).toBeNull();
  expect(usePackEditorStore.getState()).toMatchObject({ fieldImage: beforeResult.fieldImage, past: beforeResult.past, future: beforeResult.future });
});

test("a tag import cannot write into a different pack after navigation", async () => {
  const contents = deferred<string>();
  const file = new File([], "tags.json", { type: "application/json" });
  Object.defineProperty(file, "text", { value: () => contents.promise });
  renderEditor();
  fireEvent.click(screen.getByRole("button", { name: "Image & calibration" }));
  fireEvent.change(screen.getByLabelText("tag layout file"), { target: { files: [file] } });
  switchDocument();
  await act(async () => contents.resolve(JSON.stringify({ field: { length: 16, width: 8 }, tags: [{ ID: 1, pose: { translation: { x: 2, y: 3 } } }] })));
  expect(usePackEditorStore.getState()).toMatchObject({ id: "b", tags: null, past: [], future: [] });
});

test("an image decode cannot write into a different pack after navigation", () => {
  const readers: { result: string; onload: (() => void) | null }[] = [];
  vi.stubGlobal("FileReader", class {
    result = "data:image/png;base64,AAAA";
    onload: (() => void) | null = null;
    onerror: (() => void) | null = null;
    readAsDataURL() { readers.push(this); }
  });
  renderEditor();
  fireEvent.click(screen.getByRole("button", { name: "Image & calibration" }));
  fireEvent.change(screen.getByLabelText("backdrop image"), { target: { files: [new File([], "image.png", { type: "image/png" })] } });
  act(() => readers[0].onload?.());
  const decoding = images.find((pending) => pending.src === "data:image/png;base64,AAAA")!;
  expect(decoding).toBeDefined();
  switchDocument();
  act(() => decoding.onload?.());
  expect(usePackEditorStore.getState()).toMatchObject({ id: "b", fieldImage: image("/fields/b.png"), past: [], future: [] });
});

test("an old parse cannot become the preview of a newly opened document", async () => {
  const first = deferred<PackResult>();
  const second = deferred<PackResult>();
  vi.spyOn(planner, "parsePack").mockReturnValueOnce(first.promise).mockReturnValueOnce(second.promise);
  renderEditor();
  await tickParse();
  switchDocument();
  await tickParse();
  await act(async () => first.resolve({ ...parsed, length: 99 }));
  expect(usePackEditorStore.getState()).toMatchObject({ id: "b", derived: null });
  await act(async () => second.resolve(parsed));
  expect(usePackEditorStore.getState()).toMatchObject({ id: "b", derived: parsed, past: [] });
});

test.each([50, 100])("wall detection with %i px top margin is undoable and preserves physical dimensions", async (top) => {
  const width = 1600, height = 800;
  const data = new Uint8ClampedArray(width * height * 4);
  for (let y = top - 4; y < height - top + 4; y++) {
    for (let x = 96; x < 1504; x++) {
      if (x < 100 || x >= 1500 || y < top || y >= height - top) data.set([240, 240, 240, 255], (y * width + x) * 4);
    }
  }
  vi.mocked(readImagePixels).mockResolvedValue({ width, height, data });
  renderEditor();
  await tickParse();
  fireEvent.click(screen.getByRole("button", { name: "Image & calibration" }));
  loadImages("/fields/a.png");
  const original = usePackEditorStore.getState().fieldImage;
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Detect field bounds" })));
  expect(usePackEditorStore.getState().fieldImage?.align).toEqual(quantizeImageEdit({ ...original!, align: alignFromFieldCorners({ imgW: width, imgH: height,
    left: 100, top, right: 1500, bottom: height - top }, 16, 8) }, original)?.align);
  expect(usePackEditorStore.getState().past).toHaveLength(1);
  expect(usePackEditorStore.getState().toml).toBe(FIELD);
  if (top === 100) expect(screen.getByText(/scale mismatch. Check the edges./)).toBeInTheDocument();
  fireEvent.keyDown(window, { key: "z", ctrlKey: true });
  expect(usePackEditorStore.getState().fieldImage).toBe(original);
  const history = usePackEditorStore.getState().future;
  vi.mocked(readImagePixels).mockResolvedValue({ width, height, data: new Uint8ClampedArray(data.length) });
  await act(async () => fireEvent.click(screen.getByRole("button", { name: "Detect field bounds" })));
  expect(screen.getByText(/Field walls could not be identified/)).toBeInTheDocument();
  expect(usePackEditorStore.getState().fieldImage).toBe(original);
  expect(usePackEditorStore.getState().past).toHaveLength(0);
  expect(usePackEditorStore.getState().future).toBe(history);
});

test("typing after an image-link edit does not discard the pending image", async () => {
  renderEditor();
  await tickParse();
  const changed = FIELD.replace("/fields/a.png", "/fields/c.png");
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: changed } });
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: `${changed}\n` } });
  loadImages("/fields/c.png");
  expect(usePackEditorStore.getState().fieldImage?.dataUrl).toBe("/fields/c.png");
  expect(usePackEditorStore.getState().past).toHaveLength(1);
});

test("opening a pack preserves its saved manually chosen backdrop", async () => {
  const saved = image("/fields/manual.png");
  usePackStore.getState().setFieldImage("a", saved);
  renderEditor();
  await tickParse();
  loadImages("/fields/a.png");
  expect(usePackEditorStore.getState().fieldImage).toEqual(saved);
  expect(usePackEditorStore.getState().past).toHaveLength(0);
});

test("a calibration draft is undone in its own document and cannot leak after navigation", async () => {
  renderEditor();
  await tickParse();
  fireEvent.click(screen.getByRole("button", { name: "Image & calibration" }));
  loadImages("/fields/a.png");
  const input = screen.getByLabelText("field left in image");
  act(() => input.focus());
  fireEvent.change(input, { target: { value: "100" } });
  fireEvent.keyDown(input, { key: "z", ctrlKey: true });
  expect(usePackEditorStore.getState().fieldImage?.align).toEqual(fullAlign);
  expect(usePackEditorStore.getState().future).toHaveLength(1);
  act(() => input.focus());
  fireEvent.change(input, { target: { value: "200" } });
  switchDocument();
  loadImages("/fields/b.png");
  fireEvent.blur(input);
  fireEvent.keyDown(window, { key: "z", ctrlKey: true });
  expect(usePackEditorStore.getState()).toMatchObject({ id: "b", fieldImage: image("/fields/b.png"), past: [], future: [] });
});

test("a manually chosen image takes precedence over a metadata load already in progress", () => {
  usePackStore.getState().setFieldImage("a", null);
  const readers: { result: string; onload: (() => void) | null }[] = [];
  vi.stubGlobal("FileReader", class {
    result = "data:image/png;base64,BBBB";
    onload: (() => void) | null = null;
    onerror: (() => void) | null = null;
    readAsDataURL() { readers.push(this); }
  });
  renderEditor();
  fireEvent.click(screen.getByRole("button", { name: "Image & calibration" }));
  fireEvent.change(screen.getByLabelText("backdrop image"), { target: { files: [new File([], "chosen.png", { type: "image/png" })] } });
  loadImages("/fields/a.png");
  act(() => readers[0].onload?.());
  loadImages("data:image/png;base64,BBBB");
  expect(usePackEditorStore.getState().fieldImage?.dataUrl).toBe("data:image/png;base64,BBBB");
  expect(usePackEditorStore.getState().past).toHaveLength(1);
});

test("undo typed in a dialog over the pack, such as Settings, leaves the pack alone", async () => {
  renderEditor();
  await tickParse();
  const changed = FIELD.replace("/fields/a.png", "/fields/c.png");
  fireEvent.change(screen.getByLabelText("pack toml"), { target: { value: changed } });
  expect(usePackEditorStore.getState().past).toHaveLength(1);
  const dialog = document.createElement("div");
  dialog.setAttribute("role", "dialog");
  const search = document.createElement("input");
  dialog.append(search);
  document.body.append(dialog);
  try {
    fireEvent.keyDown(search, { key: "z", ctrlKey: true });
    expect(usePackEditorStore.getState().past).toHaveLength(1);
    expect(usePackEditorStore.getState().toml).toBe(changed);
  } finally {
    dialog.remove();
  }
});
