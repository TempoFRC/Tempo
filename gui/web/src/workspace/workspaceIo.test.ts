import { afterEach, expect, test, vi } from "vitest";
import { downloadWorkspace, pickWorkspaceFile } from "./workspaceIo";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useProjectStore } from "./projectStore";
import { parseWorkspace, type WorkspaceBundle } from "./workspace";

afterEach(() => {
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  localStorage.clear();
});

function savedProjects() {
  const projects = useProjectStore.getState();
  projects.addPath({ id: "p", name: "Route", createdAt: 0, updatedAt: 0,
    fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, waypoints: [] });
  return projects.newAuto("One");
}

async function exportedWorkspace(): Promise<WorkspaceBundle> {
  const createObjectURL = vi.fn((_blob: Blob) => "blob:workspace");
  vi.stubGlobal("URL", { createObjectURL, revokeObjectURL: vi.fn() });
  vi.spyOn(HTMLAnchorElement.prototype, "click").mockImplementation(() => {});
  downloadWorkspace(0);
  const file = createObjectURL.mock.calls[0][0];
  const reader = new FileReader();
  const read = new Promise<string>((resolve, reject) => {
    reader.onload = () => resolve(String(reader.result));
    reader.onerror = () => reject(reader.error);
  });
  reader.readAsText(file);
  const result = parseWorkspace(await read);
  if (!result.ok) throw new Error(result.error);
  return result.bundle;
}

test("export includes the open auto and its in-place path before their autosave timers run", async () => {
  const auto = savedProjects();
  useEditorStore.setState({ screen: { view: "auto", id: auto.id }, pathId: "p", openPathId: "p", pathName: "Route" });
  useEditorStore.getState().setPathName("Edited route");
  useEditorStore.getState().setConstraints({ maxV: 2.5 });
  useAutoEditorStore.setState({ auto });
  useAutoEditorStore.getState().setAutoField({ name: "Edited auto", resetOdometry: false });
  const bundle = await exportedWorkspace();
  expect(bundle.paths.p).toMatchObject({ name: "Edited route", maxV: 2.5 });
  expect(bundle.autos[auto.id]).toMatchObject({ name: "Edited auto", resetOdometry: false });
});

test("export leaves a parked auto and a closed path out of the current documents", async () => {
  const auto = savedProjects();
  useEditorStore.setState({ pathId: "p", pathName: "Closed", dirty: true });
  useAutoEditorStore.setState({ auto: { ...auto, name: "Parked" }, dirty: true });
  const bundle = await exportedWorkspace();
  expect(bundle.paths.p.name).toBe("Route");
  expect(bundle.autos[auto.id].name).toBe("One");
});

test("export cannot save an editor from the previous workspace during replacement", async () => {
  const auto = useProjectStore.getState().newAuto("Current");
  useEditorStore.setState({ screen: { view: "auto", id: auto.id } });
  useAutoEditorStore.setState({ auto: { ...auto, name: "Previous" }, dirty: true });
  useBindingsStore.setState({ replacementPending: true });
  const bundle = await exportedWorkspace();
  expect(bundle.autos[auto.id].name).toBe("Current");
  expect(useAutoEditorStore.getState().dirty).toBe(true);
});

function capturePicker() {
  const create = document.createElement.bind(document);
  let input: HTMLInputElement | undefined;
  vi.spyOn(document, "createElement").mockImplementation((tag: string) => {
    const element = create(tag);
    if (tag === "input") { input = element as HTMLInputElement; input.click = vi.fn(); }
    return element;
  });
  return () => input!;
}

test("a cancelled file dialog resolves null", async () => {
  const picker = capturePicker();
  const result = pickWorkspaceFile();
  const input = picker();
  expect(input.type).toBe("file");
  expect(input.click).toHaveBeenCalledOnce();
  input.dispatchEvent(new Event("cancel"));
  await expect(result).resolves.toBeNull();
});

test("a change without a file resolves null", async () => {
  const picker = capturePicker();
  const result = pickWorkspaceFile();
  picker().dispatchEvent(new Event("change"));
  await expect(result).resolves.toBeNull();
});

test("a malformed file resolves an error result", async () => {
  const picker = capturePicker();
  const result = pickWorkspaceFile();
  const input = picker();
  Object.defineProperty(input, "files", { value: [new File(["not json"], "w.json", { type: "application/json" })] });
  input.dispatchEvent(new Event("change"));
  await expect(result).resolves.toMatchObject({ ok: false });
});
