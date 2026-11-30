import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { wasmPackageDir } from "../../test/paths";
import { beforeAll, beforeEach, expect, test } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { generatePathCode } from "../../code/codegen";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { PREVIEW_STRIDE } from "../../planner/types";
import { useEditorStore, type TerrainCrossing } from "./pathEditorStore";
import { usePackStore } from "../packs/packStore";
import { usePoseStore } from "../poses/poseStore";
import { useSettingsStore } from "../settings/settingsStore";
import { selectOption, selectOptions } from "../../test/select";
import { SegmentCrossingsPane } from "./SegmentSettings";

const TOML = `[meta]
name = "Mirrored terrain"
year = 2026
version = 1
[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "rotational"
[[terrain]]
id = "bumpLeft"
shape = "rectangle"
minM = [4, 5]
maxM = [5, 7]
mirrorH = "bumpRight"
`;

beforeAll(async () => {
  const generated = await import("@pkg/wasm.js");
  generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
});

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePackStore.setState({ activePackId: "p", packs: { p: { id: "p", toml: TOML, createdAt: 0, updatedAt: 0 } } });
  usePoseStore.setState({ poses: {}, hydrated: true });
  useSettingsStore.setState({ units: "m" });
});

test.each([
  { origin: "blue" as const, startX: 3, endX: 6, targetX: 4.5, y: 2 },
  { origin: "red" as const, startX: 13, endX: 10, targetX: 11.5, y: 6 },
].flatMap((route) => [false, true].map((centerFirst) => ({ ...route, centerFirst }))))(
  "a $origin path can select, export and plan through a mirrorH terrain target (center chosen first: $centerFirst)",
  async ({ origin, startX, endX, targetX, y, centerFirst }) => {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: startX, y, heading: { fixedRad: 0 } },
    { id: "b", x: endX, y, heading: "any" },
  ] });
  const blueRight = usePoseStore.getState().newPose("Blue right", { x: 4.5, y: 2, headingRad: 0.5 });
  const redRight = usePoseStore.getState().newPose("Red right", { x: 11.5, y: 6, headingRad: 1 });
  const left = usePoseStore.getState().newPose("Left", { x: 4.5, y: 6, headingRad: 0 });
  const gap = usePoseStore.getState().newPose("Gap", { x: 8, y: 4, headingRad: 0 });
  render(<SegmentCrossingsPane index={1} />);
  fireEvent.click(screen.getByRole("button", { name: /Terrain crossings/ }));
  fireEvent.click(screen.getByRole("button", { name: /Add crossing/i }));
  const terrain = screen.getByLabelText("crossing 0 terrain id");
  expect(selectOptions(terrain).map((option) => option.getAttribute("data-value"))).toEqual(["bumpLeft", "bumpRight"]);
  if (centerFirst) selectOption(screen.getByLabelText("crossing 0 target"), "center");
  selectOption(terrain, "bumpRight");
  const target = screen.getByLabelText("crossing 0 target");
  if (centerFirst) {
    expect(target).toHaveValue("center");
    expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ xM: targetX, yM: y });
  }
  const choices = selectOptions(target).map((option) => option.getAttribute("data-value"));
  expect(choices).toEqual(expect.arrayContaining(["center", `pose:${blueRight.id}`, `pose:${redRight.id}`]));
  expect(choices).not.toContain(`pose:${left.id}`);
  expect(choices).not.toContain(`pose:${gap.id}`);
  const selectedPose = origin === "blue" ? blueRight : redRight;
  selectOption(target, `pose:${selectedPose.id}`);
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toMatchObject({
    poseId: selectedPose.id, xM: targetX, yM: y, headingRad: selectedPose.headingRad, usePoseHeading: true,
  });
  selectOption(target, "center");
  expect(screen.getByLabelText("crossing 0 require heading")).toBeChecked();
  fireEvent.click(screen.getByLabelText("crossing 0 require heading"));
  expect(screen.queryByText("Target is outside bumpRight.")).not.toBeInTheDocument();
  const waypoints = useEditorStore.getState().waypoints;
  expect(waypoints[1].crossings).toEqual([{ terrainId: "bumpRight", allowanceM: 0, target: { xM: targetX, yM: y } }]);
  for (const language of ["java", "python", "cpp"] as const) {
    const code = generatePathCode({ id: "path", name: "Cross bump", createdAt: 0, updatedAt: 0,
      waypoints, fieldLen: 16, fieldWid: 8, maxV: 2, maxA: 2, maxC: 2, origin,
    }, language);
    const terrainApi = language === "cpp" ? "tempo::Terrain::named" : "Terrain.named";
    expect(code).toContain(`.cross(${terrainApi}("bumpRight").target(${targetX}, ${y}))`);
  }
  const request = buildRoutedPlanRequest({ waypoints, origin, maxV: 2, maxA: 2, maxC: 2 }, 1000);
  expect(request.targets[0].cross).toEqual([{ id: "bumpRight", allowance_m: 0, target: { xM: targetX, yM: y } }]);
  const generated = await import("@pkg/wasm.js");
  const handle = new generated.PackHandle(TOML, 0.15);
  try {
    const samples = generated.plan_preview_routed(handle, JSON.stringify(request));
    expect(samples.length).toBeGreaterThan(PREVIEW_STRIDE);
    let nearest = Infinity;
    for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
      nearest = Math.min(nearest, Math.hypot(samples[i + 1] - targetX, samples[i + 2] - y));
    }
    expect(nearest).toBeLessThan(0.03);
  } finally {
    handle.free();
  }
});

function renderCrossing(crossing: TerrainCrossing) {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 3, y: 2, heading: { fixedRad: 0 } },
    { id: "b", x: 6, y: 2, heading: "any", crossings: [crossing] },
  ] });
  render(<SegmentCrossingsPane index={1} />);
}

test.each([undefined, 0, 1.5])("changing terrain moves a center target and preserves heading %s in one undoable edit", (headingRad) => {
  const crossing: TerrainCrossing = { terrainId: "bumpLeft", allowanceM: 0,
    target: { xM: 4.5, yM: 6, ...(headingRad !== undefined ? { headingRad } : {}) },
  };
  renderCrossing(crossing);
  selectOption(screen.getByLabelText("crossing 0 terrain id"), "bumpRight");
  const changed = { ...crossing, terrainId: "bumpRight", target: { ...crossing.target, yM: 2 } };
  expect(useEditorStore.getState().waypoints[1].crossings).toEqual([changed]);
  expect(screen.getByLabelText("crossing 0 target")).toHaveValue("center");
  act(() => useEditorStore.getState().undo());
  expect(useEditorStore.getState().waypoints[1].crossings).toEqual([crossing]);
  act(() => useEditorStore.getState().redo());
  expect(useEditorStore.getState().waypoints[1].crossings).toEqual([changed]);
});

test("changing terrain preserves automatic crossing depth", () => {
  renderCrossing({ terrainId: "bumpLeft", allowanceM: 0.3 });
  selectOption(screen.getByLabelText("crossing 0 terrain id"), "bumpRight");
  expect(useEditorStore.getState().waypoints[1].crossings).toEqual([{ terrainId: "bumpRight", allowanceM: 0.3 }]);
  expect(screen.getByLabelText("crossing 0 target")).toHaveValue("automatic");
});

test("changing terrain keeps an explicit custom target and reports a position outside the new terrain", () => {
  const target = { xM: 4.626, yM: 5.559, headingRad: 0 };
  renderCrossing({ terrainId: "bumpLeft", allowanceM: 0, target });
  selectOption(screen.getByLabelText("crossing 0 terrain id"), "bumpRight");
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual(target);
  expect(screen.getByText("Target is outside bumpRight.")).toBeVisible();
  selectOption(screen.getByLabelText("crossing 0 target"), "center");
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ xM: 4.5, yM: 2, headingRad: 0 });
  expect(screen.queryByText("Target is outside bumpRight.")).not.toBeInTheDocument();
});

test("changing terrain does not move or detach a saved pose at the old terrain center", () => {
  const pose = usePoseStore.getState().newPose("Bump center", { x: 4.5, y: 6, headingRad: 1 });
  const target = { xM: pose.x, yM: pose.y, poseId: pose.id, headingRad: pose.headingRad, usePoseHeading: true };
  renderCrossing({ terrainId: "bumpLeft", allowanceM: 0, target });
  selectOption(screen.getByLabelText("crossing 0 terrain id"), "bumpRight");
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual(target);
  expect(screen.getByText("Target is outside bumpRight.")).toBeVisible();
  act(() => usePoseStore.getState().updatePose(pose.id, { y: 2 }));
  expect(useEditorStore.getState().waypoints[1].crossings?.[0].target).toEqual({ ...target, yM: 2 });
  expect(screen.queryByText("Target is outside bumpRight.")).not.toBeInTheDocument();
});
