import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll } from "vitest";
import { PRESETS, BUNDLED_TOML } from "./presets";
import { BUILTIN_FIELD_IMAGE_2026, DEFAULT_ACTIVE_PACK_ID, selectActivePack, usePackStore } from "./packStore";
import { resolvedPackShapes } from "./resolveShapes";
import { bundledFieldPath, wasmPackageDir } from "../../test/paths";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { PREVIEW_STRIDE, type PackReceipt } from "../../planner/types";

const rebuilt = PRESETS.find((p) => p.name === "REBUILT 2026")!;
let wasm: typeof import("@pkg/wasm.js");

beforeAll(async () => {
  wasm = await import("@pkg/wasm.js");
  wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
});

test("REBUILT 2026 buckets read in file order", () => {
  expect(rebuilt.symmetry).toBe("rotational");
  expect(rebuilt.origin).toBe("alwaysBlue");
  const ids = (b: string) => rebuilt.shapes.filter((s) => s.bucket === b).map((s) => s.id);
  expect(ids("obstacle")).toEqual(["hub", "tower", "trenchLeft"]);
  expect(ids("terrain")).toEqual(["depot", "bumpLeft"]);
  expect(ids("region")).toEqual(["neutralZone", "allianceZone"]);
  expect(rebuilt.shapes).toHaveLength(7);
  expect(rebuilt.shapes.find((s) => s.id === "trenchLeft")!.mirrorH).toBe("trenchRight");
  expect(rebuilt.shapes.find((s) => s.id === "bumpLeft")!.mirrorH).toBe("bumpRight");
});

test("the whole pack is authored blue, so symmetry derives every red twin", () => {
  // no shape opts out of mirroring: the red half is derived under the same id.
  expect(rebuilt.shapes.filter((s) => s.mirror === false)).toEqual([]);
  // the neutral region spans the centre and belongs to neither alliance.
  expect(rebuilt.shapes.filter((s) => s.alliance !== "blue").map((s) => s.id))
    .toEqual(["neutralZone"]);
  const resolved = resolvedPackShapes(rebuilt);
  const names = ["hub", "tower", "trenchLeft", "trenchRight", "depot", "bumpLeft", "bumpRight",
    "allianceZone"];
  for (const alliance of ["blue", "red"]) {
    expect(resolved.filter((s) => s.alliance === alliance).map((s) => s.id)).toEqual(names);
  }
});

test("geometry matches the core's bundled pack", () => {
  expect(rebuilt.fieldLen).toBe(16.541);
  expect(rebuilt.fieldWid).toBe(8.0693);
  expect(rebuilt.fieldCenter).toEqual([8.2705, 4.03465]);

  const geom = (id: string) => {
    const g = resolvedPackShapes(rebuilt).find((s) => s.id === id && s.alliance === "blue")!.geom;
    if (g.kind !== "rect") throw new Error(`${id} should be a rect`);
    return g;
  };
  expect(geom("hub").minM).toEqual([4.03, 3.436]);
  expect(geom("hub").maxM).toEqual([5.225, 4.633]);
  expect(geom("tower").minM).toEqual([1.0, 3.1]);
  expect(geom("tower").maxM).toEqual([1.125, 4.4]);
  // right is the low-Y band, left the high-Y band, from the blue driver's view.
  expect(geom("trenchRight").minM).toEqual([4.03, rebuilt.fieldWid - 6.79]);
  expect(geom("trenchRight").maxM).toEqual([5.225, rebuilt.fieldWid - 6.485]);
  expect(geom("trenchLeft").minM).toEqual([4.03, 6.485]);
  expect(geom("trenchLeft").maxM).toEqual([5.225, 6.79]);
  expect(geom("bumpRight").minM).toEqual([4.061, rebuilt.fieldWid - 6.485]);
  expect(geom("bumpRight").maxM).toEqual([5.19, rebuilt.fieldWid - 4.633]);
  expect(geom("bumpLeft").minM).toEqual([4.061, 4.633]);
  expect(geom("bumpLeft").maxM).toEqual([5.19, 6.485]);
  expect(geom("depot").minM).toEqual([0.0, 5.43]);
  expect(geom("depot").maxM).toEqual([0.682, 6.5]);
});

test("the preset adds only image metadata to the canonical field text", () => {
  const canonical = readFileSync(bundledFieldPath, "utf8");
  expect(BUNDLED_TOML["rebuilt-2026"].replace(/^fieldImage = .*\nfieldImageCorners = .*\n\n/m, "")).toBe(canonical);
});

test("fresh hydration exposes both mirrored crossing names to the editor and real WASM", async () => {
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
  await usePackStore.getState().hydrate();
  expect(usePackStore.getState().activePackId).toBe(DEFAULT_ACTIVE_PACK_ID);
  const active = selectActivePack(usePackStore.getState())!;
  const source = usePackStore.getState().getActivePackToml()!;
  expect(source).toContain('mirrorH = "trenchRight"');
  expect(source).toContain('mirrorH = "bumpRight"');
  const receipt = JSON.parse(wasm.parse_pack(source)) as PackReceipt;
  expect(receipt.shapes).toHaveLength(17);
  expect(receipt.shapes.filter((s) => s.id === "neutralZone" || s.id === "allianceZone"))
    .toHaveLength(3);
  expect(receipt.shapes.map((s) => [s.id, s.alliance?.toLowerCase()]).sort()).toEqual(
    resolvedPackShapes(active).map((s) => [s.id, s.alliance]).sort(),
  );
  const handle = new wasm.PackHandle(source, 0.15);
  try {
    for (const alliance of ["blue", "red"] as const) {
      for (const id of ["bumpLeft", "bumpRight"]) {
        const geom = resolvedPackShapes(active).find((s) => s.id === id && s.alliance === alliance)!.geom;
        if (geom.kind !== "rect") throw new Error(`${id} should be a rect`);
        const x = (geom.minM[0] + geom.maxM[0]) / 2;
        const y = (geom.minM[1] + geom.maxM[1]) / 2;
        const direction = alliance === "blue" ? 1 : -1;
        const request = buildRoutedPlanRequest({
          origin: alliance, maxV: 2, maxA: 2, maxC: 2,
          waypoints: [
            { x: x - 1.5 * direction, y, heading: { fixedRad: 0 } },
            { x: x + 1.5 * direction, y, heading: "any", crossings: [
              { terrainId: id, allowanceM: 0, target: { xM: x, yM: y } },
            ] },
          ],
        }, 1000);
        const samples = wasm.plan_preview_routed(handle, JSON.stringify(request));
        expect(samples.length).toBeGreaterThan(PREVIEW_STRIDE);
        let nearest = Infinity;
        for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
          nearest = Math.min(nearest, Math.hypot(samples[i + 1] - x, samples[i + 2] - y));
        }
        expect(nearest).toBeLessThan(0.03);
      }
    }
  } finally {
    handle.free();
  }
});

test("preset ships with the bundled field backdrop, calibrated to it", () => {
  // the render carries a 0.5 m surround, so its corners sit outside the field.
  expect(rebuilt.fieldImage!.dataUrl).toBe(BUILTIN_FIELD_IMAGE_2026);
  expect(rebuilt.fieldImage!.opacity).toBe(0.6);
  expect(rebuilt.fieldImage!.align.p0[0]).toBeCloseTo(-0.5, 2);
  expect(rebuilt.fieldImage!.align.p1[0]).toBeCloseTo(16.541 + 0.5, 2);
});
