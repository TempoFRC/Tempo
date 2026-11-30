import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll, expect, test } from "vitest";
import * as wasm from "@pkg/wasm.js";
import { bundledFieldPath, wasmPackageDir } from "../test/paths";
import { headingInAlliance, pointInAlliance } from "./allianceFrame";
import { packView } from "../features/packs/packDoc";
import type { PackReceipt } from "./types";

beforeAll(() => {
  wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
});

const field = (symmetry: string, center?: string) => `[meta]
name = "Parity"
year = 2026
version = 1
[field]
lengthM = 17.5
widthM = 8.1
origin = "alwaysBlue"
symmetry = "${symmetry}"
${center ? `fieldCenterM = ${center}\n` : ""}`;

function coreReceipt(toml: string): PackReceipt {
  const handle = new wasm.PackHandle(toml, 0.15);
  try { return JSON.parse(handle.overlay_json()) as PackReceipt; } finally { handle.free(); }
}

const SYMMETRY_CODES = { rotational: 0, mirror: 1, none: 2 } as const;

test.each([
  ["bundled 2026 field", readFileSync(bundledFieldPath, "utf8")],
  ["off-center rotational pack", field("rotational", "[8.9, 3.9]")],
  ["mirror pack", field("mirror", "[8.75, 4.05]")],
  ["pack without fieldCenterM", field("rotational")],
])("the red preview of a %s flips about the core's pivot with the core's symmetry", (_label, toml) => {
  const receipt = coreReceipt(toml);
  const view = packView(toml)!;
  expect(SYMMETRY_CODES[view.symmetry]).toBe(receipt.symmetry);
  const [cx, cy] = receipt.fieldCenter;
  const authored = { x: 1.25, y: 2.5, heading: 0.4 };
  const red = pointInAlliance(authored, "blue", "red", view);
  expect(red.x).toBeCloseTo(2 * cx - authored.x, 12);
  expect(red.y).toBeCloseTo(view.symmetry === "mirror" ? authored.y : 2 * cy - authored.y, 12);
  const heading = headingInAlliance(authored.heading, "blue", "red", view);
  const expected = view.symmetry === "mirror" ? Math.PI - authored.heading : Math.PI + authored.heading;
  expect(Math.atan2(Math.sin(heading - expected), Math.cos(heading - expected))).toBeCloseTo(0, 12);
  expect(pointInAlliance(authored, "blue", "blue", view)).toBe(authored);
  expect(pointInAlliance(red, "red", "blue", view)).toMatchObject({ x: authored.x, y: authored.y });
});
