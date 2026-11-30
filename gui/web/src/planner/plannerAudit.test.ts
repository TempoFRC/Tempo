import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll, expect, test } from "vitest";
import * as wasm from "@pkg/wasm.js";
import { wasmPackageDir } from "../test/paths";
import { interpAtTime } from "../canvas/path/trajectory";
import { PREVIEW_STRIDE, toPlanResult } from "./types";

const field = `[meta]
name = "Open field"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
`;

beforeAll(() => {
  wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
});

test.each([0.01, 0.05, 0.2, 1, 3])("split preview negotiates speed after a %s m straight leg", (length) => {
  const handle = new wasm.PackHandle(field, 0.2);
  try {
    const receipt = wasm.plan_preview_routed_with_waypoints(
      handle,
      JSON.stringify({
        alliance: 0,
        start: { x: 5, y: 8, heading: 0 },
        targets: [
          { x: 5 + length, y: 8, speed_cap_mps: 4 },
          { x: 13 + length, y: 8, constraints: { max_acceleration_mps2: 1.1 } },
        ],
        constraints: { max_velocity_mps: 4, max_acceleration_mps2: 1, max_centripetal_mps2: 10 },
        samples: 16001,
      }),
    );
    try {
      const plan = toPlanResult(receipt.take_samples(), PREVIEW_STRIDE, receipt.take_waypoint_times());
      const boundary = plan.waypointTimes![1];
      const before = interpAtTime(plan, boundary - 0.002);
      const after = interpAtTime(plan, boundary + 0.002);
      expect(Math.abs(after.speed - before.speed)).toBeLessThan(0.02);
    } finally {
      receipt.free();
    }
  } finally {
    handle.free();
  }
});

test("a preview curve keeps the complete robot inside its region", () => {
  const handle = new wasm.PackHandle(field, 0.2);
  try {
    const receipt = wasm.plan_preview_routed_with_waypoints(
      handle,
      JSON.stringify({
        alliance: 0,
        start: { x: 2, y: 2, heading: 0 },
        targets: [{
          x: 8,
          y: 9.79,
          vias: [[2, 9.79]],
          keep_in: { kind: "rect", minX: 1, minY: 1, maxX: 10, maxY: 10 },
        }],
        constraints: { max_velocity_mps: 3, max_acceleration_mps2: 3, max_centripetal_mps2: 3 },
        samples: 10001,
      }),
    );
    try {
      const samples = receipt.take_samples();
      let peakY = 0;
      for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
        peakY = Math.max(peakY, samples[i + 2]);
      }
      expect(peakY + 0.2).toBeLessThanOrEqual(10 + 1e-7);
    } finally {
      receipt.free();
    }
  } finally {
    handle.free();
  }
});
