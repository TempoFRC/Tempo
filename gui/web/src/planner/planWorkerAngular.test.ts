import { expect, test, vi } from "vitest";
import { createPlanWorkerController, type PlanWasmApi } from "./plannerWorker";
import { buildPlanRequest } from "./buildPlanRequest";

test("the unrouted preview hands the wasm export the angular limit aims slew at", () => {
  const planPreview = vi.fn<PlanWasmApi["planPreview"]>(() => ({
    take_samples: () => new Float64Array(), take_waypoint_times: () => new Float64Array(), free: () => {},
  }));
  const controller = createPlanWorkerController({ planPreview, parsePack: () => "", makePackHandle: () => ({ free: () => {} }) as never,
    planRouted: () => { throw new Error("unused"); } });
  try {
    const request = buildPlanRequest({ waypoints: [{ x: 0, y: 0, heading: { fixedRad: 0 } }, { x: 3, y: 0, heading: "any" }],
      maxV: 3, maxA: 3, maxC: 3, angularLimits: { maxAngularVelocityRadS: 2.5, maxAngularAccelerationRadS2: 0 } });
    controller.handle("plan", request);
    expect(planPreview.mock.calls[0]).toHaveLength(22);
    expect(planPreview.mock.calls[0][21]).toBe(2.5);
  } finally { controller.destroy(); }
});
