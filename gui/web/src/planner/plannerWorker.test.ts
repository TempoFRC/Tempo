import { expect, test, vi } from "vitest";
import { retryingBoot, takePreview, transferables } from "./plannerWorker";

test("a failed module start is retried by the next request", async () => {
  const start = vi.fn<() => Promise<unknown>>()
    .mockRejectedValueOnce(new Error("wasm_bg.wasm: 503"))
    .mockResolvedValue("ready");
  const boot = retryingBoot(start);
  await expect(boot()).rejects.toThrow("503");
  await expect(boot()).resolves.toBe("ready");
  await expect(boot()).resolves.toBe("ready");
  expect(start).toHaveBeenCalledTimes(2);
});

test("a start in flight is shared, and a successful start is never repeated", async () => {
  let resolve!: (value: unknown) => void;
  const start = vi.fn(() => new Promise((r) => { resolve = r; }));
  const boot = retryingBoot(start);
  const first = boot(), second = boot();
  expect(start).toHaveBeenCalledTimes(1);
  resolve("ready");
  await expect(first).resolves.toBe("ready");
  await expect(second).resolves.toBe("ready");
  await boot();
  expect(start).toHaveBeenCalledTimes(1);
});

test("plan results transfer their sample buffers; other replies transfer nothing", () => {
  const samples = new Float64Array([0, 1, 2, 0, 0]);
  const waypointTimes = new Float64Array([0, 0]);
  const waypointHeadings = new Float64Array([0, Math.PI / 2]);
  expect(transferables({ samples, waypointTimes, waypointHeadings })).toEqual([samples.buffer, waypointTimes.buffer, waypointHeadings.buffer]);
  const shared = new Float64Array(8);
  const both = { samples: shared.subarray(0, 5), waypointTimes: shared.subarray(5, 7) };
  expect(transferables(both)).toEqual([shared.buffer]);
  expect(transferables({ length: 16, width: 8, shapes: [] })).toEqual([]);
  expect(transferables(null)).toEqual([]);
});

test("a routed preview's bias reaches come out by waypoint, and a plain one's empty list leaves none", () => {
  const preview = (reaches: number[]) => ({ take_samples: () => new Float64Array(5), take_waypoint_times: () => new Float64Array([0, 0]),
    take_bias_reaches: () => new Float64Array(reaches), free: vi.fn() });
  const routed = preview([NaN, 0.25]);
  expect(takePreview(routed).biasReaches).toEqual([NaN, 0.25]);
  expect(routed.free).toHaveBeenCalled();
  expect(takePreview(preview([]))).not.toHaveProperty("biasReaches");
});

test("a routed preview's bias reasons come out beside its reaches", () => {
  const preview = { take_samples: () => new Float64Array(5), take_waypoint_times: () => new Float64Array([0, 0]),
    take_bias_reaches: () => new Float64Array([NaN, 0.25]), take_bias_reasons: () => ["", "would hit the hub"], free: vi.fn() };
  expect(takePreview(preview).biasReasons).toEqual(["", "would hit the hub"]);
  expect(takePreview({ ...preview, take_bias_reasons: () => [] })).not.toHaveProperty("biasReasons");
});

test("a routed preview's per-side bias reaches and reasons come out two to a waypoint", () => {
  const preview = { take_samples: () => new Float64Array(5), take_waypoint_times: () => new Float64Array([0, 0]),
    take_bias_side_reaches: () => new Float64Array([NaN, 1, 0.5, NaN]), take_bias_side_reasons: () => ["", "", "would hit the hub", ""], free: vi.fn() };
  const out = takePreview(preview);
  expect(out.biasSideReaches).toEqual([NaN, 1, 0.5, NaN]);
  expect(out.biasSideReasons).toEqual(["", "", "would hit the hub", ""]);
  expect(takePreview({ ...preview, take_bias_side_reaches: () => new Float64Array(), take_bias_side_reasons: () => [] })).not.toHaveProperty("biasSideReaches");
});
