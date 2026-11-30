import { vi } from "vitest";
import { createPlanner } from "./createPlanner";
import { toPlanResult } from "./types";

test("toPlanResult derives count + duration", () => {
  const flat = new Float64Array([0, 0, 0, 0, 0,  1.5, 2, 3, 0, 1]); // 2 samples, stride 5
  const r = toPlanResult(flat);
  expect(r.count).toBe(2);
  expect(r.duration).toBe(1.5);
  expect(r.stride).toBe(5);
});

test("createPlanner inits and returns the wasm backend without a platform pick", async () => {
  const backend = { init: vi.fn().mockResolvedValue(undefined) };
  const made = await createPlanner(() => backend as never);
  expect(backend.init).toHaveBeenCalled();
  expect(made).toBe(backend);
});
