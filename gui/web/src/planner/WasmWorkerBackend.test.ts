import { WasmWorkerBackend } from "./WasmWorkerBackend";
import { PLAN_ROTATION_DEFAULTS, type PlanWorkerResult } from "./types";

class FakeWorker {
  onmessage: ((e: MessageEvent) => void) | null = null;
  onerror: ((e: ErrorEvent) => void) | null = null;
  sent: { id: number; op: string; payload?: unknown }[] = [];
  planResult: PlanWorkerResult = {
    samples: new Float64Array([0, 0, 0, 0, 0, 2, 1, 1, 0, 3]),
    waypointTimes: new Float64Array([0, 2]),
  };
  /** whether the worker answers routed plans; a worker that does not leaves them waiting. */
  answersPlans = true;
  postMessage(req: { id: number; op: string; payload?: unknown }) {
    this.sent.push(req);
    if (req.op === "planRouted" && !this.answersPlans) return;
    const result = req.op === "packLoad"
      ? { length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }
      : this.planResult;
    queueMicrotask(() => this.onmessage?.({ data: { id: req.id, ok: true, result } } as MessageEvent));
  }
  terminate() {}
}

test("planPreview round-trips through the worker protocol", async () => {
  const fake = new FakeWorker();
  fake.planResult.waypointHeadings = new Float64Array([0, Math.PI / 2]);
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  const r = await b.planPreview({ xs: [0, 1], ys: [0, 1], maxV: 4.5, maxA: 3, maxC: 8, samples: 2, modes: [], tx: [], ty: [], ...PLAN_ROTATION_DEFAULTS });
  expect(r.count).toBe(2);
  expect(r.duration).toBe(2);
  expect(r.waypointTimes).toEqual(new Float64Array([0, 2]));
  expect(r.waypointHeadings).toEqual(fake.planResult.waypointHeadings);
});

const PREVIEW_REQUEST = { xs: [0, 1], ys: [0, 1], maxV: 4.5, maxA: 3, maxC: 8, samples: 2, modes: [], tx: [], ty: [], ...PLAN_ROTATION_DEFAULTS };

test("planPreview rejects when the worker fires onerror", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  // start a call but never resolve it via postMessage
  const promise = b.planPreview(PREVIEW_REQUEST);
  // simulate a worker-level error (e.g. WASM load failure)
  fake.onerror?.({ message: "boom" } as ErrorEvent);
  await expect(promise).rejects.toThrow("boom");
});

test("calls made after a worker error reject at once instead of waiting forever", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  fake.onerror?.({ message: "wasm.js failed to load" } as ErrorEvent);
  await expect(b.planPreview(PREVIEW_REQUEST)).rejects.toThrow("wasm.js failed to load");
  await expect(b.parsePack("[meta]")).rejects.toThrow("wasm.js failed to load");
  expect(fake.sent).toHaveLength(0);
});

test("a reply with an unknown id is ignored", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  fake.onmessage?.({ data: { id: 999, ok: true, result: null } } as MessageEvent);
  fake.onmessage?.({ data: { id: 998, ok: false, error: "late" } } as MessageEvent);
  const r = await b.planPreview(PREVIEW_REQUEST);
  expect(r.count).toBe(2);
});

test("planRouted validates waypoint times against the target count", async () => {
  const fake = new FakeWorker();
  fake.planResult = { samples: new Float64Array([0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 2, 2, 0, 0, 0]), waypointTimes: new Float64Array([0, 1, 2]) };
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  await b.loadPack("[meta]", 0.4);
  const twoTargets = { ...ROUTED_REQUEST, targets: [{ x: 4, y: 4 }, { x: 8, y: 4 }] };
  await expect(b.planRouted(twoTargets)).resolves.toMatchObject({ count: 3, duration: 2 });
  fake.planResult = { ...fake.planResult, waypointTimes: new Float64Array([0, 2]) };
  await expect(b.planRouted({ ...twoTargets, targets: [{ x: 4, y: 5 }, { x: 8, y: 4 }] })).rejects.toThrow("invalid waypoint times");
});

const ROUTED_REQUEST = {
  alliance: 0,
  start: { x: 1, y: 4, heading: 0 },
  targets: [{ x: 8, y: 4 }],
  constraints: { max_velocity_mps: 4, max_acceleration_mps2: 3, max_centripetal_mps2: 3 },
};

test("planRouted before loadPack rejects without touching the worker", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  await expect(b.planRouted(ROUTED_REQUEST)).rejects.toThrow(/no pack loaded/);
  expect(fake.sent).toHaveLength(0);
});

test("loadPack returns the overlay receipt; planRouted then decodes like planPreview", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();

  const receipt = await b.loadPack("[meta]\n...", 0.45);
  expect(receipt.length).toBeCloseTo(16.541);
  expect(receipt.symmetry).toBe(0);
  expect(fake.sent[0].op).toBe("packLoad");
  const loadPayload = fake.sent[0].payload as { token: string; packToml: string; robotRadiusM: number };
  expect(loadPayload.robotRadiusM).toBe(0.45);

  const r = await b.planRouted(ROUTED_REQUEST);
  expect(r.count).toBe(2);
  expect(r.duration).toBe(2);
  expect(r.waypointTimes).toEqual(new Float64Array([0, 2]));
  expect(fake.sent[1].op).toBe("planRouted");
  const planPayload = fake.sent[1].payload as { token: string; requestJson: string };
  expect(planPayload.token).toBe(loadPayload.token); // same slot the pack was loaded into
  expect(JSON.parse(planPayload.requestJson)).toEqual(ROUTED_REQUEST);
});

test("planPreview preserves repeated waypoint timings independently of sample count", async () => {
  const fake = new FakeWorker();
  fake.planResult.waypointTimes = new Float64Array([0, 0.5, 1.5, 2]);
  const backend = new WasmWorkerBackend(() => fake as unknown as Worker);
  await backend.init();
  const plan = await backend.planPreview({
    xs: [0, 1, 0, 1], ys: [0, 0, 0, 0], maxV: 4, maxA: 3, maxC: 3, samples: 2,
    modes: [], tx: [], ty: [], ...PLAN_ROTATION_DEFAULTS,
  });
  expect(plan.count).toBe(2);
  expect(plan.waypointTimes).toEqual(new Float64Array([0, 0.5, 1.5, 2]));
});

test.each([[0], [0, -1], [0, NaN], [1, 2], [0, 3]])("rejects malformed worker waypoint times %j", async (...times) => {
  const fake = new FakeWorker();
  fake.planResult.waypointTimes = new Float64Array(times);
  const backend = new WasmWorkerBackend(() => fake as unknown as Worker);
  await backend.init();
  await expect(backend.planPreview({
    xs: [0, 1], ys: [0, 0], maxV: 4, maxA: 3, maxC: 3, samples: 2,
    modes: [], tx: [], ty: [], ...PLAN_ROTATION_DEFAULTS,
  })).rejects.toThrow("invalid waypoint times");
});

test("a request made again shares the first one's plan, in flight or settled", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  await b.loadPack("[meta]", 0.4);
  const first = b.planRouted(ROUTED_REQUEST);
  const again = b.planRouted(structuredClone(ROUTED_REQUEST));
  expect(again).toBe(first);
  const plan = await first;
  expect(await b.planRouted(structuredClone(ROUTED_REQUEST))).toBe(plan);
  expect(fake.sent.filter((m) => m.op === "planRouted")).toHaveLength(1);
  await b.planRouted({ ...ROUTED_REQUEST, targets: [{ x: 8, y: 5 }] });
  expect(fake.sent.filter((m) => m.op === "planRouted")).toHaveLength(2);
});

test("a pack load, or a plan that failed, sends the request to the worker again", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  await b.loadPack("[meta]", 0.4);
  await b.planRouted(ROUTED_REQUEST);
  await b.loadPack("[meta]", 0.5);
  await b.planRouted(ROUTED_REQUEST);
  expect(fake.sent.filter((m) => m.op === "planRouted")).toHaveLength(2);
  fake.planResult = { ...fake.planResult, waypointTimes: new Float64Array([0, 1, 2]) };
  const failing = { ...ROUTED_REQUEST, targets: [{ x: 7, y: 4 }] };
  await expect(b.planRouted(failing)).rejects.toThrow("invalid waypoint times");
  await expect(b.planRouted(failing)).rejects.toThrow("invalid waypoint times");
  expect(fake.sent.filter((m) => m.op === "planRouted")).toHaveLength(4);
});

test("a warm-up is one message the worker answers with nothing to wait for", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  b.warmUp();
  expect(fake.sent.map((m) => m.op)).toEqual(["warmUp"]);
  const r = await b.planPreview(PREVIEW_REQUEST);
  expect(r.count).toBe(2);
});

test("a routed request the worker never answers is sent again once the backend forgets what is in flight", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  await b.loadPack("[meta]", 0.4);
  const settled = await b.planRouted(ROUTED_REQUEST);
  fake.answersPlans = false;
  const unanswered = { ...ROUTED_REQUEST, targets: [{ x: 7, y: 4 }] };
  const first = b.planRouted(unanswered);
  expect(b.planRouted(structuredClone(unanswered))).toBe(first);
  expect(fake.sent.filter((m) => m.op === "planRouted")).toHaveLength(2);
  b.forgetInFlight();
  // the waiting request goes to the worker again; a plan that already came back is still shared.
  const again = b.planRouted(structuredClone(unanswered));
  expect(again).not.toBe(first);
  expect(fake.sent.filter((m) => m.op === "planRouted")).toHaveLength(3);
  expect(await b.planRouted(structuredClone(ROUTED_REQUEST))).toBe(settled);
  expect(fake.sent.filter((m) => m.op === "planRouted")).toHaveLength(3);
});

test("a routed plan every caller stopped waiting for is cancelled in the worker and planned again when asked again", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  await b.loadPack("[meta]", 0.4);
  fake.answersPlans = false;
  const controller = new AbortController();
  const waiting = b.planRouted(ROUTED_REQUEST, { signal: controller.signal });
  const sent = fake.sent.find((m) => m.op === "planRouted")!;
  controller.abort();
  await expect(waiting).rejects.toMatchObject({ name: "AbortError" });
  expect(fake.sent.filter((m) => m.op === "cancelRouted").map((m) => m.payload)).toEqual([{ id: sent.id }]);
  fake.answersPlans = true;
  await expect(b.planRouted(ROUTED_REQUEST)).resolves.toMatchObject({ count: 2 });
  expect(fake.sent.filter((m) => m.op === "planRouted")).toHaveLength(2);
});

test("a routed plan another caller still waits for keeps running when one caller aborts", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  await b.loadPack("[meta]", 0.4);
  fake.answersPlans = false;
  const first = new AbortController(), second = new AbortController();
  const dropped = b.planRouted(ROUTED_REQUEST, { signal: first.signal });
  const kept = b.planRouted(structuredClone(ROUTED_REQUEST), { signal: second.signal });
  const unsignalled = b.planRouted(structuredClone(ROUTED_REQUEST));
  first.abort();
  await expect(dropped).rejects.toMatchObject({ name: "AbortError" });
  second.abort();
  await expect(kept).rejects.toMatchObject({ name: "AbortError" });
  expect(fake.sent.filter((m) => m.op === "cancelRouted")).toHaveLength(0);
  const sent = fake.sent.find((m) => m.op === "planRouted")!;
  fake.onmessage?.({ data: { id: sent.id, ok: true, result: fake.planResult } } as MessageEvent);
  await expect(unsignalled).resolves.toMatchObject({ count: 2 });
});

test("a routed plan asked with an aborted signal rejects without a message", async () => {
  const fake = new FakeWorker();
  const b = new WasmWorkerBackend(() => fake as unknown as Worker);
  await b.init();
  await b.loadPack("[meta]", 0.4);
  const controller = new AbortController();
  controller.abort();
  await expect(b.planRouted(ROUTED_REQUEST, { signal: controller.signal })).rejects.toMatchObject({ name: "AbortError" });
  expect(fake.sent.filter((m) => m.op !== "packLoad")).toHaveLength(0);
});


test("routed warnings and waypoint headings survive worker decoding and cache reuse", async () => {
  const fake = new FakeWorker();
  fake.planResult.warnings = ["Leg 1: moved inward from the field edge to finish the turn safely."];
  fake.planResult.waypointHeadings = new Float64Array([0, -1.11]);
  const backend = new WasmWorkerBackend(() => fake as unknown as Worker);
  try {
    await backend.init();
    await backend.loadPack("pack", 0.4);
    const first = await backend.planRouted(ROUTED_REQUEST);
    expect(first.warnings).toEqual(fake.planResult.warnings);
    expect(first.waypointHeadings).toEqual(fake.planResult.waypointHeadings);
    expect(await backend.planRouted(ROUTED_REQUEST)).toBe(first);
    fake.planResult = { ...fake.planResult, warnings: undefined };
    const changed = await backend.planRouted({ ...ROUTED_REQUEST, targets: [{ x: 9, y: 4 }] });
    expect(changed.warnings).toBeUndefined();
  } finally { backend.dispose(); }
});

test("the bias reaches a routed plan used survive decoding, and a list of the wrong length is refused", async () => {
  const fake = new FakeWorker();
  fake.planResult.biasReaches = [NaN, 0.5];
  const backend = new WasmWorkerBackend(() => fake as unknown as Worker);
  try {
    await backend.init();
    await backend.loadPack("pack", 0.4);
    expect((await backend.planRouted(ROUTED_REQUEST)).biasReaches).toEqual([NaN, 0.5]);
    fake.planResult = { ...fake.planResult, biasReaches: [0.5] };
    await expect(backend.planRouted({ ...ROUTED_REQUEST, targets: [{ x: 9, y: 4 }] })).rejects.toThrow("invalid bias reaches");
  } finally { backend.dispose(); }
});

test("the bias reasons a routed plan gives survive decoding, and a list of the wrong length is refused", async () => {
  const fake = new FakeWorker();
  fake.planResult.biasReaches = [NaN, 0];
  fake.planResult.biasReasons = ["", "would loop back"];
  const backend = new WasmWorkerBackend(() => fake as unknown as Worker);
  try {
    await backend.init();
    await backend.loadPack("pack", 0.4);
    expect((await backend.planRouted(ROUTED_REQUEST)).biasReasons).toEqual(["", "would loop back"]);
    fake.planResult = { ...fake.planResult, biasReasons: ["would loop back"] };
    await expect(backend.planRouted({ ...ROUTED_REQUEST, targets: [{ x: 9, y: 4 }] })).rejects.toThrow("invalid bias reasons");
  } finally { backend.dispose(); }
});

test("per-side bias reaches survive decoding, two to a waypoint, and a list of the wrong length is refused", async () => {
  const fake = new FakeWorker();
  fake.planResult.biasSideReaches = [NaN, 1, 0.5, NaN];
  fake.planResult.biasSideReasons = ["", "", "would hit the hub", ""];
  const backend = new WasmWorkerBackend(() => fake as unknown as Worker);
  try {
    await backend.init();
    await backend.loadPack("pack", 0.4);
    const plan = await backend.planRouted(ROUTED_REQUEST);
    expect(plan.biasSideReaches).toEqual([NaN, 1, 0.5, NaN]);
    expect(plan.biasSideReasons).toEqual(["", "", "would hit the hub", ""]);
    fake.planResult = { ...fake.planResult, biasSideReaches: [1, 1] };
    await expect(backend.planRouted({ ...ROUTED_REQUEST, targets: [{ x: 9, y: 4 }] })).rejects.toThrow("invalid bias side reaches");
  } finally { backend.dispose(); }
});
