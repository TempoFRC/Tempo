import { afterEach, beforeEach, describe, expect, test, vi } from "vitest";
import { createPreviewScheduler } from "./previewScheduler";

let tasks: Map<number, () => void>;
let nextId: number;

beforeEach(() => {
  tasks = new Map(); nextId = 0;
});

afterEach(() => vi.unstubAllGlobals());

/** the deferral the tests drive by hand: each call queues one task. */
function defer(run: () => void): () => void {
  const id = ++nextId;
  tasks.set(id, run);
  return () => tasks.delete(id);
}

async function task() {
  for (const [id, run] of [...tasks]) {
    if (tasks.delete(id)) await run();
  }
}

/** run the queued tasks without waiting for what they start, for a preview that never settles. */
async function start() {
  for (const [id, run] of [...tasks]) {
    if (tasks.delete(id)) void run();
  }
  for (let i = 0; i < 5; i++) await Promise.resolve();
}

test("queued tasks are replaceable without replacing their dispatch", async () => {
  const scheduler = createPreviewScheduler(vi.fn(), { defer });
  const first = vi.fn(), latest = vi.fn();
  scheduler.schedule(first);
  const queued = [...tasks.keys()];
  scheduler.schedule(latest);
  expect([...tasks.keys()]).toEqual(queued);
  await task();
  expect(first).not.toHaveBeenCalled();
  expect(latest).toHaveBeenCalledOnce();
});

test("cancellation removes work that has not started", async () => {
  const scheduler = createPreviewScheduler(vi.fn(), { defer });
  const run = vi.fn();
  scheduler.schedule(run);
  scheduler.cancel();
  await task();
  expect(run).not.toHaveBeenCalled();
  expect(tasks.size).toBe(0);
});

test("cancelling a running task preserves its slot until it settles", async () => {
  const scheduler = createPreviewScheduler(vi.fn(), { defer });
  let finish!: () => void;
  const active = new Promise<void>((resolve) => { finish = resolve; });
  scheduler.schedule(() => active);
  const runningTask = task();
  const cancelled = vi.fn(), resumed = vi.fn();
  scheduler.schedule(cancelled);
  scheduler.cancel();
  scheduler.schedule(resumed);
  expect(tasks.size).toBe(0);
  finish();
  await runningTask;
  expect(cancelled).not.toHaveBeenCalled();
  expect(resumed).not.toHaveBeenCalled();
  expect(tasks.size).toBe(1);
  await task();
  expect(resumed).toHaveBeenCalledOnce();
});

test.each(["throw", "reject"])("a task that fails by %s releases the next request", async (failure) => {
  const onError = vi.fn(), next = vi.fn();
  const scheduler = createPreviewScheduler(onError, { defer });
  const error = new Error("preview failed");
  scheduler.schedule(() => {
    scheduler.schedule(next);
    if (failure === "throw") throw error;
    return Promise.reject(error);
  });
  await task();
  expect(onError).toHaveBeenCalledOnce();
  expect(onError).toHaveBeenCalledWith(error);
  expect(next).not.toHaveBeenCalled();
  await task();
  expect(next).toHaveBeenCalledOnce();
});

test("a request is sent on the next task, without waiting for an animation frame", async () => {
  const frame = vi.fn();
  vi.stubGlobal("requestAnimationFrame", frame);
  const scheduler = createPreviewScheduler(vi.fn());
  const run = vi.fn();
  scheduler.schedule(run);
  await Promise.resolve();
  expect(run).not.toHaveBeenCalled();
  await vi.waitFor(() => expect(run).toHaveBeenCalledOnce());
  expect(frame).not.toHaveBeenCalled();
});

test("edits made in one task share one request", async () => {
  const scheduler = createPreviewScheduler(vi.fn());
  const runs: number[] = [];
  for (let i = 0; i < 4; i++) scheduler.schedule(() => { runs.push(i); });
  await vi.waitFor(() => expect(runs).toEqual([3]));
  await new Promise((resolve) => setTimeout(resolve, 10));
  expect(runs).toEqual([3]);
});

test("a preview past the limit is abandoned: its signal aborts, onAbandon runs and the waiting request starts", async () => {
  vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout"] });
  try {
    const onError = vi.fn(), onAbandon = vi.fn();
    const scheduler = createPreviewScheduler(onError, { defer, abandonAfterMs: 5000, onAbandon });
    let first: AbortSignal | undefined;
    // a preview that never settles, as one waiting on a planner that never answers does.
    scheduler.schedule((pass) => { first = pass; return new Promise<void>(() => {}); });
    await start();
    const next = vi.fn();
    scheduler.schedule(next);
    expect(tasks.size).toBe(0);
    vi.advanceTimersByTime(4999);
    expect(first!.aborted).toBe(false);
    expect(tasks.size).toBe(0);
    vi.advanceTimersByTime(1);
    expect(first!.aborted).toBe(true);
    expect(onAbandon).toHaveBeenCalledOnce();
    expect(onError).not.toHaveBeenCalled();
    await start();
    expect(next).toHaveBeenCalledOnce();
    expect(next.mock.calls[0][0].aborted).toBe(false);
  } finally {
    vi.useRealTimers();
  }
});

test("an abandoned preview that settles later neither frees a slot nor reports an error", async () => {
  vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout"] });
  try {
    const onError = vi.fn();
    const scheduler = createPreviewScheduler(onError, { defer, abandonAfterMs: 5000 });
    let failLate!: (error: Error) => void;
    scheduler.schedule(() => new Promise<void>((_, reject) => { failLate = reject; }));
    await start();
    vi.advanceTimersByTime(5000);
    // the request after it holds the slot now.
    let finishSecond!: () => void;
    scheduler.schedule(() => new Promise<void>((resolve) => { finishSecond = resolve; }));
    await start();
    const third = vi.fn();
    scheduler.schedule(third);
    failLate(new Error("late"));
    for (let i = 0; i < 5; i++) await Promise.resolve();
    expect(tasks.size).toBe(0);
    expect(onError).not.toHaveBeenCalled();
    finishSecond();
    for (let i = 0; i < 5; i++) await Promise.resolve();
    expect(tasks.size).toBe(1);
    await task();
    expect(third).toHaveBeenCalledOnce();
  } finally {
    vi.useRealTimers();
  }
});

test("a preview that settles in time is not abandoned", async () => {
  vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout"] });
  try {
    const onError = vi.fn();
    const scheduler = createPreviewScheduler(onError, { defer, abandonAfterMs: 5000 });
    let seen: AbortSignal | undefined;
    scheduler.schedule((pass) => { seen = pass; });
    await task();
    vi.advanceTimersByTime(10000);
    expect(seen!.aborted).toBe(false);
    expect(onError).not.toHaveBeenCalled();
  } finally {
    vi.useRealTimers();
  }
});

test("with supersede, a newer request aborts the running preview, which keeps its slot until it settles", async () => {
  const onError = vi.fn();
  const scheduler = createPreviewScheduler(onError, { defer, supersede: true });
  let signal!: AbortSignal;
  let stop!: (error: Error) => void;
  scheduler.schedule((pass) => {
    signal = pass;
    return new Promise<void>((_, reject) => { stop = reject; });
  });
  await start();
  expect(signal.aborted).toBe(false);
  const latest = vi.fn();
  scheduler.schedule(latest);
  expect(signal.aborted).toBe(true);
  expect(tasks.size).toBe(0);
  stop(new Error("routed plan aborted"));
  for (let i = 0; i < 5; i++) await Promise.resolve();
  expect(onError).not.toHaveBeenCalled();
  expect(tasks.size).toBe(1);
  await task();
  expect(latest).toHaveBeenCalledOnce();
});

test("without supersede, a newer request waits for the running preview", async () => {
  const scheduler = createPreviewScheduler(vi.fn(), { defer });
  let signal!: AbortSignal;
  scheduler.schedule((pass) => {
    signal = pass;
    return new Promise<void>(() => {});
  });
  await start();
  scheduler.schedule(vi.fn());
  expect(signal.aborted).toBe(false);
  expect(tasks.size).toBe(0);
});

describe("supersedeAfterMs", () => {
  beforeEach(() => vi.useFakeTimers());
  afterEach(() => vi.useRealTimers());

  /** a preview that plans for `ms` and stops when its pass aborts; `landed` counts those that finish. */
  function planner(ms: number) {
    const state = { landed: 0, aborted: 0 };
    const preview = (pass: AbortSignal) => new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => { state.landed++; resolve(); }, ms);
      pass.addEventListener("abort", () => { clearTimeout(timer); state.aborted++; reject(new Error("routed plan aborted")); });
    });
    return { state, preview };
  }
  const deferTimer = (run: () => void) => { const t = setTimeout(run, 0); return () => clearTimeout(t); };

  test("requests every millisecond abort every 5 ms preview without a guaranteed run", async () => {
    const scheduler = createPreviewScheduler(vi.fn(), { defer: deferTimer, supersede: true });
    const { state, preview } = planner(5);
    for (let i = 0; i < 200; i++) { scheduler.schedule(preview); await vi.advanceTimersByTimeAsync(1); }
    expect(state.landed).toBe(0);
  });

  test("requests every millisecond let every 5 ms preview land within its guaranteed run", async () => {
    const scheduler = createPreviewScheduler(vi.fn(), { defer: deferTimer, supersede: true, supersedeAfterMs: 100 });
    const { state, preview } = planner(5);
    for (let i = 0; i < 200; i++) { scheduler.schedule(preview); await vi.advanceTimersByTimeAsync(1); }
    expect(state.aborted).toBe(0);
    // one preview per 5 ms plus its dispatch task
    expect(state.landed).toBeGreaterThanOrEqual(30);
  });

  test("a preview still running at its guaranteed age is aborted for the waiting request", async () => {
    const scheduler = createPreviewScheduler(vi.fn(), { defer: deferTimer, supersede: true, supersedeAfterMs: 100 });
    const slow = planner(1000), next = vi.fn();
    scheduler.schedule(slow.preview);
    await vi.advanceTimersByTimeAsync(10);
    scheduler.schedule(next);
    await vi.advanceTimersByTimeAsync(80);
    expect(slow.state.aborted).toBe(0);
    expect(next).not.toHaveBeenCalled();
    await vi.advanceTimersByTimeAsync(20);
    expect(slow.state.aborted).toBe(1);
    expect(next).toHaveBeenCalledOnce();
  });

  test("a request made after the guaranteed age aborts the running preview at once", async () => {
    const scheduler = createPreviewScheduler(vi.fn(), { defer: deferTimer, supersede: true, supersedeAfterMs: 100 });
    const slow = planner(1000);
    scheduler.schedule(slow.preview);
    await vi.advanceTimersByTimeAsync(150);
    scheduler.schedule(vi.fn());
    expect(slow.state.aborted).toBe(1);
  });

  test("cancelling the waiting request leaves the running preview to finish", async () => {
    const scheduler = createPreviewScheduler(vi.fn(), { defer: deferTimer, supersede: true, supersedeAfterMs: 100 });
    const slow = planner(300);
    scheduler.schedule(slow.preview);
    await vi.advanceTimersByTimeAsync(10);
    scheduler.schedule(vi.fn());
    scheduler.cancel();
    await vi.advanceTimersByTimeAsync(400);
    expect(slow.state).toEqual({ landed: 1, aborted: 0 });
  });
});
