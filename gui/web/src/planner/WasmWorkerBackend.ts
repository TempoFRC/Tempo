import type { PlannerService, PlanRequest, PlanResult, PlanWorkerResult, PackResult, PackReceipt, PlanRoutedOptions, RoutedPlanRequest } from "./types";
import { toPlanResult } from "./types";
import { validWaypointTimes } from "./waypointTiming";

type Pending = { resolve: (v: unknown) => void; reject: (e: Error) => void };

/** how many routed plans the backend keeps by request. */
const ROUTED_KEPT = 64;

function decodePlan(result: PlanWorkerResult, waypointCount: number): PlanResult {
  if (!(result?.samples instanceof Float64Array) || !(result?.waypointTimes instanceof Float64Array)) {
    throw new Error("planner result is missing samples or waypoint times");
  }
  const plan = toPlanResult(result.samples, undefined, result.waypointTimes, result.waypointHeadings);
  if (!validWaypointTimes(plan.waypointTimes, waypointCount, plan.duration)) {
    throw new Error("planner result has invalid waypoint times");
  }
  if (result.warnings !== undefined) {
    if (!Array.isArray(result.warnings) || result.warnings.some((warning) => typeof warning !== "string")) {
      throw new Error("planner result has invalid warnings");
    }
    if (result.warnings.length) plan.warnings = result.warnings;
  }
  if (result.biasReaches !== undefined) {
    // NaN marks a waypoint with no bias; anything else is a reach in meters, 0 where dropped.
    if (!Array.isArray(result.biasReaches) || result.biasReaches.length !== waypointCount
      || result.biasReaches.some((reach) => typeof reach !== "number" || reach < 0 || reach === Infinity)) {
      throw new Error("planner result has invalid bias reaches");
    }
    plan.biasReaches = result.biasReaches;
  }
  if (result.biasReasons !== undefined) {
    if (!Array.isArray(result.biasReasons) || result.biasReasons.length !== waypointCount
      || result.biasReasons.some((reason) => typeof reason !== "string")) {
      throw new Error("planner result has invalid bias reasons");
    }
    plan.biasReasons = result.biasReasons;
  }
  if (result.biasSideReaches !== undefined) {
    if (!Array.isArray(result.biasSideReaches) || result.biasSideReaches.length !== 2 * waypointCount
      || result.biasSideReaches.some((reach) => typeof reach !== "number" || reach < 0 || reach === Infinity)) {
      throw new Error("planner result has invalid bias side reaches");
    }
    plan.biasSideReaches = result.biasSideReaches;
  }
  if (result.biasSideReasons !== undefined) {
    if (!Array.isArray(result.biasSideReasons) || result.biasSideReasons.length !== 2 * waypointCount
      || result.biasSideReasons.some((reason) => typeof reason !== "string")) {
      throw new Error("planner result has invalid bias side reasons");
    }
    plan.biasSideReasons = result.biasSideReasons;
  }
  if (result.exit !== undefined) {
    const exit = result.exit;
    if (!(exit instanceof Float64Array) || exit.length !== 6 || !exit.every(Number.isFinite)) {
      throw new Error("planner result has an invalid exit");
    }
    plan.exit = { xM: exit[0], yM: exit[1], headingRad: exit[2], vxMps: exit[3], vyMps: exit[4], omegaRadS: exit[5] };
  }
  if (plan.waypointHeadings !== undefined && (!(plan.waypointHeadings instanceof Float64Array)
    || plan.waypointHeadings.length !== waypointCount || !plan.waypointHeadings.every(Number.isFinite))) {
    throw new Error("planner result has invalid waypoint headings");
  }
  return plan;
}

/** the error a caller whose signal aborted rejects with */
function abortError(signal: AbortSignal): Error {
  const reason: unknown = signal.reason;
  if (reason instanceof Error) return reason;
  const error = new Error("routed plan aborted");
  error.name = "AbortError";
  return error;
}

export class WasmWorkerBackend implements PlannerService {
  private worker!: Worker;
  private seq = 0;
  private pending = new Map<number, Pending>();
  /** the worker's own error, once it has raised one: the script or module
   *  failed to load, or the wasm instance died. Later calls reject with it at
   *  once instead of waiting on a reply that will never come. */
  private failure: Error | null = null;

  constructor(private makeWorker: () => Worker = () =>
    new Worker(new URL("./plannerWorker.ts", import.meta.url), { type: "module" })) {}

  async init(): Promise<void> {
    this.worker = this.makeWorker();
    this.worker.onmessage = (e: MessageEvent<{ id: number; ok: boolean; result?: unknown; error?: string }>) => {
      const p = this.pending.get(e.data.id);
      if (!p) return;
      this.pending.delete(e.data.id);
      e.data.ok ? p.resolve(e.data.result) : p.reject(new Error(e.data.error));
    };
    this.worker.onerror = (ev: ErrorEvent) => {
      const msg = ev.message || "worker error";
      this.failure = new Error(msg);
      for (const p of this.pending.values()) p.reject(new Error(msg));
      this.pending.clear();
    };
  }

  dispose(): void {
    this.failure = new Error("Planner disposed");
    this.worker?.terminate();
    for (const pending of this.pending.values()) pending.reject(this.failure);
    this.pending.clear();
    this.routed.clear();
    this.routedInFlight.clear();
    this.routedWaiters.clear();
  }

  private call<T>(op: string, payload: unknown): Promise<T> {
    return this.send<T>(op, payload).reply;
  }

  /** a request and the id the worker answers it under */
  private send<T>(op: string, payload: unknown): { id: number; reply: Promise<T> } {
    if (this.failure) return { id: 0, reply: Promise.reject(this.failure) };
    const id = ++this.seq;
    const reply = new Promise<T>((resolve, reject) => {
      this.pending.set(id, { resolve: resolve as (v: unknown) => void, reject });
      this.worker.postMessage({ id, op, payload });
    });
    return { id, reply };
  }

  /**
   * start the wasm module and run one plan on a field of the worker's own, so
   * a later first plan does not wait for the module to compile. Nothing waits
   * for it; a request sent meanwhile runs after it.
   */
  warmUp(): void {
    this.call("warmUp", null).catch(() => {});
  }

  async planPreview(req: PlanRequest): Promise<PlanResult> {
    return decodePlan(await this.call<PlanWorkerResult>("plan", req), req.xs.length);
  }
  parsePack(toml: string): Promise<PackResult> { return this.call<PackResult>("pack", toml); }

  /** one PackHandle slot per backend: reloading frees the previous worker-side handle,
   *  and a failed load (bad TOML) leaves the previous pack active. */
  private readonly packToken = "active-pack";
  private packLoaded = false;
  /**
   * the latest routed plans against the loaded pack, by request JSON, oldest
   * first. The planner returns the same plan for the same request and pack,
   * so a request made again, such as the auto page planning the path its
   * in-place editor just planned, shares the first one's result, in flight or
   * settled. A pack load starts a new set; a failed plan is not kept.
   */
  private routed = new Map<string, Promise<PlanResult>>();
  /** the routed plans still waiting on the worker, by request JSON. */
  private routedInFlight = new Map<string, Promise<PlanResult>>();
  /** each routed plan waiting on the worker: its message id and how many callers wait for it. */
  private routedWaiters = new Map<Promise<PlanResult>, { id: number; waiting: number }>();

  /**
   * stop sharing the routed plans still waiting on the worker: a request made
   * again is sent again, so one the worker never answers can be asked again.
   * The plans in flight still answer the callers that asked for them.
   */
  forgetInFlight(): void {
    for (const [requestJson, planned] of this.routedInFlight) {
      if (this.routed.get(requestJson) === planned) this.routed.delete(requestJson);
    }
    this.routedInFlight.clear();
  }

  async loadPack(toml: string, robotRadiusM: number): Promise<PackReceipt> {
    this.routed.clear();
    this.routedInFlight.clear();
    const receipt = await this.call<PackReceipt>("packLoad", {
      token: this.packToken, packToml: toml, robotRadiusM,
    });
    this.packLoaded = true;
    return receipt;
  }

  planRouted(request: RoutedPlanRequest, options: PlanRoutedOptions = {}): Promise<PlanResult> {
    if (!this.packLoaded) return Promise.reject(new Error("no pack loaded: call loadPack() before planRouted()"));
    const { signal } = options;
    if (signal?.aborted) return Promise.reject(abortError(signal));
    const requestJson = JSON.stringify(request);
    const known = this.routed.get(requestJson);
    if (known) {
      this.routed.delete(requestJson);
      this.routed.set(requestJson, known);
      return this.waitFor(known, requestJson, signal);
    }
    const { id, reply } = this.send<PlanWorkerResult>("planRouted", { token: this.packToken, requestJson });
    const planned = reply.then((result) => decodePlan(result, request.targets.length + 1));
    this.routed.set(requestJson, planned);
    this.routedInFlight.set(requestJson, planned);
    this.routedWaiters.set(planned, { id, waiting: 0 });
    if (this.routed.size > ROUTED_KEPT) this.routed.delete(this.routed.keys().next().value!);
    const landed = () => {
      this.routedWaiters.delete(planned);
      if (this.routedInFlight.get(requestJson) === planned) this.routedInFlight.delete(requestJson);
    };
    planned.then(landed, () => {
      landed();
      if (this.routed.get(requestJson) === planned) this.routed.delete(requestJson);
    });
    return this.waitFor(planned, requestJson, signal);
  }

  /**
   * `planned` for a caller that stops waiting when `signal` aborts. A plan
   * every waiting caller has stopped waiting for is cancelled in the worker
   * and forgotten here, so the same request made again is planned again.
   * Without a signal the caller shares `planned` itself.
   */
  private waitFor(planned: Promise<PlanResult>, requestJson: string, signal: AbortSignal | undefined): Promise<PlanResult> {
    const waiters = this.routedWaiters.get(planned);
    if (!waiters) return planned;
    if (!signal) {
      // a caller that cannot stop waiting keeps the plan running
      waiters.waiting = Infinity;
      return planned;
    }
    waiters.waiting += 1;
    return new Promise<PlanResult>((resolve, reject) => {
      const stop = () => {
        reject(abortError(signal));
        waiters.waiting -= 1;
        if (waiters.waiting > 0 || this.routedWaiters.get(planned) !== waiters) return;
        this.routedWaiters.delete(planned);
        if (this.routedInFlight.get(requestJson) === planned) this.routedInFlight.delete(requestJson);
        if (this.routed.get(requestJson) === planned) this.routed.delete(requestJson);
        if (!this.failure) this.worker.postMessage({ id: ++this.seq, op: "cancelRouted", payload: { id: waiters.id } });
      };
      signal.addEventListener("abort", stop, { once: true });
      planned.then(
        (plan) => { signal.removeEventListener("abort", stop); resolve(plan); },
        (error) => { signal.removeEventListener("abort", stop); reject(error); },
      );
    });
  }
}
