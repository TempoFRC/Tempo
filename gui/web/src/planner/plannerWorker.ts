/// <reference lib="webworker" />
import init, { PackHandle, plan_preview_with_waypoints, plan_preview_routed_with_waypoints, parse_pack, start_routed_preview } from "@pkg/wasm.js";
import wasmUrl from "@pkg/wasm_bg.wasm?url";
import type { PackReceipt, PlanRequest, PlanWorkerResult, RoutedPlanRequest } from "./types";
import { normalizePack } from "./normalizePack";
import { DEFAULT_BUNDLED_PACK } from "../features/packs/bundledRegistry";
const warmUpPackToml = DEFAULT_BUNDLED_PACK.toml;
import { correctlyRoundedHypot } from "../features/robot/correctlyRoundedHypot";
import { nextTask } from "./nextTask";

/** start the module once and share the promise; a start that fails is
 *  dropped so the next request tries again instead of failing forever. */
export function retryingBoot(start: () => Promise<unknown>): () => Promise<unknown> {
  let ready: Promise<unknown> | null = null;
  return () => (ready ??= start().catch((error) => { ready = null; throw error; }));
}

// init takes { module_or_path }; the bare-URL form is deprecated and warns on every load.
const boot = retryingBoot(() => init({ module_or_path: wasmUrl }));

type Req = { id: number; op: string; payload: any };

export interface PackHandleLike {
  free(): void;
  overlay_json(): string;
}

export interface PreviewPlanLike {
  take_samples(): Float64Array;
  take_waypoint_times(): Float64Array;
  take_warnings?(): string[];
  take_waypoint_headings?(): Float64Array;
  take_bias_reaches?(): Float64Array;
  take_bias_reasons?(): string[];
  take_bias_side_reaches?(): Float64Array;
  take_bias_side_reasons?(): string[];
  take_exit?(): Float64Array;
  free(): void;
}

/** a preview's buffers and notes, read out of the wasm object before it is freed. */
export function takePreview(preview: PreviewPlanLike): PlanWorkerResult {
  try {
    const warnings = preview.take_warnings?.() ?? [];
    const waypointHeadings = preview.take_waypoint_headings?.();
    const biasReaches = preview.take_bias_reaches?.();
    const biasReasons = preview.take_bias_reasons?.();
    const biasSideReaches = preview.take_bias_side_reaches?.();
    const biasSideReasons = preview.take_bias_side_reasons?.();
    const exit = preview.take_exit?.();
    return { samples: preview.take_samples(), waypointTimes: preview.take_waypoint_times(),
      ...(exit?.length ? { exit } : {}),
      ...(warnings.length ? { warnings } : {}),
      ...(biasReaches?.length ? { biasReaches: Array.from(biasReaches) } : {}),
      ...(biasReasons?.length ? { biasReasons: Array.from(biasReasons) } : {}),
      ...(biasSideReaches?.length ? { biasSideReaches: Array.from(biasSideReaches) } : {}),
      ...(biasSideReasons?.length ? { biasSideReasons: Array.from(biasSideReasons) } : {}),
      ...(waypointHeadings === undefined ? {} : { waypointHeadings }) };
  } finally {
    preview.free();
  }
}

/** a routed preview the wasm module plans in bounded steps (`start_routed_preview`). */
export interface RoutedJobLike {
  /** Geometry work doubles per step; facing work stays capped at min(work, 1024). True once finished. */
  step(work: number): boolean;
  /** the finished preview; throws the planner's error. */
  take(): PreviewPlanLike;
  free(): void;
}

/** the wasm surface the plan ops need; injectable so the routed-preview protocol can be
 *  tested against fakes and driven with the real (initSync'd) pkg from Node tests. */
export interface PlanWasmApi {
  planPreview: (...args: Parameters<typeof plan_preview_with_waypoints>) => PreviewPlanLike;
  parsePack: (toml: string) => string;
  makePackHandle: (packToml: string, robotRadiusM: number) => PackHandleLike;
  planRouted: (handle: PackHandleLike, requestJson: string) => PreviewPlanLike;
  /** plans a routed preview in steps, so a cancel can land between them; without it, a routed plan runs whole. */
  startRouted?: (handle: PackHandleLike, requestJson: string) => RoutedJobLike;
}

/**
 * the fresh work, in spline segments fitted and samples profiled, a routed
 * preview's first step may do before it yields; each later step may do twice
 * the one before. A plan of one changed group is one to three hundred units;
 * a first step of a cold ten-group auto took about a millisecond of wasm on a
 * desktop (2026-10-09). A step stops only between plans, so one group's route
 * search is never split.
 */
export const ROUTED_STEP_WORK = 1000;

/** a routed plan dropped by `cancelRouted` before it finished. */
export class RoutedPlanCancelled extends Error {
  constructor() {
    super("routed plan cancelled");
    this.name = "RoutedPlanCancelled";
  }
}

/** the default robot's planning radius, its bumper corner from the drivetrain origin, m. */
const WARM_UP_RADIUS_M = correctlyRoundedHypot(0.41275, 0.41275);

/**
 * a plan around the shipped field's hub with the default robot turning
 * through it, the kind of plan the editor asks for first: it runs the pack
 * parse, the field bake, the route search, the swept footprint checks and the
 * trajectory profile once, so the first plans the page asks for run on code
 * the engine has already compiled.
 */
export const WARM_UP_REQUEST: RoutedPlanRequest = {
  alliance: 0,
  start: { x: 2.2, y: 4.0, heading: 0 },
  targets: [{ x: 7.5, y: 4.0 }],
  constraints: { max_velocity_mps: 4.5, max_acceleration_mps2: 3, max_centripetal_mps2: 8.1, start_velocity_mps: 0, end_velocity_mps: 0 },
  drivetrain: 0,
  track_m: 0,
  samples: 240,
  keyframes: [{ seg: 1, at: 1, angle: Math.PI }],
  footprint: { vertices: [[0.41275, 0.41275], [-0.41275, 0.41275], [-0.41275, -0.41275], [0.41275, -0.41275]] },
};

export interface PackLoadPayload { token: string; packToml: string; robotRadiusM: number; }
export interface PlanRoutedPayload { token: string; requestJson: string; }

/** single owner of the worker-side PackHandle slots (keyed by caller token; loading a
 *  token again frees the handle it replaces, so slots never leak across reloads). */
export function createPlanWorkerController(api: PlanWasmApi) {
  const packSlots = new Map<string, PackHandleLike>();

  const handle = (op: string, payload: unknown): unknown => {
    switch (op) {
      case "plan": {
        const r = payload as PlanRequest;
        return takePreview(api.planPreview(
          new Float64Array(r.xs), new Float64Array(r.ys),
          r.maxV, r.maxA, r.maxC, r.samples,
          new Uint8Array(r.modes), new Float64Array(r.tx), new Float64Array(r.ty),
          r.startHeadingRad, r.startVel, r.endVel, r.drivetrain, r.trackM,
          new Uint32Array(r.kfSeg), new Float64Array(r.kfAt), new Float64Array(r.kfAngle),
          new Float64Array(r.kfTurn), new Uint8Array(r.kfIsFacing),
          new Float64Array(r.kfAimX), new Float64Array(r.kfAimY), r.maxAngularVelRadS,
        ));
      }
      case "pack":
        return normalizePack(api.parsePack(payload as string));
      case "packLoad": {
        const p = payload as PackLoadPayload;
        if (typeof p?.token !== "string" || p.token.length === 0) throw new Error("packLoad requires a token");
        // construct before evicting: a bad TOML must leave the previous handle usable.
        const next = api.makePackHandle(p.packToml, p.robotRadiusM);
        const previous = packSlots.get(p.token);
        packSlots.set(p.token, next);
        previous?.free();
        return JSON.parse(next.overlay_json()) as PackReceipt;
      }
      case "planRouted": {
        const p = payload as PlanRoutedPayload;
        const pack = packSlots.get(p?.token as string);
        if (pack == null) throw new Error(`no pack loaded for token '${p?.token}': send packLoad first`);
        return takePreview(api.planRouted(pack, p.requestJson));
      }
      case "warmUp": {
        // a handle of its own, freed at once: the page's pack slots and their caches are untouched.
        const warm = api.makePackHandle(warmUpPackToml, WARM_UP_RADIUS_M);
        try {
          takePreview(api.planRouted(warm, JSON.stringify(WARM_UP_REQUEST)));
        } finally {
          warm.free();
        }
        return null;
      }
      default:
        throw new Error(`unknown op ${op}`);
    }
  };

  // the routed plans queued or running, by message id, and those a cancel has dropped.
  const routedJobs = new Set<number>();
  const cancelled = new Set<number>();

  /**
   * `handle`, with a routed plan made in steps: between steps the worker
   * answers the messages waiting for it, a cancel among them, and a plan
   * cancelled before or while it runs rejects with RoutedPlanCancelled. The
   * steps' plans stay in the handle's plan cache, which serves them to the next
   * request, so a cancelled preview's finished groups are not made again.
   */
  const run = async (op: string, payload: unknown, id: number, yieldTask: () => Promise<void> = nextTaskPromise): Promise<unknown> => {
    if (op !== "planRouted") return handle(op, payload);
    routedJobs.add(id);
    try {
      if (cancelled.has(id)) throw new RoutedPlanCancelled();
      if (!api.startRouted) return handle(op, payload);
      const p = payload as PlanRoutedPayload;
      const pack = packSlots.get(p?.token as string);
      if (pack == null) throw new Error(`no pack loaded for token '${p?.token}': send packLoad first`);
      const job = api.startRouted(pack, p.requestJson);
      try {
        while (!job.step(ROUTED_STEP_WORK)) {
          await yieldTask();
          if (cancelled.has(id)) throw new RoutedPlanCancelled();
        }
        return takePreview(job.take());
      } finally {
        job.free();
      }
    } finally {
      routedJobs.delete(id);
      cancelled.delete(id);
    }
  };

  /** note routed plan `id` as queued, so a cancel that arrives before it starts drops it. */
  const track = (id: number): void => {
    routedJobs.add(id);
  };

  /** drop routed plan `id` at its next step, or before it starts; a plan already answered is left alone. */
  const cancel = (id: number): void => {
    if (routedJobs.has(id)) cancelled.add(id);
  };

  const destroy = (): void => {
    const handles = [...packSlots.values()];
    packSlots.clear();
    for (const h of handles) h.free();
  };

  return { handle, run, track, cancel, destroy };
}

/** a promise settled on the next task (nextTask). */
function nextTaskPromise(): Promise<void> {
  return new Promise((resolve) => { nextTask(resolve); });
}

/** the sample buffers of a plan result, so postMessage moves them instead of copying. */
export function transferables(result: unknown): ArrayBuffer[] {
  const r = result as Partial<PlanWorkerResult> | null | undefined;
  const out: ArrayBuffer[] = [];
  for (const view of [r?.samples, r?.waypointTimes, r?.waypointHeadings]) {
    if (view instanceof Float64Array && view.buffer instanceof ArrayBuffer && !out.includes(view.buffer)) out.push(view.buffer);
  }
  return out;
}

const planController = createPlanWorkerController({
  planPreview: plan_preview_with_waypoints,
  parsePack: parse_pack,
  makePackHandle: (packToml, robotRadiusM) => new PackHandle(packToml, robotRadiusM),
  planRouted: (handle, requestJson) => plan_preview_routed_with_waypoints(handle as PackHandle, requestJson),
  startRouted: (handle, requestJson) => start_routed_preview(handle as PackHandle, requestJson),
});

const workerScope = typeof WorkerGlobalScope !== "undefined" && self instanceof WorkerGlobalScope
  ? self as unknown as DedicatedWorkerGlobalScope
  : null;

// requests run one at a time in the order they arrive; a cancel is taken at
// once, between the steps of the routed plan it names, and has no reply.
let queue: Promise<void> = Promise.resolve();
if (workerScope != null) workerScope.onmessage = (e: MessageEvent<Req>) => {
  const { id, op, payload } = e.data;
  if (op === "cancelRouted") {
    planController.cancel((payload as { id: number }).id);
    return;
  }
  if (op === "planRouted") planController.track(id);
  queue = queue.then(async () => {
    try {
      await boot();
      const result = await planController.run(op, payload, id);
      workerScope.postMessage({ id, ok: true, result }, transferables(result));
    } catch (err) {
      workerScope.postMessage({ id, ok: false, error: String((err as Error)?.message ?? err) });
    }
  });
};

workerScope?.addEventListener("error", () => { planController.destroy(); });
workerScope?.addEventListener("unhandledrejection", () => { planController.destroy(); });
