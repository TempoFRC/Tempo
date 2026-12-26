// Cache each drive's preview by its inputs. Replan when those inputs change,
// a shared input changes (planner, robot, pack, alliance or default limits),
// or the store stops showing the cached result. Path edits also invalidate
// connections whose endpoints move. Planner exceptions are not cached, so
// the next pass retries them.

/** a drive's planning result, as the field toolbar reports it under the drive's name. */
export interface PlanOutcome {
  warnings?: readonly string[];
  /** the drive's line is not the routed plan, with the planner's reason where it gave one. */
  unrouted?: { reason?: string };
  /** the drive has no plan, and why. */
  blocked?: string;
}

interface Entry { inputs: string; outcome: PlanOutcome; shown: () => boolean }

export interface PlanMemo {
  /** forget every drive when any shared input is not the one the memo planned with. */
  share(inputs: readonly unknown[]): void;
  /** the outcome planned from `inputs` for `key`, while the store still shows that result. */
  reuse(key: string, inputs: string): PlanOutcome | undefined;
  /** `shown` says whether the store still shows the result planned from `inputs`. */
  remember(key: string, inputs: string, outcome: PlanOutcome, shown: () => boolean): void;
  /** forget every drive not in `keys`. */
  keep(keys: ReadonlySet<string>): void;
  clear(): void;
}

export function createPlanMemo(): PlanMemo {
  let shared: readonly unknown[] | null = null;
  const entries = new Map<string, Entry>();
  return {
    share(inputs) {
      if (shared && shared.length === inputs.length && inputs.every((value, index) => Object.is(value, shared![index]))) return;
      shared = inputs;
      entries.clear();
    },
    reuse(key, inputs) {
      const entry = entries.get(key);
      return entry && entry.inputs === inputs && entry.shown() ? entry.outcome : undefined;
    },
    remember(key, inputs, outcome, shown) {
      entries.set(key, { inputs, outcome, shown });
    },
    keep(keys) {
      for (const key of entries.keys()) if (!keys.has(key)) entries.delete(key);
    },
    clear() {
      entries.clear();
      shared = null;
    },
  };
}

/** the inputs a missing value plans alike with: an empty list, an end speed of 0, and limits of the path's own. */
const UNSET_WHEN = new Map<string, (value: unknown) => boolean>([
  ["rotTargets", isEmptyList], ["constraintZones", isEmptyList], ["avoidZones", isEmptyList], ["disableZones", isEmptyList],
  ["enableZones", isEmptyList], ["endVel", (value) => value === 0], ["robotLimits", (value) => value === false],
]);

function isEmptyList(value: unknown): boolean {
  return Array.isArray(value) && value.length === 0;
}

/**
 * a path drive's planner inputs as a memo key. A path open in the path editor
 * fills in an empty list, an end speed of 0 or limits of its own where the saved
 * path it was loaded from has none; the planner reads both alike, so both key alike.
 */
export function planInputsKey(inputs: object): string {
  return JSON.stringify(inputs, function (this: unknown, key, value) {
    return this === inputs && UNSET_WHEN.get(key)?.(value) ? undefined : value;
  });
}
