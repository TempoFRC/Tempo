/** the `Speed` enum's levels, fastest first. FULL is the default. */
export const SPEED_LEVELS = ["FULL", "CAREFUL", "HALF", "CRAWL"] as const;
export type SpeedLevel = typeof SPEED_LEVELS[number];

/** names the `Speed` enum no longer has, each with the level that replaced it. PRECISE has none. */
export const RETIRED_SPEED_LEVELS: Readonly<Record<string, SpeedLevel | null>> = {
  FAST: "FULL", SMOOTH: "CAREFUL", GENTLE: "CRAWL", PRECISE: null,
};

// saved leg speeds under the Speed enum's earlier names. PRECISE (40% speed,
// 33% acceleration) loads as HALF, the nearest remaining level.
const STORED_SPEED_LEVELS: Readonly<Record<string, SpeedLevel>> = {
  FAST: "FULL", SMOOTH: "CAREFUL", PRECISE: "HALF", GENTLE: "CRAWL",
};

/** the current level for a stored leg speed; a current level or any other value comes back as is. */
export function storedSpeedLevel<T>(stored: T): T | SpeedLevel {
  return typeof stored === "string" && Object.hasOwn(STORED_SPEED_LEVELS, stored) ? STORED_SPEED_LEVELS[stored] : stored;
}

/** HALF and CRAWL are shares of FULL's resolved limits, with or without a drivetrain model. */
export const SHARE_OF_FULL: Readonly<Partial<Record<SpeedLevel, number>>> = { HALF: 0.5, CRAWL: 0.25 };
