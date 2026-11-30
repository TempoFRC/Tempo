import type { RobotConfig } from "./robotStore";

export type WheelTreadId = "spikeGrip" | "vexGripV2" | "blackNitrile" | "slickNeoprene" | "colson";

export interface WheelTread {
  readonly id: WheelTreadId;
  readonly label: string;
  readonly cof: number;
  /** the WheelTread member in Java and Python, and in C++. */
  readonly member: string;
  readonly cppMember: string;
}

/** Typical starting COF for each tread when fresh on carpet; Spike Grip is a planning default. */
export const WHEEL_TREADS = [
  { id: "spikeGrip", label: "Spike Grip (SDS)", cof: 1.6, member: "SPIKE_GRIP", cppMember: "SpikeGrip" },
  { id: "vexGripV2", label: "VEX Grip V2", cof: 1.916, member: "VEX_GRIP_V2", cppMember: "VexGripV2" },
  { id: "blackNitrile", label: "Black nitrile", cof: 1.542, member: "BLACK_NITRILE", cppMember: "BlackNitrile" },
  { id: "slickNeoprene", label: "Slick neoprene", cof: 0.978, member: "SLICK_NEOPRENE", cppMember: "SlickNeoprene" },
  { id: "colson", label: "Colson", cof: 0.899, member: "COLSON", cppMember: "Colson" },
] as const satisfies readonly WheelTread[];

export const WHEEL_TREAD_HINT = "Starting COF for fresh tread on carpet: SDS Spike Grip 1.6 (a planning default), VEX Grip V2 1.916, black nitrile 1.542, slick neoprene 0.978 and Colson 0.899. Worn tread grips less, so lower the COF as the tread wears or enter a measured COF. Selecting tread sets COF without changing radius. Custom keeps the current COF; a manual COF edit keeps the selected tread.";

export function normalizeWheelTread(value: unknown): WheelTreadId | null {
  return WHEEL_TREADS.find((tread) => tread.id === value)?.id ?? null;
}

export function calculatedWheelCof(config: Pick<RobotConfig, "wheelTread" | "cof" | "autoCof">): boolean {
  const tread = WHEEL_TREADS.find((entry) => entry.id === config.wheelTread);
  return !!tread && (config.autoCof ?? Number(config.cof) === tread.cof);
}

export function configuredWheelCof(config: Pick<RobotConfig, "wheelTread" | "cof" | "autoCof">): number {
  const tread = WHEEL_TREADS.find((entry) => entry.id === config.wheelTread);
  return calculatedWheelCof(config) ? tread!.cof
    : /^[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?$/i.test(config.cof.trim()) ? Number(config.cof) : NaN;
}

export function wheelTreadPatch(value: unknown): { wheelTread: WheelTreadId | null; cof?: string; autoCof: boolean } {
  const tread = WHEEL_TREADS.find((entry) => entry.id === value);
  return tread ? { wheelTread: tread.id, cof: String(tread.cof), autoCof: true } : { wheelTread: null, autoCof: false };
}
