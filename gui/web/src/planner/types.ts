export type Lang = "java" | "python" | "cpp";

export interface PlanRequest {
  xs: number[]; ys: number[];
  maxV: number; maxA: number; maxC: number;
  samples: number;
  modes: number[];
  tx: number[]; ty: number[];
  // rotation and follower inputs: the preview runs the core's per-segment
  // heading profiles and reactive aim evaluator. See rust/wasm plan_preview.
  startHeadingRad: number;
  startVel: number; endVel: number;
  drivetrain: number; // 0 = swerve, 1 = differential
  trackM: number;
  kfSeg: number[];        // segment index (1-based, waypoint the segment ends at) per keyframe
  kfAt: number[];         // in-segment fraction per keyframe
  kfAngle: number[];      // target angle (rad) per keyframe
  kfTurn: number[];       // turn-rate cap (rad/s) per keyframe; NaN = none
  kfIsFacing: number[];   // 1 = facing/aim keyframe
  kfAimX: number[]; kfAimY: number[];
  /** the turn rate aims slew at without a cap of their own (rad/s); NaN = no limit. */
  maxAngularVelRadS: number;
}
export interface PlanResult {
  /** Certified planning exceptions, naming the authored leg. */
  warnings?: string[];
  samples: Float64Array;
  stride: number;
  count: number;
  duration: number;
  /** arrival times for the ordered authored waypoints, including repeated positions. */
  waypointTimes?: Float64Array;
  /** incoming-leg headings at the exact waypoint arrivals, before the next leg's aim. */
  waypointHeadings?: Float64Array;
  /** by waypoint, start first: the reach in meters of the bias the plan used. The stored reach
   *  where kept, a shorter one where the core shortened it to clear an obstacle, 0 where
   *  dropped and NaN where the waypoint has none. Absent from the plain preview. */
  biasReaches?: number[];
  /** by waypoint, start first, beside biasReaches: why the plan used less of that bias, in a few
   *  plain words ("would hit the hub"), "" where it kept the bias whole or there is none. */
  biasReasons?: string[];
  /** two to a waypoint, start first: the reach in meters of the bias the leg arriving at it,
   *  then the leg leaving it, planned with. Each side is judged only against the leg it shapes.
   *  NaN where the waypoint has no bias or no leg on that side. */
  biasSideReaches?: number[];
  /** two to a waypoint, beside biasSideReaches: why that side's leg used less of the bias. */
  biasSideReasons?: string[];
  /** departure times after editor-inserted junction waits; otherwise arrival times apply. */
  waypointDepartures?: Float64Array;
  /** where a route that ends moving hands the robot to the drive after it (`flow_out`); absent
   *  where it ends at rest. */
  exit?: PlanExit;
}

/** the end of a plan that ends moving: the pose, field-frame velocity and turn rate the drive after
 *  it starts from (a routed request's `entry`). */
export interface PlanExit {
  xM: number; yM: number; headingRad: number;
  vxMps: number; vyMps: number; omegaRadS: number;
}

export interface PlanWorkerResult {
  warnings?: string[];
  biasReaches?: number[];
  biasReasons?: string[];
  biasSideReaches?: number[];
  biasSideReasons?: string[];
  samples: Float64Array;
  waypointTimes: Float64Array;
  waypointHeadings?: Float64Array;
  /** `[x, y, heading, vx, vy, omega]`, as PreviewPlan.take_exit gives it. */
  exit?: Float64Array;
}
export interface PackResult {
  length: number; width: number;
  shapes: { cat: string; id: string; alliance: string | null; shape: unknown }[];

}

/** the overlay receipt a loaded PackHandle returns: the exact JSON `parse_pack`
 *  emits for the same TOML, so a `loadPack` subsumes a separate `parsePack` call.
 *  `symmetry`: 0 rotational, 1 mirror, 2 none (see rust/wasm pack_overlay_value). */
export interface PackReceipt {
  length: number; width: number;
  fieldCenter: [number, number];
  symmetry: number;
  shapes: { cat: string; id: string; alliance: string | null; shape: unknown }[];
}

/** one routed rotation keyframe (swerve only), with plan_preview kf_* semantics keyed
 *  to the target sequence: `seg` is the 1-based target ordinal, `at` the in-leg fraction.
 *  `at` is a fraction of the leg's path distance: `angle` reaches a fixed heading
 *  there, and `aim` activates continuous point facing there. Exactly one must be present. */
export interface RoutedKeyframe {
  seg: number;
  at: number;
  angle?: number;
  aim?: [number, number];
  /** an aim's window end, in (at, 1); absent holds the aim to the leg's end. */
  until?: number;
  turn_rate?: number;
  /** Resolve the preview point through the runtime aim evaluator. */
  reactive?: boolean;
}

/** JSON body for `plan_preview_routed`. The request carries intent (ordered targets);
 *  the planner owns the geometry between them. Field names mirror the wasm schema
 *  verbatim (see the doc comment on plan_preview_routed in rust/wasm/src/lib.rs);
 *  unknown fields are rejected on the Rust side. */
export interface RoutedFootprint {
  vertices: [number, number][];
  extension?: { front_m: number; back_m: number; left_m: number; right_m: number };
}

export interface RoutedPlanRequest {
  obstacle_margin_m?: number;
  max_angular_velocity_rad_s?: number;
  max_angular_acceleration_rad_s2?: number;
  avoid_regions?: import("../code/codegen").AvoidZoneSpec[];
  disable_zones?: string[];
  enable_zones?: string[];
  alliance: number; // 0 Blue, 1 Red, 2 Neutral
  /** `bias`: the start pose's `Bias.toward`, [dx, dy] as a target's; the direction the
   *  first leg leaves the start from rest. */
  start: { x: number; y: number; heading: number; bias?: [number, number] };
  targets: {
    x: number; y: number;
    vias?: [number, number][];
    /** terrain this leg drives through, in order. The planner resolves each to the
     *  point the route threads, so the preview crosses what the source says it does. */
    cross?: ({ id: string; allowance_m?: number; target?: { xM: number; yM: number; headingRad?: number } } | string)[];
    /** this leg is a chord polyline (the Composer's `.curve(STRAIGHT)`). */
    straight?: boolean;
    /** `Bias.toward` at this target: the unit direction times the reach, [dx, dy] in the
     *  request's frame, whose tip is where the curve's Bezier control point sits. It sets
     *  the end tangent of the leg arriving here and the start tangent of the leg leaving,
     *  three times this vector. */
    bias?: [number, number];
    /** the waypoint's heading is Any: the planner picks the heading fastest for the
     *  whole route, as the robot does for `.to(x, y)`. Absent on a differential drive. */
    free_heading?: boolean;
    /** Rotation Locks and Keys on the leg ending here, at fractions of its path distance. */
    rotation_locks?: { at: number; kind: "lock" | "key" }[];
    /** speed carried through this target in m/s; 0 stops there (Arrival.STOP / through(f)). */
    speed_cap_mps?: number;
    keep_in?: NonNullable<import("../features/paths/pathEditorStore").Waypoint["keepIn"]>;
    /** overrides footprint.extension for this leg; null means the retracted body. */
    extension?: RoutedFootprint["extension"] | null;
    /** start a separate plan at the previous target, preserving its carried speed. */
    break_before?: boolean;
    /** Position arrival and aim rejoin tolerances for this leg. */
    tolerance?: { translation_m: number; rotation_rad: number };
    /** limits for this leg; omitted fields inherit route-wide limits. */
    constraints?: { max_velocity_mps: number; max_acceleration_mps2: number; max_centripetal_mps2: number; end_velocity_mps?: number;
      max_angular_velocity_rad_s?: number; max_angular_acceleration_rad_s2?: number };
  }[];
  /** the robot's body in its own frame (metres), plus how far it extends. With
   *  it the planner sweeps the real footprint along the plan and repairs any
   *  clip; without it only a circle around the centre is checked. */
  footprint?: RoutedFootprint;
  constraints: {
    max_velocity_mps: number;
    max_acceleration_mps2: number;
    max_centripetal_mps2: number;
    max_angular_velocity_rad_s?: number;
    max_angular_acceleration_rad_s2?: number;
    start_velocity_mps?: number;
    end_velocity_mps?: number;
  };
  drivetrain?: number; // 0 holonomic (default) | 1 differential
  track_m?: number;
  /** present for a mecanum drive, with drivetrain 0. turn_radius_m is the largest |x| + |y| over the wheel offsets. */
  mecanum?: { strafe_efficiency: number; turn_radius_m: number; mecanum_margin: number };
  samples?: number;
  keyframes?: RoutedKeyframe[];
  /** the motion the robot flows in with from the drive before: its field-frame velocity, turn rate
   *  and heading. The first plan leaves along it, or turns onto its own way within the join's
   *  velocity step. */
  entry?: { velocity: [number, number]; omega?: number; heading?: number; at?: [number, number] };
  /** the drive the route hands the robot to without stopping: the speed the join carries before the
   *  plans on both sides lower it (route_join_query's `capMps`), and that drive's request. The route
   *  ends at the speed both plans reach, and the result carries its `exit`. */
  flow_out?: { cap_mps: number; next: RoutedPlanRequest; with_entry?: boolean };
}

export interface PlanRoutedOptions {
  /** when aborted, this caller stops waiting for the plan. */
  signal?: AbortSignal;
}

export interface PlannerService {
  init(): Promise<void>;
  planPreview(req: PlanRequest): Promise<PlanResult>;
  parsePack(toml: string): Promise<PackResult>;
  /** build a worker-side PackHandle (bakes the field for both alliances) and make it the
   *  active pack for planRouted. Resolves to the pack's overlay receipt. */
  loadPack(toml: string, robotRadiusM: number): Promise<PackReceipt>;
  /** plan the routed, obstacle-aware preview against the active pack, through the
   *  same pipeline the robot runs. Same flat [t,x,y,heading,speed] decode as planPreview.
   *  An aborted `signal` rejects with an AbortError; the plan stops in the worker once no
   *  caller waits for it. */
  planRouted(request: RoutedPlanRequest, options?: PlanRoutedOptions): Promise<PlanResult>;
  /** stop sharing routed plans still in flight, so the same request made again goes to the worker again. */
  forgetInFlight?(): void;
}

export const PREVIEW_STRIDE = 5;

/** neutral rotation/follower fields for a geometry-only plan request (tests / driver hooks). */
export const PLAN_ROTATION_DEFAULTS = {
  startHeadingRad: 0, startVel: 0, endVel: 0, drivetrain: 0, trackM: 0,
  kfSeg: [] as number[], kfAt: [] as number[], kfAngle: [] as number[], kfTurn: [] as number[],
  kfIsFacing: [] as number[], kfAimX: [] as number[], kfAimY: [] as number[], maxAngularVelRadS: NaN,
};

/** wrap a flat [t,x,y,heading,speed]* sample array as a PlanResult. */
export function toPlanResult(flat: Float64Array, stride = PREVIEW_STRIDE, waypointTimes?: Float64Array, waypointHeadings?: Float64Array): PlanResult {
  const count = Math.floor(flat.length / stride);
  const duration = count > 0 ? flat[(count - 1) * stride] : 0;
  return { samples: flat, stride, count, duration, ...(waypointTimes === undefined ? {} : { waypointTimes }),
    ...(waypointHeadings === undefined ? {} : { waypointHeadings }) };
}
