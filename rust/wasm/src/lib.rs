// wasm: WebAssembly bindings for Tempo planning and game packs.

#![cfg_attr(test, allow(clippy::disallowed_methods))]

use serde_json::{json, Value};
use std::sync::Arc;

/// Pack-independent authoring queries, including drive physics and static route headings.
#[wasm_bindgen::prelude::wasm_bindgen]
pub fn authoring_query(request: &str) -> Result<String, wasm_bindgen::JsValue> {
    let request = serde_json::from_str(request)
        .map_err(|error| wasm_bindgen::JsValue::from_str(&error.to_string()))?;
    tempo_core::authoring::query(&request, None)
        .map(|answer| answer.to_string())
        .map_err(|error| wasm_bindgen::JsValue::from_str(&error))
}
use tempo_core::aim::{self, AimState};
use tempo_core::auto_runtime::{
    bias_collision_warning, bias_rejection_words, bias_shortened_warning, bias_tangent_from_handle,
    boundary_route_chord, flow_onto, junction_reverses, junction_turn_scale, legs_share_one_plan,
    prepare_junction_plans_until, routed_junction_turn_scale, BIAS_ARRIVING, BIAS_LEAVING,
    BIAS_SHRINKS, BIAS_SHRINK_FACTOR, BIAS_TANGENT_PER_REACH, FLOW_STEP_LOOPS,
};
use tempo_core::field::{
    parse_game_pack, Alliance, GamePack, KeepIn, Obstacle, Point2d, RobotExtension, RobotFootprint,
    Shape,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::pathfinding::{bake_field_key, PlanGraphCache};
use tempo_core::replanner::{segment_cross_mask, ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{compute_heading_profile, HeadingSpec, RotationKeyframe};
use tempo_core::rotation_locks::{self, LockSpan};
use tempo_core::spline::{SegmentMode, Spline, Vector2d};
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints, TrajectoryState};
use tempo_core::traversal::{Crossing, CrossingTarget};
use wasm_bindgen::prelude::*;

/// number of f64 values per sample returned by [`plan_preview`]:
/// `[t_s, x_m, y_m, heading_rad, speed_mps]`.
#[wasm_bindgen]
pub fn preview_stride() -> usize {
    5
}

fn json_object<'a>(
    value: &'a Value,
    name: &str,
) -> Result<&'a serde_json::Map<String, Value>, String> {
    value
        .as_object()
        .ok_or_else(|| format!("{name} must be an object"))
}

fn json_finite(value: &Value, name: &str) -> Result<f64, String> {
    value
        .as_f64()
        .filter(|number| number.is_finite())
        .ok_or_else(|| format!("{name} must be finite"))
}

/// plan a trajectory through the waypoints and return `samples` evenly spaced
/// time samples for the editor, each
/// `[t, x, y, heading, speed]` (see [`preview_stride`]).
///
/// uses [`Spline::fit_with_tangents`], [`Trajectory::build`] or
/// [`Trajectory::build_differential`], and [`compute_heading_profile`]. Waypoints
/// define the route; this entry point does not perform obstacle routing.
///
/// `modes` is one byte per segment (length `xs.len() - 1`): `0` = Smooth
/// (Catmull-Rom), `1` = Straight (chord line). Pass an empty slice for all-smooth.
///
/// rotation is supplied as flat per-keyframe arrays (all the same length): each
/// keyframe belongs to segment `kf_seg[j]` (the 1-based waypoint index its
/// segment ends at) at in-segment fraction `kf_at[j]`, reaching `kf_angle[j]`
/// (rad) with optional turn-rate cap `kf_turn[j]` (rad/s; NaN = none). A facing
/// keyframe (`kf_is_facing[j] != 0`) instead aims at `(kf_aim_x[j], kf_aim_y[j])`
/// continuously from the planned position after that straight-line progress fraction. A
/// fixed waypoint end-heading is a keyframe at fraction 1.0 of its segment
/// (the JS side folds it in). `drivetrain`: 0 = swerve (holonomic, keyframe
/// rotation), 1 = differential (tank: faces travel, ignores keyframes) built
/// with the wheel-speed-vs-curvature cap for `track_m`.
///
/// Fixed heading profiles use each leg's planned waypoint times. Reactive aims
/// use the core runtime's activation order and slew state on a 20 ms ideal-pose
/// loop. A following held leg carries the preceding leg's exit heading.
///
/// errors (surfaced to JS as exceptions) on fewer than 2 waypoints, mismatched
/// `xs`/`ys` lengths, a degenerate spline, a `samples` count that is not an
/// integer in `[2, 100000]`, or any non-finite number: waypoint, constraint,
/// heading, track width, keyframe fraction, angle or aim. The two documented
/// NaN sentinels (`tx`/`ty` = automatic tangent, `kf_turn` = no cap) stay
/// sentinels; an infinite value in those slots is an error like any other.
/// the routed preview rejects the same inputs. The editor keeps its last
/// plan when either pipeline rejects a request.
// Waypoints, constraints, per-segment overrides, and rotation keyframes cross
// the WASM boundary as separate typed arrays.
#[allow(clippy::too_many_arguments)]
#[wasm_bindgen]
pub fn plan_preview(
    xs: &[f64],
    ys: &[f64],
    max_velocity_mps: f64,
    max_acceleration_mps2: f64,
    max_centripetal_mps2: f64,
    samples: f64,
    modes: &[u8],
    tx: &[f64],
    ty: &[f64],
    start_heading_rad: f64,
    start_velocity_mps: f64,
    end_velocity_mps: f64,
    drivetrain: u8,
    track_m: f64,
    kf_seg: &[u32],
    kf_at: &[f64],
    kf_angle: &[f64],
    kf_turn: &[f64],
    kf_is_facing: &[u8],
    kf_aim_x: &[f64],
    kf_aim_y: &[f64],
) -> Result<Vec<f64>, JsValue> {
    plan_preview_checked(
        xs,
        ys,
        max_velocity_mps,
        max_acceleration_mps2,
        max_centripetal_mps2,
        samples,
        modes,
        tx,
        ty,
        start_heading_rad,
        start_velocity_mps,
        end_velocity_mps,
        drivetrain,
        track_m,
        kf_seg,
        kf_at,
        kf_angle,
        kf_turn,
        kf_is_facing,
        kf_aim_x,
        kf_aim_y,
    )
    .map_err(|e| JsValue::from_str(&e))
}

/// Preview samples and ordered authored waypoint boundary times.
#[wasm_bindgen]
pub struct PreviewPlan {
    samples: Vec<f64>,
    waypoint_times: Vec<f64>,
    warnings: Vec<String>,
    waypoint_headings: Vec<f64>,
    bias_reaches: Vec<f64>,
    bias_reasons: Vec<String>,
    bias_side_reaches: Vec<f64>,
    bias_side_reasons: Vec<String>,
    /// where a route that ends moving hands the robot to the drive after it
    /// (request `flow_out`): `[x_m, y_m, heading_rad, vx_mps, vy_mps,
    /// omega_rad_s]`, empty where it ends at rest
    exit: Vec<f64>,
    /// the speed the plan's first group leaves its start with and that
    /// plan's duration, `[speed_mps, duration_s]`, kept only by a plan of
    /// that group alone
    departure: Vec<f64>,
}

impl PreviewPlan {
    /// a plan with nothing in it, which a negotiation's probe fills
    fn empty() -> Self {
        Self {
            samples: Vec::new(),
            waypoint_times: Vec::new(),
            warnings: Vec::new(),
            waypoint_headings: Vec::new(),
            bias_reaches: Vec::new(),
            bias_reasons: Vec::new(),
            bias_side_reaches: Vec::new(),
            bias_side_reasons: Vec::new(),
            exit: Vec::new(),
            departure: Vec::new(),
        }
    }
}

#[wasm_bindgen]
impl PreviewPlan {
    /// transfer the flat [time, x, y, heading, speed] samples to the caller.
    pub fn take_samples(&mut self) -> Vec<f64> {
        std::mem::take(&mut self.samples)
    }

    /// Transfer where the route hands the robot to the drive after it, as
    /// `[x_m, y_m, heading_rad, vx_mps, vy_mps, omega_rad_s]`: the end of its
    /// last plan, which ends moving where the request's `flow_out` carries
    /// speed through the join. Empty where the route ends at rest. The next
    /// drive's request takes it as its `entry`.
    pub fn take_exit(&mut self) -> Vec<f64> {
        std::mem::take(&mut self.exit)
    }

    /// Transfer plain leg-specific planning warnings to the caller.
    pub fn take_warnings(&mut self) -> Vec<String> {
        std::mem::take(&mut self.warnings)
    }

    /// transfer the boundary times, in authored waypoint order, to the caller.
    pub fn take_waypoint_times(&mut self) -> Vec<f64> {
        std::mem::take(&mut self.waypoint_times)
    }

    /// Transfer incoming-leg headings at the exact authored waypoint boundaries.
    /// A junction wait holds this heading before the next leg's aim activates.
    pub fn take_waypoint_headings(&mut self) -> Vec<f64> {
        std::mem::take(&mut self.waypoint_headings)
    }

    /// Transfer, by waypoint (the start first), the reach of the bias the
    /// plan used there: the authored reach, a shorter one where the plan
    /// shortened it to clear an obstacle, 0 where it left it out, NaN where
    /// the waypoint has none. Empty from a preview that takes no biases.
    pub fn take_bias_reaches(&mut self) -> Vec<f64> {
        std::mem::take(&mut self.bias_reaches)
    }

    /// Transfer, by waypoint (the start first), why the plan shortened or
    /// left out the bias there, in a few plain words ("would hit the hub",
    /// "would loop back"), empty where it kept the bias whole or there is
    /// none. Empty from a preview that takes no biases.
    pub fn take_bias_reasons(&mut self) -> Vec<String> {
        std::mem::take(&mut self.bias_reasons)
    }

    /// Transfer, two to a waypoint (the start first), the reach of the bias
    /// each leg beside it planned with: the leg arriving, then the leg
    /// leaving. Each side is judged only against the leg it shapes, so the
    /// two can differ. NaN where the waypoint has no bias or no leg on that
    /// side. Empty from a preview that takes no biases.
    pub fn take_bias_side_reaches(&mut self) -> Vec<f64> {
        std::mem::take(&mut self.bias_side_reaches)
    }

    /// Transfer, two to a waypoint as [`Self::take_bias_side_reaches`], why
    /// the leg on that side shortened or left out the bias, empty where it
    /// kept it whole. Empty from a preview that takes no biases.
    pub fn take_bias_side_reasons(&mut self) -> Vec<String> {
        std::mem::take(&mut self.bias_side_reasons)
    }
}

/// plan a preview with one boundary time per input waypoint.
#[allow(clippy::too_many_arguments)]
#[wasm_bindgen]
pub fn plan_preview_with_waypoints(
    xs: &[f64],
    ys: &[f64],
    max_velocity_mps: f64,
    max_acceleration_mps2: f64,
    max_centripetal_mps2: f64,
    samples: f64,
    modes: &[u8],
    tx: &[f64],
    ty: &[f64],
    start_heading_rad: f64,
    start_velocity_mps: f64,
    end_velocity_mps: f64,
    drivetrain: u8,
    track_m: f64,
    kf_seg: &[u32],
    kf_at: &[f64],
    kf_angle: &[f64],
    kf_turn: &[f64],
    kf_is_facing: &[u8],
    kf_aim_x: &[f64],
    kf_aim_y: &[f64],
    max_angular_velocity_rad_s: f64,
) -> Result<PreviewPlan, JsValue> {
    plan_preview_with_waypoints_checked(
        xs,
        ys,
        max_velocity_mps,
        max_acceleration_mps2,
        max_centripetal_mps2,
        samples,
        modes,
        tx,
        ty,
        start_heading_rad,
        start_velocity_mps,
        end_velocity_mps,
        drivetrain,
        track_m,
        kf_seg,
        kf_at,
        kf_angle,
        kf_turn,
        kf_is_facing,
        kf_aim_x,
        kf_aim_y,
        max_angular_velocity_rad_s,
    )
    .map_err(|error| JsValue::from_str(&error))
}

#[allow(clippy::too_many_arguments)]
fn plan_preview_with_waypoints_checked(
    xs: &[f64],
    ys: &[f64],
    max_velocity_mps: f64,
    max_acceleration_mps2: f64,
    max_centripetal_mps2: f64,
    samples: f64,
    modes: &[u8],
    tx: &[f64],
    ty: &[f64],
    start_heading_rad: f64,
    start_velocity_mps: f64,
    end_velocity_mps: f64,
    drivetrain: u8,
    track_m: f64,
    kf_seg: &[u32],
    kf_at: &[f64],
    kf_angle: &[f64],
    kf_turn: &[f64],
    kf_is_facing: &[u8],
    kf_aim_x: &[f64],
    kf_aim_y: &[f64],
    max_angular_velocity_rad_s: f64,
) -> Result<PreviewPlan, String> {
    plan_preview_impl(
        xs,
        ys,
        max_velocity_mps,
        max_acceleration_mps2,
        max_centripetal_mps2,
        samples,
        modes,
        tx,
        ty,
        start_heading_rad,
        start_velocity_mps,
        end_velocity_mps,
        drivetrain,
        track_m,
        kf_seg,
        kf_at,
        kf_angle,
        kf_turn,
        kf_is_facing,
        kf_aim_x,
        kf_aim_y,
        max_angular_velocity_rad_s,
        true,
    )
}

/// upper bound on preview samples, shared by both preview entry points.
const MAX_PREVIEW_SAMPLES: usize = 100_000;

/// the sample count both previews accept: an integer in
/// `[2, MAX_PREVIEW_SAMPLES]`. Anything else is a request error rather than
/// a clamp. `plan_preview` receives the count as an f64 so a JS caller's `-1`
/// or `2.9` arrives as written instead of wrapping through an unsigned
/// conversion; the routed preview reads the same rule from JSON.
fn preview_sample_count(samples: f64) -> Result<usize, String> {
    if samples.is_finite()
        && samples.fract() == 0.0
        && (2.0..=MAX_PREVIEW_SAMPLES as f64).contains(&samples)
    {
        Ok(samples as usize)
    } else {
        Err(format!(
            "samples must be an integer in [2, {MAX_PREVIEW_SAMPLES}]"
        ))
    }
}

/// a number crossing the boundary as a plain f64 argument or array element.
fn finite_arg(value: f64, name: &str) -> Result<f64, String> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(format!("{name} must be finite"))
    }
}

/// validation + planning logic for [`plan_preview`]; see that export's doc
/// comment for the argument layout and output encoding. Plain
/// `Result<_, String>` so the rejection paths are testable off wasm32 (a
/// `JsValue` cannot be constructed there), the same split as
/// [`PackHandle::plan_preview_routed_checked`].
#[allow(clippy::too_many_arguments)]
pub fn plan_preview_checked(
    xs: &[f64],
    ys: &[f64],
    max_velocity_mps: f64,
    max_acceleration_mps2: f64,
    max_centripetal_mps2: f64,
    samples: f64,
    modes: &[u8],
    tx: &[f64],
    ty: &[f64],
    start_heading_rad: f64,
    start_velocity_mps: f64,
    end_velocity_mps: f64,
    drivetrain: u8,
    track_m: f64,
    kf_seg: &[u32],
    kf_at: &[f64],
    kf_angle: &[f64],
    kf_turn: &[f64],
    kf_is_facing: &[u8],
    kf_aim_x: &[f64],
    kf_aim_y: &[f64],
) -> Result<Vec<f64>, String> {
    plan_preview_impl(
        xs,
        ys,
        max_velocity_mps,
        max_acceleration_mps2,
        max_centripetal_mps2,
        samples,
        modes,
        tx,
        ty,
        start_heading_rad,
        start_velocity_mps,
        end_velocity_mps,
        drivetrain,
        track_m,
        kf_seg,
        kf_at,
        kf_angle,
        kf_turn,
        kf_is_facing,
        kf_aim_x,
        kf_aim_y,
        f64::INFINITY,
        false,
    )
    .map(|plan| plan.samples)
}

#[allow(clippy::too_many_arguments)]
fn plan_preview_impl(
    xs: &[f64],
    ys: &[f64],
    max_velocity_mps: f64,
    max_acceleration_mps2: f64,
    max_centripetal_mps2: f64,
    samples: f64,
    modes: &[u8],
    tx: &[f64],
    ty: &[f64],
    start_heading_rad: f64,
    start_velocity_mps: f64,
    end_velocity_mps: f64,
    drivetrain: u8,
    track_m: f64,
    kf_seg: &[u32],
    kf_at: &[f64],
    kf_angle: &[f64],
    kf_turn: &[f64],
    kf_is_facing: &[u8],
    kf_aim_x: &[f64],
    kf_aim_y: &[f64],
    max_angular_velocity_rad_s: f64,
    capture_waypoints: bool,
) -> Result<PreviewPlan, String> {
    if xs.len() != ys.len() {
        return Err("xs and ys must have the same length".to_owned());
    }
    if xs.len() < 2 {
        return Err("need at least 2 waypoints to plan".to_owned());
    }
    let n = preview_sample_count(samples)?;
    let waypoints = xs
        .iter()
        .zip(ys.iter())
        .enumerate()
        .map(|(i, (&x, &y))| {
            Ok(Point2d::new(
                finite_arg(x, &format!("waypoint {i} x"))?,
                finite_arg(y, &format!("waypoint {i} y"))?,
            ))
        })
        .collect::<Result<Vec<Point2d>, String>>()?;
    let seg_modes: Vec<SegmentMode> = (0..waypoints.len().saturating_sub(1))
        .map(|i| match modes.get(i) {
            Some(1) => SegmentMode::Straight,
            _ => SegmentMode::Smooth,
        })
        .collect();
    // per-waypoint manual tangent override (control handle); NaN = auto.
    let overrides = (0..waypoints.len())
        .map(|i| match (tx.get(i), ty.get(i)) {
            (Some(&dx), Some(&dy)) if dx.is_nan() || dy.is_nan() => Ok(None),
            (Some(&dx), Some(&dy)) => Ok(Some(Vector2d::new(
                finite_arg(dx, &format!("tangent {i} x"))?,
                finite_arg(dy, &format!("tangent {i} y"))?,
            ))),
            _ => Ok(None),
        })
        .collect::<Result<Vec<Option<Vector2d>>, String>>()?;
    let spline = Spline::fit_with_tangents(&waypoints, &overrides, &seg_modes)
        .ok_or_else(|| "could not fit a spline through those waypoints".to_owned())?;

    let start_heading_rad = finite_arg(start_heading_rad, "start_heading_rad")?;
    let constraints = TrajectoryConstraints {
        max_velocity_mps: finite_arg(max_velocity_mps, "max_velocity_mps")?.max(0.01),
        max_acceleration_mps2: finite_arg(max_acceleration_mps2, "max_acceleration_mps2")?
            .max(0.01),
        max_centripetal_mps2: finite_arg(max_centripetal_mps2, "max_centripetal_mps2")?.max(0.01),
        start_velocity_mps: finite_arg(start_velocity_mps, "start_velocity_mps")?.max(0.0),
        end_velocity_mps: finite_arg(end_velocity_mps, "end_velocity_mps")?.max(0.0),
        max_steer_rate_radps: 0.0, // 0 = disabled (steer-rate cap is opt-in)
        mecanum: None,
        drive: None,
    };
    let track_m = finite_arg(track_m, "track_m")?.max(0.0);
    let differential = drivetrain == 1;
    // Build geometry and velocity once. A tank uses face-travel and the
    // wheel-speed cap. A swerve holds its start heading here; the keyframe
    // profile below replaces sample headings without changing geometry or time.
    let traj = if differential {
        Trajectory::build_differential(
            &spline,
            constraints,
            50,
            &[],
            track_m,
            &HeadingSpec::face_travel(start_heading_rad),
        )
    } else {
        Trajectory::build(
            &spline,
            constraints,
            50,
            &HeadingSpec::hold(start_heading_rad),
        )
    };
    let duration = traj.duration_s();
    let needs_waypoint_times = capture_waypoints || !differential;
    let mut waypoint_times = if needs_waypoint_times {
        traj.spline_knot_times_s(&(0..waypoints.len()).collect::<Vec<_>>(), 50)
            .ok_or_else(|| "could not resolve preview waypoint times".to_owned())?
    } else {
        Vec::new()
    };
    if let Some(last) = waypoint_times.last_mut() {
        *last = duration;
    }

    // Output samples are evenly spaced in time, so changing speed produces
    // unequal distances between samples. The per-sample data also supports
    // the swerve heading profile.
    let mut times = Vec::with_capacity(n);
    let mut positions = Vec::with_capacity(n);
    let mut speeds = Vec::with_capacity(n);
    let mut tank_headings = if differential {
        Vec::with_capacity(n)
    } else {
        Vec::new()
    };
    for i in 0..n {
        let t = duration * (i as f64) / ((n - 1) as f64);
        let st = traj.sample(t);
        let speed = st.velocity.magnitude();
        times.push(t);
        positions.push(st.position);
        speeds.push(speed);
        if differential {
            tank_headings.push(st.target_heading_rad);
        }
    }

    // heading per output sample: a tank faces its travel direction (already baked);
    // a swerve runs the per-segment keyframe profile on the global time axis.
    let mut waypoint_headings = vec![start_heading_rad];
    let headings: Vec<f64> = if differential {
        waypoint_headings.extend(
            waypoint_times
                .iter()
                .skip(1)
                .map(|&time| traj.sample(time).target_heading_rad),
        );
        tank_headings
    } else {
        let mut frames = Vec::with_capacity(kf_seg.len());
        for (j, &seg) in kf_seg.iter().enumerate() {
            let seg = seg as usize;
            if seg == 0 || seg >= waypoints.len() {
                continue;
            }
            let at =
                finite_arg(kf_at.get(j).copied().unwrap_or(1.0), "keyframe at")?.clamp(0.0, 1.0);
            let angle = if kf_is_facing.get(j).copied().unwrap_or(0) != 0 {
                Err((
                    finite_arg(kf_aim_x.get(j).copied().unwrap_or(0.0), "aim x")?,
                    finite_arg(kf_aim_y.get(j).copied().unwrap_or(0.0), "aim y")?,
                ))
            } else {
                Ok(finite_arg(
                    kf_angle.get(j).copied().unwrap_or(0.0),
                    "keyframe angle",
                )?)
            };
            let turn_rate = match kf_turn.get(j).copied() {
                None => None,
                Some(rate) if rate.is_nan() => None,
                Some(rate) => {
                    let rate = finite_arg(rate, "keyframe turn rate")?;
                    (rate > 0.0).then_some(rate)
                }
            };
            frames.push(RoutedKeyframe {
                seg,
                at,
                angle,
                turn_rate,
                until: None,
                reactive: false,
            });
        }
        let mut headings = vec![start_heading_rad; n];
        let mut carried = start_heading_rad;
        for seg in 1..waypoints.len() {
            let lo = waypoint_times[seg - 1];
            let hi = waypoint_times[seg];
            let frames: Vec<_> = frames.iter().filter(|frame| frame.seg == seg).collect();
            // a keyframe sits at a fraction of this leg's path distance; the
            // profile below runs on the leg's clock, so place it there.
            let (arc_lo, arc_hi) = (traj.arc_at(lo), traj.arc_at(hi));
            let local_fraction = |at: f64| {
                if at <= 0.0 || at >= 1.0 || arc_hi - arc_lo <= 1e-9 || hi <= lo {
                    return at;
                }
                let along = (arc_lo + at * (arc_hi - arc_lo)) / traj.arc_length_m();
                ((traj.time_at_distance_fraction(along) - lo) / (hi - lo)).clamp(0.0, 1.0)
            };
            let mut spec = HeadingSpec::hold(carried);
            spec.keyframes = frames
                .iter()
                .filter_map(|frame| {
                    frame.angle.ok().map(|angle_rad| RotationKeyframe {
                        at_fraction: local_fraction(frame.at),
                        angle_rad,
                        max_turn_rate_rad_s: frame.turn_rate,
                        max_turn_acceleration_rad_s2: None,
                    })
                })
                .collect();
            spec = spec.normalized();
            let indexes: Vec<_> = times
                .iter()
                .enumerate()
                .filter(|(_, time)| **time >= lo && (**time < hi || seg + 1 == waypoints.len()))
                .map(|(index, _)| index)
                .collect();
            let mut local_times = vec![0.0];
            local_times.extend(indexes.iter().map(|&index| times[index] - lo));
            local_times.push(hi - lo);
            let baked = compute_heading_profile(&local_times, &[], &spec).headings_rad;
            let mut facing = PreviewFacing::new(&frames, false, max_angular_velocity_rad_s);
            facing.time_offset = lo;
            facing.span = Some((traj.arc_at(lo), traj.arc_at(hi)));
            for (j, &index) in indexes.iter().enumerate() {
                headings[index] = facing
                    .sample(&traj, times[index] - lo)
                    .unwrap_or(baked[j + 1]);
            }
            carried = *baked.last().unwrap();
            let arrival = facing.sample(&traj, hi - lo).unwrap_or(carried);
            waypoint_headings.push(arrival);
            if spec.keyframes.is_empty() {
                carried = arrival;
            }
        }
        headings
    };

    let mut out = Vec::with_capacity(n * 5);
    for i in 0..n {
        out.extend_from_slice(&[
            times[i],
            positions[i].x_m,
            positions[i].y_m,
            headings[i],
            speeds[i],
        ]);
    }
    Ok(PreviewPlan {
        exit: Vec::new(),
        departure: Vec::new(),
        warnings: Vec::new(),
        bias_reaches: Vec::new(),
        bias_reasons: Vec::new(),
        bias_side_reaches: Vec::new(),
        bias_side_reasons: Vec::new(),
        samples: out,
        waypoint_headings: if capture_waypoints {
            waypoint_headings
        } else {
            Vec::new()
        },
        waypoint_times: if capture_waypoints {
            waypoint_times
        } else {
            Vec::new()
        },
    })
}

/// stop-delimited plans laid end to end on one time axis: leg `k` occupies
/// `[offsets_s[k], offsets_s[k] + legs[k].duration_s()]`. A single leg samples
/// exactly as the bare trajectory does (`t - 0.0` is `t` bit for bit), so a
/// route without a stop is unchanged by the wrapper.
struct PreviewTimeline {
    legs: Vec<Trajectory>,
    offsets_s: Vec<f64>,
    duration_s: f64,
}

impl PreviewTimeline {
    fn new(legs: Vec<Trajectory>) -> Self {
        let mut offsets_s = Vec::with_capacity(legs.len());
        let mut duration_s = 0.0;
        for leg in &legs {
            offsets_s.push(duration_s);
            duration_s += leg.duration_s();
        }
        Self {
            legs,
            offsets_s,
            duration_s,
        }
    }

    fn duration_s(&self) -> f64 {
        self.duration_s
    }

    /// the state at global time `t_s`: the last leg whose offset is at or
    /// before `t_s`, sampled at its local time. At a stop boundary that is the
    /// leg starting there, which sits at rest at the same point the leg before
    /// it ended.
    fn sample(&self, t_s: f64) -> TrajectoryState {
        let index = self.index(t_s);
        self.legs[index].sample(t_s - self.offsets_s[index])
    }

    fn index(&self, t_s: f64) -> usize {
        self.offsets_s
            .iter()
            .rposition(|offset| t_s >= *offset)
            .unwrap_or(0)
    }
}

/// Find waypoint boundaries on a sampled trajectory for preview-output tests.
#[cfg(test)]
fn waypoint_time_fractions(
    position_at: impl Fn(f64) -> Point2d,
    waypoints: &[Point2d],
    duration: f64,
) -> Vec<f64> {
    let n = waypoints.len();
    let mut fracs = vec![0.0; n];
    if n == 0 {
        return fracs;
    }
    fracs[n - 1] = 1.0;
    if duration <= 1e-9 || n <= 2 {
        return fracs;
    }
    let scan = (n.saturating_sub(1) * 60).max(120);
    // every waypoint searches the same time grid. Sampling the trajectory once
    // keeps nearest-point ties and time arithmetic identical across searches.
    let samples: Vec<_> = (0..=scan)
        .map(|s| {
            let t = duration * (s as f64) / (scan as f64);
            (t, position_at(t))
        })
        .collect();
    for (k, wp) in waypoints.iter().enumerate().take(n - 1).skip(1) {
        let mut best_t = fracs[k - 1] * duration;
        let mut best_d2 = f64::INFINITY;
        for &(t, p) in &samples {
            let dx = p.x_m - wp.x_m;
            let dy = p.y_m - wp.y_m;
            let d2 = dx * dx + dy * dy;
            if d2 < best_d2 {
                best_d2 = d2;
                best_t = t;
            }
        }
        // keep the boundaries monotonically increasing.
        let lo = fracs[k - 1];
        fracs[k] = (best_t / duration).clamp(lo, 1.0);
    }
    fracs
}

fn shape_json(s: &Shape) -> Value {
    match s {
        Shape::Rectangle { min, max } => {
            json!({ "kind": "rect", "min": [min.x_m, min.y_m], "max": [max.x_m, max.y_m] })
        }
        Shape::Circle { center, radius_m } => {
            json!({ "kind": "circle", "c": [center.x_m, center.y_m], "r": radius_m })
        }
        Shape::Polygon { vertices } => json!({
            "kind": "poly",
            "pts": vertices.iter().map(|p| json!([p.x_m, p.y_m])).collect::<Vec<_>>()
        }),
    }
}
fn alliance_str(a: Alliance) -> &'static str {
    match a {
        Alliance::Blue => "Blue",
        Alliance::Red => "Red",
        Alliance::Neutral => "Neutral",
    }
}

/// parse a game-pack TOML and return the field dimensions + drawable shapes as a
/// JSON string for the editor's field overlay:
/// `{ length, width, shapes:[{cat, id, alliance, shape}] }` where `cat` is one of
/// `obstacle` / `terrain` / `zone` / `avoid` and `shape` is
/// `{kind:"rect",min,max}` / `{kind:"circle",c,r}` / `{kind:"poly",pts}`.
///
/// Reuses `tempo_core::parse_game_pack`, so the editor draws exactly the field
/// the planner sees (v1 and v2 packs). Errors on invalid TOML.
#[wasm_bindgen]
pub fn parse_pack(toml: &str) -> Result<String, JsValue> {
    let pack = parse_game_pack(toml).map_err(|e| JsValue::from_str(&format!("{e}")))?;
    Ok(pack_overlay_value(&pack).to_string())
}

/// the field-overlay summary [`parse_pack`] serializes, factored out so
/// [`PackHandle`] can emit the exact same JSON from its resident pack
/// (letting one `PackHandle` construction subsume the editor's separate
/// `parse_pack` call).
fn pack_overlay_value(pack: &GamePack) -> Value {
    let mut shapes: Vec<Value> = Vec::new();
    let mut push = |cat: &str, id: &str, a: Alliance, s: &Shape| {
        shapes.push(
            json!({ "cat": cat, "id": id, "alliance": alliance_str(a), "shape": shape_json(s) }),
        );
    };
    for o in &pack.obstacles {
        push("obstacle", &o.id, o.alliance, &o.shape);
    }
    for t in &pack.terrain {
        push(
            "terrain",
            &t.obstacle.id,
            t.obstacle.alliance,
            &t.obstacle.shape,
        );
    }
    for z in &pack.zones {
        push("zone", &z.id, z.alliance, &z.shape);
    }
    for av in &pack.avoid_zones {
        push(
            "avoid",
            &av.obstacle.id,
            av.obstacle.alliance,
            &av.obstacle.shape,
        );
    }
    // Emit the mirroring pivot so the editor's red-alliance preview flips about
    // the same center the runtime mirror uses (the pack's fieldCenterM), not the
    // geometric center it would otherwise assume; these differ for an
    // off-center pack and the preview would be wrong by twice the offset.
    let center = pack.field_center();
    // C5: also emit the declared symmetry (0 rotational, 1 mirror, 2 none) so
    // the editor's preview flip can dispatch like the runtime does: a mirror
    // pack's red preview must reflect (y preserved, heading pi - theta), not
    // rotate. Consumers that ignore the field use rotation.
    let symmetry = match pack.symmetry() {
        tempo_core::field::SymmetryKind::Rotational => 0,
        tempo_core::field::SymmetryKind::Mirror => 1,
        tempo_core::field::SymmetryKind::None => 2,
    };
    json!({
        "length": pack.length_m,
        "width": pack.width_m,
        "fieldCenter": [center.x_m, center.y_m],
        "symmetry": symmetry,
        "shapes": shapes,
    })
}

#[cfg(feature = "conformance")]
fn conformance_source_fingerprint_inner() -> String {
    env!("TEMPO_WASM_CONFORMANCE_SOURCE_FINGERPRINT").to_owned()
}

/// Fingerprint of the exact WASM sources embedded in this generated
/// conformance package. Ordinary packages do not export it.
#[cfg(feature = "conformance")]
#[wasm_bindgen]
pub fn conformance_source_fingerprint() -> String {
    conformance_source_fingerprint_inner()
}

// PackHandle + routed preview

/// One parsed keyframe from a routed-preview request; same semantics as
/// `plan_preview`'s flat `kf_*` arrays (`seg` = the 1-based target ordinal
/// the keyframe's segment ends at, `at` = in-segment fraction).
struct RoutedKeyframe {
    seg: usize,
    at: f64,
    /// `Ok(angle_rad)` for a fixed-angle keyframe, `Err((aim_x, aim_y))` for
    /// a point aim armed once the plan has covered `at` of its leg's path
    /// distance.
    angle: Result<f64, (f64, f64)>,
    turn_rate: Option<f64>,
    /// where an aim's window ends, as a fraction of its leg's path
    /// distance; `None` aims to the end of the leg.
    until: Option<f64>,
    reactive: bool,
}

struct PreviewFacing<'a> {
    aims: Vec<&'a RoutedKeyframe>,
    /// Mecanum headings come from the profile or the joint chassis preview.
    planned_mecanum: bool,
    /// the leg's stretch of the sampled trajectory, as arc lengths from its
    /// start to its end; `None` is the whole trajectory.
    span: Option<(f64, f64)>,
    state: FacingState,
    next_tick: usize,
    time_offset: f64,
    /// the leg's angular-velocity limit, which slews a handoff between aims
    /// or back to the planned heading.
    max_rate_rad_s: f64,
    /// the leg's Rotation Lock stretches, inside which no aim turns the robot
    locks: &'a [LockSpan],
    /// the leg's targeted crossings, whose headings beat every aim
    crossings: &'a [CrossingHold],
    /// whether a cleared crossing's heading stays once no aim steers: a leg
    /// that authors no heading keyframe and does not face its travel
    keeps_crossing_heading: bool,
}

/// What a preview's facing carries from one 20 ms loop to the next.
#[derive(Clone, Default)]
struct FacingState {
    aim: AimState,
    /// the crossing whose heading holds, by index, and that heading
    held: Option<(usize, f64)>,
    /// the heading of the last crossing cleared
    passed: Option<f64>,
    /// a turn out of a crossing's held heading still under way: the heading
    /// and when it was there
    release: Option<(f64, f64)>,
}

/// `from` moved toward `to` by at most `rate * dt`, and whether it got
/// there. A rate that is not positive and finite is no limit.
fn slew_heading(from: f64, to: f64, rate: f64, dt: f64) -> (f64, bool) {
    if !(rate > 0.0 && rate.is_finite()) {
        return (to, true);
    }
    let step = rate * dt.max(0.0);
    let error = tempo_core::field::wrap_pi(to - from);
    if error.abs() <= step {
        (to, true)
    } else {
        (
            tempo_core::field::wrap_pi(from + error.clamp(-step, step)),
            false,
        )
    }
}

/// Where a plan drives a targeted crossing, as fractions of its path
/// distance: the runtime's drive holds the heading the robot enters it with
/// from `entry` until the body clears the terrain at `clear`, over any aim,
/// and a crossing that names a heading keeps the plan's heading from the
/// crossing before it until `clear` (`Replanner::crossing_heading_override`).
#[derive(Clone, Copy, Debug)]
struct CrossingHold {
    entry: f64,
    clear: f64,
    heading_rad: Option<f64>,
}

/// The targeted crossings of the plan `trajectory` drives from `from` under
/// `config`, in order. Empty when the plan crosses no targeted terrain.
fn crossing_holds(
    config: &ReplannerConfig,
    from: Point2d,
    trajectory: &Trajectory,
) -> Vec<CrossingHold> {
    if !config
        .cross_order
        .iter()
        .any(|crossing| crossing.target.is_some())
    {
        return Vec::new();
    }
    let Some(lines) = Replanner::targeted_crossing_lines(config, from) else {
        return Vec::new();
    };
    let total = trajectory.arc_length_m();
    let mut after = 0.0;
    config
        .cross_order
        .iter()
        .zip(lines)
        .filter_map(|(crossing, line)| {
            let [entry, _, clear] = line?;
            // the plan threads the line as via points, so each point's foot
            // on the plan is where the ideal pose meets it
            let (entry_m, _) = trajectory.closest_arc_within(entry.x_m, entry.y_m, after, total);
            let (clear_m, _) = trajectory.closest_arc_within(clear.x_m, clear.y_m, entry_m, total);
            after = clear_m;
            Some(CrossingHold {
                entry: aim::distance_fraction(entry_m, total),
                clear: aim::distance_fraction(clear_m, total),
                heading_rad: crossing.target?.heading_rad,
            })
        })
        .collect()
}

impl<'a> PreviewFacing<'a> {
    fn new(frames: &[&'a RoutedKeyframe], face_travel: bool, max_rate_rad_s: f64) -> Self {
        Self::locked(frames, face_travel, max_rate_rad_s, &[])
    }

    fn locked(
        frames: &[&'a RoutedKeyframe],
        face_travel: bool,
        max_rate_rad_s: f64,
        locks: &'a [LockSpan],
    ) -> Self {
        let aims: Vec<_> = frames
            .iter()
            .copied()
            .filter(|frame| !face_travel && frame.angle.is_err())
            .collect();
        let mut state = FacingState::default();
        state.aim.reset(aims.len());
        Self {
            aims,
            planned_mecanum: false,
            span: None,
            state,
            next_tick: 0,
            time_offset: 0.0,
            max_rate_rad_s,
            locks,
            crossings: &[],
            keeps_crossing_heading: false,
        }
    }

    /// `heading` is the leg's resolved rotation, whose keyframes decide
    /// whether a cleared crossing's heading outlasts the aims, as
    /// `Replanner::crossing_heading_override` reads them.
    fn crossing(mut self, crossings: &'a [CrossingHold], heading: &HeadingSpec) -> Self {
        self.crossings = crossings;
        self.keeps_crossing_heading = !heading.face_travel && heading.keyframes.is_empty();
        self
    }

    fn bounded_by(mut self, constraints: &TrajectoryConstraints) -> Self {
        self.planned_mecanum = constraints.mecanum.is_some();
        self
    }

    fn evaluate(&self, state: &mut FacingState, trajectory: &Trajectory, time: f64) -> Option<f64> {
        let sample = trajectory.sample(self.time_offset + time);
        // the ideal pose sits on the plan, so its foot arc is the plan's own:
        // the runtime's measure of the leg's path distance covered.
        let (from_m, to_m) = self
            .span
            .unwrap_or_else(|| (0.0, trajectory.arc_length_m()));
        let progress = aim::distance_fraction(
            trajectory.arc_at(self.time_offset + time) - from_m,
            to_m - from_m,
        );
        state.aim.arm_when(|index| progress >= self.aims[index].at);
        state.aim.retire_when(|index| {
            self.aims[index]
                .until
                .is_some_and(|until| progress >= until)
        });
        if let Some((index, heading)) = state.held {
            if progress >= self.crossings[index].clear {
                state.held = None;
                state.passed = Some(heading);
                state.release = Some((heading, time));
            }
        }
        // a cleared crossing's heading stays where the plan names none
        let kept = state.passed.filter(|_| self.keeps_crossing_heading);
        let heading = if rotation_locks::locked_at(self.locks, progress) {
            // A Rotation Lock beats every aim, as on the robot: inside it the
            // heading stays where the last command left it.
            let held = state.aim.commanded();
            if let Some(held) = held {
                state.aim.hold(time, held);
            }
            held.or(kept)
        } else {
            // the aims run every loop, under a crossing too, as the runtime
            // evaluates them, against the heading the drive holds there; the
            // crossing only overrides the heading they command
            let reference = state
                .held
                .map(|(_, heading)| heading)
                .or(kept)
                .unwrap_or(sample.target_heading_rad);
            let aimed = state
                .aim
                .command(time, reference, self.max_rate_rad_s, |index| {
                    let frame = self.aims[index];
                    let (x, y) = frame.angle.unwrap_err();
                    (
                        Some(aim::point_heading(sample.position, Point2d::new(x, y))),
                        frame.turn_rate,
                    )
                })
                .or(kept);
            // the robot turns from a released crossing heading at its
            // angular velocity limit
            match state.release {
                Some((from, at)) => {
                    let wanted = aimed.unwrap_or(sample.target_heading_rad);
                    let (heading, reached) =
                        slew_heading(from, wanted, self.max_rate_rad_s, time - at);
                    state.release = (!reached).then_some((heading, time));
                    if reached {
                        aimed
                    } else {
                        Some(heading)
                    }
                }
                None => aimed,
            }
        };
        // the first targeted crossing not yet cleared: one that names a
        // heading keeps the plan's until the robot meets its line, and an
        // entered one holds that heading, or else the one the robot meets
        // its line with (`Replanner::crossing_heading_override`)
        if let Some((index, hold)) = self
            .crossings
            .iter()
            .enumerate()
            .find(|(_, hold)| progress < hold.clear)
        {
            if state.held.is_none() && progress >= hold.entry {
                let entered = hold
                    .heading_rad
                    .unwrap_or_else(|| heading.unwrap_or(sample.target_heading_rad));
                state.held = Some((index, entered));
                state.release = None;
            }
            if let Some((_, held)) = state.held {
                return Some(held);
            }
            if hold.heading_rad.is_some() {
                return Some(sample.target_heading_rad);
            }
        }
        heading
    }

    fn sample(&mut self, trajectory: &Trajectory, time: f64) -> Option<f64> {
        self.sample_until(trajectory, time, &mut || true).unwrap()
    }

    fn sample_until(
        &mut self,
        trajectory: &Trajectory,
        time: f64,
        spend: &mut dyn FnMut() -> bool,
    ) -> Result<Option<f64>, ()> {
        if self.aims.is_empty() || self.planned_mecanum {
            return Ok(None);
        }
        // Uncapped aims active from the start depend only on the sampled
        // position, unless a Rotation Lock holds the heading.
        if self.locks.is_empty()
            && self.crossings.is_empty()
            && self
                .aims
                .iter()
                .all(|frame| frame.at == 0.0 && frame.turn_rate.is_none() && frame.until.is_none())
            && !(self.max_rate_rad_s > 0.0 && self.max_rate_rad_s.is_finite())
        {
            if !spend() {
                return Err(());
            }
            let mut state = std::mem::take(&mut self.state);
            let heading = self.evaluate(&mut state, trajectory, time);
            self.state = state;
            return Ok(heading);
        }
        // A 20 ms ideal-pose loop keeps arming and slew independent of display density.
        while self.next_tick as f64 * 0.02 <= time {
            if !spend() {
                return Err(());
            }
            let mut state = std::mem::take(&mut self.state);
            self.evaluate(&mut state, trajectory, self.next_tick as f64 * 0.02);
            self.state = state;
            self.next_tick += 1;
        }
        if !spend() {
            return Err(());
        }
        Ok(self.evaluate(&mut self.state.clone(), trajectory, time))
    }
}

/// Reactive previews run the native follower and wheel limiter against an ideal plant.
struct ReactivePreview {
    group: usize,
    tick: usize,
    offset: f64,
    pose: tempo_core::field::Pose2d,
    drive: Option<Replanner>,
    plant: tempo_core::sim_physics::SimPhysics,
    aim: AimState,
    previous: tempo_core::follower::ChassisSpeeds,
    history: tempo_core::follower::SentHistory,
    braking: bool,
    rows: Vec<[f64; 5]>,
    times: Vec<f64>,
    headings: Vec<f64>,
    waypoint_fractions: Vec<f64>,
    next_waypoint: usize,
    tolerances: Vec<(f64, f64)>,
}

impl ReactivePreview {
    fn new(timeline: &PreviewTimeline, tolerances: &[(f64, f64)]) -> Self {
        let state = timeline.sample(0.0);
        let pose = tempo_core::field::Pose2d {
            x_m: state.position.x_m,
            y_m: state.position.y_m,
            theta_rad: state.target_heading_rad,
        };
        let plant = tempo_core::sim_physics::SimPhysics::new(
            pose,
            tempo_core::sim_physics::SimPhysicsConfig {
                tick_s: 0.02,
                motor_lag_tau_s: 0.0,
                accel_limit_mps2: 0.0,
                odom_sigma_xy_m: 0.0,
                odom_sigma_theta_rad: 0.0,
                loop_jitter_sigma_s: 0.0,
                seed: 7,
            },
        );
        Self {
            group: 0,
            tick: 0,
            offset: 0.0,
            pose,
            drive: None,
            plant,
            aim: AimState::default(),
            previous: tempo_core::follower::ChassisSpeeds::ZERO,
            history: tempo_core::follower::SentHistory::default(),
            braking: false,
            rows: Vec::new(),
            times: vec![0.0],
            headings: vec![pose.theta_rad],
            waypoint_fractions: Vec::new(),
            next_waypoint: 0,
            tolerances: tolerances.to_vec(),
        }
    }

    fn step(
        &mut self,
        timeline: &PreviewTimeline,
        configs: &[ReplannerConfig],
        first_legs: &[usize],
        keyframes: &[Vec<&RoutedKeyframe>],
        target_slots: &[Vec<usize>],
        waypoint_times: &[Vec<f64>],
    ) -> Result<(), String> {
        use tempo_core::portable_math::PortableMath;
        let frames: Vec<_> = keyframes[first_legs[self.group]]
            .iter()
            .copied()
            .filter(|frame| frame.angle.is_err())
            .collect();
        if self.drive.is_none() {
            let mut config = configs[self.group].clone();
            config.settings.enabled = false;
            let (trajectory, times) = if self.group > 0 {
                config.heading.start_heading_rad = self.pose.theta_rad;
                Replanner::plan_route_cached_with_waypoints(
                    &config,
                    Point2d::new(self.pose.x_m, self.pose.y_m),
                    None,
                )
                .ok_or("reactive preview cannot continue from its arrived pose")?
            } else {
                (
                    timeline.legs[self.group].clone(),
                    waypoint_times[self.group].clone(),
                )
            };
            let total = trajectory.sample(trajectory.duration_s()).arc_length_m;
            self.waypoint_fractions = target_slots[self.group]
                .iter()
                .map(|&slot| {
                    if total > 0.0 {
                        trajectory.arc_at(times[slot]) / total
                    } else {
                        1.0
                    }
                })
                .collect();
            self.next_waypoint = 0;
            let follower = tempo_core::follower::TrajectoryFollower::new(
                trajectory,
                config.gains,
                self.offset,
            );
            // the runtime's followers keep their commands within the leg's
            // limits (`AutoRuntime` bounds every follower), and so does this one
            let mut drive = Replanner::new(Box::new(follower), config, self.offset);
            drive.bound_output();
            self.drive = Some(drive);
            self.aim.reset(frames.len());
            self.tick = 0;
            self.braking = false;
        }
        let time = self.tick as f64 * 0.02;
        if time > 120.0 {
            return Err("reactive preview did not arrive within 120 seconds".to_owned());
        }
        let now = self.offset + time;
        let drive = self.drive.as_mut().unwrap();
        drive.use_sent_history(&self.history);
        let config = &configs[self.group];
        let limits = config.constraints.mecanum.unwrap();
        let progress = drive.leg_distance_fraction(self.pose, now);
        self.aim.arm_when(|index| progress >= frames[index].at);
        self.aim
            .retire_when(|index| frames[index].until.is_some_and(|until| progress >= until));
        let target = drive.target_state(now);
        let locked = rotation_locks::locked_at(&config.heading.rotation_locks, progress);
        let heading = if locked {
            let held = self.aim.commanded();
            if let Some(held) = held {
                self.aim.hold(now, held);
            }
            held
        } else {
            self.aim.command_mixed(
                now,
                target.target_heading_rad,
                drive.target_angular_velocity(now),
                self.tolerances[first_legs[self.group]].1,
                config.heading.max_angular_velocity_rad_s,
                Some(limits.aim_request_limit(
                    config.constraints.max_velocity_mps,
                    config.constraints.max_acceleration_mps2,
                )),
                |index| {
                    let frame = frames[index];
                    let (x, y) = frame.angle.unwrap_err();
                    (
                        Some(aim::point_heading(
                            Point2d::new(self.pose.x_m, self.pose.y_m),
                            Point2d::new(x, y),
                        )),
                        frame.turn_rate,
                        !frame.reactive && config.heading.rotation_locks.is_empty(),
                    )
                },
            )
        };
        let distance = (self.pose.x_m - config.end_position.x_m)
            .hypot_p(self.pose.y_m - config.end_position.y_m);
        let arrived =
            drive.is_complete(now) && distance <= self.tolerances[first_legs[self.group]].0;
        self.braking |= arrived && config.constraints.end_velocity_mps <= 1e-9;
        let command = if self.braking {
            limits.limit_command(
                tempo_core::follower::ChassisSpeeds::ZERO,
                self.previous,
                0.02,
                config.constraints.max_velocity_mps,
                config.constraints.max_acceleration_mps2,
            )
        } else {
            drive.compute(self.pose, now, heading)
        };
        self.rows.push([
            self.offset + time,
            self.pose.x_m,
            self.pose.y_m,
            self.pose.theta_rad,
            command.vx_mps.hypot_p(command.vy_mps),
        ]);
        while self.next_waypoint + 1 < self.waypoint_fractions.len()
            && progress >= self.waypoint_fractions[self.next_waypoint]
        {
            self.times.push(now);
            self.headings.push(self.pose.theta_rad);
            self.next_waypoint += 1;
        }
        self.previous = command;
        self.history.record(now, command);
        self.pose = self.plant.step(command).reported_pose;
        if (self.braking
            && limits
                .wheel_speeds(command)
                .iter()
                .all(|wheel| wheel.abs() < 1e-12))
            || (arrived && config.constraints.end_velocity_mps > 1e-9)
        {
            self.offset = now + 0.02;
            while self.next_waypoint < self.waypoint_fractions.len() {
                self.times.push(now);
                self.headings.push(self.pose.theta_rad);
                self.next_waypoint += 1;
            }
            self.group += 1;
            self.drive = None;
        } else {
            self.tick += 1;
        }
        Ok(())
    }

    fn resample(&self, count: usize) -> Vec<f64> {
        let end = self.rows.last().unwrap()[0];
        let mut output = Vec::with_capacity(count * 5);
        for index in 0..count {
            let time = end * index as f64 / (count - 1) as f64;
            let after = self
                .rows
                .partition_point(|row| row[0] < time)
                .min(self.rows.len() - 1);
            let a = self.rows[after.saturating_sub(1)];
            let b = self.rows[after];
            let share = if b[0] > a[0] {
                (time - a[0]) / (b[0] - a[0])
            } else {
                0.0
            };
            output.extend_from_slice(&[
                time,
                a[1] + share * (b[1] - a[1]),
                a[2] + share * (b[2] - a[2]),
                tempo_core::field::wrap_pi(a[3] + share * tempo_core::field::wrap_pi(b[3] - a[3])),
                a[4] + share * (b[4] - a[4]),
            ]);
        }
        output
    }
}

struct FacingSample {
    state: FacingState,
    next_tick: usize,
    heading: Option<f64>,
}

/// A job replays an immutable request and deterministic plan traversal.
/// Planning and waypoint heading calls have stable ordinals. Display samples
/// are emitted in order, so a step can keep the finished rows and resume at
/// the first unfinished one.
struct FacingWork {
    completed: Vec<FacingSample>,
    pending: Option<(FacingState, usize)>,
    samples: Vec<f64>,
    /// The facing state and next 20 ms tick of each group at a display yield.
    sample_states: Vec<(FacingState, usize)>,
    reactive: Option<ReactivePreview>,
    /// by group a crossing's alignment can hold, in order, the stops found;
    /// and the sim of the next one, part way
    holds: Vec<Vec<AlignmentHold>>,
    hold_sim: Option<HoldSim>,
    cursor: usize,
    remaining: usize,
    evaluations: usize,
    stopped: bool,
}

impl Default for FacingWork {
    fn default() -> Self {
        Self {
            completed: Vec::new(),
            pending: None,
            samples: Vec::new(),
            sample_states: Vec::new(),
            reactive: None,
            holds: Vec::new(),
            hold_sim: None,
            cursor: 0,
            remaining: usize::MAX,
            evaluations: 0,
            stopped: false,
        }
    }
}

impl FacingWork {
    fn begin_step(&mut self, work: f64) {
        self.cursor = 0;
        self.remaining = if work.is_finite() {
            work.clamp(1.0, 1024.0) as usize
        } else {
            1
        };
        self.evaluations = 0;
        self.stopped = false;
    }

    fn sample(
        &mut self,
        facing: &mut PreviewFacing<'_>,
        trajectory: &Trajectory,
        time: f64,
    ) -> Result<Option<f64>, ()> {
        if facing.aims.is_empty() {
            return Ok(None);
        }
        if let Some(done) = self.completed.get(self.cursor) {
            facing.state = done.state.clone();
            facing.next_tick = done.next_tick;
            self.cursor += 1;
            return Ok(done.heading);
        }
        if let Some((state, next_tick)) = self.pending.take() {
            facing.state = state;
            facing.next_tick = next_tick;
        }
        match self.sample_fresh(facing, trajectory, time) {
            Ok(heading) => {
                self.completed.push(FacingSample {
                    state: facing.state.clone(),
                    next_tick: facing.next_tick,
                    heading,
                });
                self.cursor += 1;
                Ok(heading)
            }
            Err(()) => {
                self.pending = Some((facing.state.clone(), facing.next_tick));
                Err(())
            }
        }
    }

    fn sample_fresh(
        &mut self,
        facing: &mut PreviewFacing<'_>,
        trajectory: &Trajectory,
        time: f64,
    ) -> Result<Option<f64>, ()> {
        facing.sample_until(trajectory, time, &mut || {
            if self.remaining == 0 {
                self.stopped = true;
                return false;
            }
            self.remaining -= 1;
            self.evaluations += 1;
            true
        })
    }
}

fn preview_exit_heading(
    trajectory: &Trajectory,
    constraints: &TrajectoryConstraints,
    heading: &HeadingSpec,
    frames: &[&RoutedKeyframe],
    crossings: &[CrossingHold],
    work: &mut FacingWork,
) -> Result<f64, ()> {
    // an aim decides the exit when no keyframe pins it, or when a Rotation
    // Lock in force at the end holds the heading the aim left
    if heading.keyframes.is_empty() || rotation_locks::locked_at(&heading.rotation_locks, 1.0) {
        Ok(work
            .sample(
                &mut PreviewFacing::locked(
                    frames,
                    heading.face_travel,
                    heading.max_angular_velocity_rad_s,
                    &heading.rotation_locks,
                )
                .crossing(crossings, heading)
                .bounded_by(constraints),
                trajectory,
                trajectory.duration_s(),
            )?
            .unwrap_or_else(|| {
                trajectory
                    .sample(trajectory.duration_s())
                    .target_heading_rad
            }))
    } else {
        Ok(trajectory
            .sample(trajectory.duration_s())
            .target_heading_rad)
    }
}

/// A stop the runtime makes on a plan to turn to a targeted crossing's
/// heading before the terrain: where on the plan's clock it holds, the
/// heading of each 20 ms loop it holds for, and the heading it turns to.
struct AlignmentHold {
    at_s: f64,
    headings: Vec<f64>,
    heading_rad: f64,
}

impl AlignmentHold {
    fn duration_s(&self) -> f64 {
        self.headings.len() as f64 * tempo_core::replanner::NOMINAL_TICK_S
    }
}

/// The core's own drive running one plan on a lag-free sim, as the runtime's
/// tests drive it, to find the stops it makes: every loop whose control
/// reference reads the crossing alignment hold (status 2) holds. A robot
/// nearing a targeted crossing off its heading stops there and turns before
/// the terrain (`Replanner::compute`); a plan that reaches the heading in time
/// holds nowhere. The sim runs a loop at a time, so a preview made in bounded
/// steps spends its facing budget on it and resumes it ([`FacingWork`]).
struct HoldSim {
    drive: Replanner,
    plant: tempo_core::sim_physics::SimPhysics,
    output: tempo_core::output_limit::OutputLimiter,
    limits: tempo_core::output_limit::OutputLimits,
    pose: tempo_core::field::Pose2d,
    duration_s: f64,
    tick: usize,
    held_s: f64,
    holding: Option<AlignmentHold>,
    holds: Vec<AlignmentHold>,
}

/// The facing budget one loop of a [`HoldSim`] spends: a loop of the core's
/// drive costs a few aim evaluations.
const HOLD_LOOP_WORK: usize = 4;

/// The longest a [`HoldSim`] runs past its plan's own time: the hold gives up
/// after 2 s without heading progress, and a plan rarely holds more than
/// twice.
const HOLD_SLACK_S: f64 = 5.0;

/// The longest stretch of a plan a [`HoldSim`] drives: a crossing's stop
/// comes before its terrain, and a plan whose turn rate stretches it past
/// this, the reactive preview's own bound, shows no stop after it.
const HOLD_SIM_MAX_S: f64 = 120.0;

impl HoldSim {
    fn new(config: &ReplannerConfig, trajectory: &Trajectory) -> Self {
        let tick = tempo_core::replanner::NOMINAL_TICK_S;
        let start = trajectory.sample(0.0);
        let pose = tempo_core::field::Pose2d {
            x_m: start.position.x_m,
            y_m: start.position.y_m,
            theta_rad: start.target_heading_rad,
        };
        let mut config = config.clone();
        config.settings.enabled = false;
        let limits = tempo_core::output_limit::OutputLimits {
            max_speed_mps: config.constraints.max_velocity_mps,
            max_acceleration_mps2: config.constraints.max_acceleration_mps2,
            max_centripetal_mps2: config.constraints.max_centripetal_mps2,
            max_angular_velocity_rad_s: config.heading.max_angular_velocity_rad_s,
            max_angular_acceleration_rad_s2: config.heading.max_angular_acceleration_rad_s2,
        };
        // a plan entered moving steps from the motion the robot brings, as
        // the runtime's first command steps from it (`first_command_entry`)
        let mut output = tempo_core::output_limit::OutputLimiter::default();
        output.seed(
            0.0,
            tempo_core::output_limit::FieldCommand {
                vx_mps: start.velocity.dx_m,
                vy_mps: start.velocity.dy_m,
                omega_rad_s: config.heading.initial_angular_velocity_rad_s,
            },
            limits,
        );
        let follower =
            tempo_core::follower::TrajectoryFollower::new(trajectory.clone(), config.gains, 0.0);
        let mut drive = Replanner::new(Box::new(follower), config, 0.0);
        drive.bound_output();
        let plant = tempo_core::sim_physics::SimPhysics::new(
            pose,
            tempo_core::sim_physics::SimPhysicsConfig {
                tick_s: tick,
                motor_lag_tau_s: 0.0,
                accel_limit_mps2: 0.0,
                odom_sigma_xy_m: 0.0,
                odom_sigma_theta_rad: 0.0,
                loop_jitter_sigma_s: 0.0,
                seed: 7,
            },
        );
        Self {
            drive,
            plant,
            output,
            limits,
            pose,
            duration_s: trajectory.duration_s(),
            tick: 0,
            held_s: 0.0,
            holding: None,
            holds: Vec::new(),
        }
    }

    /// Run one loop; whether the plan is done.
    fn step(&mut self) -> bool {
        use tempo_core::portable_math::PortableMath;
        let tick = tempo_core::replanner::NOMINAL_TICK_S;
        let now = self.tick as f64 * tick;
        let driven_s = self.duration_s.min(HOLD_SIM_MAX_S);
        if now - self.held_s > driven_s || now > driven_s + HOLD_SLACK_S {
            if let Some(hold) = self.holding.take() {
                self.holds.push(hold);
            }
            return true;
        }
        let pose = self.pose;
        let command = self.drive.compute(pose, now, None);
        let (status, reference) = self.drive.control_reference(now);
        // the runtime bounds every command to the leg's limits in the field
        // frame (`AutoRuntime::limit_output`), the turn's acceleration among them
        let (sin_h, cos_h) = pose.theta_rad.sin_cos_p();
        let field = self.output.limit(
            now,
            tempo_core::output_limit::FieldCommand {
                vx_mps: command.vx_mps * cos_h - command.vy_mps * sin_h,
                vy_mps: command.vx_mps * sin_h + command.vy_mps * cos_h,
                omega_rad_s: command.omega_rad_ps,
            },
            self.limits,
        );
        let command = tempo_core::follower::ChassisSpeeds {
            vx_mps: field.vx_mps * cos_h + field.vy_mps * sin_h,
            vy_mps: -field.vx_mps * sin_h + field.vy_mps * cos_h,
            omega_rad_ps: field.omega_rad_s,
        };
        if status == 2 {
            let held_s = self.held_s;
            self.holding
                .get_or_insert_with(|| AlignmentHold {
                    at_s: now - held_s,
                    headings: Vec::new(),
                    heading_rad: reference[2],
                })
                .headings
                .push(pose.theta_rad);
        } else if let Some(hold) = self.holding.take() {
            self.held_s += hold.duration_s();
            self.holds.push(hold);
        }
        self.pose = self.plant.step(command).reported_pose;
        self.tick += 1;
        false
    }
}

/// The stops [`HoldSim`] finds on `trajectory` under `config`, run to the end.
#[cfg(test)]
fn crossing_alignment_holds(
    config: &ReplannerConfig,
    trajectory: &Trajectory,
) -> Vec<AlignmentHold> {
    let mut sim = HoldSim::new(config, trajectory);
    while !sim.step() {}
    sim.holds
}

/// How a routed plan ends and how much of it is made, beyond what its
/// request names.
#[derive(Clone, Copy, Default)]
struct RoutedShape {
    /// the speed the last group ends at, in place of the request's own
    exit_mps: Option<f64>,
    /// report where the last plan ends ([`PreviewPlan::take_exit`])
    report_exit: bool,
    /// plan the first group alone, entered as the request's `entry` names,
    /// and report the speed it leaves at: the next drive's side of a flowing
    /// join's negotiation ([`PackHandle::negotiate_flow_out`])
    first_group_only: bool,
    /// the acceleration limit of the route that flows into this one, which
    /// with the first group's own bounds the join's velocity step in a
    /// negotiation
    join_accel_mps2: Option<f64>,
    /// leave out the stops before targeted crossings: a negotiation reads
    /// only a plan's end speed, which they do not change
    without_holds: bool,
    /// the tangent the last group ends on where it ends moving, the one a
    /// join rounds its corner on (`AutoRuntime::exit_probe`)
    exit_tangent: Option<Vector2d>,
}

/// A request's `flow_out`: the drive the route hands the robot to without
/// stopping, as the runtime's `AutoRuntime::flow_into` takes it.
struct FlowOut {
    /// the turn cap the join carries, as `route_join_query` prices it
    cap_mps: f64,
    /// the next drive's routed request: the next route where the route ends
    /// on its start, else the drive to that start
    next: Value,
    /// negotiate from the motion the request's `entry` names: a drive to a
    /// route's start is built as the robot reaches it and flows in before it
    /// negotiates, where a route the Setlist links ahead negotiates from its
    /// authored start at rest
    with_entry: bool,
}

impl FlowOut {
    fn parse(value: &Value) -> Result<Self, String> {
        let object = json_object(value, "flow_out")?;
        for key in object.keys() {
            if !["cap_mps", "next", "with_entry"].contains(&key.as_str()) {
                return Err(format!("flow_out has unknown field {key}"));
            }
        }
        let cap_mps = json_finite(
            object.get("cap_mps").unwrap_or(&Value::Null),
            "flow_out.cap_mps",
        )?;
        if cap_mps <= 0.0 {
            return Err("flow_out.cap_mps must be positive".to_owned());
        }
        let next = object
            .get("next")
            .filter(|next| next.is_object())
            .cloned()
            .ok_or_else(|| "flow_out.next must be a routed preview request".to_owned())?;
        let with_entry = match object.get("with_entry") {
            None => false,
            Some(value) => value
                .as_bool()
                .ok_or_else(|| "flow_out.with_entry must be true or false".to_owned())?,
        };
        Ok(Self {
            cap_mps,
            next,
            with_entry,
        })
    }
}

/// A request's `entry`: the motion the robot flows in with, as the runtime's
/// `AutoRuntime::flow_in` takes it, and the heading it arrives at.
#[derive(Clone, Copy)]
struct PreviewEntry {
    velocity: Vector2d,
    omega_rad_s: f64,
    heading_rad: Option<f64>,
    /// where the robot flows in, which the first plan starts from in place of
    /// the request's authored `start`
    at: Option<Point2d>,
}

impl PreviewEntry {
    fn parse(value: &Value) -> Result<Option<Self>, String> {
        if value.is_null() {
            return Ok(None);
        }
        let object = json_object(value, "entry")?;
        for key in object.keys() {
            if !["velocity", "omega", "heading", "at"].contains(&key.as_str()) {
                return Err(format!("entry has unknown field {key}"));
            }
        }
        let velocity = object
            .get("velocity")
            .and_then(Value::as_array)
            .filter(|pair| pair.len() == 2)
            .ok_or_else(|| "entry.velocity must be a [vx_mps, vy_mps] pair".to_owned())?;
        let velocity = Vector2d::new(
            json_finite(&velocity[0], "entry.velocity")?,
            json_finite(&velocity[1], "entry.velocity")?,
        );
        let omega_rad_s = match object.get("omega") {
            None => 0.0,
            Some(value) => json_finite(value, "entry.omega")?,
        };
        let heading_rad = match object.get("heading") {
            None => None,
            Some(value) => Some(json_finite(value, "entry.heading")?),
        };
        let at = match object.get("at").and_then(Value::as_array) {
            None if object.get("at").is_none() => None,
            Some(pair) if pair.len() == 2 => Some(Point2d::new(
                json_finite(&pair[0], "entry.at")?,
                json_finite(&pair[1], "entry.at")?,
            )),
            _ => return Err("entry.at must be a [x_m, y_m] pair".to_owned()),
        };
        // a robot moving slower than 1 nm/s starts the route at rest, as
        // `flow_in` reads it
        Ok((velocity.magnitude() > 1e-9).then_some(Self {
            velocity,
            omega_rad_s,
            heading_rad,
            at,
        }))
    }
}

/// A request's route-wide limit `key`, or its last target's own.
fn last_leg_limit(request: &Value, key: &str) -> f64 {
    request["targets"]
        .as_array()
        .and_then(|targets| targets.last())
        .and_then(|target| target["constraints"][key].as_f64())
        .or_else(|| request["constraints"][key].as_f64())
        .unwrap_or(f64::NAN)
}

/// The acceleration limit of a request's last leg, clamped as the routed
/// preview clamps it.
fn last_leg_accel(request: &Value) -> f64 {
    last_leg_limit(request, "max_acceleration_mps2").max(0.01)
}

/// The slowest a route flows out at: one loop of its last leg's acceleration
/// limit, the runtime's exit floor.
fn flow_floor_mps(request: &Value) -> f64 {
    last_leg_accel(request) * tempo_core::replanner::NOMINAL_TICK_S
}

/// The chord a request's route arrives at its last target along, as the
/// runtime's `flow_into` reads it from the authored route: from the point the
/// last target's bias reaches back to, else the target before it, else the
/// start, to the last target.
fn arrival_chord(request: &Value) -> Result<(Point2d, Point2d), String> {
    let point = |value: &Value, what: &str| -> Result<Point2d, String> {
        Ok(Point2d::new(
            json_finite(&value["x"], what)?,
            json_finite(&value["y"], what)?,
        ))
    };
    let targets = request["targets"]
        .as_array()
        .filter(|targets| !targets.is_empty())
        .ok_or_else(|| "targets must be a non-empty array".to_owned())?;
    let last = &targets[targets.len() - 1];
    let corner = point(last, "target")?;
    let before = match last["bias"].as_array().filter(|bias| bias.len() == 2) {
        Some(bias) => {
            let tangent = bias_tangent_from_handle(Vector2d::new(
                json_finite(&bias[0], "target.bias")?,
                json_finite(&bias[1], "target.bias")?,
            ));
            Point2d::new(corner.x_m - tangent.dx_m, corner.y_m - tangent.dy_m)
        }
        None if targets.len() >= 2 => point(&targets[targets.len() - 2], "target")?,
        None => point(&request["start"], "start")?,
    };
    Ok((before, corner))
}

fn preview_region(value: &Value, pack: &GamePack, keep_in: bool) -> Result<KeepIn, String> {
    let object = json_object(value, "region")?;
    let kind = object.get("kind").and_then(Value::as_str).unwrap_or("");
    let keys: &[&str] = match kind {
        "zone" => &["kind", "id"],
        "rect" => &["kind", "minX", "minY", "maxX", "maxY"],
        "circle" => &["kind", "cx", "cy", "r"],
        "square" if !keep_in => &["kind", "cx", "cy", "side"],
        _ => return Err(format!("unsupported region kind: {kind}")),
    };
    if let Some(key) = object.keys().find(|key| !keys.contains(&key.as_str())) {
        return Err(format!("region has unknown field {key}"));
    }
    let number = |key: &str| json_finite(object.get(key).unwrap_or(&Value::Null), key);
    let rectangle = |min: Point2d, max: Point2d| {
        if min.x_m >= max.x_m || min.y_m >= max.y_m {
            Err("region minimum must be smaller than maximum on both axes".to_owned())
        } else {
            Ok(KeepIn::Rect { min, max })
        }
    };
    match kind {
        "zone" => {
            let id = object.get("id").and_then(Value::as_str).unwrap_or("");
            let (min, max) = pack
                .element_bounds(id)
                .ok_or_else(|| format!("no field element named '{id}' in the game pack"))?;
            rectangle(min, max)
        }
        "rect" => rectangle(
            Point2d::new(number("minX")?, number("minY")?),
            Point2d::new(number("maxX")?, number("maxY")?),
        ),
        "circle" => {
            let radius_m = number("r")?;
            if radius_m <= 0.0 {
                return Err("region radius must be positive".to_owned());
            }
            Ok(KeepIn::Circle {
                center: Point2d::new(number("cx")?, number("cy")?),
                radius_m,
            })
        }
        "square" => {
            let (x, y, half) = (number("cx")?, number("cy")?, number("side")? / 2.0);
            if ![x - half, x + half, y - half, y + half]
                .iter()
                .all(|v| v.is_finite())
            {
                return Err("region square bounds must be finite".to_owned());
            }
            rectangle(
                Point2d::new(x - half, y - half),
                Point2d::new(x + half, y + half),
            )
        }
        _ => unreachable!(),
    }
}

fn preview_avoidance(request: &Value, pack: &GamePack) -> Result<(u64, Vec<Obstacle>), String> {
    let mut mask = pack.default_avoid_mask();
    for (key, enabled) in [("enable_zones", true), ("disable_zones", false)] {
        if let Some(value) = request.get(key) {
            let ids = value
                .as_array()
                .filter(|ids| ids.len() <= 64)
                .ok_or_else(|| format!("{key} must be an array of at most 64 zone ids"))?;
            for id in ids {
                let id = id
                    .as_str()
                    .ok_or_else(|| format!("{key} entries must be zone ids"))?;
                // every copy of the zone: a symmetric pack holds the derived
                // red copy under the same id.
                let zone = pack.avoid_zone_mask_by_id(id);
                if zone == 0 {
                    return Err(format!("no avoid zone named '{id}' in the game pack"));
                }
                if enabled {
                    mask |= zone;
                } else {
                    mask &= !zone;
                }
            }
        }
    }
    let mut obstacles = Vec::new();
    if let Some(value) = request.get("avoid_regions") {
        let regions = value
            .as_array()
            .filter(|regions| regions.len() <= 1024)
            .ok_or_else(|| "avoid_regions must be an array of at most 1024 regions".to_owned())?;
        for (index, region) in regions.iter().enumerate() {
            let shape = match preview_region(region, pack, false)? {
                KeepIn::Rect { min, max } => Shape::Rectangle { min, max },
                KeepIn::Circle { center, radius_m } => Shape::Circle { center, radius_m },
            };
            obstacles.push(Obstacle {
                id: format!("preview-avoid-{index}"),
                shape,
                alliance: Alliance::Neutral,
                note: None,
            });
        }
    }
    Ok((mask, obstacles))
}

/// a terrain id with an optional allowance or required crossing target.
/// target coordinates and headings are already in the request's planning frame.
/// unknown ids and malformed provided target fields are request errors.
fn parse_crossing(entry: &Value, pack: &GamePack) -> Result<Crossing, String> {
    let mut target = None;
    let (id, allowance_m) = match entry {
        Value::String(id) => (id.as_str(), 0.0),
        Value::Object(map) => {
            for key in map.keys() {
                if !["id", "allowance_m", "target"].contains(&key.as_str()) {
                    return Err(format!("target.cross entry has unknown field {key}"));
                }
            }
            let id = map
                .get("id")
                .and_then(Value::as_str)
                .ok_or_else(|| "target.cross entry must carry a terrain id".to_owned())?;
            let allowance = match map.get("allowance_m") {
                None | Some(Value::Null) => 0.0,
                Some(value) => json_finite(value, "target.cross allowance_m")?.max(0.0),
            };
            if let Some(value) = map.get("target") {
                let object = json_object(value, "target.cross target")?;
                for key in object.keys() {
                    if !["xM", "yM", "headingRad"].contains(&key.as_str()) {
                        return Err(format!("target.cross target has unknown field {key}"));
                    }
                }
                let x = json_finite(
                    object.get("xM").unwrap_or(&Value::Null),
                    "target.cross target.xM",
                )?;
                let y = json_finite(
                    object.get("yM").unwrap_or(&Value::Null),
                    "target.cross target.yM",
                )?;
                let heading = object
                    .get("headingRad")
                    .map(|value| json_finite(value, "target.cross target.headingRad"))
                    .transpose()?;
                target = Some(CrossingTarget::new(Point2d::new(x, y), heading));
            }
            (id, allowance)
        }
        _ => return Err("target.cross entry must be a terrain id or {id, allowance_m}".to_owned()),
    };
    let terrain_index = pack
        .terrain_index_by_id(id)
        .ok_or_else(|| format!("target.cross names a terrain this pack does not have: {id}"))?;
    Ok(Crossing {
        terrain_index: terrain_index as u32,
        allowance_m,
        anchor: true,
        target,
    })
}

/// a game pack held resident for the editor: parse the TOML once, share one
/// `Arc<GamePack>` across every routed preview, and keep a baked-field cache
/// of its own alive with it.
///
/// construction bakes the `cross_mask = 0` corner subgraph for both
/// alliances: the field every no-crossing route plans against, exactly the
/// robot's boot-time prebake key. A plan of any other key, a footprint swept
/// at a heading or a crossing-mask variant, sweeps only the corner pairs its
/// route could take unless its start or goal is parked
/// ([`PlanGraphCache::deferring`]): a heading that faces a point is a new key
/// at every move of a drag, and nothing in the editor reads which keys are
/// baked.
///
/// release builds are `panic = "abort"`, so no `catch_unwind` net exists at
/// the wasm-bindgen boundary. All validation and engine-call logic lives in
/// plain `Result<_, String>` methods, with the `#[wasm_bindgen]` surface as
/// thin `JsValue`-mapping wrappers. Native tests call the plain methods:
/// constructing a `JsValue` off wasm32 reaches host-import stubs that panic
/// across an `extern "C"` frame and abort the test process.
#[wasm_bindgen]
pub struct PackHandle {
    pack: Arc<GamePack>,
    cache: Arc<PlanGraphCache>,
    robot_radius_m: f64,
    overlay_json: String,
}

#[cfg(test)]
thread_local! {
    static JUNCTION_PLAN_REUSE: std::cell::Cell<(bool, usize, usize)> = const {
        std::cell::Cell::new((true, 0, 0))
    };
}

impl PackHandle {
    /// Build a handle from a game-pack TOML string. Fails loudly (never
    /// panics) on invalid TOML or a non-finite/negative `robot_radius_m`.
    fn build(pack_toml: &str, robot_radius_m: f64) -> Result<PackHandle, String> {
        Self::build_over(pack_toml, robot_radius_m, PlanGraphCache::deferring())
    }

    /// a handle whose plans keep no record of their fits, sample grids and
    /// profiles ([`PlanGraphCache::deferring_in_full`]): each plan computes
    /// them in full, the plans a handle made by [`PackHandle::new`] makes
    /// with the records compared against them
    #[doc(hidden)]
    pub fn new_in_full(pack_toml: &str, robot_radius_m: f64) -> Result<PackHandle, String> {
        Self::build_over(
            pack_toml,
            robot_radius_m,
            PlanGraphCache::deferring_in_full(),
        )
    }

    /// [`Self::build`] over `cache`
    fn build_over(
        pack_toml: &str,
        robot_radius_m: f64,
        cache: PlanGraphCache,
    ) -> Result<PackHandle, String> {
        if !robot_radius_m.is_finite() || robot_radius_m < 0.0 {
            return Err("robot_radius_m must be a finite, non-negative number".to_string());
        }
        let pack = Arc::new(parse_game_pack(pack_toml).map_err(|e| format!("{e}"))?);
        let cache = Arc::new(cache);
        // prebake the no-crossing field for both alliances (the editor flips
        // alliance freely); the default avoid mask + no footprint/extras is
        // exactly the GraphKey `plan_preview_routed` plans against.
        for alliance in [Alliance::Blue, Alliance::Red] {
            bake_field_key(
                &pack,
                alliance,
                robot_radius_m,
                pack.default_avoid_mask(),
                0,
                None,
                &[],
                &[],
                &cache,
            );
        }
        let overlay_json = pack_overlay_value(&pack).to_string();
        Ok(PackHandle {
            pack,
            cache,
            robot_radius_m,
            overlay_json,
        })
    }

    /// validation + planning logic for [`plan_preview_routed`]; see that
    /// export's doc comment for the request schema and output layout.
    fn plan_preview_routed_checked(&self, request_json: &str) -> Result<Vec<f64>, String> {
        self.plan_preview_routed_whole(request_json, false)
            .map(|plan| plan.samples)
    }

    /// [`Self::plan_preview_routed_impl`] run to the end
    fn plan_preview_routed_whole(
        &self,
        request_json: &str,
        capture_waypoints: bool,
    ) -> Result<PreviewPlan, String> {
        self.plan_preview_routed_impl(
            request_json,
            capture_waypoints,
            &mut || false,
            &mut FacingWork::default(),
        )?
        .ok_or_else(|| "routed preview stopped before it finished".to_owned())
    }

    /// the routed preview of `request_json`, or `None` where `stop`, asked
    /// before each plan, says to stop there. A preview stopped part way made
    /// some of its plans, which the handle's plan cache keeps
    /// ([`PlanGraphCache::deferring`]); the same request made again finds them
    /// there, so a preview split into bounded runs, each from the start,
    /// ends with the plan one run makes ([`RoutedPreviewJob`]).
    fn plan_preview_routed_impl(
        &self,
        request_json: &str,
        capture_waypoints: bool,
        stop: &mut dyn FnMut() -> bool,
        facing_work: &mut FacingWork,
    ) -> Result<Option<PreviewPlan>, String> {
        let mut request: Value = serde_json::from_str(request_json)
            .map_err(|e| format!("invalid routed preview request JSON: {e}"))?;
        let flow = request
            .as_object_mut()
            .and_then(|object| object.remove("flow_out"));
        let Some(flow) = flow else {
            return self.plan_routed_once(
                &request,
                capture_waypoints,
                stop,
                facing_work,
                RoutedShape::default(),
            );
        };
        let Some((speed, tangent)) = self.negotiate_flow_out(&request, &flow, stop)? else {
            return Ok(None);
        };
        // a join slower than one loop of the last leg's acceleration limit
        // ends at rest, as the runtime's exit floor reads it
        let moving = speed > flow_floor_mps(&request);
        self.plan_routed_once(
            &request,
            capture_waypoints,
            stop,
            facing_work,
            RoutedShape {
                exit_mps: Some(if moving { speed } else { 0.0 }),
                report_exit: moving,
                exit_tangent: tangent.filter(|_| moving),
                ..RoutedShape::default()
            },
        )
    }

    /// The speed a route whose request is `request` ends moving into the
    /// drive `flow` names ([`FlowOut`]), negotiated as the runtime's
    /// `negotiate_exit` negotiates it: the route's plan asked to end at the
    /// turn cap arrives at some speed; the next drive's first group then
    /// leaves the join at that speed, no faster than it can stop from within
    /// its chord, along the chord the route arrives on, or turning onto its
    /// own way within the join's velocity step ([`flow_onto`]). A departure
    /// it cannot plan is tried at half the speed, up to four times. `None`
    /// where `stop` stopped a plan.
    fn negotiate_flow_out(
        &self,
        request: &Value,
        flow: &Value,
        stop: &mut dyn FnMut() -> bool,
    ) -> Result<Option<(f64, Option<Vector2d>)>, String> {
        let flow = FlowOut::parse(flow)?;
        let (before, corner) = arrival_chord(request)?;
        let chord = Vector2d::new(corner.x_m - before.x_m, corner.y_m - before.y_m);
        // the shared tangent a join of 90 degrees or more, short of a
        // reversal, rounds its corner on, as the runtime's `exit_probe` draws
        // it: the bisector of the chord arriving and the way the next drive
        // leaves, the start's bias or its first target
        let after = {
            let next = &flow.next;
            let start = Point2d::new(
                json_finite(&next["start"]["x"], "flow_out.next.start.x")?,
                json_finite(&next["start"]["y"], "flow_out.next.start.y")?,
            );
            match next["start"]["bias"]
                .as_array()
                .filter(|bias| bias.len() == 2)
            {
                Some(bias) => {
                    let tangent = bias_tangent_from_handle(Vector2d::new(
                        json_finite(&bias[0], "flow_out.next.start.bias")?,
                        json_finite(&bias[1], "flow_out.next.start.bias")?,
                    ));
                    Point2d::new(start.x_m + tangent.dx_m, start.y_m + tangent.dy_m)
                }
                None => Point2d::new(
                    json_finite(&next["targets"][0]["x"], "flow_out.next.targets")?,
                    json_finite(&next["targets"][0]["y"], "flow_out.next.targets")?,
                ),
            }
        };
        let targets = request["targets"].as_array();
        let last = targets.and_then(|targets| targets.last());
        let rounds = !junction_reverses(before, corner, after)
            && junction_turn_scale(before, corner, after) <= 1e-6
            && last.is_some_and(|last| {
                last["bias"].is_null() && !last["straight"].as_bool().unwrap_or(false)
            })
            && request["drivetrain"].as_u64() != Some(1);
        let leaving_chord = Vector2d::new(after.x_m - corner.x_m, after.y_m - corner.y_m);
        let way = if rounds {
            let (la, lb) = (chord.magnitude(), leaving_chord.magnitude());
            Vector2d::new(
                chord.dx_m / la + leaving_chord.dx_m / lb,
                chord.dy_m / la + leaving_chord.dy_m / lb,
            )
        } else {
            chord
        };
        let tangent = rounds
            .then(|| way.scale(chord.magnitude().max(leaving_chord.magnitude()) / way.magnitude()));
        // the runtime negotiates a linked route's exit before the robot flows
        // into it, so the arriving side plans from the authored start at rest
        let mut authored = request.clone();
        if let Some(object) = authored.as_object_mut().filter(|_| !flow.with_entry) {
            object.remove("entry");
        }
        let Some(mut arriving) = self.plan_routed_once(
            &authored,
            false,
            stop,
            &mut FacingWork::default(),
            RoutedShape {
                exit_mps: Some(flow.cap_mps),
                without_holds: true,
                exit_tangent: tangent,
                ..RoutedShape::default()
            },
        )?
        else {
            return Ok(None);
        };
        let samples = arriving.take_samples();
        let [arriving_s, .., heading, speed] = samples[samples.len() - 5..] else {
            return Ok(Some((0.0, None)));
        };
        let length = way.magnitude();
        if speed <= 1e-9 || length <= 1e-9 {
            return Ok(Some((0.0, None)));
        }
        let mut next = flow.next.clone();
        let authored_heading = next["start"]["heading"].as_f64().unwrap_or(heading);
        if let Some(object) = next.as_object_mut() {
            object.remove("flow_out");
            object.insert(
                "start".to_owned(),
                json!({"x": corner.x_m, "y": corner.y_m, "heading": authored_heading}),
            );
        }
        let mut leaving_request = next.clone();
        if let Some(object) = leaving_request.as_object_mut() {
            let leaving = way.scale(speed.min(flow.cap_mps) / length);
            object.insert(
                "entry".to_owned(),
                json!({"velocity": [leaving.dx_m, leaving.dy_m], "omega": 0.0, "heading": heading}),
            );
        }
        let join_accel = last_leg_accel(request);
        let first_group = |request: &Value, stop: &mut dyn FnMut() -> bool| {
            match self.plan_routed_once(
                request,
                false,
                stop,
                &mut FacingWork::default(),
                RoutedShape {
                    first_group_only: true,
                    join_accel_mps2: Some(join_accel),
                    ..RoutedShape::default()
                },
            ) {
                Ok(None) => Ok(None),
                Ok(Some(plan)) => Ok(Some((
                    plan.departure.first().copied().unwrap_or(0.0),
                    plan.departure.get(1).copied().unwrap_or(f64::INFINITY),
                ))),
                // the next drive has no plan: the join carries nothing
                Err(error) if error.starts_with("no route") => Ok(Some((0.0, f64::INFINITY))),
                Err(error) => Err(error),
            }
        };
        let Some((departure, leaving_s)) = first_group(&leaving_request, stop)? else {
            return Ok(None);
        };
        let speed = departure.min(speed).min(flow.cap_mps);
        if speed <= 1e-9 {
            return Ok(Some((0.0, None)));
        }
        // the join keeps its speed only where its plans are no slower than
        // the same plans meeting at rest, as the runtime's `negotiate_exit`
        // decides it
        let Some(mut to_rest) = self.plan_routed_once(
            &authored,
            false,
            stop,
            &mut FacingWork::default(),
            RoutedShape {
                exit_mps: Some(0.0),
                without_holds: true,
                ..RoutedShape::default()
            },
        )?
        else {
            return Ok(None);
        };
        let rest_samples = to_rest.take_samples();
        let Some((_, from_rest_s)) = first_group(&next, stop)? else {
            return Ok(None);
        };
        let stopping = rest_samples
            .get(rest_samples.len().wrapping_sub(5))
            .map_or(f64::INFINITY, |s| s + from_rest_s);
        if stopping < arriving_s + leaving_s {
            return Ok(Some((0.0, None)));
        }
        Ok(Some((speed, tangent)))
    }

    /// [`Self::plan_preview_routed_impl`] of a parsed request, shaped by
    /// `shape` beyond what the request names
    fn plan_routed_once(
        &self,
        request: &Value,
        capture_waypoints: bool,
        stop: &mut dyn FnMut() -> bool,
        facing_work: &mut FacingWork,
        shape: RoutedShape,
    ) -> Result<Option<PreviewPlan>, String> {
        // serde_json::Map's Index impl panics on a missing key (unlike
        // Value's, which yields Null), and panic = abort here, so every
        // lookup goes through this Null-defaulting accessor instead.
        fn field<'a>(map: &'a serde_json::Map<String, Value>, key: &str) -> &'a Value {
            static NULL: Value = Value::Null;
            map.get(key).unwrap_or(&NULL)
        }
        fn finite_pair(value: &Value, name: &str) -> Result<(f64, f64), String> {
            let pair = value
                .as_array()
                .filter(|a| a.len() == 2)
                .ok_or_else(|| format!("{name} must be a [x_m, y_m] pair"))?;
            Ok((json_finite(&pair[0], name)?, json_finite(&pair[1], name)?))
        }

        let object = json_object(request, "routed preview request")?;
        const ALLOWED: [&str; 17] = [
            "entry",
            "alliance",
            "start",
            "targets",
            "constraints",
            "drivetrain",
            "track_m",
            "mecanum",
            "samples",
            "keyframes",
            "footprint",
            "avoid_regions",
            "disable_zones",
            "enable_zones",
            "max_angular_velocity_rad_s",
            "max_angular_acceleration_rad_s2",
            "obstacle_margin_m",
        ];
        for key in object.keys() {
            if !ALLOWED.contains(&key.as_str()) {
                return Err(format!("routed preview request has unknown field {key}"));
            }
        }

        let obstacle_margin_m = match object.get("obstacle_margin_m") {
            None => tempo_core::clearance_margin::DEFAULT_MARGIN_M,
            Some(value) => {
                let margin = json_finite(value, "obstacle_margin_m")?;
                if margin < 0.0 {
                    return Err("obstacle_margin_m must be finite and non-negative".into());
                }
                margin
            }
        };

        let alliance = match field(object, "alliance").as_u64() {
            Some(0) => Alliance::Blue,
            Some(1) => Alliance::Red,
            Some(2) => Alliance::Neutral,
            _ => return Err("alliance must be 0 (Blue), 1 (Red), or 2 (Neutral)".to_owned()),
        };

        let start = json_object(field(object, "start"), "start")?;
        let start_x = json_finite(field(start, "x"), "start.x")?;
        let start_y = json_finite(field(start, "y"), "start.y")?;
        let start_heading_rad = json_finite(field(start, "heading"), "start.heading")?;
        for key in start.keys() {
            if !["x", "y", "heading", "bias"].contains(&key.as_str()) {
                return Err(format!("start has unknown field {key}"));
            }
        }
        let start_bias = match field(start, "bias") {
            Value::Null => None,
            bias => {
                let (dx, dy) = finite_pair(bias, "start.bias")?;
                if dx == 0.0 && dy == 0.0 {
                    return Err("start.bias must have a positive length".to_owned());
                }
                Some(bias_tangent_from_handle(Vector2d::new(dx, dy)))
            }
        };
        let entry = PreviewEntry::parse(field(object, "entry"))?;
        // a robot that flows in plans its first leg from where it is
        let (start_x, start_y) = entry
            .and_then(|entry| entry.at)
            .map_or((start_x, start_y), |at| (at.x_m, at.y_m));
        let angular_limit = |scope: &serde_json::Map<String, Value>,
                             name: &str,
                             fallback: f64,
                             prefix: &str|
         -> Result<f64, String> {
            match scope.get(name) {
                None => Ok(fallback),
                Some(value) => {
                    let name = format!("{prefix}{name}");
                    let limit = json_finite(value, &name)?;
                    if limit < 0.0 {
                        return Err(format!("{name} must be non-negative"));
                    }
                    Ok(if limit == 0.0 { f64::INFINITY } else { limit })
                }
            }
        };
        let max_angular_velocity_rad_s =
            angular_limit(object, "max_angular_velocity_rad_s", f64::INFINITY, "")?;
        let max_angular_acceleration_rad_s2 =
            angular_limit(object, "max_angular_acceleration_rad_s2", f64::INFINITY, "")?;
        let (avoid_zone_mask, custom_obstacles) = preview_avoidance(request, &self.pack)?;

        let target_values = field(object, "targets")
            .as_array()
            .filter(|targets| !targets.is_empty())
            .ok_or_else(|| "targets must be a non-empty array".to_owned())?;
        // ordered intent: the robot visits each target in turn; the planner
        // owns the geometry between them. Interior targets and their vias
        // become the route's must-pass points, the last target its endpoint.
        // authored vias and crossings are kept per target rather than flattened
        // straight into one list: a crossing belongs to the leg that reaches its
        // target, and threading it needs that leg's start, which is the previous
        // target. The final via list is assembled after the config exists (see
        // `leg_crossings` below), because resolving a crossing to a point is the
        // planner's job, not this function's.
        let mut target_points: Vec<Point2d> = Vec::with_capacity(target_values.len());
        let mut per_target_vias: Vec<Vec<Point2d>> = Vec::with_capacity(target_values.len());
        let mut leg_crossings: Vec<Vec<Crossing>> = Vec::with_capacity(target_values.len());
        // per leg: the author's curve style and the speed to carry through the
        // target (`Arrival.through(f)` made a number; 0 = stop there).
        let mut leg_turn_holds = Vec::with_capacity(target_values.len());
        let mut leg_lock_markers = Vec::with_capacity(target_values.len());
        let mut leg_modes: Vec<SegmentMode> = Vec::with_capacity(target_values.len());
        let mut leg_caps: Vec<f64> = Vec::with_capacity(target_values.len());
        let mut leg_keep_in: Vec<Vec<KeepIn>> = Vec::with_capacity(target_values.len());
        let mut leg_extensions = Vec::with_capacity(target_values.len());
        let mut leg_break_before = Vec::with_capacity(target_values.len());
        let mut leg_free_headings = Vec::with_capacity(target_values.len());
        let mut leg_biases: Vec<Option<Vector2d>> = Vec::with_capacity(target_values.len());
        for value in target_values.iter() {
            let target = json_object(value, "target")?;
            for key in target.keys() {
                if ![
                    "x",
                    "y",
                    "vias",
                    "cross",
                    "straight",
                    "no_narrow_turns",
                    "rotation_locks",
                    "speed_cap_mps",
                    "tolerance",
                    "keep_in",
                    "extension",
                    "break_before",
                    "constraints",
                    "bias",
                    "free_heading",
                ]
                .contains(&key.as_str())
                {
                    return Err(format!("target has unknown field {key}"));
                }
            }
            leg_biases.push(match field(target, "bias") {
                Value::Null => None,
                bias => {
                    let (dx, dy) = finite_pair(bias, "target.bias")?;
                    if dx == 0.0 && dy == 0.0 {
                        return Err("target.bias must have a positive length".to_owned());
                    }
                    Some(bias_tangent_from_handle(Vector2d::new(dx, dy)))
                }
            });
            let x = json_finite(field(target, "x"), "target.x")?;
            let y = json_finite(field(target, "y"), "target.y")?;
            leg_free_headings.push(match target.get("free_heading") {
                None => false,
                Some(value) => value
                    .as_bool()
                    .ok_or_else(|| "target.free_heading must be true or false".to_owned())?,
            });
            leg_break_before.push(match target.get("break_before") {
                None => false,
                Some(value) => value
                    .as_bool()
                    .ok_or_else(|| "target.break_before must be true or false".to_owned())?,
            });
            leg_keep_in.push(match target.get("keep_in") {
                None => Vec::new(),
                Some(region) => vec![preview_region(region, &self.pack, true)?],
            });
            leg_extensions.push(match target.get("extension") {
                None => None,
                Some(Value::Null) => Some(RobotExtension::none()),
                Some(value) => {
                    let ext = json_object(value, "target.extension")?;
                    for key in ext.keys() {
                        if !["front_m", "back_m", "left_m", "right_m"].contains(&key.as_str()) {
                            return Err(format!("target.extension has unknown field {key}"));
                        }
                    }
                    let side = |key: &str| -> Result<f64, String> {
                        let meters = match ext.get(key) {
                            None => 0.0,
                            Some(value) => json_finite(value, &format!("target.extension.{key}"))?,
                        };
                        if meters < 0.0 {
                            return Err(format!("target.extension.{key} must be non-negative"));
                        }
                        Ok(meters)
                    };
                    Some(RobotExtension {
                        front_m: side("front_m")?,
                        back_m: side("back_m")?,
                        left_m: side("left_m")?,
                        right_m: side("right_m")?,
                    })
                }
            });
            leg_lock_markers.push(rotation_locks::markers_from_json(
                target.get("rotation_locks"),
                "target.rotation_locks",
            )?);
            leg_turn_holds.push(match target.get("no_narrow_turns") {
                None => false,
                Some(value) => value
                    .as_bool()
                    .ok_or_else(|| "target.no_narrow_turns must be true or false".to_owned())?,
            });
            leg_modes.push(match field(target, "straight") {
                Value::Null => SegmentMode::Smooth,
                straight => {
                    let straight = straight
                        .as_bool()
                        .ok_or_else(|| "target.straight must be true or false".to_owned())?;
                    if straight {
                        SegmentMode::Straight
                    } else {
                        SegmentMode::Smooth
                    }
                }
            });
            leg_caps.push(match field(target, "speed_cap_mps") {
                Value::Null => f64::INFINITY,
                cap => json_finite(cap, "target.speed_cap_mps")?.max(0.0),
            });
            let mut vias_here: Vec<Point2d> = Vec::new();
            match field(target, "vias") {
                Value::Null => {}
                vias => {
                    let vias = vias
                        .as_array()
                        .ok_or_else(|| "target.vias must be an array of [x, y] pairs".to_owned())?;
                    for via in vias {
                        let (vx, vy) = finite_pair(via, "target via")?;
                        vias_here.push(Point2d::new(vx, vy));
                    }
                }
            }
            let mut crossings_here: Vec<Crossing> = Vec::new();
            match field(target, "cross") {
                Value::Null => {}
                cross => {
                    let entries = cross
                        .as_array()
                        .ok_or_else(|| "target.cross must be an array".to_owned())?;
                    for entry in entries {
                        crossings_here.push(parse_crossing(entry, &self.pack)?);
                    }
                }
            }
            per_target_vias.push(vias_here);
            leg_crossings.push(crossings_here);
            target_points.push(Point2d::new(x, y));
        }

        let constraints_object = json_object(field(object, "constraints"), "constraints")?;
        for key in constraints_object.keys() {
            if ![
                "max_velocity_mps",
                "max_acceleration_mps2",
                "max_centripetal_mps2",
                "start_velocity_mps",
                "end_velocity_mps",
                "max_angular_velocity_rad_s",
                "max_angular_acceleration_rad_s2",
            ]
            .contains(&key.as_str())
            {
                return Err(format!("constraints has unknown field {key}"));
            }
        }
        let optional_speed = |key: &str| -> Result<f64, String> {
            match field(constraints_object, key) {
                Value::Null => Ok(0.0),
                value => json_finite(value, key),
            }
        };
        let mecanum = match field(object, "mecanum") {
            Value::Null => None,
            value => {
                let limits = json_object(value, "mecanum")?;
                for key in limits.keys() {
                    if !["strafe_efficiency", "turn_radius_m", "mecanum_margin"]
                        .contains(&key.as_str())
                    {
                        return Err(format!("mecanum has unknown field {key}"));
                    }
                }
                let strafe_efficiency = json_finite(
                    field(limits, "strafe_efficiency"),
                    "mecanum.strafe_efficiency",
                )?;
                if strafe_efficiency <= 0.0 || strafe_efficiency > 1.0 {
                    return Err(
                        "mecanum.strafe_efficiency must be above 0 and at most 1".to_owned()
                    );
                }
                let turn_radius_m = match field(limits, "turn_radius_m") {
                    Value::Null => 0.0,
                    value => json_finite(value, "mecanum.turn_radius_m")?,
                };
                if turn_radius_m < 0.0 {
                    return Err("mecanum.turn_radius_m must be non-negative".to_owned());
                }
                Some(tempo_core::trajectory::MecanumLimits {
                    strafe_efficiency,
                    turn_radius_m,
                    margin: match limits.get("mecanum_margin") {
                        None => 0.0,
                        Some(value) => value
                            .as_f64()
                            .filter(|v| v.is_finite() && *v >= 0.0 && *v < 1.0)
                            .ok_or(
                                "[Tempo] mecanum margin must be finite, at least 0 and below 1",
                            )?,
                    },
                    reactive_heading: false,
                })
            }
        };
        // Clamps mirror plan_preview exactly, so the two previews can never
        // disagree about what a degenerate constraint means.
        let constraints = TrajectoryConstraints {
            max_velocity_mps: json_finite(
                field(constraints_object, "max_velocity_mps"),
                "max_velocity_mps",
            )?
            .max(0.01),
            max_acceleration_mps2: json_finite(
                field(constraints_object, "max_acceleration_mps2"),
                "max_acceleration_mps2",
            )?
            .max(0.01),
            max_centripetal_mps2: json_finite(
                field(constraints_object, "max_centripetal_mps2"),
                "max_centripetal_mps2",
            )?
            .max(0.01),
            start_velocity_mps: optional_speed("start_velocity_mps")?.max(0.0),
            end_velocity_mps: optional_speed("end_velocity_mps")?.max(0.0),
            max_steer_rate_radps: 0.0, // 0 = disabled (steer-rate cap is opt-in)
            mecanum,
            drive: None,
        };
        let leg_constraints: Vec<_> = target_values
            .iter()
            .map(|target| {
                let Some(value) = target.get("constraints") else {
                    return Ok(constraints);
                };
                let limits = json_object(value, "target.constraints")?;
                for key in limits.keys() {
                    if ![
                        "max_velocity_mps",
                        "max_acceleration_mps2",
                        "max_centripetal_mps2",
                        "end_velocity_mps",
                        "max_angular_velocity_rad_s",
                        "max_angular_acceleration_rad_s2",
                    ]
                    .contains(&key.as_str())
                    {
                        return Err(format!("target.constraints has unknown field {key}"));
                    }
                }
                let limit = |key: &str, fallback: f64| -> Result<f64, String> {
                    let value = match limits.get(key) {
                        None => fallback,
                        Some(value) => json_finite(value, &format!("target.constraints.{key}"))?,
                    };
                    if value <= 0.0 {
                        return Err(format!("target.constraints.{key} must be positive"));
                    }
                    Ok(value)
                };
                Ok(TrajectoryConstraints {
                    max_velocity_mps: limit("max_velocity_mps", constraints.max_velocity_mps)?,
                    max_acceleration_mps2: limit(
                        "max_acceleration_mps2",
                        constraints.max_acceleration_mps2,
                    )?,
                    max_centripetal_mps2: limit(
                        "max_centripetal_mps2",
                        constraints.max_centripetal_mps2,
                    )?,
                    end_velocity_mps: match limits.get("end_velocity_mps") {
                        None => constraints.end_velocity_mps,
                        Some(value) => {
                            let speed = json_finite(value, "target.constraints.end_velocity_mps")?;
                            if speed < 0.0 {
                                return Err(
                                    "target.constraints.end_velocity_mps must be non-negative"
                                        .to_owned(),
                                );
                            }
                            speed
                        }
                    },
                    ..constraints
                })
            })
            .collect::<Result<_, String>>()?;

        let root_angular_velocity = angular_limit(
            constraints_object,
            "max_angular_velocity_rad_s",
            f64::INFINITY,
            "constraints.",
        )?;
        let root_angular_acceleration = angular_limit(
            constraints_object,
            "max_angular_acceleration_rad_s2",
            f64::INFINITY,
            "constraints.",
        )?;
        let leg_angular_limits: Vec<_> = target_values
            .iter()
            .map(|target| {
                let (velocity, acceleration) = match target.get("constraints") {
                    None => (root_angular_velocity, root_angular_acceleration),
                    Some(value) => {
                        let limits = json_object(value, "target.constraints")?;
                        (
                            angular_limit(
                                limits,
                                "max_angular_velocity_rad_s",
                                root_angular_velocity,
                                "target.constraints.",
                            )?,
                            angular_limit(
                                limits,
                                "max_angular_acceleration_rad_s2",
                                root_angular_acceleration,
                                "target.constraints.",
                            )?,
                        )
                    }
                };
                Ok((velocity, acceleration))
            })
            .collect::<Result<_, String>>()?;

        let leg_tolerances: Vec<_> = target_values
            .iter()
            .map(|target| {
                let tolerance = target.get("tolerance");
                let read = |name, default| -> Result<f64, String> {
                    let value = tolerance
                        .and_then(|t| t.get(name))
                        .and_then(Value::as_f64)
                        .unwrap_or(default);
                    if value.is_finite() && value > 0.0 {
                        Ok(value)
                    } else {
                        Err(format!(
                            "target.tolerance.{name} must be positive and finite"
                        ))
                    }
                };
                Ok((
                    read("translation_m", 0.05)?,
                    read("rotation_rad", 3.0 * (std::f64::consts::PI / 180.0))?,
                ))
            })
            .collect::<Result<_, String>>()?;

        let leg_end_caps: Vec<_> = target_values
            .iter()
            .map(|target| {
                target
                    .get("constraints")
                    .and_then(|limits| limits.get("end_velocity_mps"))
                    .and_then(Value::as_f64)
                    .filter(|speed| *speed > 0.0)
                    .unwrap_or(f64::INFINITY)
            })
            .collect();

        let differential = match field(object, "drivetrain") {
            Value::Null => false,
            value => match value.as_u64() {
                Some(0) => false,
                Some(1) => true,
                _ => return Err("drivetrain must be 0 (swerve) or 1 (differential)".to_owned()),
            },
        };
        let track_m = match field(object, "track_m") {
            Value::Null => 0.0,
            value => json_finite(value, "track_m")?.max(0.0),
        };
        let samples = match field(object, "samples") {
            Value::Null => 200usize,
            value => value
                .as_u64()
                .and_then(|n| usize::try_from(n).ok())
                .filter(|n| (2..=MAX_PREVIEW_SAMPLES).contains(n))
                .ok_or_else(|| "samples must be an integer in [2, 100000]".to_owned())?,
        };

        let mut routed_keyframes: Vec<RoutedKeyframe> = Vec::new();
        match field(object, "keyframes") {
            Value::Null => {}
            keyframes => {
                let keyframes = keyframes
                    .as_array()
                    .ok_or_else(|| "keyframes must be an array".to_owned())?;
                for value in keyframes {
                    let keyframe = json_object(value, "keyframe")?;
                    for key in keyframe.keys() {
                        if ![
                            "seg",
                            "at",
                            "angle",
                            "aim",
                            "turn_rate",
                            "until",
                            "reactive",
                        ]
                        .contains(&key.as_str())
                        {
                            return Err(format!("keyframe has unknown field {key}"));
                        }
                    }
                    let seg = field(keyframe, "seg")
                        .as_u64()
                        .and_then(|n| usize::try_from(n).ok())
                        .filter(|n| (1..=target_points.len()).contains(n))
                        .ok_or_else(|| {
                            "keyframe seg must be a 1-based target ordinal".to_owned()
                        })?;
                    let at = json_finite(field(keyframe, "at"), "keyframe.at")?.clamp(0.0, 1.0);
                    let angle = match (field(keyframe, "aim"), field(keyframe, "angle")) {
                        (Value::Null, angle_value) => {
                            Ok(json_finite(angle_value, "keyframe.angle")?)
                        }
                        (aim, Value::Null) => Err(finite_pair(aim, "keyframe.aim")?),
                        _ => {
                            return Err(
                                "keyframe must carry either angle or aim, not both".to_owned()
                            )
                        }
                    };
                    let turn_rate = match field(keyframe, "turn_rate") {
                        Value::Null => None,
                        value => {
                            let rate = json_finite(value, "keyframe.turn_rate")?;
                            (rate > 0.0).then_some(rate)
                        }
                    };
                    let until = match field(keyframe, "until") {
                        Value::Null => None,
                        value => {
                            let until = json_finite(value, "keyframe.until")?;
                            if angle.is_ok() {
                                return Err(
                                    "keyframe.until ends an aim's window; a fixed angle has none"
                                        .to_owned(),
                                );
                            }
                            if !(until > at && until <= 1.0) {
                                return Err(
                                    "keyframe.until must be after keyframe.at and at most 1"
                                        .to_owned(),
                                );
                            }
                            // a window that runs to the leg's end aims to the end.
                            (until < 1.0).then_some(until)
                        }
                    };
                    let reactive = match field(keyframe, "reactive") {
                        Value::Null => false,
                        Value::Bool(value) => *value,
                        _ => return Err("keyframe.reactive must be a boolean".to_owned()),
                    };
                    routed_keyframes.push(RoutedKeyframe {
                        reactive,
                        seg,
                        at,
                        angle,
                        turn_rate,
                        until,
                    });
                }
            }
        }

        // a targeted crossing stops its plan when the leg authors a heading
        // keyframe, as the runtime's `crossing_heading_stop` reads the leg's
        // rotation; its aims and the endpoint bearing they lend below do not
        let leg_authors_angle: Vec<bool> = (1..=leg_crossings.len())
            .map(|seg| {
                routed_keyframes
                    .iter()
                    .any(|keyframe| keyframe.seg == seg && keyframe.angle.is_ok())
            })
            .collect();

        // An enabled leg's unconditional point aims supply its endpoint bearing,
        // matching the runtime's narrow_aim_heading rule and last-aim priority.
        for (index, &enabled) in leg_turn_holds.iter().enumerate() {
            if !enabled || differential {
                continue;
            }
            let aims: Vec<_> = routed_keyframes
                .iter()
                .filter(|frame| frame.seg == index + 1 && frame.angle.is_err())
                .collect();
            if aims
                .iter()
                .any(|frame| (frame.at != 0.0 && frame.at != 1.0) || frame.until.is_some())
            {
                continue;
            }
            if let Some(frame) = aims.last() {
                let (x, y) = frame.angle.unwrap_err();
                let endpoint = RoutedKeyframe {
                    seg: index + 1,
                    at: 1.0,
                    angle: Ok(aim::point_heading(target_points[index], Point2d::new(x, y))),
                    turn_rate: frame.turn_rate,
                    until: None,
                    reactive: false,
                };
                routed_keyframes.retain(|frame| frame.seg != index + 1 || frame.angle.is_ok());
                routed_keyframes.push(endpoint);
            }
        }

        // the same pipeline the robot runs: per-leg visibility-graph
        // pathfinding against the handle's baked field, one spline + one
        // velocity profile over each group of legs the robot plans as one
        // (Replanner::plan_route_cached, byte-identical to the uncached robot
        // plan; the cache only skips re-deriving the static corner subgraph).
        // headings are baked into each planning group. Its swept footprint and
        // sampled rotation share the same heading spec and entry heading.
        // The robot's footprint is in robot-frame meters and includes its
        // extension. Pathfinding and the spline fit use it to check the swept
        // body against obstacles. Without a footprint, they use a circle
        // around the robot's center with the configured radius.
        let robot_footprint = match field(object, "footprint") {
            Value::Null => None,
            footprint => {
                let footprint = json_object(footprint, "footprint")?;
                for key in footprint.keys() {
                    if !["vertices", "extension"].contains(&key.as_str()) {
                        return Err(format!("footprint has unknown field {key}"));
                    }
                }
                let vertices = field(footprint, "vertices")
                    .as_array()
                    .filter(|v| v.len() >= 3)
                    .ok_or_else(|| {
                        "footprint.vertices must be at least three [x, y] pairs".to_owned()
                    })?
                    .iter()
                    .map(|v| finite_pair(v, "footprint vertex").map(|(x, y)| Point2d::new(x, y)))
                    .collect::<Result<Vec<_>, _>>()?;
                let extension = match field(footprint, "extension") {
                    Value::Null => RobotExtension::none(),
                    ext => {
                        let ext = json_object(ext, "footprint.extension")?;
                        let side = |key: &str| -> Result<f64, String> {
                            match field(ext, key) {
                                Value::Null => Ok(0.0),
                                v => json_finite(v, key).map(|m| m.max(0.0)),
                            }
                        };
                        RobotExtension {
                            front_m: side("front_m")?,
                            back_m: side("back_m")?,
                            left_m: side("left_m")?,
                            right_m: side("right_m")?,
                        }
                    }
                };
                Some(RobotFootprint::new(vertices, extension).ok_or_else(|| {
                    "footprint must be a valid polygon with a finite extension".to_owned()
                })?)
            }
        };
        if robot_footprint.is_none() && leg_extensions.iter().any(Option::is_some) {
            return Err("target.extension requires footprint.vertices".to_owned());
        }
        let leg_footprints: Vec<_> = leg_extensions
            .iter()
            .map(|extension| {
                robot_footprint.as_ref().map(|body| RobotFootprint {
                    vertices: body.vertices.clone(),
                    extension: extension.unwrap_or(body.extension),
                })
            })
            .collect();
        let mut leg_keyframes = vec![Vec::new(); target_points.len()];
        for keyframe in &routed_keyframes {
            leg_keyframes[keyframe.seg - 1].push(keyframe);
        }
        // Rotation Locks resolve across legs as the runtime resolves them,
        // and a differential drive holds nothing.
        let (mut leg_spans, unreleased) = if differential {
            (vec![Vec::new(); target_points.len()], None)
        } else {
            let markers: Vec<&[rotation_locks::LockMarker]> =
                leg_lock_markers.iter().map(Vec::as_slice).collect();
            rotation_locks::resolve_spans(&markers)
        };
        let mut lock_warnings = Vec::new();
        let mut crossing_warnings: Vec<String> = Vec::new();
        let mut crossing_warned = vec![false; target_points.len()];
        let mut authored_heading = start_heading_rad;
        let mut leg_headings: Vec<_> = leg_keyframes
            .iter()
            .enumerate()
            .map(|(index, keyframes)| {
                let mut heading = HeadingSpec {
                    start_heading_rad: authored_heading,
                    keyframes: keyframes
                        .iter()
                        .filter_map(|keyframe| {
                            let angle = keyframe.angle.ok();
                            angle.map(|angle_rad| RotationKeyframe {
                                at_fraction: keyframe.at,
                                angle_rad,
                                max_turn_rate_rad_s: keyframe.turn_rate,
                                max_turn_acceleration_rad_s2: None,
                            })
                        })
                        .collect(),
                    face_travel: differential,
                    max_angular_velocity_rad_s: if differential {
                        max_angular_velocity_rad_s
                    } else {
                        leg_angular_limits[index].0.min(max_angular_velocity_rad_s)
                    },
                    max_angular_acceleration_rad_s2: if differential {
                        max_angular_acceleration_rad_s2
                    } else {
                        leg_angular_limits[index]
                            .1
                            .min(max_angular_acceleration_rad_s2)
                    },
                    initial_angular_velocity_rad_s: 0.0,
                    no_narrow_turns: leg_turn_holds[index],
                    planned_aims: if mecanum.is_some() && !differential {
                        keyframes
                            .iter()
                            .filter(|frame| !frame.reactive)
                            .filter_map(|frame| {
                                frame
                                    .angle
                                    .err()
                                    .map(|(x, y)| tempo_core::rotation::PlannedAim {
                                        freeze_radius_m: leg_tolerances[index].0,
                                        point: Some(Point2d::new(x, y)),
                                        angle_rad: 0.0,
                                        from_fraction: frame.at,
                                        until_fraction: frame.until,
                                        turn_rate_rad_s: frame.turn_rate,
                                    })
                            })
                            .collect()
                    } else {
                        Vec::new()
                    },
                    rotation_locks: Vec::new(),
                    free_heading: leg_free_headings[index] && !differential,
                    module_speed: None,
                }
                .normalized();
                let spans = std::mem::take(&mut leg_spans[index]);
                if !spans.is_empty() {
                    let aims_meet = keyframes.iter().any(|frame| {
                        frame.angle.is_err() && rotation_locks::aim_meets(&spans, frame.at)
                    });
                    heading.planned_aims.clear();
                    let mut warnings = rotation_locks::apply_spans(&mut heading, spans);
                    if aims_meet {
                        warnings.push(rotation_locks::LockWarning::AimIgnored);
                    }
                    lock_warnings.extend(warnings.into_iter().map(|w| w.message(index + 1)));
                }
                if let Some(last) = heading.keyframes.last() {
                    authored_heading = last.angle_rad;
                }
                heading
            })
            .collect();
        let leg_has_aim: Vec<_> = leg_keyframes
            .iter()
            .map(|frames| frames.iter().any(|frame| frame.angle.is_err()))
            .collect();
        let leg_locked: Vec<bool> = leg_headings
            .iter()
            .map(|heading| !heading.rotation_locks.is_empty())
            .collect();
        // the runtime merges only identical rotation specs. A point-facing aim
        // needs a separate group because its heading depends on the planned pose.
        // Stops, crossings, keep-in regions and footprint changes also divide plans.
        let splits_apart_from_heading = |index: usize| -> bool {
            index + 1 == target_points.len()
                || leg_biases[index].is_some()
                || leg_biases[index + 1].is_some()
                // a leg leaving a biased waypoint plans on its own, as the
                // runtime's `leaves_a_bias`
                || if index == 0 {
                    start_bias.is_some()
                } else {
                    leg_biases[index - 1].is_some()
                }
                || leg_turn_holds[index]
                || leg_turn_holds[index + 1]
                || leg_locked[index]
                || leg_locked[index + 1]
                || leg_break_before[index + 1]
                || leg_constraints[index] != leg_constraints[index + 1]
                || !leg_keep_in[index].is_empty()
                || !leg_keep_in[index + 1].is_empty()
                || leg_footprints[index] != leg_footprints[index + 1]
                || (!differential
                    && (leg_angular_limits[index] != leg_angular_limits[index + 1]
                        || leg_has_aim[index]
                        || leg_has_aim[index + 1]))
                || !legs_share_one_plan(
                    leg_caps[index] != 0.0,
                    !leg_crossings[index].is_empty(),
                    !leg_crossings[index + 1].is_empty(),
                )
        };
        // legs whose waypoint names no heading take one as the runtime
        // chooses it
        if leg_headings.iter().any(|heading| heading.free_heading) {
            let legs: Vec<_> = (0..target_points.len())
                .map(|index| tempo_core::free_heading::FreeHeadingLeg {
                    from: if index == 0 {
                        Point2d::new(start_x, start_y)
                    } else {
                        target_points[index - 1]
                    },
                    to: target_points[index],
                    held_elsewhere: leg_has_aim[index]
                        || leg_locked[index]
                        || leg_turn_holds[index],
                    constraints: leg_constraints[index],
                })
                .collect();
            tempo_core::free_heading::resolve_free_headings(
                &mut leg_headings,
                &legs,
                &splits_apart_from_heading,
            );
        }
        let plan_boundary = |index: usize| -> bool {
            splits_apart_from_heading(index)
                || (!differential && leg_headings[index] != leg_headings[index + 1])
        };
        // Crossing heading changes use stopped boundaries because their
        // time dilation cannot preserve a neighboring plan's carry speed.
        let heading_stops: Vec<bool> = leg_crossings
            .iter()
            .enumerate()
            .map(|(index, crossings)| {
                crossings.iter().any(|crossing| {
                    crossing.target.is_some_and(|target| {
                        target.heading_rad.is_some() || leg_authors_angle[index]
                    })
                })
            })
            .collect();
        let start_point = Point2d::new(start_x, start_y);
        let carried_speed = |index: usize, routed_scale: Option<f64>| -> f64 {
            if leg_caps[index] == 0.0 || heading_stops[index] || heading_stops[index + 1] {
                return 0.0;
            }
            let before = if index == 0 {
                start_point
            } else {
                target_points[index - 1]
            };
            let speed = routed_scale.unwrap_or_else(|| {
                junction_turn_scale(before, target_points[index], target_points[index + 1])
            }) * leg_caps[index]
                .min(leg_constraints[index].max_velocity_mps)
                .min(leg_constraints[index + 1].max_velocity_mps);
            speed.min(leg_end_caps[index])
        };
        let mut legs: Vec<Trajectory> = Vec::new();
        // the groups whose following group had a plan only from rest
        let mut rested_after: Vec<usize> = Vec::new();
        let mut group_configs: Vec<ReplannerConfig> = Vec::new();
        let mut group_starts = Vec::new();
        let mut group_crossing_holds: Vec<Vec<CrossingHold>> = Vec::new();
        let mut group_blend_caps = Vec::new();
        let mut group_first_legs = Vec::new();
        let mut group_target_slots = Vec::new();
        let mut group_waypoint_times = Vec::new();
        let needs_waypoint_times =
            capture_waypoints || (!differential && !routed_keyframes.is_empty());
        let mut waypoint_times = if needs_waypoint_times {
            vec![0.0]
        } else {
            Vec::new()
        };
        let mut group_offset = 0.0;
        // by waypoint and side (`BIAS_ARRIVING`, `BIAS_LEAVING`), the share
        // of its bias's tangent the plans of the leg on that side keep, as
        // the runtime's: waypoint 0 is the start, waypoint `i + 1` target `i`
        let mut bias_shares = vec![[1.0_f64; 2]; target_points.len() + 1];
        // by waypoint and side, whether its whole bias there is kept only
        // clamped to the adjacent route chord, as every shorter one collided
        let mut bias_clamped = vec![[false; 2]; target_points.len() + 1];
        // by waypoint and side, why the first plan through its bias that
        // failed did
        let mut bias_reasons: Vec<[Option<tempo_core::replanner::BiasRejection>; 2]> =
            vec![[None, None]; target_points.len() + 1];
        let _ = tempo_core::replanner::take_bias_rejections();
        // whether the leg on `side` of waypoint `waypoint` is straight
        let straight_beside = |waypoint: usize, side: usize| {
            let leg = if side == BIAS_ARRIVING {
                waypoint.checked_sub(1)
            } else {
                Some(waypoint)
            };
            leg.and_then(|leg| leg_modes.get(leg))
                .is_some_and(|mode| *mode == SegmentMode::Straight)
        };
        // a straight leg runs along its chord and takes no tangent, so a
        // bias shapes only a curved leg beside it, as the runtime's
        let bias_at = |shares: &[[f64; 2]], waypoint: usize, side: usize| {
            let bias = if waypoint == 0 {
                start_bias
            } else {
                leg_biases[waypoint - 1]
            };
            bias.filter(|_| shares[waypoint][side] > 0.0 && !straight_beside(waypoint, side))
                .map(|bias| bias.scale(shares[waypoint][side]))
        };
        // a plan's start takes the leaving side of its first waypoint's
        // bias, its end the arriving side of its last
        let plan_side = |end: usize| {
            if end == 0 {
                BIAS_LEAVING
            } else {
                BIAS_ARRIVING
            }
        };
        let mut group_start = 0usize;
        let mut group_from = start_point;
        let mut group_entry_speed = constraints.start_velocity_mps;
        // every group starts at the preceding group's final planned heading.
        let mut group_heading = start_heading_rad;
        while group_start < target_points.len() {
            let group_end = (group_start..target_points.len())
                .find(|&index| plan_boundary(index))
                .expect("a group always ends at the last target");
            let group_crossings = &leg_crossings[group_start..=group_end];
            let group_has_target = group_crossings
                .iter()
                .flatten()
                .any(|crossing| crossing.target.is_some());
            let last_group = group_end + 1 == target_points.len();
            let group_heading_stop = heading_stops[group_start..=group_end].contains(&true);
            let mut group_exit_speed = if group_heading_stop {
                0.0
            } else if last_group {
                // a stop on the last target is a stop: the request's end
                // velocity applies only when the route does not end at one.
                if leg_caps[group_end] != 0.0 {
                    leg_constraints[group_end].end_velocity_mps
                } else {
                    0.0
                }
            } else {
                carried_speed(group_end, None)
            };
            // a route that flows into the drive after it ends at the speed
            // the join carries, in place of its own end speed
            if let Some(exit) = shape.exit_mps.filter(|_| last_group && !group_heading_stop) {
                group_exit_speed = exit;
            }
            let group_constraints = TrajectoryConstraints {
                start_velocity_mps: if group_heading_stop {
                    0.0
                } else {
                    group_entry_speed
                },
                end_velocity_mps: group_exit_speed,
                ..leg_constraints[group_start]
            };
            let footprint = &leg_footprints[group_start];
            let mut heading = if differential {
                HeadingSpec::face_travel(group_heading)
            } else {
                leg_headings[group_start].clone()
            };
            heading.start_heading_rad = group_heading;
            // a first leg that holds a crossing heading starts at rest, as its
            // plan's time dilation cannot keep a speed it enters with
            let flowing = entry.filter(|_| group_start == 0 && !group_heading_stop);
            if let Some(live) = flowing
                .and_then(|entry| entry.heading_rad)
                .filter(|_| !differential)
                .filter(|_| heading.max_angular_acceleration_rad_s2.is_finite() || group_has_target)
            {
                // a plan under an angular acceleration limit, or toward a
                // targeted crossing, starts from the heading the robot flows
                // in with; under an angular acceleration limit a leg that
                // holds its heading turns back to the one it holds by its end
                // where the two differ by more than the 3 degrees a route
                // flowed into keeps, as the runtime's `plan_params_entering`
                // plans it
                let holds = heading.max_angular_acceleration_rad_s2.is_finite()
                    && heading.keyframes.is_empty()
                    && !heading.free_heading
                    && heading.rotation_locks.is_empty()
                    && !leg_has_aim[0];
                let held = leg_crossings[0]
                    .iter()
                    .rev()
                    .find_map(|crossing| crossing.target.and_then(|target| target.heading_rad))
                    .unwrap_or(heading.start_heading_rad);
                if holds
                    && tempo_core::field::wrap_pi(held - live).abs() > std::f64::consts::PI / 60.0
                {
                    heading.keyframes.push(RotationKeyframe {
                        at_fraction: 1.0,
                        angle_rad: held,
                        max_turn_rate_rad_s: None,
                        max_turn_acceleration_rad_s2: None,
                    });
                }
                heading.start_heading_rad = live;
            }
            // unknown aim bearings and crossing-held rotations require a full
            // rotational envelope. Fixed keyframes use their bounded sweep.
            // neither envelope applies outside this planning group.
            let needs_rotation_circle = !differential
                && (leg_has_aim[group_start]
                    || (!heading.no_narrow_turns
                        && group_has_target
                        && (group_heading_stop || !heading.keyframes.is_empty())));
            // Corner nodes must clear the body used by this group, including
            // its extension. Later groups can have a different footprint.
            let robot_radius_m = footprint.as_ref().map_or(self.robot_radius_m, |body| {
                self.robot_radius_m.max(body.circumradius_m())
            });
            let mut config = ReplannerConfig {
                pack: Arc::clone(&self.pack),
                alliance,
                robot_radius_m,
                obstacle_margin_m,
                robot_footprint: if needs_rotation_circle {
                    None
                } else {
                    footprint.clone()
                },
                constraints: group_constraints,
                gains: FollowerGains::defaults(),
                heading,
                end_position: target_points[group_end],
                settings: ReplanSettings::default(),
                avoid_zone_mask,
                custom_obstacles: custom_obstacles.clone(),
                keep_in: leg_keep_in[group_start].clone(),
                // required targets stay in the core's crossing pipeline with
                // their straight segments and heading intervals. Other crossings
                // carry masks here and contribute plain anchors below.
                cross_order: group_crossings
                    .iter()
                    .flatten()
                    .map(|c| Crossing {
                        anchor: group_has_target,
                        ..*c
                    })
                    .collect(),
                terrain_cross_speed_mps: if group_crossings.iter().any(|c| !c.is_empty()) {
                    vec![f64::INFINITY; self.pack.terrain.len()]
                } else {
                    Vec::new()
                },
                follower_kind: if differential {
                    FollowerKind::Differential
                } else {
                    FollowerKind::Trajectory
                },
                track_m,
                curve_mode: if group_has_target {
                    leg_modes[group_start]
                } else {
                    SegmentMode::Smooth
                },
                via_points: Vec::new(),
                via_speed_caps: Vec::new(),
                leg_curve_modes: Vec::new(),
                // a waypoint's bias decides the tangent there; the start's
                // only where the route leaves it from rest. A junction the
                // robot drives through into or out of a straight leg has
                // that leg's direction on both sides, so neither side keeps
                // the bias there, as the runtime's
                boundary_tangents: [
                    bias_at(&bias_shares, group_start, BIAS_LEAVING).filter(|_| {
                        (group_start > 0 || group_constraints.start_velocity_mps <= 0.0)
                            && !(group_constraints.start_velocity_mps > 0.0
                                && straight_beside(group_start, BIAS_ARRIVING))
                    }),
                    bias_at(&bias_shares, group_end + 1, BIAS_ARRIVING)
                        .filter(|_| {
                            !(group_constraints.end_velocity_mps > 0.0
                                && straight_beside(group_end + 1, BIAS_LEAVING))
                        })
                        .or_else(|| {
                            shape
                                .exit_tangent
                                .filter(|_| last_group && group_constraints.end_velocity_mps > 0.0)
                        }),
                ],
                biased_boundaries: [false; 2],
                curve: Some(Vec::new()),
                follower_latency_s: 0.0,
            };
            let waypoints = [group_start, group_end + 1];
            for side in 0..2 {
                config.biased_boundaries[side] = config.boundary_tangents[side].is_some()
                    && !bias_clamped[waypoints[side]][plan_side(side)];
            }
            // assemble the group's must-pass points in leg order: each leg's
            // crossing anchors, then that leg's authored vias, then the target
            // itself (all but the group's last, which is the endpoint). Asking
            // the planner for the anchors rather than deriving them here is what
            // makes the drawn route the route the robot drives - including the
            // repair that moves an anchor off a wall.
            let cross_mask = segment_cross_mask(&self.pack, &config.cross_order);
            let mut cursor = group_from;
            let mut assembled: Vec<Point2d> = Vec::new();
            let mut authored_target_slots = Vec::new();
            // parallel to `assembled`, plus one trailing entry for the end
            // target: the curve style of the leg each point belongs to, and the
            // speed cap (only an authored target carries one; anchors and vias
            // never do).
            let mut assembled_modes: Vec<SegmentMode> = Vec::new();
            let mut assembled_caps: Vec<f64> = Vec::new();
            for index in group_start..=group_end {
                let target = target_points[index];
                let mode = leg_modes[index];
                // Automatic crossings retain best-effort fallback. Required
                // targets are handled by plan_route and cannot be dropped.
                if !group_has_target {
                    // as the runtime asks: toward the leg's target, knowing
                    // the vias the route goes through after the crossing
                    config.via_points.clone_from(&per_target_vias[index]);
                    if let Some(anchors) = Replanner::crossing_anchors_for_leg_cached(
                        &config,
                        cross_mask,
                        cursor,
                        target,
                        &leg_crossings[index],
                        Some(&self.cache),
                    ) {
                        for anchor in anchors {
                            assembled.push(anchor);
                            assembled_modes.push(mode);
                            assembled_caps.push(f64::INFINITY);
                        }
                    } else {
                        // the leg drives on without them, and says so as the
                        // runtime does
                        let mut leg = config.clone();
                        leg.end_position = target;
                        crossing_warnings.push(Replanner::dropped_crossing_warning(
                            &leg,
                            cursor,
                            &leg_crossings[index],
                            index + 1,
                        ));
                        crossing_warned[index] = true;
                        // the robot's plan holds the crossing until it is
                        // made, so it takes no shaped curve
                        config.curve = None;
                        // as on the robot, a terrain the leg does not cross
                        // stays an obstacle to it
                        config.cross_order.retain(|crossing| {
                            !leg_crossings[index]
                                .iter()
                                .any(|left| left.terrain_index == crossing.terrain_index)
                        });
                    }
                }
                for via in per_target_vias[index].iter().copied() {
                    assembled.push(via);
                    assembled_modes.push(mode);
                    assembled_caps.push(f64::INFINITY);
                }
                if index < group_end {
                    assembled.push(target);
                    assembled_modes.push(mode);
                    assembled_caps.push(leg_caps[index].min(leg_end_caps[index]));
                    if needs_waypoint_times {
                        authored_target_slots.push(assembled.len());
                    }
                } else {
                    assembled_modes.push(mode);
                    if needs_waypoint_times {
                        authored_target_slots.push(assembled.len() + 1);
                    }
                }
                cursor = target;
            }
            config.via_points = assembled;
            // An all-Smooth, uncapped group leaves both override lists empty.
            if assembled_modes.contains(&SegmentMode::Straight) {
                config.leg_curve_modes = assembled_modes;
            }
            if assembled_caps.iter().any(|c| c.is_finite()) {
                config.via_speed_caps = assembled_caps;
            }
            let routed_exit_speed = |config: &ReplannerConfig| {
                if last_group || group_heading_stop || leg_caps[group_end] == 0.0 {
                    return None;
                }
                let next = group_end + 1;
                let mut outgoing = config.clone();
                outgoing.boundary_tangents = [None; 2];
                outgoing.constraints = leg_constraints[next];
                outgoing.end_position = target_points[next];
                outgoing.via_points = per_target_vias[next].clone();
                outgoing.via_speed_caps.clear();
                outgoing.leg_curve_modes.clear();
                outgoing.curve_mode = leg_modes[next];
                outgoing.keep_in = leg_keep_in[next].clone();
                outgoing.cross_order = leg_crossings[next].clone();
                outgoing.heading = leg_headings[next].clone();
                outgoing.heading.start_heading_rad = config
                    .heading
                    .keyframes
                    .last()
                    .map_or(config.heading.start_heading_rad, |frame| frame.angle_rad);
                outgoing.robot_radius_m = leg_footprints[next]
                    .as_ref()
                    .map_or(self.robot_radius_m, |body| {
                        self.robot_radius_m.max(body.circumradius_m())
                    });
                outgoing.robot_footprint = if !differential
                    && (leg_has_aim[next]
                        || (!outgoing.heading.no_narrow_turns
                            && leg_crossings[next]
                                .iter()
                                .any(|crossing| crossing.target.is_some())
                            && (heading_stops[next] || !outgoing.heading.keyframes.is_empty())))
                {
                    None
                } else {
                    leg_footprints[next].clone()
                };
                Some(carried_speed(
                    group_end,
                    routed_junction_turn_scale(config, group_from, &outgoing, Some(&self.cache)),
                ))
            };
            if let Some(speed) = routed_exit_speed(&config) {
                group_exit_speed = speed;
                config.constraints.end_velocity_mps = group_exit_speed;
            }
            // the speed the robot flows into the first group at, along the
            // way it moves, and the velocity step the join may take
            let flowing = flowing.map(|entry| {
                let accel = leg_constraints[group_start..=group_end]
                    .iter()
                    .map(|limits| limits.max_acceleration_mps2)
                    .fold(f64::INFINITY, f64::min);
                let (cap, step_accel) = if shape.first_group_only {
                    // the next drive's first group, planned to rest at its
                    // end, stops within its chord (`negotiate_exit`)
                    let stops = (2.0
                        * config.constraints.max_acceleration_mps2
                        * tempo_core::geometry::distance(group_from, config.end_position))
                    .sqrt();
                    (
                        config.constraints.max_velocity_mps.min(stops),
                        shape
                            .join_accel_mps2
                            .unwrap_or(f64::INFINITY)
                            .min(config.constraints.max_acceleration_mps2),
                    )
                } else {
                    // never faster than the group can slow from to its end
                    // speed within the length of its legs (`entry_cap`)
                    let mut from = group_from;
                    let mut length = 0.0;
                    for &to in &target_points[group_start..=group_end] {
                        length += tempo_core::geometry::distance(from, to);
                        from = to;
                    }
                    let stops = (group_exit_speed * group_exit_speed
                        + 2.0 * accel.max(0.0) * length)
                        .sqrt();
                    (
                        leg_constraints[group_start].max_velocity_mps.min(stops),
                        leg_constraints[group_start].max_acceleration_mps2,
                    )
                };
                let speed = entry.velocity.magnitude();
                (
                    entry,
                    entry.velocity.scale(1.0 / speed),
                    speed.min(cap).max(0.0),
                    FLOW_STEP_LOOPS * tempo_core::replanner::NOMINAL_TICK_S * step_accel,
                )
            });
            if let Some((entry, _, speed, _)) = flowing {
                config.constraints.start_velocity_mps =
                    speed.min(config.constraints.max_velocity_mps);
                config.biased_boundaries[0] = false;
                if config.heading.max_angular_acceleration_rad_s2.is_finite() {
                    config.heading.initial_angular_velocity_rad_s =
                        tempo_core::replanner::within_angular_cap(
                            entry.omega_rad_s,
                            config.heading.max_angular_velocity_rad_s,
                        );
                }
            }
            if let Some(mecanum) = config.constraints.mecanum.as_mut() {
                // A reactive aim picks the heading while the robot drives.
                mecanum.reactive_heading = leg_has_aim[group_start..=group_end].contains(&true)
                    && !config.heading.face_travel;
            }
            let plan_group = |config: &ReplannerConfig| {
                if needs_waypoint_times {
                    Replanner::plan_route_cached_with_waypoints(
                        config,
                        group_from,
                        Some(&self.cache),
                    )
                } else {
                    Replanner::plan_route_cached(config, group_from, Some(&self.cache))
                        .map(|trajectory| (trajectory, Vec::new()))
                }
            };
            // a group whose path is clear once its headings are left out
            // says that its headings have no plan
            let no_route = |config: &ReplannerConfig| {
                let headings =
                    Replanner::headings_block_route(config, group_from, Some(&self.cache))
                        .then(|| config.heading.blocked_line(group_start + 1, group_end + 1))
                        .flatten();
                match headings {
                    Some(line) => format!("no route: {line}"),
                    None => format!(
                        "no route: legs {}-{} cannot be connected with this robot footprint; check target positions and obstacle clearance",
                        group_start + 1,
                        group_end + 1
                    ),
                }
            };
            if stop() {
                return Ok(None);
            }
            // the speed the first group left with, of the attempts below
            let mut departed = 0.0;
            let flowed = flowing.is_some();
            let first_try = match flowing {
                None => plan_group(&config),
                Some((_, way, speed, step)) => {
                    // a departure the next drive's plan cannot start at is
                    // tried at half the speed, up to four times, in a
                    // negotiation; a robot that flows in takes one plan
                    let attempts = if shape.first_group_only { 4 } else { 1 };
                    let mut speed = speed;
                    let mut found = None;
                    for attempted in 1..=attempts {
                        if speed.is_nan() || speed <= 1e-9 {
                            break;
                        }
                        let mut attempt = config.clone();
                        attempt.constraints.start_velocity_mps =
                            speed.min(attempt.constraints.max_velocity_mps);
                        let next = attempt
                            .via_points
                            .first()
                            .copied()
                            .unwrap_or(attempt.end_position);
                        let distance = tempo_core::geometry::distance(group_from, next);
                        let velocity = way.scale(speed);
                        attempt.boundary_tangents[0] = (leg_modes[group_start]
                            == SegmentMode::Smooth)
                            .then(|| way.scale(distance.min(1.0)));
                        let mut halted = false;
                        let plan = flow_onto(
                            &mut attempt,
                            velocity,
                            step,
                            |config| {
                                if halted || stop() {
                                    halted = true;
                                    return None;
                                }
                                let planned = plan_group(config);
                                if planned.is_some()
                                    || !shape.first_group_only
                                    || !config.biased_boundaries[1]
                                {
                                    return planned;
                                }
                                // the next drive's side of a negotiation plans
                                // as a leg's plan does (`plan_leg_with`): an end
                                // bias whose curve collides is shortened, then
                                // kept whole but clamped to the route chord,
                                // then left out
                                let mut probe = config.clone();
                                let whole = probe.boundary_tangents[1];
                                for _ in 0..BIAS_SHRINKS {
                                    probe.boundary_tangents[1] = probe.boundary_tangents[1]
                                        .map(|tangent| tangent.scale(BIAS_SHRINK_FACTOR));
                                    if halted || stop() {
                                        halted = true;
                                        return None;
                                    }
                                    if let Some(planned) = plan_group(&probe) {
                                        return Some(planned);
                                    }
                                }
                                for tangent in [whole, None] {
                                    probe.boundary_tangents[1] = tangent;
                                    probe.biased_boundaries[1] = false;
                                    if halted || stop() {
                                        halted = true;
                                        return None;
                                    }
                                    if let Some(planned) = plan_group(&probe) {
                                        return Some(planned);
                                    }
                                }
                                None
                            },
                            |(trajectory, _)| trajectory.sample(0.0).velocity,
                        );
                        if halted {
                            return Ok(None);
                        }
                        if plan.is_some() || attempted == attempts {
                            departed = speed;
                            config = attempt;
                            found = plan;
                            break;
                        }
                        speed *= 0.5;
                    }
                    // a departure none of whose speeds plans carries nothing
                    // (`negotiate_exit`)
                    if found.is_none() && shape.first_group_only {
                        return Ok(Some(PreviewPlan {
                            departure: vec![0.0],
                            ..PreviewPlan::empty()
                        }));
                    }
                    found
                }
            };
            // what the bias retries below change, for a leg that turns out to
            // fail on its crossing's points rather than on its bias
            let authored_boundaries = (config.boundary_tangents, config.biased_boundaries);
            let authored_biases =
                waypoints.map(|w| (bias_shares[w], bias_clamped[w], bias_reasons[w].clone()));
            let planned = match first_try {
                Some(planned) => Some(planned),
                // a bias whose curve collides is shortened, as the runtime
                // shortens it, then kept whole but clamped to the adjacent
                // route chord, and left out once neither clears, and the
                // group routes around without it. With a bias at each end,
                // the one whose leaving out alone lets the group plan is the
                // one that changes.
                None if config.boundary_tangents.iter().any(Option::is_some) => {
                    for (end, rejection) in tempo_core::replanner::take_bias_rejections() {
                        let reason = &mut bias_reasons[waypoints[end]][plan_side(end)];
                        if reason
                            .as_ref()
                            .is_none_or(|kept| rejection.rank() > kept.rank())
                        {
                            *reason = Some(rejection);
                        }
                    }
                    let sides: Vec<usize> = (0..2)
                        .filter(|&side| config.boundary_tangents[side].is_some())
                        .collect();
                    let culprits = if sides.len() == 2 {
                        let mut alone = Vec::new();
                        for &side in &sides {
                            let mut probe = config.clone();
                            probe.boundary_tangents[side] = None;
                            probe.biased_boundaries[side] = false;
                            if stop() {
                                return Ok(None);
                            }
                            if plan_group(&probe).is_some() {
                                alone.push(side);
                            }
                        }
                        if alone.len() == 1 {
                            alone
                        } else {
                            sides
                        }
                    } else {
                        sides
                    };
                    let whole = config.boundary_tangents;
                    let mut planned = None;
                    for _ in 0..BIAS_SHRINKS {
                        for &side in &culprits {
                            config.boundary_tangents[side] = config.boundary_tangents[side]
                                .map(|tangent| tangent.scale(BIAS_SHRINK_FACTOR));
                            bias_shares[waypoints[side]][plan_side(side)] *= BIAS_SHRINK_FACTOR;
                        }
                        if stop() {
                            return Ok(None);
                        }
                        planned = plan_group(&config);
                        if planned.is_some() {
                            break;
                        }
                    }
                    if planned.is_none() {
                        for &side in &culprits {
                            config.boundary_tangents[side] = whole[side];
                            config.biased_boundaries[side] = false;
                            bias_shares[waypoints[side]][plan_side(side)] = 1.0;
                            bias_clamped[waypoints[side]][plan_side(side)] = true;
                        }
                        if stop() {
                            return Ok(None);
                        }
                        planned = plan_group(&config);
                    }
                    if planned.is_none() {
                        for &side in &culprits {
                            // a bias no length of which clears is left out on
                            // both sides, as the runtime drops it
                            config.boundary_tangents[side] = None;
                            config.biased_boundaries[side] = false;
                            bias_shares[waypoints[side]] = [0.0; 2];
                            bias_clamped[waypoints[side]] = [false; 2];
                        }
                        if stop() {
                            return Ok(None);
                        }
                        planned = plan_group(&config);
                    }
                    planned
                }
                None => None,
            };
            // A group with no plan from the speed its junction carries is
            // entered from rest, as the runtime stops a junction whose plans
            // fail at its speed. The group before it then ends at rest
            // there and is planned again with the junctions.
            let planned = match planned {
                None if !flowed
                    && !group_configs.is_empty()
                    && config.constraints.start_velocity_mps > 0.0 =>
                {
                    if stop() {
                        return Ok(None);
                    }
                    config.constraints.start_velocity_mps = 0.0;
                    let rested = plan_group(&config);
                    if rested.is_some() {
                        let previous = group_configs.len() - 1;
                        group_configs[previous].constraints.end_velocity_mps = 0.0;
                        rested_after.push(previous);
                    }
                    rested
                }
                planned => planned,
            };
            // A leg whose crossing points hold the body but have no route
            // drives to its target without them, as the robot does, with its
            // terrain an obstacle again. A crossing's leg plans as a group of
            // its own, so the leg's authored vias are all that is left.
            let planned = match planned {
                None if !flowed
                    && !group_has_target
                    && group_end == group_start
                    && !leg_crossings[group_start].is_empty()
                    && !crossing_warned[group_start] =>
                {
                    if stop() {
                        return Ok(None);
                    }
                    let vias = &per_target_vias[group_start];
                    config.via_points.clone_from(vias);
                    config.via_speed_caps.clear();
                    if !config.leg_curve_modes.is_empty() {
                        config.leg_curve_modes = vec![leg_modes[group_start]; vias.len() + 1];
                    }
                    config.cross_order.clear();
                    config.curve = None;
                    if needs_waypoint_times {
                        authored_target_slots = vec![vias.len() + 1];
                    }
                    // the bias as authored, which the unreachable points may
                    // be all that kept from planning, and as the retries left
                    // it where it collides on the plain route too
                    let retried_boundaries = (config.boundary_tangents, config.biased_boundaries);
                    let retried_biases = waypoints
                        .map(|w| (bias_shares[w], bias_clamped[w], bias_reasons[w].clone()));
                    (config.boundary_tangents, config.biased_boundaries) = authored_boundaries;
                    let mut without = plan_group(&config);
                    if without.is_some() {
                        for (w, (share, clamped, reason)) in
                            waypoints.into_iter().zip(authored_biases)
                        {
                            bias_shares[w] = share;
                            bias_clamped[w] = clamped;
                            bias_reasons[w] = reason;
                        }
                    } else {
                        (config.boundary_tangents, config.biased_boundaries) = retried_boundaries;
                        for (w, (share, clamped, reason)) in
                            waypoints.into_iter().zip(retried_biases)
                        {
                            bias_shares[w] = share;
                            bias_clamped[w] = clamped;
                            bias_reasons[w] = reason;
                        }
                        if stop() {
                            return Ok(None);
                        }
                        without = plan_group(&config);
                    }
                    if without.is_some() {
                        crossing_warnings.push(Replanner::dropped_crossing_warning(
                            &config,
                            group_from,
                            &leg_crossings[group_start],
                            group_start + 1,
                        ));
                        crossing_warned[group_start] = true;
                    }
                    without
                }
                planned => planned,
            };
            let (traj, group_times) = planned.ok_or_else(|| no_route(&config))?;
            if shape.first_group_only {
                // the next drive's side of a negotiation reads only the speed
                // its first group leaves the join at
                return Ok(Some(PreviewPlan {
                    departure: vec![
                        traj.sample(0.0).velocity.magnitude().min(departed),
                        traj.duration_s(),
                    ],
                    ..PreviewPlan::empty()
                }));
            }
            if needs_waypoint_times {
                waypoint_times.extend(
                    authored_target_slots
                        .iter()
                        .map(|&slot| group_offset + group_times[slot]),
                );
            }
            let blend_cap = if group_start == 0
                || leg_has_aim[group_start..=group_end].contains(&true)
                || leg_has_aim[group_start - 1]
            {
                0.0
            } else {
                carried_speed(group_start - 1, Some(1.0))
            };
            let holds = if leg_has_aim[group_start] && !differential {
                crossing_holds(&config, group_from, &traj)
            } else {
                Vec::new()
            };
            let Ok(exit_heading) = preview_exit_heading(
                &traj,
                &config.constraints,
                &config.heading,
                &leg_keyframes[group_start],
                &holds,
                facing_work,
            ) else {
                return Ok(None);
            };
            group_crossing_holds.push(holds);
            group_configs.push(config);
            group_starts.push(group_from);
            group_blend_caps.push(blend_cap);
            group_first_legs.push(group_start);
            group_target_slots.push(authored_target_slots);
            group_waypoint_times.push(group_times);
            group_offset += traj.duration_s();
            group_heading = exit_heading;
            group_from = target_points[group_end];
            // a locked leg can end slower than its junction asked, as the
            // runtime's exit-speed reconciliation reads it
            group_entry_speed = if group_configs
                .last()
                .is_none_or(|config| config.heading.rotation_locks.is_empty())
            {
                group_exit_speed
            } else {
                group_exit_speed.min(traj.sample(traj.duration_s()).velocity.magnitude())
            };
            legs.push(traj);
            group_start = group_end + 1;
        }
        let boundary_signature = |config: &ReplannerConfig| {
            (
                config.constraints.start_velocity_mps,
                config.constraints.end_velocity_mps,
                config.boundary_tangents,
                config.curve.clone(),
            )
        };
        let headings_match = |a: &HeadingSpec, b: &HeadingSpec| {
            tempo_core::field::wrap_pi(a.start_heading_rad - b.start_heading_rad).abs() < 1e-9
                && a.keyframes.len() == b.keyframes.len()
                && a.keyframes.iter().zip(&b.keyframes).all(|(a, b)| {
                    tempo_core::field::wrap_pi(a.angle_rad - b.angle_rad).abs() < 1e-9
                })
        };
        let mut planned_boundaries: Vec<_> = group_configs.iter().map(boundary_signature).collect();
        // a group planned to a speed its junction no longer carries has no
        // plan for the end speed its config now names
        for &group in &rested_after {
            planned_boundaries[group].1 = f64::NAN;
        }
        // A changed junction changes the exit pose and heading carried into the next plan.
        for pass in 0..8 {
            let group_biases: Vec<_> = group_first_legs
                .iter()
                .zip(group_configs.iter())
                .map(|(&first, config)| {
                    if first == 0 {
                        [
                            None,
                            config.boundary_tangents[0].filter(|_| config.biased_boundaries[0]),
                        ]
                    } else {
                        [
                            bias_at(&bias_shares, first, BIAS_ARRIVING),
                            bias_at(&bias_shares, first, BIAS_LEAVING),
                        ]
                    }
                })
                .collect();
            let Some(mut prepared) = prepare_junction_plans_until(
                &mut group_configs,
                &group_starts,
                &group_blend_caps,
                &group_biases,
                Some(&self.cache),
                &mut *stop,
            ) else {
                return Ok(None);
            };
            for (group, (shares, clamped)) in prepared
                .bias_shares
                .iter()
                .zip(&prepared.bias_clamped)
                .enumerate()
            {
                let waypoint = group_first_legs[group];
                for side in [BIAS_ARRIVING, BIAS_LEAVING] {
                    if group_biases[group][side].is_none() {
                        continue;
                    }
                    if shares[side] < 1.0 || clamped[side] {
                        if let Some(reason) = &prepared.bias_reasons[group][side] {
                            let kept = &mut bias_reasons[waypoint][side];
                            if kept.as_ref().is_none_or(|kept| reason.rank() > kept.rank()) {
                                *kept = Some(reason.clone());
                            }
                        }
                    }
                    bias_shares[waypoint][side] *= shares[side];
                    if shares[side] <= 0.0 {
                        bias_clamped[waypoint][side] = false;
                    } else if clamped[side] {
                        bias_clamped[waypoint][side] = true;
                    }
                }
            }
            for (cap, blend) in group_blend_caps.iter_mut().zip(&prepared.blends) {
                if let Some(blend) = blend {
                    *cap = cap.min(blend.speed_mps);
                }
            }
            let mut headings_changed = false;
            let mut group_headings: Vec<_> = group_configs
                .iter()
                .map(|config| config.heading.clone())
                .collect();
            let group_constraints: Vec<_> = group_configs
                .iter()
                .map(|config| config.constraints)
                .collect();
            for (index, config) in group_configs.iter_mut().enumerate() {
                let previous_heading = config.heading.clone();
                if index > 0 {
                    let previous = index - 1;
                    let Ok(heading) = preview_exit_heading(
                        &legs[previous],
                        &group_constraints[previous],
                        &group_headings[previous],
                        &leg_keyframes[group_first_legs[previous]],
                        &group_crossing_holds[previous],
                        facing_work,
                    ) else {
                        return Ok(None);
                    };
                    config.heading.start_heading_rad = heading;
                }
                if planned_boundaries[index] == boundary_signature(config)
                    && headings_match(&previous_heading, &config.heading)
                {
                    continue;
                }
                let plan = |config: &ReplannerConfig| {
                    Replanner::plan_route_cached_with_waypoints(
                        config,
                        group_starts[index],
                        Some(&self.cache),
                    )
                    .ok_or_else(|| {
                        format!(
                            "no route: cannot preserve the smooth join at group {}",
                            index + 1
                        )
                    })
                };
                // A changed entry heading changes the footprint sweep and rotation profile.
                #[cfg(test)]
                let had_prepared = prepared.plans[index].is_some();
                let retained = (previous_heading.start_heading_rad.to_bits()
                    == config.heading.start_heading_rad.to_bits())
                .then(|| prepared.plans[index].take())
                .flatten();
                #[cfg(test)]
                let retained = JUNCTION_PLAN_REUSE.with(|state| {
                    let (enabled, count, invalidated) = state.get();
                    if enabled {
                        state.set((
                            enabled,
                            count + usize::from(retained.is_some()),
                            invalidated + usize::from(had_prepared && retained.is_none()),
                        ));
                        retained
                    } else {
                        None
                    }
                });
                let (trajectory, times) = match retained {
                    Some(plan) => plan,
                    None => {
                        if stop() {
                            return Ok(None);
                        }
                        plan(config)?
                    }
                };
                headings_changed |= !headings_match(&previous_heading, &config.heading);
                group_headings[index] = config.heading.clone();
                legs[index] = trajectory;
                if !group_crossing_holds[index].is_empty() {
                    group_crossing_holds[index] =
                        crossing_holds(config, group_starts[index], &legs[index]);
                }
                group_waypoint_times[index] = times;
                planned_boundaries[index] = boundary_signature(config);
            }
            if !headings_changed {
                break;
            }
            if pass == 7 {
                return Err("no route: point-facing junction clearance did not settle".to_owned());
            }
        }
        if needs_waypoint_times {
            waypoint_times.truncate(1);
            let mut offset = 0.0;
            for (index, trajectory) in legs.iter().enumerate() {
                waypoint_times.extend(
                    group_target_slots[index]
                        .iter()
                        .map(|&slot| offset + group_waypoint_times[index][slot]),
                );
                offset += trajectory.duration_s();
            }
        }
        // the stops a robot makes to turn to a targeted crossing's heading
        // before the terrain, on the timeline's clock, each with the plan
        // time from which the robot keeps that heading until the plan turns
        // to it (the hold heading the runtime commands after it)
        let mut holds: Vec<(f64, AlignmentHold, f64)> = Vec::new();
        // a mecanum preview with a reactive aim or a locked aim drives the
        // core's drive itself ([`ReactivePreview`]), which holds as it does
        let reactive = mecanum.is_some()
            && (routed_keyframes.iter().any(|frame| frame.reactive)
                || group_configs.iter().enumerate().any(|(index, config)| {
                    !config.heading.rotation_locks.is_empty()
                        && leg_keyframes[group_first_legs[index]]
                            .iter()
                            .any(|frame| frame.angle.is_err())
                }));
        let mut group_offset_s = 0.0;
        let mut held_groups = 0;
        for (config, trajectory) in group_configs.iter().zip(&legs) {
            let targeted = config.cross_order.iter().any(|crossing| {
                crossing
                    .target
                    .is_some_and(|target| target.heading_rad.is_some())
            });
            if targeted && !reactive && !shape.without_holds {
                if facing_work.holds.len() == held_groups {
                    let sim = facing_work
                        .hold_sim
                        .get_or_insert_with(|| HoldSim::new(config, trajectory));
                    loop {
                        // every step runs at least one loop, so a step of
                        // any budget makes progress
                        if facing_work.remaining == 0 {
                            facing_work.stopped = true;
                            return Ok(None);
                        }
                        facing_work.remaining =
                            facing_work.remaining.saturating_sub(HOLD_LOOP_WORK);
                        facing_work.evaluations += HOLD_LOOP_WORK;
                        if sim.step() {
                            break;
                        }
                    }
                    let found = std::mem::take(&mut sim.holds);
                    facing_work.hold_sim = None;
                    facing_work.holds.push(found);
                }
                for hold in &facing_work.holds[held_groups] {
                    let mut reach = hold.at_s;
                    while reach < trajectory.duration_s()
                        && tempo_core::field::wrap_pi(
                            trajectory.sample(reach).target_heading_rad - hold.heading_rad,
                        )
                        .abs()
                            > 1e-3
                    {
                        reach += 0.005;
                    }
                    holds.push((
                        group_offset_s + hold.at_s,
                        AlignmentHold {
                            at_s: hold.at_s,
                            headings: hold.headings.clone(),
                            heading_rad: hold.heading_rad,
                        },
                        group_offset_s + reach,
                    ));
                }
                held_groups += 1;
            }
            group_offset_s += trajectory.duration_s();
        }
        if needs_waypoint_times {
            for time in waypoint_times.iter_mut().skip(1) {
                let held: f64 = holds
                    .iter()
                    .filter(|(at, _, _)| *at < *time)
                    .map(|(_, hold, _)| hold.duration_s())
                    .sum();
                *time += held;
            }
        }
        let mut warnings: Vec<String> = legs
            .iter()
            .zip(&group_first_legs)
            .filter_map(|(plan, leg)| {
                plan.narrow_turn_warning()
                    .map(|warning| warning.message(leg + 1))
            })
            .collect();
        warnings.extend(crossing_warnings);
        // a plan that found no route through points it was given drives on
        // without them
        for (group, plan) in legs.iter().enumerate() {
            let first = group_first_legs[group];
            let end = group_first_legs
                .get(group + 1)
                .copied()
                .unwrap_or(target_points.len());
            if !plan.left_out_crossings() || crossing_warned[first..end].contains(&true) {
                continue;
            }
            let Some(leg) = (first..end).find(|&leg| !leg_crossings[leg].is_empty()) else {
                continue;
            };
            let ids: Vec<&str> = leg_crossings[first..end]
                .iter()
                .flatten()
                .map(|crossing| {
                    self.pack
                        .terrain
                        .get(crossing.terrain_index as usize)
                        .map_or("unknown", |terrain| terrain.obstacle.id.as_str())
                })
                .collect();
            warnings.push(tempo_core::traversal::notice::dropped_in_preview(
                leg + 1,
                &ids,
                None,
            ));
        }
        warnings.extend(lock_warnings);
        if let Some(leg) = unreleased {
            warnings.push(rotation_locks::LockWarning::NeverReleased.message(leg + 1));
        }
        // by waypoint, the sides of its bias a leg takes: the start only the
        // leaving one, the last waypoint only the arriving one
        let waypoint_count = bias_shares.len();
        let applies = |waypoint: usize, side: usize| {
            if side == BIAS_ARRIVING {
                waypoint > 0
            } else {
                waypoint + 1 < waypoint_count
            }
        };
        let authored_bias = |waypoint: usize| {
            if waypoint == 0 {
                start_bias
            } else {
                leg_biases[waypoint - 1]
            }
        };
        warnings.extend((0..waypoint_count).filter_map(|waypoint| {
            authored_bias(waypoint)?;
            let sides: Vec<usize> = [BIAS_ARRIVING, BIAS_LEAVING]
                .into_iter()
                .filter(|&side| applies(waypoint, side))
                .collect();
            if sides.iter().all(|&side| bias_shares[waypoint][side] <= 0.0) {
                Some(bias_collision_warning(waypoint, false))
            } else if sides
                .iter()
                .any(|&side| bias_shares[waypoint][side] < 1.0 || bias_clamped[waypoint][side])
            {
                Some(bias_shortened_warning(waypoint))
            } else {
                None
            }
        }));
        // by waypoint, the plan on each side of it: the one arriving and the
        // one leaving, as (group, end)
        let side_plan = |waypoint: usize, side: usize| -> Option<(usize, usize)> {
            let leaving = group_first_legs.iter().position(|&first| first == waypoint);
            if side == BIAS_LEAVING {
                leaving.map(|group| (group, 0))
            } else {
                leaving
                    .map_or(
                        (waypoint == target_points.len()).then(|| group_configs.len() - 1),
                        |group| group.checked_sub(1),
                    )
                    .map(|group| (group, 1))
            }
        };
        // by waypoint and side, the reach the leg there planned with. A
        // clamped bias keeps at most the chord to the route point beside it
        // on that side as its tangent.
        let side_reaches: Vec<[f64; 2]> = (0..waypoint_count)
            .map(|waypoint| {
                [BIAS_ARRIVING, BIAS_LEAVING].map(|side| {
                    let Some(bias) = authored_bias(waypoint).filter(|_| applies(waypoint, side))
                    else {
                        return f64::NAN;
                    };
                    let reach =
                        bias.magnitude() / BIAS_TANGENT_PER_REACH * bias_shares[waypoint][side];
                    if !bias_clamped[waypoint][side] {
                        return reach;
                    }
                    let chord = side_plan(waypoint, side)
                        .and_then(|(group, end)| {
                            boundary_route_chord(
                                &group_configs[group],
                                group_starts[group],
                                end,
                                Some(&self.cache),
                            )
                        })
                        .unwrap_or(f64::INFINITY);
                    reach.min(chord / BIAS_TANGENT_PER_REACH)
                })
            })
            .collect();
        // by waypoint and side, whether the plan kept the whole bias there
        // (or there is none): a clamp that cut nothing keeps it whole
        let kept_whole: Vec<[bool; 2]> = (0..waypoint_count)
            .map(|waypoint| {
                let asked = authored_bias(waypoint)
                    .map_or(f64::NAN, |bias| bias.magnitude() / BIAS_TANGENT_PER_REACH);
                side_reaches[waypoint].map(|reach| reach.is_nan() || reach >= asked - 1e-12)
            })
            .collect();
        // a plan answered from the plan cache records no reason: a fresh fit
        // of the leg on that side with the whole bias names it
        for waypoint in 0..waypoint_count {
            for side in [BIAS_ARRIVING, BIAS_LEAVING] {
                if kept_whole[waypoint][side] || bias_reasons[waypoint][side].is_some() {
                    continue;
                }
                let (Some(bias), Some((group, end))) =
                    (authored_bias(waypoint), side_plan(waypoint, side))
                else {
                    continue;
                };
                let mut probe = group_configs[group].clone();
                probe.boundary_tangents[end] = Some(bias);
                probe.biased_boundaries[end] = true;
                let _ = tempo_core::replanner::take_bias_rejections();
                let _ = Replanner::plan_route(&probe, group_starts[group]);
                bias_reasons[waypoint][side] = tempo_core::replanner::take_bias_rejections()
                    .into_iter()
                    .filter(|(at, _)| *at == end)
                    .map(|(_, rejection)| rejection)
                    .max_by_key(|rejection| rejection.rank());
            }
        }
        let words =
            |waypoint: usize, side: usize| -> String {
                match &bias_reasons[waypoint][side] {
                    _ if kept_whole[waypoint][side] => String::new(),
                    // the editor's own avoid regions carry generated ids
                    Some(tempo_core::replanner::BiasRejection::Collision {
                        obstacle: Some(id),
                    }) if id.starts_with("preview-avoid-") => "would hit an avoid zone".to_owned(),
                    reason => bias_rejection_words(reason.as_ref()),
                }
            };
        // by waypoint, the shorter side's reach and its reason, for a reader
        // that shows one value a waypoint
        let shorter_side = |waypoint: usize| -> usize {
            let [arriving, leaving] = side_reaches[waypoint];
            if leaving.is_nan() || (!arriving.is_nan() && arriving < leaving) {
                BIAS_ARRIVING
            } else {
                BIAS_LEAVING
            }
        };
        let bias_reaches: Vec<f64> = (0..waypoint_count)
            .map(|waypoint| side_reaches[waypoint][shorter_side(waypoint)])
            .collect();
        let bias_side_reaches: Vec<f64> = side_reaches.iter().flatten().copied().collect();
        let bias_side_reasons: Vec<String> = (0..waypoint_count)
            .flat_map(|waypoint| {
                [
                    words(waypoint, BIAS_ARRIVING),
                    words(waypoint, BIAS_LEAVING),
                ]
            })
            .collect();
        let bias_reasons: Vec<String> = (0..waypoint_count)
            .map(|waypoint| words(waypoint, shorter_side(waypoint)))
            .collect();
        let timeline = PreviewTimeline::new(legs);
        let duration = timeline.duration_s();
        // where the last plan hands the robot to the drive after it, with
        // the heading the output shows there
        let exit_at = |heading: f64| -> Vec<f64> {
            let (Some(last), Some(config)) = (timeline.legs.last(), group_configs.last()) else {
                return Vec::new();
            };
            if !shape.report_exit {
                return Vec::new();
            }
            let end = last.sample(last.duration_s());
            let omega = if config.heading.max_angular_acceleration_rad_s2.is_finite() {
                last.angular_velocity_at(last.duration_s())
            } else {
                0.0
            };
            vec![
                end.position.x_m,
                end.position.y_m,
                heading,
                end.velocity.dx_m,
                end.velocity.dy_m,
                if omega.is_finite() { omega } else { 0.0 },
            ]
        };

        if reactive {
            let work = facing_work
                .reactive
                .get_or_insert_with(|| ReactivePreview::new(&timeline, &leg_tolerances));
            while work.group < group_configs.len() {
                if facing_work.remaining == 0 {
                    facing_work.stopped = true;
                    return Ok(None);
                }
                facing_work.remaining -= 1;
                facing_work.evaluations += 1;
                work.step(
                    &timeline,
                    &group_configs,
                    &group_first_legs,
                    &leg_keyframes,
                    &group_target_slots,
                    &group_waypoint_times,
                )?;
            }
            let output = work.resample(samples.max(2));
            return Ok(Some(PreviewPlan {
                exit: exit_at(output[output.len() - 2]),
                departure: Vec::new(),
                warnings,
                bias_reaches,
                bias_reasons,
                bias_side_reaches,
                bias_side_reasons,
                samples: output,
                waypoint_headings: if capture_waypoints {
                    work.headings.clone()
                } else {
                    Vec::new()
                },
                waypoint_times: if capture_waypoints {
                    work.times.clone()
                } else {
                    Vec::new()
                },
            }));
        }

        // Reactive aims read the ideal planned position through the runtime's evaluator.
        let mut facing: Vec<_> = group_configs
            .iter()
            .enumerate()
            .map(|(index, config)| {
                PreviewFacing::locked(
                    &leg_keyframes[group_first_legs[index]],
                    config.heading.face_travel,
                    config.heading.max_angular_velocity_rad_s,
                    &config.heading.rotation_locks,
                )
                .crossing(&group_crossing_holds[index], &config.heading)
                .bounded_by(&config.constraints)
            })
            .collect();
        for (group, (state, next_tick)) in
            facing.iter_mut().zip(facing_work.sample_states.drain(..))
        {
            group.state = state;
            group.next_tick = next_tick;
        }
        let n = samples.max(2);
        let stride = preview_stride();
        if facing_work.samples.is_empty() {
            facing_work.samples.reserve(n * stride);
        }
        let total = duration
            + holds
                .iter()
                .map(|(_, hold, _)| hold.duration_s())
                .sum::<f64>();
        for i in facing_work.samples.len() / stride..n {
            let shown = total * (i as f64) / ((n - 1) as f64);
            // the plan time the robot stands at, and the heading of the loop
            // it holds at where it holds
            let mut t = shown;
            let mut held = None;
            for (at, hold, _) in &holds {
                if t < *at {
                    break;
                }
                if t < at + hold.duration_s() {
                    let loops = ((t - at) / tempo_core::replanner::NOMINAL_TICK_S) as usize;
                    held = Some(hold.headings[loops.min(hold.headings.len() - 1)]);
                    t = *at;
                    break;
                }
                t -= hold.duration_s();
            }
            let st = timeline.sample(t);
            let group = timeline.index(t);
            let Ok(heading) = facing_work.sample_fresh(
                &mut facing[group],
                &timeline.legs[group],
                t - timeline.offsets_s[group],
            ) else {
                facing_work.sample_states.extend(
                    facing
                        .into_iter()
                        .map(|group| (group.state, group.next_tick)),
                );
                return Ok(None);
            };
            let heading = heading.unwrap_or(st.target_heading_rad);
            let heading = held.unwrap_or_else(|| {
                holds
                    .iter()
                    .rev()
                    .find(|(at, _, reach)| *at <= t && t < *reach)
                    .map_or(heading, |(_, hold, _)| hold.heading_rad)
            });
            facing_work.samples.extend_from_slice(&[
                shown,
                st.position.x_m,
                st.position.y_m,
                heading,
                if held.is_some() {
                    0.0
                } else {
                    st.velocity.magnitude()
                },
            ]);
        }
        let mut waypoint_headings = Vec::new();
        if capture_waypoints {
            waypoint_headings.push(start_heading_rad);
            for (group, trajectory) in timeline.legs.iter().enumerate() {
                let config = &group_configs[group];
                let mut incoming = PreviewFacing::locked(
                    &leg_keyframes[group_first_legs[group]],
                    config.heading.face_travel,
                    config.heading.max_angular_velocity_rad_s,
                    &config.heading.rotation_locks,
                )
                .crossing(&group_crossing_holds[group], &config.heading)
                .bounded_by(&config.constraints);
                for &slot in &group_target_slots[group] {
                    let time = group_waypoint_times[group][slot];
                    let Ok(heading) = facing_work.sample(&mut incoming, trajectory, time) else {
                        return Ok(None);
                    };
                    waypoint_headings.push(
                        heading.unwrap_or_else(|| trajectory.sample(time).target_heading_rad),
                    );
                }
            }
        }
        let out = std::mem::take(&mut facing_work.samples);
        Ok(Some(PreviewPlan {
            exit: exit_at(out[out.len() - 2]),
            departure: Vec::new(),
            warnings,
            bias_reaches,
            bias_reasons,
            bias_side_reaches,
            bias_side_reasons,
            samples: out,
            waypoint_headings,
            waypoint_times: if capture_waypoints {
                waypoint_times
            } else {
                Vec::new()
            },
        }))
    }

    fn plan_preview_routed_with_waypoints_checked(
        &self,
        request_json: &str,
    ) -> Result<PreviewPlan, String> {
        self.plan_preview_routed_whole(request_json, true)
    }
}

#[wasm_bindgen]
impl PackHandle {
    /// wasm-bindgen-facing constructor; see [`PackHandle::build`] for the
    /// actual (native-testable) validation + bake logic this wraps.
    #[wasm_bindgen(constructor)]
    pub fn new(pack_toml: &str, robot_radius_m: f64) -> Result<PackHandle, JsValue> {
        Self::build(pack_toml, robot_radius_m).map_err(|e| JsValue::from_str(&e))
    }

    /// the pack's field-overlay summary: the exact JSON string
    /// [`parse_pack`] returns for the same TOML
    /// (`{length, width, fieldCenter, symmetry, shapes}`), so loading a pack
    /// through a `PackHandle` subsumes the editor's separate `parse_pack`
    /// call.
    pub fn overlay_json(&self) -> String {
        self.overlay_json.clone()
    }
}

/// plan an obstacle-aware preview trajectory through the given
/// ordered targets, using the same pack-aware pipeline the robot runs
/// ([`Replanner::plan_route_cached`]: per-leg visibility-graph pathfinding
/// against `handle`'s baked field, one spline + one velocity profile over
/// each group of legs the runtime plans as one), and return it densely
/// sampled for the editor. The request supplies ordered targets; the planner
/// determines obstacle-avoiding geometry between them.
///
/// stops and terrain crossings use the runtime's `legs_share_one_plan` rule.
/// keep-in restrictions, changes in limits, footprint or heading spec, and explicit
/// `break_before` boundaries also separate planning groups.
/// each leg retains its curve style within a group. The legs before a boundary are
/// one plan, the legs after it a fresh plan from that target, and the output
/// lays the plans end to end on one time axis. A stop boundary is met at
/// rest; a flow-through boundary carries the target's cap (the route's
/// `max_velocity_mps` when it has none) scaled by the routed boundary turn,
/// as the runtime does. Explicit crossings retain their authored turn. Any other cap is a via
/// cap inside a merged group.
///
/// with a `footprint`, planning uses the larger of the handle's
/// `robot_radius_m` and the footprint's circumradius, the radius the host
/// derives from the same footprint; the graph's nodes stand one radius off
/// every obstacle, so a radius smaller than the body would leave every detour
/// unroutable.
///
/// Output: `samples` (default 200) points, each 5 f64s (see
/// [`preview_stride`]), evenly spaced in time:
/// `[t_s, x_m, y_m, heading_rad, speed_mps]`, the same flat encoding
/// `plan_preview` returns, so the JS decoder is shared.
///
/// `request_json` schema (unknown fields are rejected; `?` marks optional):
/// `max_angular_velocity_rad_s` and `max_angular_acceleration_rad_s2` optionally
/// constrain holonomic rotation and the common trajectory timeline. Omitted or
/// zero values leave that bound unset. Differential heading follows travel.
///
/// ```json
/// {
///   "alliance": 0,                       // 0 Blue, 1 Red, 2 Neutral
///   "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
///                                        // start.bias? = [dx, dy]: the way the first leg
///                                        // leaves the start from rest, as a target's bias
///   "targets": [                         // ordered; robot visits each in turn
///     {"x": 8.0, "y": 6.0, "vias": [[5.0, 5.0]], "keep_in": {"kind": "zone", "id": "driveArea"}},
///                                        // vias? = interior anchors; keep_in? constrains this leg
///     {"x": 15.0, "y": 4.0, "cross": ["bump", {"id": "ramp", "allowance_m": 0.2}]},
///     {"x": 15.0, "y": 8.0, "straight": true, "speed_cap_mps": 0.0}
///                                          // straight? = chord polyline for this leg
///                                          // (Composer .curve(STRAIGHT)); speed_cap_mps? =
///                                          // speed carried through this target, 0 = stop
///                                          // there (Arrival.STOP / Arrival.through(f));
///                                          // a stop, cross, or extension change
///                                          // ends a planning group (see above)
///   ],                                   // cross? = terrain this leg drives through,
///                                        // in order; allowance_m? goes deeper than a
///                                        // minimal clip. Automatic crossings may fall
///                                        // back; required targets fail if unreachable.
///                                        // bias? = [dx, dy] on any target: direction
///                                        // times reach, meters. The curve passes the
///                                        // target that way, each cubic beside it with
///                                        // its control point one reach off the target.
///                                        // It ends a planning group; a bias whose curve
///                                        // collides is halved, up to four times, and
///                                        // left out where none clears, each with a
///                                        // warning
///   "constraints": {"max_velocity_mps": 4.0, "max_acceleration_mps2": 3.0,
///                   "max_centripetal_mps2": 3.0,
///                   "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},  // both ?, default 0
///   "drivetrain": 0,                     // ? 0 swerve (default) | 1 differential
///   "track_m": 0.6,                      // ? tank track width, used when drivetrain = 1
///   "mecanum": {"strafe_efficiency": 0.8, "turn_radius_m": 0.55},
///                                        // ? mecanum wheel limits, drivetrain 0: strafe
///                                        // efficiency in (0, 1]; turn radius the largest
///                                        // |x| + |y| wheel offset, default 0
///   "footprint": {                      // ? bumper outline in the robot frame, meters
///     "vertices": [[-0.4,-0.4],[0.4,-0.4],[0.4,0.4],[-0.4,0.4]],
///     "extension": {"front_m": 0.1}      // ? default for every leg; omitted sides = 0
///   },
///   "avoid_regions": [{"kind": "circle", "cx": 6, "cy": 4, "r": 1}], // ? whole-path obstacles
///   "enable_zones": ["protected"],       // ? enable named pack avoid zones
///   "disable_zones": [],                // ? disable named pack avoid zones
///   "samples": 200,                      // ? output sample count
///   "keyframes": [                       // ? swerve rotation, plan_preview kf_* semantics:
///     {"seg": 1, "at": 0.5, "angle": 1.57, "turn_rate": 3.0},  // seg = 1-based target ordinal
///     {"seg": 2, "at": 0.0, "aim": [8.2, 4.1]},                // aim => face that field point
///     {"seg": 3, "at": 0.2, "until": 0.6, "aim": [8.2, 4.1]}   // ? until ends an aim's window
///   ]
/// }
/// ```
///
/// a required crossing uses `{"id":"bump","target":{"xM":9.5,"yM":3.5}}`.
/// `target.headingRad` optionally requires a robot heading before entry;
/// omitting it holds the entry heading. The target is a position, independent
/// of robot facing. A point aim on a target leg yields to the crossing as on the
/// robot: from where the robot meets the crossing's line until its body clears
/// the terrain the heading holds, and a `headingRad` keeps the plan's heading
/// until then.
/// On mecanum, fixed point aims are planned heading profiles. `reactive: true`
/// resolves a point on the ideal simulated pose and runs the native follower's
/// uniform wheel desaturation; it represents a live or currently active condition aim.
/// An aim activates once the plan has covered `at` of its leg's path distance,
/// then faces the point continuously using the core runtime's evaluator on a
/// 20 ms ideal-pose loop. An aim with `until` retires there and the leg's
/// planned heading resumes; `until` must follow `at`, at most 1.
/// Fixed-angle keyframes retain their timed heading profiles.
/// a target's `extension` overrides `footprint.extension` for that leg only.
/// it accepts non-negative `front_m`, `back_m`, `left_m`, and `right_m` dimensions;
/// missing sides default to zero. `null` retracts the extension for that leg.
/// per-target extensions require `footprint.vertices`.
/// `break_before: true` starts a separate plan at the previous target without
/// imposing a stop. Hosts set it at command and completion-condition boundaries.
/// `entry: {"velocity": [vx, vy], "omega"?, "heading"?}` has the robot flow in
/// from the drive before, moving at that field-frame velocity and turn rate at
/// `start`: the first plan leaves along it, no faster than the first group can
/// slow from over its legs, or turns onto its own way within the join's velocity
/// step, as the runtime's `flow_in` plans it. `flow_out: {"cap_mps", "next"}`
/// has the route end moving into the drive whose request is `next`, at the
/// speed both plans reach below the join's turn cap (`route_join_query`), as
/// the runtime's `flow_into` negotiates it; the plan's `take_exit` then says
/// where it hands the robot over.
/// a target's `constraints` overrides `max_velocity_mps`, `max_acceleration_mps2`,
/// and `max_centripetal_mps2` for that leg. Omitted values inherit the route limits;
/// provided values must be finite and positive. `end_velocity_mps` is non-negative;
/// a positive value caps carried speed, and zero leaves internal carry automatic.
/// Angular velocity and acceleration fields also inherit the route constraints;
/// zero uses the robot limit. Positive values must be finite and are capped by
/// the corresponding top-level robot limit. These fields apply to swerve only.
/// Limit changes split planning groups while keeping both sides of a junction bounded.
/// heading keyframes belong to their leg; empty legs hold their entry heading.
/// only identical fixed-heading specifications can share a planning group.
///
/// errors (surfaced to JS as exceptions) on malformed requests and on
/// unroutable legs (no path exists between consecutive targets).
#[wasm_bindgen]
pub fn plan_preview_routed(handle: &PackHandle, request_json: &str) -> Result<Vec<f64>, JsValue> {
    handle
        .plan_preview_routed_checked(request_json)
        .map_err(|e| JsValue::from_str(&e))
}

/// plan a routed preview with times for the start and authored targets.
#[wasm_bindgen]
pub fn plan_preview_routed_with_waypoints(
    handle: &PackHandle,
    request_json: &str,
) -> Result<PreviewPlan, JsValue> {
    handle
        .plan_preview_routed_with_waypoints_checked(request_json)
        .map_err(|error| JsValue::from_str(&error))
}

/// How a Setlist route joins the drive step after it, by the rule the
/// runtime applies to the authored routes as it asks a route to end moving
/// (`AutoRuntime::flow_into`) and the bindings apply to the live pose as the
/// next route starts (`tempo_core::route_join`). The editor reads it to show
/// the connecting drives the robot drives and to plan the joins it flows
/// through (a routed request's `flow_out` and `entry`).
///
/// Request, every point in one frame (`?` marks optional):
///
/// ```json
/// {
///   "end": [x, y],            // the route's last target
///   "before": [x, y],         // where it arrives from: its last waypoint's bias
///                             // reached back, else the waypoint before, else its start
///   "endHeading": 1.2,        // the heading it ends on; null where that is dynamic
///   "start": [x, y, heading], // the next route's start
///   "nextStartFree": false,   // the next route's first waypoint names no heading
///   "after": [x, y],          // where the next route leaves for: its start bias's
///                             // tip, else its first target
///   "fraction": 1.0,          // the through share at the last waypoint; 0 stops
///   "tolerance": [0.05, 0.0524], // the arrival tolerance of the route's last leg
///   "differential": false,
///   "reachM": 0.25,           // the last leg's moving handover distance
///   "topMps": [4.5, 4.5, 4.5],// the last leg's, the next route's first leg's and a
///                             // drive to its start's top speeds
///   "endVelocityMps": 0.0,    // ? the last leg's own end speed, 0 for none
///   "accelMps2": 3.0,         // the last leg's acceleration limit
///   "stops": false,           // ? the route ends at rest whatever the geometry: a
///                             // hook or hand-off at its end, a stayWithin on the next
///                             // route's first leg
///   "lastLeg": {...},         // ? the route's last leg and the next route's first, as
///   "nextFirstLeg": {...}     // ? `leg_holds_crossing_heading` reads them: a leg that
///                             // holds a crossing's heading ends the join at rest
/// }
/// ```
///
/// Answer: `{"flows", "joins", "connect", "capMps", "connectAtRest"}`.
/// `flows`: the route ends moving; `joins`: into the next route itself rather
/// than into a drive to its start; `connect`: a drive to the next route's start
/// runs before it; `capMps`: the speed the join carries before the plans on
/// both sides lower it, 0 where the route ends at rest; `connectAtRest`: the
/// binding's join test drives to the start where the route ends at rest after
/// all, as one whose negotiated exit falls to rest does.
#[wasm_bindgen]
pub fn route_join_query(request_json: &str) -> Result<String, JsValue> {
    route_join_query_checked(request_json).map_err(|error| JsValue::from_str(&error))
}

/// [`route_join_query`] with its error as a string, for a native caller.
pub fn route_join_query_checked(request_json: &str) -> Result<String, String> {
    use tempo_core::field::Pose2d;
    use tempo_core::route_join::{
        compares_heading, heading_off, needs_connector, translation_offset, JoinFlow,
    };
    let request: Value = serde_json::from_str(request_json)
        .map_err(|e| format!("invalid route join request JSON: {e}"))?;
    let object = json_object(&request, "route join request")?;
    const ALLOWED: [&str; 16] = [
        "lastLeg",
        "nextFirstLeg",
        "end",
        "before",
        "endHeading",
        "start",
        "nextStartFree",
        "after",
        "fraction",
        "tolerance",
        "differential",
        "reachM",
        "topMps",
        "endVelocityMps",
        "accelMps2",
        "stops",
    ];
    for key in object.keys() {
        if !ALLOWED.contains(&key.as_str()) {
            return Err(format!("route join request has unknown field {key}"));
        }
    }
    let numbers = |key: &str, count: usize| -> Result<Vec<f64>, String> {
        object
            .get(key)
            .and_then(Value::as_array)
            .filter(|values| values.len() == count)
            .ok_or_else(|| format!("{key} must hold {count} numbers"))?
            .iter()
            .map(|value| json_finite(value, key))
            .collect()
    };
    let number = |key: &str| json_finite(object.get(key).unwrap_or(&Value::Null), key);
    let flag = |key: &str| object.get(key).and_then(Value::as_bool).unwrap_or(false);
    let end = numbers("end", 2)?;
    let before = numbers("before", 2)?;
    let start = numbers("start", 3)?;
    let after = numbers("after", 2)?;
    let tolerance = numbers("tolerance", 2)?;
    let top = numbers("topMps", 3)?;
    let end_heading = match object.get("endHeading") {
        None | Some(Value::Null) => None,
        Some(value) => Some(json_finite(value, "endHeading")?),
    };
    let fraction = number("fraction")?;
    let reach_m = number("reachM")?;
    let accel = number("accelMps2")?;
    let authored = match object.get("endVelocityMps") {
        None | Some(Value::Null) => 0.0,
        Some(value) => json_finite(value, "endVelocityMps")?,
    };
    let differential = flag("differential");
    let next_pose = Pose2d::new(start[0], start[1], start[2]);
    // a route that ends on a dynamic heading compares none, so the robot
    // reads as facing the next start
    let at_end = Pose2d::new(end[0], end[1], end_heading.unwrap_or(start[2]));
    let compare = compares_heading(end_heading.is_some(), flag("nextStartFree"));
    let tolerances = (tolerance[0], tolerance[1]);
    let at_rest = needs_connector(at_end, next_pose, compare, differential, tolerances, None);
    // a leg that holds a crossing's heading ends and starts at rest, by the
    // core's own reading of it (`AutoRuntime::crossing_heading_stop`)
    let holds_crossing = |key: &str| -> Result<bool, String> {
        match object.get(key) {
            None | Some(Value::Null) => Ok(false),
            Some(leg) => leg_holds_crossing_heading(leg, key),
        }
    };
    let last_holds = holds_crossing("lastLeg")?;
    let next_holds = holds_crossing("nextFirstLeg")?;
    let rest = |connect: bool| {
        json!({"flows": false, "joins": false, "connect": connect, "capMps": 0.0,
            "connectAtRest": at_rest})
        .to_string()
    };
    let (corner, before) = (
        Point2d::new(end[0], end[1]),
        Point2d::new(before[0], before[1]),
    );
    let arriving = Vector2d::new(corner.x_m - before.x_m, corner.y_m - before.y_m);
    if flag("stops")
        || last_holds
        || fraction.is_nan()
        || fraction <= 0.0
        || arriving.magnitude() <= 1e-9
    {
        return Ok(rest(at_rest));
    }
    // the join test the binding makes as the next route starts, from the
    // route's authored end moving along the chord it arrives on
    let flow = JoinFlow {
        travel: arriving,
        reach_m,
    };
    let joins = translation_offset(at_end, next_pose, Some(flow)) <= tolerances.0 + 1e-12;
    // a heading the robot would arrive off by more than the tolerance needs
    // a drive that turns it, from rest
    if joins && compare && !differential && heading_off(at_end, next_pose, tolerances.1) {
        return Ok(rest(at_rest));
    }
    // the next route's first leg stops to turn for a crossing's heading, so
    // the route before it ends at rest there (`flow_into`)
    if joins && next_holds {
        return Ok(rest(at_rest));
    }
    let (after, top_mps) = if joins {
        (Point2d::new(after[0], after[1]), top[1])
    } else {
        (Point2d::new(start[0], start[1]), top[2])
    };
    // a turn short of a reversal is rounded on a shared tangent, at the speed
    // the plans on both sides reach (`AutoRuntime::exit_probe`)
    if junction_reverses(before, corner, after) {
        return Ok(rest(at_rest));
    }
    let mut cap = fraction.min(1.0) * top[0].min(top_mps);
    if authored > 0.0 {
        cap = cap.min(authored);
    }
    if !(cap.is_finite() && cap > accel.max(0.01) * tempo_core::replanner::NOMINAL_TICK_S) {
        return Ok(rest(at_rest));
    }
    Ok(
        json!({"flows": true, "joins": joins, "connect": !joins, "capMps": cap,
        "connectAtRest": at_rest})
        .to_string(),
    )
}

/// Whether the leg `leg` names holds a crossing's heading, read by the core
/// from a route of that one leg: `{"crossings": [{"target": [x, y] | null,
/// "heading": rad | null}], "turns": bool, "faceTravel": bool}`, `turns` where
/// the leg names a heading of its own or a rotation target.
fn leg_holds_crossing_heading(leg: &Value, name: &str) -> Result<bool, String> {
    let leg = json_object(leg, name)?;
    let crossings: Vec<Value> = leg
        .get("crossings")
        .and_then(Value::as_array)
        .map(|crossings| {
            crossings
                .iter()
                .map(|crossing| {
                    let mut entry = json!({"id": "crossing", "allowanceM": 0.0});
                    if let Some(at) = crossing["target"].as_array().filter(|at| at.len() == 2) {
                        let mut target = json!({"xM": at[0], "yM": at[1]});
                        if crossing["heading"].is_number() {
                            target["headingRad"] = crossing["heading"].clone();
                        }
                        entry["target"] = target;
                    }
                    entry
                })
                .collect()
        })
        .unwrap_or_default();
    let turns = leg.get("turns").and_then(Value::as_bool).unwrap_or(false);
    let face_travel = leg
        .get("faceTravel")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let route = json!({
        "schema": "tempo.sequencing-route/v1", "originAlliance": "BLUE", "startPose": [0.0, 0.0, 0.0],
        "config": {"robotRadiusM": 0.3, "gains": [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            "replan": {"enabled": false, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05, "rotationTolRad": 0.05, "preplanAhead": 0},
        "segments": [{
            "target": [1.0, 0.0], "constraints": [1.0, 1.0, 1.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": 0.0, "faceTravel": face_travel,
                "keyframes": if turns { json!([[1.0, 0.0, null]]) } else { json!([]) }},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "followBase": "TRAJECTORY", "followScalar": 0.0, "curveStyle": "SMOOTH",
            "crossings": crossings
        }]
    });
    let (_, _, segments) = tempo_core::auto_runtime::route_from_json(&route.to_string())
        .map_err(|error| format!("{name}: {error}"))?;
    Ok(segments
        .first()
        .is_some_and(tempo_core::auto_runtime::AutoRuntime::crossing_heading_stop))
}

/// A routed preview planned in bounded steps ([`start_routed_preview`]), so a
/// caller can drop one a newer request has made obsolete between steps
/// rather than wait for it to finish.
///
/// Each [`RoutedPreviewJob::step`] plans the request from the start until
/// its plans have fitted and profiled a given amount of work no kept record
/// served ([`PlanGraphCache::fresh_work`]), stopping before the next plan,
/// or until the preview is finished. The plans an earlier step made are
/// kept by the handle's plan cache, which serves them to the next step, so
/// each step goes further, and the finished preview is the one
/// [`plan_preview_routed_with_waypoints`] returns for the request: every
/// plan a step makes is the plan made in full. Each step allows twice the
/// work of the step before it, so a preview finishes in a bounded number of
/// steps whatever the cache keeps.
/// Facing evaluation retains its progress between steps and performs at most
/// `min(work, 1024)` fresh evaluations per step, without doubling this limit.
#[wasm_bindgen]
pub struct RoutedPreviewJob {
    /// the handle's pack and plan cache
    handle: PackHandle,
    request_json: String,
    /// how many steps have run
    steps: u32,
    /// how many plans the latest step began before it stopped or finished
    began: usize,
    /// the finished preview or its error
    finished: Option<Result<PreviewPlan, String>>,
    facing_work: FacingWork,
}

impl RoutedPreviewJob {
    /// plan until `work` units, doubled for each step already run, of
    /// fresh fitting and profiling are done or the preview is finished;
    /// whether it is finished
    pub fn step_checked(&mut self, work: f64) -> bool {
        if self.finished.is_some() {
            return true;
        }
        let allowed = if work.is_finite() && work >= 1.0 {
            work * 2f64.powi(self.steps.min(60) as i32)
        } else {
            1.0
        };
        self.steps = self.steps.saturating_add(1);
        self.facing_work.begin_step(work);
        let cache = Arc::clone(&self.handle.cache);
        let from = cache.fresh_work();
        let mut began = 0;
        let mut stop = || {
            let stopping = (cache.fresh_work() - from) as f64 >= allowed;
            began += usize::from(!stopping);
            stopping
        };
        let planned = self.handle.plan_preview_routed_impl(
            &self.request_json,
            true,
            &mut stop,
            &mut self.facing_work,
        );
        self.began = began;
        match planned {
            Ok(None) => false,
            Ok(Some(plan)) => {
                self.finished = Some(Ok(plan));
                true
            }
            Err(error) => {
                self.finished = Some(Err(error));
                true
            }
        }
    }

    /// the finished preview, or its error; an error too while it is not
    /// finished
    pub fn take_checked(&mut self) -> Result<PreviewPlan, String> {
        self.finished
            .take()
            .unwrap_or_else(|| Err("routed preview is not finished".to_owned()))
    }

    /// how many plans the latest step began: a step stopped part way began
    /// a prefix of the plans the preview makes, the work
    /// [`plan_preview_routed_prefix`] repeats
    #[doc(hidden)]
    pub fn began(&self) -> usize {
        self.began
    }

    /// Whether the latest step exhausted its facing budget after making its plans.
    #[doc(hidden)]
    pub fn facing_pending(&self) -> bool {
        self.facing_work.stopped
    }
}

/// the routed preview of `request_json` stopped before its plan number
/// `plans`, `None` where it stopped there: the plans of a
/// [`RoutedPreviewJob`] step that began `plans` of them, made by a handle
/// that keeps no record of them ([`PackHandle::new_in_full`]) to compare
/// against
#[doc(hidden)]
pub fn plan_preview_routed_prefix(
    handle: &PackHandle,
    request_json: &str,
    plans: usize,
) -> Result<Option<PreviewPlan>, String> {
    let mut began = 0;
    handle.plan_preview_routed_impl(
        request_json,
        true,
        &mut || {
            let stopping = began >= plans;
            began += usize::from(!stopping);
            stopping
        },
        &mut FacingWork::default(),
    )
}

#[wasm_bindgen]
impl RoutedPreviewJob {
    /// [`Self::step_checked`]
    pub fn step(&mut self, work: f64) -> bool {
        self.step_checked(work)
    }

    /// [`Self::take_checked`], its error raised as an exception
    pub fn take(&mut self) -> Result<PreviewPlan, JsValue> {
        self.take_checked()
            .map_err(|error| JsValue::from_str(&error))
    }
}

/// start a routed preview of `request_json` against `handle`, planned in
/// bounded steps ([`RoutedPreviewJob`]); the request schema and the finished
/// preview are [`plan_preview_routed_with_waypoints`]'s
#[wasm_bindgen]
pub fn start_routed_preview(handle: &PackHandle, request_json: &str) -> RoutedPreviewJob {
    RoutedPreviewJob {
        handle: PackHandle {
            pack: Arc::clone(&handle.pack),
            cache: Arc::clone(&handle.cache),
            robot_radius_m: handle.robot_radius_m,
            overlay_json: String::new(),
        },
        request_json: request_json.to_owned(),
        steps: 0,
        began: 0,
        finished: None,
        facing_work: FacingWork::default(),
    }
}

/// [`plan_preview_routed_with_waypoints`] for a native caller, with the
/// error as a string: a native build cannot construct a `JsValue`.
pub fn plan_preview_routed_with_waypoints_checked(
    handle: &PackHandle,
    request_json: &str,
) -> Result<PreviewPlan, String> {
    handle.plan_preview_routed_with_waypoints_checked(request_json)
}

// Scope is the preview surface described above `plan_preview`.
// `#[wasm_bindgen]` is a no-op off wasm32, so this whole module
// runs under plain `cargo test -p wasm`; no wasm-pack / wasm32 build
// needed. Case geometry/constraints are grounded in the obstacle-free entries
// of `tests/fixtures/planning/cases.json` (vias are just interior
// waypoints in the `plan_preview` model: start + vias + end become `xs`/`ys`).
#[cfg(test)]
mod tests {
    use super::*;

    // the stage's legs stand at the terrain's corners
    const CRESCENDO: &str = r#"
[meta]
name = "CRESCENDO 2024"
year = 2024
version = 1

[field]
lengthM = 16.541
widthM = 8.211
origin = "alwaysBlue"
symmetry = "mirror"

[[obstacles]]
id = "stagePodiumLeg"
shape = "cRectangle"
centerM = [3.3782, 4.1058]
lengthM = 0.3048
widthM = 0.3048

[[obstacles]]
id = "stageAmpLeg"
shape = "cRectangle"
centerM = [5.6122, 5.3956]
lengthM = 0.3048
widthM = 0.3048
rotationDeg = -30

[[obstacles]]
id = "stageSourceLeg"
shape = "cRectangle"
centerM = [5.6122, 2.8159]
lengthM = 0.3048
widthM = 0.3048
rotationDeg = 30

[[terrain]]
id = "stage"
shape = "polygon"
verticesM = [
  [3.2258, 3.9534], [5.5564, 2.6077], [5.8204, 2.7601],
  [5.8204, 5.4514], [5.5564, 5.6038], [3.2258, 4.2582],
]
"#;

    #[test]
    fn a_preview_with_a_via_after_its_crossing_plans_the_runtimes_route() {
        const OPEN: &str = r#"
[meta]
name = "Open"
year = 2026
version = 1
[field]
lengthM = 10.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
[[terrain]]
id = "pad"
shape = "rectangle"
minM = [4.0, 2.0]
maxM = [6.0, 4.0]
"#;
        let cases = [
            (OPEN, "pad", [1.0, 3.0], [9.0, 3.0], [1.0, 6.0]),
            (
                CRESCENDO,
                "stage",
                [3.315, 5.411],
                [13.159, 5.185],
                [8.0, 7.2],
            ),
        ];
        for (toml, id, start, end, via) in cases {
            let half = 0.8255 / 2.0;
            let radius = std::f64::consts::SQRT_2 * half;
            let handle = PackHandle::new_in_full(toml, radius).unwrap();
            let request = serde_json::json!({
                "obstacle_margin_m": 0.10,
                "alliance": 0,
                "start": {"x": start[0], "y": start[1], "heading": 0.0},
                "targets": [{"x": end[0], "y": end[1], "vias": [via],
                             "cross": [{"id": id, "allowance_m": 0.0}]}],
                "constraints": {"max_velocity_mps": 4.5, "max_acceleration_mps2": 3.0,
                                "max_centripetal_mps2": 8.1,
                                "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
                "drivetrain": 0,
                "track_m": 0.0,
                "samples": 600,
                "footprint": {"vertices": [[half, half], [-half, half], [-half, -half], [half, -half]]},
            });
            let mut preview = handle
                .plan_preview_routed_with_waypoints_checked(&request.to_string())
                .unwrap();
            let samples = preview.take_samples();
            let previewed = samples[samples.len() - 5];

            let pack = Arc::new(parse_game_pack(toml).unwrap());
            let config = ReplannerConfig {
                pack: pack.clone(),
                alliance: Alliance::Blue,
                robot_radius_m: radius,
                obstacle_margin_m: 0.10,
                robot_footprint: RobotFootprint::new(
                    [[half, half], [-half, half], [-half, -half], [half, -half]]
                        .iter()
                        .map(|v| Point2d::new(v[0], v[1]))
                        .collect(),
                    tempo_core::field::RobotExtension::none(),
                ),
                constraints: TrajectoryConstraints {
                    max_velocity_mps: 4.5,
                    max_acceleration_mps2: 3.0,
                    max_centripetal_mps2: 8.1,
                    start_velocity_mps: 0.0,
                    end_velocity_mps: 0.0,
                    max_steer_rate_radps: 0.0,
                    mecanum: None,
                    drive: None,
                },
                gains: FollowerGains::defaults(),
                heading: HeadingSpec::hold(0.0),
                end_position: Point2d::new(end[0], end[1]),
                settings: ReplanSettings::default(),
                avoid_zone_mask: pack.default_avoid_mask(),
                custom_obstacles: vec![],
                keep_in: vec![],
                cross_order: vec![Crossing {
                    terrain_index: pack.terrain_index_by_id(id).unwrap() as u32,
                    allowance_m: 0.0,
                    anchor: true,
                    target: None,
                }],
                terrain_cross_speed_mps: vec![],
                follower_kind: FollowerKind::Trajectory,
                track_m: 0.0,
                curve_mode: SegmentMode::Smooth,
                via_points: vec![Point2d::new(via[0], via[1])],
                via_speed_caps: vec![],
                leg_curve_modes: Vec::new(),
                boundary_tangents: [None; 2],
                biased_boundaries: [false; 2],
                curve: None,
                follower_latency_s: 0.0,
            };
            let driven = Replanner::plan_route(&config, Point2d::new(start[0], start[1])).unwrap();
            assert!(
                (previewed - driven.duration_s()).abs() < 1e-6,
                "{id}: preview {previewed:.6} s, runtime {:.6} s",
                driven.duration_s()
            );
        }
    }

    #[test]
    fn a_preview_that_cannot_cross_warns_of_its_leg_and_terrain() {
        let half = 1.2;
        let handle = PackHandle::new_in_full(CRESCENDO, std::f64::consts::SQRT_2 * half).unwrap();
        let request = serde_json::json!({
            "obstacle_margin_m": 0.10,
            "alliance": 0,
            "start": {"x": 3.0, "y": 6.8, "heading": 0.0},
            "targets": [{"x": 13.159, "y": 6.8,
                         "cross": [{"id": "stage", "allowance_m": 0.0}]}],
            "constraints": {"max_velocity_mps": 4.5, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 8.1,
                            "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
            "drivetrain": 0,
            "track_m": 0.0,
            "samples": 100,
            "footprint": {"vertices": [[half, half], [-half, half], [-half, -half], [half, -half]]},
        });
        let mut plan = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        let warnings = plan.take_warnings();
        assert!(
            warnings.iter().any(|line| {
                line.starts_with("Leg 1: crossing 'stage' cannot be reached: ")
                    && line.contains("no spot on the terrain")
                    && line.ends_with("without crossing it.")
            }),
            "{warnings:#?}"
        );
    }

    #[test]
    fn a_preview_that_leaves_a_crossing_out_routes_around_its_terrain() {
        const NARROW: &str = r#"
[meta]
name = "Narrow"
year = 2026
version = 1
[field]
lengthM = 10.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "above"
shape = "rectangle"
minM = [4.0, 3.4]
maxM = [6.0, 5.0]
[[obstacles]]
id = "below"
shape = "rectangle"
minM = [4.0, 1.0]
maxM = [6.0, 2.6]
[[terrain]]
id = "pad"
shape = "rectangle"
minM = [4.0, 2.6]
maxM = [6.0, 3.4]
"#;
        let half = 0.35;
        let handle = PackHandle::new_in_full(NARROW, std::f64::consts::SQRT_2 * half).unwrap();
        let request = serde_json::json!({
            "obstacle_margin_m": 0.10,
            "alliance": 0,
            "start": {"x": 1.0, "y": 3.0, "heading": 0.0},
            "targets": [{"x": 9.0, "y": 3.0, "cross": [{"id": "pad", "allowance_m": 0.0}]}],
            "constraints": {"max_velocity_mps": 4.5, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 8.1,
                            "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
            "drivetrain": 0,
            "track_m": 0.0,
            "samples": 400,
            "footprint": {"vertices": [[half, half], [-half, half], [-half, -half], [half, -half]]},
        });
        let mut plan = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        let warnings = plan.take_warnings();
        assert!(
            warnings
                .iter()
                .any(|line| line.starts_with("Leg 1: crossing 'pad' cannot be reached")),
            "{warnings:#?}"
        );
        let samples = plan.take_samples();
        assert!(
            !samples
                .chunks_exact(5)
                .any(|row| { (4.0..=6.0).contains(&row[1]) && (2.6..=3.4).contains(&row[2]) }),
            "the preview drew the leg over the terrain it says it does not cross"
        );
    }

    #[test]
    fn a_preview_whose_crossing_points_have_no_route_drives_on_as_the_robot_does() {
        // the pad holds the body, but a closed box stands around it
        const BOXED: &str = r#"
[meta]
name = "Boxed"
year = 2026
version = 1
[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "west"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [3.5, 7.0]
[[obstacles]]
id = "east"
shape = "rectangle"
minM = [6.5, 3.0]
maxM = [7.0, 7.0]
[[obstacles]]
id = "south"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [7.0, 3.5]
[[obstacles]]
id = "north"
shape = "rectangle"
minM = [3.0, 6.5]
maxM = [7.0, 7.0]
[[terrain]]
id = "pad"
shape = "rectangle"
minM = [4.0, 4.0]
maxM = [6.0, 6.0]
"#;
        let radius = 0.2;
        let handle = PackHandle::new_in_full(BOXED, radius).unwrap();
        let request = serde_json::json!({
            "obstacle_margin_m": 0.0,
            "alliance": 0,
            "start": {"x": 1.0, "y": 5.0, "heading": 0.0},
            "targets": [{"x": 9.0, "y": 5.0, "cross": [{"id": "pad", "allowance_m": 0.0}]}],
            "constraints": {"max_velocity_mps": 4.5, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 8.1,
                            "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
            "drivetrain": 0,
            "track_m": 0.0,
            "samples": 400,
        });
        let mut plan = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        let warnings = plan.take_warnings();
        assert!(
            warnings
                .iter()
                .any(|line| line.starts_with("Leg 1: crossing 'pad' cannot be reached")),
            "{warnings:#?}"
        );
        let samples = plan.take_samples();
        assert!(!samples
            .chunks_exact(5)
            .any(|row| (3.0..=7.0).contains(&row[1]) && (3.0..=7.0).contains(&row[2])));

        let pack = Arc::new(parse_game_pack(BOXED).unwrap());
        let config = ReplannerConfig {
            pack: pack.clone(),
            alliance: Alliance::Blue,
            robot_radius_m: radius,
            obstacle_margin_m: 0.0,
            robot_footprint: None,
            constraints: TrajectoryConstraints {
                max_velocity_mps: 4.5,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 8.1,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            },
            gains: FollowerGains::defaults(),
            heading: HeadingSpec::hold(0.0),
            end_position: Point2d::new(9.0, 5.0),
            settings: ReplanSettings::default(),
            avoid_zone_mask: pack.default_avoid_mask(),
            custom_obstacles: vec![],
            keep_in: vec![],
            cross_order: vec![Crossing {
                terrain_index: pack.terrain_index_by_id("pad").unwrap() as u32,
                allowance_m: 0.0,
                anchor: true,
                target: None,
            }],
            terrain_cross_speed_mps: vec![],
            follower_kind: FollowerKind::Trajectory,
            track_m: 0.0,
            curve_mode: SegmentMode::Smooth,
            via_points: vec![],
            via_speed_caps: vec![],
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        };
        let driven = Replanner::plan_route(&config, Point2d::new(1.0, 5.0)).unwrap();
        assert!(driven.left_out_crossings());
        let previewed = samples[samples.len() - 5];
        assert!(
            (previewed - driven.duration_s()).abs() < 1e-6,
            "preview {previewed:.6} s, runtime {:.6} s",
            driven.duration_s()
        );
    }

    #[test]
    fn a_bias_outlives_a_crossing_whose_points_have_no_route() {
        const BOXED: &str = r#"
[meta]
name = "Boxed"
year = 2026
version = 1
[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "west"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [3.5, 7.0]
[[obstacles]]
id = "east"
shape = "rectangle"
minM = [6.5, 3.0]
maxM = [7.0, 7.0]
[[obstacles]]
id = "south"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [7.0, 3.5]
[[obstacles]]
id = "north"
shape = "rectangle"
minM = [3.0, 6.5]
maxM = [7.0, 7.0]
[[terrain]]
id = "pad"
shape = "rectangle"
minM = [4.0, 4.0]
maxM = [6.0, 6.0]
"#;
        let handle = PackHandle::new_in_full(BOXED, 0.2).unwrap();
        let request = serde_json::json!({
            "obstacle_margin_m": 0.0,
            "alliance": 0,
            "start": {"x": 1.0, "y": 5.0, "heading": 0.0, "bias": [0.0, 0.1]},
            "targets": [{"x": 9.0, "y": 5.0, "cross": [{"id": "pad", "allowance_m": 0.0}]}],
            "constraints": {"max_velocity_mps": 4.5, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 8.1,
                            "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
            "drivetrain": 0,
            "track_m": 0.0,
            "samples": 200,
        });
        let mut plan = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        let warnings = plan.take_warnings();
        assert!(
            warnings
                .iter()
                .any(|line| line.starts_with("Leg 1: crossing 'pad' cannot be reached")),
            "{warnings:#?}"
        );
        assert_eq!(warnings.len(), 1, "the bias is kept: {warnings:#?}");
        let reach = plan.take_bias_reaches()[0];
        assert!(
            (reach - 0.1).abs() < 1e-9,
            "the start's bias reach: {reach}"
        );
    }

    #[test]
    fn a_preview_over_the_stage_passes_its_leg_without_a_reversal() {
        for side in [0.70_f64, 0.8255, 0.90, 1.00] {
            let half = side / 2.0;
            let handle =
                PackHandle::new_in_full(CRESCENDO, std::f64::consts::SQRT_2 * half).unwrap();
            let request = serde_json::json!({
                "obstacle_margin_m": 0.10,
                "alliance": 0,
                "start": {"x": 3.315, "y": 5.411, "heading": 0.0},
                "targets": [{"x": 13.159, "y": 5.185,
                             "cross": [{"id": "stage", "allowance_m": 0.0}]}],
                "constraints": {"max_velocity_mps": 4.5, "max_acceleration_mps2": 3.0,
                                "max_centripetal_mps2": 8.1,
                                "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
                "drivetrain": 0,
                "track_m": 0.0,
                "samples": 600,
                "footprint": {"vertices": [[half, half], [-half, half], [-half, -half], [half, -half]]},
            });
            let mut plan = handle
                .plan_preview_routed_with_waypoints_checked(&request.to_string())
                .unwrap();
            let samples = plan.take_samples();
            let rows: Vec<&[f64]> = samples.chunks_exact(5).collect();
            let duration = rows.last().unwrap()[0];
            assert!(duration < 4.0, "{side} m: takes {duration:.2} s");

            let mut length = 0.0;
            let mut previous: Option<(f64, f64)> = None;
            for pair in rows.windows(2) {
                let (dx, dy) = (pair[1][1] - pair[0][1], pair[1][2] - pair[0][2]);
                let step = dx.hypot(dy);
                length += step;
                if step < 1e-3 {
                    continue;
                }
                let direction = (dx / step, dy / step);
                if let Some(last) = previous {
                    assert!(
                        direction.0 * last.0 + direction.1 * last.1 > 0.0,
                        "{side} m: reverses near ({:.2}, {:.2})",
                        pair[0][1],
                        pair[0][2]
                    );
                }
                previous = Some(direction);
            }
            assert!(length < 10.4, "{side} m: drives {length:.3} m");
        }
    }
    use tempo_core::field::Pose2d;

    /// The stops `config` makes on each of `plans` laid end to end, on the
    /// timeline's clock: where each holds, how long, and until when after it
    /// the robot keeps the crossing heading the plan still turns toward.
    fn holds_of(config: &ReplannerConfig, plans: &[&Trajectory]) -> Vec<(f64, f64, f64)> {
        let mut offset = 0.0;
        let mut holds = Vec::new();
        for plan in plans {
            if config
                .cross_order
                .iter()
                .any(|c| c.target.is_some_and(|t| t.heading_rad.is_some()))
            {
                for hold in crossing_alignment_holds(config, plan) {
                    let mut reach = hold.at_s;
                    while reach < plan.duration_s()
                        && tempo_core::field::wrap_pi(
                            plan.sample(reach).target_heading_rad - hold.heading_rad,
                        )
                        .abs()
                            > 1e-3
                    {
                        reach += 0.005;
                    }
                    holds.push((offset + hold.at_s, hold.duration_s(), offset + reach));
                }
            }
            offset += plan.duration_s();
        }
        holds
    }

    /// The plan time a preview shows at `time` around `holds`, or `None`
    /// while it holds; and whether the heading there is the held one.
    fn unheld(time: f64, holds: &[(f64, f64, f64)]) -> Option<(f64, bool)> {
        let mut t = time;
        for &(at, duration, _) in holds {
            if t < at {
                break;
            }
            if t < at + duration {
                return None;
            }
            t -= duration;
        }
        Some((t, holds.iter().any(|&(at, _, reach)| at <= t && t < reach)))
    }

    #[test]
    fn a_preview_aim_never_turns_faster_than_the_angular_limit() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        for (keyframe, limit) in [
            (
                json!({"seg":1,"at":0.3,"until":0.7,"aim":[5.0,1000.0]}),
                1.0,
            ),
            (
                json!({"seg":1,"at":0.3,"until":0.7,"aim":[5.0,1000.0],"turn_rate":0.5}),
                4.0,
            ),
        ] {
            let cap = keyframe["turn_rate"].as_f64().unwrap_or(limit);
            let request = json!({
                "alliance":0,"start":{"x":2.0,"y":2.0,"heading":0.0},
                "targets":[{"x":8.0,"y":2.0}],
                "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,
                    "max_centripetal_mps2":2.0,"max_angular_velocity_rad_s":limit},
                "keyframes":[keyframe],"samples":400
            });
            let receipt = handle
                .plan_preview_routed_whole(&request.to_string(), true)
                .unwrap();
            for pair in receipt
                .samples
                .chunks_exact(5)
                .collect::<Vec<_>>()
                .windows(2)
            {
                let (a, b) = (pair[0], pair[1]);
                let turn = tempo_core::field::wrap_pi(b[3] - a[3]).abs();
                // a sample between two 20 ms evaluation ticks projects from the
                // tick before it, so neighbouring samples may sit up to two
                // ticks of turning apart beyond their own spacing.
                assert!(turn <= cap * (b[0] - a[0] + 0.04) + 1e-9, "{a:?} -> {b:?}");
            }
        }
    }

    #[test]
    fn an_aim_window_steers_between_its_ends_and_hands_back_the_planned_heading() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let request = json!({
            "alliance":0,"start":{"x":2.0,"y":2.0,"heading":0.3},
            "targets":[{"x":8.0,"y":2.0}],
            "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
            "keyframes":[{"seg":1,"at":0.3,"until":0.6,"aim":[5.0,8.0]}],"samples":240
        });
        let receipt = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        let (mut inside, mut after) = (0, 0);
        for sample in receipt.samples.chunks_exact(5) {
            let fraction = (sample[1] - 2.0) / 6.0;
            let aimed =
                aim::point_heading(Point2d::new(sample[1], sample[2]), Point2d::new(5.0, 8.0));
            if (0.35..0.55).contains(&fraction) {
                assert!((sample[3] - aimed).abs() < 1e-9, "{sample:?}");
                inside += 1;
            } else if !(0.25..=0.7).contains(&fraction) {
                assert!((sample[3] - 0.3).abs() < 1e-9, "{sample:?}");
                after += 1;
            }
        }
        assert!(inside > 0 && after > 0);
        for (until, message) in [
            (
                json!(0.3),
                "keyframe.until must be after keyframe.at and at most 1",
            ),
            (
                json!(1.5),
                "keyframe.until must be after keyframe.at and at most 1",
            ),
        ] {
            let mut bad = request.clone();
            bad["keyframes"][0]["until"] = until;
            assert_eq!(
                handle
                    .plan_preview_routed_whole(&bad.to_string(), true)
                    .err()
                    .unwrap(),
                message
            );
        }
        let mut fixed = request.clone();
        fixed["keyframes"] = json!([{"seg":1,"at":0.3,"until":0.6,"angle":1.0}]);
        assert_eq!(
            handle
                .plan_preview_routed_whole(&fixed.to_string(), true)
                .err()
                .unwrap(),
            "keyframe.until ends an aim's window; a fixed angle has none"
        );
    }

    #[test]
    fn slow_aim_jobs_bound_each_step_and_resume_the_same_heading_history() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let mut request = json!({
            "alliance":0,"start":{"x":2.0,"y":2.0,"heading":0.3},
            "targets":[{"x":8.0,"y":3.0,"constraints":{"max_velocity_mps":0.00001}}],
            "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
            "keyframes":[{"seg":1,"at":0.0,"aim":[8.0,8.0]}],"samples":240
        });
        let mut direct = start_routed_preview(&handle, &request.to_string());
        let mut worst = std::time::Duration::ZERO;
        for _ in 0..1000 {
            let started = std::time::Instant::now();
            let done = direct.step_checked(1.0);
            worst = worst.max(started.elapsed());
            assert!(direct.facing_work.evaluations <= 1);
            if done {
                break;
            }
        }
        let receipt = direct.take_checked().unwrap();
        assert!(receipt.samples[receipt.samples.len() - 5] > 500_000.0);
        for sample in receipt.samples.chunks_exact(5) {
            assert!(
                (sample[3]
                    - aim::point_heading(
                        Point2d::new(sample[1], sample[2]),
                        Point2d::new(8.0, 8.0)
                    ))
                .abs()
                    < 1e-12
            );
        }
        // A capped aim needs tick history even when its leg takes several days.
        request["keyframes"][0]["turn_rate"] = json!(0.1);
        let mut cancelled = start_routed_preview(&handle, &request.to_string());
        for _ in 0..8 {
            let started = std::time::Instant::now();
            assert!(!cancelled.step_checked(1.0));
            worst = worst.max(started.elapsed());
            assert_eq!(cancelled.facing_work.evaluations, 1);
        }
        assert_eq!(cancelled.facing_work.pending.as_ref().unwrap().1, 8);
        drop(cancelled);
        // The same capped aim on an ordinary leg finishes identically across yields.
        request["targets"][0]["constraints"]["max_velocity_mps"] = json!(3.0);
        let expected = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        let mut resumed = start_routed_preview(&handle, &request.to_string());
        for _ in 0..2000 {
            let done = resumed.step_checked(16.0);
            assert!(resumed.facing_work.evaluations <= 16);
            if done {
                break;
            }
        }
        let actual = resumed.take_checked().unwrap();
        assert_eq!(actual.samples, expected.samples);
        assert_eq!(actual.waypoint_headings, expected.waypoint_headings);
        eprintln!(
            "slow aimed leg: worst step(1) {worst:?}, at most one facing evaluation per step"
        );
        assert!(
            worst < std::time::Duration::from_millis(250),
            "step took {worst:?}"
        );
    }

    #[test]
    fn stepped_aims_keep_finished_rows_and_resume_across_stops() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let request = json!({
            "alliance": 0, "start": {"x": 2.0, "y": 2.0, "heading": 0.3},
            "targets": [
                {"x": 8.0, "y": 3.0, "speed_cap_mps": 0.0},
                {"x": 12.0, "y": 7.0, "speed_cap_mps": 0.0},
                {"x": 16.0, "y": 8.0}
            ],
            "constraints": {
                "max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0, "max_centripetal_mps2": 2.0
            },
            "keyframes": [
                {"seg": 1, "at": 0.0, "aim": [8.0, 8.0]},
                {"seg": 2, "at": 0.2, "until": 0.8, "aim": [6.0, 9.0], "turn_rate": 0.5},
                {"seg": 3, "at": 0.0, "aim": [14.0, 12.0]}
            ],
            "samples": 257
        })
        .to_string();
        let whole = handle.plan_preview_routed_whole(&request, true).unwrap();
        let bits = |values: &[f64]| values.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
        let mut job = start_routed_preview(&handle, &request);
        let mut written = 0;
        let mut partial = false;
        let mut steps = 0;
        while !job.step_checked(17.0) {
            steps += 1;
            assert!(steps < 1000);
            let work = &job.facing_work;
            assert!(work.evaluations <= 17);
            let end = work.samples.len();
            assert!(end >= written && end <= whole.samples.len());
            assert_eq!(end % preview_stride(), 0);
            assert_eq!(
                bits(&work.samples[written..]),
                bits(&whole.samples[written..end])
            );
            written = end;
            if end > 0 && end < whole.samples.len() {
                partial = true;
                assert_eq!(work.sample_states.len(), 3);
            }
        }
        assert!(partial);
        let stepped = job.take_checked().unwrap();
        assert_eq!(bits(&stepped.samples), bits(&whole.samples));
        assert_eq!(bits(&stepped.waypoint_times), bits(&whole.waypoint_times));
        assert_eq!(
            bits(&stepped.waypoint_headings),
            bits(&whole.waypoint_headings)
        );
    }

    #[test]
    fn routed_angular_acceleration_bounds_interpolated_rotation() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let mut request = json!({
            "alliance": 2,
            "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
            "targets": [{"x": 3.0, "y": 4.0}],
            "keyframes": [{"seg": 1, "at": 1.0, "angle": 1.5}],
            "constraints": {"max_velocity_mps": 5.0, "max_acceleration_mps2": 8.0,
                            "max_centripetal_mps2": 10.0},
            "samples": 4001
        });
        let baseline = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        request["max_angular_velocity_rad_s"] = json!(1.0);
        request["max_angular_acceleration_rad_s2"] = json!(0.5);
        let constrained = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        assert!(constrained.waypoint_times[1] > baseline.waypoint_times[1]);
        let points: Vec<_> = constrained.samples.chunks_exact(5).collect();
        let dt = points[1][0] - points[0][0];
        for span in points.windows(3) {
            let omega0 = tempo_core::field::wrap_pi(span[1][3] - span[0][3]) / dt;
            let omega1 = tempo_core::field::wrap_pi(span[2][3] - span[1][3]) / dt;
            assert!(omega0.abs() <= 1.0 + 1e-8);
            assert!((omega1 - omega0).abs() / dt <= 0.5 + 1e-6);
        }
        assert!((points.last().unwrap()[3] - 1.5).abs() < 1e-9);
        assert_eq!(points.last().unwrap()[1], 3.0);
        for invalid in [json!(-1), json!("fast"), Value::Null] {
            request["max_angular_acceleration_rad_s2"] = invalid;
            assert!(handle
                .plan_preview_routed_whole(&request.to_string(), false)
                .is_err());
        }
    }

    #[test]
    fn routed_per_leg_angular_limits_inherit_override_and_cap() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let base = json!({
            "alliance": 2,
            "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
            "targets": [{"x": 2.0, "y": 4.0}],
            "keyframes": [{"seg": 1, "at": 1.0, "angle": 1.5}],
            "constraints": {"max_velocity_mps": 5.0, "max_acceleration_mps2": 8.0,
                            "max_centripetal_mps2": 10.0},
            "max_angular_velocity_rad_s": 1.0,
            "max_angular_acceleration_rad_s2": 2.0,
            "samples": 501
        });
        for (target_limits, expected_velocity, expected_acceleration) in [
            (None, 0.4, 0.5),
            (Some((0.0, 0.0)), 1.0, 2.0),
            (Some((0.8, 1.0)), 0.8, 1.0),
            (Some((9.0, 8.0)), 1.0, 2.0),
        ] {
            let mut request = base.clone();
            request["constraints"]["max_angular_velocity_rad_s"] = json!(0.4);
            request["constraints"]["max_angular_acceleration_rad_s2"] = json!(0.5);
            if let Some((velocity, acceleration)) = target_limits {
                request["targets"][0]["constraints"] = json!({
                    "max_angular_velocity_rad_s": velocity,
                    "max_angular_acceleration_rad_s2": acceleration
                });
            }
            let actual = handle
                .plan_preview_routed_whole(&request.to_string(), true)
                .unwrap();
            let mut expected = base.clone();
            expected["max_angular_velocity_rad_s"] = json!(expected_velocity);
            expected["max_angular_acceleration_rad_s2"] = json!(expected_acceleration);
            let expected = handle
                .plan_preview_routed_whole(&expected.to_string(), true)
                .unwrap();
            assert_eq!(actual.samples, expected.samples);
            assert_eq!(actual.waypoint_times, expected.waypoint_times);
        }
        let mut zero = base.clone();
        zero["constraints"]["max_angular_velocity_rad_s"] = json!(0.0);
        zero["constraints"]["max_angular_acceleration_rad_s2"] = json!(0.0);
        assert_eq!(
            handle
                .plan_preview_routed_checked(&zero.to_string())
                .unwrap(),
            handle
                .plan_preview_routed_checked(&base.to_string())
                .unwrap()
        );
    }

    #[test]
    fn routed_adjacent_angular_limits_bound_moving_and_stationary_legs() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        for distance in [0.0, 1.0] {
            let request = json!({
                "alliance": 2,
                "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
                "targets": [
                    {"x": 2.0 + distance, "y": 4.0, "constraints": {
                        "max_angular_velocity_rad_s": 1.0,
                        "max_angular_acceleration_rad_s2": 2.0}},
                    {"x": 2.0 + distance * 2.0, "y": 4.0, "constraints": {
                        "max_angular_velocity_rad_s": 0.4,
                        "max_angular_acceleration_rad_s2": 0.3}}
                ],
                "keyframes": [{"seg": 1, "at": 1.0, "angle": 1.0},
                              {"seg": 2, "at": 1.0, "angle": 2.0}],
                "constraints": {"max_velocity_mps": 5.0, "max_acceleration_mps2": 8.0,
                                "max_centripetal_mps2": 10.0},
                "samples": 4001
            });
            let plan = handle
                .plan_preview_routed_whole(&request.to_string(), true)
                .unwrap();
            let boundary = plan.waypoint_times[1];
            assert!(plan.waypoint_times[2] - boundary > boundary);
            let samples: Vec<_> = plan.samples.chunks_exact(5).collect();
            let dt = samples[1][0] - samples[0][0];
            let mut checked = [0usize; 2];
            for span in samples.windows(3) {
                if span[0][0] < boundary && span[2][0] >= boundary {
                    continue;
                }
                let leg = usize::from(span[0][0] >= boundary);
                let (velocity, acceleration) = [(1.0, 2.0), (0.4, 0.3)][leg];
                let omega0 = tempo_core::field::wrap_pi(span[1][3] - span[0][3]) / dt;
                let omega1 = tempo_core::field::wrap_pi(span[2][3] - span[1][3]) / dt;
                assert!(
                    omega0.abs() <= velocity + 1e-8,
                    "distance {distance}, leg {leg}"
                );
                assert!(
                    (omega1 - omega0).abs() / dt <= acceleration + 1e-6,
                    "distance {distance}, leg {leg}"
                );
                checked[leg] += 1;
            }
            assert!(checked.into_iter().all(|count| count > 100));
            assert!((samples.last().unwrap()[3] - 2.0).abs() < 1e-9);
        }
    }

    #[test]
    fn routed_different_angular_limits_split_identical_heading_groups() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let mut request = json!({
            "alliance": 2,
            "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
            "targets": [
                {"x": 3.0, "y": 4.0, "constraints": {
                    "max_angular_velocity_rad_s": 9.0,
                    "max_angular_acceleration_rad_s2": 8.0}},
                {"x": 4.0, "y": 4.5, "constraints": {
                    "max_angular_velocity_rad_s": 8.0,
                    "max_angular_acceleration_rad_s2": 7.0}}
            ],
            "constraints": {"max_velocity_mps": 2.0, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 4.0},
            "max_angular_velocity_rad_s": 1.0,
            "max_angular_acceleration_rad_s2": 2.0
        });
        let automatic = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        request["targets"][1]["break_before"] = json!(true);
        let explicit = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        assert_eq!(automatic.samples, explicit.samples);
        assert_eq!(automatic.waypoint_times, explicit.waypoint_times);
    }

    #[test]
    fn routed_per_leg_angular_limits_validate_and_leave_differential_unchanged() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let base = json!({
            "alliance": 2,
            "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
            "targets": [{"x": 3.0, "y": 4.0}, {"x": 4.0, "y": 5.0}],
            "constraints": {"max_velocity_mps": 2.0, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 4.0},
            "drivetrain": 1,
            "track_m": 0.6
        });
        for key in [
            "max_angular_velocity_rad_s",
            "max_angular_acceleration_rad_s2",
        ] {
            for per_target in [false, true] {
                for invalid in [json!(-1.0), json!("Infinity"), json!(null), json!(true)] {
                    let mut request = base.clone();
                    let constraints = if per_target {
                        request["targets"][0]["constraints"] = json!({});
                        &mut request["targets"][0]["constraints"]
                    } else {
                        &mut request["constraints"]
                    };
                    constraints[key] = invalid;
                    assert!(handle
                        .plan_preview_routed_checked(&request.to_string())
                        .unwrap_err()
                        .contains(key));
                }
            }
        }
        let baseline = handle
            .plan_preview_routed_checked(&base.to_string())
            .unwrap();
        let mut request = base;
        request["constraints"]["max_angular_velocity_rad_s"] = json!(0.1);
        request["constraints"]["max_angular_acceleration_rad_s2"] = json!(0.1);
        request["targets"][1]["constraints"] = json!({
            "max_angular_velocity_rad_s": 0.2, "max_angular_acceleration_rad_s2": 0.2
        });
        assert_eq!(
            handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap(),
            baseline
        );
    }

    #[test]
    fn waypoint_receipt_raw_exports_place_heading_at_the_repeated_occurrence() {
        let points = [
            Point2d::new(1.0, 4.0),
            Point2d::new(4.0, 6.0),
            Point2d::new(8.0, 4.0),
            Point2d::new(4.0, 6.0),
            Point2d::new(10.0, 4.0),
        ];
        let receipt = raw_waypoint_receipt(&points, 401, 0, &[3]);
        let spline = Spline::fit_catmull_rom(&points).unwrap();
        let trajectory = Trajectory::build(
            &spline,
            waypoint_receipt_constraints(),
            50,
            &HeadingSpec::hold(0.3),
        );
        let native_times = trajectory
            .spline_knot_times_s(&[0, 1, 2, 3, 4], 50)
            .unwrap();
        assert!(native_times[3] > native_times[1]);
        for sample in receipt.samples.chunks_exact(5) {
            let fraction = ((sample[0] - native_times[2]) / (native_times[3] - native_times[2]))
                .clamp(0.0, 1.0);
            assert!((sample[3] - (0.3 + 0.9 * fraction)).abs() < 1e-12);
        }
    }

    fn waypoint_receipt_constraints() -> TrajectoryConstraints {
        TrajectoryConstraints {
            max_velocity_mps: 3.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 2.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        }
    }

    #[test]
    fn waypoint_receipt_routed_exports_place_heading_at_the_repeated_occurrence() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let request = json!({
            "alliance": 0, "start": {"x": 1.0, "y": 4.0, "heading": 0.3},
            "targets": [{"x": 4.0, "y": 6.0}, {"x": 8.0, "y": 4.0}, {"x": 4.0, "y": 6.0}, {"x": 10.0, "y": 4.0}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0, "max_centripetal_mps2": 2.0},
            "samples": 401, "keyframes": [{"seg": 3, "at": 1.0, "angle": 1.2}],
        });
        let receipt = routed_waypoint_receipt(&handle, &request);
        let mut config = preview_oracle_config(&handle.pack, 0);
        config.constraints = waypoint_receipt_constraints();
        config.heading = HeadingSpec::hold(0.3);
        config.via_points = vec![Point2d::new(4.0, 6.0)];
        config.end_position = Point2d::new(8.0, 4.0);
        let (first, mut native_times) = plan_shaped(&config, Point2d::new(1.0, 4.0));
        config.via_points.clear();
        config.end_position = Point2d::new(4.0, 6.0);
        config.heading.keyframes.push(RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 1.2,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let turn = plan_shaped(&config, Point2d::new(8.0, 4.0)).0;
        native_times.push(first.duration_s() + turn.duration_s());
        config.heading = HeadingSpec::hold(1.2);
        config.end_position = Point2d::new(10.0, 4.0);
        let last = plan_shaped(&config, Point2d::new(4.0, 6.0)).0;
        native_times.push(first.duration_s() + turn.duration_s() + last.duration_s());
        let timeline = PreviewTimeline::new(vec![first, turn, last]);
        assert!(native_times[3] > native_times[1]);
        assert_eq!(receipt.waypoint_times, native_times);
        for sample in receipt.samples.chunks_exact(5) {
            let expected = timeline.sample(sample[0]);
            assert!((sample[1] - expected.position.x_m).abs() < 1e-9);
            assert!((sample[2] - expected.position.y_m).abs() < 1e-9);
            assert!((sample[3] - expected.target_heading_rad).abs() < 1e-9);
        }
    }

    fn raw_waypoint_receipt(
        points: &[Point2d],
        count: usize,
        drivetrain: u8,
        keyframes: &[u32],
    ) -> PreviewPlan {
        let xs: Vec<_> = points.iter().map(|point| point.x_m).collect();
        let ys: Vec<_> = points.iter().map(|point| point.y_m).collect();
        let legacy = plan_preview(
            &xs,
            &ys,
            3.0,
            2.0,
            2.0,
            count as f64,
            &[],
            &[],
            &[],
            0.3,
            0.0,
            0.0,
            drivetrain,
            0.6,
            keyframes,
            &[1.0],
            &[1.2],
            &[],
            &[],
            &[],
            &[],
        )
        .unwrap();
        let receipt = plan_preview_with_waypoints(
            &xs,
            &ys,
            3.0,
            2.0,
            2.0,
            count as f64,
            &[],
            &[],
            &[],
            0.3,
            0.0,
            0.0,
            drivetrain,
            0.6,
            keyframes,
            &[1.0],
            &[1.2],
            &[],
            &[],
            &[],
            &[],
            f64::INFINITY,
        )
        .unwrap();
        assert_eq!(
            receipt
                .samples
                .iter()
                .map(|value| value.to_bits())
                .collect::<Vec<_>>(),
            legacy
                .iter()
                .map(|value| value.to_bits())
                .collect::<Vec<_>>()
        );
        receipt
    }

    #[test]
    fn waypoint_receipt_raw_closed_loop_and_repeated_visits_survive_two_samples() {
        for points in [
            vec![
                Point2d::new(1.0, 4.0),
                Point2d::new(4.0, 6.0),
                Point2d::new(8.0, 4.0),
                Point2d::new(4.0, 2.0),
                Point2d::new(1.0, 4.0),
            ],
            vec![
                Point2d::new(1.0, 4.0),
                Point2d::new(4.0, 6.0),
                Point2d::new(8.0, 4.0),
                Point2d::new(4.0, 6.0),
                Point2d::new(1.0, 4.0),
            ],
        ] {
            for drivetrain in [0, 1] {
                let sparse = raw_waypoint_receipt(&points, 2, drivetrain, &[]);
                let dense = raw_waypoint_receipt(&points, 241, drivetrain, &[]);
                let times = &sparse.waypoint_times;
                assert_eq!(times.len(), points.len());
                assert_eq!(times[0], 0.0);
                assert_eq!(
                    *times.last().unwrap(),
                    sparse.samples[sparse.samples.len() - 5]
                );
                assert!(
                    times.windows(2).all(|pair| pair[1] > pair[0]),
                    "drivetrain {drivetrain}: {times:?}"
                );
                assert_eq!(
                    times, &dense.waypoint_times,
                    "display density cannot move authored boundaries"
                );
            }
        }
    }

    #[test]
    fn waypoint_receipt_zero_length_keeps_all_occurrences_and_transfers_owned_arrays() {
        let points = [Point2d::new(0.0, 0.0); 4];
        for drivetrain in [0, 1] {
            let mut receipt = raw_waypoint_receipt(&points, 2, drivetrain, &[3]);
            assert_eq!(receipt.waypoint_times, vec![0.0; 4]);
            let sample_pointer = receipt.samples.as_ptr();
            let time_pointer = receipt.waypoint_times.as_ptr();
            let samples = receipt.take_samples();
            let times = receipt.take_waypoint_times();
            assert_eq!(sample_pointer, samples.as_ptr());
            assert_eq!(time_pointer, times.as_ptr());
            assert!(receipt.take_samples().is_empty());
            assert!(receipt.take_waypoint_times().is_empty());
        }
    }

    #[test]
    fn routed_free_heading_targets_turn_early_for_the_next_heading_and_otherwise_hold() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let request = |free: bool, last_heading: bool| {
            let mut request = json!({
                "alliance": 0, "start": {"x": 2.0, "y": 2.0, "heading": 0.0},
                "targets": [{"x": 6.0, "y": 2.0, "speed_cap_mps": 0.0},
                            {"x": 10.0, "y": 2.0, "speed_cap_mps": 0.0},
                            {"x": 14.0, "y": 2.0}],
                "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0,
                                "max_centripetal_mps2": 2.0},
                "samples": 240,
            });
            if free {
                for target in request["targets"].as_array_mut().unwrap() {
                    target["free_heading"] = json!(true);
                }
            }
            if last_heading {
                request["keyframes"] = json!([{"seg": 3, "at": 1.0, "angle": 1.2}]);
            }
            request
        };
        let headings =
            |request: &Value| routed_waypoint_receipt(&handle, request).take_waypoint_headings();
        // nothing later requires a heading: free targets hold, as before
        assert_eq!(
            headings(&request(true, false)),
            headings(&request(false, false))
        );
        let held = headings(&request(false, true));
        let free = headings(&request(true, true));
        assert!(held[1].abs() < 1e-9 && held[2].abs() < 1e-9, "{held:?}");
        // stops between them plan apart, so each leg turns its share
        assert!((free[1] - 0.4).abs() < 1e-6, "{free:?}");
        assert!((free[2] - 0.8).abs() < 1e-6, "{free:?}");
        assert!((free[3] - 1.2).abs() < 1e-6, "{free:?}");
        let error = handle.plan_preview_routed_checked(
            &json!({"alliance": 0,
            "start": {"x": 2.0, "y": 2.0, "heading": 0.0},
            "targets": [{"x": 6.0, "y": 2.0, "free_heading": 1}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0,
                            "max_centripetal_mps2": 2.0}})
            .to_string(),
        );
        assert!(error.is_err());
    }

    fn routed_waypoint_receipt(handle: &PackHandle, request: &Value) -> PreviewPlan {
        let json = request.to_string();
        let legacy = plan_preview_routed(handle, &json).unwrap();
        let receipt = plan_preview_routed_with_waypoints(handle, &json).unwrap();
        assert_eq!(
            receipt
                .samples
                .iter()
                .map(|value| value.to_bits())
                .collect::<Vec<_>>(),
            legacy
                .iter()
                .map(|value| value.to_bits())
                .collect::<Vec<_>>()
        );
        receipt
    }

    #[test]
    fn waypoint_receipt_routed_vias_detours_and_crossings_keep_target_ordinals() {
        for pack in [minimal_pack_toml(), walled_pack_toml(), terrain_pack_toml()] {
            let handle = PackHandle::build(pack, 0.3).unwrap();
            for drivetrain in [0, 1] {
                let mut request = json!({
                    "alliance": 0, "start": {"x": 2.0, "y": 2.0, "heading": 0.0},
                    "targets": [{"x": 18.0, "y": 2.0, "vias": [[3.0, 3.0]]}, {"x": 2.0, "y": 2.0, "vias": [[15.0, 7.0]]}],
                    "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0, "max_centripetal_mps2": 2.0},
                    "samples": 2, "drivetrain": drivetrain, "track_m": 0.6,
                });
                if pack == terrain_pack_toml() {
                    request["targets"][0]["cross"] = json!([{"id": "bump"}]);
                }
                let sparse = routed_waypoint_receipt(&handle, &request);
                assert_eq!(sparse.waypoint_times.len(), 3);
                let duration = sparse.samples[sparse.samples.len() - 5];
                assert!(
                    sparse.waypoint_times[1] > 0.0 && sparse.waypoint_times[1] < duration,
                    "{:?}",
                    sparse.waypoint_times
                );
                request["samples"] = json!(401);
                let dense = routed_waypoint_receipt(&handle, &request);
                assert_eq!(sparse.waypoint_times, dense.waypoint_times);
            }
        }
    }

    #[test]
    fn waypoint_receipt_routed_targeted_crossing_boundary_uses_its_group_duration() {
        let handle = PackHandle::build(terrain_pack_toml(), 0.3).unwrap();
        let mut first: Value = serde_json::from_str(&targeted_request(Some(0.4))).unwrap();
        first["samples"] = json!(2);
        let first_receipt = routed_waypoint_receipt(&handle, &first);
        let end_time = first_receipt.samples[first_receipt.samples.len() - 5];
        first["targets"]
            .as_array_mut()
            .unwrap()
            .push(json!({"x": 2.0, "y": 2.0}));
        let combined = routed_waypoint_receipt(&handle, &first);
        assert_eq!(combined.waypoint_times.len(), 3);
        assert_eq!(combined.waypoint_times[1].to_bits(), end_time.to_bits());
    }

    fn legacy_preview_encoding(
        sample_at: impl Fn(f64) -> TrajectoryState,
        duration: f64,
        count: usize,
        intent: &[Point2d],
        mode: u8,
        first_waypoint_time: Option<f64>,
        time_at_fraction: Option<&dyn Fn(f64) -> f64>,
    ) -> Vec<f64> {
        let mut times = Vec::with_capacity(count);
        let mut positions = Vec::with_capacity(count);
        let mut directions = Vec::with_capacity(count);
        let mut speeds = Vec::with_capacity(count);
        let mut tank_headings = Vec::with_capacity(count);
        let mut last_direction = -0.25;
        for index in 0..count {
            let time = duration * index as f64 / (count - 1) as f64;
            let state = sample_at(time);
            let speed = state.velocity.magnitude();
            if speed > 1e-6 {
                last_direction = state.velocity.dy_m.atan2(state.velocity.dx_m);
            }
            times.push(time);
            positions.push(state.position);
            directions.push(last_direction);
            speeds.push(speed);
            tank_headings.push(state.target_heading_rad);
        }
        let headings = if mode == 3 {
            tank_headings
        } else {
            let mut keyframes = Vec::new();
            if mode != 0 {
                let boundary = first_waypoint_time.map_or_else(
                    || {
                        reference_waypoint_time_fractions(
                            |time| sample_at(time).position,
                            intent,
                            duration,
                        )[1]
                    },
                    |time| time / duration,
                );
                // halfway along the first leg's path distance, on the
                // whole route's clock: the first time the route's arc
                // reaches half the arc at the first waypoint.
                let hi = boundary * duration;
                let along = 0.5 * sample_at(hi).arc_length_m / sample_at(duration).arc_length_m;
                let time = match time_at_fraction {
                    Some(time_at) => time_at(along),
                    None => {
                        let goal = along * sample_at(duration).arc_length_m;
                        let (mut lo, mut up) = (0.0, duration);
                        for _ in 0..60 {
                            let mid = 0.5 * (lo + up);
                            if sample_at(mid).arc_length_m < goal {
                                lo = mid;
                            } else {
                                up = mid;
                            }
                        }
                        up
                    }
                };
                let at_fraction = (time / hi).clamp(0.0, 1.0) * boundary;
                let angle_rad = if mode == 2 {
                    let position = sample_at(at_fraction * duration).position;
                    (14.0 - position.y_m).atan2(18.0 - position.x_m)
                } else {
                    1.2
                };
                keyframes.push(RotationKeyframe {
                    at_fraction,
                    angle_rad,
                    max_turn_rate_rad_s: Some(3.0),
                    max_turn_acceleration_rad_s2: None,
                });
            }
            let heading = HeadingSpec {
                start_heading_rad: -0.25,
                keyframes,
                face_travel: false,
                max_angular_velocity_rad_s: f64::INFINITY,
                max_angular_acceleration_rad_s2: f64::INFINITY,
                initial_angular_velocity_rad_s: 0.0,
                no_narrow_turns: false,
                planned_aims: Vec::new(),
                rotation_locks: Vec::new(),
                free_heading: false,
                module_speed: None,
            }
            .normalized();
            compute_heading_profile(&times, &directions, &heading).headings_rad
        };
        let mut output = Vec::with_capacity(count * 5);
        for index in 0..count {
            output.extend_from_slice(&[
                times[index],
                positions[index].x_m,
                positions[index].y_m,
                headings[index],
                speeds[index],
            ]);
        }
        output
    }

    fn assert_preview_bits(actual: &[f64], expected: &[f64], mode: u8) {
        assert_eq!(actual.len(), expected.len());
        assert!(!actual.is_empty());
        for (index, (actual, expected)) in actual.iter().zip(expected).enumerate() {
            assert_eq!(
                actual.to_bits(),
                expected.to_bits(),
                "mode {mode}, field {index}"
            );
        }
        if mode != 0 && actual.len() > 10 {
            assert!(
                actual
                    .as_chunks::<5>()
                    .0
                    .iter()
                    .any(|sample| (sample[3] + 0.25).abs() > 0.01),
                "the requested heading mode must affect the output"
            );
        }
    }

    fn assert_reactive_motion(actual: &[f64], expected: &[f64]) {
        assert_eq!(actual.len(), expected.len());
        for (index, (actual, expected)) in actual.iter().zip(expected).enumerate() {
            if index % 5 != 3 {
                assert!((actual - expected).abs() < 1e-9, "motion field {index}");
            }
        }
    }

    fn assert_legacy_motion_bits(actual: &[f64], legacy: &[f64], mode: u8) {
        assert_eq!(actual.len(), legacy.len());
        for (index, (actual, legacy)) in actual.iter().zip(legacy).enumerate() {
            if index % 5 != 3 || mode == 0 || mode == 3 {
                assert_eq!(
                    actual.to_bits(),
                    legacy.to_bits(),
                    "mode {mode}, field {index}"
                );
            }
        }
    }

    fn preview_oracle_constraints() -> TrajectoryConstraints {
        TrajectoryConstraints {
            max_velocity_mps: 3.5,
            max_acceleration_mps2: 2.5,
            max_centripetal_mps2: 2.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.5,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        }
    }

    #[test]
    fn preview_preparation_preserves_motion_and_uses_native_waypoint_times() {
        let xs = [1.0, 5.0, 9.0, 13.0];
        let ys = [4.0, 6.0, 2.0, 4.0];
        let points = waypoints_of(&xs, &ys);
        let modes = [
            SegmentMode::Smooth,
            SegmentMode::Straight,
            SegmentMode::Smooth,
        ];
        let spline = Spline::fit_with_tangents(&points, &[None; 4], &modes).unwrap();
        for mode in 0..4 {
            let trajectory = if mode == 3 {
                Trajectory::build_differential(
                    &spline,
                    preview_oracle_constraints(),
                    50,
                    &[],
                    0.6,
                    &HeadingSpec::face_travel(-0.25),
                )
            } else {
                Trajectory::build(
                    &spline,
                    preview_oracle_constraints(),
                    50,
                    &HeadingSpec::hold(-0.25),
                )
            };
            for count in [2, 240, 10_000] {
                let has_keyframe = mode == 1 || mode == 2;
                let actual = plan_preview_checked(
                    &xs,
                    &ys,
                    3.5,
                    2.5,
                    2.0,
                    count as f64,
                    &[0, 1, 0],
                    &[],
                    &[],
                    -0.25,
                    0.0,
                    0.5,
                    u8::from(mode == 3),
                    0.6,
                    if has_keyframe { &[1] } else { &[] },
                    &[0.5],
                    &[1.2],
                    &[3.0],
                    &[u8::from(mode == 2)],
                    &[18.0],
                    &[14.0],
                )
                .unwrap();
                let expected = legacy_preview_encoding(
                    |time| trajectory.sample(time),
                    trajectory.duration_s(),
                    count,
                    &points,
                    mode,
                    Some(trajectory.spline_knot_times_s(&[1], 50).unwrap()[0]),
                    Some(&|fraction| trajectory.time_at_distance_fraction(fraction)),
                );
                if mode == 2 {
                    assert_reactive_motion(&actual, &expected);
                } else {
                    assert_preview_bits(&actual, &expected, mode);
                }
                let legacy = legacy_preview_encoding(
                    |time| trajectory.sample(time),
                    trajectory.duration_s(),
                    count,
                    &points,
                    mode,
                    None,
                    None,
                );
                if mode == 2 {
                    assert_reactive_motion(&actual, &legacy);
                } else {
                    assert_legacy_motion_bits(&actual, &legacy, mode);
                }
            }
        }
    }

    /// The plan the runtime makes of a route of one group: its curve shaped
    /// first, then its route planned through it.
    fn plan_shaped(
        config: &ReplannerConfig,
        from: Point2d,
    ) -> (tempo_core::trajectory::Trajectory, Vec<f64>) {
        let mut configs = [config.clone()];
        configs[0].curve = Some(Vec::new());
        let _ =
            tempo_core::auto_runtime::prepare_junction_plans(&mut configs, &[from], &[0.0], None);
        Replanner::plan_route_cached_with_waypoints(&configs[0], from, None).unwrap()
    }

    fn preview_oracle_config(pack: &Arc<GamePack>, mode: u8) -> ReplannerConfig {
        ReplannerConfig {
            pack: Arc::clone(pack),
            alliance: Alliance::Blue,
            robot_radius_m: 0.3,
            obstacle_margin_m: tempo_core::clearance_margin::DEFAULT_MARGIN_M,
            robot_footprint: None,
            constraints: preview_oracle_constraints(),
            gains: FollowerGains::defaults(),
            heading: if mode == 3 {
                HeadingSpec::face_travel(-0.25)
            } else {
                HeadingSpec::hold(-0.25)
            },
            end_position: Point2d::new(18.0, 10.0),
            settings: ReplanSettings::default(),
            avoid_zone_mask: pack.default_avoid_mask(),
            custom_obstacles: Vec::new(),
            keep_in: Vec::new(),
            cross_order: Vec::new(),
            terrain_cross_speed_mps: Vec::new(),
            follower_kind: if mode == 3 {
                FollowerKind::Differential
            } else {
                FollowerKind::Trajectory
            },
            track_m: 0.6,
            curve_mode: SegmentMode::Smooth,
            via_points: Vec::new(),
            via_speed_caps: Vec::new(),
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        }
    }

    #[test]
    fn routed_preview_preparation_preserves_motion_and_samples_native_headings() {
        let pack_toml = r#"
[meta]
name = "PreviewPreparation"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [9.0, 4.0]
maxM = [11.0, 16.0]
alliance = "neutral"
"#;
        let handle = PackHandle::build(pack_toml, 0.3).unwrap();
        assert_eq!(handle.pack.obstacles.len(), 1);
        for mode in 0..4 {
            for scenario in 0..4 {
                let start = Point2d::new(2.0, 10.0);
                let a = Point2d::new(6.0, 3.0);
                let b = Point2d::new(14.0, 3.0);
                let end = Point2d::new(18.0, 10.0);
                let mut config = preview_oracle_config(&handle.pack, mode);
                let mut legs = Vec::new();
                let targets = if scenario == 0 {
                    json!([{"x": 18.0, "y": 10.0}])
                } else {
                    json!([
                        {"x": 6.0, "y": 3.0, "speed_cap_mps": 0.0},
                        {"x": 14.0, "y": 3.0, "speed_cap_mps": 1.0},
                        {"x": 18.0, "y": 10.0, "straight": scenario == 2,
                         "speed_cap_mps": if scenario == 3 { Some(0.0) } else { None }}
                    ])
                };
                if mode == 1 || mode == 2 {
                    let mut probe_config = config.clone();
                    if scenario != 0 {
                        probe_config.end_position = a;
                        probe_config.constraints.end_velocity_mps = 0.0;
                    }
                    let probe = plan_shaped(&probe_config, start).0;
                    let position = probe.sample(0.5 * probe.duration_s()).position;
                    config.heading.keyframes.push(RotationKeyframe {
                        at_fraction: 0.5,
                        angle_rad: if mode == 2 {
                            (14.0 - position.y_m).atan2(18.0 - position.x_m)
                        } else {
                            1.2
                        },
                        max_turn_rate_rad_s: Some(3.0),
                        max_turn_acceleration_rad_s2: None,
                    });
                }
                if scenario != 0 {
                    config.end_position = a;
                    config.constraints.end_velocity_mps = 0.0;
                    let first = plan_shaped(&config, start).0;
                    let entry_heading = first.sample(first.duration_s()).target_heading_rad;
                    config.heading = if mode == 3 {
                        HeadingSpec::face_travel(entry_heading)
                    } else {
                        HeadingSpec::hold(entry_heading)
                    };
                    legs.push(first);
                    config.end_position = end;
                    config.constraints.end_velocity_mps = if scenario == 3 { 0.0 } else { 0.5 };
                    config.via_points = vec![b];
                    config.via_speed_caps = vec![1.0];
                    if scenario == 2 {
                        config.leg_curve_modes = vec![SegmentMode::Smooth, SegmentMode::Straight];
                    }
                    legs.push(plan_shaped(&config, a).0);
                } else {
                    legs.push(plan_shaped(&config, start).0);
                }
                let timeline = PreviewTimeline::new(legs);
                let intent = if scenario == 0 {
                    vec![start, end]
                } else {
                    vec![start, a, b, end]
                };
                for count in [2, 240, 10_000] {
                    let mut request = json!({
                        "alliance": 0, "start": {"x": 2.0, "y": 10.0, "heading": -0.25},
                        "targets": targets, "constraints": {
                            "max_velocity_mps": 3.5, "max_acceleration_mps2": 2.5,
                            "max_centripetal_mps2": 2.0, "end_velocity_mps": 0.5
                        }, "drivetrain": u8::from(mode == 3), "track_m": 0.6, "samples": count
                    });
                    if mode == 1 {
                        request["keyframes"] =
                            json!([{"seg": 1, "at": 0.5, "angle": 1.2, "turn_rate": 3.0}]);
                    } else if mode == 2 {
                        request["keyframes"] =
                            json!([{"seg": 1, "at": 0.5, "aim": [18.0, 14.0], "turn_rate": 3.0}]);
                    }
                    let actual = handle
                        .plan_preview_routed_checked(&request.to_string())
                        .unwrap();
                    let expected: Vec<_> = (0..count)
                        .flat_map(|index| {
                            let time = timeline.duration_s() * index as f64 / (count - 1) as f64;
                            let state = timeline.sample(time);
                            [
                                time,
                                state.position.x_m,
                                state.position.y_m,
                                state.target_heading_rad,
                                state.velocity.magnitude(),
                            ]
                        })
                        .collect();
                    if mode == 2 {
                        assert_reactive_motion(&actual, &expected);
                    } else {
                        assert_preview_bits(&actual, &expected, mode);
                    }
                    let legacy = legacy_preview_encoding(
                        |time| timeline.sample(time),
                        timeline.duration_s(),
                        count,
                        &intent,
                        mode,
                        None,
                        None,
                    );
                    if mode == 2 {
                        assert_reactive_motion(&actual, &legacy);
                    } else {
                        assert_legacy_motion_bits(&actual, &legacy, mode);
                    }
                    if scenario == 0 && count >= 240 {
                        assert!(
                            actual
                                .as_chunks::<5>()
                                .0
                                .iter()
                                .any(|sample| (sample[2] - 10.0).abs() > 5.0),
                            "the wall must force a detour"
                        );
                    }
                    if scenario == 3 {
                        assert_eq!(actual.last().unwrap().to_bits(), 0.0f64.to_bits());
                    }
                }
            }
        }
    }

    const TOL: f64 = 1e-6;

    /// reference scan keeps the earliest equal-distance sample and clamps each
    /// waypoint boundary against its predecessor, including repeated waypoints.
    fn reference_waypoint_time_fractions(
        position_at: impl Fn(f64) -> Point2d,
        waypoints: &[Point2d],
        duration: f64,
    ) -> Vec<f64> {
        let n = waypoints.len();
        let mut fracs = vec![0.0; n];
        if n == 0 {
            return fracs;
        }
        fracs[n - 1] = 1.0;
        if duration <= 1e-9 || n <= 2 {
            return fracs;
        }
        let scan = (n.saturating_sub(1) * 60).max(120);
        for (k, wp) in waypoints.iter().enumerate().take(n - 1).skip(1) {
            let mut best_t = fracs[k - 1] * duration;
            let mut best_d2 = f64::INFINITY;
            for s in 0..=scan {
                let t = duration * (s as f64) / (scan as f64);
                let p = position_at(t);
                let dx = p.x_m - wp.x_m;
                let dy = p.y_m - wp.y_m;
                let d2 = dx * dx + dy * dy;
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_t = t;
                }
            }
            let lo = fracs[k - 1];
            fracs[k] = (best_t / duration).clamp(lo, 1.0);
        }
        fracs
    }

    #[test]
    fn waypoint_boundary_scan_preserves_reference_bits() {
        for n in [0usize, 1, 2, 3, 10, 30, 100] {
            for duration in [0.0, 1e-10, 1.0001e-9, 0.75, 13.7] {
                for shape in 0..4 {
                    let position_at = |t: f64| match shape {
                        0 => Point2d::new(t, 0.0),
                        1 => Point2d::new(t.cos(), (2.0 * t).sin()),
                        2 => Point2d::new(3.0, -2.0),
                        _ => Point2d::new((t * 4.0).floor(), 0.0),
                    };
                    let waypoints: Vec<_> = (0..n)
                        .map(|i| {
                            // Reversals and duplicates exercise the monotone
                            // clamp independently of the nearest-time search.
                            position_at(duration * ((i * 7) % n.max(1)) as f64 / n.max(1) as f64)
                        })
                        .collect();
                    let actual = waypoint_time_fractions(position_at, &waypoints, duration);
                    let reference =
                        reference_waypoint_time_fractions(position_at, &waypoints, duration);
                    assert_eq!(
                        actual.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
                        reference.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
                        "n={n}, duration={duration}, shape={shape}"
                    );
                }
            }
        }
    }

    #[test]
    fn waypoint_boundary_scan_samples_each_grid_time_once() {
        for n in [0usize, 1, 2, 3, 10, 30, 100] {
            for duration in [0.0, 1e-10, 1.0] {
                let calls = std::cell::Cell::new(0usize);
                let waypoints: Vec<_> = (0..n).map(|i| Point2d::new(i as f64, 0.0)).collect();
                waypoint_time_fractions(
                    |t| {
                        calls.set(calls.get() + 1);
                        Point2d::new(t, 0.0)
                    },
                    &waypoints,
                    duration,
                );
                let expected = if duration <= 1e-9 || n <= 2 {
                    0
                } else {
                    ((n - 1) * 60).max(120) + 1
                };
                assert_eq!(calls.get(), expected, "n={n}, duration={duration}");
            }
        }
    }

    #[test]
    fn waypoint_boundary_scan_matches_reference_on_stop_delimited_timeline() {
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 3.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let waypoints = [
            Point2d::new(1.0, 4.0),
            Point2d::new(3.0, 5.0),
            Point2d::new(6.0, 3.0),
            Point2d::new(8.0, 4.0),
            Point2d::new(6.0, 3.0),
        ];
        let build = |points: &[Point2d]| {
            Trajectory::build(
                &Spline::fit_with_tangents(points, &[], &[]).unwrap(),
                constraints,
                50,
                &HeadingSpec::hold(0.3),
            )
        };
        for timeline in [
            PreviewTimeline::new(vec![build(&waypoints)]),
            PreviewTimeline::new(vec![build(&waypoints[..3]), build(&waypoints[2..])]),
        ] {
            let duration = timeline.duration_s();
            let actual =
                waypoint_time_fractions(|t| timeline.sample(t).position, &waypoints, duration);
            let reference = reference_waypoint_time_fractions(
                |t| timeline.sample(t).position,
                &waypoints,
                duration,
            );
            assert_eq!(
                actual.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
                reference.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
            );
        }
    }

    #[test]
    fn plan_preview_ignores_only_out_of_range_keyframes() {
        let preview = |segments: &[u32], angles: &[f64]| {
            plan_preview_checked(
                &[1.0, 3.0, 6.0, 8.0],
                &[4.0, 5.0, 3.0, 4.0],
                4.0,
                3.0,
                3.0,
                200.0,
                &[],
                &[],
                &[],
                0.3,
                0.0,
                0.0,
                0,
                0.0,
                segments,
                &[],
                angles,
                &[],
                &[],
                &[],
                &[],
            )
        };
        let ordinary = preview(&[], &[]).unwrap();
        let ignored = preview(&[0, 4, u32::MAX], &[f64::NAN; 3]).unwrap();
        assert_eq!(
            ordinary.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
            ignored.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
        );
        assert!(preview(&[0, 2, u32::MAX], &[0.0, f64::NAN, 0.0]).is_err());
        let keyed = preview(&[2], &[1.5]).unwrap();
        let mixed = preview(&[0, 2, u32::MAX], &[f64::NAN, 1.5, f64::NAN]).unwrap();
        assert_eq!(
            keyed.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
            mixed.iter().map(|x| x.to_bits()).collect::<Vec<_>>()
        );
    }

    struct SwerveCase {
        name: &'static str,
        xs: Vec<f64>,
        ys: Vec<f64>,
        max_velocity_mps: f64,
        max_acceleration_mps2: f64,
        max_centripetal_mps2: f64,
        start_velocity_mps: f64,
        end_velocity_mps: f64,
    }

    /// the 4 obstacle-free swerve conformance cases (straight_12m, dogleg_via,
    /// two_vias_scurve, carry_velocity), geometry/constraints copied verbatim
    /// from `tests/fixtures/planning/cases.json`. `obstacle_detour`,
    /// `terrain_allow_crossing`, and `terrain_ordered_multicross` are excluded:
    /// `plan_preview` does no pathfinding/obstacle routing by design.
    fn swerve_cases() -> Vec<SwerveCase> {
        vec![
            SwerveCase {
                name: "straight_12m",
                xs: vec![1.0, 13.0],
                ys: vec![4.0, 4.0],
                max_velocity_mps: 4.0,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 3.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
            },
            SwerveCase {
                name: "dogleg_via",
                xs: vec![1.0, 8.0, 15.0],
                ys: vec![4.0, 5.0, 4.0],
                max_velocity_mps: 4.0,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 3.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
            },
            SwerveCase {
                name: "two_vias_scurve",
                xs: vec![1.0, 5.0, 9.0, 13.0],
                ys: vec![4.0, 6.0, 2.0, 4.0],
                max_velocity_mps: 4.0,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 3.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
            },
            SwerveCase {
                name: "carry_velocity",
                xs: vec![1.0, 13.0],
                ys: vec![4.0, 4.0],
                max_velocity_mps: 4.0,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 3.0,
                start_velocity_mps: 2.0,
                end_velocity_mps: 1.0,
            },
        ]
    }

    fn constraints_of(c: &SwerveCase) -> TrajectoryConstraints {
        TrajectoryConstraints {
            max_velocity_mps: c.max_velocity_mps,
            max_acceleration_mps2: c.max_acceleration_mps2,
            max_centripetal_mps2: c.max_centripetal_mps2,
            start_velocity_mps: c.start_velocity_mps,
            end_velocity_mps: c.end_velocity_mps,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        }
    }

    fn waypoints_of(xs: &[f64], ys: &[f64]) -> Vec<Point2d> {
        xs.iter()
            .zip(ys.iter())
            .map(|(&x, &y)| Point2d::new(x, y))
            .collect()
    }

    /// for each obstacle-free swerve case, `plan_preview`'s sampled
    /// [x, y] positions must match a
    /// native `Trajectory::build` from the identical spline/constraints, at the
    /// identical sample times, within the fixture tolerance (1e-6).
    #[test]
    fn plan_preview_matches_native_trajectory_positions_swerve() {
        const N: usize = 37;
        for c in swerve_cases() {
            let start_heading_rad = 0.0;
            let waypoints = waypoints_of(&c.xs, &c.ys);
            let spline = Spline::fit_with_tangents(&waypoints, &[], &[])
                .unwrap_or_else(|| panic!("case {}: spline fit failed", c.name));
            let native = Trajectory::build(
                &spline,
                constraints_of(&c),
                50,
                &HeadingSpec::hold(start_heading_rad),
            );

            let out = plan_preview(
                &c.xs,
                &c.ys,
                c.max_velocity_mps,
                c.max_acceleration_mps2,
                c.max_centripetal_mps2,
                N as f64,
                &[],
                &[],
                &[],
                start_heading_rad,
                c.start_velocity_mps,
                c.end_velocity_mps,
                0,
                0.0,
                &[],
                &[],
                &[],
                &[],
                &[],
                &[],
                &[],
            )
            .unwrap_or_else(|e| panic!("case {}: plan_preview failed: {:?}", c.name, e));

            assert_eq!(
                out.len(),
                N * preview_stride(),
                "case {}: unexpected output length",
                c.name
            );
            assert!(
                (native.duration_s() - out[(N - 1) * 5]).abs() < 1e-9,
                "case {}: duration mismatch (native={}, plan_preview={})",
                c.name,
                native.duration_s(),
                out[(N - 1) * 5]
            );

            for i in 0..N {
                let t = out[i * 5];
                let x = out[i * 5 + 1];
                let y = out[i * 5 + 2];
                let st = native.sample(t);
                assert!(
                    (x - st.position.x_m).abs() < TOL,
                    "case {} sample {}: x mismatch (plan_preview={}, native={})",
                    c.name,
                    i,
                    x,
                    st.position.x_m
                );
                assert!(
                    (y - st.position.y_m).abs() < TOL,
                    "case {} sample {}: y mismatch (plan_preview={}, native={})",
                    c.name,
                    i,
                    y,
                    st.position.y_m
                );
            }
        }
    }

    /// for `build_differential` (drivetrain == 1), `plan_preview` positions
    /// must match a native
    /// `Trajectory::build_differential` from identical inputs. Reuses the
    /// dogleg_via geometry so the wheel-speed-vs-curvature cap is exercised
    /// (not just a straight line).
    #[test]
    fn plan_preview_matches_native_trajectory_positions_differential() {
        const N: usize = 25;
        let xs = vec![1.0, 8.0, 15.0];
        let ys = vec![4.0, 5.0, 4.0];
        let start_heading_rad = 0.0;
        let track_m = 0.6;
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 3.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let waypoints = waypoints_of(&xs, &ys);
        let spline = Spline::fit_with_tangents(&waypoints, &[], &[]).expect("spline fit failed");
        let native = Trajectory::build_differential(
            &spline,
            constraints,
            50,
            &[],
            track_m,
            &HeadingSpec::face_travel(start_heading_rad),
        );

        let out = plan_preview(
            &xs,
            &ys,
            constraints.max_velocity_mps,
            constraints.max_acceleration_mps2,
            constraints.max_centripetal_mps2,
            N as f64,
            &[],
            &[],
            &[],
            start_heading_rad,
            constraints.start_velocity_mps,
            constraints.end_velocity_mps,
            1,
            track_m,
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
        )
        .expect("plan_preview failed (differential)");

        assert!(
            (native.duration_s() - out[(N - 1) * 5]).abs() < 1e-9,
            "differential duration mismatch (native={}, plan_preview={})",
            native.duration_s(),
            out[(N - 1) * 5]
        );

        for i in 0..N {
            let t = out[i * 5];
            let x = out[i * 5 + 1];
            let y = out[i * 5 + 2];
            let heading = out[i * 5 + 3];
            let st = native.sample(t);
            assert!(
                (x - st.position.x_m).abs() < TOL,
                "differential sample {}: x mismatch (plan_preview={}, native={})",
                i,
                x,
                st.position.x_m
            );
            assert!(
                (y - st.position.y_m).abs() < TOL,
                "differential sample {}: y mismatch (plan_preview={}, native={})",
                i,
                y,
                st.position.y_m
            );
            // differential heading is face-travel, baked straight
            // from the native trajectory's own target_heading_rad.
            assert!(
                (heading - st.target_heading_rad).abs() < TOL,
                "differential sample {}: heading mismatch (plan_preview={}, native={})",
                i,
                heading,
                st.target_heading_rad
            );
        }
    }

    /// for a swerve case with a rotation keyframe
    /// (end_rotation_90deg: straight_12m geometry plus a single end-rotation
    /// keyframe), `plan_preview`'s per-sample heading (stride index 3) must
    /// match `compute_heading_profile` run natively on the same sample
    /// times/travel-directions/HeadingSpec `plan_preview` builds internally
    /// from the kf_* inputs.
    #[test]
    fn plan_preview_matches_native_heading_profile_swerve_keyframe() {
        const N: usize = 20; // matches the end_rotation_90deg fixture's sample count
        let xs = vec![1.0, 13.0];
        let ys = vec![4.0, 4.0];
        let start_heading_rad = 0.0;
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 3.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let waypoints = waypoints_of(&xs, &ys);
        let spline = Spline::fit_with_tangents(&waypoints, &[], &[]).expect("spline fit failed");
        let native = Trajectory::build(
            &spline,
            constraints,
            50,
            &HeadingSpec::hold(start_heading_rad),
        );
        let duration = native.duration_s();

        // a single end-rotation keyframe: reach pi/2 by fraction 1.0 of the
        // only segment (segment index 1, 1-based; matches end_rotation_90deg).
        let kf_seg = vec![1u32];
        let kf_at = vec![1.0f64];
        let kf_angle = vec![std::f64::consts::FRAC_PI_2];
        let kf_turn = vec![f64::NAN];
        let kf_is_facing = vec![0u8];
        let kf_aim_x = vec![0.0f64];
        let kf_aim_y = vec![0.0f64];

        let out = plan_preview(
            &xs,
            &ys,
            constraints.max_velocity_mps,
            constraints.max_acceleration_mps2,
            constraints.max_centripetal_mps2,
            N as f64,
            &[],
            &[],
            &[],
            start_heading_rad,
            constraints.start_velocity_mps,
            constraints.end_velocity_mps,
            0,
            0.0,
            &kf_seg,
            &kf_at,
            &kf_angle,
            &kf_turn,
            &kf_is_facing,
            &kf_aim_x,
            &kf_aim_y,
        )
        .expect("plan_preview failed (end_rotation_90deg)");

        // Reconstruct the same per-sample times/travel_dirs plan_preview builds
        // internally, then the same HeadingSpec from the kf_* inputs (mirroring
        // plan_preview's own heading-overlay code above), and run
        // compute_heading_profile natively, the exact call chain plan_preview
        // delegates to.
        let mut times = Vec::with_capacity(N);
        let mut travel_dirs = Vec::with_capacity(N);
        let mut last_dir = start_heading_rad;
        for i in 0..N {
            let t = duration * (i as f64) / ((N - 1) as f64);
            let st = native.sample(t);
            let speed = st.velocity.magnitude();
            if speed > 1e-6 {
                last_dir = st.velocity.dy_m.atan2(st.velocity.dx_m);
            }
            times.push(t);
            travel_dirs.push(last_dir);
        }

        let frac_time =
            waypoint_time_fractions(|t| native.sample(t).position, &waypoints, duration);
        let mut keyframes = Vec::with_capacity(kf_seg.len());
        for j in 0..kf_seg.len() {
            let seg = kf_seg[j] as usize;
            let lo = frac_time[seg - 1];
            let hi = frac_time[seg];
            let at = kf_at[j].clamp(0.0, 1.0);
            let global_at = lo + at * (hi - lo);
            let turn = kf_turn[j];
            keyframes.push(RotationKeyframe {
                at_fraction: global_at,
                angle_rad: kf_angle[j],
                max_turn_rate_rad_s: if turn.is_finite() && turn > 0.0 {
                    Some(turn)
                } else {
                    None
                },
                max_turn_acceleration_rad_s2: None,
            });
        }
        let spec = HeadingSpec {
            start_heading_rad,
            keyframes,
            face_travel: false,
            max_angular_velocity_rad_s: f64::INFINITY,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        }
        .normalized();
        let expected = compute_heading_profile(&times, &travel_dirs, &spec).headings_rad;

        for i in 0..N {
            let heading = out[i * 5 + 3];
            assert!(
                (heading - expected[i]).abs() < TOL,
                "sample {}: heading mismatch (plan_preview={}, native compute_heading_profile={})",
                i,
                heading,
                expected[i]
            );
        }
        // the endpoint reaches pi/2, matching the end_rotation_90deg fixture's
        // last sampled heading (1.5707963267948966 rad).
        assert!(
            (out[(N - 1) * 5 + 3] - std::f64::consts::FRAC_PI_2).abs() < 1e-3,
            "end heading did not reach the pi/2 keyframe target: {}",
            out[(N - 1) * 5 + 3]
        );
    }

    /// Bonus coverage: straight_12m has no rotation keyframes, so both
    /// `plan_preview` and a native `HeadingSpec::hold` must hold the start
    /// heading at every sample.
    #[test]
    fn plan_preview_matches_native_heading_profile_straight_no_keyframes() {
        const N: usize = 20;
        let xs = vec![1.0, 13.0];
        let ys = vec![4.0, 4.0];
        let start_heading_rad = 0.0;
        let out = plan_preview(
            &xs,
            &ys,
            4.0,
            3.0,
            3.0,
            N as f64,
            &[],
            &[],
            &[],
            start_heading_rad,
            0.0,
            0.0,
            0,
            0.0,
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
        )
        .expect("plan_preview failed (straight_12m)");
        for i in 0..N {
            let heading = out[i * 5 + 3];
            assert!(
                (heading - start_heading_rad).abs() < TOL,
                "sample {}: expected held start heading, got {}",
                i,
                heading
            );
        }
    }

    // shared pack fixture

    /// minimal valid game-pack TOML, mirroring `ffi.rs`'s `minimal_pack_toml`
    /// fixture: an open 20 m field with no obstacles.
    fn minimal_pack_toml() -> &'static str {
        r#"
[meta]
name = "Test"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#
    }

    #[cfg(feature = "conformance")]
    #[test]
    fn conformance_source_fingerprint_is_sixteen_lowercase_hex_digits() {
        let fingerprint = conformance_source_fingerprint_inner();
        assert_eq!(fingerprint.len(), 16);
        assert!(fingerprint
            .bytes()
            .all(|byte| matches!(byte, b'0'..=b'9' | b'a'..=b'f')));
    }

    // PackHandle + plan_preview_routed

    #[test]
    fn routed_keep_in_resolves_mirror_h_names_and_checks_circle_clearance() {
        let pack = r#"
[meta]
name = "Keep-in"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
[[regions]]
id = "left"
mirrorH = "right"
shape = "rectangle"
minM = [0.0, 2.0]
maxM = [10.0, 5.0]
"#;
        let handle = PackHandle::build(pack, 0.2).unwrap();
        let mut request = serde_json::json!({"alliance":0, "start":{"x":2,"y":16,"heading":0},
            "targets":[{"x":8,"y":16,"keep_in":{"kind":"zone","id":"right"}}],
            "constraints":{"max_velocity_mps":2,"max_acceleration_mps2":2,"max_centripetal_mps2":2}});
        assert!(handle
            .plan_preview_routed_checked(&request.to_string())
            .is_ok());
        request["targets"][0]["keep_in"]["id"] = serde_json::json!("left");
        assert!(handle
            .plan_preview_routed_checked(&request.to_string())
            .is_err());
        request["targets"][0]["keep_in"] =
            serde_json::json!({"kind":"circle","cx":5,"cy":16,"r":4});
        let plan = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        assert!(plan
            .chunks_exact(5)
            .all(|p| (p[1] - 5.0).hypot(p[2] - 16.0) <= 3.8));
        request["targets"][0]["keep_in"]["r"] = serde_json::json!(2);
        assert!(handle
            .plan_preview_routed_checked(&request.to_string())
            .is_err());
    }

    #[test]
    fn mecanum_saturation_matches_the_shared_host_fixture() {
        use tempo_core::follower::ChassisSpeeds;
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../tests/fixtures/api/mecanumSaturation.json");
        let table: Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        for case in table["cases"].as_array().unwrap() {
            let number = |key: &str| case[key].as_f64().unwrap();
            let command = |key: &str| ChassisSpeeds {
                vx_mps: case[key][0].as_f64().unwrap(),
                vy_mps: case[key][1].as_f64().unwrap(),
                omega_rad_ps: case[key][2].as_f64().unwrap(),
            };
            let limits = tempo_core::trajectory::MecanumLimits {
                strafe_efficiency: number("efficiency"),
                turn_radius_m: number("radius"),
                margin: number("margin"),
                reactive_heading: true,
            };
            let actual = limits.limit_command(
                command("command"),
                command("previous"),
                number("dt"),
                number("speed"),
                number("acceleration"),
            );
            let expected = command("expected");
            for (a, b) in [actual.vx_mps, actual.vy_mps, actual.omega_rad_ps]
                .into_iter()
                .zip([expected.vx_mps, expected.vy_mps, expected.omega_rad_ps])
            {
                assert!((a - b).abs() < 1e-12, "{}: {a} != {b}", case["name"]);
            }
        }
    }

    #[test]
    fn reactive_mecanum_preview_preserves_heading_and_waypoints_across_groups() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let request = serde_json::json!({"alliance":2,
            "start":{"x":4.0,"y":4.0,"heading":0.0},
            "targets":[{"x":8.0,"y":4.0,"speed_cap_mps":0.0},
                {"x":12.0,"y":4.0,"speed_cap_mps":1.0},{"x":16.0,"y":4.0}],
            "constraints":{"max_velocity_mps":4.0,"max_acceleration_mps2":3.0,"max_centripetal_mps2":8.1},
            "mecanum":{"strafe_efficiency":0.8,"turn_radius_m":0.5},
            "keyframes":[{"seg":1,"at":0.0,"aim":[4.0,1004.0],"reactive":true}],"samples":3000});
        let plan = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        assert_eq!(plan.waypoint_times.len(), 4);
        assert_eq!(plan.waypoint_headings.len(), 4);
        assert!(plan.waypoint_times.windows(2).all(|pair| pair[0] < pair[1]));
        for heading in &plan.waypoint_headings[1..] {
            assert!(*heading > 1.4);
        }
        let rows: Vec<_> = plan.samples.chunks_exact(5).collect();
        assert!((rows.last().unwrap()[1] - 16.0).abs() <= 0.05);
        for pair in rows.windows(2) {
            let rate =
                tempo_core::field::wrap_pi(pair[1][3] - pair[0][3]) / (pair[1][0] - pair[0][0]);
            assert!(rate.abs() <= 8.0 + 1e-9);
        }
    }

    #[test]
    fn reactive_preview_rejoins_with_the_leg_rotation_tolerance() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let mut request = serde_json::json!({"alliance":2,
            "start":{"x":6.0,"y":6.0,"heading":0.0}, "targets":[{"x":12.0,"y":6.0}],
            "constraints":{"max_velocity_mps":4.0,"max_acceleration_mps2":3.0,"max_centripetal_mps2":8.1},
            "mecanum":{"strafe_efficiency":0.8,"turn_radius_m":0.5},
            "keyframes":[{"seg":1,"at":0.0,"until":0.8,"aim":[6.0,1006.0],"reactive":true}],"samples":1000});
        let mut profiles = Vec::new();
        for tolerance in [0.005, 2.0] {
            request["targets"][0]["tolerance"] =
                serde_json::json!({"translation_m":0.05,"rotation_rad":tolerance});
            profiles.push(
                handle
                    .plan_preview_routed_checked(&request.to_string())
                    .unwrap(),
            );
        }
        assert!(
            profiles[0]
                .chunks_exact(5)
                .zip(profiles[1].chunks_exact(5))
                .any(|(a, b)| tempo_core::field::wrap_pi(a[3] - b[3]).abs() > 0.01),
            "distinct leg tolerances must change the handoff"
        );
    }

    #[test]
    fn an_uncertifiable_planned_aim_has_no_preview() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let request = serde_json::json!({"alliance":2,
            "start":{"x":6.0,"y":6.0,"heading":0.0}, "targets":[{"x":12.0,"y":6.0}],
            "constraints":{"max_velocity_mps":4.0,"max_acceleration_mps2":3.0,"max_centripetal_mps2":8.1},
            "mecanum":{"strafe_efficiency":0.8,"turn_radius_m":0.5},
            "keyframes":[{"seg":1,"at":0.0,"aim":[6.0,1006.0],"turn_rate":0.0001}],"samples":50});
        assert!(handle
            .plan_preview_routed_checked(&request.to_string())
            .is_err());
    }

    #[test]
    fn reactive_mecanum_preview_matches_runtime_when_the_aim_saturates() {
        use tempo_core::auto_runtime::{
            route_from_json, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
        };
        use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        for (travel, locked, reactive) in [
            (0.0_f64, false, true),
            (0.7, false, true),
            (std::f64::consts::FRAC_PI_2, false, true),
            (std::f64::consts::PI, false, true),
            (0.7, true, true),
            (0.7, true, false),
        ] {
            let end = [
                6.0 + 5.0 * tempo_core::portable_math::cos(travel),
                6.0 + 5.0 * tempo_core::portable_math::sin(travel),
            ];
            let mut request = serde_json::json!({"alliance":2,
                "start":{"x":6.0,"y":6.0,"heading":0.0}, "targets":[{"x":end[0],"y":end[1]}],
                "constraints":{"max_velocity_mps":4.0,"max_acceleration_mps2":3.0,"max_centripetal_mps2":8.1},
                "mecanum":{"strafe_efficiency":0.8,"turn_radius_m":0.5},
                "keyframes":[{"seg":1,"at":0.0,"aim":[6.0,1006.0],"reactive":reactive}],"samples":6000});
            let locks = if locked {
                serde_json::json!([{"at":0.1,"kind":"lock"},{"at":0.4,"kind":"key"}])
            } else {
                serde_json::json!([])
            };
            request["targets"][0]["rotation_locks"] = locks.clone();
            let preview = handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap();
            let source = std::fs::read_to_string(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../tests/fixtures/sequencing/aim.route.json"
            ))
            .unwrap();
            let mut route: Value = serde_json::from_str(&source).unwrap();
            route["startPose"] = serde_json::json!([6.0, 6.0, 0.0]);
            route["config"]["mecanum"] =
                serde_json::json!({"strafeEfficiency":0.8,"turnRadiusM":0.5});
            route["config"]["replan"]["enabled"] = serde_json::json!(false);
            // the preview request names no chassis angular limits
            route["config"]["maxAngularVelocityRadS"] = serde_json::json!(0.0);
            route["config"]
                .as_object_mut()
                .unwrap()
                .remove("outputAngularAccelerationRadS2");
            route["segments"][0]["target"] = serde_json::json!(end);
            route["segments"][0]["constraints"] = serde_json::json!([4.0, 3.0, 8.1, 0.0, 0.0, 0.0]);
            route["segments"][0]["aims"] =
                serde_json::json!([{"kind":"TOWARD_SUPPLIER","atFraction":0.0}]);
            if !reactive {
                route["segments"][0]["aims"] = serde_json::json!([
                    {"kind":"TOWARD_POINT","x":6.0,"y":1006.0,"atFraction":0.0}]);
            }
            route["segments"][0]["rotationLocks"] = locks;
            let (mut config, start, segments) = route_from_json(&route.to_string()).unwrap();
            config.gains = FollowerGains::defaults();
            config.planning_mode = PlanningMode::Replay;
            let mut runtime = AutoRuntime::new(
                Arc::clone(&handle.pack),
                config,
                start,
                segments,
                Alliance::Blue,
            );
            assert!(runtime.warm());
            let mut pose = runtime.runtime_start_pose();
            let mut plant = SimPhysics::new(
                pose,
                SimPhysicsConfig {
                    tick_s: 0.02,
                    motor_lag_tau_s: 0.0,
                    accel_limit_mps2: 0.0,
                    odom_sigma_xy_m: 0.0,
                    odom_sigma_theta_rad: 0.0,
                    loop_jitter_sigma_s: 0.0,
                    seed: 7,
                },
            );
            let samples: Vec<_> = preview.chunks_exact(5).collect();
            for tick in 0..180 {
                let time = tick as f64 * 0.02;
                let index = samples
                    .partition_point(|row| row[0] < time)
                    .min(samples.len() - 1);
                let row = samples[index];
                assert!(
                    (row[1] - pose.x_m).abs() < 0.025 && (row[2] - pose.y_m).abs() < 0.025,
                    "travel={travel} t={time}: preview={row:?}, runtime={pose:?}"
                );
                assert!(
                    tempo_core::field::wrap_pi(row[3] - pose.theta_rad).abs() < 0.025,
                    "travel={travel} t={time}: preview={row:?}, runtime={pose:?}"
                );
                let command = loop {
                    match runtime.tick(
                        pose,
                        time,
                        AutoTickInputs {
                            aim_supplied: vec![6.0, 1006.0],
                            ..AutoTickInputs::default()
                        },
                    ) {
                        AutoTick::Command(command) => break command,
                        AutoTick::NeedsFreshInputs => continue,
                    }
                };
                pose = plant.step(command).reported_pose;
            }
        }
    }

    #[test]
    fn routed_mecanum_limits_slow_a_strafe_and_refuse_bad_values() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let mut request = serde_json::json!({"alliance": 2,
            "start": {"x": 2.0, "y": 2.0, "heading": 0.0},
            "targets": [{"x": 2.0, "y": 6.0}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 3.0,
                "max_centripetal_mps2": 3.0}});
        let duration = |request: &Value| {
            let plan = handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap();
            plan.chunks_exact(5).last().unwrap()[0]
        };
        let swerve = duration(&request);
        request["mecanum"] = serde_json::json!({"strafe_efficiency": 0.6, "turn_radius_m": 0.4});
        let mecanum = duration(&request);
        assert!(
            mecanum > swerve + 0.2,
            "mecanum {mecanum} s, swerve {swerve} s"
        );
        for bad in [
            serde_json::json!({"strafe_efficiency": 0.0}),
            serde_json::json!({"strafe_efficiency": 1.5}),
            serde_json::json!({"strafe_efficiency": 0.8, "turn_radius_m": -1.0}),
            serde_json::json!({"strafe_efficiency": 0.8, "wheels": 4}),
        ] {
            request["mecanum"] = bad;
            assert!(handle
                .plan_preview_routed_checked(&request.to_string())
                .is_err());
        }
    }

    #[test]
    fn routed_mecanum_aims_turn_with_the_wheel_speed_translation_leaves() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        for travel in [
            0.0_f64,
            0.7,
            std::f64::consts::FRAC_PI_2,
            std::f64::consts::PI,
            -std::f64::consts::FRAC_PI_2,
        ] {
            let mut request = serde_json::json!({"alliance": 2,
            "start": {"x": 6.0, "y": 4.0, "heading": 0.0},
            "targets": [{"x": 6.0+2.5*tempo_core::portable_math::cos(travel), "y": 4.0+2.5*tempo_core::portable_math::sin(travel)}],
            "constraints": {"max_velocity_mps": 4.0, "max_acceleration_mps2": 3.0,
                "max_centripetal_mps2": 3.0},
            "keyframes": [{"seg": 1, "at": 0.3, "aim": [6.0, 9.0]}],
            "samples": 4000});
            let plan = |request: &Value| {
                handle
                    .plan_preview_routed_checked(&request.to_string())
                    .unwrap()
            };
            let peak_turn = |samples: &[f64]| {
                samples
                    .chunks_exact(5)
                    .collect::<Vec<_>>()
                    .windows(2)
                    .map(|pair| {
                        tempo_core::field::wrap_pi(pair[1][3] - pair[0][3]).abs()
                            / (pair[1][0] - pair[0][0]).max(1e-12)
                    })
                    .fold(0.0_f64, f64::max)
            };
            let swerve = plan(&request);
            request["mecanum"] =
                serde_json::json!({"strafe_efficiency": 0.6, "turn_radius_m": 0.5});
            let mecanum = plan(&request);
            assert!(peak_turn(&swerve) > 20.0, "a swerve aim snaps to its point");
            let limits = tempo_core::trajectory::MecanumLimits {
                strafe_efficiency: 0.6,
                turn_radius_m: 0.5,
                margin: 0.0,
                reactive_heading: false,
            };
            let samples: Vec<_> = mecanum.chunks_exact(5).collect();
            let mut previous: Option<(f64, [f64; 4])> = None;
            for pair in samples.windows(2) {
                let (from, to) = (pair[0], pair[1]);
                let dt = to[0] - from[0];
                if dt <= 1e-9 {
                    continue;
                }
                let heading = from[3];
                let omega = tempo_core::field::wrap_pi(to[3] - heading) / dt;
                let (sine, cosine) = (
                    tempo_core::portable_math::sin(heading),
                    tempo_core::portable_math::cos(heading),
                );
                let dx = to[1] - from[1];
                let dy = to[2] - from[2];
                let distance = (dx * dx + dy * dy).sqrt();
                let vx = if distance > 1e-12 {
                    from[4] * dx / distance
                } else {
                    0.0
                };
                let vy = if distance > 1e-12 {
                    from[4] * dy / distance
                } else {
                    0.0
                };
                let wheels = limits.wheel_speeds(tempo_core::follower::ChassisSpeeds {
                    vx_mps: cosine * vx + sine * vy,
                    vy_mps: -sine * vx + cosine * vy,
                    omega_rad_ps: omega,
                });
                assert!(wheels.iter().all(|wheel| wheel.abs() <= 4.0 + 0.02));
                if let Some((time, before)) = previous {
                    if from[0] - time >= 0.02 {
                        assert!(wheels
                            .iter()
                            .zip(before)
                            .all(|(a, b)| (a - b).abs() / (from[0] - time) <= 3.0 + 0.08));
                        previous = Some((from[0], wheels));
                    }
                } else {
                    previous = Some((from[0], wheels));
                }
            }
        }
    }

    #[test]
    fn routed_mecanum_aims_from_the_start_replay_their_turn_limit() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        // an uncapped aim armed from the start with no robot angular limit:
        // a swerve preview snaps to the point, a mecanum one turns under the
        // wheel limit loop by loop, into the next leg as well
        let mut request = serde_json::json!({"alliance": 2,
            "start": {"x": 2.0, "y": 2.0, "heading": 0.0},
            "targets": [{"x": 8.0, "y": 2.0}, {"x": 8.0, "y": 7.0}],
            "constraints": {"max_velocity_mps": 4.0, "max_acceleration_mps2": 3.0,
                "max_centripetal_mps2": 3.0},
            "keyframes": [{"seg": 1, "at": 0.0, "aim": [2.0, 12.0]}],
            "samples": 3000});
        let plan = |request: &Value| {
            handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap()
        };
        let turns = |samples: &[f64]| -> Vec<f64> {
            samples
                .chunks_exact(5)
                .collect::<Vec<_>>()
                .windows(2)
                .map(|pair| {
                    tempo_core::field::wrap_pi(pair[1][3] - pair[0][3]).abs()
                        / (pair[1][0] - pair[0][0]).max(1e-12)
                })
                .collect()
        };
        let swerve = plan(&request);
        assert!(
            swerve.chunks_exact(5).next().unwrap()[3] > 1.0,
            "a swerve aim snaps from the first sample"
        );
        request["mecanum"] = serde_json::json!({"strafe_efficiency": 0.8, "turn_radius_m": 0.5});
        let mecanum = plan(&request);
        assert!(
            mecanum.chunks_exact(5).next().unwrap()[3].abs() < 1e-9,
            "a mecanum aim starts from the planned heading"
        );
        // the aim turns the robot, loop by loop, as the runtime does
        let samples: Vec<_> = mecanum.chunks_exact(5).collect();
        let turned = samples[samples.len() / 2][3];
        assert!(
            turned > 0.5,
            "halfway the aim has turned the robot to {turned} rad"
        );
        // the fastest any loop's limit allows: the wheels' 4 m/s over 0.5 m
        let fastest = turns(&mecanum).into_iter().fold(0.0_f64, f64::max);
        assert!(
            fastest <= 4.0 / 0.5 + 1e-9,
            "the preview turns at {fastest} rad/s"
        );
    }

    #[test]
    fn routed_custom_avoid_regions_change_the_route_and_preserve_endpoints() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        for region in [
            serde_json::json!({"kind":"rect", "minX":4,"minY":4,"maxX":6,"maxY":6}),
            serde_json::json!({"kind":"circle", "cx":5,"cy":5,"r":1}),
            serde_json::json!({"kind":"square", "cx":5,"cy":5,"side":2}),
        ] {
            let mut request = serde_json::json!({
                "alliance":0,
                "start":{"x":2,"y":5,"heading":0}, "targets":[{"x":8,"y":5}],
                "constraints":{"max_velocity_mps":2,"max_acceleration_mps2":2,"max_centripetal_mps2":2},
                "samples":501
            });
            let plain = handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap();
            assert!(plain
                .chunks_exact(5)
                .all(|sample| (sample[2] - 5.0).abs() < 1e-6));
            request["avoid_regions"] = serde_json::json!([region]);
            let plan = handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap();
            assert!(plan
                .chunks_exact(5)
                .any(|sample| (sample[2] - 5.0).abs() > 1.0));
            assert!(plan.chunks_exact(5).all(|sample| {
                let dx = sample[1] - 5.0;
                let dy = sample[2] - 5.0;
                if region["kind"] == "circle" {
                    dx.hypot(dy) >= 1.19
                } else {
                    // the curve rounds a corner of the box as close as its
                    // sides
                    let (dx, dy) = ((dx.abs() - 1.0).max(0.0), (dy.abs() - 1.0).max(0.0));
                    dx.hypot(dy) >= 0.19
                }
            }));
            assert_eq!(&plan[1..3], &[2.0, 5.0]);
            assert_eq!(&plan[plan.len() - 4..plan.len() - 2], &[8.0, 5.0]);
        }
    }

    #[test]
    fn routed_named_avoid_uses_pack_bounds_including_mirror_h() {
        let toml = r#"
[meta]
name = "Named avoidance"
year = 2026
version = 1
[field]
lengthM = 20
widthM = 20
origin = "alwaysBlue"
symmetry = "none"
[[regions]]
id = "left"
mirrorH = "right"
shape = "rectangle"
minM = [4, 13]
maxM = [6, 15]
alliance = "neutral"
"#;
        let handle = PackHandle::build(toml, 0.2).unwrap();
        let mut request = serde_json::json!({
            "alliance":0,"start":{"x":2,"y":6,"heading":0},"targets":[{"x":8,"y":6}],
            "constraints":{"max_velocity_mps":2,"max_acceleration_mps2":2,"max_centripetal_mps2":2},
            "avoid_regions":[{"kind":"zone","id":"right"}],"samples":501
        });
        let named = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        request["avoid_regions"] =
            serde_json::json!([{"kind":"rect","minX":4,"minY":5,"maxX":6,"maxY":7}]);
        let rect = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        assert_eq!(named, rect);
        assert!(named
            .chunks_exact(5)
            .any(|sample| (sample[2] - 6.0).abs() > 1.0));
    }

    #[test]
    fn routed_regions_reject_invalid_geometry_and_unknown_ids() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let base = serde_json::json!({"alliance":0,"start":{"x":2,"y":5,"heading":0}, "targets":[{"x":8,"y":5}],
            "constraints":{"max_velocity_mps":2,"max_acceleration_mps2":2,"max_centripetal_mps2":2}});
        for invalid in [
            serde_json::json!({"kind":"rect","minX":6,"minY":0,"maxX":4,"maxY":8}),
            serde_json::json!({"kind":"circle","cx":5,"cy":5,"r":0}),
            serde_json::json!({"kind":"circle","cx":5,"cy":5,"r":1,"extra":0}),
            serde_json::json!({"kind":"zone","id":"missing"}),
            serde_json::json!({"kind":"near","id":"missing","distM":1}),
            Value::Null,
        ] {
            let mut request = base.clone();
            request["targets"][0]["keep_in"] = invalid.clone();
            assert!(
                handle
                    .plan_preview_routed_checked(&request.to_string())
                    .is_err(),
                "{invalid}"
            );
            request = base.clone();
            request["avoid_regions"] = serde_json::json!([invalid]);
            assert!(handle
                .plan_preview_routed_checked(&request.to_string())
                .is_err());
        }
        for key in ["enable_zones", "disable_zones"] {
            for value in [
                serde_json::json!(["missing"]),
                serde_json::json!([3]),
                serde_json::json!(vec!["a"; 65]),
                Value::Null,
            ] {
                let mut request = base.clone();
                request[key] = value;
                assert!(handle
                    .plan_preview_routed_checked(&request.to_string())
                    .is_err());
            }
        }
    }

    #[test]
    fn routed_pack_avoid_overrides_use_the_pack_defaults_and_can_be_cleared() {
        let toml = r#"
[meta]
name = "Avoid"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
[[regions]]
id = "protected"
shape = "rectangle"
minM = [4.0, 4.0]
maxM = [6.0, 6.0]
effect = "avoid"
enabled = true
"#;
        let base = serde_json::json!({"alliance":0,"start":{"x":2,"y":5,"heading":0}, "targets":[{"x":8,"y":5}],
            "constraints":{"max_velocity_mps":2,"max_acceleration_mps2":2,"max_centripetal_mps2":2}});
        let handle = PackHandle::build(toml, 0.2).unwrap();
        let detour = handle
            .plan_preview_routed_checked(&base.to_string())
            .unwrap();
        assert!(detour
            .chunks_exact(5)
            .any(|sample| (sample[2] - 5.0).abs() > 1.0));
        let mut request = base.clone();
        request["disable_zones"] = serde_json::json!(["protected"]);
        let direct = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        assert!(direct
            .chunks_exact(5)
            .all(|sample| (sample[2] - 5.0).abs() < 1e-6));
        assert_eq!(
            detour,
            handle
                .plan_preview_routed_checked(&base.to_string())
                .unwrap()
        );
        let disabled =
            PackHandle::build(&toml.replace("enabled = true", "enabled = false"), 0.2).unwrap();
        assert_eq!(
            direct,
            disabled
                .plan_preview_routed_checked(&base.to_string())
                .unwrap()
        );
        request["disable_zones"] = serde_json::json!([]);
        request["enable_zones"] = serde_json::json!(["protected"]);
        assert_eq!(
            detour,
            disabled
                .plan_preview_routed_checked(&request.to_string())
                .unwrap()
        );
    }

    #[test]
    fn routed_pack_avoid_overrides_reach_the_derived_copy_of_a_zone() {
        // a rotational pack derives a second "protected" copy at [14, 16] on
        // both axes, under the same id. The route runs through that copy.
        let toml = r#"
[meta]
name = "Avoid"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "rotational"
[[regions]]
id = "protected"
shape = "rectangle"
minM = [4.0, 4.0]
maxM = [6.0, 6.0]
effect = "avoid"
enabled = true
"#;
        let base = serde_json::json!({"alliance":0,"start":{"x":12,"y":15,"heading":0}, "targets":[{"x":18,"y":15}],
            "constraints":{"max_velocity_mps":2,"max_acceleration_mps2":2,"max_centripetal_mps2":2}});
        let is_direct = |samples: &[f64]| {
            samples
                .chunks_exact(5)
                .all(|sample| (sample[2] - 15.0).abs() < 1e-6)
        };
        let handle = PackHandle::build(toml, 0.2).unwrap();
        let detour = handle
            .plan_preview_routed_checked(&base.to_string())
            .unwrap();
        assert!(!is_direct(&detour));
        let mut request = base.clone();
        request["disable_zones"] = serde_json::json!(["protected"]);
        let direct = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        assert!(is_direct(&direct));

        let disabled =
            PackHandle::build(&toml.replace("enabled = true", "enabled = false"), 0.2).unwrap();
        assert_eq!(
            direct,
            disabled
                .plan_preview_routed_checked(&base.to_string())
                .unwrap()
        );
        request["disable_zones"] = serde_json::json!([]);
        request["enable_zones"] = serde_json::json!(["protected"]);
        assert_eq!(
            detour,
            disabled
                .plan_preview_routed_checked(&request.to_string())
                .unwrap()
        );
    }

    #[test]
    fn routed_keep_in_applies_to_its_leg_only() {
        let handle = PackHandle::build(walled_pack_toml(), 0.2).unwrap();
        let request = serde_json::json!({
            "alliance": 0, "start": {"x": 2, "y": 2, "heading": 0},
            "targets": [
                {"x": 5, "y": 2, "keep_in": {"kind":"rect", "minX":1, "minY":1, "maxX":6, "maxY":3}},
                {"x": 5, "y": 8}
            ],
            "constraints": {"max_velocity_mps":2, "max_acceleration_mps2":2, "max_centripetal_mps2":2}
        });
        let plan = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        assert!((plan[plan.len() - 3] - 8.0).abs() < 1e-6);
        let mut invalid = request;
        invalid["targets"][0]["keep_in"]["maxX"] = serde_json::json!(4);
        assert!(handle
            .plan_preview_routed_checked(&invalid.to_string())
            .is_err());
    }

    #[test]
    fn routed_target_extensions_reject_invalid_dimensions_and_missing_bodies() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let base = serde_json::json!({
            "alliance":0, "start":{"x":2,"y":2,"heading":0}, "targets":[{"x":4,"y":2}],
            "footprint":{"vertices":[[-0.2,-0.2],[0.2,-0.2],[0.2,0.2],[-0.2,0.2]]},
            "constraints":{"max_velocity_mps":2,"max_acceleration_mps2":2,"max_centripetal_mps2":2}
        });
        for extension in [
            serde_json::json!({"front_m":-0.1}),
            serde_json::json!({"left_m":"bad"}),
            serde_json::json!({"right_m":null}),
            serde_json::json!({"frontM":0.1}),
            serde_json::json!([]),
            serde_json::json!(false),
        ] {
            let mut request = base.clone();
            request["targets"][0]["extension"] = extension;
            assert!(handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap_err()
                .contains("target.extension"));
        }
        for extension in [serde_json::json!({"front_m":0.1}), serde_json::Value::Null] {
            let mut request = base.clone();
            request.as_object_mut().unwrap().remove("footprint");
            request["targets"][0]["extension"] = extension;
            assert!(handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap_err()
                .contains("requires footprint.vertices"));
        }
    }

    #[test]
    fn routed_extensions_apply_from_the_assigned_leg() {
        let toml = walled_pack_toml()
            .replace("[9.0, 4.0]", "[4.0, 1.5]")
            .replace("[11.0, 16.0]", "[6.0, 20.0]");
        let handle = PackHandle::build(&toml, 0.3_f64.hypot(0.3)).unwrap();
        let mut request = serde_json::json!({
            "alliance": 0, "start": {"x":2.0, "y":0.75, "heading":0.0},
            "targets": [{"x":8.0,"y":0.75,"extension":null,"straight":true}, {"x":10.0,"y":5.0}],
            "footprint": {"vertices":[[-0.3,-0.3],[0.3,-0.3],[0.3,0.3],[-0.3,0.3]],
                          "extension":{"left_m":1.0}},
            "constraints":{"max_velocity_mps":2.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
            "samples":1001
        });
        let preview = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .expect("the retracted body fits through the first leg's passage");
        assert_eq!(preview.waypoint_times.len(), 3);
        for sample in preview
            .samples
            .chunks_exact(5)
            .filter(|s| s[0] < preview.waypoint_times[1])
        {
            assert!((sample[2] - 0.75).abs() < 1e-9);
        }
        let end = &preview.samples[preview.samples.len() - 5..];
        assert!((end[1] - 10.0).abs() < 1e-9 && (end[2] - 5.0).abs() < 1e-9);
        request["targets"][0]
            .as_object_mut()
            .unwrap()
            .remove("extension");
        assert!(
            handle
                .plan_preview_routed_checked(&request.to_string())
                .is_err(),
            "the extended body cannot cross the same passage"
        );
    }

    #[test]
    fn small_swerve_rotation_with_extension_keeps_a_narrow_route_available() {
        let pack_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml");
        let toml = std::fs::read_to_string(pack_path).unwrap();
        let half = (30.0 / 2.0 + 3.25) * 0.0254;
        let handle = PackHandle::build(&toml, half * 2.0_f64.sqrt()).unwrap();
        let request = serde_json::json!({
            "alliance": 0, "start": {"x": 1.628, "y": 7.098, "heading": 0.0},
            "targets": [
                {"x": 2.126, "y": 4.893}, {"x": 1.628, "y": 0.483},
                {"x": 7.216, "y": 1.069}, {"x": 7.492, "y": 2.902},
                {"x": 9.038, "y": 1.389}, {"x": 1.628, "y": 0.483}
            ],
            "keyframes": [{"seg": 1, "at": 1.0, "angle": -0.003}],
            "constraints": {"max_velocity_mps": 4.5, "max_acceleration_mps2": 12.0,
                            "max_centripetal_mps2": 8.1},
            "footprint": {"vertices": [[-half, -half], [half, -half], [half, half], [-half, half]],
                          "extension": {"front_m": 0.1}},
            "samples": 1501
        });
        let preview = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .expect("the footprint fits with its authored small rotation");
        assert_eq!(preview.waypoint_times.len(), 7);
        let end = &preview.samples[preview.samples.len() - 5..];
        assert!((end[1] - 1.628).abs() < 1e-6 && (end[2] - 0.483).abs() < 1e-6);
        assert!((end[3] + 0.003).abs() < 1e-9);
        let (obstacles, _) =
            handle
                .pack
                .planning_sets(Alliance::Blue, handle.pack.default_avoid_mask(), 0);
        for sample in preview.samples.chunks_exact(5) {
            let (sin, cos) = sample[3].sin_cos();
            let h = half - 1e-5;
            let outline: Vec<_> = [(-h, -h), (h + 0.1, -h), (h + 0.1, h), (-h, h)]
                .into_iter()
                .map(|(x, y)| {
                    Point2d::new(sample[1] + x * cos - y * sin, sample[2] + x * sin + y * cos)
                })
                .collect();
            let body = Shape::Polygon {
                vertices: outline.clone(),
            };
            for obstacle in &obstacles {
                let inside_point = match &obstacle.shape {
                    Shape::Rectangle { min, .. } => *min,
                    Shape::Polygon { vertices } => vertices[0],
                    Shape::Circle { center, .. } => *center,
                };
                assert!(
                    !tempo_core::geometry::point_in_shape(inside_point, &body),
                    "footprint contains {} at t={}",
                    obstacle.id,
                    sample[0]
                );
                for index in 0..outline.len() {
                    assert!(
                        !tempo_core::geometry::point_in_shape(outline[index], &obstacle.shape)
                            && !tempo_core::geometry::segment_crosses_shape(
                                outline[index],
                                outline[(index + 1) % outline.len()],
                                &obstacle.shape
                            ),
                        "footprint intersects {} at t={}",
                        obstacle.id,
                        sample[0]
                    );
                }
            }
        }
    }

    #[test]
    fn routed_aim_handoff_uses_the_resolved_heading_for_footprint_clearance() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.6_f64.hypot(0.15)).unwrap();
        let mut request = json!({
            "alliance":0,"start":{"x":2.0,"y":4.0,"heading":0.0},
            "targets":[{"x":4.0,"y":4.0,"speed_cap_mps":3.15},{"x":8.0,"y":4.0}],
            "constraints":{"max_velocity_mps":4.5,"max_acceleration_mps2":3.0,"max_centripetal_mps2":8.1},
            "footprint":{"vertices":[[-0.6,-0.15],[0.6,-0.15],[0.6,0.15],[-0.6,0.15]]},
            "avoid_regions":[{"kind":"rect","minX":5.0,"minY":4.3,"maxX":6.0,"maxY":6.0}],
            "keyframes":[{"seg":1,"at":0.0,"aim":[4.0,10.0]}],"samples":4001
        });
        let aimed = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        for sample in aimed.samples.chunks_exact(5) {
            if sample[0] < aimed.waypoint_times[1] {
                assert!((sample[3] - (10.0 - sample[2]).atan2(4.0 - sample[1])).abs() < 1e-12);
            } else {
                assert!((sample[3] - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
            }
        }
        request["keyframes"][0] = json!({"seg":1,"at":0.5,"aim":[2.5,4.1]});
        let intermediate = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        let final_heading = intermediate.samples[intermediate.samples.len() - 2];
        let exit_bearing = 0.1_f64.atan2(-1.5);
        assert!(tempo_core::field::wrap_pi(final_heading - exit_bearing).abs() < 1e-12);
    }

    #[test]
    fn routed_arrival_velocity_caps_both_sides_of_a_boundary() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let mut request = json!({
            "alliance":0,"start":{"x":1.0,"y":5.0,"heading":0.0},
            "targets":[{"x":5.0,"y":5.0,"constraints":{"end_velocity_mps":0.8}},
                {"x":9.0,"y":5.0}],
            "constraints":{"max_velocity_mps":4.5,"max_acceleration_mps2":3.0,"max_centripetal_mps2":8.1},
            "samples":4001
        });
        let receipt = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        let boundary = receipt.waypoint_times[1];
        for sample in receipt
            .samples
            .chunks_exact(5)
            .filter(|sample| (sample[0] - boundary).abs() < 0.01)
        {
            assert!(
                (sample[4] - 0.8).abs() < 0.04,
                "boundary speed {}",
                sample[4]
            );
        }
        request["targets"][1]["constraints"] = json!({"end_velocity_mps": 0.8});
        let merged = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        let boundary = merged.waypoint_times[1];
        for sample in merged
            .samples
            .chunks_exact(5)
            .filter(|sample| (sample[0] - boundary).abs() < 0.01)
        {
            assert!(
                (sample[4] - 0.8).abs() < 0.04,
                "merged boundary speed {}",
                sample[4]
            );
        }
        request["targets"][0]["speed_cap_mps"] = json!(0.0);
        let stopped = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        let boundary = stopped.waypoint_times[1];
        assert!(stopped
            .samples
            .chunks_exact(5)
            .any(|sample| (sample[0] - boundary).abs() < 0.01 && sample[4] < 0.04));
        request["targets"][0]["constraints"]["end_velocity_mps"] = json!(-1.0);
        assert!(handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .is_err());
    }

    #[test]
    fn routed_leg_limits_change_velocity_and_acceleration_without_stopping() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let mut request = json!({
            "alliance":0,"start":{"x":1.0,"y":5.0,"heading":0.0},
            "targets":[{"x":5.0,"y":5.0},{"x":9.0,"y":5.0},{"x":13.0,"y":5.0}],
            "constraints":{"max_velocity_mps":4.5,"max_acceleration_mps2":3.0,"max_centripetal_mps2":8.1},
            "samples":2001
        });
        let ordinary = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        request["targets"][1]["constraints"] =
            json!({"max_velocity_mps":1.0,"max_acceleration_mps2":0.5});
        let limited = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        assert!(
            limited.samples[limited.samples.len() - 5]
                > ordinary.samples[ordinary.samples.len() - 5] + 1.0
        );
        let lo = limited.waypoint_times[1];
        let hi = limited.waypoint_times[2];
        let slow: Vec<_> = limited
            .samples
            .chunks_exact(5)
            .filter(|s| s[0] >= lo && s[0] <= hi)
            .collect();
        assert!(slow.iter().all(|s| s[4] <= 1.0 + 1e-9 && s[4] > 0.9));
        for pair in slow.windows(2) {
            assert!(((pair[1][4] - pair[0][4]) / (pair[1][0] - pair[0][0])).abs() <= 0.5 + 1e-6);
        }
        assert!(limited
            .samples
            .chunks_exact(5)
            .any(|s| s[0] < lo && s[4] > 2.0));
        assert!(limited
            .samples
            .chunks_exact(5)
            .any(|s| s[0] > hi && s[4] > 2.0));
        let mut accelerating = request.clone();
        accelerating["targets"][0]["constraints"] = json!({"max_acceleration_mps2":0.5});
        let accelerating = handle
            .plan_preview_routed_whole(&accelerating.to_string(), true)
            .unwrap();
        let first_leg: Vec<_> = accelerating
            .samples
            .chunks_exact(5)
            .filter(|s| s[0] <= accelerating.waypoint_times[1])
            .collect();
        assert!(first_leg.iter().any(|s| s[4] > 1.1));
        for pair in first_leg.windows(2) {
            let accel = (pair[1][4] - pair[0][4]) / (pair[1][0] - pair[0][0]);
            assert!(accel.abs() <= 0.5 + 1e-6, "acceleration {accel}");
        }
        for bad in [json!(0), json!(-1), json!("fast")] {
            request["targets"][1]["constraints"]["max_velocity_mps"] = bad;
            assert!(handle
                .plan_preview_routed_checked(&request.to_string())
                .is_err());
        }
    }

    #[test]
    fn routed_late_rotation_keeps_extended_trench_legs_reachable() {
        let toml = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../assets/fields/rebuilt-2026.toml"),
        )
        .unwrap();
        for frame_inches in [26.0, 30.0] {
            let half = (frame_inches / 2.0 + 3.25) * 0.0254;
            let handle = PackHandle::build(&toml, half * 2.0_f64.sqrt()).unwrap();
            for flipped in [false, true] {
                let pose = |x, y, heading| {
                    let p = Pose2d::new(x, y, heading);
                    if flipped {
                        handle.pack.mirror_pose(p)
                    } else {
                        p
                    }
                };
                let start = pose(1.628, 7.098, 0.0);
                let points = [
                    (2.126, 4.893),
                    (6.189, 0.55),
                    (2.126, 3.023),
                    (3.169, 6.621),
                ];
                let targets: Vec<_> = points
                    .into_iter()
                    .map(|(x, y)| {
                        let p = pose(x, y, 0.0);
                        json!({"x": p.x_m, "y": p.y_m})
                    })
                    .collect();
                let mut targets = targets;
                targets[2]["break_before"] = json!(true);
                targets[3]["break_before"] = json!(true);
                let held = pose(0.0, 0.0, -0.003).theta_rad;
                let final_heading = pose(0.0, 0.0, -3.139).theta_rad;
                let request = json!({
                    "alliance": if flipped { 1 } else { 0 },
                    "start": {"x": start.x_m, "y": start.y_m, "heading": start.theta_rad},
                    "targets": targets,
                    "keyframes": [{"seg": 1, "at": 1.0, "angle": held},
                                  {"seg": 4, "at": 1.0, "angle": final_heading}],
                    "constraints": {"max_velocity_mps": 4.5, "max_acceleration_mps2": 12.0,
                                    "max_centripetal_mps2": 8.1},
                    "footprint": {"vertices": [[-half,-half],[half,-half],[half,half],[-half,half]],
                                  "extension": {"front_m": 0.2}},
                    "samples": 10001
                });
                let receipt = handle
                    .plan_preview_routed_whole(&request.to_string(), true)
                    .unwrap_or_else(|error| {
                        panic!("frame={frame_inches}, flipped={flipped}: {error}")
                    });
                assert_eq!(receipt.waypoint_times.len(), 5);
                assert!(receipt.samples.iter().all(|value| value.is_finite()));
                assert!(receipt
                    .waypoint_times
                    .windows(2)
                    .all(|times| times[1] > times[0]));
                let alliance = if flipped {
                    Alliance::Red
                } else {
                    Alliance::Blue
                };
                let (obstacles, _) =
                    handle
                        .pack
                        .planning_sets(alliance, handle.pack.default_avoid_mask(), 0);
                for sample in receipt.samples.chunks_exact(5) {
                    if sample[0] >= receipt.waypoint_times[1]
                        && sample[0] <= receipt.waypoint_times[3]
                    {
                        assert!(
                            tempo_core::field::wrap_pi(sample[3] - held).abs() < 1e-8,
                            "a later turn changed a held leg at t={}",
                            sample[0]
                        );
                    }
                    let (sin, cos) = sample[3].sin_cos();
                    let h = half - 1e-5;
                    let outline: Vec<_> = [(-h, -h), (h + 0.2, -h), (h + 0.2, h), (-h, h)]
                        .into_iter()
                        .map(|(x, y)| {
                            Point2d::new(
                                sample[1] + x * cos - y * sin,
                                sample[2] + x * sin + y * cos,
                            )
                        })
                        .collect();
                    let body = Shape::Polygon {
                        vertices: outline.clone(),
                    };
                    for point in &outline {
                        assert!(
                            point.x_m >= 0.0
                                && point.x_m <= handle.pack.length_m
                                && point.y_m >= 0.0
                                && point.y_m <= handle.pack.width_m,
                            "footprint crossed a field wall at t={}",
                            sample[0]
                        );
                    }
                    for obstacle in &obstacles {
                        let inside = match &obstacle.shape {
                            Shape::Rectangle { min, .. } => *min,
                            Shape::Polygon { vertices } => vertices[0],
                            Shape::Circle { center, .. } => *center,
                        };
                        assert!(!tempo_core::geometry::point_in_shape(inside, &body));
                        for i in 0..outline.len() {
                            assert!(
                                !tempo_core::geometry::point_in_shape(outline[i], &obstacle.shape)
                                    && !tempo_core::geometry::segment_crosses_shape(
                                        outline[i],
                                        outline[(i + 1) % outline.len()],
                                        &obstacle.shape
                                    ),
                                "footprint intersects {} at t={}",
                                obstacle.id,
                                sample[0]
                            );
                        }
                    }
                }
                let end = &receipt.samples[receipt.samples.len() - 5..];
                let expected = pose(3.169, 6.621, -3.139);
                assert!(
                    (end[1] - expected.x_m).abs() < 1e-6 && (end[2] - expected.y_m).abs() < 1e-6
                );
                assert!(tempo_core::field::wrap_pi(end[3] - expected.theta_rad).abs() < 1e-8);
                if !flipped {
                    assert_extended_route_matches_runtime(&handle, half, &receipt);
                }
            }
        }
    }

    fn assert_extended_route_matches_runtime(
        handle: &PackHandle,
        half: f64,
        receipt: &PreviewPlan,
    ) {
        use tempo_core::auto_runtime::{
            route_from_json, AutoJunction, AutoRuntime, AutoTickInputs,
        };
        let route = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../tests/fixtures/sequencing/singleLeg.route.json"),
        )
        .unwrap();
        let (mut config, _, template) = route_from_json(&route).unwrap();
        config.obstacle_margin_m = tempo_core::clearance_margin::DEFAULT_MARGIN_M;
        config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
        config.robot_radius_m = half * 2.0_f64.sqrt();
        config.footprint_vertices = vec![
            Point2d::new(-half, -half),
            Point2d::new(half, -half),
            Point2d::new(half, half),
            Point2d::new(-half, half),
        ];
        config.footprint_plain_circle = false;
        config.max_angular_velocity_rad_s = f64::INFINITY;
        // the preview request names no chassis angular acceleration either
        config.output_angular_acceleration_rad_s2 = f64::INFINITY;
        config.preplan_ahead = 4;
        config.settings.enabled = false;
        let segments = [
            (2.126, 4.893),
            (6.189, 0.55),
            (2.126, 3.023),
            (3.169, 6.621),
        ]
        .into_iter()
        .enumerate()
        .map(|(index, (x, y))| {
            let mut segment = template[0].clone();
            segment.target = Point2d::new(x, y);
            segment.constraints = TrajectoryConstraints {
                max_velocity_mps: 4.5,
                max_acceleration_mps2: 12.0,
                max_centripetal_mps2: 8.1,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            };
            segment.rotation = HeadingSpec::hold(if index == 0 { 0.0 } else { -0.003 });
            if index == 0 || index == 3 {
                segment.rotation.keyframes.push(RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: if index == 0 { -0.003 } else { -3.139 },
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
            }
            segment.extension = RobotExtension {
                front_m: 0.2,
                ..RobotExtension::none()
            };
            segment.timeout_s = (index == 2).then_some(2.0);
            segment.junction_from_previous =
                (index > 0).then_some(AutoJunction::Smooth { fraction: 1.0 });
            segment
        })
        .collect();
        let start = Pose2d::new(1.628, 7.098, 0.0);
        let mut runtime = AutoRuntime::new(
            Arc::clone(&handle.pack),
            config,
            start,
            segments,
            Alliance::Blue,
        );
        assert!(runtime.warm());
        let count = 257;
        // worker threads make the look-ahead plans, which land some ticks
        // after the ticks that ask for them
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
        for tick in 0.. {
            runtime.tick(start, tick as f64 * 0.00001, AutoTickInputs::default());
            if tick >= 3 && runtime.planned_poses_ahead(count).len() == 3 * count {
                break;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the look-ahead plans never landed"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        let mut poses = runtime.planned_poses(count);
        poses.extend(runtime.planned_poses_ahead(count));
        assert_eq!(poses.len(), 4 * count, "all four runtime groups must plan");
        for (index, pose) in poses.iter().enumerate() {
            let group = index / count;
            let fraction = (index % count) as f64 / (count - 1) as f64;
            let time = receipt.waypoint_times[group]
                + fraction * (receipt.waypoint_times[group + 1] - receipt.waypoint_times[group]);
            let (x, y, _) = state_at(&receipt.samples, time);
            assert!((x-pose.x_m).hypot(y-pose.y_m) < 0.001,
                "preview differs from runtime at group={group}, fraction={fraction}: ({x},{y}) vs {pose:?}");
        }
    }

    #[test]
    fn routed_turn_in_a_narrow_passage_still_requires_rotation_clearance() {
        let pack = walled_pack_toml()
            .replace("[9.0, 4.0]", "[4.0, 2.1]")
            .replace("[11.0, 16.0]", "[8.0, 20.0]");
        let pack = format!("{pack}\n[[field.obstacles]]\nid = \"lowerWall\"\ntype = \"rectangle\"\nminM = [4.0, 0.0]\nmaxM = [8.0, 0.8]\nalliance = \"blue\"\n");
        let half = (26.0 / 2.0 + 3.25) * 0.0254;
        let handle = PackHandle::build(&pack, half * 2.0_f64.sqrt()).unwrap();
        let mut request = json!({
            "alliance":0, "start":{"x":2.0,"y":1.45,"heading":0.0},
            "targets":[{"x":10.0,"y":1.45}],
            "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
            "footprint":{"vertices":[[-half,-half],[half,-half],[half,half],[-half,half]],"extension":{"front_m":0.2}}
        });
        assert!(handle
            .plan_preview_routed_checked(&request.to_string())
            .is_ok());
        // The outline swept over the half turn does not fit the passage, so
        // the turn is made outside it and the passage passed at one heading.
        request["keyframes"] = json!([{"seg":1,"at":1.0,"angle":-3.139}]);
        request["samples"] = json!(801);
        let samples = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        let inside: Vec<f64> = samples
            .chunks_exact(5)
            .filter(|sample| (3.2..=8.8).contains(&sample[1]))
            .map(|sample| sample[3])
            .collect();
        assert!(inside.len() > 100);
        assert!(inside.windows(2).all(|pair| pair[0] == pair[1]));
        let last = &samples[samples.len() - 5..];
        assert!((last[3] + 3.139).abs() < 1e-9);
    }

    #[test]
    fn routed_late_aim_and_capped_turn_are_local_and_sampling_independent() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        for frame in [
            json!({"seg":3,"at":1.0,"aim":[14.0,10.0]}),
            json!({"seg":3,"at":1.0,"angle":1.2,"turn_rate":0.2}),
        ] {
            let mut request = json!({
                "alliance":0, "start":{"x":2.0,"y":2.0,"heading":0.3},
                "targets":[{"x":6.0,"y":2.0},{"x":10.0,"y":2.0},{"x":14.0,"y":2.0},{"x":18.0,"y":2.0}],
                "keyframes":[frame], "samples":2001,
                "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0}
            });
            let dense = handle
                .plan_preview_routed_whole(&request.to_string(), true)
                .unwrap();
            let final_heading = dense.samples[dense.samples.len() - 2];
            for sample in dense.samples.chunks_exact(5) {
                if sample[0] <= dense.waypoint_times[2] {
                    assert!((sample[3] - 0.3).abs() < 1e-9);
                }
                if sample[0] >= dense.waypoint_times[3] {
                    assert!((sample[3] - final_heading).abs() < 1e-9);
                }
            }
            request["samples"] = json!(2);
            let sparse = handle
                .plan_preview_routed_whole(&request.to_string(), true)
                .unwrap();
            assert_eq!(dense.waypoint_times, sparse.waypoint_times);
            assert_eq!(
                &dense.samples[dense.samples.len() - 5..],
                &sparse.samples[5..]
            );
            assert!(final_heading > 0.3);
            if frame.get("turn_rate").is_some() {
                assert!(final_heading < 1.2);
            }
        }
    }

    #[test]
    fn routed_late_rotation_does_not_start_during_held_legs() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let request = json!({
            "alliance": 0, "start": {"x":2.0,"y":2.0,"heading":0.3},
            "targets": [{"x":6.0,"y":2.0},{"x":10.0,"y":2.0},{"x":14.0,"y":2.0}],
            "keyframes": [{"seg":3,"at":1.0,"angle":1.2}],
            "constraints": {"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
            "samples":401
        });
        let receipt = handle
            .plan_preview_routed_whole(&request.to_string(), true)
            .unwrap();
        for sample in receipt.samples.chunks_exact(5) {
            if sample[0] <= receipt.waypoint_times[2] {
                assert!(
                    (sample[3] - 0.3).abs() < 1e-9,
                    "rotation began before its leg at t={}",
                    sample[0]
                );
            }
        }
        assert!((receipt.samples[receipt.samples.len() - 2] - 1.2).abs() < 1e-9);
    }

    #[test]
    fn routed_rotation_keeps_the_footprint_clear_and_reaches_the_target() {
        let pack = walled_pack_toml()
            .replace("[9.0, 4.0]", "[4.0, 5.25]")
            .replace("[11.0, 16.0]", "[8.0, 6.25]");
        let handle = PackHandle::build(&pack, 0.45_f64.hypot(0.1)).unwrap();
        for (targets, keyframes) in [
            (
                serde_json::json!([{"x":10.0,"y":5.0}]),
                serde_json::json!([{"seg":1,"at":0.2,"angle":std::f64::consts::FRAC_PI_2}]),
            ),
            (
                serde_json::json!([{"x":10.0,"y":5.0}]),
                serde_json::json!([{"seg":1,"at":1.0,"angle":std::f64::consts::FRAC_PI_2}]),
            ),
            (
                serde_json::json!([{"x":3.0,"y":5.0,"speed_cap_mps":0.0},{"x":10.0,"y":5.0}]),
                serde_json::json!([{"seg":1,"at":1.0,"angle":std::f64::consts::FRAC_PI_2}]),
            ),
            (
                serde_json::json!([{"x":10.0,"y":5.0}]),
                serde_json::json!([{"seg":1,"at":0.2,"aim":[5.0,20.0]}]),
            ),
        ] {
            let request = serde_json::json!({
                "alliance":0,"start":{"x":2.0,"y":5.0,"heading":0.0},
                "targets":targets,"keyframes":keyframes,"samples":1001,
                "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":3.0,
                               "max_centripetal_mps2":3.0},
                "footprint":{"vertices":[[-0.45,-0.1],[0.45,-0.1],[0.45,0.1],[-0.45,0.1]]}
            });
            let samples = handle
                .plan_preview_routed_checked(&request.to_string())
                .expect("a clear detour exists");
            let (samples, remainder) = samples.as_chunks::<5>();
            assert!(remainder.is_empty());
            let end = samples.last().unwrap();
            assert!((end[1] - 10.0).abs() < 1e-6 && (end[2] - 5.0).abs() < 1e-6);
            let mut interior_samples = 0;
            for sample in samples {
                let (_, x, y, heading) = (sample[0], sample[1], sample[2], sample[3]);
                if x > 4.5 && x < 7.5 {
                    interior_samples += 1;
                    let reach_y = 0.45 * heading.sin().abs() + 0.1 * heading.cos().abs();
                    assert!(
                        y + reach_y <= 5.25 + 1e-6 || y - reach_y >= 6.25 - 1e-6,
                        "footprint overlaps wall at x={x}, y={y}, heading={heading}"
                    );
                }
            }
            assert!(
                interior_samples > 10,
                "the preview must drive past the wall"
            );
        }
    }

    /// the minimal pack plus one blue wall bisecting the field vertically at
    /// x ∈ [9, 11], y ∈ [4, 16]: a straight line from (2, 10) to (18, 10)
    /// crosses it, so a routed plan must detour below y = 4 (or above
    /// y = 16) while plan_preview would drive straight through.
    fn walled_pack_toml() -> &'static str {
        r#"
[meta]
name = "Walled"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []

[[field.obstacles]]
id = "wall"
type = "rectangle"
minM = [9.0, 4.0]
maxM = [11.0, 16.0]
alliance = "blue"
"#
    }

    fn routed_request(extra: &str) -> String {
        format!(
            r#"{{
                "alliance": 0,
                "start": {{"x": 2.0, "y": 10.0, "heading": 0.0}},
                "targets": [{{"x": 18.0, "y": 10.0}}],
                "constraints": {{"max_velocity_mps": 3.0,
                                 "max_acceleration_mps2": 2.0,
                                 "max_centripetal_mps2": 2.0}}{extra}
            }}"#
        )
    }

    #[test]
    fn pack_handle_overlay_json_matches_parse_pack_exactly() {
        let handle = PackHandle::build(walled_pack_toml(), 0.3).expect("valid pack");
        let pack = parse_game_pack(walled_pack_toml()).expect("valid pack");
        assert_eq!(handle.overlay_json, pack_overlay_value(&pack).to_string());
        let overlay: Value = serde_json::from_str(&handle.overlay_json).unwrap();
        assert_eq!(overlay["length"], 20.0);
        assert_eq!(overlay["shapes"].as_array().unwrap().len(), 1);
    }

    #[test]
    fn routed_preview_detours_around_the_wall_in_the_shared_flat_encoding() {
        let handle = PackHandle::build(walled_pack_toml(), 0.3).expect("valid pack");
        let flat = handle
            .plan_preview_routed_checked(&routed_request(""))
            .expect("route exists around the wall");
        assert_eq!(flat.len() % 5, 0, "stride must match preview_stride()");
        let n = flat.len() / 5;
        assert!(n >= 2);
        // Endpoints: the plan starts at the start pose and ends at the target.
        assert!((flat[1] - 2.0).abs() < 0.15 && (flat[2] - 10.0).abs() < 0.15);
        let last = &flat[(n - 1) * 5..];
        assert!((last[1] - 18.0).abs() < 0.15 && (last[2] - 10.0).abs() < 0.15);
        // time axis is monotonically increasing from 0.
        assert_eq!(flat[0], 0.0);
        for i in 1..n {
            assert!(flat[i * 5] > flat[(i - 1) * 5]);
        }
        // Routed, not straight-line: the wall spans y ∈ [4, 16] at x ∈ [9, 11],
        // so the plan must swing beyond it vertically somewhere.
        let max_dev = (0..n)
            .map(|i| (flat[i * 5 + 2] - 10.0).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_dev > 5.0,
            "expected a detour beyond the wall (|y-10| > 5), got {max_dev}"
        );
        // swerve default with no keyframes holds the start heading.
        for i in 0..n {
            assert!(flat[i * 5 + 3].abs() < TOL);
        }
    }

    #[test]
    fn routed_preview_applies_rotation_keyframes_on_the_global_time_axis() {
        let handle = PackHandle::build(walled_pack_toml(), 0.3).expect("valid pack");
        let flat = handle
            .plan_preview_routed_checked(&routed_request(
                r#", "keyframes": [{"seg": 1, "at": 1.0, "angle": 1.5707963267948966}]"#,
            ))
            .expect("route exists around the wall");
        let n = flat.len() / 5;
        assert!((flat[3]).abs() < TOL, "heading starts at start.heading");
        assert!(
            (flat[(n - 1) * 5 + 3] - std::f64::consts::FRAC_PI_2).abs() < 1e-6,
            "heading must reach the keyframe angle by the end of segment 1"
        );
    }

    #[test]
    fn routed_preview_threads_interior_targets_and_vias() {
        let handle = PackHandle::build(walled_pack_toml(), 0.3).expect("valid pack");
        // force the route below the wall through an explicit interior target.
        let request = r#"{
            "alliance": 0,
            "start": {"x": 2.0, "y": 10.0, "heading": 0.0},
            "targets": [{"x": 10.0, "y": 2.0}, {"x": 18.0, "y": 10.0}],
            "constraints": {"max_velocity_mps": 3.0,
                            "max_acceleration_mps2": 2.0,
                            "max_centripetal_mps2": 2.0}
        }"#;
        let flat = handle
            .plan_preview_routed_checked(request)
            .expect("route exists below the wall");
        let n = flat.len() / 5;
        // the plan must pass (10, 2), the interior target the author demanded.
        let nearest = (0..n)
            .map(|i| {
                let dx = flat[i * 5 + 1] - 10.0;
                let dy = flat[i * 5 + 2] - 2.0;
                (dx * dx + dy * dy).sqrt()
            })
            .fold(f64::INFINITY, f64::min);
        assert!(
            nearest < 0.25,
            "route must thread the interior target, nearest pass {nearest} m"
        );
    }

    #[test]
    fn pack_handle_and_routed_preview_reject_bad_inputs_without_panicking() {
        assert!(PackHandle::build("not toml [", 0.3).is_err());
        assert!(PackHandle::build(walled_pack_toml(), f64::NAN).is_err());
        assert!(PackHandle::build(walled_pack_toml(), -0.1).is_err());

        let handle = PackHandle::build(walled_pack_toml(), 0.3).expect("valid pack");
        for (request, why) in [
            ("{", "malformed JSON"),
            (r#"{"alliance": 0}"#, "missing start/targets/constraints"),
            (
                &routed_request(r#", "bogus": 1"#),
                "unknown top-level field",
            ),
            (
                &routed_request("").replace("\"alliance\": 0", "\"alliance\": 3"),
                "unknown alliance",
            ),
            (
                &routed_request("").replace(r#"[{"x": 18.0, "y": 10.0}]"#, "[]"),
                "empty targets",
            ),
            (
                &routed_request(r#", "keyframes": [{"seg": 2, "at": 0.5, "angle": 0.0}]"#),
                "keyframe seg beyond the last target",
            ),
            (
                &routed_request(
                    r#", "keyframes": [{"seg": 1, "at": 0.5, "angle": 0.0, "aim": [1.0, 1.0]}]"#,
                ),
                "keyframe with both angle and aim",
            ),
        ] {
            assert!(
                handle.plan_preview_routed_checked(request).is_err(),
                "must reject: {why}"
            );
        }

        // Unroutable: a target inside the wall has no legal route.
        let inside = routed_request("").replace("\"x\": 18.0", "\"x\": 10.0");
        assert!(
            handle.plan_preview_routed_checked(&inside).is_err(),
            "a target inside a hard obstacle must fail loudly, not panic"
        );
    }

    fn decode(flat: &[f64]) -> Vec<(f64, f64, f64, f64, f64)> {
        flat.chunks(5)
            .map(|c| (c[0], c[1], c[2], c[3], c[4]))
            .collect()
    }

    fn open_field_request(targets: &str, extra: &str) -> String {
        format!(
            r#"{{
                "alliance": 0,
                "start": {{"x": 2.0, "y": 2.0, "heading": 0.0}},
                "targets": {targets},
                "constraints": {{"max_velocity_mps": 3.0,
                                 "max_acceleration_mps2": 2.0,
                                 "max_centripetal_mps2": 2.0}},
                "samples": 400{extra}
            }}"#
        )
    }

    #[test]
    fn certified_junction_reuse_preserves_complete_preview_bits() {
        struct ResetReuse;
        impl Drop for ResetReuse {
            fn drop(&mut self) {
                JUNCTION_PLAN_REUSE.with(|state| state.set((true, 0, 0)));
            }
        }
        let _reset = ResetReuse;
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let mut total_reused = 0;
        let mut total_invalidated = 0;
        for variant in 0..14 {
            let mut request = json!({
                "alliance":0,"start":{"x":2.0,"y":2.0,"heading":0.2},
                "targets":[
                    {"x":6.0,"y":2.0,"constraints":{"max_velocity_mps":3.0}},
                    {"x":9.0,"y":4.0,"constraints":{"max_velocity_mps":2.8}},
                    {"x":12.0,"y":5.0,"constraints":{"max_velocity_mps":2.6}}
                ],
                "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
                "samples":601
            });
            match variant {
                1 => request["targets"][1]["straight"] = json!(true),
                2 => request["targets"][0]["speed_cap_mps"] = json!(0.0),
                3 => request["keyframes"] = json!([{"seg":1,"at":1.0,"angle":1.2}]),
                4 => request["keyframes"] = json!([{"seg":1,"at":1.0,"angle":1.2,"turn_rate":0.2}]),
                5 => request["keyframes"] = json!([{"seg":1,"at":1.0,"aim":[6.0,10.0]}]),
                6 => request["keyframes"] = json!([{"seg":2,"at":0.5,"aim":[5.0,8.0]}]),
                7 => request["targets"][0]["constraints"]["end_velocity_mps"] = json!(0.4),
                8 => request["targets"][1]["vias"] = json!([[7.0, 2.5], [8.0, 3.0]]),
                9 => {
                    request["footprint"] =
                        json!({"vertices":[[-0.4,-0.2],[0.4,-0.2],[0.4,0.2],[-0.4,0.2]]});
                    request["targets"][1]["extension"] = json!({"front_m":0.15});
                    request["keyframes"] = json!([{"seg":1,"at":1.0,"angle":0.6}]);
                }
                10 => {
                    request["targets"][1]["x"] = json!(6.0);
                    request["targets"][1]["y"] = json!(2.0);
                }
                11 => {
                    request["avoid_regions"] =
                        json!([{"kind":"rect","minX":4.0,"minY":1.8,"maxX":4.2,"maxY":2.2}])
                }
                12 => {
                    request["targets"][1]["keep_in"] =
                        json!({"kind":"rect","minX":5.0,"minY":1.0,"maxX":13.0,"maxY":6.0})
                }
                13 => {
                    request["targets"][1]["keep_in"] =
                        json!({"kind":"rect","minX":1.0,"minY":1.0,"maxX":3.0,"maxY":3.0})
                }
                _ => {}
            }
            for capture_waypoints in [false, true] {
                JUNCTION_PLAN_REUSE.with(|state| state.set((false, 0, 0)));
                let expected =
                    handle.plan_preview_routed_whole(&request.to_string(), capture_waypoints);
                JUNCTION_PLAN_REUSE.with(|state| state.set((true, 0, 0)));
                let actual =
                    handle.plan_preview_routed_whole(&request.to_string(), capture_waypoints);
                total_reused += JUNCTION_PLAN_REUSE.with(|state| state.get().1);
                total_invalidated += JUNCTION_PLAN_REUSE.with(|state| state.get().2);
                match (expected, actual) {
                    (Ok(expected), Ok(actual)) => {
                        assert_ne!(variant, 13, "an unreachable keep-in must fail");
                        assert_eq!(
                            actual
                                .samples
                                .iter()
                                .map(|x| x.to_bits())
                                .collect::<Vec<_>>(),
                            expected
                                .samples
                                .iter()
                                .map(|x| x.to_bits())
                                .collect::<Vec<_>>(),
                            "preview samples differ for variant {variant}"
                        );
                        assert_eq!(
                            actual
                                .waypoint_times
                                .iter()
                                .map(|x| x.to_bits())
                                .collect::<Vec<_>>(),
                            expected
                                .waypoint_times
                                .iter()
                                .map(|x| x.to_bits())
                                .collect::<Vec<_>>(),
                            "waypoint times differ for variant {variant}"
                        );
                        if variant == 0 {
                            assert_eq!(JUNCTION_PLAN_REUSE.with(|state| state.get().1), 3);
                        }
                    }
                    (Err(expected), Err(actual)) => {
                        assert_eq!(variant, 13, "variant {variant}: {actual}");
                        assert_eq!(actual, expected);
                    }
                    _ => panic!("reuse changed feasibility for variant {variant}"),
                }
            }
        }
        assert!(
            total_reused > 30,
            "too few certified plans exercised: {total_reused}"
        );
        assert!(
            total_invalidated > 0,
            "changed headings must invalidate prepared plans"
        );
    }

    /// a straight leg remains an exact chord after a corner; an unmarked leg rounds it.
    #[test]
    fn routed_preview_honours_a_straight_leg() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).expect("valid pack");
        let bend = |straight: bool| {
            let targets = format!(
                r#"[{{"x": 10.0, "y": 2.0}}, {{"x": 10.0, "y": 10.0, "straight": {straight}}}]"#
            );
            let flat = handle
                .plan_preview_routed_checked(&open_field_request(&targets, ""))
                .expect("routable");
            // Deviation of the second leg from the chord x = 10, well past the corner.
            decode(&flat)
                .iter()
                .filter(|(_, _, y, _, _)| *y > 3.5 && *y < 9.5)
                .map(|(_, x, _, _, _)| (x - 10.0).abs())
                .fold(0.0, f64::max)
        };
        assert!(
            bend(true) < 1e-6,
            "straight leg must be the chord, deviated {}",
            bend(true)
        );
        assert!(
            bend(false) > 1e-3,
            "a smooth leg rounds the corner, deviated {}",
            bend(false)
        );
    }

    #[test]
    fn routed_mixed_curve_styles_keep_both_smooth_neighbors() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        let mut request: serde_json::Value = serde_json::from_str(&open_field_request(
            r#"[{"x":6.0,"y":2.0},{"x":6.0,"y":6.0,"straight":true},{"x":10.0,"y":6.0}]"#,
            "",
        ))
        .unwrap();
        request["samples"] = serde_json::json!(4000);
        let receipt = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        let times = &receipt.waypoint_times;
        assert_eq!(times.len(), 4);
        let samples = decode(&receipt.samples);
        for (lo, hi, baseline) in [(times[0], times[1], 2.0), (times[2], times[3], 6.0)] {
            let deviation = samples
                .iter()
                .filter(|(t, ..)| *t > lo && *t < hi)
                .map(|(_, _, y, _, _)| (y - baseline).abs())
                .fold(0.0, f64::max);
            assert!(
                deviation > 0.1,
                "a neighboring Smooth leg became straight: {deviation}"
            );
        }
        for (_, x, _, _, _) in samples
            .iter()
            .filter(|(t, ..)| *t >= times[1] && *t <= times[2])
        {
            assert!((x - 6.0).abs() < 1e-9, "the selected Straight leg curved");
        }
    }

    /// `speed_cap_mps: 0` on an interior target brings the robot to rest there.
    #[test]
    fn routed_preview_honours_a_stop_at_an_interior_target() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).expect("valid pack");
        let min_speed_near_stop = |cap: &str| {
            let targets = format!(r#"[{{"x": 10.0, "y": 2.0{cap}}}, {{"x": 18.0, "y": 2.0}}]"#);
            let flat = handle
                .plan_preview_routed_checked(&open_field_request(&targets, ""))
                .expect("routable");
            decode(&flat)
                .iter()
                .filter(|(_, x, _, _, _)| (x - 10.0).abs() < 0.3)
                .map(|(_, _, _, _, v)| *v)
                .fold(f64::INFINITY, f64::min)
        };
        assert!(min_speed_near_stop(r#", "speed_cap_mps": 0.0"#) < 0.05);
        assert!(
            min_speed_near_stop("") > 0.5,
            "without a cap the robot carries speed through"
        );
    }

    /// a footprint is accepted and shapes the plan; a malformed one is rejected.
    #[test]
    fn routed_preview_accepts_a_robot_footprint() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).expect("valid pack");
        let footprint = r#", "footprint": {"vertices": [[-0.4, -0.4], [0.4, -0.4], [0.4, 0.4], [-0.4, 0.4]],
                                          "extension": {"front_m": 0.3}}"#;
        let one = r#"[{"x": 18.0, "y": 2.0}]"#;
        let flat = handle
            .plan_preview_routed_checked(&open_field_request(one, footprint))
            .expect("a footprint on an open field still routes");
        assert!(decode(&flat).len() >= 2);
        for (bad, why) in [
            (
                r#", "footprint": {"vertices": [[0.0, 0.0], [1.0, 0.0]]}"#,
                "two vertices",
            ),
            (
                r#", "footprint": {"vertices": [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]], "bogus": 1}"#,
                "unknown field",
            ),
            (
                r#", "footprint": {"vertices": [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]], "extension": {"front_m": "x"}}"#,
                "non-numeric extension",
            ),
        ] {
            assert!(
                handle
                    .plan_preview_routed_checked(&open_field_request(one, bad))
                    .is_err(),
                "must reject: {why}"
            );
        }
    }

    /// the preview's state at global time `t`, linear in time between the two
    /// bracketing samples: `(x, y, heading)`.
    fn state_at(flat: &[f64], t: f64) -> (f64, f64, f64) {
        let n = flat.len() / 5;
        let duration = flat[(n - 1) * 5];
        let dt = duration / (n - 1) as f64;
        let k = ((t / dt).floor().max(0.0) as usize).min(n - 2);
        let (lo, hi) = (&flat[k * 5..k * 5 + 5], &flat[(k + 1) * 5..(k + 1) * 5 + 5]);
        let a = ((t - lo[0]) / (hi[0] - lo[0])).clamp(0.0, 1.0);
        let lerp = |i: usize| lo[i] + a * (hi[i] - lo[i]);
        (lerp(1), lerp(2), lerp(3))
    }

    /// A `speed_cap_mps: 0` target is a Stop junction, which the robot never
    /// merges across: the legs on either side are separate plans, each from
    /// and to rest. The preview must draw exactly those two plans laid end to
    /// end, for a swerve and for a tank. One spline through the stop instead
    /// rounds the corner by up to 0.6 m on this right angle.
    #[test]
    fn routed_preview_ends_at_rest_when_the_last_target_is_a_stop() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).expect("valid pack");
        let request = |last_target: &str| {
            format!(
                r#"{{
                    "alliance": 0,
                    "start": {{"x": 2.0, "y": 2.0, "heading": 0.0}},
                    "targets": [{{"x": 6.0, "y": 3.0}}, {last_target}],
                    "constraints": {{"max_velocity_mps": 3.0,
                                     "max_acceleration_mps2": 2.0,
                                     "max_centripetal_mps2": 2.0,
                                     "end_velocity_mps": 0.5}},
                    "drivetrain": 0,
                    "track_m": 0.6,
                    "samples": 400
                }}"#
            )
        };
        let final_speed = |flat: &[f64]| flat[flat.len() - 1];
        let rolling = handle
            .plan_preview_routed_checked(&request(r#"{"x": 14.0, "y": 3.0}"#))
            .expect("routable");
        assert!(
            (final_speed(&rolling) - 0.5).abs() < 1e-9,
            "a route that does not end at a stop keeps the requested end velocity"
        );
        let stopping = handle
            .plan_preview_routed_checked(&request(r#"{"x": 14.0, "y": 3.0, "speed_cap_mps": 0.0}"#))
            .expect("routable");
        assert!(
            final_speed(&stopping).abs() < 1e-9,
            "a stop on the last target ends the preview at rest, got {}",
            final_speed(&stopping)
        );
    }

    #[test]
    fn routed_preview_plans_each_stop_delimited_group_on_its_own() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).expect("valid pack");
        let request = |start: &str, targets: &str, drivetrain: u8, samples: usize| {
            format!(
                r#"{{
                    "alliance": 0,
                    "start": {start},
                    "targets": {targets},
                    "constraints": {{"max_velocity_mps": 3.0,
                                     "max_acceleration_mps2": 2.0,
                                     "max_centripetal_mps2": 2.0}},
                    "drivetrain": {drivetrain},
                    "track_m": 0.6,
                    "samples": {samples}
                }}"#
            )
        };
        for drivetrain in [0u8, 1u8] {
            // East to (8, 2), stop, then north to (8, 8) by way of (10, 5).
            let combined = handle
                .plan_preview_routed_checked(&request(
                    r#"{"x": 2.0, "y": 2.0, "heading": 0.0}"#,
                    r#"[{"x": 8.0, "y": 2.0, "speed_cap_mps": 0.0},
                        {"x": 8.0, "y": 8.0, "vias": [[10.0, 5.0]]}]"#,
                    drivetrain,
                    400,
                ))
                .expect("routable");
            let first = handle
                .plan_preview_routed_checked(&request(
                    r#"{"x": 2.0, "y": 2.0, "heading": 0.0}"#,
                    r#"[{"x": 8.0, "y": 2.0}]"#,
                    drivetrain,
                    20_000,
                ))
                .expect("routable");
            let second = handle
                .plan_preview_routed_checked(&request(
                    r#"{"x": 8.0, "y": 2.0, "heading": 0.0}"#,
                    r#"[{"x": 8.0, "y": 8.0, "vias": [[10.0, 5.0]]}]"#,
                    drivetrain,
                    20_000,
                ))
                .expect("routable");
            let duration = |flat: &[f64]| flat[flat.len() - 5];
            let (d1, d2) = (duration(&first), duration(&second));
            let mut worst_m = 0.0_f64;
            let mut worst_rad = 0.0_f64;
            for (t, x, y, heading, _) in decode(&combined) {
                let (ex, ey, eh) = if t < d1 {
                    state_at(&first, t)
                } else {
                    state_at(&second, t - d1)
                };
                worst_m = worst_m.max(((x - ex).powi(2) + (y - ey).powi(2)).sqrt());
                worst_rad = worst_rad.max((heading - eh).sin().abs());
            }
            // the plans are read between samples up to 0.2 ms apart, which cuts
            // the corner at a point the plan bends at by some micrometers
            assert!(
                worst_m < 1e-5,
                "drivetrain {drivetrain}: the combined preview deviates {worst_m} m from the two \
                 plans the robot drives"
            );
            assert!(
                worst_rad < 1e-6,
                "drivetrain {drivetrain}: heading deviates {worst_rad} rad"
            );
            assert!(
                (duration(&combined) - (d1 + d2)).abs() < 1e-9,
                "drivetrain {drivetrain}: the time axis must be the two plans end to end"
            );
        }
    }

    /// the open 20 m field of `minimal_pack_toml` in the pack format that
    /// declares terrain, plus one crossable block, `bump`, spanning x 9..10 and
    /// y 1..6, so a leg along y = 2 from x = 6 to x = 14 drives through it.
    fn terrain_pack_toml() -> &'static str {
        r#"
[meta]
name = "Test"
year = 2026
version = 1

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"

[[terrain]]
id = "bump"
shape = "rectangle"
minM = [9.0, 1.0]
maxM = [10.0, 6.0]
alliance = "neutral"
"#
    }

    fn targeted_request(heading: Option<f64>) -> String {
        let mut target = json!({"xM": 9.5, "yM": 3.5});
        if let Some(heading) = heading {
            target["headingRad"] = json!(heading);
        }
        json!({
            "alliance": 0,
            "start": {"x": 2.0, "y": 2.0, "heading": 0.7},
            "targets": [{"x": 18.0, "y": 2.0, "cross": [{"id": "bump", "target": target}]}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0, "max_centripetal_mps2": 2.0},
            "samples": 400
        }).to_string()
    }

    #[test]
    fn routed_targeted_crossing_matches_native_points_and_headings() {
        let handle = PackHandle::build(terrain_pack_toml(), 0.3).unwrap();
        for required in [None, Some(0.0), Some(-0.9)] {
            let actual = handle
                .plan_preview_routed_checked(&targeted_request(required))
                .unwrap();
            let mut config = preview_oracle_config(&handle.pack, 0);
            config.constraints = TrajectoryConstraints {
                max_velocity_mps: 3.0,
                max_acceleration_mps2: 2.0,
                max_centripetal_mps2: 2.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            };
            config.heading = HeadingSpec::hold(0.7);
            config.end_position = Point2d::new(18.0, 2.0);
            config.cross_order = vec![Crossing {
                terrain_index: 0,
                allowance_m: 0.0,
                anchor: true,
                target: Some(CrossingTarget::new(Point2d::new(9.5, 3.5), required)),
            }];
            config.terrain_cross_speed_mps = vec![f64::INFINITY];
            let native = Replanner::plan_route(&config, Point2d::new(2.0, 2.0)).unwrap();
            let samples = decode(&actual);
            let nearest = samples
                .iter()
                .map(|(_, x, y, _, _)| (x - 9.5).hypot(y - 3.5))
                .fold(f64::INFINITY, f64::min);
            assert!(nearest < 0.04, "target missed by {nearest} m");
            let on_terrain: Vec<_> = samples
                .iter()
                .filter(|(_, x, _, _, _)| (8.7..=10.3).contains(x))
                .collect();
            assert!(!on_terrain.is_empty());
            for (_, _, _, heading, _) in on_terrain {
                assert!((heading - required.unwrap_or(0.7)).abs() < 1e-9);
            }
            // a robot that nears the terrain off the required heading stops
            // and turns before it, as the runtime's drive does
            let holds = holds_of(&config, &[&native]);
            assert_eq!(holds.len(), usize::from(required.is_some()));
            for (time, x, y, heading, speed) in samples {
                let Some((time, turned)) = unheld(time, &holds) else {
                    assert_eq!(speed, 0.0);
                    continue;
                };
                let expected = native.sample(time);
                assert!((x - expected.position.x_m).abs() < 1e-9);
                assert!((y - expected.position.y_m).abs() < 1e-9);
                if !turned {
                    assert!((heading - expected.target_heading_rad).abs() < 1e-9);
                }
                assert!((speed - expected.velocity.magnitude()).abs() < 1e-9);
            }
            let held: f64 = holds.iter().map(|hold| hold.1).sum();
            assert!((actual[actual.len() - 5] - native.duration_s() - held).abs() < 1e-9);
        }
    }

    #[test]
    fn routed_repeated_target_visits_keep_ordered_headings_and_clear_return_approaches() {
        let handle = PackHandle::build(terrain_pack_toml(), 0.3).unwrap();
        for second_heading in [Some(1.2), None] {
            let mut request: Value = serde_json::from_str(&targeted_request(Some(0.4))).unwrap();
            request["start"]["y"] = json!(3.5);
            request["targets"][0]["y"] = json!(3.5);
            request["samples"] = json!(4000);
            let mut second = request["targets"][0]["cross"][0].clone();
            if let Some(heading) = second_heading {
                second["target"]["headingRad"] = json!(heading);
            } else {
                second["target"]
                    .as_object_mut()
                    .unwrap()
                    .remove("headingRad");
            }
            request["targets"][0]["cross"]
                .as_array_mut()
                .unwrap()
                .push(second);
            let actual = handle
                .plan_preview_routed_checked(&request.to_string())
                .expect("two crossings have a clear return approach");
            let mut config = preview_oracle_config(&handle.pack, 0);
            config.constraints = TrajectoryConstraints {
                max_velocity_mps: 3.0,
                max_acceleration_mps2: 2.0,
                max_centripetal_mps2: 2.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            };
            config.heading = HeadingSpec::hold(0.7);
            config.end_position = Point2d::new(18.0, 3.5);
            config.cross_order = [Some(0.4), second_heading]
                .into_iter()
                .map(|heading| Crossing {
                    terrain_index: 0,
                    allowance_m: 0.0,
                    anchor: true,
                    target: Some(CrossingTarget::new(Point2d::new(9.5, 3.5), heading)),
                })
                .collect();
            config.terrain_cross_speed_mps = vec![f64::INFINITY];
            let native = Replanner::plan_route(&config, Point2d::new(2.0, 3.5)).unwrap();
            let holds = holds_of(&config, &[&native]);
            let held: f64 = holds.iter().map(|hold| hold.1).sum();
            assert!((actual[actual.len() - 5] - native.duration_s() - held).abs() < 1e-9);

            let mut inside = false;
            let mut visit_distances = Vec::<f64>::new();
            let mut previous_x = 2.0;
            for (time, x, y, heading, speed) in decode(&actual) {
                let Some((time, turned)) = unheld(time, &holds) else {
                    continue;
                };
                let expected = native.sample(time);
                assert!((x - expected.position.x_m).abs() < 1e-9);
                assert!((y - expected.position.y_m).abs() < 1e-9);
                assert!(turned || (heading - expected.target_heading_rad).abs() < 1e-9);
                assert!((speed - expected.velocity.magnitude()).abs() < 1e-9);
                let contact = (x - x.clamp(9.0, 10.0)).hypot(y - y.clamp(1.0, 6.0)) <= 0.3;
                if contact {
                    if !inside {
                        visit_distances.push(f64::INFINITY);
                    }
                    let required = if visit_distances.len() == 1 {
                        0.4
                    } else {
                        second_heading.unwrap_or(0.4)
                    };
                    assert!((heading - required).abs() < 1e-9);
                    assert!(x >= previous_x - 1e-9, "return approach crossed terrain");
                    let closest = visit_distances.last_mut().unwrap();
                    *closest = closest.min((x - 9.5).hypot(y - 3.5));
                }
                inside = contact;
                previous_x = x;
            }
            assert_eq!(visit_distances.len(), 2);
            assert!(visit_distances.iter().all(|distance| *distance < 0.02));
        }
    }

    #[test]
    fn routed_targeted_crossing_carries_heading_from_the_previous_leg() {
        let handle = PackHandle::build(terrain_pack_toml(), 0.3).unwrap();
        let mut request: Value = serde_json::from_str(&targeted_request(None)).unwrap();
        request["targets"]
            .as_array_mut()
            .unwrap()
            .insert(0, json!({"x": 6.0, "y": 2.0, "speed_cap_mps": 0.0}));
        request["keyframes"] = json!([{"seg": 1, "at": 1.0, "angle": 1.2}]);
        let actual = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        let on_terrain: Vec<_> = decode(&actual)
            .into_iter()
            .filter(|(_, x, _, _, _)| (9.0..=10.0).contains(x))
            .collect();
        assert!(!on_terrain.is_empty());
        for (_, _, _, heading, _) in on_terrain {
            assert!((heading - 1.2).abs() < 1e-9, "heading {heading}");
        }
    }

    #[test]
    fn routed_targeted_crossing_stops_at_both_junctions_like_native() {
        let handle = PackHandle::build(terrain_pack_toml(), 0.3).unwrap();
        let mut request: Value = serde_json::from_str(&targeted_request(Some(-0.9))).unwrap();
        request["targets"][0]["x"] = json!(14.0);
        request["targets"]
            .as_array_mut()
            .unwrap()
            .insert(0, json!({"x": 6.0, "y": 2.0}));
        request["targets"]
            .as_array_mut()
            .unwrap()
            .push(json!({"x": 18.0, "y": 6.0}));
        request["constraints"]["start_velocity_mps"] = json!(1.1);
        request["constraints"]["end_velocity_mps"] = json!(1.4);
        let actual = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();

        let mut config = preview_oracle_config(&handle.pack, 0);
        config.constraints = TrajectoryConstraints {
            max_velocity_mps: 3.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 2.0,
            start_velocity_mps: 1.1,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        config.heading = HeadingSpec::hold(0.7);
        config.end_position = Point2d::new(6.0, 2.0);
        let before = Replanner::plan_route(&config, Point2d::new(2.0, 2.0)).unwrap();
        config.constraints.start_velocity_mps = 0.0;
        config.end_position = Point2d::new(14.0, 2.0);
        config.cross_order = vec![Crossing {
            terrain_index: 0,
            allowance_m: 0.0,
            anchor: true,
            target: Some(CrossingTarget::new(Point2d::new(9.5, 3.5), Some(-0.9))),
        }];
        config.terrain_cross_speed_mps = vec![f64::INFINITY];
        let crossing = Replanner::plan_route(&config, Point2d::new(6.0, 2.0)).unwrap();
        config.heading =
            HeadingSpec::hold(crossing.sample(crossing.duration_s()).target_heading_rad);
        config.constraints.end_velocity_mps = 1.4;
        config.cross_order.clear();
        config.terrain_cross_speed_mps.clear();
        config.end_position = Point2d::new(18.0, 6.0);
        let after = Replanner::plan_route(&config, Point2d::new(14.0, 2.0)).unwrap();
        assert!(before.sample(before.duration_s()).velocity.magnitude() < 1e-9);
        assert!(crossing.sample(0.0).velocity.magnitude() < 1e-9);
        assert!(crossing.sample(crossing.duration_s()).velocity.magnitude() < 1e-9);
        assert!(after.sample(0.0).velocity.magnitude() < 1e-9);
        let mut crossing_config = config.clone();
        crossing_config.heading = HeadingSpec::hold(0.7);
        crossing_config.constraints.end_velocity_mps = 0.0;
        crossing_config.end_position = Point2d::new(14.0, 2.0);
        crossing_config.cross_order = vec![Crossing {
            terrain_index: 0,
            allowance_m: 0.0,
            anchor: true,
            target: Some(CrossingTarget::new(Point2d::new(9.5, 3.5), Some(-0.9))),
        }];
        crossing_config.terrain_cross_speed_mps = vec![f64::INFINITY];
        let mut holds: Vec<_> = holds_of(&crossing_config, &[&crossing])
            .into_iter()
            .map(|(at, duration, reach)| {
                (
                    at + before.duration_s(),
                    duration,
                    reach + before.duration_s(),
                )
            })
            .collect();
        holds.sort_by(|a, b| a.0.total_cmp(&b.0));
        let held: f64 = holds.iter().map(|hold| hold.1).sum();
        let native = PreviewTimeline::new(vec![before, crossing, after]);
        assert!((actual[actual.len() - 5] - native.duration_s() - held).abs() < 1e-9);
        for (time, x, y, heading, speed) in decode(&actual) {
            let Some((time, turned)) = unheld(time, &holds) else {
                assert_eq!(speed, 0.0);
                continue;
            };
            let expected = native.sample(time);
            assert!((x - expected.position.x_m).abs() < 1e-9);
            assert!((y - expected.position.y_m).abs() < 1e-9);
            assert!(turned || (heading - expected.target_heading_rad).abs() < 1e-9);
            assert!((speed - expected.velocity.magnitude()).abs() < 1e-9);
        }
    }

    #[test]
    fn heading_preserving_target_keeps_requested_endpoint_speeds() {
        let handle = PackHandle::build(terrain_pack_toml(), 0.3).unwrap();
        let mut request: Value = serde_json::from_str(&targeted_request(None)).unwrap();
        request["constraints"]["start_velocity_mps"] = json!(1.1);
        request["constraints"]["end_velocity_mps"] = json!(1.4);
        let actual = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        assert!((actual[4] - 1.1).abs() < 1e-9);
        assert!((actual[actual.len() - 1] - 1.4).abs() < 1e-9);
    }

    #[test]
    fn routed_targeted_crossing_rejects_missing_or_invalid_requirements() {
        let handle = PackHandle::build(terrain_pack_toml(), 0.3).unwrap();
        for invalid in [
            Value::Null,
            json!({}),
            json!({"xM": 9.5, "yM": 3.5, "headingRad": null}),
            json!({"xM": 9.5, "yM": "3.5"}),
            json!({"xM": 9.5, "yM": 3.5, "poseId": "center"}),
            json!({"xM": 8.0, "yM": 3.5}),
        ] {
            let mut request: Value = serde_json::from_str(&targeted_request(None)).unwrap();
            request["targets"][0]["cross"][0]["target"] = invalid;
            assert!(
                handle
                    .plan_preview_routed_checked(&request.to_string())
                    .is_err(),
                "{request}"
            );
        }
        let mut request: Value = serde_json::from_str(&targeted_request(None)).unwrap();
        request["targets"][0]["cross"][0]["id"] = json!("missing");
        assert!(handle
            .plan_preview_routed_checked(&request.to_string())
            .is_err());
        request["targets"][0]["cross"][0]["id"] = json!("bump");
        // a point aim on the leg yields to the crossing, as on the robot
        request["keyframes"] = json!([{"seg": 1, "at": 0.5, "aim": [12.0, 4.0]}]);
        assert!(handle
            .plan_preview_routed_checked(&request.to_string())
            .is_ok());
    }

    #[test]
    fn routed_targeted_crossing_does_not_drop_a_blocked_target() {
        let blocked = format!("{}\n[[obstacles]]\nid = \"blockedTarget\"\nshape = \"circle\"\ncenterM = [9.5, 3.5]\nradiusM = 0.2\nalliance = \"neutral\"\n", terrain_pack_toml());
        let handle = PackHandle::build(&blocked, 0.3).unwrap();
        assert!(handle
            .plan_preview_routed_checked(&targeted_request(None))
            .is_err());
    }

    #[test]
    fn narrow_top_lane_preview_matches_the_warmed_runtime_and_reports_clearance_repair() {
        use tempo_core::auto_runtime::{route_from_json, AutoRuntime, AutoTickInputs};
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let fixture: Value = serde_json::from_str(
            &std::fs::read_to_string(root.join("tests/fixtures/planning/narrowTurns/topLane.json"))
                .unwrap(),
        )
        .unwrap();
        let pack = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
        let handle = PackHandle::build(&pack, fixture["robot_radius_m"].as_f64().unwrap()).unwrap();
        let (config, start, segments) = route_from_json(&fixture["route"].to_string()).unwrap();
        let mut runtime = AutoRuntime::new(
            Arc::clone(&handle.pack),
            config,
            start,
            segments,
            Alliance::Blue,
        );
        assert!(runtime.warm());
        runtime.tick(start, 0.0, AutoTickInputs::default());
        for _ in 0..2 {
            let mut preview = handle
                .plan_preview_routed_with_waypoints_checked(&fixture["request"].to_string())
                .unwrap();
            assert_eq!(
                preview.take_warnings(),
                vec![fixture["warning"].as_str().unwrap()]
            );
            assert!(preview.take_warnings().is_empty());
            assert_eq!(preview.waypoint_times.len(), 2);
            for (time, x, y, heading, _) in decode(&preview.samples) {
                let expected = runtime.expected_pose(time).expect("accepted warmed plan");
                assert!((expected.x_m - x).hypot(expected.y_m - y) < 1e-9);
                assert!((expected.theta_rad - heading).abs() < 1e-9);
            }
            assert!((preview.samples[preview.samples.len() - 2] + 1.11).abs() < 1e-9);
        }
    }

    #[test]
    fn narrow_trench_preview_matches_runtime_including_point_aim_and_inside_end() {
        use tempo_core::auto_runtime::{route_from_json, AutoRuntime, AutoTickInputs};
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let pack = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
        let template =
            std::fs::read_to_string(root.join("tests/fixtures/sequencing/singleLeg.route.json"))
                .unwrap();
        let handle = PackHandle::build(&pack, 0.6222539674441618).unwrap();
        for margin in [0.0, 0.1] {
            for end in [4.7, 6.3] {
                for aim in [false, true] {
                    let footprint =
                        json!([[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]);
                    let mut route: Value = serde_json::from_str(&template).unwrap();
                    route["startPose"] = json!([2.5, 7.35, 0.0]);
                    route["config"]["planningMode"] = json!("replay");
                    route["config"]["obstacleMarginM"] = json!(margin);
                    route["config"]["robotRadiusM"] = json!(0.6222539674441618);
                    route["config"]["footprint"] = footprint.clone();
                    route["config"]["footprintPlainCircle"] = json!(false);
                    route["config"]["maxAngularVelocityRadS"] = json!(2.0);
                    route["config"]["maxAngularAccelerationRadS2"] = json!(4.0);
                    route["config"]["replan"]["enabled"] = json!(false);
                    route["segments"][0]["target"] = json!([end, 7.35]);
                    route["segments"][0]["noNarrowTurns"] = json!(true);
                    if aim {
                        route["segments"][0]["aims"] = json!([{"kind": "TOWARD_POINT", "x": end, "y": 10.0, "atFraction": 0.0}]);
                    } else {
                        route["segments"][0]["rotation"]["keyframes"] =
                            json!([[1.0, std::f64::consts::FRAC_PI_2, null]]);
                    }
                    let (config, start, segments) = route_from_json(&route.to_string()).unwrap();
                    let mut runtime = AutoRuntime::new(
                        Arc::clone(&handle.pack),
                        config,
                        start,
                        segments,
                        Alliance::Blue,
                    );
                    assert!(runtime.warm());
                    runtime.tick(start, 0.0, AutoTickInputs::default());
                    let request = json!({
                        "obstacle_margin_m": margin,
                        "alliance": 0, "start": {"x": 2.5, "y": 7.35, "heading": 0.0},
                        "targets": [{"x": end, "y": 7.35, "no_narrow_turns": true}],
                        "constraints": {"max_velocity_mps": 5.0, "max_acceleration_mps2": 6.0, "max_centripetal_mps2": 8.1},
                        "max_angular_velocity_rad_s": 2.0, "max_angular_acceleration_rad_s2": 4.0,
                        "footprint": {"vertices": footprint}, "samples": 1001,
                        "keyframes": if aim { json!([{"seg": 1, "at": 0.0, "aim": [end, 10.0]}]) }
                            else { json!([{"seg": 1, "at": 1.0, "angle": std::f64::consts::FRAC_PI_2}]) }
                    });
                    let preview = handle
                        .plan_preview_routed_checked(&request.to_string())
                        .unwrap();
                    let mut trench_heading = None::<f64>;
                    for (time, x, y, heading, _) in decode(&preview) {
                        let expected = runtime.expected_pose(time).unwrap();
                        assert!((expected.x_m - x).hypot(expected.y_m - y) < 1e-9);
                        assert!(
                            (expected.theta_rad - heading).abs() < 1e-9,
                            "aim {aim}, end {end}, t {time}: {} vs {heading}",
                            expected.theta_rad
                        );
                        if (4.03..5.225).contains(&x) {
                            if let Some(held) = trench_heading {
                                assert!(
                                    (heading - held).abs() < 1e-9,
                                    "margin {margin}, end {end}, aim {aim}, time {time}: {heading} vs {held}"
                                );
                            }
                            trench_heading = Some(heading);
                        }
                    }
                    assert!(trench_heading.is_some());
                    assert!(
                        (preview[preview.len() - 2] - std::f64::consts::FRAC_PI_2).abs() < 1e-9
                    );
                }
            }
        }
    }

    #[test]
    fn locked_trench_preview_matches_runtime() {
        use tempo_core::auto_runtime::{route_from_json, AutoRuntime, AutoTickInputs};
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let pack = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
        let template =
            std::fs::read_to_string(root.join("tests/fixtures/sequencing/singleLeg.route.json"))
                .unwrap();
        let handle = PackHandle::build(&pack, 0.6222539674441618).unwrap();
        let footprint = json!([[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]);
        for aim in [false, true] {
            let markers = json!([{"at": 0.1, "kind": "lock"}, {"at": 0.8, "kind": "key"}]);
            let mut route: Value = serde_json::from_str(&template).unwrap();
            route["startPose"] = json!([2.5, 7.35, 0.0]);
            route["config"]["planningMode"] = json!("replay");
            route["config"]["obstacleMarginM"] = json!(0.1);
            route["config"]["robotRadiusM"] = json!(0.6222539674441618);
            route["config"]["footprint"] = footprint.clone();
            route["config"]["footprintPlainCircle"] = json!(false);
            route["config"]["maxAngularVelocityRadS"] = json!(2.0);
            route["config"]["maxAngularAccelerationRadS2"] = json!(4.0);
            route["config"]["replan"]["enabled"] = json!(false);
            route["segments"][0]["target"] = json!([6.3, 7.35]);
            route["segments"][0]["rotationLocks"] = markers.clone();
            if aim {
                route["segments"][0]["aims"] =
                    json!([{"kind": "TOWARD_POINT", "x": 6.3, "y": 10.0, "atFraction": 0.0}]);
            } else {
                route["segments"][0]["rotation"]["keyframes"] =
                    json!([[0.5, 1.0, null], [1.0, std::f64::consts::FRAC_PI_2, null]]);
            }
            let (config, start, segments) = route_from_json(&route.to_string()).unwrap();
            let mut runtime = AutoRuntime::new(
                Arc::clone(&handle.pack),
                config,
                start,
                segments,
                Alliance::Blue,
            );
            let expected_warning = if aim {
                "Leg 1: an aim is inside a Rotation Lock; the Lock wins and the aim does not turn the robot until a Rotation Key."
            } else {
                "Leg 1: a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored."
            };
            assert_eq!(runtime.lock_warnings(), [expected_warning]);
            assert!(runtime.warm());
            runtime.tick(start, 0.0, AutoTickInputs::default());
            let request = json!({
                "obstacle_margin_m": 0.1,
                "alliance": 0, "start": {"x": 2.5, "y": 7.35, "heading": 0.0},
                "targets": [{"x": 6.3, "y": 7.35, "rotation_locks": markers}],
                "constraints": {"max_velocity_mps": 5.0, "max_acceleration_mps2": 6.0, "max_centripetal_mps2": 8.1},
                "max_angular_velocity_rad_s": 2.0, "max_angular_acceleration_rad_s2": 4.0,
                "footprint": {"vertices": footprint}, "samples": 1001,
                "keyframes": if aim { json!([{"seg": 1, "at": 0.0, "aim": [6.3, 10.0]}]) }
                    else { json!([{"seg": 1, "at": 0.5, "angle": 1.0},
                                  {"seg": 1, "at": 1.0, "angle": std::f64::consts::FRAC_PI_2}]) }
            });
            let mut preview = handle
                .plan_preview_routed_with_waypoints_checked(&request.to_string())
                .unwrap();
            assert!(preview
                .take_warnings()
                .iter()
                .any(|w| w == expected_warning));
            let mut held = None::<f64>;
            for (time, x, y, heading, _) in decode(&preview.samples) {
                let expected = runtime.expected_pose(time).unwrap();
                assert!((expected.x_m - x).hypot(expected.y_m - y) < 1e-9);
                if !aim {
                    assert!((expected.theta_rad - heading).abs() < 1e-9);
                }
                if (3.0..5.4).contains(&x) {
                    if let Some(held) = held {
                        assert!((heading - held).abs() < 1e-9, "aim {aim}, t {time}");
                    }
                    held = Some(heading);
                }
            }
            assert!(held.is_some());
        }
    }

    #[test]
    fn a_lock_across_waypoints_holds_and_warns_in_preview() {
        let handle = PackHandle::build(OPEN_FIELD_FOR_LOCKS, 0.45).unwrap();
        let request = json!({
            "alliance": 0, "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
            "targets": [
                {"x": 5.0, "y": 4.0, "rotation_locks": [{"at": 0.5, "kind": "lock"}]},
                {"x": 8.0, "y": 4.0},
                {"x": 11.0, "y": 4.0, "rotation_locks": [{"at": 0.4, "kind": "key"}]},
                {"x": 13.0, "y": 4.0, "rotation_locks": [{"at": 0.5, "kind": "lock"}]}
            ],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 3.0, "max_centripetal_mps2": 6.0},
            "max_angular_velocity_rad_s": 3.0, "max_angular_acceleration_rad_s2": 6.0,
            "footprint": {"vertices": [[-0.3, -0.3], [0.3, -0.3], [0.3, 0.3], [-0.3, 0.3]]},
            "samples": 801,
            "keyframes": [
                {"seg": 1, "at": 0.2, "angle": 0.8}, {"seg": 1, "at": 1.0, "angle": 1.4},
                {"seg": 2, "at": 0.5, "angle": -0.6}, {"seg": 3, "at": 1.0, "angle": 1.5}
            ]
        });
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        assert_eq!(
            preview.take_warnings(),
            vec![
                "Leg 1: a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored.",
                "Leg 2: a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored.",
                "Leg 4: a Rotation Lock is never released by a Rotation Key; the robot holds its heading to the end of the route.",
            ]
        );
        let samples = decode(&preview.samples);
        for &(_, x, _, heading, _) in &samples {
            if (3.5..9.2).contains(&x) {
                assert!((heading - 0.8).abs() < 1e-9, "x {x}: {heading}");
            }
        }
        let end = samples.last().unwrap().3;
        assert!((end - 1.5).abs() < 1e-9);
        assert!(
            handle
                .plan_preview_routed_checked(
                    &json!({"start": {"x": 2.0, "y": 4.0, "heading": 0.0},
                        "targets": [{"x": 5.0, "y": 4.0, "rotation_locks": [{"at": 2, "kind": "lock"}]}]})
                    .to_string()
                )
                .is_err()
        );
    }

    #[test]
    fn an_aim_held_by_a_lock_carries_across_the_waypoint_in_preview() {
        let handle = PackHandle::build(OPEN_FIELD_FOR_LOCKS, 0.45).unwrap();
        let request = json!({
            "alliance": 0, "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
            "targets": [
                {"x": 6.0, "y": 4.0, "rotation_locks": [{"at": 0.4, "kind": "lock"}]},
                {"x": 10.0, "y": 4.0, "rotation_locks": [{"at": 0.8, "kind": "key"}]}
            ],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 3.0, "max_centripetal_mps2": 6.0},
            "max_angular_velocity_rad_s": 3.0, "max_angular_acceleration_rad_s2": 6.0,
            "footprint": {"vertices": [[-0.3, -0.3], [0.3, -0.3], [0.3, 0.3], [-0.3, 0.3]]},
            "samples": 801,
            "keyframes": [
                {"seg": 1, "at": 0.1, "angle": 0.0},
                {"seg": 1, "at": 0.15, "aim": [6.0, 7.0]}
            ]
        });
        let preview = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        let samples = decode(&preview.samples);
        let held: Vec<f64> = samples
            .iter()
            .filter(|&&(_, x, _, _, _)| (3.7..9.1).contains(&x))
            .map(|&(_, _, _, heading, _)| heading)
            .collect();
        assert!(held.len() > 100);
        assert!(held[0] > 0.3, "the aim had turned the robot: {}", held[0]);
        for heading in &held {
            assert!((heading - held[0]).abs() < 1e-9, "{heading} vs {}", held[0]);
        }
    }

    const OPEN_FIELD_FOR_LOCKS: &str = r#"
[meta]
name = "Open field"
year = 2026
version = 1
[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "none"
"#;

    #[test]
    fn narrow_crossing_rejects_a_conflicting_fractional_heading() {
        let pack = r#"
[meta]
name = "Inside crossing"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 4
origin = "alwaysBlue"
[[terrain]]
id = "crossing"
shape = "rectangle"
minM = [4, 1.5]
maxM = [6, 2.5]
"#;
        let angle = std::f64::consts::FRAC_PI_2;
        let handle = PackHandle::build(pack, 0.6222539674441618).unwrap();
        let mut request = json!({
            "alliance": 0, "start": {"x": 5.0, "y": 2.0, "heading": angle},
            "targets": [{"x": 8.0, "y": 2.0, "no_narrow_turns": true,
                "cross": [{"id": "crossing", "target": {"xM": 5.5, "yM": 2.0, "headingRad": angle}}]}],
            "constraints": {"max_velocity_mps": 5.0, "max_acceleration_mps2": 6.0, "max_centripetal_mps2": 8.1},
            "max_angular_velocity_rad_s": 2.0, "max_angular_acceleration_rad_s2": 4.0,
            "footprint": {"vertices": [[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]},
            "keyframes": [{"seg": 1, "at": 0.5, "angle": 0.0}], "samples": 1001
        });
        let error = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap_err();
        assert!(error.starts_with("no route:"), "{error}");
        request["keyframes"][0]["angle"] = json!(angle);
        let plan = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        assert!((plan[500 * 5 + 3] - angle).abs() < 1e-9);
    }

    #[test]
    fn narrow_crossing_from_inside_terrain_aligns_before_translation_in_preview_and_runtime() {
        use tempo_core::auto_runtime::{route_from_json, AutoRuntime, AutoTickInputs};
        let pack = r#"
[meta]
name = "Inside crossing"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 4
origin = "alwaysBlue"
[[terrain]]
id = "crossing"
shape = "rectangle"
minM = [4, 1.5]
maxM = [6, 2.5]
"#;
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let mut route: Value = serde_json::from_str(
            &std::fs::read_to_string(root.join("tests/fixtures/sequencing/singleLeg.route.json"))
                .unwrap(),
        )
        .unwrap();
        let angle = std::f64::consts::FRAC_PI_2;
        let footprint = json!([[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]);
        let crossing =
            json!({"id": "crossing", "target": {"xM": 5.5, "yM": 2.0, "headingRad": angle}});
        route["startPose"] = json!([5.0, 2.0, 0.0]);
        route["config"]["planningMode"] = json!("replay");
        route["config"]["robotRadiusM"] = json!(0.6222539674441618);
        route["config"]["footprint"] = footprint.clone();
        route["config"]["footprintPlainCircle"] = json!(false);
        route["config"]["maxAngularVelocityRadS"] = json!(2.0);
        route["config"]["maxAngularAccelerationRadS2"] = json!(4.0);
        route["config"]["replan"]["enabled"] = json!(false);
        route["segments"][0]["target"] = json!([8.0, 2.0]);
        route["segments"][0]["noNarrowTurns"] = json!(true);
        route["segments"][0]["crossings"] =
            json!([{ "id": "crossing", "allowanceM": 0.0, "target": crossing["target"].clone() }]);
        let handle = PackHandle::build(pack, 0.6222539674441618).unwrap();
        let (config, start, segments) = route_from_json(&route.to_string()).unwrap();
        let mut runtime = AutoRuntime::new(
            Arc::clone(&handle.pack),
            config,
            start,
            segments,
            Alliance::Blue,
        );
        assert!(runtime.warm());
        runtime.tick(start, 0.0, AutoTickInputs::default());
        assert!(runtime.missed_segments().is_empty());
        assert!(runtime.skipped_segments().is_empty());
        let request = json!({
            "alliance": 0, "start": {"x": 5.0, "y": 2.0, "heading": 0.0},
            "targets": [{"x": 8.0, "y": 2.0, "no_narrow_turns": true, "cross": [crossing]}],
            "constraints": {"max_velocity_mps": 5.0, "max_acceleration_mps2": 6.0, "max_centripetal_mps2": 8.1},
            "max_angular_velocity_rad_s": 2.0, "max_angular_acceleration_rad_s2": 4.0,
            "footprint": {"vertices": footprint}, "samples": 1001
        });
        let preview = handle
            .plan_preview_routed_checked(&request.to_string())
            .unwrap();
        let mut crossing_samples = 0;
        for (time, x, y, heading, _) in decode(&preview) {
            let expected = runtime
                .expected_pose(time)
                .expect("warmed plan remains available");
            assert!((expected.x_m - x).hypot(expected.y_m - y) < 1e-9);
            assert!((expected.theta_rad - heading).abs() < 1e-9);
            if x > 5.0 + 1e-9 {
                assert!((heading - angle).abs() < 1e-9);
                crossing_samples += 1;
            }
        }
        assert!(crossing_samples > 20);
        let duration = preview[preview.len() - 5];
        let mut time = 0.02;
        while time < duration {
            let pose = runtime.expected_pose(time).unwrap();
            runtime.tick(pose, time, AutoTickInputs::default());
            assert!(runtime.missed_segments().is_empty(), "missed at {time}");
            assert!(runtime.skipped_segments().is_empty(), "skipped at {time}");
            let reference = runtime.current_target_state(time).unwrap();
            assert!((reference.target_heading_rad - pose.theta_rad).abs() < 1e-9);
            time += 0.02;
        }

        let (config, start, segments) = route_from_json(&route.to_string()).unwrap();
        let mut lagged = AutoRuntime::new(
            Arc::clone(&handle.pack),
            config,
            start,
            segments,
            Alliance::Blue,
        );
        assert!(lagged.warm());
        lagged.tick(start, 0.0, AutoTickInputs::default());
        let mut now = (6.0 * angle / 4.0).sqrt() + 0.02;
        let mut pose = start;
        pose.theta_rad = angle - 0.1;
        for _ in 0..5 {
            let tempo_core::auto_runtime::AutoTick::Command(command) =
                lagged.tick(pose, now, AutoTickInputs::default())
            else {
                panic!("command");
            };
            assert_eq!(command.vx_mps, 0.0);
            assert_eq!(command.vy_mps, 0.0);
            assert!(lagged.missed_segments().is_empty());
            now += 0.02;
        }
        pose.theta_rad = angle;
        lagged.tick(pose, now, AutoTickInputs::default());
        assert!(lagged.missed_segments().is_empty());
    }

    #[test]
    fn routed_mixed_curve_preview_matches_native_runtime() {
        use tempo_core::auto_runtime::{
            route_from_json, AutoJunction, AutoRuntime, AutoTickInputs,
        };

        let route_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../tests/fixtures/sequencing/singleLeg.route.json");
        let route = std::fs::read_to_string(route_path).unwrap();
        let handle = PackHandle::build(minimal_pack_toml(), 0.3).unwrap();
        for differential in [false, true] {
            for straight in [0, 1, 2] {
                let (mut config, _, template) = route_from_json(&route).unwrap();
                config.obstacle_margin_m = tempo_core::clearance_margin::DEFAULT_MARGIN_M;
                config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
                config.robot_radius_m = 0.3;
                config.preplan_ahead = 0;
                config.settings.enabled = false;
                let targets = [(6.0, 2.0), (6.0, 6.0), (10.0, 6.0)];
                let segments = targets
                    .iter()
                    .enumerate()
                    .map(|(i, &(x, y))| {
                        let mut segment = template[0].clone();
                        segment.target = Point2d::new(x, y);
                        segment.constraints = TrajectoryConstraints {
                            max_velocity_mps: 3.0,
                            max_acceleration_mps2: 2.0,
                            max_centripetal_mps2: 2.0,
                            start_velocity_mps: 0.0,
                            end_velocity_mps: 0.0,
                            max_steer_rate_radps: 0.0,
                            mecanum: None,
                            drive: None,
                        };
                        segment.curve_mode = if i == straight {
                            SegmentMode::Straight
                        } else {
                            SegmentMode::Smooth
                        };
                        segment.junction_from_previous =
                            (i > 0).then_some(AutoJunction::Smooth { fraction: 1.0 });
                        segment.follower_kind = if differential {
                            FollowerKind::Differential
                        } else {
                            FollowerKind::Trajectory
                        };
                        segment.follow_track_m = 0.6;
                        segment
                    })
                    .collect();
                let start = Pose2d::new(2.0, 2.0, 0.0);
                let mut runtime = AutoRuntime::new(
                    Arc::clone(&handle.pack),
                    config,
                    start,
                    segments,
                    Alliance::Blue,
                );
                assert!(runtime.warm());
                runtime.tick(start, 0.0, AutoTickInputs::default());
                let request = json!({
                    "alliance": 0, "start": {"x": 2.0, "y": 2.0, "heading": 0.0},
                    "targets": targets.iter().enumerate().map(|(i, &(x, y))| json!({
                        "x": x, "y": y, "straight": i == straight,
                    })).collect::<Vec<_>>(),
                    "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0, "max_centripetal_mps2": 2.0},
                    "drivetrain": u8::from(differential), "track_m": 0.6, "samples": 4000,
                });
                let preview = handle
                    .plan_preview_routed_checked(&request.to_string())
                    .unwrap();
                for (time, x, y, heading, _) in decode(&preview) {
                    let expected = runtime.expected_pose(time).unwrap();
                    assert!((expected.x_m - x).hypot(expected.y_m - y) < 1e-9,
                        "drivetrain {differential}, straight leg {straight}, time {time}: {expected:?} vs ({x}, {y}, {heading})");
                    assert!((expected.theta_rad - heading).abs() < 1e-9);
                }
            }
        }
    }

    /// a leg that carries a `.cross()` plans on its own on the robot, on both
    /// sides: `can_merge` refuses to merge a crossing leg with either
    /// neighbour. The straight entry carries full speed. The angled exit
    /// rounds its corner on the tangent drawn from the two plans on a
    /// holonomic base, and stops on a differential one, which takes no shared
    /// tangent there; the preview drives what the runtime drives.
    #[test]
    fn routed_preview_plans_a_crossing_leg_on_its_own() {
        use tempo_core::auto_runtime::{
            route_from_json, AutoCrossing, AutoJunction, AutoRuntime, AutoTickInputs,
        };
        let route = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../tests/fixtures/sequencing/singleLeg.route.json"),
        )
        .unwrap();
        let handle = PackHandle::build(terrain_pack_toml(), 0.3).unwrap();
        let start_pose = Pose2d::new(2.0, 2.0, 0.0);
        let built = |differential: bool| {
            let (mut config, _, template) = route_from_json(&route).unwrap();
            config.obstacle_margin_m = tempo_core::clearance_margin::DEFAULT_MARGIN_M;
            config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
            config.robot_radius_m = 0.3;
            config.footprint_vertices.clear();
            config.preplan_ahead = 3;
            config.settings.enabled = false;
            let segments = [(6.0, 2.0), (14.0, 2.0), (18.0, 6.0)]
                .into_iter()
                .enumerate()
                .map(|(index, (x, y))| {
                    let mut segment = template[0].clone();
                    segment.target = Point2d::new(x, y);
                    segment.constraints = TrajectoryConstraints {
                        max_velocity_mps: 3.0,
                        max_acceleration_mps2: 2.0,
                        max_centripetal_mps2: 2.0,
                        ..TrajectoryConstraints::defaults()
                    };
                    segment.junction_from_previous =
                        (index > 0).then_some(AutoJunction::Smooth { fraction: 1.0 });
                    segment.follower_kind = if differential {
                        FollowerKind::Differential
                    } else {
                        FollowerKind::Trajectory
                    };
                    segment.follow_track_m = 0.6;
                    if index == 1 {
                        segment.crossings.push(AutoCrossing {
                            id: "bump".to_owned(),
                            allowance_m: 0.0,
                            cap_mps: f64::INFINITY,
                            target: None,
                        });
                    }
                    segment
                })
                .collect();
            let mut runtime = AutoRuntime::new(
                Arc::clone(&handle.pack),
                config,
                start_pose,
                segments,
                Alliance::Blue,
            );
            assert!(runtime.warm());
            runtime.tick(start_pose, 0.0, AutoTickInputs::default());
            runtime
        };
        for differential in [false, true] {
            let mut runtime = built(differential);
            assert!(
                (runtime
                    .current_target_state(100.0)
                    .unwrap()
                    .velocity
                    .magnitude()
                    - 3.0)
                    .abs()
                    < 1e-9
            );
            let request = json!({
                "alliance": 0, "start": {"x": 2.0, "y": 2.0, "heading": 0.0},
                "targets": [{"x": 6.0, "y": 2.0}, {"x": 14.0, "y": 2.0, "cross": ["bump"]},
                    {"x": 18.0, "y": 6.0}],
                "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0,
                    "max_centripetal_mps2": 2.0},
                "drivetrain": u8::from(differential), "track_m": 0.6, "samples": 4000,
            });
            let preview = handle
                .plan_preview_routed_checked(&request.to_string())
                .unwrap();
            let mut driven = built(differential);
            let mut path = Vec::new();
            let mut time = 0.0;
            while !driven.is_complete() && time < 30.0 {
                time += 0.02;
                let pose = driven.expected_pose(time).unwrap();
                driven.tick(pose, time, AutoTickInputs::default());
                path.push(Point2d::new(pose.x_m, pose.y_m));
            }
            let samples = decode(&preview);
            for &(t, x, y, _, _) in &samples {
                let off = path
                    .windows(2)
                    .map(|pair| {
                        tempo_core::geometry::distance_point_to_segment(
                            Point2d::new(x, y),
                            pair[0],
                            pair[1],
                        )
                    })
                    .fold(f64::INFINITY, f64::min);
                assert!(
                    off < 0.01,
                    "drivetrain {differential}, time {t}: {off} m off"
                );
            }
            let ends = samples.last().unwrap().0;
            assert!(
                (ends - time).abs() < 0.1,
                "drivetrain {differential}: preview {ends} s, runtime {time} s"
            );
            for step in 1..1000 {
                let time = step as f64 * 0.02;
                let pose = runtime.expected_pose(time).unwrap();
                runtime.tick(pose, time, AutoTickInputs::default());
                if runtime.current_segment_index() == 1 {
                    let exit = runtime
                        .current_target_state(time + 100.0)
                        .unwrap()
                        .velocity
                        .magnitude();
                    if differential {
                        assert!(exit < 1e-9, "{exit}");
                    } else {
                        assert!(exit > 0.5, "{exit}");
                    }
                    break;
                }
            }
            assert_eq!(runtime.current_segment_index(), 1);
        }
    }

    /// `plan_preview` rejects every non-finite input the routed preview
    /// rejects, instead of returning a NaN-filled buffer as a success. The two
    /// documented NaN sentinels (automatic tangent, no turn-rate cap) remain
    /// accepted.
    #[test]
    fn plan_preview_rejects_non_finite_inputs() {
        let ok = plan_preview_checked(
            &[1.0, 8.0, 15.0],
            &[4.0, 5.0, 4.0],
            4.0,
            3.0,
            3.0,
            50.0,
            &[],
            &[f64::NAN, 1.0, f64::NAN],
            &[f64::NAN, 0.0, f64::NAN],
            0.0,
            0.0,
            0.0,
            0,
            0.0,
            &[1],
            &[0.5],
            &[1.0],
            &[f64::NAN],
            &[0],
            &[0.0],
            &[0.0],
        )
        .expect("NaN tangent and turn-rate sentinels are accepted");
        assert!(ok.iter().all(|v| v.is_finite()));

        let run = |xs: &[f64],
                   ys: &[f64],
                   max_v: f64,
                   start_v: f64,
                   tx: &[f64],
                   ty: &[f64],
                   heading: f64,
                   track: f64,
                   kf_at: f64,
                   kf_angle: f64,
                   kf_turn: f64,
                   facing: u8,
                   aim_x: f64| {
            plan_preview_checked(
                xs,
                ys,
                max_v,
                3.0,
                3.0,
                50.0,
                &[],
                tx,
                ty,
                heading,
                start_v,
                0.0,
                1,
                track,
                &[1],
                &[kf_at],
                &[kf_angle],
                &[kf_turn],
                &[facing],
                &[aim_x],
                &[0.0],
            )
        };
        let xs = [1.0, 13.0];
        let ys = [4.0, 4.0];
        let none: [f64; 0] = [];
        for (name, result) in [
            (
                "NaN waypoint",
                run(
                    &[1.0, f64::NAN],
                    &ys,
                    4.0,
                    0.0,
                    &none,
                    &none,
                    0.0,
                    0.5,
                    1.0,
                    0.0,
                    f64::NAN,
                    0,
                    0.0,
                ),
            ),
            (
                "infinite waypoint",
                run(
                    &xs,
                    &[4.0, f64::INFINITY],
                    4.0,
                    0.0,
                    &none,
                    &none,
                    0.0,
                    0.5,
                    1.0,
                    0.0,
                    f64::NAN,
                    0,
                    0.0,
                ),
            ),
            (
                "NaN max velocity",
                run(
                    &xs,
                    &ys,
                    f64::NAN,
                    0.0,
                    &none,
                    &none,
                    0.0,
                    0.5,
                    1.0,
                    0.0,
                    f64::NAN,
                    0,
                    0.0,
                ),
            ),
            (
                "NaN start velocity",
                run(
                    &xs,
                    &ys,
                    4.0,
                    f64::NAN,
                    &none,
                    &none,
                    0.0,
                    0.5,
                    1.0,
                    0.0,
                    f64::NAN,
                    0,
                    0.0,
                ),
            ),
            (
                "infinite tangent",
                run(
                    &xs,
                    &ys,
                    4.0,
                    0.0,
                    &[f64::INFINITY, 1.0],
                    &[0.0, 0.0],
                    0.0,
                    0.5,
                    1.0,
                    0.0,
                    f64::NAN,
                    0,
                    0.0,
                ),
            ),
            (
                "NaN start heading",
                run(
                    &xs,
                    &ys,
                    4.0,
                    0.0,
                    &none,
                    &none,
                    f64::NAN,
                    0.5,
                    1.0,
                    0.0,
                    f64::NAN,
                    0,
                    0.0,
                ),
            ),
            (
                "NaN track width",
                run(
                    &xs,
                    &ys,
                    4.0,
                    0.0,
                    &none,
                    &none,
                    0.0,
                    f64::NAN,
                    1.0,
                    0.0,
                    f64::NAN,
                    0,
                    0.0,
                ),
            ),
        ] {
            assert!(result.is_err(), "{name} must be rejected");
        }
        // swerve keyframe fields, which only the holonomic path reads.
        let swerve = |kf_at: f64, kf_angle: f64, kf_turn: f64, facing: u8, aim_x: f64| {
            plan_preview_checked(
                &xs,
                &ys,
                4.0,
                3.0,
                3.0,
                50.0,
                &[],
                &[],
                &[],
                0.0,
                0.0,
                0.0,
                0,
                0.0,
                &[1],
                &[kf_at],
                &[kf_angle],
                &[kf_turn],
                &[facing],
                &[aim_x],
                &[0.0],
            )
        };
        assert!(
            swerve(f64::NAN, 0.0, f64::NAN, 0, 0.0).is_err(),
            "NaN keyframe fraction"
        );
        assert!(
            swerve(1.0, f64::NAN, f64::NAN, 0, 0.0).is_err(),
            "NaN keyframe angle"
        );
        assert!(
            swerve(1.0, 0.0, f64::INFINITY, 0, 0.0).is_err(),
            "infinite turn rate"
        );
        assert!(
            swerve(1.0, 0.0, f64::NAN, 1, f64::NAN).is_err(),
            "NaN aim point"
        );
        assert!(
            swerve(1.0, 0.0, f64::NAN, 1, 5.0).is_ok(),
            "finite aim point"
        );
    }

    /// `samples` is an integer in `[2, MAX_PREVIEW_SAMPLES]` or an error, the
    /// rule the routed preview already applies to its JSON field. A JS `-1`
    /// arrives as -1.0 and is refused rather than wrapping to the cap.
    #[test]
    fn plan_preview_rejects_sample_counts_outside_the_range() {
        let with_samples = |samples: f64| {
            plan_preview_checked(
                &[1.0, 13.0],
                &[4.0, 4.0],
                4.0,
                3.0,
                3.0,
                samples,
                &[],
                &[],
                &[],
                0.0,
                0.0,
                0.0,
                0,
                0.0,
                &[],
                &[],
                &[],
                &[],
                &[],
                &[],
                &[],
            )
        };
        for bad in [
            -1.0,
            0.0,
            1.0,
            2.9,
            f64::NAN,
            f64::INFINITY,
            100_001.0,
            4_294_967_295.0,
        ] {
            let error = with_samples(bad).expect_err("out-of-range sample count");
            assert_eq!(
                error, "samples must be an integer in [2, 100000]",
                "samples = {bad}"
            );
        }
        assert_eq!(with_samples(2.0).unwrap().len(), 2 * preview_stride());
        assert_eq!(with_samples(240.0).unwrap().len(), 240 * preview_stride());
        assert_eq!(
            with_samples(100_000.0).unwrap().len(),
            100_000 * preview_stride()
        );
    }

    /// a body wider than the handle's radius still routes: the request's
    /// footprint raises the planning radius to its circumradius, as the host
    /// derives it. With the handle's 0.3 m alone, every graph node around the
    /// wall sits where a 0.9 x 0.8 m body overlaps it, and the detour is
    /// reported as no route.
    #[test]
    fn routed_preview_plans_a_body_wider_than_the_handle_radius() {
        let handle = PackHandle::build(walled_pack_toml(), 0.3).expect("valid pack");
        let footprint = r#", "footprint": {"vertices": [[-0.45, -0.4], [0.45, -0.4], [0.45, 0.4], [-0.45, 0.4]]}"#;
        let flat = handle
            .plan_preview_routed_checked(&routed_request(footprint))
            .expect("a 0.9 x 0.8 m body routes around the wall with a 0.3 m handle radius");
        let max_dev = decode(&flat)
            .iter()
            .map(|(_, _, y, _, _)| (y - 10.0).abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_dev > 5.0,
            "expected a detour beyond the wall (|y-10| > 5), got {max_dev}"
        );
    }

    /// A route from (2, 4) through `targets`, with a block between x = 4
    /// and 6 from `block_y` north when there is one.
    fn bias_request(targets: Value, block_y: Option<f64>) -> Value {
        let mut request = json!({
            "alliance": 0, "start": {"x": 2.0, "y": 4.0, "heading": 0.0},
            "targets": targets,
            "constraints": {"max_velocity_mps": 2.0, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 6.0},
            "samples": 400
        });
        if let Some(y) = block_y {
            request["avoid_regions"] =
                json!([{"kind": "rect", "minX": 4.0, "minY": y, "maxX": 6.0, "maxY": 7.5}]);
        }
        request
    }

    #[test]
    fn a_target_bias_turns_the_preview_through_the_waypoint() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let north = std::f64::consts::FRAC_PI_2 - 0.4;
        let bias = [1.5 * north.cos(), 1.5 * north.sin()];
        let straight = bias_request(json!([{"x": 6.0, "y": 4.0}, {"x": 10.0, "y": 4.0}]), None);
        let shaped = bias_request(
            json!([{"x": 6.0, "y": 4.0, "bias": bias}, {"x": 10.0, "y": 4.0}]),
            None,
        );
        let plain = handle
            .plan_preview_routed_with_waypoints_checked(&straight.to_string())
            .unwrap();
        let mut curved = handle
            .plan_preview_routed_with_waypoints_checked(&shaped.to_string())
            .unwrap();
        assert!(curved.take_warnings().is_empty());
        assert!(decode(&plain.samples)
            .iter()
            .all(|s| (s.2 - 4.0).abs() < 1e-9));
        let samples = decode(&curved.samples);
        assert!(samples.iter().any(|s| (s.2 - 4.0).abs() > 0.05));
        // the waypoint stays where it is, and the path crosses it heading
        // the bias's way
        let at = curved.waypoint_times[1];
        let (before, after) = samples.split_at(samples.partition_point(|s| s.0 < at));
        let (p, q) = (before.last().unwrap(), after.first().unwrap());
        let d = ((q.1 - p.1), (q.2 - p.2));
        let n = d.0.hypot(d.1);
        assert!((d.0 * north.cos() + d.1 * north.sin()) / n > 0.99, "{d:?}");
        for (t, x, y, _, _) in [*p, *q] {
            assert!((x - 6.0).hypot(y - 4.0) < 0.05, "{t} {x} {y}");
        }
        let mut zero = shaped.clone();
        zero["targets"][0]["bias"] = json!([0.0, 0.0]);
        assert!(handle
            .plan_preview_routed_with_waypoints_checked(&zero.to_string())
            .is_err());
    }

    #[test]
    fn a_straight_leg_beside_a_target_bias_takes_none_and_nothing_warns_like_the_runtime() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        for cap in [0.0, 10.0] {
            for first_straight in [false, true] {
                let targets = json!([
                    {"x": 6.0, "y": 4.0, "bias": [0.5, 1.3], "straight": first_straight,
                     "speed_cap_mps": cap},
                    {"x": 10.0, "y": 4.0, "straight": true},
                ]);
                let mut preview = handle
                    .plan_preview_routed_with_waypoints_checked(
                        &bias_request(targets, None).to_string(),
                    )
                    .unwrap();
                assert!(
                    preview.take_warnings().is_empty(),
                    "cap {cap}, first straight {first_straight}"
                );
                // stopping at the waypoint, the curved leg keeps its bias
                // and bends off the line, as the runtime plans it; a
                // straight leg, or a curved one driven through into a
                // straight one, runs along the line
                let peak = largest_offset(&decode(&preview.samples), 4.0);
                if cap == 0.0 && !first_straight {
                    assert!(peak > 0.1, "the curved leg keeps its bias: {peak}");
                } else {
                    assert!(
                        peak < 1e-6,
                        "cap {cap}, first straight {first_straight}: {peak}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_colliding_target_bias_routes_around_and_warns_like_the_runtime() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let fixture: Value = serde_json::from_str(
            &std::fs::read_to_string(root.join("tests/fixtures/api/bias.json")).unwrap(),
        )
        .unwrap();
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let south = [0.0, -3.0];
        for targets in [
            json!([{"x": 5.0, "y": 4.0, "bias": south}]),
            json!([{"x": 5.0, "y": 4.0, "bias": south}, {"x": 9.0, "y": 4.0}]),
        ] {
            let mut preview = handle
                .plan_preview_routed_with_waypoints_checked(
                    &bias_request(targets, Some(4.21)).to_string(),
                )
                .unwrap();
            assert_eq!(
                preview.take_warnings(),
                vec![fixture["warning"].as_str().unwrap().replace("{leg}", "1")]
            );
            assert!(decode(&preview.samples)
                .iter()
                .all(|s| !(s.1 > 3.8 && s.1 < 6.2 && s.2 > 4.01)));
        }
        let open = json!([{"x": 5.0, "y": 4.0, "bias": [0.0, 3.0]}]);
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&bias_request(open, Some(4.21)).to_string())
            .unwrap();
        assert!(preview.take_warnings().is_empty());
    }

    /// The largest distance of a preview's samples from the line `y`.
    fn largest_offset(samples: &[(f64, f64, f64, f64, f64)], y: f64) -> f64 {
        samples.iter().map(|s| (s.2 - y).abs()).fold(0.0, f64::max)
    }

    #[test]
    fn a_target_bias_reach_is_the_curve_control_point_like_the_runtime() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        for reach in [0.5, 1.0, 2.0] {
            let targets =
                json!([{"x": 6.0, "y": 4.0, "bias": [0.0, reach]}, {"x": 10.0, "y": 4.0}]);
            let mut preview = handle
                .plan_preview_routed_with_waypoints_checked(
                    &bias_request(targets, None).to_string(),
                )
                .unwrap();
            let reaches = preview.take_bias_reaches();
            assert!(reaches[0].is_nan() && reaches[2].is_nan());
            assert!((reaches[1] - reach).abs() < 1e-12, "{reaches:?}");
            let peak = largest_offset(&decode(&preview.samples), 4.0);
            assert!(
                (peak - 4.0 / 9.0 * reach).abs() < 5e-3 * reach.max(1.0),
                "reach {reach}: the preview peaks {peak} m off the line"
            );
        }
    }

    #[test]
    fn a_shortened_target_bias_warns_like_the_runtime() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let fixture: Value = serde_json::from_str(
            &std::fs::read_to_string(root.join("tests/fixtures/api/bias.json")).unwrap(),
        )
        .unwrap();
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let mut request = bias_request(
            json!([{"x": 5.0, "y": 4.0, "bias": [0.0, 2.0]}, {"x": 9.0, "y": 4.0}]),
            Some(4.6),
        );
        request["start"]["x"] = json!(1.0);
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        assert_eq!(
            preview.take_warnings(),
            vec![fixture["warningShortened"]
                .as_str()
                .unwrap()
                .replace("{leg}", "1")]
        );
        let samples = decode(&preview.samples);
        assert!(samples
            .iter()
            .all(|s| !(s.1 > 3.8 && s.1 < 6.2 && s.2 > 4.4)));
        assert!(samples.iter().any(|s| s.1 > 5.0 && s.2 > 4.05));
        // the handle the editor draws: the reach the plan used
        let reaches = preview.take_bias_reaches();
        assert_eq!(reaches.len(), 3);
        assert!(reaches[0].is_nan() && reaches[2].is_nan(), "{reaches:?}");
        assert!(reaches[1] > 0.0 && reaches[1] < 2.0, "{reaches:?}");
        // and why, in words, for that waypoint only; a second, cached
        // preview names it too
        assert_eq!(
            preview.take_bias_reasons(),
            vec!["", "would hit an avoid zone", ""]
        );
        let mut again = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        assert_eq!(
            again.take_bias_reasons(),
            vec!["", "would hit an avoid zone", ""]
        );
    }

    #[test]
    fn a_bias_beside_a_graph_corner_and_one_colliding_bias_warn_like_the_runtime() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        // leaving (3.7, 4.0) past the block's corner fits only clamped to
        // the corner's chord: kept whole, with the shortened warning
        let mut corner = bias_request(
            json!([
                {"x": 3.7, "y": 4.0, "bias": [0.6 * 0.6f64.cos(), 0.6 * 0.6f64.sin()]},
                {"x": 6.6, "y": 4.8}
            ]),
            Some(4.21),
        );
        corner["start"] = json!({"x": 1.0, "y": 3.0, "heading": 0.0});
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&corner.to_string())
            .unwrap();
        assert_eq!(preview.take_warnings(), vec![bias_shortened_warning(1)]);
        let reaches = preview.take_bias_reaches();
        assert!(reaches[1] > 0.0 && reaches[1] <= 0.6, "{reaches:?}");
        // only the end bias of the leg from (3, 4) to (5, 4), arriving from
        // above under the block, collides; the start bias keeps its length
        let mut two = bias_request(
            json!([
                {"x": 3.0, "y": 4.0, "bias": [0.5, 0.0]},
                {"x": 5.0, "y": 4.0, "bias": [0.0, -2.0]},
                {"x": 9.0, "y": 4.0}
            ]),
            Some(4.6),
        );
        two["start"]["x"] = json!(1.0);
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&two.to_string())
            .unwrap();
        assert_eq!(preview.take_warnings(), vec![bias_shortened_warning(2)]);
    }

    #[test]
    fn a_bias_reads_as_shortened_exactly_where_its_reach_is() {
        // biases into the wall and into the block, at the start, between
        // and at the end: wherever the preview names a reason, it reports a
        // reach short of the one asked for, and nowhere else
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let cases = [
            json!({"x": 6.5, "y": 0.45, "heading": 0.0, "bias": [0.0, -3.0]}),
            json!({"x": 6.5, "y": 0.45, "heading": 0.0, "bias": [0.0, -0.5]}),
            json!({"x": 1.0, "y": 4.0, "heading": 0.0, "bias": [2.0, 0.0]}),
        ];
        for start in cases {
            let mut request = bias_request(
                json!([
                    {"x": 5.0, "y": 4.0, "bias": [0.0, 2.0]},
                    {"x": 9.0, "y": 0.5, "bias": [0.0, -2.0]}
                ]),
                Some(4.6),
            );
            request["start"] = start.clone();
            let mut preview = handle
                .plan_preview_routed_with_waypoints_checked(&request.to_string())
                .unwrap();
            let reaches = preview.take_bias_reaches();
            let reasons = preview.take_bias_reasons();
            let asked = [
                start["bias"][0]
                    .as_f64()
                    .unwrap()
                    .hypot(start["bias"][1].as_f64().unwrap()),
                2.0,
                2.0,
            ];
            for waypoint in 0..3 {
                assert_eq!(
                    reasons[waypoint].is_empty(),
                    reaches[waypoint] >= asked[waypoint] - 1e-12,
                    "{start} waypoint {waypoint}: {reaches:?} {reasons:?}"
                );
            }
        }
    }

    /// The routed preview from (2.45, 1.93) on the REEFSCAPE teaching pack,
    /// up through (6.61, 3.98) right of the reef with a bias of 1.399 m
    /// at 91.9 deg, then on to (6.48, 6.58), for a robot of `radius_m`.
    fn reef_bias_preview(radius_m: f64) -> PreviewPlan {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let toml =
            std::fs::read_to_string(root.join("website/public/examples/reefscape-2025.toml"))
                .unwrap();
        let handle = PackHandle::build(&toml, radius_m).unwrap();
        let dir = 91.9f64.to_radians();
        let request = json!({
            "obstacle_margin_m": 0.05, "alliance": 0,
            "start": {"x": 2.45, "y": 1.93, "heading": 0.0},
            "targets": [
                {"x": 6.61, "y": 3.98, "free_heading": true,
                 "bias": [1.399 * dir.cos(), 1.399 * dir.sin()]},
                {"x": 6.48, "y": 6.58, "free_heading": true}
            ],
            "constraints": {"max_velocity_mps": 4.0, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 8.0},
            "samples": 1200
        });
        handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap()
    }

    /// The authored first leg: the Bezier from the start, leaving along the
    /// chord, to the waypoint with its control point the bias's reach below.
    fn reef_authored(u: f64) -> (f64, f64) {
        let dir = 91.9f64.to_radians();
        let (p0, p3) = ((2.45, 1.93), (6.61, 3.98));
        let c1 = (p0.0 + (p3.0 - p0.0) / 3.0, p0.1 + (p3.1 - p0.1) / 3.0);
        let c2 = (p3.0 - 1.399 * dir.cos(), p3.1 - 1.399 * dir.sin());
        let w = 1.0 - u;
        let b = |a: f64, b: f64, c: f64, d: f64| {
            w * w * w * a + 3.0 * w * w * u * b + 3.0 * w * u * u * c + u * u * u * d
        };
        (b(p0.0, c1.0, c2.0, p3.0), b(p0.1, c1.1, c2.1, p3.1))
    }

    #[test]
    fn a_clear_authored_bias_curve_is_the_planned_curve() {
        // for a robot whose turning circle clears the reef along it, the
        // first leg is the Bezier the handle drew, not a route through the
        // graph corner the straight chord needs
        let mut preview = reef_bias_preview(0.45);
        assert_eq!(preview.take_bias_reasons()[1], "");
        let first = preview.waypoint_times[1];
        let samples = decode(&preview.samples);
        for s in samples.iter().filter(|s| s.0 <= first) {
            let gap = (0..=400)
                .map(|i| {
                    let (x, y) = reef_authored(f64::from(i) / 400.0);
                    (s.1 - x).hypot(s.2 - y)
                })
                .fold(f64::INFINITY, f64::min);
            assert!(gap < 0.01, "{s:?} is {gap} m off the authored curve");
        }
    }

    #[test]
    fn a_bias_whose_curve_is_too_close_shortens_smoothly_and_never_hooks() {
        // the authored curve passes 0.515 m from the reef, inside a 0.56 m
        // turning circle and its margin: the bias shortens, and the leg
        // reaches the waypoint with no hook (it hooked through the graph
        // corner beside the waypoint at the whole reach)
        let mut preview = reef_bias_preview(0.56);
        let reaches = preview.take_bias_reaches();
        assert!(reaches[1] < 1.399, "{reaches:?}");
        assert_eq!(preview.take_bias_reasons()[1], "would hit the reef");
        let first = preview.waypoint_times[1];
        let samples: Vec<_> = decode(&preview.samples)
            .into_iter()
            .filter(|s| s.0 <= first)
            .collect();
        // the hook dipped south under the waypoint before turning north
        // into it; the approach now only climbs
        let approach: Vec<_> = samples.iter().filter(|s| s.1 > 5.5).collect();
        for pair in approach.windows(2) {
            assert!(
                pair[1].2 >= pair[0].2 - 1e-6,
                "{:?} -> {:?}",
                pair[0],
                pair[1]
            );
        }
    }

    #[test]
    fn a_start_bias_that_fits_only_clamped_agrees_with_the_runtime() {
        // the runtime's a_start_bias_that_fits_only_clamped_keeps_its_direction:
        // the preview clamps the same bias, leaves north and reports the
        // reach the corner's chord allowed, not a halving of 2 m
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let toml = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
        let handle = PackHandle::build(&toml, 0.45).unwrap();
        let request = json!({
            "alliance": 0,
            "start": {"x": 2.5, "y": 2.2, "heading": 0.0, "bias": [0.0, 2.0]},
            "targets": [{"x": 6.0, "y": 1.5}],
            "constraints": {"max_velocity_mps": 2.0, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 6.0},
            "samples": 400
        });
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        let reaches = preview.take_bias_reaches();
        assert!(reaches[0] < 2.0, "{reaches:?}");
        assert!(
            [1.0, 0.5, 0.25, 0.125]
                .iter()
                .all(|half| (reaches[0] - half).abs() > 1e-9),
            "{reaches:?}"
        );
        assert_ne!(preview.take_bias_reasons()[0], "");
        let samples = decode(&preview.samples);
        let early = samples
            .iter()
            .find(|s| (s.1 - 2.5).hypot(s.2 - 2.2) > 0.05)
            .unwrap();
        assert!(early.2 - 2.2 > 5.0 * (early.1 - 2.5).abs(), "{early:?}");
    }

    #[test]
    fn a_bias_beside_the_trench_keeps_its_leaving_side_whole_when_the_next_leg_detours() {
        // the runtime's test of the same name: REBUILT 2026, a waypoint right
        // of the lower trench biased up and to the right for speed. The leg
        // after the next waypoint routes around the upper trench; the bias's
        // leaving side stays whole, and the side the arriving leg takes is
        // judged against that leg alone
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let toml = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
        let handle = PackHandle::build(&toml, 0.41).unwrap();
        let dir = 71.6f64.to_radians();
        let request = json!({
            "alliance": 0,
            "start": {"x": 2.5, "y": 1.2, "heading": 0.0},
            "targets": [
                {"x": 5.7, "y": 1.3, "free_heading": true, "bias": [1.6 * dir.cos(), 1.6 * dir.sin()]},
                {"x": 5.6, "y": 7.0, "free_heading": true},
                {"x": 3.4, "y": 6.4, "free_heading": true}
            ],
            "constraints": {"max_velocity_mps": 4.0, "max_acceleration_mps2": 3.0,
                            "max_centripetal_mps2": 8.0},
            "samples": 800
        });
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        let sides = preview.take_bias_side_reaches();
        assert_eq!(sides.len(), 8, "{sides:?}");
        // waypoint 1: the leg leaving it keeps all 1.6 m
        assert!((sides[3] - 1.6).abs() < 1e-9, "{sides:?}");
        assert!(sides[2] > 0.0 && sides[2] <= 1.6 + 1e-9, "{sides:?}");
        let reasons = preview.take_bias_side_reasons();
        assert_eq!(reasons[3], "", "{reasons:?}");
        // and the plan leaves the waypoint along the bias
        let times = preview.take_waypoint_times();
        let samples = decode(&preview.samples);
        let leave = samples.iter().find(|s| s.0 > times[1] + 0.05).unwrap();
        let at = samples.iter().rev().find(|s| s.0 <= times[1]).unwrap();
        let (dx, dy) = (leave.1 - at.1, leave.2 - at.2);
        let cos = (dx * dir.cos() + dy * dir.sin()) / dx.hypot(dy);
        assert!(cos > 0.99, "{cos}");
    }

    #[test]
    fn a_start_bias_leaves_the_start_its_way() {
        let handle = PackHandle::build(minimal_pack_toml(), 0.2).unwrap();
        let mut request = bias_request(json!([{"x": 6.0, "y": 4.0}]), None);
        request["start"]["bias"] = json!([0.0, 1.0]);
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .unwrap();
        assert!(preview.take_warnings().is_empty());
        let samples = decode(&preview.samples);
        let early = samples
            .iter()
            .find(|s| (s.1 - 2.0).hypot(s.2 - 4.0) > 0.05)
            .unwrap();
        assert!(early.2 - 4.0 > (early.1 - 2.0).abs() * 5.0, "{early:?}");
        assert!((largest_offset(&samples, 4.0) - 4.0 / 9.0).abs() < 5e-3);
        // a start bias into an obstacle at every reach warns as the start
        let mut blocked = bias_request(json!([{"x": 9.0, "y": 4.0}]), Some(4.21));
        blocked["start"] = json!({"x": 5.0, "y": 4.0, "heading": 0.0, "bias": [0.0, 1.0]});
        let mut preview = handle
            .plan_preview_routed_with_waypoints_checked(&blocked.to_string())
            .unwrap();
        assert_eq!(
            preview.take_warnings(),
            vec![bias_collision_warning(0, false)]
        );
        for bad in [json!([0.0, 0.0]), json!("north")] {
            request["start"]["bias"] = bad;
            assert!(handle
                .plan_preview_routed_with_waypoints_checked(&request.to_string())
                .is_err());
        }
        request["start"]["bias"] = json!([0.0, 1.0]);
        request["start"]["tilt"] = json!(1.0);
        assert!(handle
            .plan_preview_routed_with_waypoints_checked(&request.to_string())
            .is_err());
    }

    /// The routed preview of Setlist joins against the runtime driving the
    /// same routes on a lag-free sim, each route on its own clock from the
    /// loop it starts on, as a binding runs them (`rust/core/tests/route_flow.rs`).
    mod joins {
        use super::*;
        use tempo_core::auto_runtime::{
            route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, FlowTarget,
            PlannedExit, PlanningMode,
        };
        use tempo_core::follower::ChassisSpeeds;
        use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

        /// the guides' robot's limits: 4.57 m/s and 10.79 m/s^2
        const LIMITS: [f64; 3] = [4.571056096067638, 10.791, 10.791];
        const RADIUS_M: f64 = 0.6293250352560272;
        const TICK_S: f64 = 0.02;
        /// a drive to a start's limits
        const CONNECTOR: [f64; 3] = [4.0, 6.0, 8.0];

        fn root() -> std::path::PathBuf {
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
        }

        fn reefscape() -> String {
            std::fs::read_to_string(root().join("website/public/examples/reefscape-2025.toml"))
                .unwrap()
        }

        /// One leg of a test route: its target, the heading it ends on, and
        /// a crossing its target names.
        struct Leg {
            target: [f64; 2],
            end_heading: Option<f64>,
            crossing: Option<(&'static str, [f64; 2], Option<f64>)>,
        }

        fn leg(target: [f64; 2]) -> Leg {
            Leg {
                target,
                end_heading: Some(0.0),
                crossing: None,
            }
        }

        struct Route {
            start: [f64; 3],
            legs: Vec<Leg>,
            limits: [f64; 3],
            angular: Option<(f64, f64)>,
        }

        fn route(start: [f64; 3], legs: Vec<Leg>, limits: [f64; 3]) -> Route {
            Route {
                start,
                legs,
                limits,
                angular: None,
            }
        }

        /// the route as a binding serializes it, each leg's start heading
        /// chained from the leg before
        fn route_json(route: &Route) -> Value {
            let mut chain = route.start[2];
            let segments: Vec<Value> = route
                .legs
                .iter()
                .enumerate()
                .map(|(index, leg)| {
                    let mut segment = json!({
                        "target": leg.target,
                        "constraints": [route.limits[0], route.limits[1], route.limits[2], 0.0, 0.0, 0.0],
                        "rotation": {"startHeadingRad": chain, "faceTravel": false,
                            "keyframes": leg.end_heading.map_or(json!([]), |h| json!([[1.0, h, null]]))},
                        "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                        "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                        "curveStyle": "SMOOTH"
                    });
                    if index > 0 {
                        segment["junction"] = json!({"type": "smooth", "fraction": 1.0});
                    }
                    if let Some((id, at, heading)) = leg.crossing {
                        let mut target = json!({"xM": at[0], "yM": at[1]});
                        if let Some(heading) = heading {
                            target["headingRad"] = json!(heading);
                        }
                        segment["crossings"] = json!([{"id": id, "allowanceM": 0.0, "target": target}]);
                    }
                    chain = leg.end_heading.unwrap_or(chain);
                    segment
                })
                .collect();
            let mut config = json!({
                "robotRadiusM": RADIUS_M, "obstacleMarginM": 0.1,
                "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
                "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                    "blendDurationS": 0.25, "asyncReplan": false},
                "translationTolM": 0.05, "rotationTolRad": 0.05235987755982989,
                "preplanAhead": 2, "followerLatencyS": 0.0
            });
            if let Some((velocity, acceleration)) = route.angular {
                config["maxAngularVelocityRadS"] = json!(velocity);
                config["maxAngularAccelerationRadS2"] = json!(acceleration);
            }
            json!({
                "schema": "tempo.sequencing-route/v1", "route": "runtime", "originAlliance": "BLUE",
                "startPose": route.start, "config": config, "avoidZoneMask": "0",
                "segments": segments
            })
        }

        /// the same route as the editor's routed request
        fn preview_json(route: &Route) -> Value {
            let targets: Vec<Value> = route
                .legs
                .iter()
                .map(|leg| {
                    let mut target = json!({"x": leg.target[0], "y": leg.target[1]});
                    if let Some((id, at, heading)) = leg.crossing {
                        let mut crossing = json!({"xM": at[0], "yM": at[1]});
                        if let Some(heading) = heading {
                            crossing["headingRad"] = json!(heading);
                        }
                        target["cross"] = json!([{"id": id, "target": crossing}]);
                    }
                    target
                })
                .collect();
            let keyframes: Vec<Value> = route
                .legs
                .iter()
                .enumerate()
                .filter_map(|(index, leg)| {
                    leg.end_heading
                        .map(|heading| json!({"seg": index + 1, "at": 1.0, "angle": heading}))
                })
                .collect();
            let mut request = json!({
                "alliance": 0,
                "start": {"x": route.start[0], "y": route.start[1], "heading": route.start[2]},
                "targets": targets,
                "constraints": {"max_velocity_mps": route.limits[0],
                    "max_acceleration_mps2": route.limits[1], "max_centripetal_mps2": route.limits[2]},
                "keyframes": keyframes,
                "samples": 2000,
                "obstacle_margin_m": 0.1
            });
            if let Some((velocity, acceleration)) = route.angular {
                request["max_angular_velocity_rad_s"] = json!(velocity);
                request["max_angular_acceleration_rad_s2"] = json!(acceleration);
            }
            request
        }

        fn command_of(rt: &mut AutoRuntime, pose: Pose2d, now_s: f64) -> ChassisSpeeds {
            loop {
                match rt.tick(pose, now_s, AutoTickInputs::default()) {
                    AutoTick::Command(command) => break command,
                    AutoTick::NeedsFreshInputs => continue,
                }
            }
        }

        /// the host's signals: an arrival inside 5 cm, and the blocking
        /// phases done at once
        fn signal(rt: &mut AutoRuntime, pose: Pose2d, now_s: f64) {
            if rt.phase() == AutoPhase::Driving {
                if let Some(target) = rt.current_segment_target() {
                    if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                        rt.notify_segment_arrived_by_tolerance(now_s);
                    }
                }
            } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
                rt.notify_blocking_done(now_s);
            }
        }

        /// What the runtime made of a chain of routes.
        struct Driven {
            /// whether each route asked to end moving ended moving
            flows: Vec<bool>,
            /// where each route first planned to hand the robot over
            exits: Vec<Option<PlannedExit>>,
            /// the time each route started, and the time the last ended
            starts_s: Vec<f64>,
            end_s: f64,
            /// each loop's pose
            poses: Vec<Pose2d>,
        }

        /// drive `routes` in turn, each ending moving into the next where
        /// `flow`, as a Setlist's chained steps do
        fn drive(pack: &str, routes: &[Value], flow: bool) -> Driven {
            let pack = Arc::new(parse_game_pack(pack).unwrap());
            let mut rts: Vec<AutoRuntime> = routes
                .iter()
                .map(|route| {
                    let (mut config, start, segments) =
                        route_from_json(&route.to_string()).unwrap();
                    config.planning_mode = PlanningMode::Replay;
                    AutoRuntime::new(Arc::clone(&pack), config, start, segments, Alliance::Blue)
                })
                .collect();
            let mut flows = Vec::new();
            if flow {
                for index in 0..rts.len() - 1 {
                    let target = FlowTarget {
                        fraction: 1.0,
                        next: routes[index + 1].clone(),
                        connector: json!({"constraints": [CONNECTOR[0], CONNECTOR[1], CONNECTOR[2], 0.0, 0.0, 0.0],
                            "freeHeading": false, "differential": false, "trackM": 0.0}),
                        compare_heading: None,
                        tolerances: None,
                    };
                    flows.push(rts[index].flow_into(&target).unwrap());
                }
            }
            let start = rts[0].runtime_start_pose();
            let mut sim = SimPhysics::new(
                start,
                SimPhysicsConfig {
                    tick_s: TICK_S,
                    motor_lag_tau_s: 0.0,
                    accel_limit_mps2: 0.0,
                    odom_sigma_xy_m: 0.0,
                    odom_sigma_theta_rad: 0.0,
                    loop_jitter_sigma_s: 0.0,
                    seed: 3,
                },
            );
            let mut pose = start;
            let (mut current, mut began, mut t) = (0, 0.0, 0.0);
            let mut expected = vec![false; rts.len()];
            let mut exits = vec![None; rts.len()];
            let mut starts_s = vec![0.0];
            let mut poses = Vec::new();
            while t < 30.0 && current < rts.len() {
                let mut command = command_of(&mut rts[current], pose, t - began);
                signal(&mut rts[current], pose, t - began);
                if exits[current].is_none() {
                    exits[current] = rts[current].planned_exit();
                }
                if current + 1 < rts.len() && !expected[current + 1] {
                    if let Some(exit) = rts[current].planned_exit() {
                        expected[current + 1] =
                            rts[current + 1].expect_entry(exit.pose, exit.velocity, exit.omega);
                    }
                }
                if rts[current].is_complete() {
                    let flowed = rts[current].flowed_out();
                    current += 1;
                    began = t;
                    starts_s.push(t);
                    if current < rts.len() {
                        if let Some(left) = flowed {
                            assert!(rts[current].flow_in(left.velocity, left.omega));
                            command = command_of(&mut rts[current], pose, 0.0);
                            signal(&mut rts[current], pose, 0.0);
                        }
                    }
                }
                poses.push(pose);
                pose = sim.step(command).reported_pose;
                t += TICK_S;
            }
            assert_eq!(current, rts.len(), "every route finishes");
            let end_s = starts_s.pop().unwrap();
            Driven {
                flows,
                exits,
                starts_s,
                end_s,
                poses,
            }
        }

        /// the join query the editor makes for `a` into `b`, at rest where
        /// `fraction` is 0
        fn join_query(a: &Route, b: &Route, fraction: f64) -> Value {
            let count = a.legs.len();
            let before = if count >= 2 {
                a.legs[count - 2].target
            } else {
                [a.start[0], a.start[1]]
            };
            let decided = route_join_query_checked(
                &json!({
                    "end": a.legs[count - 1].target, "before": before,
                    "endHeading": a.legs[count - 1].end_heading,
                    "start": b.start, "nextStartFree": false, "after": b.legs[0].target,
                    "fraction": fraction, "tolerance": [0.05, 0.05235987755982989],
                    "differential": false, "reachM": 0.25,
                    "topMps": [a.limits[0], b.limits[0], CONNECTOR[0]], "accelMps2": a.limits[1]
                })
                .to_string(),
            )
            .unwrap();
            serde_json::from_str(&decided).unwrap()
        }

        fn plan(handle: &PackHandle, request: &Value) -> PreviewPlan {
            handle
                .plan_preview_routed_with_waypoints_checked(&request.to_string())
                .unwrap()
        }

        /// the drive to `b`'s start from `a`'s end, as the editor asks it
        fn connector_request(a: &Route, b: &Route) -> Value {
            let end = a.legs[a.legs.len() - 1].target;
            json!({"alliance": 0, "start": {"x": end[0], "y": end[1], "heading": b.start[2]},
                "targets": [{"x": b.start[0], "y": b.start[1]}],
                "keyframes": [{"seg": 1, "at": 1.0, "angle": b.start[2]}],
                "constraints": {"max_velocity_mps": CONNECTOR[0], "max_acceleration_mps2": CONNECTOR[1],
                    "max_centripetal_mps2": CONNECTOR[2]},
                "samples": 400, "obstacle_margin_m": 0.1})
        }

        #[test]
        fn a_flowing_join_ends_and_starts_moving_as_the_runtime_does() {
            let pack = reefscape();
            let handle = PackHandle::build(&pack, RADIUS_M).unwrap();
            let slow = [0.5, LIMITS[1], LIMITS[2]];
            let cases = [
                // straight on, 19 degrees off, at the slower route's top speed,
                // into a start 15 cm past the end (inside the moving handover
                // distance), into a drive to a start 80 cm on, and round a
                // sharp corner
                (
                    route([2.2, 1.5, 0.0], vec![leg([2.2, 3.2])], LIMITS),
                    route([2.2, 3.2, 0.0], vec![leg([2.8, 5.2])], LIMITS),
                ),
                (
                    route([2.2, 1.5, 0.0], vec![leg([2.2, 3.2])], LIMITS),
                    route([2.2, 3.2, 0.0], vec![leg([2.2, 5.2])], slow),
                ),
                (
                    route([1.5, 1.5, 0.0], vec![leg([1.5, 4.0])], LIMITS),
                    route([1.5, 4.0, 0.0], vec![leg([3.0, 5.5])], LIMITS),
                ),
                (
                    route([2.2, 1.5, 0.0], vec![leg([2.2, 3.2])], LIMITS),
                    route([2.2, 3.35, 0.0], vec![leg([2.2, 5.2])], LIMITS),
                ),
                (
                    route([2.2, 1.5, 0.0], vec![leg([2.2, 3.2])], LIMITS),
                    route([2.2, 4.0, 0.0], vec![leg([2.2, 5.5])], LIMITS),
                ),
                // a turn of 108 degrees, rounded on the bisector of its chords
                (
                    route([2.2, 1.5, 0.0], vec![leg([2.2, 3.2])], LIMITS),
                    route([2.2, 3.2, 0.0], vec![leg([3.7, 2.7])], LIMITS),
                ),
            ];
            for (index, (a, b)) in cases.iter().enumerate() {
                let driven = drive(&pack, &[route_json(a), route_json(b)], true);
                let runtime_exit = driven.exits[0].expect("the runtime plans to flow out");
                let decision = join_query(a, b, 1.0);
                assert_eq!(decision["flows"], json!(driven.flows[0]), "case {index}");
                assert_eq!(decision["joins"], json!(runtime_exit.joins), "case {index}");
                let next = if runtime_exit.joins {
                    preview_json(b)
                } else {
                    connector_request(a, b)
                };
                let mut out = preview_json(a);
                out["flow_out"] = json!({"cap_mps": decision["capMps"], "next": next});
                let mut first = plan(&handle, &out);
                let exit = first.take_exit();
                // the negotiated exit is the runtime's to the bit
                assert_eq!(
                    exit[3].to_bits(),
                    runtime_exit.velocity.dx_m.to_bits(),
                    "case {index}"
                );
                assert_eq!(
                    exit[4].to_bits(),
                    runtime_exit.velocity.dy_m.to_bits(),
                    "case {index}"
                );
                if !runtime_exit.joins {
                    continue;
                }
                let mut into = preview_json(b);
                into["start"]["x"] = json!(exit[0]);
                into["start"]["y"] = json!(exit[1]);
                into["entry"] =
                    json!({"velocity": [exit[3], exit[4]], "omega": exit[5], "heading": exit[2]});
                let samples = plan(&handle, &into).take_samples();
                let speed = runtime_exit.velocity.magnitude();
                assert!(
                    (samples[4] - speed).abs() < 1e-9,
                    "case {index}: starts at {} m/s",
                    samples[4]
                );
                // the next route's drive ends, to within a loop, between where
                // the plan comes within the 5 cm arrival tolerance of its end
                // and where the plan ends
                let end = b.legs[0].target;
                let arrives_s = samples
                    .chunks(5)
                    .find(|sample| (sample[1] - end[0]).hypot(sample[2] - end[1]) <= 0.05)
                    .unwrap()[0];
                let ends_s = samples[samples.len() - 5];
                let driven_s = driven.end_s - driven.starts_s[1];
                assert!(driven_s >= arrives_s - TICK_S - 1e-9 && driven_s <= ends_s + TICK_S + 1e-9,
                    "case {index}: the runtime drives the next route in {driven_s} s, the preview arrives at {arrives_s} s and ends at {ends_s} s");
            }
        }

        #[test]
        fn a_join_the_core_stops_at_previews_at_rest() {
            let a = route([2.2, 1.5, 0.0], vec![leg([2.2, 3.2])], LIMITS);
            // a turn that reverses the robot's travel carries nothing, and an
            // authored stop stops: the route ends at rest and the next starts
            // where authored
            let back = route([2.2, 3.2, 0.0], vec![leg([2.2, 1.9])], LIMITS);
            let decision = join_query(&a, &back, 1.0);
            assert_eq!(
                decision,
                json!({"flows": false, "joins": false, "connect": false, "capMps": 0.0,
                    "connectAtRest": false})
            );
            let ahead = route([2.2, 3.2, 0.0], vec![leg([2.2, 5.2])], LIMITS);
            assert_eq!(join_query(&a, &ahead, 0.0)["flows"], json!(false));
            // a start off the end heading turns the robot from rest
            let turned = route([2.2, 3.2, 0.4], vec![leg([2.2, 5.2])], LIMITS);
            assert_eq!(
                join_query(&a, &turned, 1.0),
                json!({"flows": false, "joins": false, "connect": true, "capMps": 0.0,
                    "connectAtRest": true})
            );
            // a start 15 cm past the end joins a route that ends moving, and a
            // route that ends at rest after all drives to it
            let past = route([2.2, 3.35, 0.0], vec![leg([2.2, 5.2])], LIMITS);
            let decision = join_query(&a, &past, 1.0);
            assert_eq!(decision["joins"], json!(true));
            assert_eq!(decision["connect"], json!(false));
            assert_eq!(decision["connectAtRest"], json!(true));
            let mut pack_route = drive(&reefscape(), &[route_json(&a), route_json(&turned)], true);
            assert_eq!(pack_route.flows, vec![false]);
            assert!(pack_route.exits[0].take().is_none());
        }

        #[test]
        fn the_join_query_decides_the_shared_cases_as_the_bindings_do() {
            let fixture: Value = serde_json::from_str(
                &std::fs::read_to_string(root().join("tests/fixtures/sequencing/routeJoins.json"))
                    .unwrap(),
            )
            .unwrap();
            let finite = |values: &Value| {
                values
                    .as_array()
                    .unwrap()
                    .iter()
                    .all(|value| value.as_f64().is_some_and(f64::is_finite))
            };
            let mut decided = 0;
            for case in fixture["cases"].as_array().unwrap() {
                if !finite(&case["live"])
                    || !finite(&case["start"])
                    || case["flow"]["reachM"].as_str().is_some()
                {
                    continue;
                }
                let at = |key: &str| -> Vec<f64> {
                    case[key]
                        .as_array()
                        .unwrap()
                        .iter()
                        .map(|value| value.as_f64().unwrap())
                        .collect()
                };
                let (live, start) = (at("live"), at("start"));
                // a travel that is not finite or at rest compares as no flow
                let travel = case["flow"]["travel"]
                    .as_array()
                    .map(|travel| {
                        travel
                            .iter()
                            .map(|value| value.as_f64().unwrap_or(f64::NAN))
                            .collect::<Vec<_>>()
                    })
                    .filter(|travel| travel.iter().all(|value| value.is_finite()))
                    .unwrap_or_else(|| vec![0.0, 0.0]);
                let length = travel[0].hypot(travel[1]);
                let way = if length > 0.0 {
                    [travel[0] / length, travel[1] / length]
                } else {
                    [0.0, 0.0]
                };
                let compare = case["compareHeading"].as_bool().unwrap();
                let answer: Value = serde_json::from_str(
                    &route_join_query_checked(
                        &json!({
                            "end": [live[0], live[1]],
                            "before": [live[0] - way[0], live[1] - way[1]],
                            "endHeading": if compare { json!(live[2]) } else { Value::Null },
                            "start": start, "nextStartFree": !compare,
                            "after": [start[0] + way[0], start[1] + way[1]],
                            "fraction": if case["flow"].is_object() { 1.0 } else { 0.0 },
                            "tolerance": if case["previous"].is_null() {
                                fixture["defaultTolerance"].clone()
                            } else {
                                case["previous"].clone()
                            },
                            "differential": case["differential"],
                            "reachM": case["flow"]["reachM"].as_f64().unwrap_or(0.0),
                            "topMps": [5.0, 5.0, 5.0], "accelMps2": 1.0
                        })
                        .to_string(),
                    )
                    .unwrap(),
                )
                .unwrap();
                assert_eq!(answer["connect"], case["connect"], "{}", case["name"]);
                decided += 1;
            }
            assert!(decided >= 30, "only {decided} cases decided");
        }

        #[test]
        fn the_join_query_stops_for_a_crossing_heading_as_the_core_does() {
            let fixture: Value = serde_json::from_str(
                &std::fs::read_to_string(root().join("tests/fixtures/sequencing/routeJoins.json"))
                    .unwrap(),
            )
            .unwrap();
            let stops = &fixture["exitStops"];
            let mut decided = 0;
            for case in stops["cases"].as_array().unwrap() {
                let crossing = &case["crossing"];
                let leg = json!({
                    "crossings": if crossing.is_null() { json!([]) } else {
                        json!([{"target": crossing["target"], "heading": crossing["heading"]}])
                    },
                    "turns": case["legHeading"].is_number(),
                });
                let answer: Value = serde_json::from_str(
                    &route_join_query_checked(
                        &json!({
                            "end": stops["first"]["target"],
                            "before": [stops["first"]["start"][0], stops["first"]["start"][1]],
                            "endHeading": stops["first"]["start"][2],
                            "start": stops["next"]["start"],
                            "nextStartFree": case["legHeading"].is_null(),
                            "after": stops["next"]["target"],
                            "fraction": 1.0,
                            "tolerance": fixture["defaultTolerance"],
                            "differential": false, "reachM": 0.25,
                            "topMps": [5.0, 5.0, 5.0], "accelMps2": 1.0,
                            "nextFirstLeg": leg
                        })
                        .to_string(),
                    )
                    .unwrap(),
                )
                .unwrap();
                assert_eq!(answer["flows"], case["flows"], "{}", case["name"]);
                // the route before ends at rest on the leg's start, so no
                // drive to it runs
                assert_eq!(answer["connect"], json!(false), "{}", case["name"]);
                decided += 1;
            }
            // every case, the free-heading leg that flows through its crossing among them
            assert_eq!(decided, stops["cases"].as_array().unwrap().len());
            assert!(decided >= 5);
            // a last leg that holds a crossing's heading ends the route at rest
            let held =
                json!({"crossings": [{"target": [6.4, 2.4], "heading": 0.0}], "turns": false});
            let answer: Value = serde_json::from_str(
                &route_join_query_checked(
                    &json!({
                        "end": [5.0, 2.0], "before": [2.0, 2.0], "endHeading": 0.0,
                        "start": [5.0, 2.0, 0.0], "nextStartFree": false, "after": [8.0, 2.0],
                        "fraction": 1.0, "tolerance": [0.05, 0.05], "differential": false,
                        "reachM": 0.25, "topMps": [5.0, 5.0, 5.0], "accelMps2": 1.0,
                        "lastLeg": held
                    })
                    .to_string(),
                )
                .unwrap(),
            )
            .unwrap();
            assert_eq!(answer["flows"], json!(false));
        }

        #[test]
        fn the_leg_after_a_crossing_heading_holds_it_as_the_runtime_does() {
            let pack =
                std::fs::read_to_string(root().join("assets/fields/rebuilt-2026.toml")).unwrap();
            let pi = std::f64::consts::PI;
            for angular in [None, Some((10.0, 25.0))] {
                // the bump leg holds pi until it crosses at 0, and the leg
                // after it, chained from pi, holds what the crossing left
                let crossing = Route {
                    start: [7.5, 2.0, pi],
                    legs: vec![
                        Leg {
                            target: [7.0, 5.56],
                            end_heading: None,
                            crossing: None,
                        },
                        Leg {
                            target: [2.5, 5.56],
                            end_heading: None,
                            crossing: Some(("bumpLeft", [4.63, 5.56], Some(0.0))),
                        },
                        Leg {
                            target: [1.5, 4.0],
                            end_heading: None,
                            crossing: None,
                        },
                    ],
                    limits: [3.0, 3.0, 4.0],
                    angular,
                };
                let driven = drive(&pack, &[route_json(&crossing)], false);
                let handle = PackHandle::build(&pack, RADIUS_M).unwrap();
                let samples = plan(&handle, &preview_json(&crossing)).take_samples();
                let after: Vec<f64> = samples
                    .chunks(5)
                    .filter(|sample| sample[1] < 2.4 && sample[2] < 5.3)
                    .map(|sample| sample[3])
                    .collect();
                assert!(!after.is_empty());
                for heading in after {
                    assert!(
                        tempo_core::field::wrap_pi(heading).abs() < 1e-6,
                        "the preview turns to {heading}"
                    );
                }
                for pose in driven
                    .poses
                    .iter()
                    .filter(|pose| pose.x_m < 2.4 && pose.y_m < 5.3)
                {
                    assert!(
                        tempo_core::field::wrap_pi(pose.theta_rad).abs() < 1e-3,
                        "the robot turns to {}",
                        pose.theta_rad
                    );
                }
            }
        }

        #[test]
        fn a_crossing_reached_off_its_heading_stops_and_turns_as_the_runtime_does() {
            let pack =
                std::fs::read_to_string(root().join("assets/fields/rebuilt-2026.toml")).unwrap();
            let handle = PackHandle::build(&pack, RADIUS_M).unwrap();
            for angular in [None, Some((12.8279, 37.4431))] {
                // the bump leg starts facing pi, 1.6 m from the terrain: inside
                // the distance a robot at the leg's top speed stops in, so it
                // turns to the crossing's 0 at rest before it drives
                let crossing = Route {
                    start: [2.5, 5.56, std::f64::consts::PI],
                    legs: vec![Leg {
                        target: [6.0, 5.56],
                        end_heading: None,
                        crossing: Some(("bumpLeft", [4.63, 5.56], Some(0.0))),
                    }],
                    limits: [3.0, 3.0, 4.0],
                    angular,
                };
                let driven = drive(&pack, &[route_json(&crossing)], false);
                let samples = plan(&handle, &preview_json(&crossing)).take_samples();
                let rest: Vec<_> = samples
                    .chunks(5)
                    .take_while(|sample| sample[4] == 0.0 || sample[0] == 0.0)
                    .collect();
                assert!(rest.len() > 10, "the preview turns at rest first");
                assert!((rest[rest.len() - 1][1] - 2.5).abs() < 1e-9);
                let previewed_s = samples[samples.len() - 5];
                assert!(
                    (driven.end_s - previewed_s).abs() <= 2.0 * TICK_S,
                    "angular {angular:?}: {} s driven, {previewed_s} s previewed",
                    driven.end_s
                );
            }
        }

        /// the REBUILT bump leg from (2.5, 5.56) facing pi, crossing at 0
        fn bump_request() -> Value {
            json!({
                "alliance": 0, "obstacle_margin_m": 0.1,
                "start": {"x": 2.5, "y": 5.56, "heading": std::f64::consts::PI},
                "targets": [{"x": 6.0, "y": 5.56,
                    "cross": [{"id": "bumpLeft", "target": {"xM": 4.63, "yM": 5.56, "headingRad": 0.0}}]}],
                "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 3.0, "max_centripetal_mps2": 4.0},
                "max_angular_velocity_rad_s": 12.8279, "max_angular_acceleration_rad_s2": 37.4431,
                "samples": 600
            })
        }

        fn rebuilt_handle() -> PackHandle {
            PackHandle::build(
                &std::fs::read_to_string(root().join("assets/fields/rebuilt-2026.toml")).unwrap(),
                RADIUS_M,
            )
            .unwrap()
        }

        /// how long a preview stands still at its start
        fn still_at_start_s(samples: &[f64]) -> f64 {
            samples
                .chunks(5)
                .find(|sample| sample[4] > 0.0)
                .map_or(0.0, |sample| sample[0])
        }

        /// A point aim on a leg that crosses at a target plans, and yields to
        /// the crossing as the runtime's drive does
        /// (`Replanner::crossing_heading_override`): a crossing that names a
        /// heading keeps the plan's heading until the body clears the
        /// terrain, one that names none holds the heading the robot meets its
        /// line with, and the aim steers before and after.
        #[test]
        fn a_point_aim_yields_to_a_targeted_crossing() {
            let handle = rebuilt_handle();
            let aim_point = Point2d::new(4.63, 1.0);
            let aimed =
                |sample: &[f64]| aim::point_heading(Point2d::new(sample[1], sample[2]), aim_point);
            let off = |a: f64, b: f64| tempo_core::field::wrap_pi(a - b).abs();
            for heading in [None, Some(0.0)] {
                let mut request = bump_request();
                request["start"]["heading"] = json!(0.0);
                request["targets"][0]["cross"][0]["target"] = match heading {
                    Some(heading) => json!({"xM": 4.63, "yM": 5.56, "headingRad": heading}),
                    None => json!({"xM": 4.63, "yM": 5.56}),
                };
                request["keyframes"] =
                    json!([{"seg": 1, "at": 0.0, "aim": [aim_point.x_m, aim_point.y_m]}]);
                let samples = plan(&handle, &request).take_samples();
                let rows: Vec<_> = samples.chunks(5).collect();
                // on the bump, from its line's entry to where the body clears it
                let on_bump: Vec<_> = rows
                    .iter()
                    .filter(|row| row[1] > 3.6 && row[1] < 5.7)
                    .collect();
                assert!(on_bump.len() > 10);
                let held = on_bump[0][3];
                for row in &on_bump {
                    assert!(
                        off(row[3], held) < 1e-9,
                        "{heading:?}: {row:?} turns on the bump"
                    );
                }
                match heading {
                    Some(required) => assert!(off(held, required) < 1e-9),
                    None => {
                        assert!(
                            off(held, aimed(on_bump[on_bump.len() - 1])) > 0.1,
                            "the aim steers on the bump"
                        );
                        let before = rows.iter().find(|row| row[1] > 3.0).unwrap();
                        assert!(
                            off(before[3], aimed(before)) < 1e-3,
                            "{before:?} ignores the aim"
                        );
                    }
                }
                let end = rows[rows.len() - 1];
                assert!(
                    off(end[3], aimed(end)) < 1e-3,
                    "{heading:?}: {end:?} ignores the aim"
                );
            }
        }

        /// Under a targeted crossing the aims keep running, as the runtime
        /// evaluates them every loop: a capped aim comes off the crossing
        /// where its own turn has reached. Once no aim steers, a leg that
        /// names no heading keeps the last crossing's.
        #[test]
        fn aims_run_under_a_targeted_crossing_and_its_heading_outlasts_them() {
            let handle = rebuilt_handle();
            let request = |target: Value, frame: Value| {
                let mut request = bump_request();
                request["start"]["heading"] = json!(0.0);
                request["targets"][0]["x"] = json!(7.0);
                request["targets"][0]["cross"][0]["target"] = target;
                request["keyframes"] = json!([frame]);
                plan(&handle, &request).take_samples()
            };
            let off = |a: f64, b: f64| tempo_core::field::wrap_pi(a - b).abs();

            let expired = request(
                json!({"xM": 4.63, "yM": 5.56}),
                json!({"seg": 1, "at": 0.0, "until": 0.5, "aim": [4.63, 1.0]}),
            );
            let rows: Vec<_> = expired.chunks(5).collect();
            let held = rows.iter().find(|row| row[1] > 4.0).unwrap()[3];
            assert!(
                off(held, 0.0) > 1.0,
                "the aim turned the robot before the bump"
            );
            let end = rows[rows.len() - 1];
            assert!(
                off(end[3], held) < 1e-9,
                "{end:?} drops the crossing's heading"
            );

            let capped = request(
                json!({"xM": 4.63, "yM": 5.56, "headingRad": 0.0}),
                json!({"seg": 1, "at": 0.0, "turn_rate": 0.25, "aim": [4.63, 1.0]}),
            );
            let rows: Vec<_> = capped.chunks(5).collect();
            let released = rows.iter().find(|row| off(row[3], 0.0) > 1e-9).unwrap();
            assert!(released[1] > 5.7, "{released:?} turns on the bump");
            let after = rows.iter().find(|row| row[1] > 6.2).unwrap();
            assert!(
                (after[3] + 0.25 * after[0]).abs() < 0.03,
                "{after:?} restarts the capped turn"
            );
        }

        #[test]
        fn a_mecanum_robot_stops_and_turns_before_the_crossing_too() {
            let handle = rebuilt_handle();
            let plain = plan(&handle, &bump_request()).take_samples();
            let mut request = bump_request();
            request["mecanum"] = json!({"strafe_efficiency": 0.8, "turn_radius_m": 0.5});
            let mecanum = plan(&handle, &request).take_samples();
            assert!(still_at_start_s(&plain) > 0.5);
            assert!(
                still_at_start_s(&mecanum) > 0.5,
                "the mecanum preview drives off turning"
            );
        }

        #[test]
        fn a_route_entered_moving_into_a_crossing_that_holds_a_heading_starts_at_rest() {
            let handle = rebuilt_handle();
            let mut request = bump_request();
            request["entry"] = json!({"velocity": [1.5, 0.0], "omega": 0.0, "heading": 0.0});
            let samples = plan(&handle, &request).take_samples();
            assert_eq!(samples[4], 0.0, "the plan starts at rest");
        }

        #[test]
        fn a_heading_turns_back_only_under_an_angular_acceleration_limit() {
            let handle = rebuilt_handle();
            // a crossing that names a point and no heading holds the heading
            // the robot enters with: a plan with no angular acceleration
            // limit keeps the live heading, as `plan_params_entering` plans it
            let mut request = bump_request();
            request["targets"][0]["cross"][0]["target"] = json!({"xM": 4.63, "yM": 5.56});
            request["start"]["heading"] = json!(0.0);
            request["entry"] = json!({"velocity": [1.5, 0.0], "omega": 0.0, "heading": 0.3});
            for (limit, end) in [(None, 0.3), (Some(37.4431), 0.0)] {
                match limit {
                    Some(limit) => request["max_angular_acceleration_rad_s2"] = json!(limit),
                    None => {
                        request
                            .as_object_mut()
                            .unwrap()
                            .remove("max_angular_acceleration_rad_s2");
                    }
                }
                let samples = plan(&handle, &request).take_samples();
                let last = samples[samples.len() - 2];
                assert!(
                    tempo_core::field::wrap_pi(last - end).abs() < 1e-6,
                    "limit {limit:?}: ends on {last}, not {end}"
                );
            }
        }

        #[test]
        fn a_route_negotiates_its_exit_from_its_authored_start_at_rest() {
            let pack = reefscape();
            let handle = PackHandle::build(&pack, RADIUS_M).unwrap();
            // a 1 m leg ends no faster than 2 m/s from rest, faster entered moving
            let a = route([2.2, 1.5, 0.0], vec![leg([2.2, 2.5])], [3.0, 2.0, 8.0]);
            let b = route([2.2, 2.5, 0.0], vec![leg([2.2, 5.5])], [3.0, 2.0, 8.0]);
            let mut out = preview_json(&a);
            out["flow_out"] = json!({"cap_mps": 3.0, "next": preview_json(&b)});
            let rest = plan(&handle, &out).take_exit();
            out["entry"] =
                json!({"velocity": [0.0, 2.5], "omega": 0.0, "heading": 0.0, "at": [2.2, 1.5]});
            let entered = plan(&handle, &out).take_exit();
            assert!(rest[4] < 2.1, "from rest it leaves at {}", rest[4]);
            // the runtime negotiates before the robot flows in, so both leave
            // at the speed negotiated from rest
            assert_eq!(
                entered[4].to_bits(),
                rest[4].to_bits(),
                "{} vs {}",
                entered[4],
                rest[4]
            );
            // a drive to a route's start flows in before it negotiates
            out["flow_out"]["with_entry"] = json!(true);
            let connecting = plan(&handle, &out).take_exit();
            assert!(
                connecting[4] > rest[4] + 0.1,
                "{} vs {}",
                connecting[4],
                rest[4]
            );
        }

        #[test]
        fn a_preview_in_steps_spends_its_budget_on_the_crossing_stop_and_resumes_it() {
            let handle = rebuilt_handle();
            let mut request = bump_request();
            // a turn this slow holds until the hold gives up, seconds of loops
            request["max_angular_velocity_rad_s"] = json!(0.0001);
            let whole = plan(&handle, &request).take_samples();
            let mut job = start_routed_preview(&handle, &request.to_string());
            let mut pending = false;
            let mut steps = 0;
            while !job.step_checked(64.0) {
                pending |= job.facing_pending();
                steps += 1;
                assert!(steps < 1000, "the job finishes");
            }
            assert!(pending, "a step stops inside the stop's sim");
            // a step of the least budget still runs a loop of it
            let mut least = start_routed_preview(&handle, &bump_request().to_string());
            let mut loops = 0;
            while !least.step_checked(1.0) {
                loops += 1;
                assert!(loops < 2000, "a step of one unit makes progress");
            }
            let stepped = job.take_checked().unwrap().take_samples();
            assert_eq!(
                stepped.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                whole.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
            );
        }

        #[test]
        fn a_start_inside_a_pack_avoid_zone_previews_as_the_runtime_drives_out() {
            let pack = "[meta]\nname = \"Avoid\"\nyear = 2026\nversion = 1\n[field]\nlengthM = 20.0\nwidthM = 20.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n[[regions]]\nid = \"avoid\"\nshape = \"rectangle\"\nminM = [4.0, 4.0]\nmaxM = [6.0, 6.0]\neffect = \"avoid\"\n";
            let handle = PackHandle::build(pack, RADIUS_M).unwrap();
            for goal in [[8.0, 5.0], [5.0, 8.0], [2.0, 2.0]] {
                let escape = route([5.0, 5.0, 0.0], vec![leg(goal)], [3.0, 3.0, 4.0]);
                let mut runtime = route_json(&escape);
                runtime["avoidZoneMask"] = json!("1");
                let driven = drive(pack, &[runtime], false);
                let mut request = preview_json(&escape);
                request["enable_zones"] = json!(["avoid"]);
                let samples = plan(&handle, &request).take_samples();
                // every previewed pose is one the robot passes, to within a
                // loop's travel at the top speed
                for sample in samples.chunks(5) {
                    let nearest = driven
                        .poses
                        .iter()
                        .map(|pose| (pose.x_m - sample[1]).hypot(pose.y_m - sample[2]))
                        .fold(f64::INFINITY, f64::min);
                    assert!(
                        nearest <= 3.0 * TICK_S,
                        "goal {goal:?}: {nearest} m off at {:?}",
                        &sample[..3]
                    );
                }
                let previewed_s = samples[samples.len() - 5];
                assert!(
                    (driven.end_s - previewed_s).abs() <= 2.0 * TICK_S,
                    "goal {goal:?}: {} s driven, {previewed_s} s previewed",
                    driven.end_s
                );
            }
        }
    }
}
