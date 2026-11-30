//! Free headings: legs whose waypoint carries no heading.
//!
//! `.to(x, y)` names a position only. Such a leg reaches the core with
//! [`HeadingSpec::free_heading`] set, its start heading chained from the leg
//! before and no keyframe of its own, and [`resolve_free_headings`] decides
//! what it does with its heading before the route is grouped into plans:
//!
//! - Nothing later requires a heading: the leg keeps the heading it starts
//!   at. Not turning spends no angular time, wheel speed or swept clearance.
//! - A later leg requires one (a waypoint heading or a rotation target): the
//!   turn toward the first required heading starts at the first free leg and
//!   spreads by straight-line distance across every free leg and the
//!   required leg up to its target, so no single leg has to fit the whole
//!   turn into its own time. Free legs that share one plan keep sharing it,
//!   since they all take the same heading spec, and that plan turns across
//!   its whole path.
//! - A mecanum drive is fastest facing its travel, since strafing costs wheel
//!   speed ([`crate::trajectory::MecanumLimits`]). Each plan of free legs
//!   turns toward the direction from its start to its end, forward or
//!   backward, whichever is nearer, as early as the turn rate allows.
//!
//! Legs that hold their heading for another reason, aim, face their travel or
//! carry a Rotation Lock are never free here: a Lock wins over everything
//! inside its stretch, and the free legs before a locked leg keep their
//! heading.
//!
//! After the pass, `free_heading` stays set only on a leg that turns by the
//! route's choice. The planner may hold its start heading instead when the
//! turning footprint finds no route, since the leg's waypoint requires no
//! heading ([`crate::replanner::Replanner::plan_route`]). Every other leg
//! carries an ordinary heading spec, so a free leg that holds plans, reuses
//! plans and replans exactly as a holding leg does. A leg that turns by the
//! route's choice replans toward the heading this pass chose, and holds the
//! live heading instead where that turn finds no route; its arrival then
//! reads the plan's end heading.

use crate::field::{wrap_pi, Point2d};
use crate::portable_math::PortableMath;
use crate::rotation::{HeadingSpec, RotationKeyframe};
use crate::trajectory::TrajectoryConstraints;

/// What the pass reads about one leg besides its heading spec.
#[derive(Debug, Clone, Copy)]
pub struct FreeHeadingLeg {
    /// Where the leg starts: the previous target, or the route's start.
    pub from: Point2d,
    /// The leg's target.
    pub to: Point2d,
    /// The leg's heading is decided elsewhere: it aims, faces its travel,
    /// carries a Rotation Lock or plans through the narrow-span scheduler.
    pub held_elsewhere: bool,
    /// The leg's speed limits, read for a mecanum drive's turn estimate.
    pub constraints: TrajectoryConstraints,
}

impl FreeHeadingLeg {
    fn length(&self) -> f64 {
        (self.to.x_m - self.from.x_m).hypot_p(self.to.y_m - self.from.y_m)
    }
}

/// Whether leg `index` takes part as a free leg: flagged, with no keyframe
/// of its own and nothing else deciding its heading.
fn open(specs: &[HeadingSpec], legs: &[FreeHeadingLeg], index: usize) -> bool {
    let spec = &specs[index];
    spec.free_heading
        && spec.keyframes.is_empty()
        && !spec.face_travel
        && !legs[index].held_elsewhere
}

/// Resolve every free leg's heading in place (see the module docs).
/// `splits(k)` answers whether legs `k` and `k + 1` plan apart even when
/// their heading specs are identical. The work is linear in the number of
/// legs and plans nothing.
pub fn resolve_free_headings(
    specs: &mut [HeadingSpec],
    legs: &[FreeHeadingLeg],
    mut splits: impl FnMut(usize) -> bool,
) {
    assert_eq!(
        specs.len(),
        legs.len(),
        "one leg description per heading spec"
    );
    let n = specs.len();
    let mut chosen = vec![false; n];
    let mut i = 0;
    while i < n {
        if !open(specs, legs, i) {
            i += 1;
            continue;
        }
        let mut j = i;
        while j < n && open(specs, legs, j) {
            j += 1;
        }
        if legs[i].constraints.mecanum.is_some() {
            face_travel_on_mecanum(specs, legs, i, j, &mut splits);
        } else {
            turn_toward_next_required(specs, legs, i, j, &mut splits);
        }
        for k in i..j {
            chosen[k] = !specs[k].keyframes.is_empty();
        }
        i = j;
    }
    for (spec, chosen) in specs.iter_mut().zip(chosen) {
        spec.free_heading = chosen;
    }
}

/// The legs from `from` up to (not including) `to`, cut where `splits` says
/// two neighbours plan apart: one `(first, last)` pair per plan.
fn plans(from: usize, to: usize, splits: &mut impl FnMut(usize) -> bool) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut first = from;
    for k in from..to {
        if k + 1 == to || splits(k) {
            out.push((first, k));
            first = k + 1;
        }
    }
    out
}

/// Swerve: the free legs `[i, j)` turn toward the first heading leg `j`
/// requires, spread by distance up to where it is due, or hold when no leg
/// requires one.
fn turn_toward_next_required(
    specs: &mut [HeadingSpec],
    legs: &[FreeHeadingLeg],
    i: usize,
    j: usize,
    splits: &mut impl FnMut(usize) -> bool,
) {
    let start = specs[i].start_heading_rad;
    // The next leg must be one the bindings chained from these free legs,
    // and it must require a heading of its own.
    let Some(next) = specs.get(j).filter(|next| {
        !legs[j].held_elsewhere
            && !next.face_travel
            && next.start_heading_rad == start
            && !next.keyframes.is_empty()
    }) else {
        return;
    };
    let Some(first) = next.winning_keyframes().next().copied() else {
        return;
    };
    let delta = wrap_pi(first.angle_rad - start);
    if delta == 0.0 {
        return;
    }
    let mut weights: Vec<f64> = (i..j).map(|k| legs[k].length()).collect();
    let mut tail = first.at_fraction * legs[j].length();
    let span = weights.iter().sum::<f64>() + tail;
    if span.is_nan() || span <= 0.0 {
        // coincident waypoints: every leg takes an equal share
        weights.iter_mut().for_each(|w| *w = 1.0);
        tail = first.at_fraction;
    }
    let total = weights.iter().sum::<f64>() + tail;
    // `turned` is the signed turn made by the end of each plan
    let mut turned = 0.0;
    for (first_leg, last_leg) in plans(i, j, splits) {
        let from_heading = wrap_pi(start + turned);
        let share = delta * (weights[first_leg - i..=last_leg - i].iter().sum::<f64>() / total);
        let length: f64 = legs[first_leg..=last_leg]
            .iter()
            .map(FreeHeadingLeg::length)
            .sum();
        let cap = turn_within(
            &specs[first_leg],
            &legs[first_leg].constraints,
            &first,
            length,
        );
        turned += share.clamp(-cap, cap);
        let keyframes = vec![RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: wrap_pi(start + turned),
            max_turn_rate_rad_s: first.max_turn_rate_rad_s,
            max_turn_acceleration_rad_s2: None,
        }];
        for spec in &mut specs[first_leg..=last_leg] {
            spec.start_heading_rad = from_heading;
            spec.keyframes.clone_from(&keyframes);
        }
    }
    specs[j].start_heading_rad = wrap_pi(start + turned);
}

/// The most a plan of free legs `length` meters long in a straight line may
/// turn toward `required`: what its turn rate (the leg's angular limit, and
/// the required heading's own cap) allows over the time the plan takes at
/// its top speed. A path is never shorter than its straight line, so the
/// plan never has to slow for its share; the required leg turns the rest.
fn turn_within(
    spec: &HeadingSpec,
    constraints: &TrajectoryConstraints,
    required: &RotationKeyframe,
    length: f64,
) -> f64 {
    let rate = spec
        .max_angular_velocity_rad_s
        .min(required.max_turn_rate_rad_s.unwrap_or(f64::INFINITY));
    let speed = constraints.max_velocity_mps;
    if !(rate.is_finite() && speed.is_finite() && speed > 0.0) {
        return f64::INFINITY;
    }
    rate.max(0.0) * length / speed
}

/// Mecanum: each plan of the free legs `[i, j)` turns to face its travel,
/// and the legs after them that were chained from the old heading start
/// from the new one.
fn face_travel_on_mecanum(
    specs: &mut [HeadingSpec],
    legs: &[FreeHeadingLeg],
    i: usize,
    j: usize,
    splits: &mut impl FnMut(usize) -> bool,
) {
    let chained = specs[i].start_heading_rad;
    let mut heading = chained;
    for (first_leg, last_leg) in plans(i, j, splits) {
        let from = legs[first_leg].from;
        let to = legs[last_leg].to;
        let length: f64 = legs[first_leg..=last_leg]
            .iter()
            .map(FreeHeadingLeg::length)
            .sum();
        let chord = (to.x_m - from.x_m).hypot_p(to.y_m - from.y_m);
        let mut keyframes = Vec::new();
        if chord > 1e-6 && length > 1e-6 {
            let forward = (to.y_m - from.y_m).atan2_p(to.x_m - from.x_m);
            let backward = wrap_pi(forward + std::f64::consts::PI);
            let facing = if wrap_pi(forward - heading).abs() <= wrap_pi(backward - heading).abs() {
                forward
            } else {
                backward
            };
            let turn = wrap_pi(facing - heading).abs();
            if turn > 0.0 {
                keyframes.push(RotationKeyframe {
                    at_fraction: turn_fraction(
                        &specs[first_leg],
                        &legs[first_leg].constraints,
                        turn,
                        length,
                    ),
                    angle_rad: facing,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
            }
        }
        for spec in &mut specs[first_leg..=last_leg] {
            spec.start_heading_rad = heading;
            spec.keyframes.clone_from(&keyframes);
        }
        if let Some(last) = keyframes.last() {
            heading = last.angle_rad;
        }
    }
    if heading == chained {
        return;
    }
    // the legs after were chained from the heading these legs held
    for spec in &mut specs[j..] {
        if spec.start_heading_rad != chained || spec.face_travel {
            break;
        }
        spec.start_heading_rad = heading;
        if !spec.keyframes.is_empty() {
            break;
        }
    }
}

/// Where along a plan of `length` meters a turn of `turn` radians can be
/// done: the distance covered at the plan's top speed while turning at the
/// turn rate the wheels and the angular limits allow, as a fraction of the
/// plan, never 0 for a turn and at most 1. The top speed bounds the distance
/// from above, so the deadline never asks for a faster turn than the limits
/// give.
fn turn_fraction(
    spec: &HeadingSpec,
    constraints: &TrajectoryConstraints,
    turn: f64,
    length: f64,
) -> f64 {
    if turn <= 0.0 {
        return 1.0;
    }
    let speed = constraints.max_velocity_mps;
    let mut rate = spec.max_angular_velocity_rad_s;
    if let Some(mecanum) = constraints.mecanum {
        if mecanum.turn_radius_m > 0.0 && speed > 0.0 {
            rate = rate.min(speed / mecanum.turn_radius_m);
        }
    }
    if !(rate.is_finite() && rate > 0.0 && speed.is_finite() && speed > 0.0) {
        return 1.0;
    }
    let mut seconds = turn / rate;
    let acceleration = spec.max_angular_acceleration_rad_s2;
    if acceleration.is_finite() && acceleration > 0.0 {
        seconds += rate / acceleration;
    }
    (speed * seconds / length).clamp(0.05, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trajectory::MecanumLimits;

    fn swerve() -> TrajectoryConstraints {
        TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 8.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        }
    }

    fn free(start: f64) -> HeadingSpec {
        HeadingSpec {
            free_heading: true,
            ..HeadingSpec::hold(start)
        }
    }

    fn fixed(start: f64, end: f64) -> HeadingSpec {
        HeadingSpec {
            keyframes: vec![RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: end,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            }],
            ..HeadingSpec::hold(start)
        }
    }

    fn legs(points: &[(f64, f64)], constraints: TrajectoryConstraints) -> Vec<FreeHeadingLeg> {
        points
            .windows(2)
            .map(|pair| FreeHeadingLeg {
                from: Point2d::new(pair[0].0, pair[0].1),
                to: Point2d::new(pair[1].0, pair[1].1),
                held_elsewhere: false,
                constraints,
            })
            .collect()
    }

    #[test]
    fn free_legs_with_nothing_required_after_them_hold() {
        let mut specs = vec![free(0.3), free(0.3)];
        let route = legs(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)], swerve());
        resolve_free_headings(&mut specs, &route, |_| false);
        assert_eq!(specs, vec![HeadingSpec::hold(0.3), HeadingSpec::hold(0.3)]);
    }

    #[test]
    fn free_legs_sharing_a_plan_share_one_turn_toward_the_next_heading() {
        let mut specs = vec![free(0.0), free(0.0), fixed(0.0, 1.5)];
        let route = legs(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (5.0, 0.0)], swerve());
        resolve_free_headings(&mut specs, &route, |_| false);
        assert_eq!(specs[0], specs[1], "one plan turns across both free legs");
        assert!(specs[0].free_heading, "a turn by choice may hold instead");
        assert!((specs[0].keyframes[0].angle_rad - 0.6).abs() < 1e-15);
        assert_eq!(specs[2].start_heading_rad, specs[0].keyframes[0].angle_rad);
        assert_eq!(specs[2].keyframes, fixed(0.0, 1.5).keyframes);
        assert!(!specs[2].free_heading);
    }

    #[test]
    fn free_legs_planned_apart_split_the_turn_by_distance() {
        let mut specs = vec![free(0.0), free(0.0), fixed(0.0, 1.2)];
        let route = legs(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (6.0, 0.0)], swerve());
        resolve_free_headings(&mut specs, &route, |_| true);
        assert_eq!(specs[0].start_heading_rad, 0.0);
        assert!(specs[0].free_heading && specs[1].free_heading);
        assert!((specs[0].keyframes[0].angle_rad - 0.2).abs() < 1e-15);
        assert_eq!(specs[1].start_heading_rad, specs[0].keyframes[0].angle_rad);
        assert!((specs[1].keyframes[0].angle_rad - 0.4).abs() < 1e-15);
        assert_eq!(specs[2].start_heading_rad, specs[1].keyframes[0].angle_rad);
        assert_eq!(specs[2].keyframes[0].angle_rad, 1.2);
    }

    #[test]
    fn a_rotation_target_inside_the_next_leg_counts_its_distance_up_to_the_target() {
        let mut next = fixed(0.0, 1.0);
        next.keyframes[0].at_fraction = 0.5;
        next.free_heading = true;
        let mut specs = vec![free(0.0), next];
        let route = legs(&[(0.0, 0.0), (2.0, 0.0), (6.0, 0.0)], swerve());
        resolve_free_headings(&mut specs, &route, |_| false);
        assert_eq!(specs[0].keyframes[0].angle_rad, 0.5);
        assert_eq!(specs[1].start_heading_rad, 0.5);
        assert_eq!(specs[1].keyframes[0].at_fraction, 0.5);
        assert!(!specs[1].free_heading);
    }

    #[test]
    fn a_free_plan_turns_no_more_than_its_turn_rate_allows_at_top_speed() {
        // a short free leg before a required leg with a long way to go: by
        // distance the free leg would take 1.5 * 1/3 = 0.5 rad, but at
        // 1 rad/s over 1 m at 4 m/s it can turn 0.25 rad without slowing
        let mut specs = vec![
            HeadingSpec {
                max_angular_velocity_rad_s: 1.0,
                ..free(0.0)
            },
            fixed(0.0, 1.5),
        ];
        let route = legs(&[(0.0, 0.0), (1.0, 0.0), (3.0, 0.0)], swerve());
        resolve_free_headings(&mut specs, &route, |_| true);
        assert!((specs[0].keyframes[0].angle_rad - 0.25).abs() < 1e-15);
        assert_eq!(specs[1].start_heading_rad, specs[0].keyframes[0].angle_rad);
        assert_eq!(specs[1].keyframes[0].angle_rad, 1.5);
    }

    #[test]
    fn the_turn_takes_the_short_way_across_the_wrap() {
        let mut specs = vec![free(3.0), fixed(3.0, -3.0)];
        let route = legs(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)], swerve());
        resolve_free_headings(&mut specs, &route, |_| true);
        let middle = specs[0].keyframes[0].angle_rad;
        assert!(
            wrap_pi(middle - 3.0) > 0.0,
            "turns through pi, got {middle}"
        );
    }

    #[test]
    fn a_held_leg_ends_the_free_stretch() {
        let mut specs = vec![free(0.0), fixed(0.0, 1.0)];
        let mut route = legs(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)], swerve());
        route[1].held_elsewhere = true;
        resolve_free_headings(&mut specs, &route, |_| false);
        assert_eq!(specs[0], HeadingSpec::hold(0.0));
    }

    #[test]
    fn a_mecanum_free_leg_turns_to_face_its_travel() {
        let mut constraints = swerve();
        constraints.mecanum = Some(MecanumLimits {
            strafe_efficiency: 0.8,
            turn_radius_m: 0.5,
            reactive_heading: false,
            margin: 0.0,
        });
        let mut specs = vec![free(1.4), HeadingSpec::hold(1.4)];
        let route = legs(&[(0.0, 0.0), (0.0, -8.0), (1.0, -8.0)], constraints);
        resolve_free_headings(&mut specs, &route, |_| true);
        let facing = specs[0].keyframes[0].angle_rad;
        assert!(
            (facing - std::f64::consts::FRAC_PI_2).abs() < 1e-12,
            "backward along -y is nearer to 1.4 than forward, got {facing}"
        );
        assert!(specs[0].keyframes[0].at_fraction < 0.5);
        assert_eq!(
            specs[1].start_heading_rad, facing,
            "the next leg starts facing it"
        );
    }
}
