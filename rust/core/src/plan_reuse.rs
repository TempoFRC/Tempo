//! Work a plan keeps for the plans after it, each part served only where the
//! computation it stands for gives the same bits.
//!
//! A routed preview plans every group of an auto again on each move of a
//! drag, and again for every junction speed, boundary tangent and aim bearing
//! it settles. Most of those plans repeat an earlier one's work after the
//! route is chosen. A plan's route is always chosen as a plan without these
//! records chooses it, through the plan cache's own memos, so whatever reads
//! the cache's state reads it as such a plan would. A plan whose inputs are an
//! earlier plan's to the bit asks the cache for the routes that plan asked,
//! in the same order ([`crate::pathfinding::replay_routes`]); where each is
//! still the route it got, the plan is that plan. Past the route, four
//! results are kept:
//!
//! - the shape a run of legs takes, by the points, limits, ways and obstacles
//!   its search reads;
//! - the fitted spline, by every input the fit reads: the route's points,
//!   curve modes and anchors, and the certificate's context (obstacles, swept
//!   outline, radius, keep-ins, field bounds, handoff tangents);
//! - the sample grid of a spline, by its segments' bits: positions,
//!   derivatives, curvature and arc length, and the ceilings a profile of it
//!   started from;
//! - each profile of a grid: the speeds its forward and backward passes and
//!   its interval bounds read and made.
//!
//! A fit whose inputs are an earlier one's to the bit is that one's result. A grid takes each segment an earlier grid sampled at the
//! same index and spacing, since a sample is evaluated at the segment's index
//! plus its fraction, and adds up its arc length again in order from the
//! first sample: a segment moved to another index, or a change before it,
//! rounds differently. A profile of a grid resumes an earlier profile's
//! steps: a sweep's step whose geometry, carried speed and input speed are
//! the bits the earlier step read makes the bits it made, under the same
//! limits.
//!
//! The records are small and bounded, and none is waited on: a plan that
//! finds one held by another thread works without it, to the same bits.

use std::sync::{Arc, Mutex};

use crate::field::{Alliance, Point2d, Shape};
use crate::follower::FollowerKind;
use crate::pathfinding::{
    lock_if_free, push_footprint, push_keep_in, push_obstacles, push_point, push_sweep,
    words_equal, words_hash,
};
use crate::replanner::ReplannerConfig;
use crate::rotation::HeadingSpec;
use crate::spline::{Sampling, SegmentMode, Spline, Vector2d};
use crate::trajectory::{
    PointSpeedCaps, ProfilePass, Resumed, SpatialSample, Trajectory, TrajectoryConstraints,
};

/// How many records of one kind [`PlanReuse`] keeps, and how many bytes they
/// may hold between them, every variable part of each counted; past either
/// the least recently used go, and a record larger than the bytes alone is
/// not kept.
#[derive(Clone, Copy)]
struct Limits {
    count: usize,
    bytes: usize,
}

/// Intermediate plans kept, with their keys, the routes they asked and their
/// trajectories. A ten-group auto with no angular acceleration limit
/// settles its junctions in two to three dozen plans of a few hundred
/// 72-byte samples each. With the limit every binding writes, the legs
/// that face their travel plan their fallbacks too, and the ten-leg autos
/// of `leg_plan_time.rs` keep 66 plans in 0.7 MiB at the median and 123 in
/// 4.2 MiB at the 90th percentile (2026-11-18, 28.34 rad/s^2). An auto
/// planned again finds its plans only while the records hold all of them:
/// the least recently used goes first, which is the plan the auto asks for
/// next. Two of those 80 autos asked for more than the records hold, 18.1
/// and 21.7 MiB, while every segment took 50 samples: in the larger a leg
/// parked against an obstacle is fitted with 106 segments where its kept
/// route has 5, and each plan refused on the way to that route kept 5,301
/// samples, 988 with its straight segments sampled by their length
/// ([`crate::spline::Sampling::Spaced`]).
const PLANS: Limits = Limits {
    count: 256,
    bytes: 7 << 20,
};

/// Finished plans retain three MiB of the ten MiB plan budget, so large
/// intermediate candidates cannot evict the answers of complete legs.
const FINISHED_PLANS: Limits = Limits {
    count: 256,
    bytes: 3 << 20,
};

/// the fits kept, with their keys, splines and anchors
const FITS: Limits = Limits {
    count: 64,
    bytes: 1 << 20,
};

/// the shapes kept, with their keys, a few hundred words each
const SHAPES: Limits = Limits {
    count: 64,
    bytes: 1 << 18,
};

/// the sample grids kept
const GRIDS: Limits = Limits {
    count: 64,
    bytes: 3 << 20,
};

/// the profiles kept, with the speeds of their passes and the grids they
/// hold, which are counted here too, since a profile keeps its grid alive
const PROFILES: Limits = Limits {
    count: 64,
    bytes: 6 << 20,
};

/// The fits, sample grids and profiles of the latest plans over one plan
/// cache ([`crate::pathfinding::PlanGraphCache::plan_reuse`]).
#[derive(Default)]
pub(crate) struct PlanReuse {
    plans: Mutex<Kept<(PlanKey, Arc<Plan>)>>,
    finished_plans: Mutex<Kept<(PlanKey, Arc<Plan>)>>,
    shapes: Mutex<Kept<(Words, Option<Shaped>)>>,
    fits: Mutex<Kept<(Words, Fit)>>,
    grids: Mutex<GridMemo>,
    profiles: Mutex<Kept<Profile>>,
    /// how much work plans over this record have done that no record
    /// served ([`PlanReuse::work`])
    work: std::sync::atomic::AtomicU64,
}

/// a run's shape and the time its search expects, in seconds
pub(crate) type Shaped = (Vec<crate::shape::ShapeKnot>, f64);

/// Records with their latest use and how many bytes each holds. A record
/// is found by its tags first, which sit in the list of entries itself, so a
/// search reads a record only where its tags match.
struct Kept<T> {
    entries: Vec<Entry<T>>,
    clock: u64,
    /// the bytes the records hold between them
    bytes: usize,
}

struct Entry<T> {
    tags: [u64; 2],
    last_used: u64,
    bytes: usize,
    item: Box<T>,
}

impl<T> Default for Kept<T> {
    fn default() -> Self {
        Kept {
            entries: Vec::new(),
            clock: 0,
            bytes: 0,
        }
    }
}

impl<T> Kept<T> {
    /// the most recently used record whose tags `tagged` accepts and which
    /// `matches` accepts, which counts as a use
    fn find(
        &mut self,
        tagged: impl Fn([u64; 2]) -> bool,
        matches: impl Fn(&T) -> bool,
    ) -> Option<&T> {
        self.clock += 1;
        let clock = self.clock;
        let entry = self
            .entries
            .iter_mut()
            .filter(|entry| tagged(entry.tags) && matches(&entry.item))
            .max_by_key(|entry| entry.last_used)?;
        entry.last_used = clock;
        Some(&entry.item)
    }

    /// each record whose tags `tagged` accepts, with its latest use
    fn tagged(&self, tagged: impl Fn([u64; 2]) -> bool) -> impl Iterator<Item = (&T, u64)> {
        self.entries
            .iter()
            .filter(move |entry| tagged(entry.tags))
            .map(|entry| (&*entry.item, entry.last_used))
    }

    /// keep `item`, tagged `tags` and holding `bytes`, in place of a record
    /// of the same tags `same` says it replaces, else as [`Self::keep`]
    fn keep_in_place(
        &mut self,
        tags: [u64; 2],
        item: T,
        bytes: usize,
        limits: Limits,
        same: impl Fn(&T, &T) -> bool,
    ) {
        if let Some(at) = self
            .entries
            .iter()
            .position(|entry| entry.tags == tags && same(&entry.item, &item))
        {
            self.bytes -= self.entries.swap_remove(at).bytes;
        }
        self.keep(tags, item, bytes, limits);
    }

    /// keep `item`, tagged `tags` and holding `bytes`, unless it alone
    /// passes `limits`; the least recently used others go while the records
    /// pass them. Whether a record is kept decides no plan's bits, only
    /// whether a later plan computes them again.
    fn keep(&mut self, tags: [u64; 2], item: T, bytes: usize, limits: Limits) -> bool {
        if bytes > limits.bytes || limits.count == 0 {
            return false;
        }
        self.clock += 1;
        self.entries.push(Entry {
            tags,
            last_used: self.clock,
            bytes,
            item: Box::new(item),
        });
        self.bytes += bytes;
        while self.entries.len() > limits.count || self.bytes > limits.bytes {
            let Some(oldest) = self
                .entries
                .iter()
                .enumerate()
                .min_by_key(|(_, entry)| entry.last_used)
                .map(|(at, _)| at)
            else {
                break;
            };
            self.bytes -= self.entries.swap_remove(oldest).bytes;
        }
        true
    }
}

/// A run of words and its hash ([`words_hash`]), compared whole.
#[derive(Clone)]
pub(crate) struct Words {
    hash: u64,
    words: Vec<u64>,
}

impl Words {
    fn new(words: Vec<u64>) -> Self {
        Words {
            hash: words_hash(&words),
            words,
        }
    }

    /// Lookup keys need compact storage only when retained in a cache.
    fn compact(&mut self) {
        self.words.shrink_to_fit();
    }

    /// the bytes the words hold, as allocated
    fn bytes(&self) -> usize {
        8 * self.words.capacity()
    }
}

impl PartialEq for Words {
    fn eq(&self, other: &Self) -> bool {
        self.hash == other.hash && words_equal(&self.words, &other.words)
    }
}

/// every input a route plan reads ([`crate::replanner::Replanner`]'s
/// `plan_route_candidate`): its configuration but for the follower gains,
/// the replan settings and the follower latency, which no plan reads; the
/// start; the crossings it honours; the head budget; whether it reports
/// waypoint times; and whether it may align a stopped body first. Every
/// number is kept as its bits, the custom obstacles' coordinates among them,
/// so `-0.0` and `0.0` are different inputs, as they are to the route
/// lookups; the obstacles' names are kept as their bytes.
#[derive(PartialEq)]
pub(crate) struct PlanKey {
    words: Words,
    finished: bool,
}

impl PlanKey {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn of(
        config: &ReplannerConfig,
        from: Point2d,
        crossings: &[crate::traversal::Crossing],
        head_budget_m: Option<f64>,
        reports_times: bool,
        allow_initial_alignment: bool,
    ) -> Self {
        let mut words = Vec::with_capacity(128);
        words.push(config.pack.source_id());
        words.push(alliance_word(config.alliance));
        words.push(config.robot_radius_m.to_bits());
        words.push(config.obstacle_margin_m.to_bits());
        push_footprint(&mut words, config.robot_footprint.as_ref());
        let c = config.constraints;
        words.extend(
            [
                c.max_velocity_mps,
                c.max_acceleration_mps2,
                c.max_centripetal_mps2,
                c.start_velocity_mps,
                c.end_velocity_mps,
                c.max_steer_rate_radps,
            ]
            .map(f64::to_bits),
        );
        mecanum_words(&mut words, c.mecanum);
        drive_words(&mut words, c.drive);
        heading_words(&mut words, &config.heading);
        push_point(&mut words, config.end_position);
        words.push(config.avoid_zone_mask);
        words.push(config.custom_obstacles.len() as u64);
        for obstacle in &config.custom_obstacles {
            words.push(alliance_word(obstacle.alliance));
            push_obstacles(&mut words, std::iter::once(obstacle));
            text_words(&mut words, &obstacle.id);
            match &obstacle.note {
                None => words.push(0),
                Some(note) => {
                    words.push(1);
                    text_words(&mut words, note);
                }
            }
        }
        push_keep_in(&mut words, &config.keep_in);
        crossing_words(&mut words, &config.cross_order);
        words.push(config.terrain_cross_speed_mps.len() as u64);
        words.extend(
            config
                .terrain_cross_speed_mps
                .iter()
                .map(|cap| cap.to_bits()),
        );
        words.push(match config.follower_kind {
            FollowerKind::Trajectory => 0,
            FollowerKind::Differential => 1,
        });
        words.push(config.track_m.to_bits());
        words.push(mode_word(config.curve_mode));
        words.push(config.via_points.len() as u64);
        for &via in &config.via_points {
            push_point(&mut words, via);
        }
        words.push(config.via_speed_caps.len() as u64);
        words.extend(config.via_speed_caps.iter().map(|cap| cap.to_bits()));
        words.push(config.leg_curve_modes.len() as u64);
        words.extend(config.leg_curve_modes.iter().copied().map(mode_word));
        for (tangent, biased) in config
            .boundary_tangents
            .into_iter()
            .zip(config.biased_boundaries)
        {
            match tangent {
                None => words.push(0),
                Some(tangent) => {
                    words.push(if biased { 2 } else { 1 });
                    vector_words(&mut words, tangent);
                }
            }
        }
        curve_words(&mut words, config.curve.as_deref());
        push_point(&mut words, from);
        crossing_words(&mut words, crossings);
        optional_word(&mut words, head_budget_m);
        words.extend([u64::from(reports_times), u64::from(allow_initial_alignment)]);
        PlanKey {
            words: Words::new(words),
            finished: false,
        }
    }

    /// Keep a complete, contact-checked leg apart from its candidates.
    pub(crate) fn finished(mut self) -> Self {
        self.finished = true;
        self
    }

    /// [`Self::of`] for the plan one of a leg's fallbacks makes, which the
    /// same inputs give under another rule: `fallback` names the rule, and
    /// no key [`Self::of`] makes matches it.
    pub(crate) fn of_fallback(
        config: &ReplannerConfig,
        from: Point2d,
        crossings: &[crate::traversal::Crossing],
        head_budget_m: Option<f64>,
        reports_times: bool,
        fallback: u64,
    ) -> Self {
        let mut key = Self::of(config, from, crossings, head_budget_m, reports_times, true);
        key.words.words.extend([u64::MAX, fallback]);
        key.words = Words::new(std::mem::take(&mut key.words.words));
        key
    }

    /// the bytes the key holds
    fn bytes(&self) -> usize {
        self.words.bytes()
    }
}

/// a text's length and its bytes, eight to a word, onto a key's words
fn text_words(words: &mut Vec<u64>, text: &str) {
    words.push(text.len() as u64);
    words.extend(text.as_bytes().chunks(8).map(|chunk| {
        let mut word = [0u8; 8];
        word[..chunk.len()].copy_from_slice(chunk);
        u64::from_le_bytes(word)
    }));
}

fn mode_word(mode: SegmentMode) -> u64 {
    match mode {
        SegmentMode::Smooth => 0,
        SegmentMode::Straight => 1,
    }
}

/// Names the basis keyframe fractions are read on: a fraction of path
/// distance. A plan keyed before the basis was distance carries no such word
/// and never matches one keyed on it.
const KEYFRAME_DISTANCE_BASIS: u64 = 0x6469_7374_616e_6365;

/// A mecanum drivetrain's wheel limits, after a word saying whether the
/// plan has any. Every optional or repeated section of a key opens with its
/// presence or its count, so no section's words run into the next one's.
fn mecanum_words(words: &mut Vec<u64>, mecanum: Option<crate::trajectory::MecanumLimits>) {
    match mecanum {
        None => words.push(0),
        Some(mecanum) => words.extend([
            1,
            mecanum.strafe_efficiency.to_bits(),
            mecanum.turn_radius_m.to_bits(),
            mecanum.margin.to_bits(),
            u64::from(mecanum.reactive_heading),
        ]),
    }
}

/// A drivetrain's acceleration curve ([`crate::trajectory::DriveAcceleration::identity`]),
/// after a word saying whether the plan has one.
fn drive_words(words: &mut Vec<u64>, drive: Option<crate::trajectory::DriveAcceleration>) {
    match drive {
        None => words.push(0),
        Some(drive) => {
            words.push(1);
            words.extend(drive.identity());
        }
    }
}

/// A swerve module's speed and the turn acceleration curve it carries,
/// after a word saying whether the leg has a module speed: the curve's
/// points after their count, zero for none.
fn module_words(words: &mut Vec<u64>, module: Option<crate::rotation::ModuleSpeed>) {
    let Some(module) = module else {
        words.push(0);
        return;
    };
    words.extend([1, module.speed_mps.to_bits(), module.radius_m.to_bits()]);
    let points = module
        .turn_acceleration
        .as_ref()
        .map_or(&[][..], |curve| curve.points());
    words.push(points.len() as u64);
    for point in points {
        words.extend([point[0].to_bits(), point[1].to_bits()]);
    }
}

fn heading_words(words: &mut Vec<u64>, heading: &HeadingSpec) {
    words.extend([
        KEYFRAME_DISTANCE_BASIS,
        heading.start_heading_rad.to_bits(),
        u64::from(heading.face_travel)
            | if heading.no_narrow_turns { 2 } else { 0 }
            | match (heading.free_heading, heading.keyframes.is_empty()) {
                (true, false) => TURN_BY_CHOICE_FLAG,
                (true, true) => HOLD_BY_CHOICE_FLAG,
                (false, _) => 0,
            }
            | if heading.face_travel
                && heading.acceleration_is_bounded()
                && !crate::trajectory::start_turn_lags()
            {
                START_TURN_AT_REST_FLAG
            } else {
                0
            },
        heading.max_angular_velocity_rad_s.to_bits(),
        heading.max_angular_acceleration_rad_s2.to_bits(),
        heading.initial_angular_velocity_rad_s.to_bits(),
        heading.keyframes.len() as u64,
    ]);
    for keyframe in &heading.keyframes {
        words.extend([keyframe.at_fraction.to_bits(), keyframe.angle_rad.to_bits()]);
        optional_word(words, keyframe.max_turn_rate_rad_s);
        optional_word(words, keyframe.max_turn_acceleration_rad_s2);
    }
    words.push(heading.planned_aims.len() as u64);
    for aim in &heading.planned_aims {
        optional_word(words, aim.point.map(|p| p.x_m));
        optional_word(words, aim.point.map(|p| p.y_m));
        words.extend([
            aim.angle_rad.to_bits(),
            aim.from_fraction.to_bits(),
            aim.freeze_radius_m.to_bits(),
        ]);
        optional_word(words, aim.until_fraction);
        optional_word(words, aim.turn_rate_rad_s);
    }
    module_words(words, heading.module_speed);
    words.push(heading.rotation_locks.len() as u64);
    for span in &heading.rotation_locks {
        words.extend([
            span.from.to_bits(),
            span.to.to_bits(),
            u64::from(span.entered_locked),
        ]);
    }
}

/// The heading-mode bit of a leg that turns by the route's choice and may
/// hold its start heading instead when the turn finds no route.
const TURN_BY_CHOICE_FLAG: u64 = 128;

/// The heading-mode bit of a leg that holds its start heading by the
/// route's choice, which takes none of the retries a refused plan of a leg
/// told to hold it takes.
const HOLD_BY_CHOICE_FLAG: u64 = 512;

/// The heading-mode bit of a bounded travel-facing leg planned with its
/// start turn made before it drives on
/// ([`crate::trajectory::StartTurnAtRest`]), whose plan differs from the
/// same leg's lagging one.
const START_TURN_AT_REST_FLAG: u64 = 256;

fn crossing_words(words: &mut Vec<u64>, crossings: &[crate::traversal::Crossing]) {
    words.push(crossings.len() as u64);
    for crossing in crossings {
        words.extend([
            u64::from(crossing.terrain_index),
            crossing.allowance_m.to_bits(),
            u64::from(crossing.anchor),
        ]);
        match crossing.target {
            None => words.push(0),
            Some(target) => {
                words.push(1);
                push_point(words, target.position);
                optional_word(words, target.heading_rad);
                optional_word(words, target.travel_heading_rad);
                words.extend([
                    u64::from(target.entry_reached),
                    u64::from(target.target_reached),
                ]);
            }
        }
    }
}

/// A plan's answer and the routes it asked of its cache, in order.
pub(crate) struct Plan {
    routes: crate::pathfinding::RouteReads,
    trajectory: Option<Trajectory>,
    /// the waypoint times the plan reported, empty where it reported none
    times: Vec<f64>,
}

/// A fit's spline, `None` where it found none, and its route's anchors as
/// the fit left them.
#[derive(Clone)]
struct Fit {
    spline: Option<Spline>,
    target_waypoints: Vec<usize>,
}

fn alliance_word(alliance: Alliance) -> u64 {
    match alliance {
        Alliance::Blue => 0,
        Alliance::Red => 1,
        Alliance::Neutral => 2,
    }
}

fn optional_word(words: &mut Vec<u64>, value: Option<f64>) {
    match value {
        None => words.push(0),
        Some(value) => words.extend([1, value.to_bits()]),
    }
}

fn vector_words(words: &mut Vec<u64>, vector: Vector2d) {
    words.extend([vector.dx_m.to_bits(), vector.dy_m.to_bits()]);
}

fn shape_words(words: &mut Vec<u64>, shape: &Shape) {
    match shape {
        Shape::Rectangle { min, max } => {
            words.push(0);
            push_point(words, *min);
            push_point(words, *max);
        }
        Shape::Polygon { vertices } => {
            words.extend([1, vertices.len() as u64]);
            for &v in vertices {
                push_point(words, v);
            }
        }
        Shape::Circle { center, radius_m } => {
            words.push(2);
            push_point(words, *center);
            words.push(radius_m.to_bits());
        }
    }
}

fn curve_words(words: &mut Vec<u64>, curve: Option<&[crate::shape::ShapeKnot]>) {
    // a route the search takes samples its curve apart from one it does not,
    // even where it found no shape
    words.push(curve.map_or(0, |knots| 1 + knots.len() as u64));
    let knots = curve.unwrap_or_default();
    for knot in knots {
        push_point(words, knot.point);
        vector_words(words, knot.arriving);
        vector_words(words, knot.leaving);
        words.push(u64::from(knot.added));
    }
}

/// every input the search for the shape of a run of legs reads
/// ([`crate::shape::fastest_tangents`]): the obstacles `config` plans around,
/// the robot's `radius`, and the run's `knots`, `legs` and `ways`
pub(crate) fn run_words(
    config: &ReplannerConfig,
    radius: f64,
    knots: &[crate::shape::Knot],
    legs: &[crate::shape::LegLimits],
    ways: &[&[Point2d]],
) -> Words {
    let mut words = Vec::with_capacity(16 + 10 * knots.len() + 8 * ways.len());
    words.push(config.pack.source_id());
    words.push(alliance_word(config.alliance));
    words.extend([
        config.avoid_zone_mask,
        radius.to_bits(),
        config.obstacle_margin_m.to_bits(),
    ]);
    words.push(config.custom_obstacles.len() as u64);
    for obstacle in &config.custom_obstacles {
        words.push(alliance_word(obstacle.alliance));
        push_obstacles(&mut words, std::iter::once(obstacle));
    }
    words.push(knots.len() as u64);
    for knot in knots {
        push_point(&mut words, knot.point);
        words.extend([knot.speed_cap_mps.to_bits(), u64::from(knot.added)]);
        match knot.fixed {
            None => words.push(0),
            Some(tangent) => {
                words.push(1);
                vector_words(&mut words, tangent);
            }
        }
    }
    for leg in legs {
        words
            .extend([leg.speed_mps, leg.acceleration_mps2, leg.centripetal_mps2].map(f64::to_bits));
    }
    for way in ways {
        words.push(way.len() as u64);
        for &point in *way {
            push_point(&mut words, point);
        }
    }
    Words::new(words)
}

/// every input the route fit reads, as bits
/// ([`crate::replanner::Replanner`]'s `fit_route_spline_profiled`): the pack,
/// alliance and masks that make its hard set, the radius, footprint and
/// sweep that make its outline, its keep-ins and handoff tangents, the
/// limits, end speeds and heading profile that size and select its corners,
/// the authored endpoint and full-profile eligibility, the crossings and custom
/// obstacles, and the route's points, curve modes, anchors and crossing windows
pub(crate) fn fit_words(
    config: &ReplannerConfig,
    cross_mask: u64,
    waypoints: &[Point2d],
    modes: &[SegmentMode],
    target_waypoints: &[usize],
    crossing_windows: &[(Option<usize>, usize, Option<f64>)],
) -> Words {
    let mut words = Vec::with_capacity(64 + 2 * waypoints.len());
    words.push(config.pack.source_id());
    words.push(alliance_word(config.alliance));
    words.extend([
        config.avoid_zone_mask,
        cross_mask,
        config.robot_radius_m.to_bits(),
    ]);
    push_footprint(&mut words, config.robot_footprint.as_ref());
    words.push(match config.follower_kind {
        FollowerKind::Trajectory => 0,
        FollowerKind::Differential => 1,
    });
    push_sweep(
        &mut words,
        Some(&crate::visibility_graph::SweepHeading::for_leg(
            config.follower_kind,
            &config.heading,
        )),
    );
    heading_words(&mut words, &config.heading);
    push_point(&mut words, config.end_position);
    words.push(u64::from(
        crate::replanner::Replanner::can_compare_route_profiles(
            config,
            waypoints,
            target_waypoints,
            crossing_windows,
        ),
    ));
    push_keep_in(&mut words, &config.keep_in);
    let c = config.constraints;
    words.extend(
        [
            c.max_velocity_mps,
            c.max_acceleration_mps2,
            c.max_centripetal_mps2,
            c.max_steer_rate_radps,
            c.start_velocity_mps,
            c.end_velocity_mps,
        ]
        .map(f64::to_bits),
    );
    mecanum_words(&mut words, c.mecanum);
    drive_words(&mut words, c.drive);
    for (tangent, biased) in config
        .boundary_tangents
        .into_iter()
        .zip(config.biased_boundaries)
    {
        match tangent {
            None => words.push(0),
            Some(tangent) => {
                words.push(if biased { 2 } else { 1 });
                vector_words(&mut words, tangent);
            }
        }
    }
    curve_words(&mut words, config.curve.as_deref());
    crossing_words(&mut words, &config.cross_order);
    words.push(config.custom_obstacles.len() as u64);
    for obstacle in &config.custom_obstacles {
        words.push(alliance_word(obstacle.alliance));
        push_obstacles(&mut words, std::iter::once(obstacle));
    }
    words.push(waypoints.len() as u64);
    for &point in waypoints {
        push_point(&mut words, point);
    }
    words.push(modes.len() as u64);
    words.extend(modes.iter().copied().map(mode_word));
    words.push(target_waypoints.len() as u64);
    words.extend(target_waypoints.iter().map(|&knot| knot as u64));
    words.push(crossing_windows.len() as u64);
    for &(entry, exit, heading) in crossing_windows {
        match entry {
            None => words.push(0),
            Some(entry) => words.extend([1, entry as u64]),
        }
        words.push(exit as u64);
        optional_word(&mut words, heading);
    }
    Words::new(words)
}

/// The latest sample grids, and by each segment they sampled the grid that
/// sampled it latest.
#[derive(Default)]
struct GridMemo {
    grids: Kept<Arc<Grid>>,
    /// by [`segment_hash`], a grid holding that segment at that index and
    /// spacing, while any record holds the grid
    segments: std::collections::HashMap<u64, std::sync::Weak<Grid>>,
}

/// past how many segments [`GridMemo::segments`] lets go of those whose
/// grids no record holds
const SEGMENT_INDEX: usize = 4096;

/// A spline's sample grid ([`PlanReuse::grid`]): the samples the trajectory
/// builder takes of it, and the step in arc length into each.
pub(crate) struct Grid {
    /// the spline's segments as bits, eight words each
    spline: Vec<u64>,
    /// whether it gives short, gentle segments half their samples
    /// ([`halves_in`])
    halves: bool,
    /// [`grid_hash`] of `spline` and `halves`
    hash: u64,
    /// [`segment_hash`] of the first segment, zero for none
    first_segment: u64,
    /// how each segment is sampled
    sampling: Sampling,
    /// the index of each segment's first sample
    starts: Vec<usize>,
    pub(crate) samples: Vec<SpatialSample>,
    /// the arc length each sample adds to the one before it, zero for the
    /// first
    steps: Vec<f64>,
}

/// a hash of segment `index` of a spline's words sampled as `sampling`
/// samples it
fn segment_hash(spline: &[u64], index: usize, sampling: Sampling) -> u64 {
    let mut words = [0; 10];
    words[..8].copy_from_slice(&spline[8 * index..8 * index + 8]);
    words[8] = index as u64;
    words[9] = sampling.word();
    words_hash(&words)
}

/// whether `sampling` gives the short, gentle segments of `spline` half their
/// samples ([`Spline::halves_short`]): only a spaced grid does
fn halves_in(spline: &Spline, sampling: Sampling) -> bool {
    sampling == Sampling::Spaced && spline.halves_short()
}

/// a hash of a spline's words and of whether its grid halves short segments
fn grid_hash(words: &[u64], halves: bool) -> u64 {
    words_hash(words) ^ u64::from(halves)
}

fn spline_words(spline: &Spline) -> Vec<u64> {
    let mut words = Vec::with_capacity(8 * spline.segment_count());
    for segment in spline.segments() {
        push_point(&mut words, segment.p0);
        push_point(&mut words, segment.p1);
        vector_words(&mut words, segment.t0);
        vector_words(&mut words, segment.t1);
    }
    words
}

impl Grid {
    /// the bytes this grid holds
    fn held_bytes(&self) -> usize {
        std::mem::size_of::<Self>()
            + 8 * self.spline.capacity()
            + self.samples.capacity() * std::mem::size_of::<SpatialSample>()
            + 8 * self.steps.capacity()
            + std::mem::size_of::<usize>() * self.starts.capacity()
    }

    /// whether this is the grid of `spline`, with hash `hash`, sampled as
    /// `sampling` samples it
    fn is_of(&self, spline: &[u64], halves: bool, hash: u64, sampling: Sampling) -> bool {
        self.hash == hash
            && self.halves == halves
            && self.sampling == sampling
            && words_equal(&self.spline, spline)
    }

    /// whether this grid holds segment `index` of `spline` sampled as
    /// `sampling` samples it
    fn holds_segment(&self, spline: &[u64], index: usize, sampling: Sampling) -> bool {
        let words = 8 * index..8 * index + 8;
        self.sampling == sampling
            && self.spline.len() >= words.end
            && words_equal(&self.spline[words.clone()], &spline[words])
    }

    /// the samples the trajectory builder takes of `spline`, whose words
    /// are `words`, each segment an earlier grid `donor` names sampled at
    /// the same index and spacing taken from it, with the arc length added
    /// up again from the first sample
    fn sample(
        spline: &Spline,
        words: Vec<u64>,
        sampling: Sampling,
        donor: impl Fn(&[u64], usize) -> Option<Arc<Grid>>,
    ) -> Grid {
        let segments = spline.segment_count();
        let starts = sampling.knot_indices(spline);
        let total = starts.last().copied().unwrap_or(0) + 1;
        let mut samples: Vec<SpatialSample> = Vec::with_capacity(total);
        let mut steps = Vec::with_capacity(total);
        let mut arc_length = 0.0;
        let mut previous: Option<Point2d> = None;
        let mut take = |sample: SpatialSample, step: Option<f64>| {
            let mut sample = sample;
            let step = match (previous, step) {
                (None, _) => 0.0,
                (Some(_), Some(step)) => step,
                (Some(before), None) => {
                    let dx = sample.position.x_m - before.x_m;
                    let dy = sample.position.y_m - before.y_m;
                    (dx * dx + dy * dy).sqrt()
                }
            };
            if previous.is_some() {
                arc_length += step;
            }
            sample.arc_length_m = arc_length;
            previous = Some(sample.position);
            samples.push(sample);
            steps.push(step);
        };
        let evaluated = |index: usize, s: f64, basis: Option<&crate::spline::SamplingBasis>| {
            let (position, tangent, second) = basis.map_or_else(
                || spline.evaluate_with_derivatives_in(index, s),
                |basis| basis.evaluate(&spline.segments()[index]),
            );
            SpatialSample::of(position, tangent, second)
        };
        for index in 0..segments {
            let n = starts[index + 1] - starts[index];
            // a donor holds the segment's bits at this index under this
            // sampling, though not its count where one halves the segment
            // and the other does not
            let donor = donor(&words, index).filter(|grid| {
                grid.starts
                    .get(index + 1)
                    .is_some_and(|end| end - grid.starts[index] == n)
            });
            if let Some(grid) = donor {
                for i in 0..n {
                    let at = grid.starts[index] + i;
                    // A segment's first sample steps from the segment before it,
                    // which the donor need not share.
                    take(grid.samples[at], (i > 0).then(|| grid.steps[at]));
                }
            } else {
                crate::spline::with_sampling_basis(index, n, |basis| {
                    for i in 0..n {
                        take(
                            evaluated(
                                index,
                                index as f64 + i as f64 / n as f64,
                                basis.as_ref().map(|b| b.at(i)),
                            ),
                            None,
                        );
                    }
                });
            }
        }
        take(evaluated(segments, segments as f64, None), None);
        let halves = halves_in(spline, sampling);
        Grid {
            halves,
            hash: grid_hash(&words, halves),
            first_segment: if segments > 0 {
                segment_hash(&words, 0, sampling)
            } else {
                0
            },
            spline: words,
            sampling,
            starts,
            samples,
            steps,
        }
    }
}

/// the inputs of a profile ([`Trajectory::build_profiled_kept`]) a later
/// profile resumes it by, as bits: what its ceilings read, and the limits
/// its sweeps read
pub(crate) struct ProfileInputs {
    /// samples per segment, the speed, centripetal and steering limits, the
    /// track, speed zones and point caps
    ceiling: Words,
    /// the acceleration, centripetal and steering limits every sweep step
    /// reads, and the drive curve a forward step reads, every term of it
    /// after a word saying whether there is one
    sweeps: Vec<u64>,
}

impl ProfileInputs {
    pub(crate) fn of(
        constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        speed_zones: &[(Shape, f64)],
        point_caps: &PointSpeedCaps<'_>,
        differential_track_m: Option<f64>,
    ) -> Self {
        let mut ceiling = vec![
            samples_per_segment.into().word(),
            constraints.max_velocity_mps.to_bits(),
            constraints.max_centripetal_mps2.to_bits(),
            constraints.max_steer_rate_radps.to_bits(),
        ];
        optional_word(&mut ceiling, differential_track_m);
        ceiling.push(speed_zones.len() as u64);
        for (shape, cap) in speed_zones {
            shape_words(&mut ceiling, shape);
            ceiling.push(cap.to_bits());
        }
        match point_caps {
            PointSpeedCaps::Positions(caps) => {
                ceiling.extend([0, caps.len() as u64]);
                for &(at, cap) in caps.iter() {
                    push_point(&mut ceiling, at);
                    ceiling.push(cap.to_bits());
                }
            }
            PointSpeedCaps::Knots { points, intervals } => {
                ceiling.extend([1, points.len() as u64]);
                for &(knot, cap) in points.iter() {
                    ceiling.extend([knot as u64, cap.to_bits()]);
                }
                ceiling.push(intervals.len() as u64);
                for &(entry, exit, cap) in intervals.iter() {
                    ceiling.extend([entry as u64, exit as u64, cap.to_bits()]);
                }
            }
        }
        ProfileInputs {
            ceiling: Words::new(ceiling),
            sweeps: {
                let mut sweeps = vec![
                    constraints.max_acceleration_mps2.to_bits(),
                    constraints.max_centripetal_mps2.to_bits(),
                    constraints.max_steer_rate_radps.to_bits(),
                ];
                drive_words(&mut sweeps, constraints.drive);
                sweeps
            },
        }
    }
}

impl ProfileInputs {
    /// These inputs with the module speed a travel-facing leg's ceilings
    /// share with its turn rate ([`crate::trajectory::Trajectory`]'s
    /// face-travel ceiling), after a word saying whether it has one.
    pub(crate) fn with_module_ceiling(
        mut self,
        module: Option<crate::rotation::ModuleSpeed>,
    ) -> Self {
        let mut words = std::mem::take(&mut self.ceiling.words);
        match module {
            None => words.push(0),
            Some(module) => {
                words.extend([1, module.speed_mps.to_bits(), module.radius_m.to_bits()]);
            }
        }
        self.ceiling = Words::new(words);
        self
    }
}

/// One profile of a grid: its inputs and its passes' speeds. Its record is
/// tagged with the grid's [`Grid::hash`] and [`Grid::first_segment`]. A
/// profile whose inputs are an earlier one's to the bit belongs to a plan
/// the plan records serve whole, so a profile keeps no trajectory; a later
/// profile of the same grid and inputs resumes every step of its sweeps.
struct Profile {
    grid: Arc<Grid>,
    inputs: ProfileInputs,
    passes: Arc<[ProfilePass; 2]>,
}

/// whether two grids are one: the same record, or samples of the same
/// spline at the same spacing
fn same_grid(a: &Arc<Grid>, b: &Arc<Grid>) -> bool {
    Arc::ptr_eq(a, b) || a.is_of(&b.spline, b.halves, b.hash, b.sampling)
}

/// how many leading samples two grids share to the bit in everything a
/// profile's sweeps read of them: arc length, curvature and unit tangent
fn shared_geometry(a: &Arc<Grid>, b: &Arc<Grid>) -> usize {
    if same_grid(a, b) {
        return a.samples.len();
    }
    a.samples
        .iter()
        .zip(&b.samples)
        .take_while(|(a, b)| {
            a.arc_length_m.to_bits() == b.arc_length_m.to_bits()
                && a.curvature.to_bits() == b.curvature.to_bits()
                && a.unit.dx_m.to_bits() == b.unit.dx_m.to_bits()
                && a.unit.dy_m.to_bits() == b.unit.dy_m.to_bits()
        })
        .count()
}

/// An earlier profile a new one resumes from ([`PlanReuse::resumable`]).
pub(crate) struct Resume {
    passes: Arc<[ProfilePass; 2]>,
    /// how many leading samples the two grids share ([`Resumed::geometry`])
    geometry: usize,
    /// whether the new profile's ceilings are the earlier one's: the same
    /// grid and every input the ceilings read
    same_ceiling: bool,
}

impl Resume {
    /// the ceilings the earlier profile started from, when they are the new
    /// profile's
    pub(crate) fn ceiling(&self) -> Option<&[f64]> {
        self.same_ceiling.then(|| self.passes[0].ceiling())
    }

    /// the earlier profile's pass `index` to resume: the first, or the
    /// second that a heading's turn time called for
    pub(crate) fn pass(&self, index: usize) -> Option<Resumed<'_>> {
        Some(Resumed {
            pass: self.passes.get(index)?,
            geometry: self.geometry,
        })
        .filter(|resumed| resumed.pass.ceiling().len() >= resumed.geometry)
    }
}

impl PlanReuse {
    /// the trajectory and waypoint times of an earlier plan with inputs
    /// `key`, where every route it asked of `cache` is still the route it
    /// got when asked again now ([`crate::pathfinding::replay_routes`])
    pub(crate) fn planned(
        &self,
        key: &PlanKey,
        cache: &crate::pathfinding::PlanGraphCache,
    ) -> Option<(Option<Trajectory>, Vec<f64>)> {
        let plan = {
            let mut plans = lock_if_free(if key.finished {
                &self.finished_plans
            } else {
                &self.plans
            })?;
            let (_, plan) =
                plans.find(|[hash, _]| hash == key.words.hash, |(kept, _)| kept == key)?;
            Arc::clone(plan)
        };
        crate::pathfinding::replay_routes(cache, &plan.routes)
            .then(|| (plan.trajectory.clone(), plan.times.clone()))
    }

    /// keep a plan with inputs `key`, the routes it asked and its answer
    pub(crate) fn keep_plan(
        &self,
        mut key: PlanKey,
        routes: crate::pathfinding::RouteReads,
        trajectory: &Option<Trajectory>,
        times: &[f64],
    ) {
        let (store, limits) = if key.finished {
            (&self.finished_plans, FINISHED_PLANS)
        } else {
            (&self.plans, PLANS)
        };
        if let Some(mut plans) = lock_if_free(store) {
            key.words.compact();
            let plan = Plan {
                routes,
                trajectory: trajectory.clone(),
                times: times.to_vec(),
            };
            // the copy kept is counted, which holds no room its samples
            // have not filled, with what a contact check of a copy served
            // later may leave with it
            let bytes = std::mem::size_of::<(PlanKey, Arc<Plan>, Plan)>()
                + key.bytes()
                + crate::pathfinding::route_reads_bytes(&plan.routes)
                + plan.trajectory.as_ref().map_or(0, |trajectory| {
                    trajectory.held_bytes() + trajectory.contact_kept_bytes()
                })
                + 8 * times.len();
            let plan = Arc::new(plan);
            // a plan whose replay failed is made again in place of its
            // record
            let tags = [key.words.hash, 0];
            plans.keep_in_place(tags, (key, plan), bytes, limits, |(kept, _), (key, _)| {
                kept == key
            });
        }
    }

    /// The shape of the inputs `key` names, or none where the search found
    /// none; on inputs no record holds, `search` finds it and the result is
    /// kept.
    pub(crate) fn shape(
        &self,
        mut key: Words,
        search: impl FnOnce() -> Option<Shaped>,
    ) -> Option<Shaped> {
        if let Some(mut shapes) = lock_if_free(&self.shapes) {
            if let Some((_, kept)) =
                shapes.find(|[hash, _]| hash == key.hash, |(words, _)| *words == key)
            {
                return kept.clone();
            }
        }
        let shape = search();
        if let Some(mut shapes) = lock_if_free(&self.shapes) {
            key.compact();
            let bytes = std::mem::size_of::<(Words, Option<Shaped>)>()
                + key.bytes()
                + shape.as_ref().map_or(0, |(knots, _)| {
                    knots.capacity() * std::mem::size_of::<crate::shape::ShapeKnot>()
                });
            shapes.keep([key.hash, 0], (key, shape.clone()), bytes, SHAPES);
        }
        shape
    }

    /// the spline a fit with inputs `key` found, its anchors written to
    /// `target_waypoints`; on a fit no record holds, `fit` fits it and the
    /// result is kept. A fit that unwinds keeps nothing.
    pub(crate) fn fit(
        &self,
        mut key: Words,
        target_waypoints: &mut [usize],
        fit: impl FnOnce(&mut [usize]) -> Option<Spline>,
    ) -> Option<Spline> {
        if let Some(mut fits) = lock_if_free(&self.fits) {
            if let Some((_, kept)) = fits.find(
                |[hash, _]| hash == key.hash,
                |(words, kept)| {
                    *words == key && kept.target_waypoints.len() == target_waypoints.len()
                },
            ) {
                target_waypoints.copy_from_slice(&kept.target_waypoints);
                return kept.spline.clone();
            }
        }
        let spline = fit(target_waypoints);
        self.note_work(
            spline
                .as_ref()
                .map_or(1, |spline| spline.segment_count() as u64),
        );
        if let Some(mut fits) = lock_if_free(&self.fits) {
            key.compact();
            let bytes = std::mem::size_of::<(Words, Fit)>()
                + key.bytes()
                + spline.as_ref().map_or(0, Spline::held_bytes)
                + 8 * target_waypoints.len();
            fits.keep(
                [key.hash, 0],
                (
                    key,
                    Fit {
                        spline: spline.clone(),
                        target_waypoints: target_waypoints.to_vec(),
                    },
                ),
                bytes,
                FITS,
            );
        }
        spline
    }

    /// the sample grid of `spline` sampled as `sampling` samples it
    pub(crate) fn grid(&self, spline: &Spline, sampling: impl Into<Sampling>) -> Arc<Grid> {
        let words = spline_words(spline);
        let sampling = match sampling.into() {
            Sampling::Uniform(per_segment) => Sampling::Uniform(per_segment.max(2)),
            Sampling::Spaced => Sampling::Spaced,
        };
        let n = sampling;
        let halves = halves_in(spline, sampling);
        let hash = grid_hash(&words, halves);
        let Some(mut memo) = lock_if_free(&self.grids) else {
            return Arc::new(Grid::sample(spline, words, sampling, |_, _| None));
        };
        if let Some(grid) = memo.grids.find(
            |[kept, _]| kept == hash,
            |grid| grid.is_of(&words, halves, hash, n),
        ) {
            return Arc::clone(grid);
        }
        let GridMemo { grids, segments } = &mut *memo;
        let grid = Arc::new(Grid::sample(spline, words, sampling, |words, index| {
            segments
                .get(&segment_hash(words, index, n))
                .and_then(std::sync::Weak::upgrade)
                .filter(|grid| grid.holds_segment(words, index, n))
        }));
        let bytes = grid.held_bytes();
        // a grid not kept leaves the index as it was, so the index names
        // only grids within the grids' bytes, and those that left them
        // until the next pruning
        if grids.keep([grid.hash, 0], Arc::clone(&grid), bytes, GRIDS) {
            if segments.len() > SEGMENT_INDEX {
                segments.retain(|_, grid| grid.strong_count() > 0);
            }
            for index in 0..grid.spline.len() / 8 {
                segments.insert(segment_hash(&grid.spline, index, n), Arc::downgrade(&grid));
            }
        }
        grid
    }

    /// the earlier profile under the same sweep limits that shares the most
    /// leading samples with `grid`, the most recent of those
    pub(crate) fn resumable(&self, grid: &Arc<Grid>, inputs: &ProfileInputs) -> Option<Resume> {
        let profiles = lock_if_free(&self.profiles)?;
        let mut best: Option<(usize, u64, &Profile)> = None;
        // a grid that shares no first segment shares at most its first
        // sample
        let related = |[hash, first]: [u64; 2]| hash == grid.hash || first == grid.first_segment;
        for (profile, last_used) in profiles.tagged(related) {
            if profile.inputs.sweeps != inputs.sweeps {
                continue;
            }
            let geometry = shared_geometry(grid, &profile.grid)
                .min(grid.samples.len())
                .min(profile.grid.samples.len());
            if geometry < 2 {
                continue;
            }
            if best.map_or(true, |(most, latest, _)| {
                geometry > most || (geometry == most && last_used > latest)
            }) {
                best = Some((geometry, last_used, profile));
            }
        }
        let (geometry, _, profile) = best?;
        Some(Resume {
            passes: Arc::clone(&profile.passes),
            geometry,
            same_ceiling: same_grid(grid, &profile.grid)
                && profile.inputs.ceiling == inputs.ceiling,
        })
    }

    /// keep a profile of `grid` with `inputs` and its passes
    pub(crate) fn keep_profile(
        &self,
        grid: Arc<Grid>,
        mut inputs: ProfileInputs,
        passes: [ProfilePass; 2],
    ) {
        self.note_work(grid.samples.len() as u64);
        if let Some(mut profiles) = lock_if_free(&self.profiles) {
            inputs.ceiling.compact();
            let bytes = std::mem::size_of::<Profile>()
                + grid.held_bytes()
                + inputs.ceiling.bytes()
                + passes.iter().map(ProfilePass::held_bytes).sum::<usize>();
            profiles.keep(
                [grid.hash, grid.first_segment],
                Profile {
                    grid,
                    inputs,
                    passes: Arc::new(passes),
                },
                bytes,
                PROFILES,
            );
        }
    }

    fn note_work(&self, amount: u64) {
        self.work
            .fetch_add(amount, std::sync::atomic::Ordering::Relaxed);
    }

    /// how much work plans over this record have done that no record served:
    /// one unit per spline segment fitted and per sample profiled. A caller
    /// that splits a plan's work into bounded runs reads it between them.
    pub(crate) fn work(&self) -> u64 {
        self.work.load(std::sync::atomic::Ordering::Relaxed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_aim_freeze_radius_changes_the_plan_identity() {
        let mut heading = HeadingSpec::hold(0.0);
        heading.planned_aims.push(crate::rotation::PlannedAim {
            point: Some(Point2d::new(1.0, 2.0)),
            angle_rad: 0.0,
            freeze_radius_m: 0.1,
            from_fraction: 0.0,
            until_fraction: None,
            turn_rate_rad_s: None,
        });
        let mut first = Vec::new();
        heading_words(&mut first, &heading);
        heading.planned_aims[0].freeze_radius_m = 0.5;
        let mut second = Vec::new();
        heading_words(&mut second, &heading);
        assert_ne!(first, second);
    }

    /// A plan or a profile made under one drive curve is never taken for
    /// another's, and one without a curve says so in one word.
    #[test]
    fn the_drive_curve_is_part_of_the_plan_and_profile_identity() {
        let drive = crate::trajectory::DriveAcceleration {
            rest_mps2: 7.5,
            current_slope: 0.9,
            voltage_slope: 10.9,
            top_mps: 4.8,
            supply: None,
            measured: None,
        };
        let mut none = Vec::new();
        drive_words(&mut none, None);
        assert_eq!(none, [0]);
        let (mut a, mut b) = (Vec::new(), Vec::new());
        drive_words(&mut a, Some(drive));
        drive_words(
            &mut b,
            Some(crate::trajectory::DriveAcceleration {
                voltage_slope: 11.0,
                ..drive
            }),
        );
        assert_ne!(a, b);
        let mut supplied = Vec::new();
        drive_words(
            &mut supplied,
            Some(crate::trajectory::DriveAcceleration {
                supply: Some(crate::trajectory::SupplyLimit {
                    per_amp_mps2: 0.06,
                    stator_a: 120.0,
                    supply_w: 600.0,
                    resistance_ohm: 0.025,
                    emf_v_per_mps: 2.7,
                }),
                ..drive
            }),
        );
        assert_ne!(a, supplied);
        // presence, four terms, no supply limit, no measured points
        assert_eq!(a.len(), 7);
        let inputs = |drive| {
            ProfileInputs::of(
                TrajectoryConstraints {
                    drive,
                    ..TrajectoryConstraints::defaults()
                },
                50,
                &[],
                &PointSpeedCaps::Positions(&[]),
                None,
            )
            .sweeps
        };
        assert_ne!(inputs(None), inputs(Some(drive)));
    }

    /// A route the curve search takes and one it does not sample the same
    /// curve apart, so neither's plan is taken for the other's.
    #[test]
    fn a_curve_search_that_found_no_shape_is_part_of_the_plan_identity() {
        let words = |curve| {
            let mut words = Vec::new();
            curve_words(&mut words, curve);
            words
        };
        assert_ne!(words(None), words(Some(&[])));
    }

    #[test]
    fn the_narrow_spot_switch_keeps_the_key_length_and_changes_its_bits() {
        let mut heading = HeadingSpec::hold(0.0);
        let mut off = Vec::new();
        heading_words(&mut off, &heading);
        heading.no_narrow_turns = true;
        let mut key = Vec::new();
        heading_words(&mut key, &heading);
        assert_eq!(key.len(), off.len());
        assert_ne!(key, off);
    }
    #[test]
    fn rotation_locks_preserve_unlocked_keys_and_distinguish_locked_plans() {
        use crate::rotation_locks::LockSpan;
        let mut heading = HeadingSpec::hold(0.0);
        let mut unlocked = Vec::new();
        heading_words(&mut unlocked, &heading);
        let mut keys = vec![unlocked.clone()];
        for spans in [
            vec![LockSpan {
                from: 0.2,
                to: 0.6,
                entered_locked: false,
            }],
            vec![LockSpan {
                from: 0.0,
                to: 0.6,
                entered_locked: true,
            }],
            vec![LockSpan {
                from: 0.2,
                to: 1.0,
                entered_locked: false,
            }],
        ] {
            heading.rotation_locks = spans;
            let mut key = Vec::new();
            heading_words(&mut key, &heading);
            assert!(!keys.contains(&key));
            keys.push(key);
        }
        heading.rotation_locks.clear();
        let mut cleared = Vec::new();
        heading_words(&mut cleared, &heading);
        assert_eq!(cleared, unlocked);
    }

    use crate::rotation::RotationKeyframe;

    /// a seeded xorshift generator
    struct Rng(u64);

    impl Rng {
        fn unit(&mut self) -> f64 {
            let mut x = self.0;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            self.0 = x;
            (x >> 11) as f64 / (1u64 << 53) as f64
        }

        fn within(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.unit()
        }

        fn below(&mut self, n: usize) -> usize {
            ((self.unit() * n as f64) as usize).min(n - 1)
        }
    }

    /// three to seven points zigzagging across a field, a metre or two apart
    fn route(rng: &mut Rng) -> Vec<Point2d> {
        let count = 3 + rng.below(5);
        let mut at = Point2d::new(rng.within(1.0, 3.0), rng.within(1.0, 7.0));
        (0..count)
            .map(|_| {
                let point = at;
                at = Point2d::new(at.x_m + rng.within(0.3, 2.0), rng.within(1.0, 7.0));
                point
            })
            .collect()
    }

    fn samples_bits(samples: &[SpatialSample]) -> Vec<u64> {
        samples
            .iter()
            .flat_map(|s| {
                [
                    s.position.x_m,
                    s.position.y_m,
                    s.tangent.dx_m,
                    s.tangent.dy_m,
                    s.curvature,
                    s.arc_length_m,
                    s.unit.dx_m,
                    s.unit.dy_m,
                ]
            })
            .map(f64::to_bits)
            .collect()
    }

    /// A grid that takes segments from earlier grids, some at the same index
    /// behind a changed segment and some after one, samples the spline as
    /// the trajectory builder does: each sample's evaluation, and its arc
    /// length added up again in order from the first.
    #[test]
    fn a_grid_of_kept_segments_samples_as_the_builder_does() {
        let mut rng = Rng(0x5eed_0001);
        let mut donated = 0;
        for _ in 0..300 {
            let reuse = PlanReuse::default();
            let points = route(&mut rng);
            let first = Spline::fit_catmull_rom(&points).expect("spline");
            let _ = reuse.grid(&first, 50);
            let mut moved = points.clone();
            let index = rng.below(moved.len());
            moved[index].x_m += rng.within(-0.2, 0.2);
            moved[index].y_m += rng.within(-0.2, 0.2);
            let spline = Spline::fit_catmull_rom(&moved).expect("spline");
            let grid = reuse.grid(&spline, 50);
            let expected = crate::trajectory::sample_spline(&spline, 50);
            assert!(
                samples_bits(&grid.samples) == samples_bits(&expected),
                "the kept grid of a moved route samples it as the builder does"
            );
            donated += first
                .segments()
                .iter()
                .zip(spline.segments())
                .filter(|(a, b)| spline_words_of(a) == spline_words_of(b))
                .count();
        }
        assert!(donated > 300, "routes keep segments to take: {donated}");
    }

    fn spline_words_of(segment: &crate::spline::SplineSegment) -> Vec<u64> {
        [
            segment.p0.x_m,
            segment.p0.y_m,
            segment.p1.x_m,
            segment.p1.y_m,
            segment.t0.dx_m,
            segment.t0.dy_m,
            segment.t1.dx_m,
            segment.t1.dy_m,
        ]
        .map(f64::to_bits)
        .to_vec()
    }

    /// the profile of `spline`, with its records in `reuse` or none
    fn profile(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        heading: &HeadingSpec,
        caps: &[(Point2d, f64)],
        reuse: Option<&PlanReuse>,
    ) -> Trajectory {
        Trajectory::build_profiled_kept(
            spline,
            constraints,
            50,
            &[],
            PointSpeedCaps::Positions(caps),
            None,
            heading,
            None,
            reuse,
        )
    }

    /// A profile resumed from an earlier one, after the start or end speed,
    /// the speed or centripetal limit, a point cap or the route's last point
    /// changed, or a heading's turn time called for a second pass, is to the
    /// bit the profile made in full; and so is its repeat, which resumes every
    /// step of its sweeps.
    #[test]
    fn a_resumed_profile_is_the_profile_made_in_full() {
        let mut rng = Rng(0x5eed_0002);
        let mut resumed = 0;
        for case in 0..400 {
            let reuse = PlanReuse::default();
            let points = route(&mut rng);
            let spline = Spline::fit_catmull_rom(&points).expect("spline");
            let constraints = TrajectoryConstraints {
                max_velocity_mps: rng.within(1.0, 4.5),
                max_acceleration_mps2: rng.within(1.0, 4.0),
                max_centripetal_mps2: rng.within(1.0, 8.0),
                start_velocity_mps: [0.0, rng.within(0.0, 2.0)][rng.below(2)],
                end_velocity_mps: [0.0, rng.within(0.0, 2.0)][rng.below(2)],
                max_steer_rate_radps: [0.0, rng.within(2.0, 8.0)][rng.below(2)],
                mecanum: None,
                drive: None,
            };
            let mut heading = HeadingSpec::hold(0.0);
            if case % 3 == 0 {
                heading.keyframes.push(RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: rng.within(-3.0, 3.0),
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
                heading = heading
                    .with_max_angular_velocity(rng.within(1.0, 6.0))
                    .with_max_angular_acceleration(rng.within(1.0, 12.0));
            }
            let caps = if case % 4 == 0 {
                vec![(points[1], rng.within(0.3, 2.0))]
            } else {
                Vec::new()
            };
            let first = profile(&spline, constraints, &heading, &caps, Some(&reuse));
            let first_in_full = profile(&spline, constraints, &heading, &caps, None);
            assert_eq!(
                first.bits_digest(),
                first_in_full.bits_digest(),
                "case {case}"
            );

            let mut changed = constraints;
            let mut changed_caps = caps.clone();
            let mut changed_spline = spline.clone();
            match rng.below(5) {
                0 => changed.start_velocity_mps = rng.within(0.0, 3.0),
                1 => changed.end_velocity_mps = rng.within(0.0, 3.0),
                2 => changed.max_velocity_mps *= rng.within(0.6, 1.4),
                3 => changed_caps = vec![(points[1], rng.within(0.3, 2.0))],
                _ => {
                    let mut moved = points.clone();
                    let last = moved.len() - 1;
                    moved[last].x_m += rng.within(-0.3, 0.3);
                    changed_spline = Spline::fit_catmull_rom(&moved).expect("spline");
                }
            }
            let grid = reuse.grid(&changed_spline, 50);
            let inputs = ProfileInputs::of(
                changed,
                50,
                &[],
                &PointSpeedCaps::Positions(&changed_caps),
                None,
            );
            resumed += usize::from(reuse.resumable(&grid, &inputs).is_some());
            let again = profile(
                &changed_spline,
                changed,
                &heading,
                &changed_caps,
                Some(&reuse),
            );
            let again_in_full = profile(&changed_spline, changed, &heading, &changed_caps, None);
            assert_eq!(
                again.bits_digest(),
                again_in_full.bits_digest(),
                "case {case}"
            );
            let repeat = profile(
                &changed_spline,
                changed,
                &heading,
                &changed_caps,
                Some(&reuse),
            );
            assert_eq!(
                repeat.bits_digest(),
                again_in_full.bits_digest(),
                "case {case}"
            );
        }
        assert!(
            resumed > 300,
            "changed profiles resume earlier ones: {resumed}"
        );
    }

    /// a route config over a 16 x 8 m field with one custom circle at `center`
    fn config_avoiding(center: Point2d) -> ReplannerConfig {
        let pack = crate::field::parse_game_pack(
            "[meta]\nname = \"Plain\"\nyear = 2026\nversion = 1\n[field]\nlengthM = 16.0\n\
             widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n",
        )
        .expect("pack");
        ReplannerConfig {
            pack: Arc::new(pack),
            alliance: Alliance::Blue,
            robot_radius_m: 0.3,
            obstacle_margin_m: 0.0,
            robot_footprint: None,
            constraints: TrajectoryConstraints {
                max_velocity_mps: 4.0,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 3.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            },
            gains: crate::follower::FollowerGains::defaults(),
            heading: HeadingSpec::hold(0.0),
            end_position: Point2d::new(6.0, 4.0),
            settings: crate::replanner::ReplanSettings::default(),
            avoid_zone_mask: 0,
            custom_obstacles: vec![crate::field::Obstacle {
                id: "avoid".to_owned(),
                shape: Shape::Circle {
                    center,
                    radius_m: 0.5,
                },
                alliance: Alliance::Neutral,
                note: None,
            }],
            keep_in: vec![],
            cross_order: Vec::new(),
            terrain_cross_speed_mps: vec![],
            follower_kind: FollowerKind::Trajectory,
            track_m: 0.0,
            curve_mode: SegmentMode::Smooth,
            via_points: vec![],
            via_speed_caps: Vec::new(),
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        }
    }

    /// A run's shape is found once for its inputs, and again where any of
    /// them moves: the obstacles, the radius, a knot, a limit or a way.
    #[test]
    fn a_shape_is_searched_again_only_on_other_inputs() {
        let limits = |speed_mps| crate::shape::LegLimits {
            speed_mps,
            acceleration_mps2: 3.0,
            centripetal_mps2: 3.0,
        };
        let knots = |x_m, speed_cap_mps, fixed| {
            [(1.0, 1.0), (x_m, 4.0), (9.0, 4.0)].map(|(x_m, y_m)| crate::shape::Knot {
                point: Point2d::new(x_m, y_m),
                fixed,
                speed_cap_mps,
                added: false,
            })
        };
        let near = config_avoiding(Point2d::new(3.0, 2.0));
        let far = config_avoiding(Point2d::new(3.0, 7.0));
        let way = [Point2d::new(1.0, 1.0), Point2d::new(4.0, 4.0)];
        let plain = knots(4.0, 4.0, None);
        let key = |config: &ReplannerConfig, radius, knots: &[_], speed, way: &[Point2d]| {
            run_words(config, radius, knots, &[limits(speed); 2], &[way, way])
        };
        let keys = || {
            [
                key(&near, 0.3, &plain, 4.0, &way),
                key(&far, 0.3, &plain, 4.0, &way),
                key(&near, 0.4, &plain, 4.0, &way),
                key(&near, 0.3, &knots(4.5, 4.0, None), 4.0, &way),
                key(&near, 0.3, &knots(4.0, 3.0, None), 4.0, &way),
                key(
                    &near,
                    0.3,
                    &knots(4.0, 4.0, Some(Vector2d::new(1.0, 0.0))),
                    4.0,
                    &way,
                ),
                key(&near, 0.3, &plain, 3.0, &way),
                key(&near, 0.3, &plain, 4.0, &way[..1]),
            ]
        };
        let reuse = PlanReuse::default();
        let mut searches = 0;
        for round in 0..2 {
            for (i, key) in keys().into_iter().enumerate() {
                let shape = reuse.shape(key, || {
                    searches += 1;
                    (i > 0).then(|| (Vec::new(), i as f64))
                });
                assert_eq!(
                    shape.map(|(_, drive_s)| drive_s),
                    (i > 0).then_some(i as f64),
                    "round {round}, key {i}"
                );
            }
        }
        assert_eq!(searches, keys().len());
    }

    /// A custom obstacle whose coordinate differs only in the sign of a zero
    /// is another input: `==` on the coordinates takes `-0.0` for `0.0`, the
    /// plan key's bits do not, and the plan kept for one is not served for
    /// the other.
    #[test]
    fn a_zero_of_the_other_sign_in_a_custom_obstacle_misses_the_plan() {
        let key = |x: f64| {
            PlanKey::of(
                &config_avoiding(Point2d::new(x, 2.0)),
                Point2d::new(1.0, 4.0),
                &[],
                None,
                false,
                true,
            )
        };
        assert!(key(0.0) == key(0.0));
        assert!(key(0.0) != key(-0.0), "the zero's sign is part of the key");
        let cache = crate::pathfinding::PlanGraphCache::deferring();
        let reuse = cache.plan_reuse().expect("a deferring cache keeps plans");
        reuse.keep_plan(key(0.0), Vec::new(), &None, &[]);
        assert!(reuse.planned(&key(0.0), &cache).is_some());
        assert!(reuse.planned(&key(-0.0), &cache).is_none());
    }

    #[test]
    fn fits_selected_by_duration_keep_the_selection_inputs_in_the_key() {
        let config = config_avoiding(Point2d::new(3.0, 2.0));
        let points = [
            Point2d::new(1.0, 4.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(5.0, 1.0),
            config.end_position,
        ];
        let key = |config: &ReplannerConfig| {
            fit_words(config, 0, &points, &[SegmentMode::Smooth; 3], &[3], &[])
        };
        let original = key(&config);
        for changed in 0..6 {
            let mut config = config.clone();
            match changed {
                0 => config.heading.max_angular_velocity_rad_s = 2.0,
                1 => config.heading.max_angular_acceleration_rad_s2 = 4.0,
                2 => config.heading.initial_angular_velocity_rad_s = 0.5,
                3 => {
                    config.end_position.x_m = f64::from_bits(config.end_position.x_m.to_bits() + 1)
                }
                4 => {
                    config.end_position.y_m = f64::from_bits(config.end_position.y_m.to_bits() + 1)
                }
                _ => config.via_points.push(config.end_position),
            }
            assert!(key(&config) != original, "changed input {changed}");
        }
    }

    /// A record larger than its kind's bytes is not kept, and the records
    /// kept never hold more than those bytes between them, every variable
    /// part counted.
    #[test]
    fn records_hold_no_more_than_their_bytes() {
        let mut kept = Kept::default();
        let limits = Limits {
            count: 8,
            bytes: 1000,
        };
        kept.keep([1, 0], (), 1001, limits);
        assert_eq!(kept.entries.len(), 0, "a record past the bytes alone");
        for (tag, bytes) in [(2, 400), (3, 400), (4, 400), (5, 999)] {
            kept.keep([tag, 0], (), bytes, limits);
            assert!(kept.bytes <= limits.bytes);
        }
        assert_eq!(
            kept.entries.len(),
            1,
            "the latest record alone fits beside none"
        );

        // a plan of 3,000 waypoints: its grid, profile and trajectory each
        // pass their bytes, and none is kept
        let mut rng = Rng(0x5eed_0003);
        let points: Vec<Point2d> = (0..3000)
            .map(|i| Point2d::new(i as f64 * 0.5, rng.within(1.0, 7.0)))
            .collect();
        let spline = Spline::fit_catmull_rom(&points).expect("spline");
        let reuse = PlanReuse::default();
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
        let trajectory = profile(
            &spline,
            constraints,
            &HeadingSpec::hold(0.0),
            &[],
            Some(&reuse),
        );
        assert!(trajectory.held_bytes() > PLANS.bytes);
        let key = PlanKey::of(
            &config_avoiding(Point2d::new(0.0, 2.0)),
            Point2d::new(1.0, 4.0),
            &[],
            None,
            false,
            true,
        );
        reuse.keep_plan(key, Vec::new(), &Some(trajectory), &[]);
        let plans = reuse.plans.lock().expect("plans");
        let grids = reuse.grids.lock().expect("grids");
        let profiles = reuse.profiles.lock().expect("profiles");
        assert_eq!(
            (
                plans.entries.len(),
                grids.grids.entries.len(),
                profiles.entries.len()
            ),
            (0, 0, 0)
        );
        assert_eq!((plans.bytes, grids.grids.bytes, profiles.bytes), (0, 0, 0));
    }

    /// A plan's record counts the copy of the trajectory it keeps. A
    /// trajectory given a turn at rest before it leaves grows its samples
    /// by one into twice their room, which the copy does not carry.
    #[test]
    fn a_plan_record_counts_the_trajectory_it_keeps() {
        let points = [
            Point2d::new(1.0, 1.0),
            Point2d::new(2.0, 1.5),
            Point2d::new(3.0, 1.0),
        ];
        let spline = Spline::fit_catmull_rom(&points).expect("spline");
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
        let mut trajectory = profile(&spline, constraints, &HeadingSpec::hold(0.0), &[], None);
        trajectory
            .prepend_stationary_heading(1.0, 3.0)
            .expect("a turn at rest");
        let kept = trajectory.clone().held_bytes();
        assert!(
            trajectory.held_bytes() >= kept + 72 * 50,
            "the trajectory holds no spare room: {} against {kept}",
            trajectory.held_bytes()
        );
        let reuse = PlanReuse::default();
        let key = || {
            PlanKey::of(
                &config_avoiding(Point2d::new(0.0, 2.0)),
                Point2d::new(1.0, 4.0),
                &[],
                None,
                false,
                true,
            )
        };
        reuse.keep_plan(key(), Vec::new(), &None, &[]);
        let empty = reuse.plans.lock().expect("plans").bytes;
        reuse.keep_plan(key(), Vec::new(), &Some(trajectory), &[]);
        let plans = reuse.plans.lock().expect("plans");
        assert_eq!(plans.entries.len(), 1);
        assert_eq!(plans.bytes, empty + kept);
    }

    /// Two legs that differ only in the turn acceleration curve their module
    /// speed carries share their turns' rate and translation differently
    /// ([`crate::trajectory::Trajectory`]'s module speed shares), so neither
    /// is served the other's plan.
    #[test]
    fn the_module_turn_acceleration_curve_is_part_of_the_plan_identity() {
        use crate::rotation::{ModuleSpeed, TurnAcceleration};
        let words = |curve: Option<TurnAcceleration>| {
            let mut heading = HeadingSpec::hold(0.0);
            heading.module_speed = Some(ModuleSpeed {
                speed_mps: 4.8,
                radius_m: 0.4,
                turn_acceleration: curve,
            });
            let mut words = Vec::new();
            heading_words(&mut words, &heading);
            words
        };
        let none = words(None);
        let steep = words(TurnAcceleration::new(&[[0.0, 30.0], [4.0, 6.0]]));
        let gentle = words(TurnAcceleration::new(&[[0.0, 30.0], [4.0, 12.0]]));
        let longer = words(TurnAcceleration::new(&[
            [0.0, 30.0],
            [4.0, 6.0],
            [4.5, 6.0],
        ]));
        assert_ne!(none, steep);
        assert_ne!(steep, gentle);
        assert_ne!(steep, longer);
    }

    /// Two legs that differ only in the turn acceleration one rotation
    /// target names turn into it over different times.
    #[test]
    fn a_targets_turn_acceleration_is_part_of_the_plan_identity() {
        let words = |first: Option<f64>, second: Option<f64>| {
            let mut heading = HeadingSpec::hold(0.0);
            heading.keyframes = [(0.4, 1.0, first), (1.0, 2.0, second)]
                .into_iter()
                .map(|(at_fraction, angle_rad, cap)| RotationKeyframe {
                    at_fraction,
                    angle_rad,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: cap,
                })
                .collect();
            let mut words = Vec::new();
            heading_words(&mut words, &heading);
            words
        };
        let none = words(None, None);
        let keys = [
            words(Some(8.0), None),
            words(Some(9.0), None),
            words(None, Some(8.0)),
            words(Some(8.0), Some(8.0)),
        ];
        for (index, key) in keys.iter().enumerate() {
            assert_ne!(*key, none, "{index}");
            for other in &keys[index + 1..] {
                assert_ne!(key, other, "{index}");
            }
        }
    }

    /// A leg that holds its start heading by the route's choice takes none
    /// of the retries a leg told to hold it takes when its plan is refused
    /// ([`crate::replanner::Replanner`]'s `plan_route_uncertified`), so the
    /// two are different plans. A leg that turns by the route's choice
    /// keeps its own bit.
    #[test]
    fn a_heading_held_by_choice_is_part_of_the_plan_identity() {
        let words = |free: bool, turns: bool| {
            let mut heading = HeadingSpec::hold(0.0);
            heading.free_heading = free;
            if turns {
                heading.keyframes.push(RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: 1.0,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
            }
            let mut words = Vec::new();
            heading_words(&mut words, &heading);
            words
        };
        assert_ne!(words(true, false), words(false, false));
        assert_ne!(words(true, true), words(false, true));
        assert_eq!(words(true, false).len(), words(false, false).len());
    }

    /// A plan's record counts the copy a later contact check may leave with
    /// it. A kept plan shares one place for what the check makes of it with
    /// every copy served ([`Trajectory::share_contact_kept`]), and the check
    /// of a served copy that enters something leaves the trajectory with its
    /// turns moved there, after the record's bytes were taken.
    #[test]
    fn a_plan_record_counts_the_repair_a_contact_check_may_leave_with_it() {
        let points = [
            Point2d::new(1.0, 1.0),
            Point2d::new(2.0, 1.5),
            Point2d::new(3.0, 1.0),
        ];
        let spline = Spline::fit_catmull_rom(&points).expect("spline");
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
        let key = || {
            PlanKey::of(
                &config_avoiding(Point2d::new(0.0, 2.0)),
                Point2d::new(1.0, 4.0),
                &[],
                None,
                false,
                true,
            )
        };
        let bounded = HeadingSpec::hold(0.0).with_max_angular_acceleration(20.0);
        for (heading, repairs) in [(HeadingSpec::hold(0.0), true), (bounded, false)] {
            let trajectory = profile(&spline, constraints, &heading, &[], None);
            assert_eq!(trajectory.has_bounded_heading(), !repairs);
            let reuse = PlanReuse::default();
            reuse.keep_plan(key(), Vec::new(), &None, &[]);
            let empty = reuse.plans.lock().expect("plans").bytes;
            trajectory.share_contact_kept();
            reuse.keep_plan(key(), Vec::new(), &Some(trajectory), &[]);
            let plans = reuse.plans.lock().expect("plans");
            let kept = plans.entries[0].item.1.trajectory.as_ref().expect("kept");
            // what the check of a served copy leaves: the verdict, and for a
            // heading with no limit the plan with its headings rewritten
            let served = kept.clone();
            let repair = repairs.then(|| {
                let mut turned = served.clone();
                turned
                    .rewrite_headings(|_, heading| heading)
                    .expect("turned");
                turned
            });
            let repair_bytes = repair.as_ref().map_or(0, |turned| {
                turned.held_bytes() - std::mem::size_of::<Trajectory>()
            });
            let slot = served.contact_kept().expect("a shared place");
            slot.verdict.set((7, None)).expect("no verdict yet");
            assert!(slot.turned.set((7, repair)).is_ok(), "no repair yet");
            let held = kept.held_bytes()
                + std::mem::size_of::<crate::trajectory::ContactKept>()
                + repair_bytes;
            assert!(
                plans.bytes >= empty + held,
                "the record counts {} of {held} bytes",
                plans.bytes - empty
            );
            assert!(plans.bytes <= empty + held + 64);
        }
    }

    /// No section of a key runs into what follows it. A section that was
    /// written only when present, opened by a marker word, let another
    /// request spell the same words: a leg with one aim, and a leg with no
    /// aim whose end point's x carries the marker's bits, its y the count
    /// and whose via points carry the rest. Every optional or repeated
    /// section now opens with its presence or its count, so the words of one
    /// heading, mecanum limit or drive curve are never the start of
    /// another's, whatever follows them.
    #[test]
    fn no_section_of_a_key_is_the_start_of_another() {
        use crate::rotation::{ModuleSpeed, PlannedAim, TurnAcceleration};
        use crate::rotation_locks::LockSpan;
        let prefix_free = |keys: &[Vec<u64>]| {
            for (i, a) in keys.iter().enumerate() {
                for (j, b) in keys.iter().enumerate() {
                    assert!(
                        i == j || !b.starts_with(a),
                        "key {i} is the start of key {j}"
                    );
                }
            }
        };
        let aim = |angle_rad: f64| PlannedAim {
            freeze_radius_m: 0.0,
            point: None,
            angle_rad,
            from_fraction: 0.2,
            until_fraction: None,
            turn_rate_rad_s: None,
        };
        let key = |at_fraction: f64, cap: Option<f64>| RotationKeyframe {
            at_fraction,
            angle_rad: 1.0,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: cap,
        };
        let module = |curve: Option<TurnAcceleration>| ModuleSpeed {
            speed_mps: 4.8,
            radius_m: 0.4,
            turn_acceleration: curve,
        };
        let lock = LockSpan {
            from: 0.2,
            to: 0.6,
            entered_locked: false,
        };
        let plain = HeadingSpec::hold(0.0);
        let mut headings = vec![plain.clone()];
        for aims in [vec![aim(0.5)], vec![aim(0.5), aim(0.7)]] {
            let mut heading = plain.clone();
            heading.planned_aims = aims;
            headings.push(heading);
        }
        for keyframes in [
            vec![key(1.0, None)],
            vec![key(1.0, Some(8.0))],
            vec![key(0.5, None), key(1.0, Some(8.0))],
        ] {
            let mut heading = plain.clone();
            heading.keyframes = keyframes;
            headings.push(heading);
        }
        for curve in [
            None,
            TurnAcceleration::new(&[[0.0, 30.0]]),
            TurnAcceleration::new(&[[0.0, 30.0], [4.0, 6.0]]),
        ] {
            let mut heading = plain.clone();
            heading.module_speed = Some(module(curve));
            headings.push(heading);
        }
        for locks in [vec![lock], vec![lock, lock]] {
            let mut heading = plain.clone();
            heading.rotation_locks = locks;
            headings.push(heading);
        }
        let mut both = plain.clone();
        both.planned_aims = vec![aim(0.5)];
        both.module_speed = Some(module(None));
        both.rotation_locks = vec![lock];
        headings.push(both);
        prefix_free(
            &headings
                .iter()
                .map(|heading| {
                    let mut words = Vec::new();
                    heading_words(&mut words, heading);
                    words
                })
                .collect::<Vec<_>>(),
        );

        let mecanum = crate::trajectory::MecanumLimits {
            strafe_efficiency: 0.8,
            turn_radius_m: 0.4,
            margin: 0.1,
            reactive_heading: false,
        };
        let (mut none, mut some) = (Vec::new(), Vec::new());
        mecanum_words(&mut none, None);
        mecanum_words(&mut some, Some(mecanum));
        prefix_free(&[none, some]);

        let drive = crate::trajectory::DriveAcceleration {
            rest_mps2: 7.5,
            current_slope: 0.9,
            voltage_slope: 10.9,
            top_mps: 4.8,
            supply: None,
            measured: None,
        };
        let supplied = crate::trajectory::DriveAcceleration {
            supply: Some(crate::trajectory::SupplyLimit {
                per_amp_mps2: 0.1,
                stator_a: 60.0,
                supply_w: 480.0,
                resistance_ohm: 0.05,
                emf_v_per_mps: 2.4,
            }),
            ..drive
        };
        let measured = |points: &[[f64; 2]]| crate::trajectory::DriveAcceleration {
            measured: crate::trajectory::MeasuredAcceleration::new(points),
            ..drive
        };
        // a supply limit's five terms behind a marker word, and three
        // measured points whose first speed carries the marker's bits and
        // whose other numbers are those terms, spelled the same words while
        // neither section said it was there
        let marker = f64::from_bits(0x7375_7070_6c79_0000);
        let terms = [0.06, marker * 2.0, 600.0, marker * 4.0, 2.7];
        let as_supply = crate::trajectory::DriveAcceleration {
            supply: Some(crate::trajectory::SupplyLimit {
                per_amp_mps2: terms[0],
                stator_a: terms[1],
                supply_w: terms[2],
                resistance_ohm: terms[3],
                emf_v_per_mps: terms[4],
            }),
            ..drive
        };
        let as_points = measured(&[
            [marker, terms[0]],
            [terms[1], terms[2]],
            [terms[3], terms[4]],
        ]);
        assert_eq!(as_points.measured.unwrap().points().len(), 3);
        let curves = [
            None,
            Some(drive),
            Some(supplied),
            Some(as_supply),
            Some(as_points),
            Some(measured(&[[0.0, 7.0]])),
            Some(measured(&[[0.0, 7.0], [3.0, 2.0], [4.0, 1.0]])),
        ];
        prefix_free(&curves.map(|drive| {
            let mut words = Vec::new();
            drive_words(&mut words, drive);
            words
        }));
        prefix_free(&curves.map(|drive| drive.map_or(Vec::new(), |drive| drive.identity()))[1..]);
        // the limits and the curve a profile's sweeps read
        prefix_free(&curves.map(|drive| {
            ProfileInputs::of(
                TrajectoryConstraints {
                    drive,
                    ..TrajectoryConstraints::defaults()
                },
                50,
                &[],
                &PointSpeedCaps::Positions(&[]),
                None,
            )
            .sweeps
        }));
    }

    /// A key counts the words it holds as allocated: a run of words built
    /// with room to spare is trimmed before it is kept, and its bytes are
    /// its capacity's.
    #[test]
    fn a_key_counts_its_words_as_allocated() {
        for count in 0..=256 {
            let key = |capacity| {
                let mut words = Vec::with_capacity(capacity);
                words.extend((0..count).map(|i| (i as u64).wrapping_mul(0x9e37_79b9)));
                Words::new(words)
            };
            let roomy = key(4096);
            assert_eq!(roomy.words.capacity(), 4096);
            assert_eq!(roomy.bytes(), 8 * roomy.words.capacity());
            assert!(roomy == key(count));

            let cache = crate::pathfinding::PlanGraphCache::deferring();
            let reuse = cache.plan_reuse().unwrap();
            reuse.keep_plan(
                PlanKey {
                    words: roomy,
                    finished: false,
                },
                Vec::new(),
                &None,
                &[],
            );
            assert!(reuse
                .planned(
                    &PlanKey {
                        words: key(count),
                        finished: false
                    },
                    &cache
                )
                .is_some());
            let plans = reuse.plans.lock().unwrap();
            let stored = &plans.entries[0].item.0;
            assert!(stored.words.words.capacity() < 4096);
            assert_eq!(stored.bytes(), 8 * stored.words.words.capacity());
            drop(plans);

            assert!(reuse.fit(key(4096), &mut [], |_| None).is_none());
            assert!(reuse
                .fit(key(count), &mut [], |_| panic!("the fit is cached"))
                .is_none());
            let fits = reuse.fits.lock().unwrap();
            let stored = &fits.entries[0].item.0;
            assert!(stored.words.capacity() < 4096);
            assert_eq!(stored.bytes(), 8 * stored.words.capacity());
        }
    }

    /// A grid past the grids' bytes is not kept and leaves the segment index
    /// as it was; a grid kept enters its segments.
    #[test]
    fn a_grid_not_kept_leaves_the_segment_index_alone() {
        let mut rng = Rng(0x5eed_0004);
        let huge: Vec<Point2d> = (0..3000)
            .map(|i| Point2d::new(i as f64 * 0.5, rng.within(1.0, 7.0)))
            .collect();
        let reuse = PlanReuse::default();
        let _ = reuse.grid(&Spline::fit_catmull_rom(&huge).expect("spline"), 50);
        {
            let memo = reuse.grids.lock().expect("grids");
            assert_eq!((memo.grids.entries.len(), memo.segments.len()), (0, 0));
        }
        let small = route(&mut rng);
        let spline = Spline::fit_catmull_rom(&small).expect("spline");
        let _ = reuse.grid(&spline, 50);
        let memo = reuse.grids.lock().expect("grids");
        assert_eq!(memo.grids.entries.len(), 1);
        assert_eq!(memo.segments.len(), spline.segment_count());
    }
}
