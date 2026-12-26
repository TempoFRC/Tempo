// field: game pack model.
//
// parses and validates pack TOML and answers geometry queries for the
// planner and the Composer: obstacles, scoring poses, the field center and
// the mirror rules.

use serde::{Deserialize, Serialize};
use thiserror::Error;

// geometry predicates live in `geometry`; field queries delegate there.
use crate::geometry::point_in_shape;
use crate::portable_math::PortableMath;

// 1. Public types

/// A 2D pose in the field frame: position in meters, heading in radians.
///
/// heading is wrapped to [-pi, pi] in `new`. Raw construction via struct syntax
/// allows unwrapped angles; use `new` or `normalize` if the source is untrusted.
///
/// matches WPILib's Pose2d conceptually but is a plain Rust struct to keep
/// the core crate independent of any WPILib ABI. Conversion happens at the
/// FFI boundary.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Pose2d {
    pub x_m: f64,
    pub y_m: f64,
    pub theta_rad: f64,
}

impl Pose2d {
    pub fn new(x_m: f64, y_m: f64, theta_rad: f64) -> Self {
        Self {
            x_m,
            y_m,
            theta_rad: wrap_pi(theta_rad),
        }
    }

    /// return a pose with the heading wrapped to [-pi, pi]. Useful after
    /// arithmetic that could produce out-of-range angles.
    pub fn normalize(self) -> Self {
        Self {
            theta_rad: wrap_pi(self.theta_rad),
            ..self
        }
    }
}

/// A 2D point in the field frame. Distinct from Pose2d when heading isn't
/// relevant (obstacle vertices, zone corners, field center).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Point2d {
    pub x_m: f64,
    pub y_m: f64,
}

impl Point2d {
    pub fn new(x_m: f64, y_m: f64) -> Self {
        Self { x_m, y_m }
    }
}

/// directional temporary growth of the robot footprint in robot frame:
/// +X front, +Y left.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RobotExtension {
    pub front_m: f64,
    pub back_m: f64,
    pub left_m: f64,
    pub right_m: f64,
}

impl RobotExtension {
    pub fn none() -> Self {
        Self {
            front_m: 0.0,
            back_m: 0.0,
            left_m: 0.0,
            right_m: 0.0,
        }
    }

    pub fn is_valid(&self) -> bool {
        self.front_m.is_finite()
            && self.back_m.is_finite()
            && self.left_m.is_finite()
            && self.right_m.is_finite()
            && self.front_m >= 0.0
            && self.back_m >= 0.0
            && self.left_m >= 0.0
            && self.right_m >= 0.0
    }
}

impl Default for RobotExtension {
    fn default() -> Self {
        Self::none()
    }
}

/// exact robot-frame footprint vertices plus a directional extension.
///
/// every value of this type satisfies [`RobotFootprint::new`]'s rules (at
/// least three finite vertices, a valid extension). Deserialization goes
/// through the same constructor, so a JSON footprint that would be refused
/// in code (an empty vertex list, a NaN coordinate) is refused at parse time
/// rather than reaching the planner as a zero-clearance outline.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawRobotFootprint")]
pub struct RobotFootprint {
    pub vertices: Vec<Point2d>,
    pub extension: RobotExtension,
}

/// the wire shape of [`RobotFootprint`], validated into one by `TryFrom`.
#[derive(Deserialize)]
struct RawRobotFootprint {
    vertices: Vec<Point2d>,
    extension: RobotExtension,
}

impl TryFrom<RawRobotFootprint> for RobotFootprint {
    type Error = String;

    fn try_from(raw: RawRobotFootprint) -> Result<Self, Self::Error> {
        let count = raw.vertices.len();
        RobotFootprint::new(raw.vertices, raw.extension).ok_or_else(|| {
            format!(
                "footprint must have at least 3 finite vertices and a finite, non-negative \
                 extension (got {count} vertices)"
            )
        })
    }
}

impl RobotFootprint {
    pub fn new(vertices: Vec<Point2d>, extension: RobotExtension) -> Option<Self> {
        if vertices.len() < 3 || !extension.is_valid() {
            return None;
        }
        if vertices
            .iter()
            .any(|p| !p.x_m.is_finite() || !p.y_m.is_finite())
        {
            return None;
        }
        Some(Self {
            vertices,
            extension,
        })
    }

    /// This footprint turned half a turn in the robot frame: what a robot
    /// sweeps along its travel while it drives backward, its back leading.
    pub fn turned_around(&self) -> Self {
        Self {
            vertices: self
                .vertices
                .iter()
                .map(|p| Point2d::new(-p.x_m, -p.y_m))
                .collect(),
            extension: RobotExtension {
                front_m: self.extension.back_m,
                back_m: self.extension.front_m,
                left_m: self.extension.right_m,
                right_m: self.extension.left_m,
            },
        }
    }

    /// Whether a half turn leaves the outline, with its extension, where it
    /// was: every effective vertex has its opposite among them.
    pub fn is_half_turn_symmetric(&self) -> bool {
        let vertices = self.effective_vertices();
        vertices
            .iter()
            .all(|p| vertices.iter().any(|q| q.x_m == -p.x_m && q.y_m == -p.y_m))
    }

    pub fn effective_vertices(&self) -> Vec<Point2d> {
        apply_extension(&self.vertices, self.extension)
    }

    pub fn circumradius_m(&self) -> f64 {
        let extended_vertices;
        let vertices = if self.extension == RobotExtension::none() {
            self.vertices.as_slice()
        } else {
            extended_vertices = self.effective_vertices();
            &extended_vertices
        };
        vertices
            .iter()
            .map(|p| (p.x_m * p.x_m + p.y_m * p.y_m).sqrt())
            .fold(0.0, f64::max)
    }
}

fn apply_extension(vertices: &[Point2d], extension: RobotExtension) -> Vec<Point2d> {
    if vertices.is_empty() {
        return Vec::new();
    }
    if extension == RobotExtension::none() {
        return vertices.to_vec();
    }
    let max_x = vertices
        .iter()
        .map(|p| p.x_m)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_x = vertices.iter().map(|p| p.x_m).fold(f64::INFINITY, f64::min);
    let max_y = vertices
        .iter()
        .map(|p| p.y_m)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_y = vertices.iter().map(|p| p.y_m).fold(f64::INFINITY, f64::min);
    let eps = 1e-9;

    let mut pts = vertices.to_vec();
    let side_span = |on_side: &dyn Fn(Point2d) -> bool,
                     value: &dyn Fn(Point2d) -> f64,
                     fallback: (f64, f64)| {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for p in vertices.iter().copied().filter(|p| on_side(*p)) {
            let v = value(p);
            lo = lo.min(v);
            hi = hi.max(v);
        }
        if lo.is_finite() && hi.is_finite() && hi - lo > eps {
            (lo, hi)
        } else {
            fallback
        }
    };
    let mut add_slab = |x0: f64, x1: f64, y0: f64, y1: f64| {
        if (x1 - x0).abs() <= eps || (y1 - y0).abs() <= eps {
            return;
        }
        pts.extend_from_slice(&[
            Point2d::new(x0, y0),
            Point2d::new(x1, y0),
            Point2d::new(x1, y1),
            Point2d::new(x0, y1),
        ]);
    };

    if extension.front_m > 0.0 {
        let (y0, y1) = side_span(
            &|p| (p.x_m - max_x).abs() <= eps,
            &|p| p.y_m,
            (min_y, max_y),
        );
        add_slab(max_x, max_x + extension.front_m, y0, y1);
    }
    if extension.back_m > 0.0 {
        let (y0, y1) = side_span(
            &|p| (p.x_m - min_x).abs() <= eps,
            &|p| p.y_m,
            (min_y, max_y),
        );
        add_slab(min_x - extension.back_m, min_x, y0, y1);
    }
    if extension.left_m > 0.0 {
        let (x0, x1) = side_span(
            &|p| (p.y_m - max_y).abs() <= eps,
            &|p| p.x_m,
            (min_x, max_x),
        );
        add_slab(x0, x1, max_y, max_y + extension.left_m);
    }
    if extension.right_m > 0.0 {
        let (x0, x1) = side_span(
            &|p| (p.y_m - min_y).abs() <= eps,
            &|p| p.x_m,
            (min_x, max_x),
        );
        add_slab(x0, x1, min_y - extension.right_m, min_y);
    }

    convex_hull(pts)
}

/// Convex hull (monotone chain) of a point set, counter-clockwise, collinear
/// and duplicate points dropped. Three or fewer points are returned as given.
pub(crate) fn convex_hull(mut pts: Vec<Point2d>) -> Vec<Point2d> {
    let mut out = Vec::new();
    convex_hull_into(&mut pts, &mut out);
    out
}

/// [`convex_hull`] into a caller-owned buffer: `pts` is sorted in place and
/// `out` receives the hull. Neither allocates once sized, so a caller hulling
/// many point sets can reuse both.
pub(crate) fn convex_hull_into(pts: &mut Vec<Point2d>, out: &mut Vec<Point2d>) {
    out.clear();
    if pts.len() <= 3 {
        out.extend_from_slice(pts);
        return;
    }
    // points equal in this order are equal to the bit, so an unstable sort
    // leaves the sequence the stable one did, without the stable sort's
    // scratch allocation or its comparisons through `total_cmp`
    pts.sort_unstable_by_key(|&p| hull_sort_key(p));
    hull_of_sorted(pts, out);
}

/// the order [`convex_hull_into`] sorts its points in, as an integer key:
/// x, then y, each ordered as [`f64::total_cmp`] orders it (the same bit
/// transform `total_cmp` compares). Points with equal keys are equal to the
/// bit, so points sorted by this key, however they got that way, are the
/// sequence `convex_hull_into`'s own sort leaves.
pub(crate) fn hull_sort_key(p: Point2d) -> (i64, i64) {
    let key = |v: f64| {
        let bits = v.to_bits() as i64;
        bits ^ (((bits >> 63) as u64) >> 1) as i64
    };
    (key(p.x_m), key(p.y_m))
}

/// the rest of [`convex_hull_into`] for more than three points already in
/// its sort order ([`hull_sort_key`]): `pts` loses its near-duplicates and
/// `out` receives the hull. A caller that holds its points in sorted runs
/// merges them rather than sorting the whole set.
pub(crate) fn sorted_convex_hull_into(pts: &mut Vec<Point2d>, out: &mut Vec<Point2d>) {
    out.clear();
    hull_of_sorted(pts, out);
}

/// the shared tail of [`convex_hull_into`] and [`sorted_convex_hull_into`]
/// (`out` already empty), built into each.
#[inline(always)]
fn hull_of_sorted(pts: &mut Vec<Point2d>, out: &mut Vec<Point2d>) {
    pts.dedup_by(|a, b| (a.x_m - b.x_m).abs() <= 1e-9 && (a.y_m - b.y_m).abs() <= 1e-9);
    if pts.len() <= 3 {
        out.extend_from_slice(pts);
        return;
    }
    // `a` leaves the chain `o -> a` when `b` turns right or runs straight on.
    // The test is exact, with no tolerance: the chain is right for any
    // distinct points in this order, and a tolerance breaks it. Two points
    // whose x differ by an ulp sort by x, not y, so a nearly vertical side
    // can arrive out of height order; its lowest point then makes a turn
    // of an ulp's width, and an absolute 1e-9 popped it: the hull of two held
    // outlines stacked a few ulps apart in x lost the lower one's bottom-left
    // corner. A point rounding leaves nearly on a side stays a vertex, which
    // costs a test and changes no answer.
    let pops = |o: Point2d, a: Point2d, b: Point2d| {
        (a.x_m - o.x_m) * (b.y_m - o.y_m) - (a.y_m - o.y_m) * (b.x_m - o.x_m) <= 0.0
    };
    // lower chain, then the upper chain appended in place: `out` holds the
    // lower chain's points, and `upper_from` marks where the upper chain's
    // own stack begins so its pops never reach into the lower one.
    for p in pts.iter().copied() {
        while out.len() >= 2 && pops(out[out.len() - 2], out[out.len() - 1], p) {
            out.pop();
        }
        out.push(p);
    }
    out.pop();
    let upper_from = out.len();
    for p in pts.iter().rev().copied() {
        while out.len() >= upper_from + 2 && pops(out[out.len() - 2], out[out.len() - 1], p) {
            out.pop();
        }
        out.push(p);
    }
    out.pop();
}

/// Alliance membership used for filtering obstacles, zones, and scoring
/// locations. `Neutral` means "applies to both alliances" (e.g., BUMPS in
/// the NEUTRAL ZONE).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Alliance {
    Blue,
    Red,
    Neutral,
}

/// the coordinate system a game pack was authored in.
///
/// `AlwaysBlue` is the convention of WPILib 2026 and the 2027 alphas: origin at the blue alliance
/// driver-station corner, coordinates always positive, x in [0, length],
/// y in [0, width].
///
/// `FieldCenter` is the convention from WPILib 2027 beta 1: origin at the
/// geometric center of the field, x in [-L/2, +L/2], y in [-W/2, +W/2]. WPILib
/// points +X at the blue wall; nothing here depends on which way it points. The centerRotate
/// alliance mirror simplifies to negation: x' = -x, y' = -y, theta' = theta + pi.
/// The `[mirroring.alliance] fieldCenterM` key is inferred as `[0, 0]` and may
/// be omitted from the TOML. Every red-alliance structure is the exact
/// coordinate negation of its blue counterpart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FieldOrigin {
    AlwaysBlue,
    FieldCenter,
}

/// a region the robot cannot drive through. Obstacles are closed shapes.
#[derive(Debug, Clone, PartialEq)]
pub struct Obstacle {
    pub id: String,
    pub shape: Shape,
    pub alliance: Alliance,
    pub note: Option<String>,
}

/// a named element's bucket. `Region` supports containment queries, `Terrain`
/// supports crossings, and `AvoidZone` supports masking. [`GamePack::element_kind`]
/// resolves the bucket; id existence alone does not establish these capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElementKind {
    /// `[[field.obstacles]]`: permanent structure, never drivable.
    Obstacle,
    /// `[[field.terrain]]`: drivable when a leg opts in with `.cross(id)`.
    Terrain,
    /// `[[field.regions]]`: a named area, the only bucket zone containment sees.
    Region,
    /// `[[field.avoidZones]]`: a soft obstacle the route can mask off.
    AvoidZone,
}

/// a named region of the field that isn't an obstacle: ALLIANCE ZONE,
/// NEUTRAL ZONE, etc. Used for aim-at-zone headings and for debugging logic.
#[derive(Debug, Clone, PartialEq)]
pub struct Zone {
    pub id: String,
    pub shape: Shape,
    pub alliance: Alliance,
    pub note: Option<String>,
}

/// a soft obstacle that the pathfinder avoids by default but which can be
/// toggled per-auto. Unlike physical `Obstacle`s (which are permanent field
/// structures), avoid zones are tactical, regions the robot *should* stay
/// out of but *can* enter if needed.
///
/// Defined in `[[field.avoidZones]]` in the game pack TOML. Each entry gets
/// an index (position in the `avoid_zones` vec); the ith bit of the
/// `avoid_mask` passed to `obstacles_for_planning` controls whether zone i
/// participates in pathfinding. Support up to 64 avoid zones per pack.
#[derive(Debug, Clone, PartialEq)]
pub struct AvoidZone {
    /// the underlying obstacle data (id, shape, alliance, note).
    /// Embedded as `Obstacle` so `obstacles_for_planning` can return `&Obstacle`
    /// without a separate type or allocation.
    pub obstacle: Obstacle,
    /// when true, this zone is included in the default avoid mask returned by
    /// `GamePack::default_avoid_mask`. Users can override per-auto.
    pub enabled_by_default: bool,
}

/// A **crossable terrain zone**, a bump, cable cover, rough patch: geometry the
/// robot *may* drive through. Routed **around by default** (like an obstacle); a
/// segment opts to drive *through* it via the Composer's `.cross(id)` (FFI: the
/// per-segment passable-terrain set). An optional speed cap while crossing comes
/// from `TerrainConfigs` and is applied by the trajectory as a speed zone;
/// terrain itself carries no physics/speed fields.
#[derive(Debug, Clone, PartialEq)]
pub struct Terrain {
    /// footprint + identity (id, shape, alliance, note), embedded so the planner
    /// can treat it as an `&Obstacle` without a separate type or allocation.
    pub obstacle: Obstacle,
}

/// a geometric shape: rectangle, polygon or circle.
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    /// axis-aligned bounding box. `min` is bottom-left, `max` is top-right.
    Rectangle { min: Point2d, max: Point2d },
    /// a closed polygon. Vertices are in order; either winding (CW or CCW) is
    /// accepted and preserved as authored, winding is not normalized on
    /// parse, and every consumer (point-in-polygon, corner inflation,
    /// crossing tests) is winding-independent. Must have at least 3 vertices;
    /// must not be self-intersecting.
    Polygon { vertices: Vec<Point2d> },
    /// a disc.
    Circle { center: Point2d, radius_m: f64 },
}

/// a convex region the planned path must stay *inside*, the keep-in mirror of
/// an avoid zone. Built by the Composer's `stayWithin` API (e.g. "stay within
/// this zone" or "stay within 0.5 m of this element"). Only convex regions are
/// represented, which keeps the pathfinding simple: a node is allowed iff its
/// position is inside every keep-in region, and convexity guarantees the
/// straight edge between two allowed nodes also stays inside.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum KeepIn {
    /// axis-aligned rectangle.
    Rect { min: Point2d, max: Point2d },
    /// a disc.
    Circle { center: Point2d, radius_m: f64 },
}

impl KeepIn {
    /// True if the robot *center* `p` may sit here: inside the region after
    /// eroding it inward by `erosion` (the robot radius), so the whole
    /// footprint stays within the region. Convex regions stay convex under
    /// erosion. If the region is smaller than the erosion it admits nothing.
    pub fn allows_center(&self, p: Point2d, erosion: f64) -> bool {
        match self {
            KeepIn::Rect { min, max } => {
                p.x_m >= min.x_m + erosion
                    && p.x_m <= max.x_m - erosion
                    && p.y_m >= min.y_m + erosion
                    && p.y_m <= max.y_m - erosion
            }
            KeepIn::Circle { center, radius_m } => {
                crate::geometry::distance(p, *center) <= radius_m - erosion
            }
        }
    }
}

/// Rules for name-based mirroring. `alliance_swaps` rewrite names when
/// alliance-mirroring ("hubBlue" -> "hubRed"); `symmetry_swaps` rewrite names
/// when symmetry-mirroring ("startLeft" -> "startRight"). Applied as literal
/// substring replacements.
#[derive(Debug, Clone, PartialEq)]
pub struct MirroringRules {
    pub field_center_m: Point2d,
    pub alliance_swaps: Vec<NameSwap>,
    pub symmetry_swaps: Vec<NameSwap>,
    /// element IDs that do not have a mirror counterpart. Used so the mirror
    /// engine knows when to skip instead of trying (and failing) to produce
    /// a swapped name.
    pub asymmetric_elements: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct NameSwap {
    pub from: String,
    pub to: String,
}

/// Metadata from the `[meta]` section of the TOML, game name, year, and
/// schema/version info for compatibility checking.
#[derive(Debug, Clone, PartialEq)]
pub struct GamePackMeta {
    pub name: String,
    pub year: u32,
    pub schema_version: u32,
    pub tempo_version: String,
}

// 2. GamePack

/// the parsed, validated game pack. This is what the rest of the library
/// consumes. Once constructed, it is immutable.
#[derive(Debug, Clone, PartialEq)]
pub struct GamePack {
    pub meta: GamePackMeta,
    /// the coordinate frame all coordinates in this pack are expressed in.
    /// Robot poses passed to Tempo must use the same frame.
    pub origin: FieldOrigin,
    pub length_m: f64,
    pub width_m: f64,
    pub obstacles: Vec<Obstacle>,
    /// Terrain a leg may cross with `.cross(id)`. Planned as a hard obstacle
    /// unless the leg's cross mask names it; carries no height or speed data.
    /// Empty for v1 packs.
    pub terrain: Vec<Terrain>,
    pub zones: Vec<Zone>,
    pub avoid_zones: Vec<AvoidZone>,
    pub mirroring: MirroringRules,
    /// declared field symmetry (v2 `field.symmetry`; v1 packs, whose only
    /// mirroring strategy is `centerRotate`, are `Rotational`). Private and
    /// set only by the validated parse, so it can never disagree with the
    /// derived red-half geometry; read via [`GamePack::symmetry`]. The
    /// runtime mirror path ([`GamePack::mirror_point`] /
    /// [`GamePack::mirror_pose`]) dispatches on this so alliance-flipped
    /// poses land on the same transform that derived the red elements.
    symmetry: SymmetryKind,
    /// identifies the text the pack was parsed from; see [`PackSource`].
    source: PackSource,
}

/// A hash of the TOML text a pack was parsed from, set by
/// [`parse_game_pack`]. A plan-graph cache keys its bakes on it, so one cache
/// shared by two packs never serves one pack's bake to the other. Two packs
/// parsed from the same text share it, which is right, since their geometry
/// is the same. A pack edited through its public fields after parsing keeps
/// the value, so a cache must not serve both the edited and the original
/// pack. It takes no part in pack equality: packs compare by content.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct PackSource(u64);

impl PackSource {
    fn of(toml_str: &str) -> Self {
        use std::hash::{Hash, Hasher};
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        toml_str.hash(&mut hasher);
        PackSource(hasher.finish())
    }
}

impl PartialEq for PackSource {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// the one public schema version. The format predates any public release,
/// so there is no version history: `[meta].version` must be exactly this.
/// (The internal legacy layout, keyed `schemaVersion`, survives only for
/// old test fixtures and is not part of the public format.)
pub const SUPPORTED_SCHEMA_VERSION: u32 = 1;

// 3. TOML parsing and validation
//
// parsing runs in two stages:
//   (a) serde derives do the raw TOML-to-struct conversion into `Raw*` types
//       that mirror the file layout exactly.
//   (b) A validation pass converts `Raw*` into the public types, running
//       semantic checks along the way (unique IDs, poses in bounds, etc.).
//
// the split is what lets an error read "obstacle at index 3 has a negative
// radius" instead of a serde type error buried four levels deep.

/// entry point for parsing. Takes the raw TOML string and returns either a
/// validated GamePack or a detailed error.
///
/// A pack the strict parse accepts on the first attempt is decoded once. Any
/// other input takes [`parse_game_pack_probed`], which reads the schema version
/// first so that a wrong version or a bad `[meta]` reports its own error
/// ahead of the strict parse's unknown-field complaints. Both routes return
/// the same value for the same text, so the first is only a shorter way to the
/// result the second would reach.
pub fn parse_game_pack(toml_str: &str) -> Result<GamePack, FieldError> {
    match parse_game_pack_direct(toml_str) {
        Some(result) => result,
        None => parse_game_pack_probed(toml_str),
    }
}

/// the strict parse alone, read by [`pack_toml`] when the text is in
/// the plain subset it handles and by the `toml` crate otherwise. `None` means
/// the text is not a pack this route can vouch for (a failed strict parse, or a
/// `[meta]` version other than the single supported spelling), and the caller
/// falls back to the probed route.
///
/// A strict parse that succeeds already holds the `[meta]` the probe would
/// have read, so a supported version in it is the probe's `Ok` and the
/// remaining steps are the probed route's own.
fn parse_game_pack_direct(toml_str: &str) -> Option<Result<GamePack, FieldError>> {
    // the legacy key marks the internal layout; a text without it is a public
    // pack unless it fails the strict parse below.
    if toml_str.contains("schemaVersion") {
        if let Some(result) = parse_legacy_direct(toml_str) {
            return Some(result);
        }
    }
    let raw: RawGamePackV2 = match pack_toml::decode(toml_str) {
        Some(raw) => raw,
        None => toml::from_str(toml_str).ok()?,
    };
    match (raw.meta.version, raw.meta.legacy_schema_version) {
        (Some(SUPPORTED_SCHEMA_VERSION), None) => {
            Some(validate_v2(raw).map(|pack| pack.parsed_from(toml_str)))
        }
        _ => None,
    }
}

fn parse_legacy_direct(toml_str: &str) -> Option<Result<GamePack, FieldError>> {
    let raw: RawGamePack = toml::from_str(toml_str).ok()?;
    match (raw.meta.version, raw.meta.legacy_schema_version) {
        (None, Some(SUPPORTED_SCHEMA_VERSION)) => {
            Some(validate(raw).map(|pack| pack.parsed_from(toml_str)))
        }
        _ => None,
    }
}

/// the version-probed route: decodes `[meta]` alone to dispatch on the schema
/// version, then runs the strict parse for that layout.
fn parse_game_pack_probed(toml_str: &str) -> Result<GamePack, FieldError> {
    // dispatch on the meta key spelling: the public format writes
    // `[meta].version` (must be exactly SUPPORTED_SCHEMA_VERSION); the
    // internal legacy layout writes `[meta].schemaVersion` and exists only
    // for old test fixtures.
    #[derive(Deserialize)]
    struct VersionProbe {
        meta: RawMeta,
    }
    let probe: VersionProbe =
        toml::from_str(toml_str).map_err(|e| FieldError::TomlParse(e.to_string()))?;

    match (probe.meta.version, probe.meta.legacy_schema_version) {
        (Some(v), None) => {
            // reject a wrong version *before* the strict (`deny_unknown_fields`)
            // parse; otherwise a pack carrying fields this build doesn't know
            // about fails as an opaque "unknown field" TOML error instead of a
            // clear UnsupportedSchema.
            if v != SUPPORTED_SCHEMA_VERSION {
                return Err(FieldError::UnsupportedSchema {
                    pack: v,
                    supported: SUPPORTED_SCHEMA_VERSION,
                });
            }
            let raw: RawGamePackV2 =
                toml::from_str(toml_str).map_err(|e| FieldError::TomlParse(e.to_string()))?;
            validate_v2(raw).map(|pack| pack.parsed_from(toml_str))
        }
        (None, Some(v)) => {
            // the legacy key must also equal SUPPORTED_SCHEMA_VERSION: `validate`
            // reports that version for every pack it accepts. Every legacy
            // fixture in the tree says 1.
            if v != SUPPORTED_SCHEMA_VERSION {
                return Err(FieldError::UnsupportedSchema {
                    pack: v,
                    supported: SUPPORTED_SCHEMA_VERSION,
                });
            }
            let raw: RawGamePack =
                toml::from_str(toml_str).map_err(|e| FieldError::TomlParse(e.to_string()))?;
            validate(raw).map(|pack| pack.parsed_from(toml_str))
        }
        (Some(_), Some(_)) => Err(FieldError::TomlParse(
            "[meta] carries both 'version' and the legacy 'schemaVersion'; keep only 'version'"
                .into(),
        )),
        (None, None) => Err(FieldError::TomlParse(
            "[meta] is missing 'version' (the public game pack format requires version = 1)".into(),
        )),
    }
}

// The plain-subset TOML reader behind the strict parse.
mod pack_toml {
    //! A reader for the plain subset of TOML a game pack is written in.
    //!
    //! The `toml` crate builds a full document with source spans and formatting
    //! for every key and value, which is most of the time a pack takes to load.
    //! This reader handles only the forms packs use and builds a borrowed tree
    //! with no per-token allocation: single-segment `[table]` and `[[array]]`
    //! headers, bare keys, double-quoted strings without escapes, decimal integers
    //! and floats, booleans, and arrays of those (nested, over several lines,
    //! with comments).
    //!
    //! Anything else makes [`parse`] return `None`: dotted or quoted keys, inline
    //! tables, literal and multi-line strings, escapes, dates, hex, underscores,
    //! `inf` and `nan`, root-level keys, a redefined table or key, a stray
    //! control character. The caller then reads the text with the `toml` crate, so
    //! this reader never decides what a malformed or unusual document means. For a
    //! text it does accept, the tree holds what the crate would parse, and
    //! [`Node`] deserializes through serde with the same visitor calls the crate's
    //! deserializer makes, so a derived type decodes to the same value either way.

    use serde::de::{self, DeserializeSeed, IntoDeserializer, MapAccess, SeqAccess, Visitor};
    use std::fmt;

    /// a parsed value borrowing from the input text.
    #[derive(Debug, Clone, PartialEq)]
    pub(super) enum Node<'a> {
        Str(&'a str),
        Int(i64),
        Float(f64),
        Bool(bool),
        Array(Vec<Node<'a>>),
        /// key/value pairs in source order.
        Table(Vec<(&'a str, Node<'a>)>),
    }

    /// deepest array nesting accepted; a pack nests two levels (`verticesM`).
    const MAX_DEPTH: usize = 8;

    /// most distinct top-level table names and most keys in one table accepted.
    /// Duplicate detection scans these linearly, so the bounds keep a crafted
    /// document from making it quadratic; a pack has about six names and a
    /// couple of dozen keys per table.
    const MAX_ROOT_ENTRIES: usize = 32;
    const MAX_TABLE_KEYS: usize = 64;

    /// reads `text` as a document, or returns `None` for anything outside the
    /// subset. The result is always a [`Node::Table`].
    pub(super) fn parse(text: &str) -> Option<Node<'_>> {
        let mut p = Parser {
            s: text.as_bytes(),
            text,
            i: 0,
        };
        p.document()
    }

    struct Parser<'a> {
        s: &'a [u8],
        text: &'a str,
        i: usize,
    }

    type Items<'a> = Vec<(&'a str, Node<'a>)>;

    impl<'a> Parser<'a> {
        fn peek(&self) -> Option<u8> {
            self.s.get(self.i).copied()
        }

        fn blanks(&mut self) {
            while matches!(self.peek(), Some(b' ' | b'\t')) {
                self.i += 1;
            }
        }

        /// the rest of a line after a value or header: blanks, an optional comment
        /// that follows a blank, then a line end or the end of the text.
        fn end_of_line(&mut self) -> Option<()> {
            let before = self.i;
            self.blanks();
            if self.peek() == Some(b'#') {
                if self.i == before {
                    return None;
                }
                self.comment()?;
            }
            self.newline_or_end()
        }

        /// consumes `# ...` up to, not including, the line end.
        fn comment(&mut self) -> Option<()> {
            self.i += 1;
            while let Some(b) = self.peek() {
                match b {
                    b'\n' => break,
                    b'\r' if self.s.get(self.i + 1) == Some(&b'\n') => break,
                    b'\t' => {}
                    0..=0x1f | 0x7f => return None,
                    _ => {}
                }
                self.i += 1;
            }
            Some(())
        }

        fn newline_or_end(&mut self) -> Option<()> {
            match self.peek() {
                None => Some(()),
                Some(b'\n') => {
                    self.i += 1;
                    Some(())
                }
                Some(b'\r') if self.s.get(self.i + 1) == Some(&b'\n') => {
                    self.i += 2;
                    Some(())
                }
                _ => None,
            }
        }

        fn bare_key(&mut self) -> Option<&'a str> {
            let start = self.i;
            while matches!(
                self.peek(),
                Some(b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'_' | b'-')
            ) {
                self.i += 1;
            }
            (self.i > start).then(|| &self.text[start..self.i])
        }

        fn document(&mut self) -> Option<Node<'a>> {
            // a root entry is a `[table]` or an `[[array]]` of tables.
            let mut root: Vec<(&'a str, Node<'a>)> = Vec::new();
            let mut current: Option<usize> = None;
            loop {
                self.blanks();
                match self.peek() {
                    None => break,
                    Some(b'\n') | Some(b'\r') => self.newline_or_end()?,
                    Some(b'#') => {
                        self.comment()?;
                        self.newline_or_end()?;
                    }
                    Some(b'[') => {
                        let array = self.s.get(self.i + 1) == Some(&b'[');
                        self.i += if array { 2 } else { 1 };
                        self.blanks();
                        let key = self.bare_key()?;
                        self.blanks();
                        if array {
                            if self.peek() != Some(b']') || self.s.get(self.i + 1) != Some(&b']') {
                                return None;
                            }
                            self.i += 2;
                        } else {
                            if self.peek() != Some(b']') {
                                return None;
                            }
                            self.i += 1;
                        }
                        self.end_of_line()?;
                        let existing = root.iter().position(|(k, _)| *k == key);
                        current = Some(match (existing, array) {
                            (None, _) if root.len() >= MAX_ROOT_ENTRIES => return None,
                            (None, false) => {
                                root.push((key, Node::Table(Vec::new())));
                                root.len() - 1
                            }
                            (None, true) => {
                                root.push((key, Node::Array(vec![Node::Table(Vec::new())])));
                                root.len() - 1
                            }
                            (Some(at), true) => match &mut root[at].1 {
                                Node::Array(tables) => {
                                    tables.push(Node::Table(Vec::new()));
                                    at
                                }
                                _ => return None,
                            },
                            // a second `[name]`, or `[name]` after `[[name]]`.
                            (Some(_), false) => return None,
                        });
                    }
                    Some(_) => {
                        // a key/value line belongs to the table opened last; before
                        // any header it would be a root key, which is not read here.
                        let at = current?;
                        let key = self.bare_key()?;
                        self.blanks();
                        if self.peek() != Some(b'=') {
                            return None;
                        }
                        self.i += 1;
                        self.blanks();
                        let value = self.value(0)?;
                        self.end_of_line()?;
                        let items: &mut Items<'a> = match &mut root[at].1 {
                            Node::Table(items) => items,
                            Node::Array(tables) => match tables.last_mut()? {
                                Node::Table(items) => items,
                                _ => return None,
                            },
                            _ => return None,
                        };
                        if items.len() >= MAX_TABLE_KEYS || items.iter().any(|(k, _)| *k == key) {
                            return None;
                        }
                        items.push((key, value));
                    }
                }
            }
            Some(Node::Table(root))
        }

        fn value(&mut self, depth: usize) -> Option<Node<'a>> {
            match self.peek()? {
                b'"' => self.string().map(Node::Str),
                b'[' => self.array(depth + 1),
                b't' => self.keyword(b"true").map(|_| Node::Bool(true)),
                b'f' => self.keyword(b"false").map(|_| Node::Bool(false)),
                b'-' | b'0'..=b'9' => self.number(),
                _ => None,
            }
        }

        fn keyword(&mut self, word: &[u8]) -> Option<()> {
            if self.s[self.i..].starts_with(word) {
                self.i += word.len();
                if self.at_token_end() {
                    return Some(());
                }
            }
            None
        }

        /// after a value: a blank, a line end, `,`, `]` or the end of the text.
        fn at_token_end(&self) -> bool {
            matches!(
                self.peek(),
                None | Some(b' ' | b'\t' | b'\n' | b'\r' | b',' | b']')
            )
        }

        fn string(&mut self) -> Option<&'a str> {
            // `"""` opens a multi-line string.
            if self.s[self.i..].starts_with(b"\"\"\"") {
                return None;
            }
            self.i += 1;
            let start = self.i;
            loop {
                match self.peek()? {
                    b'"' => break,
                    b'\\' | 0..=0x1f | 0x7f => return None,
                    _ => self.i += 1,
                }
            }
            let text = &self.text[start..self.i];
            self.i += 1;
            Some(text)
        }

        fn number(&mut self) -> Option<Node<'a>> {
            let start = self.i;
            while !self.at_token_end() {
                if self.peek() == Some(b'#') {
                    return None;
                }
                self.i += 1;
            }
            let token = &self.text[start..self.i];
            let b = token.as_bytes();
            let mut p = usize::from(b[0] == b'-');
            // an integer part is `0` or a digit run with no leading zero.
            let int_start = p;
            while p < b.len() && b[p].is_ascii_digit() {
                p += 1;
            }
            let int_len = p - int_start;
            if int_len == 0 || (int_len > 1 && b[int_start] == b'0') {
                return None;
            }
            if p == b.len() {
                return token.parse::<i64>().ok().map(Node::Int);
            }
            if b[p] == b'.' {
                p += 1;
                let frac_start = p;
                while p < b.len() && b[p].is_ascii_digit() {
                    p += 1;
                }
                if p == frac_start {
                    return None;
                }
            }
            if p < b.len() {
                if !matches!(b[p], b'e' | b'E') {
                    return None;
                }
                p += 1;
                if p < b.len() && matches!(b[p], b'+' | b'-') {
                    p += 1;
                }
                let exp_start = p;
                while p < b.len() && b[p].is_ascii_digit() {
                    p += 1;
                }
                if p == exp_start || p != b.len() {
                    return None;
                }
            }
            let f = token.parse::<f64>().ok()?;
            f.is_finite().then_some(Node::Float(f))
        }

        /// `[` has not been consumed yet when this runs.
        fn array(&mut self, depth: usize) -> Option<Node<'a>> {
            if depth > MAX_DEPTH {
                return None;
            }
            self.i += 1;
            let mut items = Vec::new();
            loop {
                self.gap()?;
                if self.peek()? == b']' {
                    self.i += 1;
                    return Some(Node::Array(items));
                }
                items.push(self.value(depth)?);
                self.gap()?;
                match self.peek()? {
                    b',' => self.i += 1,
                    b']' => {
                        self.i += 1;
                        return Some(Node::Array(items));
                    }
                    _ => return None,
                }
            }
        }

        /// blanks, line ends and comments between array elements.
        fn gap(&mut self) -> Option<()> {
            loop {
                self.blanks();
                match self.peek()? {
                    b'\n' => self.i += 1,
                    b'\r' if self.s.get(self.i + 1) == Some(&b'\n') => self.i += 2,
                    b'#' => {
                        // a comment follows a blank, a line end, `[` or `,`.
                        if !matches!(self.s[self.i - 1], b' ' | b'\t' | b'\n' | b'[' | b',') {
                            return None;
                        }
                        self.comment()?;
                    }
                    _ => return Some(()),
                }
            }
        }
    }

    /// a failed decode; the caller falls back to the `toml` crate for the reason.
    #[derive(Debug)]
    pub(super) struct DecodeError;

    impl fmt::Display for DecodeError {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("pack value does not fit the expected type")
        }
    }

    impl std::error::Error for DecodeError {}

    impl de::Error for DecodeError {
        fn custom<T: fmt::Display>(_: T) -> Self {
            DecodeError
        }
    }

    impl<'de> de::Deserializer<'de> for &Node<'de> {
        type Error = DecodeError;

        fn deserialize_any<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value, DecodeError> {
            match self {
                Node::Str(s) => visitor.visit_str(s),
                Node::Int(v) => visitor.visit_i64(*v),
                Node::Float(v) => visitor.visit_f64(*v),
                Node::Bool(v) => visitor.visit_bool(*v),
                Node::Array(items) => visitor.visit_seq(Elements(items.iter())),
                Node::Table(items) => visitor.visit_map(Entries {
                    iter: items.iter(),
                    value: None,
                }),
            }
        }

        // a present value is `Some`; an absent key never reaches here.
        fn deserialize_option<V: Visitor<'de>>(self, visitor: V) -> Result<V::Value, DecodeError> {
            visitor.visit_some(self)
        }

        fn deserialize_newtype_struct<V: Visitor<'de>>(
            self,
            _name: &'static str,
            visitor: V,
        ) -> Result<V::Value, DecodeError> {
            visitor.visit_newtype_struct(self)
        }

        fn deserialize_enum<V: Visitor<'de>>(
            self,
            _name: &'static str,
            _variants: &'static [&'static str],
            visitor: V,
        ) -> Result<V::Value, DecodeError> {
            match self {
                Node::Str(s) => visitor.visit_enum((*s).into_deserializer()),
                _ => Err(DecodeError),
            }
        }

        serde::forward_to_deserialize_any! {
            bool i8 i16 i32 i64 i128 u8 u16 u32 u64 u128 f32 f64 char str string
            bytes byte_buf unit unit_struct seq tuple tuple_struct map struct
            identifier ignored_any
        }
    }

    struct Elements<'a, 'n>(std::slice::Iter<'n, Node<'a>>);

    impl<'de, 'n> SeqAccess<'de> for Elements<'de, 'n> {
        type Error = DecodeError;

        fn next_element_seed<T: DeserializeSeed<'de>>(
            &mut self,
            seed: T,
        ) -> Result<Option<T::Value>, DecodeError> {
            match self.0.next() {
                Some(node) => seed.deserialize(node).map(Some),
                None => Ok(None),
            }
        }
    }

    struct Entries<'a, 'n> {
        iter: std::slice::Iter<'n, (&'a str, Node<'a>)>,
        value: Option<&'n Node<'a>>,
    }

    impl<'de, 'n> MapAccess<'de> for Entries<'de, 'n> {
        type Error = DecodeError;

        fn next_key_seed<K: DeserializeSeed<'de>>(
            &mut self,
            seed: K,
        ) -> Result<Option<K::Value>, DecodeError> {
            match self.iter.next() {
                Some((key, value)) => {
                    self.value = Some(value);
                    seed.deserialize((*key).into_deserializer()).map(Some)
                }
                None => Ok(None),
            }
        }

        fn next_value_seed<V: DeserializeSeed<'de>>(
            &mut self,
            seed: V,
        ) -> Result<V::Value, DecodeError> {
            match self.value.take() {
                Some(node) => seed.deserialize(node),
                None => Err(DecodeError),
            }
        }
    }

    /// decodes `text` into `T` through [`parse`], or `None` when the text is
    /// outside the subset or does not decode.
    pub(super) fn decode<'de, T: serde::Deserialize<'de>>(text: &'de str) -> Option<T> {
        let root = parse(text)?;
        T::deserialize(&root).ok()
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        fn table<'a>(items: Vec<(&'a str, Node<'a>)>) -> Node<'a> {
            Node::Table(items)
        }

        #[test]
        fn reads_the_forms_a_pack_uses() {
            let text = "# pack\n[meta]\nname = \"REBUILT 2026\" # trailing\nyear = 2026\nok = true\n\n\
                        [[obstacles]]\nid = \"hub\"\nminM = [4.03, 3.436]\nverticesM = [\n  [1, 2], # first\n  [3.5, -4],\n]\n\
                        [[obstacles]]\nid = \"b\"\n";
            let root = parse(text).expect("plain pack text");
            assert_eq!(
                root,
                table(vec![
                    (
                        "meta",
                        table(vec![
                            ("name", Node::Str("REBUILT 2026")),
                            ("year", Node::Int(2026)),
                            ("ok", Node::Bool(true)),
                        ])
                    ),
                    (
                        "obstacles",
                        Node::Array(vec![
                            table(vec![
                                ("id", Node::Str("hub")),
                                (
                                    "minM",
                                    Node::Array(vec![Node::Float(4.03), Node::Float(3.436)])
                                ),
                                (
                                    "verticesM",
                                    Node::Array(vec![
                                        Node::Array(vec![Node::Int(1), Node::Int(2)]),
                                        Node::Array(vec![Node::Float(3.5), Node::Int(-4)]),
                                    ])
                                ),
                            ]),
                            table(vec![("id", Node::Str("b"))]),
                        ])
                    ),
                ])
            );
        }

        #[test]
        fn reads_crlf_and_unusual_spacing() {
            let text = "[ meta ]\r\nname\t=\t\"x\"\r\n[[ obstacles ]]\r\nid = \"a\"  # c\r\n";
            assert!(parse(text).is_some());
            assert!(parse("").is_some());
            assert!(parse("# only a comment").is_some());
        }

        #[test]
        fn leaves_everything_else_to_the_toml_crate() {
            const OUTSIDE: &[&str] = &[
                "a = 1\n",
                "[a.b]\n",
                "[\"a\"]\n",
                "[a]\n[a]\n",
                "[[a]]\n[a]\n",
                "[a]\n[[a]]\n",
                "[a]\nx = 1\nx = 2\n",
                "[a]\nx.y = 1\n",
                "[a]\n\"x\" = 1\n",
                "[a]\nx = { y = 1 }\n",
                "[a]\nx = 'lit'\n",
                "[a]\nx = \"\"\"multi\"\"\"\n",
                "[a]\nx = \"esc\\n\"\n",
                "[a]\nx = \"tab\there\"\n",
                "[a]\nx = 1_000\n",
                "[a]\nx = +1\n",
                "[a]\nx = 0x10\n",
                "[a]\nx = 01\n",
                "[a]\nx = 1.\n",
                "[a]\nx = .5\n",
                "[a]\nx = 1e400\n",
                "[a]\nx = inf\n",
                "[a]\nx = nan\n",
                "[a]\nx = 1979-05-27\n",
                "[a]\nx = 07:32:00\n",
                "[a]\nx = 9223372036854775808\n",
                "[a]\nx = truee\n",
                "[a]\nx = 1 2\n",
                "[a]\nx = [1,,2]\n",
                "[a]\nx = [1 2]\n",
                "[a]\nx = [1\n",
                "[a]\nx = 1#c\n",
                "[a]#c\n",
                "[a]\nx = [1]#c\n",
                "[a]\nx = [\"s\"#c\n]\n",
                "[a]\nx = 1 # bad \u{1} control\n",
                "[a]\r\nx = 1\r",
                "[a] x = 1\n",
                "[a\n",
                "[[a]\n",
                "[]\n",
                "\u{feff}[a]\n",
                "[a]\nx = [[[[[[[[[1]]]]]]]]]\n",
            ];
            for text in OUTSIDE {
                assert!(parse(text).is_none(), "should defer: {text:?}");
            }
        }

        #[test]
        fn bounds_the_linear_duplicate_scans() {
            let mut keys = String::from("[a]\n");
            for i in 0..=MAX_TABLE_KEYS {
                keys.push_str(&format!("k{i} = {i}\n"));
            }
            assert!(parse(&keys).is_none());
            let mut tables = String::new();
            for i in 0..=MAX_ROOT_ENTRIES {
                tables.push_str(&format!("[t{i}]\n"));
            }
            assert!(parse(&tables).is_none());
        }

        #[test]
        fn decodes_through_serde_like_the_toml_crate() {
            #[derive(Debug, PartialEq, serde::Deserialize)]
            #[serde(deny_unknown_fields)]
            struct Item {
                id: String,
                #[serde(rename = "minM")]
                min: Option<[f64; 2]>,
                n: Option<u32>,
                kind: Option<Kind>,
                #[serde(default)]
                flag: bool,
            }
            #[derive(Debug, PartialEq, serde::Deserialize)]
            #[serde(rename_all = "lowercase")]
            enum Kind {
                Blue,
                Red,
            }
            #[derive(Debug, PartialEq, serde::Deserialize)]
            struct Doc {
                #[serde(default)]
                items: Vec<Item>,
            }
            let text = "[[items]]\nid = \"a\"\nminM = [1, 2.5]\nn = 7\nkind = \"red\"\nflag = true\n[[items]]\nid = \"b\"\n";
            let fast: Doc = decode(text).expect("decodes");
            let slow: Doc = toml::from_str(text).unwrap();
            assert_eq!(fast, slow);
            assert_eq!(fast.items[0].kind, Some(Kind::Red));
            // a type mismatch is not decided here.
            assert!(decode::<Doc>("[[items]]\nid = 5\n").is_none());
            assert!(decode::<Doc>("[[items]]\nid = \"a\"\nbogus = 1\n").is_none());
            assert!(decode::<Doc>("[[items]]\nid = \"a\"\nkind = \"green\"\n").is_none());
        }

        /// whether the tree and the crate's parse describe the same document,
        /// comparing floats by bits.
        fn same_as(node: &Node<'_>, value: &toml::Value) -> bool {
            match (node, value) {
                (Node::Str(a), toml::Value::String(b)) => a == b,
                (Node::Int(a), toml::Value::Integer(b)) => a == b,
                (Node::Float(a), toml::Value::Float(b)) => a.to_bits() == b.to_bits(),
                (Node::Bool(a), toml::Value::Boolean(b)) => a == b,
                (Node::Array(a), toml::Value::Array(b)) => {
                    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| same_as(x, y))
                }
                (Node::Table(a), toml::Value::Table(b)) => {
                    a.len() == b.len()
                        && a.iter()
                            .all(|(k, v)| b.get(*k).is_some_and(|w| same_as(v, w)))
                }
                _ => false,
            }
        }

        /// whenever the reader accepts a text, the crate accepts it as the same document.
        fn assert_agrees(text: &str) -> bool {
            match parse(text) {
                None => false,
                Some(node) => {
                    let theirs: toml::Table = toml::from_str(text).unwrap_or_else(|e| {
                        panic!("reader accepted what the crate rejects ({e}):\n{text:?}")
                    });
                    assert!(
                        same_as(&node, &toml::Value::Table(theirs)),
                        "documents differ:\n{text:?}\n{node:?}"
                    );
                    true
                }
            }
        }

        /// splitmix64: a fixed stream, so a failure reproduces.
        struct Rng(u64);
        impl Rng {
            fn next(&mut self) -> u64 {
                self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
                let mut z = self.0;
                z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
                z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
                z ^ (z >> 31)
            }
            fn below(&mut self, n: usize) -> usize {
                (self.next() % n as u64) as usize
            }
            fn pick<'x>(&mut self, items: &[&'x str]) -> &'x str {
                items[self.below(items.len())]
            }
        }

        const SCALARS: &[&str] = &[
            "0",
            "1",
            "-1",
            "-0",
            "7",
            "42",
            "007",
            "01",
            "+1",
            "1_0",
            "0x1f",
            "0o7",
            "0b1",
            "9223372036854775807",
            "9223372036854775808",
            "-9223372036854775808",
            "1.0",
            "-1.5",
            "0.0",
            "-0.0",
            "3.14159",
            "2.5e3",
            "2.5E-3",
            "1e5",
            "1E+5",
            "1e",
            "1.",
            ".5",
            "1.e5",
            "1e400",
            "-1e400",
            "inf",
            "-inf",
            "nan",
            "+inf",
            "1979-05-27",
            "07:32:00",
            "1979-05-27T07:32:00Z",
            "true",
            "false",
            "True",
            "truex",
            "t",
            "\"\"",
            "\"a\"",
            "\"hub\"",
            "\"two words\"",
            "\"\u{e9}\"",
            "\"a\\nb\"",
            "\"tab\there\"",
            "\"unterminated",
            "'lit'",
            "'a\\b'",
            "\"\"\"x\"\"\"",
            "\"\"\"",
            "{}",
            "{ a = 1 }",
            "[]",
            "[1]",
            "[1, 2]",
            "[1, 2,]",
            "[1,,2]",
            "[ 1 , 2 ]",
            "[[1, 2], [3, 4]]",
            "[[1, 2], 3]",
            "[\"a\", 1]",
            "[1,\n 2]",
            "[\n1, # one\n2,\n]",
            "[#c\n1]",
            "[1]#c",
            "[1] #c",
            "[[[[[[[[[1]]]]]]]]]",
            "[true, false]",
            "[1.5, -2]",
            "[",
            "]",
            "[1",
            "1]",
            "1 2",
            "- 1",
            "-",
            "--1",
            "0.5.5",
            "1__0",
        ];

        const KEYS: &[&str] = &[
            "id", "minM", "maxM", "a-b", "a_b", "A1", "1", "1e5", "-", "_", "\"q\"", "'q'", "a.b",
            "a . b", "\u{e9}", "", "é", "id ", "tab\tkey",
        ];

        const HEADERS: &[&str] = &[
            "[meta]",
            "[field]",
            "[[obstacles]]",
            "[[terrain]]",
            "[ a ]",
            "[[ a ]]",
            "[a.b]",
            "[[a.b]]",
            "[\"a\"]",
            "[ \"a\" ]",
            "[a]",
            "[a ]",
            "[ a]",
            "[]",
            "[a",
            "a]",
            "[[a]",
            "[a]]",
            "[[a]]",
            "[b]",
            "[ [a]]",
            "[a] # c",
            "[a]# c",
            "[[a]] # c",
            "[a.]",
            "[-]",
            "[1]",
            "[é]",
        ];

        fn random_document(rng: &mut Rng) -> String {
            let eol = |rng: &mut Rng| match rng.below(12) {
                0 => "\r\n",
                1 => "\r",
                _ => "\n",
            };
            let mut s = String::new();
            if rng.below(30) == 0 {
                s.push_str(rng.pick(&["\u{feff}", " ", "\t", "# lead\n"]));
            }
            for _ in 0..1 + rng.below(14) {
                match rng.below(10) {
                    0..=2 => s.push_str(rng.pick(HEADERS)),
                    3 => s.push_str(rng.pick(&[
                        "",
                        "   ",
                        "# comment",
                        "#",
                        "# c\u{1}",
                        "#\tt",
                        "  # c",
                        "# \u{e9}",
                    ])),
                    _ => {
                        s.push_str(rng.pick(KEYS));
                        s.push_str(
                            rng.pick(&[" = ", "=", " =", "= ", " == ", " : ", "  =  ", "\t=\t"]),
                        );
                        s.push_str(rng.pick(SCALARS));
                        if rng.below(5) == 0 {
                            s.push_str(rng.pick(&[" # c", "# c", " #", "\t# c", " # \u{7f}"]));
                        }
                    }
                }
                s.push_str(eol(rng));
            }
            s
        }

        #[test]
        fn agrees_with_the_toml_crate_on_generated_documents() {
            let mut rng = Rng(0x5EED_7041);
            let (mut accepted, total) = (0, 40_000);
            for _ in 0..total {
                if assert_agrees(&random_document(&mut rng)) {
                    accepted += 1;
                }
            }
            // the generator reaches the accepting path often enough to mean something.
            assert!(accepted > total / 50, "only {accepted} of {total} accepted");
        }

        #[test]
        fn agrees_with_the_toml_crate_on_every_scalar_in_place() {
            let mut accepted = 0;
            for scalar in SCALARS {
                let bare = parse(&format!("[a]\nx = {scalar}\n")).is_some();
                for template in [
                    "[a]\nx = {}\n",
                    "[a]\nx = {} # c\n",
                    "[a]\nx = [{}]\n",
                    "[a]\nx = [{}, {}]\n",
                    "[[a]]\nx = {}",
                    "[a]\nx = [\n  {},\n]\n",
                ] {
                    let text = template.replace("{}", scalar);
                    let fast = assert_agrees(&text);
                    // a scalar the reader takes bare is also taken before a trailing
                    // comment; the other templates can defer for their own
                    // reasons (a scalar that ends in a comment swallows `]`).
                    if bare && matches!(template, "[a]\nx = {}\n" | "[a]\nx = {} # c\n") {
                        assert!(fast, "fast path deferred: {text:?}");
                    }
                    accepted += usize::from(fast);
                }
            }
            assert!(accepted > 6 * 20, "only {accepted} scalar texts accepted");
        }

        /// asserts the reader accepts `text` and the crate agrees bit for bit.
        fn assert_fast(text: &str) {
            assert!(assert_agrees(text), "fast path deferred: {text:.200?}");
        }

        /// asserts the reader defers `text`.
        fn assert_defers(text: &str) {
            assert!(parse(text).is_none(), "fast path accepted: {text:.200?}");
        }

        #[test]
        fn rounds_difficult_floats_like_the_toml_crate() {
            for x in [
                // one ulp over 1.0 is a half-way case that must round to even.
                "1.00000000000000011102230246251565404236316680908203125",
                "1.00000000000000011102230246251565404236316680908203126",
                "1.00000000000000011102230246251565404236316680908203124",
                "1.00000000000000033306690738754696212708950042724609375",
                "9007199254740993.0",
                "9007199254740992.5",
                "9007199254740993.00000000000000000000000001",
                "0.1000000000000000055511151231257827021181583404541015625",
                "2.5e-324",
                "7.4109846876186981626485318930233205854758970392148714663837852375101326090531312779794975454245398856969484704316857659638998506553390969459816219401617281718945106978546710679176872575177347315553307795408549809608457500958111373034747658096871009590975442271004757307809711118935784838675653454e-309",
                "8.98846567431158e307",
                "1.7976931348623157e308",
                "1.7976931348623158e308",
                "5e-324",
                "2.4703282292062327e-324",
                "2.4703282292062328e-324",
                "123456789012345678901234567890.123456789e-10",
            ] {
                for sign in ["", "-"] {
                    assert_fast(&format!("[a]\nx={sign}{x}\n"));
                    assert_fast(&format!("[a]\nx = [{sign}{x}, {sign}{x}]\n"));
                }
            }
        }

        #[test]
        fn reads_subnormals_and_underflow_like_the_toml_crate() {
            for x in [
                "4.9406564584124654e-324",
                "-4.9406564584124654e-324",
                "2.2250738585072011e-308",
                "2.2250738585072014e-308",
                "-2.2250738585072011e-308",
                "-0.0",
                "0.0",
                "-0e0",
                "1e-9999",
                "-1e-9999",
                "1e-400",
                "-1e-400",
                "0.000000000000000000000000000000000000000000000000000000000000001e-400",
            ] {
                assert_fast(&format!("[a]\nx={x}\n"));
            }
            // the sign of a zero survives.
            let node = parse("[a]\nx = -0.0\ny = -1e-9999\n").unwrap();
            let Node::Table(root) = node else { panic!() };
            let Node::Table(a) = &root[0].1 else { panic!() };
            for (_, v) in a {
                assert!(matches!(v, Node::Float(f) if f.to_bits() == (-0.0f64).to_bits()));
            }
        }

        #[test]
        fn defers_overflowing_floats() {
            for x in ["1e400", "-1e400", "1e99999999999999999999", "1.8e308"] {
                let text = format!("[a]\nx={x}\n");
                assert_defers(&text);
                // whatever the crate makes of it, the caller reads it there.
                let _ = toml::from_str::<toml::Table>(&text);
            }
        }

        #[test]
        fn reads_huge_arrays_and_long_tokens_like_the_toml_crate() {
            let ints = (0..20_000).map(|i| i.to_string()).collect::<Vec<_>>();
            assert_fast(&format!("[a]\nx = [{}]\n", ints.join(", ")));
            assert_fast(&format!(
                "[a]\nx = [\n  {},\n]\n",
                ints.join(",\n  # c\n  ")
            ));
            let rows = (0..5_000)
                .map(|i| format!("[{i}.5, -{i}.25]"))
                .collect::<Vec<_>>();
            assert_fast(&format!("[a]\nverticesM = [{}]\n", rows.join(",")));
            let empties = vec!["[]"; 10_000].join(",");
            assert_fast(&format!("[a]\nx = [{empties}]\n"));

            let long = "x".repeat(1 << 20);
            assert_fast(&format!("[a]\nx = \"{long}\"\n"));
            assert_fast(&format!("[a]\nx = [\"{long}\", \"\"]\n"));
            let digits = "9".repeat(5_000);
            assert_fast(&format!("[a]\nx = 0.{digits}\n"));
            assert_fast(&format!("[a]\nx = 1{}.0\n", "0".repeat(300)));
            assert_fast(&format!("[a]\nx = 1.{}e-300\n", "0".repeat(5_000)));
            assert_fast(&format!("[a]\nx = 1.{}1\n", "0".repeat(5_000)));
            // an integer token too long for i64 is the crate's to report.
            assert_defers(&format!("[a]\nx = {digits}\n"));
            assert_defers(&format!("[a]\nx = 1e{digits}\n"));
        }

        #[test]
        fn accepts_nesting_to_the_depth_limit_and_defers_beyond() {
            let nested =
                |levels: usize| format!("[a]\nx = {}1{}\n", "[".repeat(levels), "]".repeat(levels));
            for levels in 1..=MAX_DEPTH {
                assert_fast(&nested(levels));
            }
            assert_defers(&nested(MAX_DEPTH + 1));
            assert_defers(&nested(MAX_DEPTH + 2));
            assert_defers(&nested(10_000));
            assert_fast(&format!(
                "[a]\nx = {}{}\n",
                "[".repeat(MAX_DEPTH),
                "]".repeat(MAX_DEPTH)
            ));
            assert_defers(&format!(
                "[a]\nx = {}{}\n",
                "[".repeat(MAX_DEPTH + 1),
                "]".repeat(MAX_DEPTH + 1)
            ));
            // a deep branch beside shallow ones is judged by the deepest.
            let deep = format!(
                "{}1{}",
                "[".repeat(MAX_DEPTH - 1),
                "]".repeat(MAX_DEPTH - 1)
            );
            assert_fast(&format!("[a]\nx = [[1], {deep}]\n"));
            let too_deep = format!("{}1{}", "[".repeat(MAX_DEPTH), "]".repeat(MAX_DEPTH));
            assert_defers(&format!("[a]\nx = [[1], {too_deep}]\n"));
        }

        #[test]
        fn accepts_the_size_limits_exactly_and_defers_one_past() {
            let root = |n: usize| (0..n).map(|i| format!("[t{i}]\n")).collect::<String>();
            assert_fast(&root(MAX_ROOT_ENTRIES));
            assert_defers(&root(MAX_ROOT_ENTRIES + 1));
            let table = |n: usize| {
                let mut s = String::from("[a]\n");
                for i in 0..n {
                    s.push_str(&format!("k{i} = {i}\n"));
                }
                s
            };
            assert_fast(&table(MAX_TABLE_KEYS));
            assert_defers(&table(MAX_TABLE_KEYS + 1));
            // array-of-tables entries are distinct tables that share a name:
            // the name counts once toward the root limit.
            let repeated = "[[a]]\nx = 1\n".repeat(MAX_ROOT_ENTRIES * 4);
            assert_fast(&repeated);
            let mut mixed = root(MAX_ROOT_ENTRIES - 1);
            mixed.push_str(&"[[arr]]\n".repeat(100));
            assert_fast(&mixed);
            mixed.push_str("[extra]\n");
            assert_defers(&mixed);
            // each element of an array of tables has its own key budget.
            let elements = format!(
                "{}{}",
                table(MAX_TABLE_KEYS).replace("[a]", "[[a]]"),
                table(MAX_TABLE_KEYS).replace("[a]", "[[a]]")
            );
            assert_fast(&elements);
            let over = format!(
                "{}{}",
                table(MAX_TABLE_KEYS).replace("[a]", "[[a]]"),
                table(MAX_TABLE_KEYS + 1).replace("[a]", "[[a]]")
            );
            assert_defers(&over);
        }

        #[test]
        fn agrees_with_the_toml_crate_on_edited_pack_text() {
            let mut rng = Rng(0xFACE_FEED);
            let mut texts = Vec::new();
            for dir in [
                "assets/fields",
                "tests/fixtures/planning/fields",
                "website/public/examples",
            ] {
                let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("../..")
                    .join(dir);
                for entry in std::fs::read_dir(root).unwrap() {
                    let path = entry.unwrap().path();
                    if path.extension().is_some_and(|x| x == "toml") {
                        texts.push(std::fs::read_to_string(path).unwrap());
                    }
                }
            }
            let splices = [
                "\n", "[", "]", "=", "\"", "#", ".", "-", "9", " ", "\t", "\r", "'", ",", "{",
                "\\", "e",
            ];
            let mut accepted = 0;
            for text in &texts {
                assert!(
                    assert_agrees(text) || text.contains("schemaVersion"),
                    "pack text is outside the subset"
                );
                for _ in 0..1500 {
                    let mut t = text.clone();
                    for _ in 0..1 + rng.below(3) {
                        let mut at = rng.below(t.len() + 1);
                        while !t.is_char_boundary(at) {
                            at -= 1;
                        }
                        match rng.below(3) {
                            0 => t.insert_str(at, splices[rng.below(splices.len())]),
                            1 if at < t.len() => {
                                t.remove(at);
                            }
                            _ => {
                                let mut to = (at + 1 + rng.below(8)).min(t.len());
                                while !t.is_char_boundary(to) {
                                    to += 1;
                                }
                                t.replace_range(at..to, splices[rng.below(splices.len())]);
                            }
                        }
                    }
                    if assert_agrees(&t) {
                        accepted += 1;
                    }
                }
            }
            assert!(accepted > 1000, "only {accepted} edited texts accepted");
        }
    }
}

// raw (pre-validation) types. These match the TOML schema exactly: snake_case
// Rust field names, with rename attributes for the file's camelCase keys.

// every raw struct serde allows denies unknown fields, so a misplaced
// section or a typo'd key is a parse error rather than a silently dropped
// setting. The flattened v2 element structs cannot (serde rejects the
// combination), so they collect their extra keys and `validate_v2` refuses
// them by name.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawGamePack {
    meta: RawMeta,
    field: RawField,
    mirroring: RawMirroring,
}

// RawMeta also backs the inline VersionProbe in parse_game_pack, which is
// deserialized first to dispatch on schema version, so a pack carrying both
// an unsupported version and an unknown [meta] key is rejected as a
// TomlParse "unknown field" rather than as UnsupportedSchema.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawMeta {
    name: String,
    year: u32,
    /// the public format's version key; must equal SUPPORTED_SCHEMA_VERSION.
    #[serde(rename = "version", default)]
    version: Option<u32>,
    /// the internal legacy layout's key; test fixtures only.
    #[serde(rename = "schemaVersion", default)]
    legacy_schema_version: Option<u32>,
    /// required in v1; optional in v2 (the version gate is enough).
    #[serde(rename = "tempoVersion", default)]
    tempo_version: String,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawField {
    #[serde(rename = "lengthM")]
    length_m: f64,
    #[serde(rename = "widthM")]
    width_m: f64,
    origin: String,
    #[serde(default)]
    obstacles: Vec<RawObstacle>,
    #[serde(default)]
    zones: Vec<RawZone>,
    #[serde(default, rename = "avoidZones")]
    avoid_zones: Vec<RawAvoidZone>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawObstacle {
    id: String,
    #[serde(rename = "type")]
    shape_type: String,
    // Shape-specific fields are all optional in serde; validation checks them.
    #[serde(rename = "minM")]
    min_m: Option<[f64; 2]>,
    #[serde(rename = "maxM")]
    max_m: Option<[f64; 2]>,
    #[serde(rename = "verticesM")]
    vertices_m: Option<Vec<[f64; 2]>>,
    #[serde(rename = "centerM")]
    center_m: Option<[f64; 2]>,
    #[serde(rename = "radiusM")]
    radius_m: Option<f64>,
    #[serde(rename = "lengthM")]
    length_m: Option<f64>,
    #[serde(rename = "widthM")]
    width_m: Option<f64>,
    sides: Option<u32>,
    #[serde(rename = "diameterM")]
    diameter_m: Option<f64>,
    #[serde(rename = "rotationDeg")]
    rotation_deg: Option<f64>,
    #[serde(default = "default_alliance")]
    alliance: Alliance,
    #[serde(default)]
    note: Option<String>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawZone {
    id: String,
    #[serde(rename = "type")]
    shape_type: String,
    #[serde(rename = "minM")]
    min_m: Option<[f64; 2]>,
    #[serde(rename = "maxM")]
    max_m: Option<[f64; 2]>,
    #[serde(rename = "verticesM")]
    vertices_m: Option<Vec<[f64; 2]>>,
    #[serde(rename = "centerM")]
    center_m: Option<[f64; 2]>,
    #[serde(rename = "radiusM")]
    radius_m: Option<f64>,
    #[serde(rename = "lengthM")]
    length_m: Option<f64>,
    #[serde(rename = "widthM")]
    width_m: Option<f64>,
    sides: Option<u32>,
    #[serde(rename = "diameterM")]
    diameter_m: Option<f64>,
    #[serde(rename = "rotationDeg")]
    rotation_deg: Option<f64>,
    #[serde(default = "default_alliance")]
    alliance: Alliance,
    #[serde(default)]
    note: Option<String>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawAvoidZone {
    id: String,
    #[serde(rename = "type")]
    shape_type: String,
    #[serde(rename = "minM")]
    min_m: Option<[f64; 2]>,
    #[serde(rename = "maxM")]
    max_m: Option<[f64; 2]>,
    #[serde(rename = "verticesM")]
    vertices_m: Option<Vec<[f64; 2]>>,
    #[serde(rename = "centerM")]
    center_m: Option<[f64; 2]>,
    #[serde(rename = "radiusM")]
    radius_m: Option<f64>,
    #[serde(rename = "lengthM")]
    length_m: Option<f64>,
    #[serde(rename = "widthM")]
    width_m: Option<f64>,
    sides: Option<u32>,
    #[serde(rename = "diameterM")]
    diameter_m: Option<f64>,
    #[serde(rename = "rotationDeg")]
    rotation_deg: Option<f64>,
    #[serde(default = "default_alliance")]
    alliance: Alliance,
    #[serde(default = "default_enabled")]
    enabled: bool,
    #[serde(default)]
    note: Option<String>,
}

fn default_enabled() -> bool {
    true
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawMirroring {
    alliance: RawMirroringAlliance,
    naming: RawMirroringNaming,
    #[serde(default)]
    asymmetric: Option<RawMirroringAsymmetric>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawMirroringAlliance {
    strategy: String,
    /// optional for `fieldCenter` packs (inferred as [0, 0]).
    /// optional for `alwaysBlue` packs too, defaults to geometric center.
    #[serde(rename = "fieldCenterM", default)]
    field_center_m: Option<[f64; 2]>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawMirroringNaming {
    #[serde(rename = "allianceSwaps", default)]
    alliance_swaps: Vec<NameSwap>,
    #[serde(rename = "symmetrySwaps", default)]
    symmetry_swaps: Vec<NameSwap>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawMirroringAsymmetric {
    #[serde(default)]
    elements: Vec<String>,
}

fn default_alliance() -> Alliance {
    Alliance::Neutral
}

// schema v2: top-level [[obstacles]] / [[terrain]] / [[regions]], declared
// symmetry (derive the red half).

fn default_alliance_blue() -> Alliance {
    Alliance::Blue
}
fn default_true() -> bool {
    true
}
fn default_symmetry() -> String {
    "rotational".to_string()
}

/// declared field symmetry, how the red half of the field relates to the
/// authored blue half, and therefore how runtime alliance-mirroring must
/// transform poses. Parsed from a v2 pack's `field.symmetry` key; v1 packs
/// (whose only mirroring strategy is `centerRotate`) are `Rotational`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SymmetryKind {
    /// Red = blue rotated 180 degrees about the field center (`centerRotate`).
    Rotational,
    /// Red = blue reflected across the vertical line `x = center.x`
    /// (y coordinates are preserved; headings map theta -> pi - theta).
    Mirror,
    /// no declared symmetry: nothing is derived at load time. Runtime
    /// alliance-mirroring falls back to `centerRotate`, since an asymmetric
    /// field admits no principled flip.
    None,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawGamePackV2 {
    meta: RawMeta,
    field: RawFieldV2,
    #[serde(default)]
    obstacles: Vec<RawObstacleV2>,
    #[serde(default)]
    terrain: Vec<RawTerrainV2>,
    #[serde(default)]
    regions: Vec<RawRegionV2>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawFieldV2 {
    #[serde(rename = "lengthM", default)]
    length_m: Option<f64>,
    #[serde(rename = "widthM", default)]
    width_m: Option<f64>,
    origin: String,
    #[serde(default = "default_symmetry")]
    symmetry: String,
    #[serde(rename = "fieldCenterM", default)]
    field_center_m: Option<[f64; 2]>,
}

/// a raw `[[obstacles]]` entry. Same keys as `RawElementV2`, spelled out so
/// the obstacle bucket can deny unknown fields.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawObstacleV2 {
    id: String,
    #[serde(alias = "type")]
    shape: String,
    #[serde(rename = "minM")]
    min_m: Option<[f64; 2]>,
    #[serde(rename = "maxM")]
    max_m: Option<[f64; 2]>,
    #[serde(rename = "verticesM")]
    vertices_m: Option<Vec<[f64; 2]>>,
    #[serde(rename = "centerM")]
    center_m: Option<[f64; 2]>,
    #[serde(rename = "radiusM")]
    radius_m: Option<f64>,
    #[serde(rename = "lengthM")]
    length_m: Option<f64>,
    #[serde(rename = "widthM")]
    width_m: Option<f64>,
    sides: Option<u32>,
    #[serde(rename = "diameterM")]
    diameter_m: Option<f64>,
    #[serde(rename = "rotationDeg")]
    rotation_deg: Option<f64>,
    #[serde(default = "default_alliance_blue")]
    alliance: Alliance,
    /// `None` = key absent (blue elements default to mirroring). An explicit
    /// `Some(true)` is only legal on blue-authored elements: derivation runs
    /// blue->red only, so `mirror = true` on a red/neutral element would be
    /// silently ignored, and is a load-time error instead.
    #[serde(default)]
    mirror: Option<bool>,
    #[serde(rename = "mirrorH")]
    mirror_h: Option<String>,
    #[serde(default)]
    note: Option<String>,
}

/// shared raw fields for a terrain or region element in v2 (shape +
/// identity), reached via `#[serde(flatten)]`.
#[derive(Debug, Deserialize)]
struct RawElementV2 {
    id: String,
    #[serde(alias = "type")]
    shape: String,
    #[serde(rename = "minM")]
    min_m: Option<[f64; 2]>,
    #[serde(rename = "maxM")]
    max_m: Option<[f64; 2]>,
    #[serde(rename = "verticesM")]
    vertices_m: Option<Vec<[f64; 2]>>,
    #[serde(rename = "centerM")]
    center_m: Option<[f64; 2]>,
    #[serde(rename = "radiusM")]
    radius_m: Option<f64>,
    #[serde(rename = "lengthM")]
    length_m: Option<f64>,
    #[serde(rename = "widthM")]
    width_m: Option<f64>,
    sides: Option<u32>,
    #[serde(rename = "diameterM")]
    diameter_m: Option<f64>,
    #[serde(rename = "rotationDeg")]
    rotation_deg: Option<f64>,
    #[serde(default = "default_alliance_blue")]
    alliance: Alliance,
    /// see `RawObstacleV2::mirror`, same tri-state semantics.
    #[serde(default)]
    mirror: Option<bool>,
    #[serde(rename = "mirrorH")]
    mirror_h: Option<String>,
    #[serde(default)]
    note: Option<String>,
}

#[derive(Debug, Deserialize)]
struct RawRegionV2 {
    #[serde(flatten)]
    base: RawElementV2,
    /// `"avoid"` => a soft, default-on keep-out (old avoidZone). Omitted => a label.
    #[serde(default)]
    effect: Option<String>,
    /// for `effect = "avoid"`: included in the default avoid mask. Ignored for labels.
    #[serde(default = "default_true")]
    enabled: bool,
    /// every key the fields above did not take; any is a load error.
    #[serde(flatten)]
    extra: std::collections::BTreeMap<String, serde::de::IgnoredAny>,
}

/// a raw `[[terrain]]` entry containing id and geometry. The incline, heading
/// and speed keys in [`IGNORED_TERRAIN_KEYS`] are read and ignored, so a pack
/// that carries them still loads; any other extra key is a load error.
#[derive(Debug, Deserialize)]
struct RawTerrainV2 {
    #[serde(flatten)]
    base: RawElementV2,
    /// every key `base` did not take.
    #[serde(flatten)]
    extra: std::collections::BTreeMap<String, serde::de::IgnoredAny>,
}

/// `[[terrain]]` keys that load and mean nothing: crossing depth, heading and
/// speed belong to the route. `tests/fixtures/planning/fields/rebuilt2026Derived.toml`
/// carries six of them.
const IGNORED_TERRAIN_KEYS: [&str; 8] = [
    "crossHeadingRad",
    "crossToleranceRad",
    "rampUpM",
    "flatM",
    "rampDownM",
    "heightM",
    "maxCrossSpeedMps",
    "crossable",
];

/// refuses the first key of `extra` (in key order) that `allowed` does not
/// list, naming the key and the entry.
fn check_no_unknown_keys(
    bucket: &str,
    id: &str,
    extra: &std::collections::BTreeMap<String, serde::de::IgnoredAny>,
    allowed: &[&str],
) -> Result<(), FieldError> {
    match extra.keys().find(|key| !allowed.contains(&key.as_str())) {
        Some(key) => Err(FieldError::InvalidField(format!(
            "{bucket} '{id}': unknown key '{key}'"
        ))),
        None => Ok(()),
    }
}

/// runtime alliance-mirror dispatch: the free twins of
/// [`GamePack::mirror_point`] / [`GamePack::mirror_pose`] for callers that
/// carry `(center, symmetry)` rather than the pack itself. `None` mirrors by
/// centerRotate; unlike load-time derivation, which is the identity for `None`,
/// a runtime flip has to put the robot somewhere.
pub(crate) fn mirror_point_for(p: Point2d, c: Point2d, sym: SymmetryKind) -> Point2d {
    match sym {
        SymmetryKind::Mirror => Point2d::new(2.0 * c.x_m - p.x_m, p.y_m),
        SymmetryKind::Rotational | SymmetryKind::None => mirror_point(p, c),
    }
}

/// a shape mirrored the way [`mirror_point_for`] mirrors a point, with a
/// polygon keeping its authored winding.
pub(crate) fn mirror_shape_for(s: &Shape, c: Point2d, sym: SymmetryKind) -> Shape {
    transform_shape(
        s,
        |p| mirror_point_for(p, c, sym),
        sym == SymmetryKind::Mirror,
    )
}

/// see [`mirror_point_for`]; heading per [`GamePack::mirror_pose`]'s table.
pub(crate) fn mirror_pose_for(p: Pose2d, c: Point2d, sym: SymmetryKind) -> Pose2d {
    match sym {
        SymmetryKind::Mirror => Pose2d::new(
            2.0 * c.x_m - p.x_m,
            p.y_m,
            std::f64::consts::PI - p.theta_rad,
        ),
        SymmetryKind::Rotational | SymmetryKind::None => mirror_pose(p, c),
    }
}

/// load-time point mirror used by pack parsing to derive alliance-mirrored
/// obstacle/zone geometry from an authored `SymmetryKind`. Private, and not
/// called after pack load; the runtime path is [`mirror_point_for`].
fn mirror_point_sym(p: Point2d, c: Point2d, sym: SymmetryKind) -> Point2d {
    match sym {
        SymmetryKind::Rotational => Point2d::new(2.0 * c.x_m - p.x_m, 2.0 * c.y_m - p.y_m),
        SymmetryKind::Mirror => Point2d::new(2.0 * c.x_m - p.x_m, p.y_m),
        SymmetryKind::None => p,
    }
}

fn mirror_shape(s: &Shape, c: Point2d, sym: SymmetryKind) -> Shape {
    transform_shape(
        s,
        |p| mirror_point_sym(p, c, sym),
        sym == SymmetryKind::Mirror,
    )
}

fn transform_shape(s: &Shape, point: impl Fn(Point2d) -> Point2d, reflection: bool) -> Shape {
    match s {
        Shape::Rectangle { min, max } => {
            let a = point(*min);
            let b = point(*max);
            Shape::Rectangle {
                min: Point2d::new(a.x_m.min(b.x_m), a.y_m.min(b.y_m)),
                max: Point2d::new(a.x_m.max(b.x_m), a.y_m.max(b.y_m)),
            }
        }
        Shape::Circle { center, radius_m } => Shape::Circle {
            center: point(*center),
            radius_m: *radius_m,
        },
        Shape::Polygon { vertices } => {
            let mut v: Vec<Point2d> = vertices.iter().map(|p| point(*p)).collect();
            // Reflecting a polygon reverses winding; retain the authored sense.
            if reflection {
                v.reverse();
            }
            Shape::Polygon { vertices: v }
        }
    }
}

/// `mirrorH` creates a named copy across y = center.y on the same alliance.
fn same_alliance_shapes<'a>(
    id: &'a str,
    shape: Shape,
    mirror_h: Option<&'a str>,
    center: Point2d,
) -> Result<impl Iterator<Item = (&'a str, Shape)>, FieldError> {
    let copy = match mirror_h {
        Some(target) => {
            if target.trim().is_empty() || target == id {
                return Err(FieldError::InvalidField(format!(
                    "element '{id}': mirrorH must name a non-empty, different id"
                )));
            }
            Some((
                target,
                transform_shape(
                    &shape,
                    |p| Point2d::new(p.x_m, 2.0 * center.y_m - p.y_m),
                    true,
                ),
            ))
        }
        None => None,
    };
    Ok(std::iter::once((id, shape)).chain(copy))
}

/// Mirror a point across the field center: `x' = 2 * cx - x`, `y' = 2 * cy - y`.
///
/// the public, runtime-callable twin of the private, load-time-only
/// `mirror_point_sym(p, c, sym)` above, which also branches on
/// `SymmetryKind` for pack-authoring geometry transforms. This function always
/// applies the `centerRotate` strategy every pack's `[mirroring.alliance]`
/// section declares, the same transform as Java's
/// `Mirroring.flip(Point2d, Point2d)`.
///
/// Applies `centerRotate` regardless of the pack's symmetry, so on a
/// `symmetry = "mirror"` pack it y-flips a pose that should only be
/// x-reflected. A caller holding a `GamePack` should use the symmetry-aware
/// [`GamePack::mirror_point`].
pub fn mirror_point(p: Point2d, center: Point2d) -> Point2d {
    Point2d::new(2.0 * center.x_m - p.x_m, 2.0 * center.y_m - p.y_m)
}

/// Mirror a pose across the field center: position mirrors like
/// `mirror_point`, heading flips by pi (wrapped by `Pose2d::new`).
///
/// matches Java's `Mirroring.flip(Pose2d, Point2d)` exactly. Non-finite
/// heading input is safe: `wrap_pi` coerces it to `0.0`, so a NaN theta can
/// never propagate into the follower as a NaN heading.
///
/// Applies `centerRotate` regardless of the pack's symmetry; prefer the
/// symmetry-aware [`GamePack::mirror_pose`] when a pack is in hand.
pub fn mirror_pose(p: Pose2d, center: Point2d) -> Pose2d {
    Pose2d::new(
        2.0 * center.x_m - p.x_m,
        2.0 * center.y_m - p.y_m,
        p.theta_rad + std::f64::consts::PI,
    )
}

fn opposite_alliance(a: Alliance) -> Alliance {
    match a {
        Alliance::Blue => Alliance::Red,
        Alliance::Red => Alliance::Blue,
        Alliance::Neutral => Alliance::Neutral,
    }
}

fn validate_v2(raw: RawGamePackV2) -> Result<GamePack, FieldError> {
    // parse_game_pack already enforced version == SUPPORTED_SCHEMA_VERSION.

    let origin = match raw.field.origin.as_str() {
        "alwaysBlue" => FieldOrigin::AlwaysBlue,
        "fieldCenter" => FieldOrigin::FieldCenter,
        other => {
            return Err(FieldError::InvalidField(format!(
                "origin must be \"alwaysBlue\" or \"fieldCenter\" (got \"{}\")",
                other
            )))
        }
    };

    let symmetry = match raw.field.symmetry.as_str() {
        "rotational" => SymmetryKind::Rotational,
        "mirror" => SymmetryKind::Mirror,
        "none" => SymmetryKind::None,
        other => {
            return Err(FieldError::InvalidField(format!(
                "field.symmetry must be \"rotational\", \"mirror\", or \"none\" (got \"{}\")",
                other
            )))
        }
    };

    // Field dimensions: required.
    let (length_m, width_m) = match (raw.field.length_m, raw.field.width_m) {
        (Some(l), Some(w)) if l.is_finite() && w.is_finite() && l > 0.0 && w > 0.0 => (l, w),
        _ => {
            return Err(FieldError::InvalidField(
                "field.lengthM and field.widthM are required and must be finite and positive"
                    .into(),
            ))
        }
    };

    let field_center_m = match origin {
        FieldOrigin::FieldCenter => Point2d::new(0.0, 0.0),
        FieldOrigin::AlwaysBlue => {
            let fc = raw
                .field
                .field_center_m
                .map(|p| Point2d::new(p[0], p[1]))
                .unwrap_or_else(|| Point2d::new(length_m * 0.5, width_m * 0.5));
            validate_field_center(fc, length_m, width_m, "field.fieldCenterM")?;
            fc
        }
    };

    // obstacles
    let mut obstacles: Vec<Obstacle> = Vec::new();
    let mut seen: std::collections::HashSet<(String, Alliance)> = std::collections::HashSet::new();
    for e in &raw.obstacles {
        check_mirror_requires_blue("obstacle", &e.id, e.alliance, e.mirror)?;
        let shape = parse_shape(
            &e.shape,
            e.min_m,
            e.max_m,
            e.vertices_m.clone(),
            e.center_m,
            e.radius_m,
            e.length_m,
            e.width_m,
            e.sides,
            e.diameter_m,
            e.rotation_deg,
            &format!("obstacle '{}'", e.id),
        )?;
        for (id, shape) in
            same_alliance_shapes(&e.id, shape, e.mirror_h.as_deref(), field_center_m)?
        {
            check_shape_in_bounds(&shape, length_m, width_m, id, origin)?;
            if !seen.insert((id.to_string(), e.alliance)) {
                return Err(FieldError::DuplicateId {
                    namespace: "obstacle",
                    id: id.to_string(),
                });
            }
            obstacles.push(Obstacle {
                id: id.to_string(),
                shape,
                alliance: e.alliance,
                note: e.note.clone(),
            });
        }
    }
    // derive the mirror for each blue element that wants one.
    if symmetry != SymmetryKind::None {
        let derived: Vec<Obstacle> = obstacles
            .iter()
            .filter(|o| o.alliance == Alliance::Blue)
            .filter(|o| {
                raw.obstacles.iter().any(|e| {
                    e.alliance == Alliance::Blue
                        && (e.id == o.id || e.mirror_h.as_deref() == Some(o.id.as_str()))
                        && e.mirror.unwrap_or(true)
                })
            })
            .filter(|o| !seen.contains(&(o.id.clone(), opposite_alliance(o.alliance))))
            .map(|o| {
                let shape = mirror_shape(&o.shape, field_center_m, symmetry);
                check_shape_in_bounds(&shape, length_m, width_m, &o.id, origin)?;
                Ok(Obstacle {
                    id: o.id.clone(),
                    shape,
                    alliance: opposite_alliance(o.alliance),
                    note: o.note.clone(),
                })
            })
            .collect::<Result<Vec<_>, FieldError>>()?;
        obstacles.extend(derived);
    }

    // terrain
    let mut terrain: Vec<Terrain> = Vec::new();
    let mut tseen: std::collections::HashSet<(String, Alliance)> = std::collections::HashSet::new();
    for t in &raw.terrain {
        let e = &t.base;
        check_no_unknown_keys("terrain", &e.id, &t.extra, &IGNORED_TERRAIN_KEYS)?;
        check_mirror_requires_blue("terrain", &e.id, e.alliance, e.mirror)?;
        let shape = parse_shape(
            &e.shape,
            e.min_m,
            e.max_m,
            e.vertices_m.clone(),
            e.center_m,
            e.radius_m,
            e.length_m,
            e.width_m,
            e.sides,
            e.diameter_m,
            e.rotation_deg,
            &format!("terrain '{}'", e.id),
        )?;
        for (id, shape) in
            same_alliance_shapes(&e.id, shape, e.mirror_h.as_deref(), field_center_m)?
        {
            check_shape_in_bounds(&shape, length_m, width_m, id, origin)?;
            if !tseen.insert((id.to_string(), e.alliance)) {
                return Err(FieldError::DuplicateId {
                    namespace: "terrain",
                    id: id.to_string(),
                });
            }
            terrain.push(Terrain {
                obstacle: Obstacle {
                    id: id.to_string(),
                    shape,
                    alliance: e.alliance,
                    note: e.note.clone(),
                },
            });
        }
    }
    if symmetry != SymmetryKind::None {
        let derived: Vec<Terrain> = terrain
            .iter()
            .filter(|t| t.obstacle.alliance == Alliance::Blue)
            .filter(|t| {
                raw.terrain.iter().any(|r| {
                    r.base.alliance == Alliance::Blue
                        && (r.base.id == t.obstacle.id
                            || r.base.mirror_h.as_deref() == Some(t.obstacle.id.as_str()))
                        && r.base.mirror.unwrap_or(true)
                })
            })
            .filter(|t| {
                !tseen.contains(&(
                    t.obstacle.id.clone(),
                    opposite_alliance(t.obstacle.alliance),
                ))
            })
            .map(|t| {
                let shape = mirror_shape(&t.obstacle.shape, field_center_m, symmetry);
                check_shape_in_bounds(&shape, length_m, width_m, &t.obstacle.id, origin)?;
                Ok(Terrain {
                    obstacle: Obstacle {
                        id: t.obstacle.id.clone(),
                        shape,
                        alliance: opposite_alliance(t.obstacle.alliance),
                        note: t.obstacle.note.clone(),
                    },
                })
            })
            .collect::<Result<Vec<_>, FieldError>>()?;
        terrain.extend(derived);
    }
    if terrain.len() > 64 {
        return Err(FieldError::InvalidField(
            "game pack may not define more than 64 terrain features (bitmask limit)".into(),
        ));
    }

    // regions -> zones (labels) + avoid_zones (effect = "avoid")
    let mut zones: Vec<Zone> = Vec::new();
    let mut avoid_zones: Vec<AvoidZone> = Vec::new();
    let mut zseen: std::collections::HashSet<(String, Alliance)> = std::collections::HashSet::new();
    for r in &raw.regions {
        let e = &r.base;
        check_no_unknown_keys("region", &e.id, &r.extra, &[])?;
        check_mirror_requires_blue("region", &e.id, e.alliance, e.mirror)?;
        let shape = parse_shape(
            &e.shape,
            e.min_m,
            e.max_m,
            e.vertices_m.clone(),
            e.center_m,
            e.radius_m,
            e.length_m,
            e.width_m,
            e.sides,
            e.diameter_m,
            e.rotation_deg,
            &format!("region '{}'", e.id),
        )?;
        for (id, shape) in
            same_alliance_shapes(&e.id, shape, e.mirror_h.as_deref(), field_center_m)?
        {
            check_shape_in_bounds(&shape, length_m, width_m, id, origin)?;
            if !zseen.insert((id.to_string(), e.alliance)) {
                return Err(FieldError::DuplicateId {
                    namespace: "region",
                    id: id.to_string(),
                });
            }
            let obstacle = Obstacle {
                id: id.to_string(),
                shape,
                alliance: e.alliance,
                note: e.note.clone(),
            };
            match r.effect.as_deref() {
                Some("avoid") => avoid_zones.push(AvoidZone {
                    obstacle,
                    enabled_by_default: r.enabled,
                }),
                None => zones.push(Zone {
                    id: obstacle.id,
                    shape: obstacle.shape,
                    alliance: obstacle.alliance,
                    note: obstacle.note,
                }),
                Some(other) => {
                    return Err(FieldError::InvalidField(format!(
                        "region '{}' has unknown effect \"{}\" (expected \"avoid\" or none)",
                        e.id, other
                    )))
                }
            }
        }
    }
    // derive mirrored regions.
    if symmetry != SymmetryKind::None {
        let derived_zones: Vec<Zone> = zones
            .iter()
            .filter(|z| z.alliance == Alliance::Blue)
            .filter(|z| {
                raw.regions.iter().any(|r| {
                    r.base.alliance == Alliance::Blue
                        && (r.base.id == z.id || r.base.mirror_h.as_deref() == Some(z.id.as_str()))
                        && r.base.mirror.unwrap_or(true)
                })
            })
            .filter(|z| !zseen.contains(&(z.id.clone(), opposite_alliance(z.alliance))))
            .map(|z| {
                let shape = mirror_shape(&z.shape, field_center_m, symmetry);
                check_shape_in_bounds(&shape, length_m, width_m, &z.id, origin)?;
                Ok(Zone {
                    id: z.id.clone(),
                    shape,
                    alliance: opposite_alliance(z.alliance),
                    note: z.note.clone(),
                })
            })
            .collect::<Result<Vec<_>, FieldError>>()?;
        zones.extend(derived_zones);
        let derived_avoids: Vec<AvoidZone> = avoid_zones
            .iter()
            .filter(|a| a.obstacle.alliance == Alliance::Blue)
            .filter(|a| {
                raw.regions.iter().any(|r| {
                    r.base.alliance == Alliance::Blue
                        && (r.base.id == a.obstacle.id
                            || r.base.mirror_h.as_deref() == Some(a.obstacle.id.as_str()))
                        && r.base.mirror.unwrap_or(true)
                })
            })
            // an explicit opposite-alliance region overrides the derived mirror
            // (same rule as the obstacle/zone paths), so no id gets two avoid
            // entries and the mask bit indices stay stable.
            .filter(|a| {
                !zseen.contains(&(
                    a.obstacle.id.clone(),
                    opposite_alliance(a.obstacle.alliance),
                ))
            })
            .map(|a| {
                let shape = mirror_shape(&a.obstacle.shape, field_center_m, symmetry);
                check_shape_in_bounds(&shape, length_m, width_m, &a.obstacle.id, origin)?;
                Ok(AvoidZone {
                    obstacle: Obstacle {
                        id: a.obstacle.id.clone(),
                        shape,
                        alliance: opposite_alliance(a.obstacle.alliance),
                        note: a.obstacle.note.clone(),
                    },
                    enabled_by_default: a.enabled_by_default,
                })
            })
            .collect::<Result<Vec<_>, FieldError>>()?;
        avoid_zones.extend(derived_avoids);
    }
    if avoid_zones.len() > 64 {
        return Err(FieldError::InvalidField(
            "game pack may not define more than 64 avoid regions (bitmask limit)".into(),
        ));
    }

    Ok(GamePack {
        meta: GamePackMeta {
            name: raw.meta.name,
            year: raw.meta.year,
            schema_version: SUPPORTED_SCHEMA_VERSION,
            tempo_version: raw.meta.tempo_version,
        },
        origin,
        length_m,
        width_m,
        obstacles,
        terrain,
        zones,
        avoid_zones,
        mirroring: MirroringRules {
            field_center_m,
            alliance_swaps: Vec::new(),
            symmetry_swaps: Vec::new(),
            asymmetric_elements: Vec::new(),
        },
        symmetry,
        source: PackSource::default(),
    })
}

/// Mirror derivation runs blue->red only, so an explicit `mirror = true` on a
/// red/neutral-authored element would otherwise be silently ignored; it is a
/// load-time error instead. An absent `mirror` key (`None`) on a non-blue
/// element stays legal: packs author explicit red halves with no mirror key,
/// and the default applies only to blue elements.
fn check_mirror_requires_blue(
    kind: &str,
    id: &str,
    alliance: Alliance,
    mirror: Option<bool>,
) -> Result<(), FieldError> {
    if alliance != Alliance::Blue && mirror == Some(true) {
        return Err(FieldError::InvalidField(format!(
            "{kind} '{id}': mirror = true requires alliance = \"blue\" \
             (the red half is derived from blue-authored geometry; \
             a red/neutral element cannot request a mirror)"
        )));
    }
    Ok(())
}

// Validation: raw -> public types.
//
// this is where semantic rules get enforced. Every validation failure produces
// a FieldError with enough context to point at the problem in the TOML.

fn validate(raw: RawGamePack) -> Result<GamePack, FieldError> {
    // Field dimensions must be positive. Zero-sized fields would divide
    // by zero in the mirror math.
    // `<= 0.0` is false for NaN, so check finiteness too (the v2 path uses `> 0.0`,
    // which already rejects NaN; this keeps v1 in step).
    if !raw.field.length_m.is_finite() || raw.field.length_m <= 0.0 {
        return Err(FieldError::InvalidField(
            "lengthM must be finite and positive".into(),
        ));
    }
    if !raw.field.width_m.is_finite() || raw.field.width_m <= 0.0 {
        return Err(FieldError::InvalidField(
            "widthM must be finite and positive".into(),
        ));
    }

    // parse the coordinate origin. `alwaysBlue` is the WPILib 2026 convention;
    // `fieldCenter` is the WPILib 2027+ convention. Both are supported; all
    // coordinates in the pack must be expressed in the declared frame. The
    // frame also determines the valid bounds used in `check_shape_in_bounds`
    // and the default value for `fieldCenterM` in the mirroring config.
    let origin = match raw.field.origin.as_str() {
        "alwaysBlue" => FieldOrigin::AlwaysBlue,
        "fieldCenter" => FieldOrigin::FieldCenter,
        other => {
            return Err(FieldError::InvalidField(format!(
                "origin must be \"alwaysBlue\" or \"fieldCenter\" (got \"{}\")",
                other
            )))
        }
    };

    let length_m = raw.field.length_m;
    let width_m = raw.field.width_m;

    // Obstacles
    let mut obstacles = Vec::with_capacity(raw.field.obstacles.len());
    let mut obstacle_ids = std::collections::HashSet::new();
    for raw_obs in raw.field.obstacles {
        if !obstacle_ids.insert(raw_obs.id.clone()) {
            return Err(FieldError::DuplicateId {
                namespace: "obstacle",
                id: raw_obs.id,
            });
        }
        let shape = parse_shape(
            &raw_obs.shape_type,
            raw_obs.min_m,
            raw_obs.max_m,
            raw_obs.vertices_m,
            raw_obs.center_m,
            raw_obs.radius_m,
            raw_obs.length_m,
            raw_obs.width_m,
            raw_obs.sides,
            raw_obs.diameter_m,
            raw_obs.rotation_deg,
            &format!("obstacle '{}'", raw_obs.id),
        )?;
        check_shape_in_bounds(&shape, length_m, width_m, &raw_obs.id, origin)?;
        obstacles.push(Obstacle {
            id: raw_obs.id,
            shape,
            alliance: raw_obs.alliance,
            note: raw_obs.note,
        });
    }

    // Zones
    let mut zones = Vec::with_capacity(raw.field.zones.len());
    let mut zone_ids = std::collections::HashSet::new();
    for raw_zone in raw.field.zones {
        if !zone_ids.insert(raw_zone.id.clone()) {
            return Err(FieldError::DuplicateId {
                namespace: "zone",
                id: raw_zone.id,
            });
        }
        let shape = parse_shape(
            &raw_zone.shape_type,
            raw_zone.min_m,
            raw_zone.max_m,
            raw_zone.vertices_m,
            raw_zone.center_m,
            raw_zone.radius_m,
            raw_zone.length_m,
            raw_zone.width_m,
            raw_zone.sides,
            raw_zone.diameter_m,
            raw_zone.rotation_deg,
            &format!("zone '{}'", raw_zone.id),
        )?;
        check_shape_in_bounds(&shape, length_m, width_m, &raw_zone.id, origin)?;
        zones.push(Zone {
            id: raw_zone.id,
            shape,
            alliance: raw_zone.alliance,
            note: raw_zone.note,
        });
    }

    // avoid zones
    if raw.field.avoid_zones.len() > 64 {
        return Err(FieldError::InvalidField(
            "game pack may not define more than 64 avoid zones (bitmask limit)".into(),
        ));
    }
    let mut avoid_zones = Vec::with_capacity(raw.field.avoid_zones.len());
    let mut avoid_zone_ids = std::collections::HashSet::new();
    for raw_az in raw.field.avoid_zones {
        if !avoid_zone_ids.insert(raw_az.id.clone()) {
            return Err(FieldError::DuplicateId {
                namespace: "avoidZone",
                id: raw_az.id,
            });
        }
        let shape = parse_shape(
            &raw_az.shape_type,
            raw_az.min_m,
            raw_az.max_m,
            raw_az.vertices_m,
            raw_az.center_m,
            raw_az.radius_m,
            raw_az.length_m,
            raw_az.width_m,
            raw_az.sides,
            raw_az.diameter_m,
            raw_az.rotation_deg,
            &format!("avoidZone '{}'", raw_az.id),
        )?;
        check_shape_in_bounds(&shape, length_m, width_m, &raw_az.id, origin)?;
        avoid_zones.push(AvoidZone {
            obstacle: Obstacle {
                id: raw_az.id,
                shape,
                alliance: raw_az.alliance,
                note: raw_az.note,
            },
            enabled_by_default: raw_az.enabled,
        });
    }

    // Mirroring rules
    if raw.mirroring.alliance.strategy != "centerRotate" {
        return Err(FieldError::InvalidField(format!(
            "mirroring.alliance.strategy must be \"centerRotate\" (got \"{}\")",
            raw.mirroring.alliance.strategy
        )));
    }
    let field_center_m = match origin {
        // for fieldCenter packs the rotation pivot is definitionally (0, 0).
        // any fieldCenterM in the TOML is redundant and silently ignored.
        FieldOrigin::FieldCenter => Point2d::new(0.0, 0.0),
        // for alwaysBlue packs, use the provided fieldCenterM or default to
        // the geometric center of the field.
        FieldOrigin::AlwaysBlue => {
            let fc = raw
                .mirroring
                .alliance
                .field_center_m
                .map(|p| Point2d::new(p[0], p[1]))
                .unwrap_or_else(|| Point2d::new(length_m * 0.5, width_m * 0.5));
            validate_field_center(fc, length_m, width_m, "mirroring.alliance.fieldCenterM")?;
            fc
        }
    };

    let mirroring = MirroringRules {
        field_center_m,
        alliance_swaps: raw.mirroring.naming.alliance_swaps,
        symmetry_swaps: raw.mirroring.naming.symmetry_swaps,
        asymmetric_elements: raw
            .mirroring
            .asymmetric
            .map(|a| a.elements)
            .unwrap_or_default(),
    };

    Ok(GamePack {
        meta: GamePackMeta {
            name: raw.meta.name,
            year: raw.meta.year,
            schema_version: SUPPORTED_SCHEMA_VERSION,
            tempo_version: raw.meta.tempo_version,
        },
        origin,
        length_m,
        width_m,
        obstacles,
        terrain: Vec::new(),
        zones,
        avoid_zones,
        mirroring,
        // v1's only mirroring strategy is centerRotate, rotational symmetry.
        symmetry: SymmetryKind::Rotational,
        source: PackSource::default(),
    })
}

/// turn `points` about `pivot` by `deg`, counter-clockwise on a +Y-up field.
fn rotate_about(points: &[Point2d], pivot: Point2d, deg: f64) -> Vec<Point2d> {
    let (s, c) = deg.to_radians().sin_cos_p();
    points
        .iter()
        .map(|p| {
            let (dx, dy) = (p.x_m - pivot.x_m, p.y_m - pivot.y_m);
            Point2d::new(pivot.x_m + dx * c - dy * s, pivot.y_m + dx * s + dy * c)
        })
        .collect()
}

/// the middle of an outline's extent, which is what "turn it in place" means.
/// the bounding box's centre rather than the centroid: it is the same point for
/// the rectangles most shapes are, and it is a rule an author can predict
/// without integrating anything.
fn extent_center(points: &[Point2d]) -> Point2d {
    let (mut lo_x, mut lo_y) = (f64::INFINITY, f64::INFINITY);
    let (mut hi_x, mut hi_y) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in points {
        lo_x = lo_x.min(p.x_m);
        lo_y = lo_y.min(p.y_m);
        hi_x = hi_x.max(p.x_m);
        hi_y = hi_y.max(p.y_m);
    }
    Point2d::new((lo_x + hi_x) / 2.0, (lo_y + hi_y) / 2.0)
}

/// most vertices an explicit `verticesM` outline may carry. See the bound's
/// use in `parse_shape` for why an upper limit exists at all; the companion
/// lower/upper bound for the `sides` spelling is the `3..=64` below.
const MAX_POLYGON_VERTICES: usize = 1024;

/// a regular polygon sized by the circle its edges are tangent to: `sides`
/// around `centerM`, that circle `diameterM` across, turned `rotationDeg`.
///
/// The circle is the inscribed one (the circle the editor draws on the
/// shape), so corners sit at (diameterM / 2) / cos(pi / sides) from the
/// centre.
///
/// rotation 0 puts a vertex straight up, and rotation grows counter-clockwise.
fn regular_polygon(
    sides: u32,
    center_m: Option<[f64; 2]>,
    diameter_m: Option<f64>,
    rotation_deg: Option<f64>,
    context: &str,
) -> Result<Shape, FieldError> {
    let bad = |reason: &str| FieldError::InvalidShape {
        context: context.into(),
        reason: reason.into(),
    };
    if !(3..=64).contains(&sides) {
        return Err(bad("polygon sides must be between 3 and 64"));
    }
    let center = center_m.ok_or_else(|| bad("a polygon with sides requires centerM"))?;
    let diameter = diameter_m.ok_or_else(|| bad("a polygon with sides requires diameterM"))?;
    let rotation = rotation_deg.unwrap_or(0.0);
    if !center[0].is_finite() || !center[1].is_finite() {
        return Err(bad("polygon centerM must be finite"));
    }
    if !diameter.is_finite() || diameter <= 0.0 {
        return Err(bad(
            "polygon diameterM must be finite and greater than zero",
        ));
    }
    if !rotation.is_finite() {
        return Err(bad("polygon rotationDeg must be finite"));
    }
    let n = f64::from(sides);
    // the authored circle touches the edge midpoints, so the corners stand
    // further out than its radius by exactly 1/cos(pi/n).
    let circumradius = (diameter / 2.0) / (std::f64::consts::PI / n).cos_p();
    let first = std::f64::consts::FRAC_PI_2 + rotation.to_radians();
    let vertices = (0..sides)
        .map(|i| {
            let a = first + std::f64::consts::TAU * f64::from(i) / n;
            Point2d::new(
                center[0] + circumradius * a.cos_p(),
                center[1] + circumradius * a.sin_p(),
            )
        })
        .collect();
    Ok(Shape::Polygon { vertices })
}

/// convert the per-shape-type fields into a Shape variant, validating as it
/// goes. Returns a specific error if the shape type is unknown or the required
/// fields for that type are missing.
#[allow(clippy::too_many_arguments)]
fn parse_shape(
    shape_type: &str,
    min_m: Option<[f64; 2]>,
    max_m: Option<[f64; 2]>,
    vertices_m: Option<Vec<[f64; 2]>>,
    center_m: Option<[f64; 2]>,
    radius_m: Option<f64>,
    length_m: Option<f64>,
    width_m: Option<f64>,
    sides: Option<u32>,
    diameter_m: Option<f64>,
    rotation_deg: Option<f64>,
    context: &str,
) -> Result<Shape, FieldError> {
    // a key from another shape type is a mistake in the file, not a hint:
    // each type reads its own keys and refuses the rest.
    let present = [
        ("minM", min_m.is_some()),
        ("maxM", max_m.is_some()),
        ("verticesM", vertices_m.is_some()),
        ("centerM", center_m.is_some()),
        ("radiusM", radius_m.is_some()),
        ("lengthM", length_m.is_some()),
        ("widthM", width_m.is_some()),
        ("sides", sides.is_some()),
        ("diameterM", diameter_m.is_some()),
    ];
    let only = |takes: &[&str]| -> Result<(), FieldError> {
        match present
            .iter()
            .find(|(key, set)| *set && !takes.contains(key))
        {
            Some((key, _)) => Err(FieldError::InvalidShape {
                context: context.into(),
                reason: format!(
                    "{key} does not apply to a {shape_type}; a {shape_type} takes {}",
                    takes.join(", ")
                ),
            }),
            None => Ok(()),
        }
    };
    match shape_type {
        "rectangle" | "cRectangle" => {
            // two ways to place the same box, under two names so the file says
            // which one it means. `rectangle` is two corners, how a field
            // drawing dimensions something already built. `cRectangle` is a
            // centre and a size, so nudging it moves one pair of numbers
            // instead of four.
            //
            // lengthM runs along x and widthM along y, the same sense the
            // field's own lengthM and widthM carry, so the two never disagree.
            let centered = shape_type == "cRectangle";
            let (min, max) = if centered {
                if min_m.is_some() || max_m.is_some() {
                    return Err(FieldError::InvalidShape {
                        context: context.into(),
                        reason: "cRectangle is placed by centerM with lengthM and widthM; \
                                 minM and maxM belong to a rectangle"
                            .into(),
                    });
                }
                only(&["centerM", "lengthM", "widthM"])?;
                let center = center_m.ok_or_else(|| FieldError::InvalidShape {
                    context: context.into(),
                    reason: "cRectangle requires centerM".into(),
                })?;
                let length = length_m.ok_or_else(|| FieldError::InvalidShape {
                    context: context.into(),
                    reason: "cRectangle requires lengthM (its size along x)".into(),
                })?;
                let width = width_m.ok_or_else(|| FieldError::InvalidShape {
                    context: context.into(),
                    reason: "cRectangle requires widthM (its size along y)".into(),
                })?;
                if !center[0].is_finite()
                    || !center[1].is_finite()
                    || !length.is_finite()
                    || !width.is_finite()
                {
                    return Err(FieldError::InvalidShape {
                        context: context.into(),
                        reason: "cRectangle centerM, lengthM and widthM must be finite".into(),
                    });
                }
                if length <= 0.0 || width <= 0.0 {
                    return Err(FieldError::InvalidShape {
                        context: context.into(),
                        reason: "cRectangle lengthM and widthM must be greater than zero".into(),
                    });
                }
                (
                    [center[0] - length / 2.0, center[1] - width / 2.0],
                    [center[0] + length / 2.0, center[1] + width / 2.0],
                )
            } else {
                if length_m.is_some() || width_m.is_some() {
                    return Err(FieldError::InvalidShape {
                        context: context.into(),
                        reason: "rectangle is placed by minM and maxM; lengthM and widthM \
                                 belong to a cRectangle"
                            .into(),
                    });
                }
                only(&["minM", "maxM"])?;
                let min = min_m.ok_or_else(|| FieldError::InvalidShape {
                    context: context.into(),
                    reason: "rectangle requires minM".into(),
                })?;
                let max = max_m.ok_or_else(|| FieldError::InvalidShape {
                    context: context.into(),
                    reason: "rectangle requires maxM".into(),
                })?;
                (min, max)
            };
            // finite check first: every bounds comparison below (>=) is false for
            // NaN, so a NaN corner would slip through into a degenerate Shape and
            // make the obstacle invisible to point-in-shape / line-of-sight.
            if !min.iter().chain(max.iter()).all(|v| v.is_finite()) {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "rectangle minM/maxM must be finite".into(),
                });
            }
            if min[0] >= max[0] || min[1] >= max[1] {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "rectangle minM must be strictly less than maxM on both axes".into(),
                });
            }
            // a turned rectangle is not axis-aligned, so it becomes the polygon
            // it is. Everything downstream handles polygons, and
            // `Shape::Rectangle` carries no angle.
            let turn = rotation_deg.unwrap_or(0.0);
            if !turn.is_finite() {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "rectangle rotationDeg must be finite".into(),
                });
            }
            if turn == 0.0 {
                return Ok(Shape::Rectangle {
                    min: Point2d::new(min[0], min[1]),
                    max: Point2d::new(max[0], max[1]),
                });
            }
            let corners = [
                Point2d::new(min[0], min[1]),
                Point2d::new(max[0], min[1]),
                Point2d::new(max[0], max[1]),
                Point2d::new(min[0], max[1]),
            ];
            let pivot = Point2d::new((min[0] + max[0]) / 2.0, (min[1] + max[1]) / 2.0);
            Ok(Shape::Polygon {
                vertices: rotate_about(&corners, pivot, turn),
            })
        }
        "polygon" => {
            // two ways to author the same outline. `sides` sizes a regular
            // polygon from the circle its edges are tangent to; `verticesM`
            // spells out any outline at all.
            if sides.is_some() && vertices_m.is_some() {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "polygon takes either sides (a regular polygon) or verticesM (an \
                             explicit outline), not both"
                        .into(),
                });
            }
            if let Some(sides) = sides {
                only(&["sides", "centerM", "diameterM"])?;
                return regular_polygon(sides, center_m, diameter_m, rotation_deg, context);
            }
            only(&["verticesM"])?;
            let verts = vertices_m.ok_or_else(|| FieldError::InvalidShape {
                context: context.into(),
                reason: "polygon requires verticesM, or sides with centerM and diameterM".into(),
            })?;
            if verts.len() < 3 {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "polygon requires at least 3 vertices".into(),
                });
            }
            // an upper bound as well as a lower one. Planning cost is linear in
            // the vertex count: `visibility_graph`'s `planning_outline` plans
            // against a bumper-scale outline, so a convex ring costs 0.11 ms per
            // plan at 256 vertices and 0.34 ms at 1600 on x86.
            //
            // `is_simple_polygon` below is quadratic, and it is what sets this
            // bound: parsing a ring costs 0.29 ms at 256 vertices, 1.7 ms at
            // 1024, 13.7 ms at 4096 and 45.8 ms at 8192. That cost is paid once
            // per pack load rather than per tick, which affords a much higher cap
            // than a per-plan cost would. 1024 keeps the whole load under 2 ms on
            // x86 (under 10 ms on a RIO, against a boot that already spends a
            // second elsewhere) and the per-plan share under 0.2 ms. The `sides`
            // path next door bounds itself to 3..=64; an explicit outline is
            // allowed to be more detailed than a regular polygon, and the largest
            // outline in any shipped pack has 6 vertices.
            if verts.len() > MAX_POLYGON_VERTICES {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: format!(
                        "polygon has {} vertices; at most {} are allowed (validating an outline \
                         costs the square of its vertex count, so a larger one would slow \
                         every pack load)",
                        verts.len(),
                        MAX_POLYGON_VERTICES
                    ),
                });
            }
            if !verts.iter().flatten().all(|v| v.is_finite()) {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "polygon vertices must be finite".into(),
                });
            }
            let pts: Vec<Point2d> = verts
                .into_iter()
                .map(|v| Point2d::new(v[0], v[1]))
                .collect();
            // reject outlines without a well-defined interior: a bow-tie's
            // overlap region reads as outside to the even-odd containment
            // test, and a repeated-vertex, collinear or self-touching outline
            // yields corner nodes on the obstacle itself, so the planner would
            // route through either.
            if !is_simple_polygon(&pts) {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "polygon outline must be simple: distinct vertices, non-zero area, \
                             and no two non-adjacent edges crossing or touching"
                        .into(),
                });
            }
            let turn = rotation_deg.unwrap_or(0.0);
            if !turn.is_finite() {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "polygon rotationDeg must be finite".into(),
                });
            }
            if turn == 0.0 {
                return Ok(Shape::Polygon { vertices: pts });
            }
            // Turning cannot make a simple outline self-intersect, so the check
            // above still holds for the result.
            let pivot = extent_center(&pts);
            Ok(Shape::Polygon {
                vertices: rotate_about(&pts, pivot, turn),
            })
        }
        "circle" => {
            // zero is allowed so a pack can carry the key uniformly; anything
            // else means the author expected a turn they will not get.
            if rotation_deg.is_some_and(|d| d != 0.0) {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "a circle looks the same at every angle, so rotationDeg does nothing \
                             here; remove it or use a polygon"
                        .into(),
                });
            }
            only(&["centerM", "radiusM"])?;
            let center = center_m.ok_or_else(|| FieldError::InvalidShape {
                context: context.into(),
                reason: "circle requires centerM".into(),
            })?;
            let radius = radius_m.ok_or_else(|| FieldError::InvalidShape {
                context: context.into(),
                reason: "circle requires radiusM".into(),
            })?;
            if !center[0].is_finite() || !center[1].is_finite() {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "circle centerM must be finite".into(),
                });
            }
            // `radius <= 0.0` is false for NaN, so check finiteness explicitly.
            if !radius.is_finite() || radius <= 0.0 {
                return Err(FieldError::InvalidShape {
                    context: context.into(),
                    reason: "circle radiusM must be finite and positive".into(),
                });
            }
            Ok(Shape::Circle {
                center: Point2d::new(center[0], center[1]),
                radius_m: radius,
            })
        }
        other => Err(FieldError::InvalidShape {
            context: context.into(),
            reason: format!("unknown shape type \"{}\"", other),
        }),
    }
}

impl GamePack {
    /// bounds for this pack's origin convention. `fieldCenter` spans negative
    /// and positive coordinates; field fences must use these bounds instead
    /// of assuming the origin is a corner.
    pub fn coordinate_bounds(&self) -> (Point2d, Point2d) {
        field_bounds(self.length_m, self.width_m, self.origin)
    }
}

/// return the valid coordinate bounds for a given origin and field dimensions.
/// Shapes and poses must lie within these bounds.
fn field_bounds(length_m: f64, width_m: f64, origin: FieldOrigin) -> (Point2d, Point2d) {
    match origin {
        FieldOrigin::AlwaysBlue => (Point2d::new(0.0, 0.0), Point2d::new(length_m, width_m)),
        FieldOrigin::FieldCenter => (
            Point2d::new(-length_m * 0.5, -width_m * 0.5),
            Point2d::new(length_m * 0.5, width_m * 0.5),
        ),
    }
}

fn check_shape_in_bounds(
    shape: &Shape,
    length_m: f64,
    width_m: f64,
    id: &str,
    origin: FieldOrigin,
) -> Result<(), FieldError> {
    let (aabb_min, aabb_max) = shape_aabb(shape);
    let (field_min, field_max) = field_bounds(length_m, width_m, origin);
    if !aabb_min.x_m.is_finite()
        || !aabb_min.y_m.is_finite()
        || !aabb_max.x_m.is_finite()
        || !aabb_max.y_m.is_finite()
    {
        return Err(FieldError::InvalidShape {
            context: id.into(),
            reason: "shape bounds must be finite".into(),
        });
    }
    if aabb_min.x_m < field_min.x_m
        || aabb_min.y_m < field_min.y_m
        || aabb_max.x_m > field_max.x_m
        || aabb_max.y_m > field_max.y_m
    {
        return Err(FieldError::ShapeOutOfBounds {
            id: id.into(),
            aabb_min,
            aabb_max,
            field_min,
            field_max,
        });
    }
    Ok(())
}

fn validate_field_center(
    fc: Point2d,
    length_m: f64,
    width_m: f64,
    label: &str,
) -> Result<(), FieldError> {
    if !fc.x_m.is_finite()
        || !fc.y_m.is_finite()
        || fc.x_m < 0.0
        || fc.x_m > length_m
        || fc.y_m < 0.0
        || fc.y_m > width_m
    {
        return Err(FieldError::InvalidField(format!(
            "{label} must be finite and lie within the field"
        )));
    }
    Ok(())
}

// 4. Query methods

impl GamePack {
    /// all obstacles *belonging to* a specific alliance (including neutral).
    ///
    /// an ownership filter, not the planner's geometry: planning
    /// (`obstacles_for_planning`, `planning_sets`) and `point_in_obstacle`
    /// use the always-active set per §5.1, since physical structures block
    /// both alliances.
    pub fn obstacles_for(&self, alliance: Alliance) -> impl Iterator<Item = &Obstacle> {
        self.obstacles
            .iter()
            .filter(move |o| o.alliance == alliance || o.alliance == Alliance::Neutral)
    }

    /// is a point inside any obstacle? Exposed through the C ABI for
    /// host-side checks.
    ///
    /// per §5.1 physical structures are always active for both alliances, so
    /// this checks the same always-active obstacle set the planner routes
    /// around (`obstacles_for_planning` / `planning_sets`); `alliance` is
    /// accepted for API stability and does not filter, which keeps this answer
    /// and planning's in agreement for the same pack. Terrain is not included:
    /// whether terrain blocks is a per-segment crossing decision, not a point
    /// fact.
    ///
    /// uses simple point-in-shape tests, with no spatial index.
    pub fn point_in_obstacle(&self, point: Point2d, alliance: Alliance) -> bool {
        let _ = alliance;
        self.obstacles
            .iter()
            .any(|obs| point_in_shape(point, &obs.shape))
    }

    /// is a point inside a named zone? Returns false if the zone doesn't exist.
    /// On a symmetric pack a blue zone has a derived red copy under the same
    /// id, and a point inside either copy is inside the zone.
    pub fn point_in_zone(&self, point: Point2d, zone_id: &str) -> bool {
        self.zones
            .iter()
            .any(|z| z.id == zone_id && point_in_shape(point, &z.shape))
    }

    /// the geometric center of a named zone. For circles, this is the
    /// circle's center. For rectangles and polygons, it's the midpoint of
    /// the axis-aligned bounding box.
    ///
    /// used by the AimAtZone heading mode, the robot aims at this point.
    /// for non-circle zones the AABB midpoint is a good-enough "where to
    /// aim"; teams that need a specific point should use `aimAtPoint` with
    /// a hand-coded coordinate.
    ///
    /// returns None if the zone doesn't exist.
    pub fn zone_center(&self, zone_id: &str) -> Option<Point2d> {
        let zone = self.zones.iter().find(|z| z.id == zone_id)?;
        Some(match &zone.shape {
            Shape::Circle { center, .. } => *center,
            other => {
                let (min, max) = shape_aabb(other);
                Point2d::new((min.x_m + max.x_m) * 0.5, (min.y_m + max.y_m) * 0.5)
            }
        })
    }

    /// axis-aligned bounding box of a named element, an obstacle, a zone, or
    /// an avoid zone, looked up by id. Returns `(min, max)`, or `None` if no
    /// element has that id. Used by the Composer `stayWithin` API to resolve a
    /// named element to geometry.
    pub fn element_bounds(&self, id: &str) -> Option<(Point2d, Point2d)> {
        if let Some(o) = self.obstacles.iter().find(|o| o.id == id) {
            return Some(shape_aabb(&o.shape));
        }
        if let Some(t) = self.terrain.iter().find(|t| t.obstacle.id == id) {
            return Some(shape_aabb(&t.obstacle.shape));
        }
        if let Some(z) = self.zones.iter().find(|z| z.id == id) {
            return Some(shape_aabb(&z.shape));
        }
        if let Some(a) = self.avoid_zones.iter().find(|a| a.obstacle.id == id) {
            return Some(shape_aabb(&a.obstacle.shape));
        }
        None
    }

    /// which bucket of the pack answers to `id`, or `None` if nothing does.
    ///
    /// same lookup order as `element_bounds`, so an ambiguous id resolves to
    /// the same bucket. Composer diagnostics name the bucket: `entered("hub")`
    /// on a pack whose `hub` is an `[[obstacles]]` entry never fires, since
    /// zone containment searches `[[regions]]` only.
    pub fn element_kind(&self, id: &str) -> Option<ElementKind> {
        if self.obstacles.iter().any(|o| o.id == id) {
            return Some(ElementKind::Obstacle);
        }
        if self.terrain.iter().any(|t| t.obstacle.id == id) {
            return Some(ElementKind::Terrain);
        }
        if self.zones.iter().any(|z| z.id == id) {
            return Some(ElementKind::Region);
        }
        if self.avoid_zones.iter().any(|a| a.obstacle.id == id) {
            return Some(ElementKind::AvoidZone);
        }
        None
    }

    /// Center of the field, used by the mirror math.
    pub fn field_center(&self) -> Point2d {
        self.mirroring.field_center_m
    }

    /// the pack's declared field symmetry (v2 `field.symmetry`; v1 packs are
    /// `Rotational`). Runtime alliance-mirroring must dispatch on this; see
    /// [`GamePack::mirror_point`] / [`GamePack::mirror_pose`].
    pub fn symmetry(&self) -> SymmetryKind {
        self.symmetry
    }

    /// the [`PackSource`] of the text this pack was parsed from.
    pub(crate) fn source_id(&self) -> u64 {
        self.source.0
    }

    fn parsed_from(mut self, toml_str: &str) -> Self {
        self.source = PackSource::of(toml_str);
        self
    }

    /// Alliance-mirror a point using this pack's declared symmetry, the
    /// runtime twin of the load-time derivation (`mirror_shape`), so a
    /// mirrored pose lands on the same geometry as the derived red elements.
    ///
    /// - `Rotational`: `x' = 2 * cx - x`, `y' = 2 * cy - y` (centerRotate; same
    ///   as the free [`mirror_point`]).
    /// - `Mirror`: `x' = 2 * cx - x`, `y' = y` (reflection across the vertical
    ///   center line; matches `mirror_point_sym`'s Mirror arm).
    /// - `None`: an asymmetric field admits no principled flip, so this falls
    ///   back to centerRotate.
    pub fn mirror_point(&self, p: Point2d) -> Point2d {
        mirror_point_for(p, self.mirroring.field_center_m, self.symmetry)
    }

    /// Alliance-mirror a pose using this pack's declared symmetry.
    /// position transforms like [`GamePack::mirror_point`]; heading:
    ///
    /// - `Rotational` / `None`: `theta' = theta + pi` (wrapped), exactly the free
    ///   [`mirror_pose`].
    /// - `Mirror`: `theta' = pi - theta` (wrapped), a direction
    ///   `(cos theta, sin theta)` reflected across a vertical line becomes
    ///   `(-cos theta, sin theta)`, whose angle is `pi - theta`.
    ///
    /// non-finite heading input stays safe: `Pose2d::new` wraps via
    /// `wrap_pi`, which coerces NaN to `0.0`.
    pub fn mirror_pose(&self, p: Pose2d) -> Pose2d {
        mirror_pose_for(p, self.mirroring.field_center_m, self.symmetry)
    }

    /// all avoid zones. Avoid zones are not alliance-filtered; they apply to
    /// all robots equally. The `alliance` parameter is accepted for API
    /// compatibility but is not used.
    pub fn avoid_zones_for(&self, _alliance: Alliance) -> impl Iterator<Item = &AvoidZone> {
        self.avoid_zones.iter()
    }

    /// index of the first avoid zone with the given id, or `None` if not
    /// found. The returned index is the bit position used in the avoid mask.
    /// On a symmetric pack the derived red copy shares the id at a later
    /// index; a mask that must switch the whole zone uses
    /// `avoid_zone_mask_by_id`.
    pub fn avoid_zone_index_by_id(&self, id: &str) -> Option<usize> {
        self.avoid_zones.iter().position(|z| z.obstacle.id == id)
    }

    /// avoid-mask bits of every avoid zone with the given id: the authored
    /// zone and, on a symmetric pack, its derived copy on the other alliance
    /// half. 0 when no avoid zone has the id. OR the result into a mask to
    /// enable the zone, AND its complement to disable it.
    pub fn avoid_zone_mask_by_id(&self, id: &str) -> u64 {
        self.avoid_zones
            .iter()
            .enumerate()
            .take(64)
            .filter(|(_, z)| z.obstacle.id == id)
            .fold(0u64, |mask, (i, _)| mask | (1u64 << i))
    }

    /// index of the first terrain with the given id, or `None`. The bit
    /// position used in the crossing-policy override masks. Returns only the
    /// first match, on a mirrored/rotational pack a given id can resolve to
    /// multiple terrain entries (one per alliance copy) at different indices.
    /// callers that need every copy sharing an id (e.g. resolving `.cross(id)`
    /// to a `cross_mask` that must free all alliance copies) must use
    /// `terrain_indices_by_id` instead.
    pub fn terrain_index_by_id(&self, id: &str) -> Option<usize> {
        self.terrain.iter().position(|t| t.obstacle.id == id)
    }

    /// every terrain index whose id matches `id` (e.g. both alliance copies
    /// derived from a mirrored/rotational pack). Empty if no terrain has this
    /// id. Unlike `terrain_index_by_id` (first match only), this is the
    /// correct resolver for masks that must cover every copy sharing an id.
    pub fn terrain_indices_by_id(&self, id: &str) -> Vec<usize> {
        self.terrain
            .iter()
            .enumerate()
            .filter(|(_, t)| t.obstacle.id == id)
            .map(|(i, _)| i)
            .collect()
    }

    /// bitmask with a 1-bit for every avoid zone that is enabled by default.
    /// bit i corresponds to `self.avoid_zones[i]`. Pass to `obstacles_for_planning`
    /// as the starting mask, then clear bits to disable specific zones.
    pub fn default_avoid_mask(&self) -> u64 {
        self.avoid_zones
            .iter()
            .enumerate()
            .fold(0u64, |mask, (i, z)| {
                if i < 64 && z.enabled_by_default {
                    mask | (1u64 << i)
                } else {
                    mask
                }
            })
    }

    /// obstacles for pathfinding: physical obstacles always included, plus
    /// avoid zones whose bit is set in `avoid_mask`. Bit i of `avoid_mask`
    /// enables `self.avoid_zones[i]`.
    ///
    /// used by the visibility graph and path smoother. `obstacles_for` covers
    /// the cases that need physical blockage alone (e.g. `point_in_obstacle`).
    pub fn obstacles_for_planning<'a>(
        &'a self,
        alliance: Alliance,
        avoid_mask: u64,
    ) -> impl Iterator<Item = &'a Obstacle> + 'a {
        // §5.1: both alliances avoid all physical structures. `alliance` stays
        // in the signature for API stability. Terrain is hard here; per-segment
        // crossing uses `planning_sets` (cross_mask) and `find_path`.
        let _ = alliance;
        let phys = self.obstacles.iter();
        let terrain = self.terrain.iter().map(|t| &t.obstacle);
        // avoid zones are not alliance-filtered, all zones apply to all robots.
        let avoids = self
            .avoid_zones
            .iter()
            .enumerate()
            .filter(move |(i, _z)| *i < 64 && avoid_mask & (1u64 << *i) != 0)
            .map(|(_, z)| &z.obstacle);
        phys.chain(terrain).chain(avoids)
    }

    /// planning geometry split by a per-segment terrain **cross mask**: the
    /// **hard** obstacles (physical obstacles + active avoid zones + terrain the
    /// segment does *not* cross, all routed around) and the **crossable
    /// terrain** the segment opted into via `.cross(id)`.
    ///
    /// `cross_mask` bit `i` (matching `self.terrain[i]`) marks terrain `i` as
    /// crossable: it's omitted from the hard set (so the planner may route
    /// straight through it as free space) and returned in the second vec so the
    /// caller can apply an optional speed cap over its shape. Terrain without its
    /// bit set is a hard obstacle, routed around, so a segment crosses only the
    /// terrain it named. Per §5.1 physical structures are always active for both
    /// alliances, `alliance` is accepted for API stability but doesn't filter.
    pub fn planning_sets(
        &self,
        alliance: Alliance,
        avoid_mask: u64,
        cross_mask: u64,
    ) -> (Vec<&Obstacle>, Vec<&Terrain>) {
        let _ = alliance;
        let mut hard: Vec<&Obstacle> = self.obstacles.iter().collect();
        for (i, z) in self.avoid_zones.iter().enumerate() {
            if i < 64 && avoid_mask & (1u64 << i) != 0 {
                hard.push(&z.obstacle);
            }
        }
        let mut crossable: Vec<&Terrain> = Vec::new();
        for (i, t) in self.terrain.iter().enumerate() {
            if i < 64 && cross_mask & (1u64 << i) != 0 {
                crossable.push(t);
            } else {
                hard.push(&t.obstacle);
            }
        }
        (hard, crossable)
    }
}

// 5. Error type

#[derive(Debug, Error, PartialEq)]
pub enum FieldError {
    #[error("TOML parse error: {0}")]
    TomlParse(String),

    #[error("unsupported game pack schema version {pack} (this build supports {supported})")]
    UnsupportedSchema { pack: u32, supported: u32 },

    #[error("invalid field spec: {0}")]
    InvalidField(String),

    #[error("duplicate {namespace} id: {id}")]
    DuplicateId { namespace: &'static str, id: String },

    #[error("invalid shape for {context}: {reason}")]
    InvalidShape { context: String, reason: String },

    #[error(
        "shape '{id}' extends outside field bounds \
         (valid x=[{:.3},{:.3}] y=[{:.3},{:.3}]; \
          shape aabb min=({:.3},{:.3}), max=({:.3},{:.3}))",
        field_min.x_m, field_max.x_m, field_min.y_m, field_max.y_m,
        aabb_min.x_m, aabb_min.y_m, aabb_max.x_m, aabb_max.y_m
    )]
    ShapeOutOfBounds {
        id: String,
        aabb_min: Point2d,
        aabb_max: Point2d,
        /// minimum valid field coordinate for the pack's origin.
        field_min: Point2d,
        /// maximum valid field coordinate for the pack's origin.
        field_max: Point2d,
    },

    #[error("{context}: pose ({:.3}, {:.3}, {:.3}) is outside field bounds", pose.x_m, pose.y_m, pose.theta_rad)]
    PoseOutOfBounds { context: String, pose: Pose2d },
}

// Helpers

/// wrap an angle to [-pi, pi]. Applied wherever a raw angle arrives from an
/// untrusted source.
#[inline]
pub fn wrap_pi(angle_rad: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    // fast path, bit-exact: for |x| <= pi the reduction below is the identity
    // (`x % TAU == x` exactly when |x| < TAU, and neither correction branch
    // fires), so skip the libm fmod, the common case by far, and this sits
    // in every trajectory-sample interpolation. NaN fails both comparisons
    // and falls through to the non-finite guard.
    if (-PI..=PI).contains(&angle_rad) {
        return angle_rad;
    }
    // non-finite in -> 0 (a degenerate heading must not stall the control loop).
    if !angle_rad.is_finite() {
        return 0.0;
    }
    // Truncated `%` keeps the input's sign, giving the [-PI, PI] convention
    // (3 pi -> pi, -3 pi -> -pi); one correction folds in the tail. Between
    // one turn and two the remainder is the angle less one turn, which the
    // subtraction gives exactly (both lie within a factor of two of each
    // other), without the remainder's library call.
    let size = angle_rad.abs();
    let a = if size > TAU && size < 2.0 * TAU {
        angle_rad - TAU.copysign(angle_rad)
    } else {
        angle_rad % TAU // |a| < TAU, sign matches input
    };
    if a > PI {
        a - TAU
    } else if a < -PI {
        a + TAU
    } else {
        a
    }
}

/// axis-aligned bounding box of a shape. Used for quick bounds checks.
pub(crate) fn shape_aabb(shape: &Shape) -> (Point2d, Point2d) {
    match shape {
        Shape::Rectangle { min, max } => (*min, *max),
        Shape::Polygon { vertices } => {
            let (mut min_x, mut min_y) = (f64::INFINITY, f64::INFINITY);
            let (mut max_x, mut max_y) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
            for v in vertices {
                if v.x_m < min_x {
                    min_x = v.x_m;
                }
                if v.y_m < min_y {
                    min_y = v.y_m;
                }
                if v.x_m > max_x {
                    max_x = v.x_m;
                }
                if v.y_m > max_y {
                    max_y = v.y_m;
                }
            }
            (Point2d::new(min_x, min_y), Point2d::new(max_x, max_y))
        }
        Shape::Circle { center, radius_m } => (
            Point2d::new(center.x_m - radius_m, center.y_m - radius_m),
            Point2d::new(center.x_m + radius_m, center.y_m + radius_m),
        ),
    }
}

/// True if the closed polygon is a simple outline with an interior: no two
/// non-adjacent edges meet (crossing, touching at a vertex, or overlapping
/// collinearly), no vertex repeats, and the enclosed area is not zero.
///
/// anything short of that has no well-defined inside for the even-odd
/// containment test, and the planner is built on that test: a degenerate
/// outline (a point repeated three times, a collinear run, a pinched
/// figure-eight) parses into corner nodes that sit ON the obstacle and edges
/// that pass through it unrefused. Allocation-free and O(n^2) in the vertex
/// count, which is what bounds `MAX_POLYGON_VERTICES`.
pub(crate) fn is_simple_polygon(v: &[Point2d]) -> bool {
    let n = v.len();
    if n < 3 {
        return false;
    }
    let coincident = |a: Point2d, b: Point2d| {
        (a.x_m - b.x_m).abs() < COINCIDENT_VERTEX_M && (a.y_m - b.y_m).abs() < COINCIDENT_VERTEX_M
    };
    // no vertex may repeat anywhere in the ring: consecutive repeats make a
    // zero-length edge, and a non-consecutive repeat pinches the outline into
    // two lobes that share a point (the shared-endpoint rule in
    // `segments_intersect` would let that pair of edges through below).
    for i in 0..n {
        for j in (i + 1)..n {
            if coincident(v[i], v[j]) {
                return false;
            }
        }
    }
    // Shoelace area. Zero means every vertex is collinear (or the outline
    // winds back over itself exactly), which has no interior.
    let mut twice_area = 0.0;
    for i in 0..n {
        let (a, b) = (v[i], v[(i + 1) % n]);
        twice_area += a.x_m * b.y_m - b.x_m * a.y_m;
    }
    if twice_area.abs() < 2.0 * MIN_POLYGON_AREA_M2 {
        return false;
    }
    if n < 4 {
        // three distinct vertices with area: a triangle cannot self-touch.
        return true;
    }
    for i in 0..n {
        let (a1, a2) = (v[i], v[(i + 1) % n]);
        for j in (i + 1)..n {
            // skip edges that share a vertex (adjacent, incl. the wrap-around pair)
            if (i + 1) % n == j || (j + 1) % n == i {
                continue;
            }
            let (b1, b2) = (v[j], v[(j + 1) % n]);
            // any contact between non-adjacent edges is a defect: a proper
            // crossing (bow-tie), a vertex resting on another edge (T-touch),
            // or a collinear overlap. The vertices are already known to be
            // distinct, so the shared-endpoint exemption inside
            // `segments_intersect` cannot fire here.
            if crate::geometry::segments_intersect(a1, a2, b1, b2) {
                return false;
            }
        }
    }
    true
}

/// two polygon vertices closer than this (m) are the same vertex.
const COINCIDENT_VERTEX_M: f64 = 1e-9;

/// a polygon enclosing less than this (m^2) has no interior worth planning
/// around; a collinear outline lands here.
const MIN_POLYGON_AREA_M2: f64 = 1e-9;

// 6. Tests

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    /// a minimal valid v1 pack for tests.
    fn minimal_toml() -> &'static str {
        r#"
[meta]
name = "Test Game"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [8.0, 4.0]

[mirroring.naming]
allianceSwaps = [{ from = "Blue", to = "Red" }]
symmetrySwaps = [{ from = "Left", to = "Right" }]
"#
    }

    #[test]
    fn parse_minimal_pack() {
        let pack = parse_game_pack(minimal_toml()).unwrap();
        assert_eq!(pack.meta.name, "Test Game");
        assert_eq!(pack.meta.year, 2026);
        assert_relative_eq!(pack.length_m, 16.0);
        assert_relative_eq!(pack.width_m, 8.0);
        assert!(pack.obstacles.is_empty());
        assert_eq!(pack.origin, FieldOrigin::AlwaysBlue);
        assert_eq!(pack.field_center(), Point2d::new(8.0, 4.0));
    }

    fn chamfered_footprint() -> Vec<Point2d> {
        vec![
            Point2d::new(-1.0, -0.7),
            Point2d::new(-0.7, -1.0),
            Point2d::new(0.7, -1.0),
            Point2d::new(1.0, -0.7),
            Point2d::new(1.0, 0.7),
            Point2d::new(0.7, 1.0),
            Point2d::new(-0.7, 1.0),
            Point2d::new(-1.0, 0.7),
        ]
    }

    #[test]
    fn circumradius_matches_effective_vertices_in_exact_bits() {
        let extensions = [
            RobotExtension::none(),
            RobotExtension {
                front_m: -0.0,
                back_m: 0.0,
                left_m: -0.0,
                right_m: 0.0,
            },
            RobotExtension {
                front_m: 0.4,
                ..RobotExtension::none()
            },
            RobotExtension {
                front_m: 0.18,
                back_m: 0.07,
                left_m: 0.12,
                right_m: 0.04,
            },
        ];
        let outlines = [
            chamfered_footprint(),
            vec![
                Point2d::new(-0.3, -0.25),
                Point2d::new(0.3, -0.25),
                Point2d::new(0.3, 0.25),
                Point2d::new(-0.3, 0.25),
            ],
            vec![
                Point2d::new(0.0, -0.0),
                Point2d::new(0.7, 0.02),
                Point2d::new(0.1, 0.09),
                Point2d::new(-0.07, 0.42),
            ],
            vec![
                Point2d::new(-1e-200, -1e-200),
                Point2d::new(1e-200, -1e-200),
                Point2d::new(1e-200, 1e-200),
            ],
            vec![
                Point2d::new(-1e200, -1e200),
                Point2d::new(1e200, -1e200),
                Point2d::new(1e200, 1e200),
            ],
        ];
        for vertices in outlines {
            for extension in extensions {
                let footprint = RobotFootprint::new(vertices.clone(), extension).unwrap();
                let expected = footprint
                    .effective_vertices()
                    .iter()
                    .map(|point| (point.x_m * point.x_m + point.y_m * point.y_m).sqrt())
                    .fold(0.0, f64::max);
                assert_eq!(
                    footprint.circumradius_m().to_bits(),
                    expected.to_bits(),
                    "vertices={vertices:?}, extension={extension:?}"
                );
            }
        }
    }

    #[test]
    fn front_extension_appends_to_front_face_only() {
        let fp = RobotFootprint::new(
            chamfered_footprint(),
            RobotExtension {
                front_m: 0.4,
                back_m: 0.0,
                left_m: 0.0,
                right_m: 0.0,
            },
        )
        .unwrap();
        let effective = fp.effective_vertices();
        assert!(effective.iter().any(|p| (p.x_m - 1.4).abs() < 1e-9));
        assert!(effective.iter().all(|p| p.y_m <= 1.0 + 1e-9));
        assert!(effective.iter().all(|p| p.y_m >= -1.0 - 1e-9));

        let front_y: Vec<f64> = effective
            .iter()
            .filter(|p| (p.x_m - 1.4).abs() < 1e-9)
            .map(|p| p.y_m)
            .collect();
        assert!(front_y.iter().all(|y| y.abs() <= 0.7 + 1e-9));
    }

    #[test]
    fn left_extension_appends_to_left_face_only() {
        let fp = RobotFootprint::new(
            chamfered_footprint(),
            RobotExtension {
                front_m: 0.0,
                back_m: 0.0,
                left_m: 0.25,
                right_m: 0.0,
            },
        )
        .unwrap();
        let effective = fp.effective_vertices();
        assert!(effective.iter().any(|p| (p.y_m - 1.25).abs() < 1e-9));
        assert!(effective.iter().all(|p| p.x_m <= 1.0 + 1e-9));
        assert!(effective.iter().all(|p| p.x_m >= -1.0 - 1e-9));

        let left_x: Vec<f64> = effective
            .iter()
            .filter(|p| (p.y_m - 1.25).abs() < 1e-9)
            .map(|p| p.x_m)
            .collect();
        assert!(left_x.iter().all(|x| x.abs() <= 0.7 + 1e-9));
    }

    /// JSON is one more constructor, and it holds the same rules as `new`: a
    /// footprint with fewer than three vertices deserializes into an error,
    /// never into a value the planner would sweep as a zero-clearance outline.
    #[test]
    fn footprint_json_holds_the_constructor_rules() {
        let ext = r#"{"front_m":0.0,"back_m":0.0,"left_m":0.0,"right_m":0.0}"#;
        for vertices in [
            "[]",
            r#"[{"x_m":0.0,"y_m":0.0}]"#,
            r#"[{"x_m":0.0,"y_m":0.0},{"x_m":1.0,"y_m":0.0}]"#,
        ] {
            let json = format!(r#"{{"vertices":{vertices},"extension":{ext}}}"#);
            let err = serde_json::from_str::<RobotFootprint>(&json).unwrap_err();
            assert!(
                err.to_string().contains("at least 3 finite vertices"),
                "{vertices}: {err}"
            );
        }
        // a negative extension is refused the same way.
        let json = r#"{"vertices":[{"x_m":-0.4,"y_m":-0.4},{"x_m":0.4,"y_m":-0.4},{"x_m":0.4,"y_m":0.4},{"x_m":-0.4,"y_m":0.4}],"extension":{"front_m":-0.1,"back_m":0.0,"left_m":0.0,"right_m":0.0}}"#;
        assert!(serde_json::from_str::<RobotFootprint>(json).is_err());
        // a valid footprint round-trips unchanged.
        let fp = RobotFootprint::new(chamfered_footprint(), RobotExtension::none()).unwrap();
        let back: RobotFootprint =
            serde_json::from_str(&serde_json::to_string(&fp).unwrap()).unwrap();
        assert_eq!(back, fp);
    }

    #[test]
    fn reject_wrong_public_version() {
        let toml = v2_toml().replace("version = 1", "version = 99");
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::UnsupportedSchema { .. }));
    }

    #[test]
    fn reject_wrong_legacy_version() {
        // the legacy `schemaVersion` arm applies the same gate, with the same
        // error shape, as the public `version` arm above.
        let toml = minimal_toml().replace("schemaVersion = 1", "schemaVersion = 99");
        let err = parse_game_pack(&toml).unwrap_err();
        match err {
            FieldError::UnsupportedSchema { pack, supported } => {
                assert_eq!(pack, 99);
                assert_eq!(supported, SUPPORTED_SCHEMA_VERSION);
            }
            other => panic!("expected FieldError::UnsupportedSchema, got {other:?}"),
        }
    }

    #[test]
    fn pack_rejects_unknown_meta_key() {
        // a typo'd/unknown key inside [meta] must be a load-time parse error,
        // not silently dropped. RawMeta is hit at the VersionProbe step before
        // either schema-specific parse, so this single v1-based test proves
        // the hardening guards both schema paths.
        let toml = minimal_toml().replace(
            "tempoVersion = \"^1.0\"",
            "tempoVersion = \"^1.0\"\ntempoVerson = \"x\"",
        );
        let err = parse_game_pack(&toml).unwrap_err();
        match err {
            FieldError::TomlParse(msg) => {
                assert!(msg.contains("unknown field"), "got: {msg}");
            }
            other => panic!("expected FieldError::TomlParse, got {other:?}"),
        }
    }

    #[test]
    fn reject_unknown_origin() {
        let toml = minimal_toml().replace("origin = \"alwaysBlue\"", "origin = \"blueDS\"");
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::InvalidField(_)));
    }

    #[test]
    fn field_center_origin_is_accepted() {
        // fieldCenter packs: origin at (0,0), coordinates span negative to positive.
        let toml = r#"
[meta]
name = "Test 2027"
year = 2027
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.0
widthM = 8.0
origin = "fieldCenter"

[[field.obstacles]]
id = "hubBlue"
type = "rectangle"
minM = [-4.5, -1.0]
maxM = [-3.5, 1.0]
alliance = "blue"

[mirroring.alliance]
strategy = "centerRotate"

[mirroring.naming]
allianceSwaps = [{ from = "Blue", to = "Red" }]
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        assert_eq!(pack.origin, FieldOrigin::FieldCenter);
        // fieldCenter packs infer field_center_m as (0, 0)
        assert_eq!(pack.field_center(), Point2d::new(0.0, 0.0));
    }

    #[test]
    fn field_center_pack_fieldcenter_m_is_optional() {
        // fieldCenter packs don't require fieldCenterM in the TOML.
        let toml = r#"
[meta]
name = "Test 2027"
year = 2027
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.0
widthM = 8.0
origin = "fieldCenter"

[mirroring.alliance]
strategy = "centerRotate"

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        assert_eq!(pack.field_center(), Point2d::new(0.0, 0.0));
    }

    #[test]
    fn alwaysblue_pack_fieldcenter_m_defaults_to_geometric_center() {
        // alwaysBlue packs can omit fieldCenterM; it defaults to (L/2, W/2).
        let toml = r#"
[meta]
name = "Test 2026"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        assert_eq!(pack.field_center(), Point2d::new(8.0, 4.0));
    }

    #[test]
    fn field_center_pack_rejects_obstacle_out_of_bounds() {
        // in a fieldCenter pack, positive coords beyond +-L/2 are out of bounds.
        let toml = r#"
[meta]
name = "Test 2027"
year = 2027
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.0
widthM = 8.0
origin = "fieldCenter"

[[field.obstacles]]
id = "tooFar"
type = "rectangle"
minM = [0.0, 0.0]
maxM = [10.0, 4.0]
alliance = "neutral"

[mirroring.alliance]
strategy = "centerRotate"

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let err = parse_game_pack(toml).unwrap_err();
        assert!(matches!(err, FieldError::ShapeOutOfBounds { .. }));
    }

    #[test]
    fn reject_negative_field_dimensions() {
        let toml = minimal_toml().replace("lengthM = 16.0", "lengthM = -1.0");
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::InvalidField(_)));
    }

    #[test]
    fn reject_non_finite_field_dimensions() {
        // TOML has a bare `nan` float; `<= 0.0` is false for NaN, so without an
        // explicit finite guard a NaN dimension would parse and poison field_center
        // / mirroring with NaN coordinates.
        let toml = minimal_toml().replace("lengthM = 16.0", "lengthM = nan");
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::InvalidField(_)));
    }

    #[test]
    fn reject_non_finite_shape_coords() {
        // A NaN radius (or center/vertex) must be rejected: every bounds/shape
        // comparison is false for NaN, so it would otherwise build a degenerate
        // Shape that point_in_shape / line-of-sight treat as "never inside", i.e.
        // the obstacle silently vanishes and the planner routes through it.
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "pole"
type = "circle"
centerM = [5.0, 5.0]
radiusM = nan
alliance = "neutral"
"#,
        );
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::InvalidShape { .. }));
    }

    #[test]
    fn parses_rectangle_obstacle() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "hubBlue"
type = "rectangle"
minM = [3.5, 3.5]
maxM = [4.7, 4.7]
alliance = "blue"
"#,
        );
        let pack = parse_game_pack(&toml).unwrap();
        assert_eq!(pack.obstacles.len(), 1);
        assert_eq!(pack.obstacles[0].id, "hubBlue");
        assert_eq!(pack.obstacles[0].alliance, Alliance::Blue);
    }

    #[test]
    fn duplicate_obstacle_ids_rejected() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "hub"
type = "rectangle"
minM = [1.0, 1.0]
maxM = [2.0, 2.0]

[[field.obstacles]]
id = "hub"
type = "circle"
centerM = [5.0, 5.0]
radiusM = 0.5
"#,
        );
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(
            err,
            FieldError::DuplicateId {
                namespace: "obstacle",
                ..
            }
        ));
    }

    #[test]
    fn v1_rejects_misplaced_top_level_obstacles() {
        // v1 nests obstacles under `[field]`; a top-level `[[obstacles]]` table
        // (v2 syntax) is an unknown key on the v1 RawGamePack container and
        // must be a parse error, not a silently-empty obstacle list.
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[obstacles]]
id = "misplaced"
type = "rectangle"
minM = [1.0, 1.0]
maxM = [2.0, 2.0]
"#,
        );
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::TomlParse(_)));
    }

    #[test]
    fn v1_rejects_unknown_field_key() {
        // a typo'd/unknown key inside [field] (v1) must be a parse error, not
        // silently ignored.
        let toml = minimal_toml().replace(
            "origin = \"alwaysBlue\"",
            "origin = \"alwaysBlue\"\nobstaclez = []",
        );
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::TomlParse(_)));
    }

    #[test]
    fn v1_rejects_unknown_obstacle_key() {
        // a typo'd `alliance` key (allianse) must be a load-time parse error,
        // not a silent fall-through to default_alliance (Alliance::Neutral).
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "hubBlue"
type = "rectangle"
minM = [3.5, 3.5]
maxM = [4.7, 4.7]
allianse = "blue"
"#,
        );
        let err = parse_game_pack(&toml).unwrap_err();
        match err {
            FieldError::TomlParse(msg) => {
                assert!(msg.contains("unknown field"), "got: {msg}");
            }
            other => panic!("expected FieldError::TomlParse, got {other:?}"),
        }
    }

    #[test]
    fn v1_rejects_unknown_zone_key() {
        // same typo'd `alliance` key, this time on a zone.
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.zones]]
id = "blueAlliance"
type = "rectangle"
minM = [0.0, 0.0]
maxM = [4.0, 8.0]
allianse = "blue"
"#,
        );
        let err = parse_game_pack(&toml).unwrap_err();
        match err {
            FieldError::TomlParse(msg) => {
                assert!(msg.contains("unknown field"), "got: {msg}");
            }
            other => panic!("expected FieldError::TomlParse, got {other:?}"),
        }
    }

    #[test]
    fn v1_rejects_unknown_avoid_zone_key() {
        // a typo'd `enabled` key (enabld) must be a load-time parse error, not
        // a silent fall-through to default_enabled (true), which would
        // reverse the author's intent to disable the zone.
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.avoidZones]]
id = "keepOut"
type = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 1.0]
enabld = false
"#,
        );
        let err = parse_game_pack(&toml).unwrap_err();
        match err {
            FieldError::TomlParse(msg) => {
                assert!(msg.contains("unknown field"), "got: {msg}");
            }
            other => panic!("expected FieldError::TomlParse, got {other:?}"),
        }
    }

    #[test]
    fn obstacle_out_of_bounds_rejected() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "offField"
type = "rectangle"
minM = [15.0, 5.0]
maxM = [17.0, 7.0]
"#,
        );
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::ShapeOutOfBounds { .. }));
    }

    #[test]
    fn polygon_needs_three_vertices() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "tooSmall"
type = "polygon"
verticesM = [[1.0, 1.0], [2.0, 2.0]]
"#,
        );
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::InvalidShape { .. }));
    }

    #[test]
    fn point_in_rectangle_obstacle() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "hub"
type = "rectangle"
minM = [3.0, 3.0]
maxM = [5.0, 5.0]
"#,
        );
        let pack = parse_game_pack(&toml).unwrap();
        assert!(pack.point_in_obstacle(Point2d::new(4.0, 4.0), Alliance::Blue));
        assert!(!pack.point_in_obstacle(Point2d::new(6.0, 4.0), Alliance::Blue));
        assert!(!pack.point_in_obstacle(Point2d::new(2.0, 2.0), Alliance::Blue));
    }

    #[test]
    fn point_in_circle_obstacle() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "dot"
type = "circle"
centerM = [8.0, 4.0]
radiusM = 1.0
"#,
        );
        let pack = parse_game_pack(&toml).unwrap();
        assert!(pack.point_in_obstacle(Point2d::new(8.0, 4.0), Alliance::Neutral));
        assert!(pack.point_in_obstacle(Point2d::new(8.5, 4.0), Alliance::Neutral));
        assert!(!pack.point_in_obstacle(Point2d::new(10.0, 4.0), Alliance::Neutral));
    }

    #[test]
    fn point_in_polygon_concave() {
        // L-shaped polygon (concave), probed on both sides of the notch.
        let vertices = vec![
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(2.0, 1.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(1.0, 2.0),
            Point2d::new(0.0, 2.0),
        ];
        let shape = Shape::Polygon { vertices };
        // interior of the L
        assert!(point_in_shape(Point2d::new(0.5, 0.5), &shape));
        assert!(point_in_shape(Point2d::new(1.5, 0.5), &shape));
        assert!(point_in_shape(Point2d::new(0.5, 1.5), &shape));
        // inside the concavity, not part of the L
        assert!(!point_in_shape(Point2d::new(1.5, 1.5), &shape));
        // well outside
        assert!(!point_in_shape(Point2d::new(3.0, 3.0), &shape));
    }

    #[test]
    fn obstacles_for_keeps_own_and_neutral_entries() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.obstacles]]
id = "blueThing"
type = "rectangle"
minM = [1.0, 1.0]
maxM = [2.0, 2.0]
alliance = "blue"

[[field.obstacles]]
id = "redThing"
type = "rectangle"
minM = [14.0, 6.0]
maxM = [15.0, 7.0]
alliance = "red"

[[field.obstacles]]
id = "sharedThing"
type = "rectangle"
minM = [7.0, 3.0]
maxM = [9.0, 5.0]
alliance = "neutral"
"#,
        );
        let pack = parse_game_pack(&toml).unwrap();
        let blue_obs: Vec<_> = pack.obstacles_for(Alliance::Blue).collect();
        let red_obs: Vec<_> = pack.obstacles_for(Alliance::Red).collect();
        // Blue alliance sees blue-specific + shared (neutral), but not red-specific
        assert_eq!(blue_obs.len(), 2);
        assert!(blue_obs.iter().any(|o| o.id == "blueThing"));
        assert!(blue_obs.iter().any(|o| o.id == "sharedThing"));
        // Red alliance sees red + shared, but not blue
        assert_eq!(red_obs.len(), 2);
        assert!(red_obs.iter().any(|o| o.id == "redThing"));
        assert!(red_obs.iter().any(|o| o.id == "sharedThing"));
    }

    #[test]
    fn parse_rectangle_zone() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.zones]]
id = "blueAlliance"
type = "rectangle"
minM = [0.0, 0.0]
maxM = [4.0, 8.0]
"#,
        );
        let pack = parse_game_pack(&toml).unwrap();
        assert_eq!(pack.zones.len(), 1);
        assert_eq!(pack.zones[0].id, "blueAlliance");
        assert!(pack.point_in_zone(Point2d::new(2.0, 4.0), "blueAlliance"));
        assert!(!pack.point_in_zone(Point2d::new(6.0, 4.0), "blueAlliance"));
    }

    #[test]
    fn parse_circle_zone() {
        // circle zones parse like circle obstacles.
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.zones]]
id = "aimPoint"
type = "circle"
centerM = [8.0, 4.0]
radiusM = 2.0
"#,
        );
        let pack = parse_game_pack(&toml).unwrap();
        assert_eq!(pack.zones.len(), 1);
        assert!(pack.point_in_zone(Point2d::new(8.0, 4.0), "aimPoint"));
        assert!(pack.point_in_zone(Point2d::new(9.9, 4.0), "aimPoint"));
        assert!(!pack.point_in_zone(Point2d::new(10.5, 4.0), "aimPoint"));
    }

    #[test]
    fn zone_center_returns_geometric_center() {
        let mut toml = minimal_toml().to_string();
        toml.push_str(
            r#"
[[field.zones]]
id = "rectZone"
type = "rectangle"
minM = [2.0, 2.0]
maxM = [6.0, 4.0]

[[field.zones]]
id = "circleZone"
type = "circle"
centerM = [10.0, 5.0]
radiusM = 1.5
"#,
        );
        let pack = parse_game_pack(&toml).unwrap();

        // rectangle midpoint
        let rect_center = pack.zone_center("rectZone").unwrap();
        assert_relative_eq!(rect_center.x_m, 4.0);
        assert_relative_eq!(rect_center.y_m, 3.0);

        // circle center
        let circ_center = pack.zone_center("circleZone").unwrap();
        assert_relative_eq!(circ_center.x_m, 10.0);
        assert_relative_eq!(circ_center.y_m, 5.0);

        // Missing zone
        assert!(pack.zone_center("nonexistent").is_none());
    }

    #[test]
    fn wrap_pi_basic() {
        use std::f64::consts::PI;
        assert_relative_eq!(wrap_pi(0.0), 0.0);
        assert_relative_eq!(wrap_pi(PI / 2.0), PI / 2.0);
        assert_relative_eq!(wrap_pi(3.0 * PI), PI);
        assert_relative_eq!(wrap_pi(-3.0 * PI), -PI);
    }

    #[test]
    fn pose_constructor_wraps_angle() {
        use std::f64::consts::PI;
        let p = Pose2d::new(1.0, 2.0, 3.0 * PI);
        assert_relative_eq!(p.theta_rad, PI);
    }

    #[test]
    fn wrap_pi_boundary_and_large_inputs() {
        use std::f64::consts::{PI, TAU};
        assert_eq!(wrap_pi(TAU), 0.0);
        assert_eq!(wrap_pi(-TAU), 0.0);
        let above = f64::from_bits(PI.to_bits() + 1);
        assert!(wrap_pi(above) < 0.0 && wrap_pi(above) >= -PI);
        for x in [1e12, -1e12, 1e300, 12345.678] {
            let w = wrap_pi(x);
            assert!((-PI..=PI).contains(&w), "{x} -> {w}");
        }
        // inside the range the reduction is the identity to the last bit,
        // -0.0 included.
        for x in [0.0, -0.0, 0.5, -0.5, 3.0, -3.0, PI, -PI] {
            assert_eq!(wrap_pi(x).to_bits(), x.to_bits());
        }
    }

    /// Every angle wraps to the bits the remainder by one turn gives, with
    /// its one correction: at and beside a half turn, one turn and two
    /// turns, either sign and both zeros, and seeded angles out to a
    /// thousand turns.
    #[test]
    fn wrap_pi_reads_as_the_remainder_by_one_turn() {
        use std::f64::consts::{PI, TAU};
        let by_remainder = |x: f64| {
            if !x.is_finite() {
                return 0.0;
            }
            let a = x % TAU;
            if a > PI {
                a - TAU
            } else if a < -PI {
                a + TAU
            } else {
                a
            }
        };
        let mut angles = vec![0.0, -0.0];
        for edge in [PI, TAU, 3.0 * PI, 2.0 * TAU, 5.0 * PI, 3.0 * TAU] {
            let bits = edge.to_bits();
            for near in bits - 3..=bits + 3 {
                angles.extend([f64::from_bits(near), -f64::from_bits(near)]);
            }
        }
        let mut state = 0x7772_6170_u64;
        let mut unit = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1_u64 << 53) as f64
        };
        for _ in 0..200_000 {
            let reach = [7.0, 13.0, 30.0, 6300.0][(unit() * 4.0) as usize % 4];
            angles.push((2.0 * unit() - 1.0) * reach);
        }
        let mut between = 0;
        for x in angles {
            assert_eq!(wrap_pi(x).to_bits(), by_remainder(x).to_bits(), "{x:e}");
            between += usize::from(x.abs() > TAU && x.abs() < 2.0 * TAU);
        }
        assert!(between > 30_000, "{between} between one turn and two");
    }

    /// two held squares 0.46 m apart along y whose centres differ by an ulp
    /// in x: sorted by x, each vertical side arrives out of height order. The
    /// hull keeps all four extreme corners, and every input point is inside
    /// it (the case a graph edge's swept hull lost a 0.21 m overlap on).
    #[test]
    fn a_hull_keeps_the_corners_an_ulp_tie_in_x_puts_out_of_height_order() {
        let h = 0.3175;
        let square = |cx: f64, cy: f64| {
            [
                Point2d::new(cx - h, cy - h),
                Point2d::new(cx + h, cy - h),
                Point2d::new(cx + h, cy + h),
                Point2d::new(cx - h, cy + h),
            ]
        };
        let low: (f64, f64) = (13.328550393050968, 4.201408511903844);
        let high = (13.328550393050966, 4.65693003128428);
        let mut cases = vec![(low, high)];
        // the same with the tie either way round, and both lower and higher.
        for ulps in [-3i64, -1, 1, 3] {
            let x = f64::from_bits((low.0.to_bits() as i64 + ulps) as u64);
            cases.push((low, (x, high.1)));
            cases.push(((x, high.1), low));
        }
        for (a, b) in cases {
            let mut pts: Vec<Point2d> = square(a.0, a.1)
                .into_iter()
                .chain(square(b.0, b.1))
                .collect();
            let input = pts.clone();
            let mut hull = Vec::new();
            convex_hull_into(&mut pts, &mut hull);
            let (lo_y, hi_y) = (a.1.min(b.1), a.1.max(b.1));
            for corner in [
                Point2d::new(a.0.min(b.0) - h, lo_y - h),
                Point2d::new(a.0.max(b.0) + h, lo_y - h),
                Point2d::new(a.0.max(b.0) + h, hi_y + h),
                Point2d::new(a.0.min(b.0) - h, hi_y + h),
            ] {
                let nearest = hull
                    .iter()
                    .map(|v| (v.x_m - corner.x_m).abs().max((v.y_m - corner.y_m).abs()))
                    .fold(f64::INFINITY, f64::min);
                assert!(
                    nearest < 1e-12,
                    "{a:?} {b:?}: hull {hull:?} misses {corner:?}"
                );
            }
            // every input point is inside or on the hull: no edge has one
            // clearly to its right.
            for i in 0..hull.len() {
                let (p, q) = (hull[i], hull[(i + 1) % hull.len()]);
                for r in &input {
                    let side =
                        (q.x_m - p.x_m) * (r.y_m - p.y_m) - (q.y_m - p.y_m) * (r.x_m - p.x_m);
                    assert!(side > -1e-9, "{a:?} {b:?}: {r:?} outside hull {hull:?}");
                }
            }
        }
    }

    #[test]
    fn convex_hull_into_drops_collinear_and_duplicate_points() {
        let mut pts = vec![
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(2.0, 1.0),
            Point2d::new(2.0, 2.0),
            Point2d::new(1.0, 2.0),
            Point2d::new(0.0, 2.0),
            Point2d::new(0.0, 1.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(2.0, 2.0),
        ];
        let mut out = Vec::new();
        convex_hull_into(&mut pts, &mut out);
        assert_eq!(
            out,
            vec![
                Point2d::new(0.0, 0.0),
                Point2d::new(2.0, 0.0),
                Point2d::new(2.0, 2.0),
                Point2d::new(0.0, 2.0),
            ]
        );
        // a second call on the same buffers answers for its own points only.
        let mut pts = vec![
            Point2d::new(0.0, 0.0),
            Point2d::new(3.0, 0.0),
            Point2d::new(0.0, 3.0),
            Point2d::new(1.0, 1.0),
        ];
        convex_hull_into(&mut pts, &mut out);
        assert_eq!(
            out,
            vec![
                Point2d::new(0.0, 0.0),
                Point2d::new(3.0, 0.0),
                Point2d::new(0.0, 3.0),
            ]
        );
        // three points come back as given, whichever way they wind.
        let mut cw = vec![
            Point2d::new(0.0, 0.0),
            Point2d::new(0.0, 1.0),
            Point2d::new(1.0, 0.0),
        ];
        convex_hull_into(&mut cw, &mut out);
        assert_eq!(out, cw);
    }

    #[test]
    fn an_extension_on_a_pointed_face_spans_the_outline_width() {
        // a pointy hexagon's +x face is one vertex, so the front slab takes
        // the outline's full y span.
        let hexagon: Vec<Point2d> = (0..6)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / 6.0;
                Point2d::new(0.5 * a.cos(), 0.5 * a.sin())
            })
            .collect();
        let fp = RobotFootprint::new(
            hexagon,
            RobotExtension {
                front_m: 0.3,
                ..RobotExtension::none()
            },
        )
        .unwrap();
        let eff = fp.effective_vertices();
        let half_width = 0.5 * (std::f64::consts::PI / 3.0).sin();
        for y in [-half_width, half_width] {
            assert!(
                eff.iter()
                    .any(|p| (p.x_m - 0.8).abs() < 1e-9 && (p.y_m - y).abs() < 1e-9),
                "no slab corner at (0.8, {y}) in {eff:?}"
            );
        }
        assert!(eff.iter().all(|p| p.x_m <= 0.8 + 1e-9));
    }

    #[test]
    fn wrap_pi_non_finite_is_zero() {
        assert_eq!(wrap_pi(f64::NAN), 0.0);
        assert_eq!(wrap_pi(f64::INFINITY), 0.0);
        assert_eq!(wrap_pi(f64::NEG_INFINITY), 0.0);
    }

    #[test]
    fn simple_polygons_accepted_bowties_rejected() {
        let square = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(0.0, 1.0),
        ];
        assert!(is_simple_polygon(&square));
        // a triangle can never self-intersect.
        assert!(is_simple_polygon(&square[..3]));
        // Bow-tie: swapping two vertices makes the diagonals cross.
        let bowtie = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(0.0, 1.0),
        ];
        assert!(!is_simple_polygon(&bowtie));
    }

    /// outlines that do not cross themselves but still enclose nothing usable:
    /// each of these has no interior for the even-odd containment test, and
    /// planning against one puts corner nodes on the obstacle itself.
    #[test]
    fn degenerate_polygons_are_not_simple() {
        let p = Point2d::new;
        // the same point three times.
        assert!(!is_simple_polygon(&[p(1.0, 1.0), p(1.0, 1.0), p(1.0, 1.0)]));
        // three collinear points: zero area.
        assert!(!is_simple_polygon(&[p(0.0, 0.0), p(1.0, 0.0), p(2.0, 0.0)]));
        // a repeated consecutive vertex on an otherwise fine square.
        assert!(!is_simple_polygon(&[
            p(0.0, 0.0),
            p(1.0, 0.0),
            p(1.0, 0.0),
            p(1.0, 1.0),
            p(0.0, 1.0)
        ]));
        // a pinched figure-eight: two lobes sharing the vertex (0, 0), which
        // is a repeat of a non-consecutive vertex.
        assert!(!is_simple_polygon(&[
            p(0.0, 0.0),
            p(1.0, 0.0),
            p(1.0, 1.0),
            p(0.0, 0.0),
            p(-1.0, 1.0),
            p(-1.0, 0.0)
        ]));
        // A T-touch: vertex (1, 0) of the notch rests on the interior of the
        // bottom edge without crossing it.
        assert!(!is_simple_polygon(&[
            p(0.0, 0.0),
            p(2.0, 0.0),
            p(2.0, 2.0),
            p(1.0, 2.0),
            p(1.0, 0.0),
            p(0.5, 2.0),
            p(0.0, 2.0)
        ]));
        // a collinear fold: the outline runs back along its own edge.
        assert!(!is_simple_polygon(&[
            p(0.0, 0.0),
            p(2.0, 0.0),
            p(1.0, 0.0),
            p(1.0, 1.0),
            p(0.0, 1.0)
        ]));
        // Control: a concave but simple outline (an L) is still accepted.
        assert!(is_simple_polygon(&[
            p(0.0, 0.0),
            p(2.0, 0.0),
            p(2.0, 1.0),
            p(1.0, 1.0),
            p(1.0, 2.0),
            p(0.0, 2.0)
        ]));
    }

    #[test]
    fn a_pack_with_a_degenerate_polygon_is_refused() {
        // the whole way in, from TOML: a degenerate outline is a load error,
        // never an obstacle. Loaded, a point polygon would put a corner node
        // on the point itself and the planner would route through it.
        for vertices in [
            "[[1.0, 1.0], [1.0, 1.0], [1.0, 1.0]]",
            "[[1.0, 1.0], [2.0, 1.0], [3.0, 1.0]]",
            "[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 0.0], [-1.0, 1.0], [-1.0, 0.0]]",
        ] {
            let toml = format!(
                "[meta]\nname = \"Degenerate\"\nyear = 2026\nversion = 1\n\n[field]\n\
                 lengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n\
                 [[obstacles]]\nid = \"blob\"\nshape = \"polygon\"\nverticesM = {vertices}\n"
            );
            let err = parse_game_pack(&toml).unwrap_err();
            assert!(
                format!("{err}").contains("polygon outline must be simple"),
                "{vertices}: {err}"
            );
        }
    }

    /// a cRectangle is placed by centerM, lengthM along x and widthM along y.
    #[test]
    fn a_c_rectangle_is_placed_by_its_centre() {
        let shape = parse_shape(
            "cRectangle",
            None,
            None,
            None,
            Some([4.655, 6.6]),
            None,
            Some(1.21),
            Some(0.30),
            None,
            None,
            None,
            "test",
        )
        .unwrap();
        let Shape::Rectangle { min, max } = shape else {
            panic!("expected a rectangle")
        };
        assert!((min.x_m - 4.05).abs() < 1e-9 && (max.x_m - 5.26).abs() < 1e-9);
        assert!((min.y_m - 6.45).abs() < 1e-9 && (max.y_m - 6.75).abs() < 1e-9);
    }

    #[test]
    fn a_c_rectangle_turns_like_any_other_box() {
        let shape = parse_shape(
            "cRectangle",
            None,
            None,
            None,
            Some([4.0, 4.0]),
            None,
            Some(2.0),
            Some(2.0),
            None,
            None,
            Some(45.0),
            "test",
        )
        .unwrap();
        let Shape::Polygon { vertices } = shape else {
            panic!("a turned box is a polygon")
        };
        for v in &vertices {
            let d = crate::geometry::distance(*v, Point2d::new(4.0, 4.0));
            assert!((d - std::f64::consts::SQRT_2).abs() < 1e-9);
        }
    }

    #[test]
    fn the_two_rectangle_spellings_do_not_borrow_each_others_keys() {
        // Accepting a mixture would mean guessing which pair the author meant.
        let err = parse_shape(
            "cRectangle",
            Some([1.0, 1.0]),
            Some([2.0, 2.0]),
            None,
            Some([4.0, 4.0]),
            None,
            Some(1.0),
            Some(1.0),
            None,
            None,
            None,
            "test",
        )
        .unwrap_err();
        assert!(format!("{err}").contains("belong to a rectangle"), "{err}");

        let err = parse_shape(
            "rectangle",
            Some([1.0, 1.0]),
            Some([2.0, 2.0]),
            None,
            None,
            None,
            Some(1.0),
            None,
            None,
            None,
            None,
            "test",
        )
        .unwrap_err();
        assert!(format!("{err}").contains("belong to a cRectangle"), "{err}");
    }

    #[test]
    fn a_shape_refuses_keys_of_another_shape_type() {
        #[derive(Default)]
        struct Case {
            kind: &'static str,
            min_m: Option<[f64; 2]>,
            max_m: Option<[f64; 2]>,
            vertices_m: Option<Vec<[f64; 2]>>,
            center_m: Option<[f64; 2]>,
            radius_m: Option<f64>,
            length_m: Option<f64>,
            width_m: Option<f64>,
            sides: Option<u32>,
            diameter_m: Option<f64>,
            key: &'static str,
        }
        let square = || Some(vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]);
        let cases = [
            Case {
                kind: "rectangle",
                min_m: Some([1.0, 1.0]),
                max_m: Some([2.0, 2.0]),
                radius_m: Some(0.5),
                key: "radiusM",
                ..Case::default()
            },
            Case {
                kind: "rectangle",
                min_m: Some([1.0, 1.0]),
                max_m: Some([2.0, 2.0]),
                sides: Some(6),
                key: "sides",
                ..Case::default()
            },
            Case {
                kind: "cRectangle",
                center_m: Some([4.0, 4.0]),
                length_m: Some(1.0),
                width_m: Some(1.0),
                diameter_m: Some(2.0),
                key: "diameterM",
                ..Case::default()
            },
            Case {
                kind: "polygon",
                vertices_m: square(),
                radius_m: Some(0.5),
                key: "radiusM",
                ..Case::default()
            },
            Case {
                kind: "polygon",
                vertices_m: square(),
                length_m: Some(1.0),
                key: "lengthM",
                ..Case::default()
            },
            Case {
                kind: "polygon",
                center_m: Some([4.0, 4.0]),
                sides: Some(6),
                diameter_m: Some(2.0),
                width_m: Some(1.0),
                key: "widthM",
                ..Case::default()
            },
            Case {
                kind: "circle",
                center_m: Some([4.0, 4.0]),
                radius_m: Some(0.5),
                diameter_m: Some(2.0),
                key: "diameterM",
                ..Case::default()
            },
            Case {
                kind: "circle",
                center_m: Some([4.0, 4.0]),
                radius_m: Some(0.5),
                min_m: Some([1.0, 1.0]),
                key: "minM",
                ..Case::default()
            },
        ];
        for c in cases {
            let err = parse_shape(
                c.kind,
                c.min_m,
                c.max_m,
                c.vertices_m,
                c.center_m,
                c.radius_m,
                c.length_m,
                c.width_m,
                c.sides,
                c.diameter_m,
                None,
                "test",
            )
            .unwrap_err();
            let msg = format!("{err}");
            assert!(
                msg.contains(c.key) && msg.contains("does not apply"),
                "{} with {}: {msg}",
                c.kind,
                c.key
            );
        }
    }

    #[test]
    fn a_c_rectangle_needs_a_real_size() {
        for (length, width, want) in [
            (None, Some(1.0), "lengthM"),
            (Some(1.0), None, "widthM"),
            (Some(0.0), Some(1.0), "greater than zero"),
            (Some(1.0), Some(-2.0), "greater than zero"),
        ] {
            let err = parse_shape(
                "cRectangle",
                None,
                None,
                None,
                Some([4.0, 4.0]),
                None,
                length,
                width,
                None,
                None,
                None,
                "test",
            )
            .unwrap_err();
            assert!(format!("{err}").contains(want), "{err}");
        }
    }

    /// a 45 degree turn puts a corner straight above the centre.
    #[test]
    fn a_turned_rectangle_becomes_the_polygon_it_actually_is() {
        let shape = parse_shape(
            "rectangle",
            Some([3.0, 3.0]),
            Some([5.0, 5.0]),
            None,
            None,
            None,
            None,
            None,
            None,
            None,
            Some(45.0),
            "test",
        )
        .unwrap();
        let Shape::Polygon { vertices } = shape else {
            panic!("a turned rectangle is a polygon")
        };
        assert_eq!(vertices.len(), 4);
        let center = Point2d::new(4.0, 4.0);
        // half-diagonal of a 2x2 square is sqrt(2); every corner sits there.
        for v in &vertices {
            assert!(
                (crate::geometry::distance(*v, center) - std::f64::consts::SQRT_2).abs() < 1e-9
            );
        }
        // at 45 degrees a corner lands straight above the centre.
        assert!(vertices
            .iter()
            .any(|v| (v.x_m - 4.0).abs() < 1e-9 && v.y_m > 4.0));
    }

    #[test]
    fn an_unturned_rectangle_is_still_a_rectangle() {
        // the cheap axis-aligned representation is what most of a pack is; a
        // rotationDeg of zero must not quietly cost that.
        for rotation in [None, Some(0.0)] {
            let shape = parse_shape(
                "rectangle",
                Some([3.0, 3.0]),
                Some([5.0, 4.0]),
                None,
                None,
                None,
                None,
                None,
                None,
                None,
                rotation,
                "test",
            )
            .unwrap();
            assert!(matches!(shape, Shape::Rectangle { .. }), "{shape:?}");
        }
    }

    #[test]
    fn an_explicit_outline_turns_about_the_middle_of_its_extent() {
        let verts = vec![[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]];
        let shape = parse_shape(
            "polygon",
            None,
            None,
            Some(verts),
            None,
            None,
            None,
            None,
            None,
            None,
            Some(90.0),
            "test",
        )
        .unwrap();
        let Shape::Polygon { vertices } = shape else {
            panic!()
        };
        // a quarter turn of that square about (1, 1) is the same square back.
        let mut got: Vec<(i64, i64)> = vertices
            .iter()
            .map(|v| ((v.x_m * 1e6).round() as i64, (v.y_m * 1e6).round() as i64))
            .collect();
        got.sort_unstable();
        assert_eq!(
            got,
            vec![
                (0, 0),
                (0, 2_000_000),
                (2_000_000, 0),
                (2_000_000, 2_000_000)
            ]
        );
    }

    #[test]
    fn a_circle_refuses_an_angle_it_cannot_honour() {
        let err = parse_shape(
            "circle",
            None,
            None,
            None,
            Some([4.0, 4.0]),
            Some(0.5),
            None,
            None,
            None,
            None,
            Some(30.0),
            "test",
        )
        .unwrap_err();
        assert!(format!("{err}").contains("same at every angle"), "{err}");
        // A zero angle requests no rotation and is valid for a circle.
        parse_shape(
            "circle",
            None,
            None,
            None,
            Some([4.0, 4.0]),
            Some(0.5),
            None,
            None,
            None,
            None,
            Some(0.0),
            "test",
        )
        .expect("a circle with no turn");
    }

    /// the authored circle is the inscribed one; corners sit at apothem / cos(pi/n).
    #[test]
    fn a_regular_polygon_is_sized_by_the_circle_its_edges_touch() {
        let shape = parse_shape(
            "polygon",
            None,
            None,
            None,
            Some([4.0, 4.0]),
            None,
            None,
            None,
            Some(5),
            Some(2.0),
            None,
            "test",
        )
        .expect("a pentagon");
        let Shape::Polygon { vertices } = shape else {
            panic!("expected a polygon")
        };
        assert_eq!(vertices.len(), 5);

        let center = Point2d::new(4.0, 4.0);
        // every corner sits at the circumradius, which for five sides is the
        // 1 m apothem divided by cos(36 degrees).
        let expected = 1.0 / (std::f64::consts::PI / 5.0).cos();
        for v in &vertices {
            assert!((crate::geometry::distance(*v, center) - expected).abs() < 1e-9);
        }
        // Each edge is tangent to the authored circle: its midpoint is exactly
        // the radius away from the center.
        let mid = Point2d::new(
            (vertices[0].x_m + vertices[1].x_m) / 2.0,
            (vertices[0].y_m + vertices[1].y_m) / 2.0,
        );
        assert!((crate::geometry::distance(mid, center) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn rotation_zero_points_a_vertex_straight_up() {
        let shape = parse_shape(
            "polygon",
            None,
            None,
            None,
            Some([0.0, 0.0]),
            None,
            None,
            None,
            Some(6),
            Some(2.0),
            None,
            "test",
        )
        .unwrap();
        let Shape::Polygon { vertices } = shape else {
            panic!()
        };
        assert!(
            vertices[0].x_m.abs() < 1e-9,
            "first vertex is off the +Y axis"
        );
        assert!(vertices[0].y_m > 0.0, "first vertex points down");

        // a quarter turn moves it to the left, counter-clockwise.
        let turned = parse_shape(
            "polygon",
            None,
            None,
            None,
            Some([0.0, 0.0]),
            None,
            None,
            None,
            Some(6),
            Some(2.0),
            Some(90.0),
            "test",
        )
        .unwrap();
        let Shape::Polygon { vertices: turned } = turned else {
            panic!()
        };
        assert!(turned[0].y_m.abs() < 1e-9 && turned[0].x_m < 0.0);
    }

    #[test]
    fn a_polygon_authored_both_ways_at_once_is_refused() {
        // Silently preferring one would make the other a lie in the file.
        let err = parse_shape(
            "polygon",
            None,
            None,
            Some(vec![[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]),
            Some([0.0, 0.0]),
            None,
            None,
            None,
            Some(5),
            Some(2.0),
            None,
            "test",
        )
        .unwrap_err();
        assert!(format!("{err}").contains("not both"), "{err}");
    }

    #[test]
    fn a_regular_polygon_needs_its_centre_and_its_circle() {
        for (center, diameter, want) in [
            (None, Some(2.0), "centerM"),
            (Some([1.0, 1.0]), None, "diameterM"),
            (Some([1.0, 1.0]), Some(0.0), "greater than zero"),
        ] {
            let err = parse_shape(
                "polygon",
                None,
                None,
                None,
                center,
                None,
                None,
                None,
                Some(5),
                diameter,
                None,
                "test",
            )
            .unwrap_err();
            assert!(format!("{err}").contains(want), "{err}");
        }
        for sides in [2u32, 65] {
            let err = parse_shape(
                "polygon",
                None,
                None,
                None,
                Some([1.0, 1.0]),
                None,
                None,
                None,
                Some(sides),
                Some(2.0),
                None,
                "test",
            )
            .unwrap_err();
            assert!(format!("{err}").contains("between 3 and 64"), "{err}");
        }
    }

    #[test]
    fn parse_shape_rejects_self_intersecting_polygon() {
        let bowtie = Some(vec![[0.0, 0.0], [2.0, 2.0], [2.0, 0.0], [0.0, 2.0]]);
        let err = parse_shape(
            "polygon", None, None, bowtie, None, None, None, None, None, None, None, "test",
        )
        .unwrap_err();
        assert!(matches!(err, FieldError::InvalidShape { .. }));
    }

    /// a convex ring with `n` vertices: a perfectly valid, perfectly simple
    /// outline, which is exactly the shape a CAD export of a curved field
    /// element produces.
    fn convex_ring(n: usize) -> Vec<[f64; 2]> {
        (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / (n as f64);
                [8.0 + 1.5 * a.cos(), 4.0 + 1.5 * a.sin()]
            })
            .collect()
    }

    #[test]
    fn parse_shape_caps_polygon_vertex_count() {
        // at the bound the outline still loads.
        let ok = parse_shape(
            "polygon",
            None,
            None,
            Some(convex_ring(MAX_POLYGON_VERTICES)),
            None,
            None,
            None,
            None,
            None,
            None,
            None,
            "test",
        )
        .expect("a polygon at the cap still loads");
        assert!(matches!(ok, Shape::Polygon { .. }));

        // One past it is refused. Planning cost is linear in the vertex count
        // (see `planning_outline`), but `is_simple_polygon` is quadratic and runs
        // on every pack load, so an unbounded outline is a load-time denial of
        // service.
        let err = parse_shape(
            "polygon",
            None,
            None,
            Some(convex_ring(MAX_POLYGON_VERTICES + 1)),
            None,
            None,
            None,
            None,
            None,
            None,
            None,
            "test",
        )
        .unwrap_err();
        assert!(
            format!("{err}").contains(&format!("at most {MAX_POLYGON_VERTICES} are allowed")),
            "{err}"
        );
    }

    #[test]
    fn a_pack_with_an_oversized_polygon_is_refused() {
        // through parse_game_pack, beyond the shape helper: a hand-authored
        // pack off a deploy directory has to be turned away at load.
        let mut toml = String::from(
            "[meta]\nname = \"Cap\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.0\n\
             widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n[[obstacles]]\n\
             id = \"blob\"\nshape = \"polygon\"\nverticesM = [\n",
        );
        for v in convex_ring(MAX_POLYGON_VERTICES + 1) {
            toml.push_str(&format!("  [{}, {}],\n", v[0], v[1]));
        }
        toml.push_str("]\n");
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(
            format!("{err}").contains(&format!("at most {MAX_POLYGON_VERTICES} are allowed")),
            "{err}"
        );
    }

    // schema v2

    /// a v2 pack: top-level obstacles/terrain/regions, declared symmetry, blue-only
    /// authoring. Field center (8, 4) => rotational mirror maps x -> 16 - x, y -> 8 - y.
    fn v2_toml() -> &'static str {
        r#"
[meta]
name = "Test V2"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [8.0, 4.0]

[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [4.0, 5.0]

[[terrain]]
id = "bump"
shape = "rectangle"
minM = [6.0, 1.0]
maxM = [7.0, 7.0]
crossHeadingRad = 0.0
rampUpM = 0.45
rampDownM = 0.45
heightM = 0.12
maxCrossSpeedMps = 1.5

[[regions]]
id = "neutralZone"
shape = "rectangle"
minM = [5.0, 0.0]
maxM = [11.0, 8.0]
alliance = "neutral"

[[regions]]
id = "allianceZone"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [4.0, 8.0]
effect = "avoid"
"#
    }

    #[test]
    fn point_in_zone_tests_every_copy_of_a_region() {
        // a blue label region on a rotational pack derives a red copy under
        // the same id.
        let toml = v2_toml().replace("effect = \"avoid\"\n", "");
        let pack = parse_game_pack(&toml).unwrap();
        assert_eq!(
            pack.zones.iter().filter(|z| z.id == "allianceZone").count(),
            2
        );
        assert!(pack.point_in_zone(Point2d::new(2.0, 4.0), "allianceZone"));
        assert!(pack.point_in_zone(Point2d::new(14.0, 4.0), "allianceZone"));
        assert!(!pack.point_in_zone(Point2d::new(8.0, 4.0), "allianceZone"));
        assert!(!pack.point_in_zone(Point2d::new(14.0, 4.0), "does-not-exist"));
    }

    #[test]
    fn v2_parses_three_buckets() {
        let pack = parse_game_pack(v2_toml()).unwrap();
        assert_eq!(pack.meta.schema_version, 1);
        // 1 authored blue obstacle + 1 derived red.
        assert_eq!(pack.obstacles.len(), 2);
        // 1 authored blue terrain + 1 derived red.
        assert_eq!(pack.terrain.len(), 2);
        // neutral region (1, not mirrored), a label.
        assert_eq!(pack.zones.len(), 1);
        // blue avoid region + derived red.
        assert_eq!(pack.avoid_zones.len(), 2);
    }

    #[test]
    fn v2_rotational_derives_red_mirror() {
        let pack = parse_game_pack(v2_toml()).unwrap();
        let blue = pack
            .obstacles
            .iter()
            .find(|o| o.id == "hub" && o.alliance == Alliance::Blue)
            .unwrap();
        let red = pack
            .obstacles
            .iter()
            .find(|o| o.id == "hub" && o.alliance == Alliance::Red)
            .unwrap();
        // rotational about (8,4): min/max corners map x -> 16 - x, y -> 8 - y (and swap).
        if let (
            Shape::Rectangle {
                min: bmin,
                max: bmax,
            },
            Shape::Rectangle {
                min: rmin,
                max: rmax,
            },
        ) = (&blue.shape, &red.shape)
        {
            assert_relative_eq!(rmin.x_m, 16.0 - bmax.x_m);
            assert_relative_eq!(rmax.x_m, 16.0 - bmin.x_m);
            assert_relative_eq!(rmin.y_m, 8.0 - bmax.y_m);
            assert_relative_eq!(rmax.y_m, 8.0 - bmin.y_m);
        } else {
            panic!("expected rectangles");
        }
    }

    #[test]
    fn v2_terrain_planned_as_hard_obstacle() {
        let pack = parse_game_pack(v2_toml()).unwrap();
        // the bump footprint contains (6.5, 4.0); planning should see it as an
        // obstacle for the blue alliance.
        let mask = pack.default_avoid_mask();
        let hit = pack
            .obstacles_for_planning(Alliance::Blue, mask)
            .any(|o| o.id == "bump");
        assert!(hit, "terrain must be planned as a hard obstacle by default");
    }

    #[test]
    fn v2_region_effects_split_zone_vs_avoid() {
        let pack = parse_game_pack(v2_toml()).unwrap();
        assert!(pack.zones.iter().any(|z| z.id == "neutralZone"));
        assert!(pack
            .avoid_zones
            .iter()
            .any(|a| a.obstacle.id == "allianceZone"));
        // effect=avoid defaults to enabled => in the default mask.
        assert_ne!(pack.default_avoid_mask(), 0);
    }

    #[test]
    fn v2_rejects_nonfinite_field_center() {
        let toml = v2_toml().replace("fieldCenterM = [8.0, 4.0]", "fieldCenterM = [nan, 4.0]");
        let err = parse_game_pack(&toml).unwrap_err();
        assert!(matches!(err, FieldError::InvalidField(_)));
    }

    #[test]
    fn v2_ignores_legacy_terrain_fields() {
        // Terrain is a named zone, and the incline/speed keys named in
        // IGNORED_TERRAIN_KEYS are ignored. A v2 pack carrying them, even with
        // a value that would be rejected as a terrain field, still loads as a
        // plain zone.
        let toml = v2_toml().replace("maxCrossSpeedMps = 1.5", "maxCrossSpeedMps = nan");
        let pack = parse_game_pack(&toml).expect("legacy terrain fields must be ignored");
        assert!(pack.terrain.iter().any(|t| t.obstacle.id == "bump"));
    }

    #[test]
    fn v2_rejects_unknown_region_and_terrain_keys() {
        // a misspelled `effect` would otherwise load an avoid zone as a label.
        let toml = format!(
            "{}{}",
            v2_toml(),
            "\n[[regions]]\nid = \"keepOut\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\nefect = \"avoid\"\n"
        );
        match parse_game_pack(&toml).unwrap_err() {
            FieldError::InvalidField(msg) => {
                assert_eq!(msg, "region 'keepOut': unknown key 'efect'")
            }
            other => panic!("expected FieldError::InvalidField, got {other:?}"),
        }
        // the same refusal through the `toml` crate, which reads `nan`.
        let toml = v2_toml().replace(
            "[[regions]]\nid = \"neutralZone\"",
            "[[regions]]\nid = \"neutralZone\"\nenabeld = nan",
        );
        match parse_game_pack(&toml).unwrap_err() {
            FieldError::InvalidField(msg) => {
                assert_eq!(msg, "region 'neutralZone': unknown key 'enabeld'")
            }
            other => panic!("expected FieldError::InvalidField, got {other:?}"),
        }
        let toml = v2_toml().replace("heightM = 0.12", "heightM = 0.12\ntarget1 = [6.5, 4.0]");
        match parse_game_pack(&toml).unwrap_err() {
            FieldError::InvalidField(msg) => {
                assert_eq!(msg, "terrain 'bump': unknown key 'target1'")
            }
            other => panic!("expected FieldError::InvalidField, got {other:?}"),
        }
    }

    #[test]
    fn v2_explicit_red_avoid_overrides_derived_mirror() {
        // Author the avoid region on both alliances. The blue one requests a
        // mirror, but the explicit red one must override the derived mirror,
        // not coexist with it. A duplicate red avoid zone would shift every
        // later avoid-mask bit index and inflate the count toward the 64 cap.
        let toml = format!(
            "{}{}",
            v2_toml(),
            r#"
[[regions]]
id = "allianceZone"
shape = "rectangle"
minM = [12.0, 0.0]
maxM = [16.0, 8.0]
alliance = "red"
effect = "avoid"
"#
        );
        let pack = parse_game_pack(&toml).unwrap();
        let red_count = pack
            .avoid_zones
            .iter()
            .filter(|a| a.obstacle.id == "allianceZone" && a.obstacle.alliance == Alliance::Red)
            .count();
        assert_eq!(
            red_count, 1,
            "explicit red avoid must not be duplicated by the derived mirror"
        );
        // exactly the blue authored zone + the single explicit red one.
        assert_eq!(pack.avoid_zones.len(), 2);
    }

    #[test]
    fn v2_mirror_symmetry_reflects_across_center_line() {
        let toml = v2_toml().replace("symmetry = \"rotational\"", "symmetry = \"mirror\"");
        let pack = parse_game_pack(&toml).unwrap();
        let blue = pack
            .obstacles
            .iter()
            .find(|o| o.id == "hub" && o.alliance == Alliance::Blue)
            .unwrap();
        let red = pack
            .obstacles
            .iter()
            .find(|o| o.id == "hub" && o.alliance == Alliance::Red)
            .unwrap();
        // Reflection across x=8: x -> 16 - x, y unchanged.
        if let (
            Shape::Rectangle {
                min: bmin,
                max: bmax,
            },
            Shape::Rectangle {
                min: rmin,
                max: rmax,
            },
        ) = (&blue.shape, &red.shape)
        {
            assert_relative_eq!(rmin.x_m, 16.0 - bmax.x_m);
            assert_relative_eq!(rmax.x_m, 16.0 - bmin.x_m);
            assert_relative_eq!(rmin.y_m, bmin.y_m); // y preserved
            assert_relative_eq!(rmax.y_m, bmax.y_m);
        } else {
            panic!("expected rectangles");
        }
    }

    #[test]
    fn mirror_pack_runtime_mirror_matches_derived_geometry() {
        // symmetry = "mirror" derives red geometry by reflection (x flipped, y
        // preserved). A runtime mirror hardwired to centerRotate silently y-flips
        // such a pose and gets its heading wrong, so the pack-aware mirror must
        // land a blue pose on the reflected red pose with the reflected heading.
        let toml = v2_toml().replace("symmetry = \"rotational\"", "symmetry = \"mirror\"");
        let pack = parse_game_pack(&toml).unwrap();
        assert_eq!(pack.symmetry(), SymmetryKind::Mirror);

        // Point: x reflects about cx = 8, y is preserved.
        let p = pack.mirror_point(Point2d::new(3.5, 3.0));
        assert_relative_eq!(p.x_m, 12.5);
        assert_relative_eq!(p.y_m, 3.0);
        // the mapped blue-hub interior point sits inside the derived red hub;
        // runtime mirroring and load-time derivation agree.
        let red_hub = pack
            .obstacles
            .iter()
            .find(|o| o.id == "hub" && o.alliance == Alliance::Red)
            .unwrap();
        assert!(point_in_shape(p, &red_hub.shape));

        // Pose: heading reflects theta -> pi - theta (not the rotational theta + pi).
        let flipped = pack.mirror_pose(Pose2d::new(3.5, 3.0, 0.3));
        assert_relative_eq!(flipped.x_m, 12.5);
        assert_relative_eq!(flipped.y_m, 3.0, epsilon = 1e-12);
        assert_relative_eq!(flipped.theta_rad, std::f64::consts::PI - 0.3);
    }

    #[test]
    fn rotational_and_v1_packs_keep_center_rotate_runtime_mirror() {
        // regression guard: rotational packs (v2) and v1 packs get plain
        // centerRotate through the pack-aware API.
        let pack = parse_game_pack(v2_toml()).unwrap();
        assert_eq!(pack.symmetry(), SymmetryKind::Rotational);
        let pose = Pose2d::new(3.5, 3.0, 0.3);
        let via_pack = pack.mirror_pose(pose);
        let via_free = mirror_pose(pose, pack.field_center());
        assert_relative_eq!(via_pack.x_m, via_free.x_m);
        assert_relative_eq!(via_pack.y_m, via_free.y_m);
        assert_relative_eq!(via_pack.theta_rad, via_free.theta_rad);
        let point = Point2d::new(1.0, 2.0);
        assert_eq!(
            pack.mirror_point(point),
            mirror_point(point, pack.field_center())
        );

        let v1 = parse_game_pack(minimal_toml()).unwrap();
        assert_eq!(v1.symmetry(), SymmetryKind::Rotational);
    }

    #[test]
    fn v2_rejects_unknown_obstacle_key() {
        // a typo'd obstacle key (`allianse`) must be a parse error naming
        // the key, not a silent fall-through to alliance = blue + a phantom
        // mirror (v1 obstacles already deny unknown fields for this reason).
        let toml = v2_toml().replace("id = \"hub\"", "id = \"hub\"\nallianse = \"red\"");
        let err = parse_game_pack(&toml).unwrap_err();
        match err {
            FieldError::TomlParse(msg) => assert!(
                msg.contains("allianse"),
                "error should name the unknown key: {msg}"
            ),
            other => panic!("expected TomlParse naming the typo'd key, got {other:?}"),
        }
    }

    #[test]
    fn v2_rejects_explicit_mirror_true_on_non_blue() {
        // Derivation runs blue->red only, so an explicit `mirror = true` on a
        // red/neutral element is a load-time error naming the element rather than
        // a silently ignored key.
        let toml = v2_toml().replace(
            "id = \"neutralZone\"",
            "id = \"neutralZone\"\nmirror = true",
        );
        match parse_game_pack(&toml).unwrap_err() {
            FieldError::InvalidField(msg) => {
                assert!(msg.contains("neutralZone"), "names the element: {msg}");
                assert!(msg.contains("mirror = true requires alliance"), "{msg}");
            }
            other => panic!("expected InvalidField, got {other:?}"),
        }
        // same for a red-authored obstacle...
        let toml = v2_toml().replace(
            "id = \"hub\"",
            "id = \"hub\"\nalliance = \"red\"\nmirror = true",
        );
        assert!(matches!(
            parse_game_pack(&toml).unwrap_err(),
            FieldError::InvalidField(_)
        ));
        // ...but an absent mirror key on a red element stays legal (real packs
        // author explicit red halves with no mirror key).
        let toml = v2_toml().replace("id = \"hub\"", "id = \"hub\"\nalliance = \"red\"");
        assert!(parse_game_pack(&toml).is_ok());
    }

    #[test]
    fn point_in_obstacle_uses_always_active_set() {
        // §5.1: the red hub physically exists for a blue robot, so the point
        // query must agree with the planner's always-active set instead of
        // alliance-filtering.
        let pack = parse_game_pack(v2_toml()).unwrap();
        // derived red hub occupies [12,13] x [3,5].
        let inside_red = Point2d::new(12.5, 4.0);
        assert!(pack.point_in_obstacle(inside_red, Alliance::Blue));
        assert!(pack.point_in_obstacle(inside_red, Alliance::Red));
        assert!(!pack.point_in_obstacle(Point2d::new(15.5, 7.5), Alliance::Blue));
    }

    #[test]
    fn terrain_indices_by_id_returns_every_mirror_copy() {
        // v2_toml()'s "bump" terrain is blue + mirror=true under the default
        // rotational symmetry, so it derives a red copy at a second index.
        let pack = parse_game_pack(v2_toml()).unwrap();
        let mut indices = pack.terrain_indices_by_id("bump");
        indices.sort_unstable();
        assert_eq!(
            indices,
            vec![0, 1],
            "expected both the authored blue copy and the mirror-derived red copy"
        );
        assert!(
            pack.terrain_indices_by_id("does-not-exist").is_empty(),
            "unknown id should yield an empty Vec"
        );
    }

    #[test]
    fn avoid_zone_mask_by_id_covers_every_mirror_copy() {
        // v2_toml()'s "allianceZone" avoid region is blue and mirrored, so it
        // derives a red copy under the same id at a second index.
        let pack = parse_game_pack(v2_toml()).unwrap();
        assert_eq!(pack.avoid_zone_index_by_id("allianceZone"), Some(0));
        assert_eq!(pack.avoid_zone_mask_by_id("allianceZone"), 0b11);
        assert_eq!(
            pack.avoid_zone_mask_by_id("allianceZone"),
            pack.default_avoid_mask()
        );
        assert_eq!(pack.avoid_zone_mask_by_id("does-not-exist"), 0);

        // without a derived copy the mask is the one bit the index names.
        let single =
            parse_game_pack(&v2_toml().replace("symmetry = \"rotational\"", "symmetry = \"none\""))
                .unwrap();
        assert_eq!(single.avoid_zone_mask_by_id("allianceZone"), 0b1);
    }

    #[test]
    fn v2_mirror_false_skips_derivation() {
        let toml = v2_toml().replace(
            "id = \"hub\"\nshape = \"rectangle\"",
            "id = \"hub\"\nmirror = false\nshape = \"rectangle\"",
        );
        let pack = parse_game_pack(&toml).unwrap();
        // mirror = false => only the blue copy.
        assert_eq!(pack.obstacles.iter().filter(|o| o.id == "hub").count(), 1);
    }

    #[test]
    fn v2_accepts_exactly_64_terrain() {
        // 32 authored blue terrain rectangles, rotational symmetry => exactly 64
        // after mirror-derivation. The cap is `> 64`, not `>= 64`, so a
        // 64-terrain pack parses.
        let mut toml = String::from(
            r#"
[meta]
name = "Test V2 Terrain Exactly 64"
year = 2026
version = 1

[field]
lengthM = 50.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "rotational"
"#,
        );
        for i in 0..32 {
            let x0 = 1.0 + i as f64;
            let x1 = x0 + 0.5;
            toml.push_str(&format!(
                "\n[[terrain]]\nid = \"t{i}\"\nshape = \"rectangle\"\nminM = [{x0}, 1.0]\nmaxM = [{x1}, 2.0]\n"
            ));
        }
        let pack = parse_game_pack(&toml).unwrap();
        assert_eq!(pack.terrain.len(), 64);
    }

    #[test]
    fn v2_rejects_more_than_64_terrain() {
        // 33 authored blue terrain rectangles, rotational symmetry => 66 after
        // mirror-derivation. Each rectangle is small, distinct, and well
        // within the oversized field bounds so only the terrain count (not
        // shape validity or overlap) trips the cap.
        let mut toml = String::from(
            r#"
[meta]
name = "Test V2 Terrain Overflow"
year = 2026
version = 1

[field]
lengthM = 50.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "rotational"
"#,
        );
        for i in 0..33 {
            let x0 = 1.0 + i as f64;
            let x1 = x0 + 0.5;
            toml.push_str(&format!(
                "\n[[terrain]]\nid = \"t{i}\"\nshape = \"rectangle\"\nminM = [{x0}, 1.0]\nmaxM = [{x1}, 2.0]\n"
            ));
        }
        let err = parse_game_pack(&toml).unwrap_err();
        match err {
            FieldError::InvalidField(msg) => {
                assert!(msg.contains("terrain"), "got: {msg}");
            }
            other => {
                panic!("expected FieldError::InvalidField(terrain cap message), got {other:?}")
            }
        }
    }

    #[test]
    fn obstacles_always_active_regardless_of_alliance() {
        // §5.1: a red-only structure is seen by a blue plan (it physically
        // exists), and vice versa; alliance does not filter planning obstacles.
        let toml = r#"
[meta]
name = "T"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "blueThing"
shape = "rectangle"
minM = [2.0, 2.0]
maxM = [3.0, 3.0]
alliance = "blue"

[[obstacles]]
id = "redThing"
shape = "rectangle"
minM = [13.0, 5.0]
maxM = [14.0, 6.0]
alliance = "red"
"#;
        let pack = parse_game_pack(toml).unwrap();
        for a in [Alliance::Blue, Alliance::Red] {
            let planning: Vec<_> = pack.obstacles_for_planning(a, 0).map(|o| &o.id).collect();
            assert!(
                planning.iter().any(|id| *id == "blueThing"),
                "blueThing for {a:?}"
            );
            assert!(
                planning.iter().any(|id| *id == "redThing"),
                "redThing for {a:?}"
            );
            // no cross mask => both structures are hard obstacles.
            let (hard, _) = pack.planning_sets(a, 0, 0);
            assert_eq!(hard.len(), 2, "both structures hard for {a:?}");
        }
    }

    #[test]
    fn mirror_point_matches_oracle_formula() {
        // Mirroring.flip(Point2d, Point2d): x' = 2*cx - x, y' = 2*cy - y.
        let p = Point2d::new(1.0, 2.0);
        let center = Point2d::new(4.0, 3.0);
        let mirrored = mirror_point(p, center);
        assert_relative_eq!(mirrored.x_m, 7.0);
        assert_relative_eq!(mirrored.y_m, 4.0);
    }

    #[test]
    fn mirror_point_double_mirror_is_identity() {
        let p = Point2d::new(1.0, 2.0);
        let center = Point2d::new(4.0, 3.0);
        let twice = mirror_point(mirror_point(p, center), center);
        assert_relative_eq!(twice.x_m, p.x_m, epsilon = 1e-12);
        assert_relative_eq!(twice.y_m, p.y_m, epsilon = 1e-12);
    }

    #[test]
    fn mirror_pose_matches_oracle_formula() {
        use std::f64::consts::PI;
        // Mirroring.flip(Pose2d, Point2d): position mirrors like mirror_point;
        // theta' = wrap(theta + pi).
        let p = Pose2d::new(1.0, 2.0, 0.0);
        let center = Point2d::new(4.0, 3.0);
        let mirrored = mirror_pose(p, center);
        assert_relative_eq!(mirrored.x_m, 7.0);
        assert_relative_eq!(mirrored.y_m, 4.0);
        // wrap_pi(0 + PI) lands on the +/-PI boundary; either sign is correct.
        assert_relative_eq!(mirrored.theta_rad.abs(), PI, epsilon = 1e-9);

        let p2 = Pose2d::new(0.0, 0.0, PI / 2.0);
        assert_relative_eq!(mirror_pose(p2, center).theta_rad, -PI / 2.0, epsilon = 1e-9);

        let p3 = Pose2d::new(0.0, 0.0, -PI / 2.0);
        assert_relative_eq!(mirror_pose(p3, center).theta_rad, PI / 2.0, epsilon = 1e-9);
    }

    #[test]
    fn mirror_pose_double_mirror_is_identity() {
        let p = Pose2d::new(1.0, 2.0, 0.7);
        let center = Point2d::new(4.0, 3.0);
        let twice = mirror_pose(mirror_pose(p, center), center);
        assert_relative_eq!(twice.x_m, p.x_m, epsilon = 1e-9);
        assert_relative_eq!(twice.y_m, p.y_m, epsilon = 1e-9);
        assert_relative_eq!(twice.theta_rad, p.theta_rad, epsilon = 1e-9);
    }

    #[test]
    fn mirror_pose_non_finite_heading_never_produces_nan() {
        let center = Point2d::new(4.0, 3.0);
        let p = Pose2d::new(1.0, 2.0, f64::NAN);
        let mirrored = mirror_pose(p, center);
        // wrap_pi coerces non-finite input to 0.0 before the flip is applied
        // inside Pose2d::new, so the resulting heading must be finite.
        assert!(mirrored.theta_rad.is_finite());
        // position may propagate NaN inputs harmlessly (no panic); heading is
        // the only field guaranteed finite here.
    }
}

#[cfg(test)]
mod parse_routes {
    //! `parse_game_pack` decodes a pack once and falls back to the
    //! version-probed route for anything it cannot vouch for. Both must give
    //! the same `Result` for every text, including the error strings.

    use super::*;
    use std::path::{Path, PathBuf};

    fn repo_root() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
    }

    fn corpus() -> Vec<String> {
        let mut texts = Vec::new();
        for dir in [
            "assets/fields",
            "tests/fixtures/planning/fields",
            "website/public/examples",
        ] {
            let mut files: Vec<_> = std::fs::read_dir(repo_root().join(dir))
                .unwrap()
                .map(|e| e.unwrap().path())
                .filter(|p| p.extension().is_some_and(|x| x == "toml"))
                .collect();
            files.sort();
            for f in files {
                texts.push(std::fs::read_to_string(f).unwrap());
            }
        }
        texts
    }

    fn same(text: &str) {
        let fast = parse_game_pack(text);
        let probed = parse_game_pack_probed(text);
        assert_eq!(
            format!("{fast:?}"),
            format!("{probed:?}"),
            "routes disagree on:\n{text}"
        );
    }

    /// splitmix64: a fixed stream, so a failure reproduces.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        }
        fn below(&mut self, n: usize) -> usize {
            (self.next() % n as u64) as usize
        }
    }

    #[test]
    fn routes_agree_on_the_shipped_and_fixture_packs() {
        for text in corpus() {
            same(&text);
        }
    }

    #[test]
    fn routes_agree_on_truncations() {
        for text in corpus() {
            let stride = (text.len() / 400).max(1);
            for end in (0..=text.len()).step_by(stride) {
                if text.is_char_boundary(end) {
                    same(&text[..end]);
                }
            }
            let mut at = 0;
            for line in text.split_inclusive('\n') {
                at += line.len();
                same(&text[..at]);
            }
        }
    }

    #[test]
    fn routes_agree_on_line_edits() {
        const VALUES: &[&str] = &[
            "0", "-1", "2", "\"x\"", "[]", "true", "1e999", "nan", "[1.0]",
        ];
        for text in corpus() {
            let lines: Vec<&str> = text.lines().collect();
            for i in 0..lines.len() {
                let rest = |skip: usize| {
                    lines
                        .iter()
                        .enumerate()
                        .filter(|(j, _)| *j != skip)
                        .map(|(_, l)| *l)
                        .collect::<Vec<_>>()
                        .join("\n")
                };
                same(&rest(i));
                let mut dup = lines.clone();
                dup.insert(i, lines[i]);
                same(&dup.join("\n"));
                if let Some(eq) = lines[i].find('=') {
                    for v in VALUES {
                        let mut edited = lines.clone();
                        let line = format!("{}= {v}", &lines[i][..eq]);
                        edited[i] = &line;
                        same(&edited.join("\n"));
                    }
                }
            }
        }
    }

    #[test]
    fn routes_agree_on_version_spellings() {
        for text in corpus() {
            for (from, to) in [
                ("version = 1", "version = 2"),
                ("version = 1", "version = 0"),
                ("version = 1", "version = \"1\""),
                ("version = 1", "version = 1\nschemaVersion = 1"),
                ("version = 1", "schemaVersion = 1"),
                ("schemaVersion = 1", "version = 1"),
                ("schemaVersion = 1", "schemaVersion = 2"),
                ("schemaVersion = 1", "schemaVersion = 1\nversion = 1"),
                ("[meta]", "[meta]\nextra = 1"),
            ] {
                if text.contains(from) {
                    same(&text.replacen(from, to, 1));
                }
            }
        }
    }

    #[test]
    fn routes_agree_on_random_byte_edits() {
        let mut rng = Rng(0x7E3F_0DA5);
        const SPLICES: &[&str] = &[
            "\n", "[", "]", "=", "\"", "#", ".", "-", "9", " ", "\u{e9}", "{}",
        ];
        for text in corpus() {
            for _ in 0..400 {
                let mut s = text.clone();
                for _ in 0..1 + rng.below(3) {
                    let mut at = rng.below(s.len() + 1);
                    while !s.is_char_boundary(at) {
                        at -= 1;
                    }
                    match rng.below(3) {
                        0 => {
                            s.insert_str(at, SPLICES[rng.below(SPLICES.len())]);
                        }
                        1 if at < s.len() => {
                            s.remove(at);
                        }
                        _ => {
                            let mut to = (at + 1 + rng.below(12)).min(s.len());
                            while !s.is_char_boundary(to) {
                                to += 1;
                            }
                            s.replace_range(at..to, SPLICES[rng.below(SPLICES.len())]);
                        }
                    }
                }
                same(&s);
            }
        }
    }
}
