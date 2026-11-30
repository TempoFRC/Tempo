//! A fixed-seed corpus of plans on the shipped 2026 pack, planned once
//! without a plan cache and twice with one, in point mode and with a held,
//! rotating and travel-facing 0.88 m square. The three plans of each query
//! must agree to the last bit, and the bits of every route (or of its
//! absence) fold into one digest compared with `EXPECTED_DIGEST`.
//!
//! A change to the planner that moves any route moves the digest. The
//! failure prints the new value; a change that is meant to move routes
//! replaces the constant by hand, in the commit that names the behavior.

use tempo_core::field::{parse_game_pack, Alliance, Point2d, RobotExtension, RobotFootprint};
use tempo_core::pathfinding::{find_path_with_footprint_cached, PlanGraphCache, PlannedPath};
use tempo_core::visibility_graph::SweepHeading;

/// the FNV-1a digest of the corpus's routes.
const EXPECTED_DIGEST: u64 = 0x546b_f5a5_46f1_11b5;

/// queries per clearance model
const QUERIES: usize = 60;

/// FNV-1a over 64-bit words
struct Digest(u64);

impl Digest {
    fn word(&mut self, word: u64) {
        for byte in word.to_le_bytes() {
            self.0 ^= u64::from(byte);
            self.0 = self.0.wrapping_mul(0x100_0000_01b3);
        }
    }

    fn route(&mut self, route: &Option<PlannedPath>) {
        match route {
            None => self.word(u64::MAX),
            Some(route) => {
                self.word(route.waypoints.len() as u64);
                for w in &route.waypoints {
                    self.word(w.x_m.to_bits());
                    self.word(w.y_m.to_bits());
                }
                self.word(route.total_distance_m.to_bits());
            }
        }
    }
}

#[test]
fn shipped_pack_routes_match_their_digest_cached_or_not() {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("shipped pack");
    let pack = parse_game_pack(&text).expect("shipped pack parses");
    let (lo, hi) = pack.coordinate_bounds();
    let half = 0.44;
    let square = RobotFootprint::new(
        vec![
            Point2d::new(-half, -half),
            Point2d::new(half, -half),
            Point2d::new(half, half),
            Point2d::new(-half, half),
        ],
        RobotExtension::none(),
    )
    .expect("square footprint");
    let models: [(f64, Option<&RobotFootprint>, SweepHeading); 5] = [
        (0.45, None, SweepHeading::Travel),
        (0.622, None, SweepHeading::Travel),
        (
            square.circumradius_m(),
            Some(&square),
            SweepHeading::Hold(0.0),
        ),
        (
            square.circumradius_m(),
            Some(&square),
            SweepHeading::Rotating {
                start_rad: 0.0,
                targets_rad: vec![std::f64::consts::FRAC_PI_2],
            },
        ),
        (square.circumradius_m(), Some(&square), SweepHeading::Travel),
    ];
    let mut state: u64 = 0x7e3b_0d1f;
    let mut next = || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (state >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut digest = Digest(0xcbf2_9ce4_8422_2325);
    for (radius, footprint, sweep) in &models {
        let cache = PlanGraphCache::new();
        for query in 0..QUERIES {
            let mut point = || {
                Point2d::new(
                    lo.x_m + next() * (hi.x_m - lo.x_m),
                    lo.y_m + next() * (hi.y_m - lo.y_m),
                )
            };
            let (start, end) = (point(), point());
            let plan = |cache: Option<&PlanGraphCache>| {
                find_path_with_footprint_cached(
                    &pack,
                    start,
                    end,
                    Alliance::Blue,
                    *radius,
                    0,
                    0,
                    &[],
                    &[],
                    *footprint,
                    sweep,
                    cache,
                )
            };
            let uncached = plan(None);
            for pass in 0..2 {
                assert_eq!(
                    plan(Some(&cache)),
                    uncached,
                    "{sweep:?} r {radius}, query {query} pass {pass}: {start:?} -> {end:?}"
                );
            }
            digest.route(&uncached);
        }
    }
    assert_eq!(
        digest.0, EXPECTED_DIGEST,
        "the corpus's routes moved; digest {:#018x}",
        digest.0
    );
}
