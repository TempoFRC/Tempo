// rust/core/tests/blue_side_cross_regression.rs
//
// Symptom-framed regression for a blue-side collision on a flipped-alliance
// run: a `.cross("bumpFar", meters(0))` directive that forces routing through a
// mirror-copy terrain from anywhere. Three surfaces resolve a crossed id to
// every copy sharing it rather than to the named/first-authored index alone:
// cross_mask, via-anchoring (`best_copy_for_leg`), and speed_zones. All three
// are required for a flipped-alliance run through mirrored terrain to stay
// clear of the wrong-side copy and respect its speed cap.
//
// this is an external integration test built from the crate's public API, so it
// stands on its own as a symptom-named regression artifact.
// `flipped_run_cross_anchors_to_near_copy` and
// `crossing_speed_cap_applies_to_mirror_copy` (both in replanner.rs's own test
// module) pin the same mechanism from the inside.

use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, Point2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;
use tempo_core::traversal::Crossing;

/// One authored ("bumpFar"-style) terrain block at x in [3,5], y in [3,5] on
/// a mirror-symmetric 16m x 8m field. Under `symmetry="mirror"` this derives
/// a second copy at x in [11,13] (x' = 16 - x) sharing the same id: the
/// "named copy vs. actually-traversed copy" shape under test.
const BUMP_FAR_MIRROR_PACK: &str = r#"
[meta]
name="T"
year=2026
version=1
[field]
lengthM=16.0
widthM=8.0
origin="alwaysBlue"
symmetry="mirror"
[[terrain]]
id="bumpFar"
shape="rectangle"
minM=[3.0,3.0]
maxM=[5.0,5.0]
"#;

#[test]
fn blue_side_hitting_flipped_cross_stays_on_near_side_and_speed_capped() {
    let pack = Arc::new(parse_game_pack(BUMP_FAR_MIRROR_PACK).unwrap());
    assert_eq!(
        pack.terrain.len(),
        2,
        "expected authored + mirror-derived copy"
    );

    // the named ("authored") index is always the first (blue) copy, which is
    // what every binding's `.cross("bumpFar", ...)` resolves to
    // (tempo_pack_terrain_index_by_id first-match semantics).
    let named_idx = pack.terrain_index_by_id("bumpFar").unwrap() as u32;

    // the reported directive routes through bumpFar from anywhere, including a
    // flipped/red-side run, where the leg the robot drives crosses the mirror
    // copy (x in [11,13]) rather than the named blue copy the id was authored
    // against.
    let config = ReplannerConfig {
        pack: pack.clone(),
        alliance: Alliance::Red,
        robot_radius_m: 0.2,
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
        gains: FollowerGains::defaults(),
        heading: HeadingSpec::hold(0.0),
        end_position: Point2d::new(9.0, 4.0),
        settings: ReplanSettings::default(),
        avoid_zone_mask: 0,
        custom_obstacles: vec![],
        keep_in: vec![],
        cross_order: vec![Crossing {
            terrain_index: named_idx,
            allowance_m: 0.0,
            anchor: true,
            target: None,
        }],
        // A 1.0 m/s cap on the "bumpFar" directive, same shape as the
        // production TerrainConfigs cap wrappers fill at the named index.
        terrain_cross_speed_mps: vec![1.0],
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

    // Red-side run: both endpoints right of the field center (x=8), the
    // straight leg passes through the red (mirror-derived) copy [11,13]x[3,5].
    let traj =
        Replanner::plan_route(&config, Point2d::new(15.0, 4.0)).expect("plan should succeed");

    let mut min_x = f64::INFINITY;
    let mut entered_mirror_copy = false;
    let mut max_speed_in_copy = 0.0_f64;
    for i in 0..=400 {
        let t = traj.duration_s() * i as f64 / 400.0;
        let state = traj.sample(t);
        min_x = min_x.min(state.position.x_m);
        let in_copy = state.position.x_m >= 11.5
            && state.position.x_m <= 12.5
            && state.position.y_m >= 3.0
            && state.position.y_m <= 5.0;
        if in_copy {
            entered_mirror_copy = true;
            let speed = (state.velocity.dx_m.powi(2) + state.velocity.dy_m.powi(2)).sqrt();
            max_speed_in_copy = max_speed_in_copy.max(speed);
        }
    }

    // (a) No wrong-side excursion: the route stays on the near (red) side of
    // the field midline (x >= 8.0) rather than detouring across the whole field
    // to anchor a via on the far-side (blue, named) copy, which would put the
    // robot in the path of blue-side obstacles a correct plan never routes
    // near.
    assert!(
        min_x >= 8.0,
        "blue-side-hitting regression: route excursed to x={min_x:.2}; cross \
         anchored to the wrong-side (named) copy instead of the copy the leg \
         actually traverses"
    );
    assert!(
        entered_mirror_copy,
        "route never entered the traversed (mirror) copy: test setup invalid"
    );

    // (b) Speed cap honored on the copy crossed, as well as on the named one.
    assert!(
        max_speed_in_copy <= 1.0 + 0.05,
        "blue-side-hitting regression: speed inside the traversed copy was \
         {max_speed_in_copy:.2} m/s; the 1.0 m/s crossing cap was not applied \
         to the mirror copy"
    );
}
