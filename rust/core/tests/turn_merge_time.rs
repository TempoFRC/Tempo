//! Complete-route duration against master c6a6a942 and integration 82cf582a
//! over speed and acceleration sweeps at physical and preferred clearances.
//! Cases include the shipped trench departure, seeded detours and arbitrary
//! three-target routes. Baseline data is read at runtime.

use serde_json::Value;
use std::{path::PathBuf, sync::Arc};
use tempo_core::{
    field::{parse_game_pack, Alliance, Point2d, RobotExtension, RobotFootprint},
    follower::{FollowerGains, FollowerKind},
    replanner::{ReplanSettings, Replanner, ReplannerConfig},
    rotation::HeadingSpec,
    spline::SegmentMode,
    trajectory::TrajectoryConstraints,
};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn cases() -> Vec<(Point2d, ReplannerConfig)> {
    let request: Value = serde_json::from_str(
        &std::fs::read_to_string(
            root().join("tests/fixtures/planning/trenchDepartureRequest.json"),
        )
        .unwrap(),
    )
    .unwrap();
    let pack = Arc::new(
        parse_game_pack(
            &std::fs::read_to_string(root().join("assets/fields/rebuilt-2026.toml")).unwrap(),
        )
        .unwrap(),
    );
    let xy =
        |value: &Value| Point2d::new(value["x"].as_f64().unwrap(), value["y"].as_f64().unwrap());
    let vertices = request["footprint"]["vertices"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| Point2d::new(v[0].as_f64().unwrap(), v[1].as_f64().unwrap()))
        .collect();
    let targets: Vec<_> = request["targets"]
        .as_array()
        .unwrap()
        .iter()
        .map(xy)
        .collect();
    let cfg = ReplannerConfig {
        pack: Arc::clone(&pack),
        alliance: Alliance::Blue,
        robot_radius_m: 0.583716647869495,
        obstacle_margin_m: 0.0,
        robot_footprint: Some(RobotFootprint::new(vertices, RobotExtension::none()).unwrap()),
        constraints: TrajectoryConstraints {
            max_velocity_mps: request["constraints"]["max_velocity_mps"].as_f64().unwrap(),
            max_acceleration_mps2: request["constraints"]["max_acceleration_mps2"]
                .as_f64()
                .unwrap(),
            max_centripetal_mps2: request["constraints"]["max_centripetal_mps2"]
                .as_f64()
                .unwrap(),
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        },
        gains: FollowerGains::defaults(),
        heading: HeadingSpec {
            max_angular_velocity_rad_s: request["max_angular_velocity_rad_s"].as_f64().unwrap(),
            max_angular_acceleration_rad_s2: request["max_angular_acceleration_rad_s2"]
                .as_f64()
                .unwrap(),
            ..HeadingSpec::hold(0.0)
        },
        end_position: *targets.last().unwrap(),
        settings: ReplanSettings::default(),
        avoid_zone_mask: pack.default_avoid_mask(),
        custom_obstacles: vec![],
        keep_in: vec![],
        cross_order: vec![],
        terrain_cross_speed_mps: vec![],
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.0,
        curve_mode: SegmentMode::Smooth,
        via_points: targets[..targets.len() - 1].to_vec(),
        via_speed_caps: vec![],
        leg_curve_modes: vec![],
        boundary_tangents: [None; 2],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    };
    let mut cases = vec![(xy(&request["start"]), cfg.clone())];
    let mut seed = 0x6c2f_3157_aa94_851du64;
    let mut random = |lo: f64, hi: f64| {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((seed >> 11) as f64 / ((1u64 << 53) as f64))
    };
    for index in 0..48 {
        let mut cfg = cfg.clone();
        let start;
        if index < 24 {
            start = Point2d::new(random(1.0, 3.2), random(0.6, 1.0));
            cfg.via_points = vec![
                Point2d::new(random(7.5, 10.5), random(1.1, 2.8)),
                Point2d::new(random(7.0, 10.0), random(5.0, 7.4)),
            ];
            cfg.end_position = Point2d::new(random(7.0, 10.0), random(3.0, 4.5));
        } else {
            start = Point2d::new(random(0.7, 15.8), random(0.7, 7.4));
            cfg.via_points = (0..2)
                .map(|_| Point2d::new(random(0.7, 15.8), random(0.7, 7.4)))
                .collect();
            cfg.end_position = Point2d::new(random(0.7, 15.8), random(0.7, 7.4));
        }
        if index % 4 == 1 {
            cfg.via_speed_caps = vec![0.0, f64::INFINITY];
        }
        if index % 4 == 2 {
            cfg.constraints.start_velocity_mps = 0.4;
            cfg.constraints.end_velocity_mps = 0.3;
            cfg.constraints.max_steer_rate_radps = 2.0;
        }
        cases.push((start, cfg));
    }
    cases
}

fn sweep(margin: f64) -> Vec<Option<f64>> {
    let mut durations = Vec::new();
    for (from, mut cfg) in cases() {
        cfg.obstacle_margin_m = margin;
        for velocity in [
            0.5,
            0.75,
            1.0,
            1.2,
            1.5,
            2.0,
            2.5,
            3.0,
            4.0,
            5.041605988309895,
            6.0,
            8.0,
        ] {
            for acceleration in [0.25, 0.5, 1.0, 2.0, 4.0, 10.791000000000002] {
                cfg.constraints.max_velocity_mps = velocity;
                cfg.constraints.max_acceleration_mps2 = acceleration;
                durations.push(Replanner::plan_route(&cfg, from).map(|p| p.duration_s()));
            }
        }
    }
    durations
}

#[test]
fn speed_and_acceleration_sweep_never_slower_than_master() {
    let actual = sweep(0.0);
    if let Ok(output) = std::env::var("TEMPO_TURN_SWEEP_OUT") {
        std::fs::write(output, serde_json::to_string(&actual).unwrap()).unwrap();
    }
    let fixture: Value = serde_json::from_str(
        &std::fs::read_to_string(root().join("tests/fixtures/planning/turnMergeMaster.json"))
            .unwrap(),
    )
    .unwrap();
    assert_eq!(
        fixture["baseline_commit"],
        "c6a6a94207d1537da20983d9138408c335b4a474"
    );
    let baseline: Vec<Option<f64>> =
        serde_json::from_value(fixture["durations_s"].clone()).unwrap();
    assert_eq!(actual.len(), baseline.len());
    let mut improved = 0;
    for (index, (actual, baseline)) in actual.iter().zip(&baseline).enumerate() {
        match (actual, baseline) {
            (Some(actual), Some(baseline)) => {
                assert!(
                    actual <= &(baseline + 1e-6),
                    "case {}, velocity {}, acceleration {}: {actual} > {baseline}",
                    index / 72,
                    (index / 6) % 12,
                    index % 6
                );
                improved += usize::from(actual < &(baseline - 1e-6));
            }
            _ => assert_eq!(actual, baseline, "reachability at sample {index}"),
        }
    }
    assert!(improved > 0, "the sweep must exercise accepted merges");
    assert!(
        actual[59].unwrap() < baseline[59].unwrap() - 0.14,
        "the default trench departure must retain its drive-time improvement"
    );
}

#[test]
fn margin_speed_and_acceleration_sweep_never_slower_than_integration() {
    let actual = sweep(0.1);
    if let Ok(output) = std::env::var("TEMPO_MARGIN_SWEEP_OUT") {
        std::fs::write(output, serde_json::to_string(&actual).unwrap()).unwrap();
    }
    let fixture: Value = serde_json::from_str(
        &std::fs::read_to_string(root().join("tests/fixtures/planning/turnMergeIntegration.json"))
            .unwrap(),
    )
    .unwrap();
    assert_eq!(
        fixture["baseline_commit"],
        "82cf582abe42ad6843d653e3210aa2c35a43bb57"
    );
    let baseline: Vec<Option<f64>> =
        serde_json::from_value(fixture["durations_s"].clone()).unwrap();
    assert_eq!(actual.len(), baseline.len());
    for (index, (actual, baseline)) in actual.iter().zip(&baseline).enumerate() {
        match (actual, baseline) {
            (Some(actual), Some(baseline)) => assert!(
                actual <= &(baseline + 1e-6),
                "case {}, velocity {}, acceleration {}: {actual} > {baseline}",
                index / 72,
                (index / 6) % 12,
                index % 6
            ),
            _ => assert_eq!(actual, baseline, "reachability at sample {index}"),
        }
    }
    assert!(actual[59].unwrap() < baseline[59].unwrap() - 0.14);
}

#[test]
fn repeated_start_keeps_the_same_low_cap_profile() {
    let (from, mut config) = cases().remove(0);
    for margin in [0.0, 0.1, 0.25] {
        config.obstacle_margin_m = margin;
        for velocity in [0.5, 1.2, 1.5, 5.041605988309895] {
            for acceleration in [0.5, 2.0, 10.791000000000002] {
                config.constraints.max_velocity_mps = velocity;
                config.constraints.max_acceleration_mps2 = acceleration;
                let mut clean = config.clone();
                clean.via_points.remove(0);
                let (repeated, times) =
                    Replanner::plan_route_cached_with_waypoints(&config, from, None).unwrap();
                let (clean, clean_times) =
                    Replanner::plan_route_cached_with_waypoints(&clean, from, None).unwrap();
                assert_eq!(&times[1..], &clean_times);
                assert_eq!(times[0], times[1]);
                assert_eq!(repeated.duration_s(), clean.duration_s());
                for sample in 0..=200 {
                    let at = repeated.duration_s() * sample as f64 / 200.0;
                    assert_eq!(repeated.sample(at), clean.sample(at));
                }
            }
        }
    }
}

#[test]
#[ignore]
fn trench_departure_measurements() {
    let output = std::env::var("TEMPO_TURN_PATH_OUT")
        .expect("TEMPO_TURN_PATH_OUT names the measurement file");
    let (from, mut config) = cases().remove(0);
    let mut records = Vec::new();
    for margin in [0.0, 0.1] {
        config.obstacle_margin_m = margin;
        for velocity in [0.5, 1.2, 1.5, 5.041605988309895] {
            config.constraints.max_velocity_mps = velocity;
            let (plan, times) =
                Replanner::plan_route_cached_with_waypoints(&config, from, None).unwrap();
            let samples: Vec<_> = (0..=4000)
                .filter_map(|i| {
                    let time = plan.duration_s() * i as f64 / 4000.0;
                    if time > times[2] {
                        return None;
                    }
                    let s = plan.sample(time);
                    Some([
                        time,
                        s.position.x_m,
                        s.position.y_m,
                        s.velocity.dx_m,
                        s.velocity.dy_m,
                        s.acceleration.dx_m,
                        s.acceleration.dy_m,
                        s.arc_length_m,
                        s.velocity.magnitude(),
                    ])
                })
                .collect();
            records.push(
                serde_json::json!({"obstacle_margin_m": margin,"max_velocity_mps":velocity,
            "duration_s":plan.duration_s(),"length_m":plan.arc_length_m(),
            "waypoint_times_s":times,"leg2_samples":samples}),
            );
        }
    }
    std::fs::write(output, serde_json::to_string(&records).unwrap()).unwrap();
}

#[test]
fn merged_trench_departure_keeps_the_preferred_obstacle_clearance() {
    let (from, mut config) = cases().remove(0);
    config.obstacle_margin_m = 0.1;
    let plan = Replanner::plan_route(&config, from).unwrap();
    let vertices = config
        .robot_footprint
        .as_ref()
        .unwrap()
        .effective_vertices();
    let (hard, _) = config
        .pack
        .planning_sets(config.alliance, config.avoid_zone_mask, 0);
    let (lo, hi) = config.pack.coordinate_bounds();
    let mut gap = f64::INFINITY;
    for i in 0..=10000 {
        let sample = plan.sample(plan.duration_s() * i as f64 / 10000.0);
        let placed: Vec<_> = vertices
            .iter()
            .map(|p| Point2d::new(sample.position.x_m + p.x_m, sample.position.y_m + p.y_m))
            .collect();
        gap = gap.min(tempo_core::geometry::outline_box_clearance(&placed, lo, hi));
        for obstacle in &hard {
            gap = gap.min(tempo_core::geometry::outline_shape_clearance(
                &placed,
                &obstacle.shape,
            ));
        }
    }
    assert!(gap >= config.obstacle_margin_m - 1e-4, "clearance {gap}");
}

#[test]
fn constant_heading_narrow_scheduling_preserves_the_timed_departure() {
    let (from, mut config) = cases().remove(0);
    for margin in [0.0, 0.1] {
        config.obstacle_margin_m = margin;
        for velocity in [0.5, 1.2, 1.5, 5.041605988309895] {
            config.constraints.max_velocity_mps = velocity;
            for acceleration in [0.5, 2.0, 10.791000000000002] {
                config.constraints.max_acceleration_mps2 = acceleration;
                config.heading.no_narrow_turns = false;
                let ordinary = Replanner::plan_route(&config, from).unwrap();
                config.heading.no_narrow_turns = true;
                let held = Replanner::plan_route(&config, from).unwrap();
                assert_eq!(held.duration_s(), ordinary.duration_s());
                for i in 0..=1000 {
                    let time = held.duration_s() * i as f64 / 1000.0;
                    assert_eq!(held.sample(time), ordinary.sample(time));
                    assert_eq!(held.angular_velocity_at(time), 0.0);
                }
            }
        }
    }
}
