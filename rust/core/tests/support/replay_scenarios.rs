use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, Pose2d};
use tempo_core::follower::ChassisSpeeds;
use tempo_core::portable_math::PortableMath;

use super::planning_scenarios::Scenario;

pub fn route(case: &Scenario, replanning: bool) -> Value {
    let pack = parse_game_pack(&case.pack).unwrap();
    let extension = case.footprint.extension;
    let segments: Vec<_> = case.targets.iter().enumerate().map(|(index, target)| {
        let mut leg = json!({
            "target": [target.x_m, target.y_m],
            "constraints": [case.limits[0], case.limits[1], case.limits[2], 0.0, 0.0,
                case.limits[5], case.heading.max_angular_velocity_rad_s, case.heading.max_angular_acceleration_rad_s2],
            "rotation": {
                "startHeadingRad": case.heading.start_heading_rad,
                "faceTravel": case.heading.face_travel,
                "keyframes": case.heading.keyframes.iter().map(|k| json!([k.at_fraction, k.angle_rad, k.max_turn_rate_rad_s])).collect::<Vec<_>>()
            },
            "runBefore": [], "runDuring": ["visit"], "runAfter": [], "triggers": [],
            "followBase": if case.differential { "DIFFERENTIAL" } else { "TRAJECTORY" },
            "followScalar": 0.0, "followTrackM": 0.6,
            "curveStyle": if case.straight { "STRAIGHT" } else { "SMOOTH" },
            "noNarrowTurns": case.heading.no_narrow_turns,
            "extension": [extension.front_m, extension.back_m, extension.left_m, extension.right_m],
            "timeoutS": 12.0,
        });
        if index > 0 {
            leg["junction"] = if case.caps[index - 1] == 0.0 {
                json!({"type": "stop"})
            } else {
                json!({"type": "smooth", "fraction": (case.caps[index - 1] / case.limits[0]).min(1.0)})
            };
        }
        if let Some([min_x, min_y, max_x, max_y]) = case.keep_in {
            leg["keepIn"] = json!([{"type":"rect", "minX":min_x, "minY":min_y, "maxX":max_x, "maxY":max_y}]);
        }
        if let Some((terrain, target)) = case.crossing {
            let mut crossing = json!({"id": pack.terrain[terrain as usize].obstacle.id,
                "allowanceM":0.0, "capMps":case.crossing_speed});
            if let Some((point, heading)) = target {
                crossing["target"] = json!({"xM":point.x_m, "yM":point.y_m, "headingRad":heading});
            }
            leg["crossings"] = json!([crossing]);
        }
        if (case.seed + index as u64) % 4 == 1 && !case.differential {
            leg["aims"] = json!([{"kind":"TOWARD_POINT", "x":pack.length_m * 0.5,
                "y":pack.width_m * 0.5, "atFraction":0.25, "turnRateRadS":1.5}]);
        }
        leg
    }).collect();
    let mut route = json!({
        "originAlliance": "BLUE",
        "startPose": [case.start.x_m, case.start.y_m, case.heading.start_heading_rad],
        "avoidZoneMask": case.avoid_mask.to_string(),
        "config": {
            "robotRadiusM": case.footprint.circumradius_m(), "obstacleMarginM": case.margin,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {"enabled":replanning, "trackingErrorThresholdM":0.25,
                "minIntervalS":0.1, "blendDurationS":0.25, "asyncReplan":false},
            "translationTolM":0.05, "rotationTolRad":0.05,
            "preplanAhead":if case.seed % 2 == 0 { 0 } else { 2 },
            "followerLatencyS":if case.seed % 5 == 0 { 0.06 } else { 0.0 },
            "maxAngularVelocityRadS":case.heading.max_angular_velocity_rad_s,
            "maxAngularAccelerationRadS2":case.heading.max_angular_acceleration_rad_s2,
            "footprint":case.footprint.vertices.iter().map(|p| [p.x_m, p.y_m]).collect::<Vec<_>>(),
            "footprintPlainCircle":false, "planningMode":"replay"
        },
        "segments": segments
    });
    if let Some([x, y, xx, yy]) = case.avoid {
        route["customAvoidRects"] = json!([{"minX":x,"minY":y,"maxX":xx,"maxY":yy}]);
    }
    route
}

fn tick(runtime: &mut AutoRuntime, pose: Pose2d, now: f64) -> Result<ChassisSpeeds, String> {
    for _ in 0..64 {
        if let AutoTick::Command(command) = runtime.tick(pose, now, AutoTickInputs::default()) {
            runtime.notify_blocking_done(now);
            return Ok(command);
        }
    }
    Err("runtime re-entry did not converge".into())
}

pub fn check(case: &Scenario) -> Result<u64, String> {
    let mut digest = 0xcbf2_9ce4_8422_2325u64;
    for replanning in [false, true] {
        let text = route(case, replanning).to_string();
        let build = || {
            let (config, start, segments) = route_from_json(&text).unwrap();
            AutoRuntime::new(
                Arc::new(parse_game_pack(&case.pack).unwrap()),
                config,
                start,
                segments,
                Alliance::Blue,
            )
        };
        let mut pair = [build(), build()];
        let mut pose = Pose2d::new(
            case.start.x_m,
            case.start.y_m,
            case.heading.start_heading_rad,
        );
        let mut previous_index = 0;
        let mut visited = vec![false; case.targets.len()];
        let mut completed = false;
        let mut held_pose = pose;
        let ticks = (case.targets.len() * 12 + 10) * 50;
        let mut previous = ChassisSpeeds::ZERO;
        for frame in 0..ticks {
            let now = frame as f64 * 0.02;
            let missing = (50..56).contains(&frame) || (210..240).contains(&frame);
            if frame == 120 {
                held_pose = pose;
            }
            if (120..190).contains(&frame) {
                pose = held_pose;
            }
            if (65..70).contains(&frame) {
                pose.y_m += (frame - 64) as f64 * 0.08;
            }
            if frame == 100 {
                pose.x_m += 0.9;
            }
            let measured = if missing {
                Pose2d::new(f64::NAN, pose.y_m, pose.theta_rad)
            } else {
                pose
            };
            let before_replans = pair[0].replan_stats().0;
            let before_phase = pair[0].phase();
            let a = tick(&mut pair[0], measured, now)?;
            let b = tick(&mut pair[1], measured, now)?;
            let words = |c: ChassisSpeeds| [c.vx_mps, c.vy_mps, c.omega_rad_ps].map(f64::to_bits);
            if words(a) != words(b)
                || pair[0].phase() != pair[1].phase()
                || pair[0].current_segment_index() != pair[1].current_segment_index()
                || pair[0].missed_segments() != pair[1].missed_segments()
                || pair[0].skipped_segments() != pair[1].skipped_segments()
            {
                return Err(format!(
                    "runtime determinism at frame {frame}, replanning={replanning}: {a:?} / {b:?}; segment {:?}/{:?}; reference {:?}/{:?}; plans {:?}/{:?}",
                    pair[0].current_segment_index(), pair[1].current_segment_index(),
                    pair[0].expected_pose(now), pair[1].expected_pose(now),
                    pair[0].planned_poses(2), pair[1].planned_poses(2)
                ));
            }
            if ![a.vx_mps, a.vy_mps, a.omega_rad_ps]
                .iter()
                .all(|v| v.is_finite())
            {
                return Err(format!("runtime nonfinite command at frame {frame}: {a:?}"));
            }
            // a frame without a pose slows the command toward rest within
            // the leg's limits; it never speeds it up
            if missing
                && (a.vx_mps.hypot_p(a.vy_mps) > previous.vx_mps.hypot_p(previous.vy_mps) + 1e-12
                    || a.omega_rad_ps.abs() > previous.omega_rad_ps.abs() + 1e-12)
            {
                return Err(format!(
                    "runtime missing pose produced motion at frame {frame}: {previous:?} -> {a:?}"
                ));
            }
            previous = a;
            let events = pair[0].drain_fired();
            if events != pair[1].drain_fired() {
                return Err(format!("runtime event determinism at frame {frame}"));
            }
            for event in events {
                if event.kind == AutoFiredKind::RunDuring {
                    let index = event.segment as usize;
                    if visited[index] {
                        return Err(format!("runtime repeated leg {index}"));
                    }
                    visited[index] = true;
                }
            }
            let runtime = &pair[0];
            let index = runtime.current_segment_index();
            if index > previous_index && before_phase == AutoPhase::Driving {
                let missed = runtime.missed_segments().contains(&(previous_index as u32));
                let skipped = runtime
                    .skipped_segments()
                    .contains(&(previous_index as u32));
                if missing && !missed && !skipped {
                    return Err(format!("runtime arrived without a pose at frame {frame}"));
                }
                let target = case.targets[previous_index];
                if !missing
                    && !missed
                    && !skipped
                    && (measured.x_m - target.x_m).hypot_p(measured.y_m - target.y_m) > 0.250001
                {
                    return Err(format!(
                        "runtime arrived outside handover tolerance at frame {frame}"
                    ));
                }
            }
            let (replans, at, _) = runtime.replan_stats();
            if replans > before_replans && at == now && !missing {
                if let Some(start) = runtime.planned_poses(2).first() {
                    if (start.x_m - measured.x_m).hypot_p(start.y_m - measured.y_m) > 1e-8 {
                        return Err(format!(
                            "replan origin at frame {frame}: {start:?} != {measured:?}"
                        ));
                    }
                }
            }
            if index < previous_index {
                return Err(format!(
                    "runtime regressed from leg {previous_index} to {index}"
                ));
            }
            previous_index = index;
            if let Some(fault) = runtime.fault() {
                return Err(format!("runtime fault: {fault}"));
            }
            for word in words(a)
                .into_iter()
                .chain([index as u64, u64::from(runtime.is_complete())])
            {
                digest = (digest ^ word).wrapping_mul(0x100_0000_01b3);
            }
            if runtime.is_complete() {
                for (index, seen) in visited.iter().enumerate() {
                    if !seen && !runtime.skipped_segments().contains(&(index as u32)) {
                        return Err(format!("runtime dropped leg {index}"));
                    }
                }
                completed = true;
                break;
            }
            if !missing && !(120..190).contains(&frame) {
                if let Some(next) = runtime.expected_pose(now + 0.02) {
                    pose = next;
                }
            }
        }
        if !completed {
            return Err(format!(
                "runtime exceeded all leg timeouts, replanning={replanning}"
            ));
        }
    }
    Ok(digest)
}
