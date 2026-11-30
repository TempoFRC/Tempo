//! A junction passed at speed hands the robot to the next leg's plan while
//! the robot is within the arrival tolerance of the waypoint. Where the
//! arriving plan still turns onto the junction's shared tangent inside that
//! tolerance, the robot's motion and the next plan's first reference
//! velocity point different ways, and the commands, which change by no more
//! than the leg's acceleration a loop, trail a reference that accelerates at
//! that same limit for the whole of its ramp.
//!
//! The route is a ten-leg auto on the Field pack whose fourth leg arrives at
//! its junction moving east and turns through 81 degrees in its last 5 cm to
//! leave north-west at 0.59 m/s. Handed over on the tolerance, the robot
//! steps 0.84 m/s onto the fifth leg's plan and stands 0.41 m behind its
//! reference by the end of that leg's ramp.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TURNING_ARRIVAL: &str = r#"{"avoidZoneMask":"0","config":{"followerLatencyS":0.0,"footprint":[[-0.44,-0.44],[0.44,-0.44],[0.44,0.44],[-0.44,0.44]],"footprintPlainCircle":false,"gains":[3.0,0.0,0.1,4.0,0.0,0.1],"maxAngularVelocityRadS":10.774082542378444,"outputAngularAccelerationRadS2":28.34237166123131,"preplanAhead":2,"replan":{"asyncReplan":false,"blendDurationS":0.25,"enabled":true,"minIntervalS":0.1,"trackingErrorThresholdM":0.25},"robotRadiusM":0.6222539674441618,"rotationTolRad":0.0523,"translationTolM":0.05},"originAlliance":"BLUE","runtimeAlliance":"RED","startPose":[8.164213162064135,3.2208158897724832,2.549424418971459],"segments":[
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":true,"keyframes":[],"startHeadingRad":2.549424418971459},"runAfter":[],"runBefore":[],"runDuring":[],"target":[6.5641307914163285,1.8907887514071577],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[[1.0,-1.0079344898907987,null]],"startHeadingRad":-2.448100422172423},"runAfter":[],"runBefore":[],"runDuring":[],"target":[8.854790171870233,2.9867283711666013],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[],"startHeadingRad":-1.0079344898907987},"runAfter":[],"runBefore":[],"runDuring":[],"target":[2.695161196197366,3.5708813915069504],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"junction":{"fraction":1.0,"type":"smooth"},"rotation":{"faceTravel":false,"keyframes":[],"startHeadingRad":-1.0079344898907987},"runAfter":[],"runBefore":[],"runDuring":[],"target":[5.794162515199657,2.7082107800192814],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"junction":{"fraction":1.0,"type":"smooth"},"rotation":{"faceTravel":true,"keyframes":[],"startHeadingRad":-1.0079344898907987},"runAfter":[],"runBefore":[],"runDuring":[],"target":[12.127177257379904,1.7344159632734204],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[[1.0,2.860777743428723,null]],"startHeadingRad":-0.15256986562333263},"runAfter":[],"runBefore":[],"runDuring":[],"target":[15.357383876790516,0.6356477797876219],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"junction":{"fraction":1.0,"type":"smooth"},"rotation":{"faceTravel":false,"keyframes":[[1.0,-1.7407199995588691,null]],"startHeadingRad":2.860777743428723},"runAfter":[],"runBefore":[],"runDuring":[],"target":[12.381281156786535,2.247629664282403],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[],"startHeadingRad":-1.7407199995588691},"runAfter":[],"runBefore":[],"runDuring":[],"target":[8.919703434662011,4.817317768109076],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"junction":{"fraction":1.0,"type":"smooth"},"rotation":{"faceTravel":false,"keyframes":[],"startHeadingRad":-1.7407199995588691},"runAfter":[],"runBefore":[],"runDuring":[],"target":[13.866946500692453,6.405128092737515],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":true,"keyframes":[],"startHeadingRad":-1.7407199995588691},"runAfter":[],"runBefore":[],"runDuring":[],"target":[8.113805880853194,3.313394503585837],"triggers":[]}
]}"#;

const FAST_JUNCTION: &str = r#"{"avoidZoneMask":"0","config":{"followerLatencyS":0.0,"footprint":[[-0.44,-0.44],[0.44,-0.44],[0.44,0.44],[-0.44,0.44]],"footprintPlainCircle":false,"gains":[3.0,0.0,0.1,4.0,0.0,0.1],"maxAngularVelocityRadS":10.774082542378444,"outputAngularAccelerationRadS2":28.34237166123131,"preplanAhead":2,"replan":{"asyncReplan":false,"blendDurationS":0.25,"enabled":true,"minIntervalS":0.1,"trackingErrorThresholdM":0.25},"robotRadiusM":0.6222539674441618,"rotationTolRad":0.0523,"translationTolM":0.05},"originAlliance":"BLUE","runtimeAlliance":"RED","startPose":[13.89100879937735,3.9912343201634695,-1.075120775795844],"segments":[
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[],"startHeadingRad":-1.075120775795844},"runAfter":[],"runBefore":[],"runDuring":[],"target":[9.441166464438167,5.753016140143428],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[],"startHeadingRad":-1.075120775795844},"runAfter":[],"runBefore":[],"runDuring":[],"target":[13.533639257036647,0.8447873269174284],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":true,"keyframes":[],"startHeadingRad":-1.075120775795844},"runAfter":[],"runBefore":[],"runDuring":[],"target":[14.892398418987513,6.275103516770475],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[[1.0,-1.8078572228526986,null]],"startHeadingRad":1.3256131379751355},"runAfter":[],"runBefore":[],"runDuring":[],"target":[8.449744958103723,6.492012908949469],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"junction":{"fraction":1.0,"type":"smooth"},"rotation":{"faceTravel":false,"keyframes":[[1.0,-2.971426921735892,null]],"startHeadingRad":-1.8078572228526986},"runAfter":[],"runBefore":[],"runDuring":[],"target":[2.7892610376646942,5.740663024577015],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[[1.0,-1.9819018230705774,null]],"startHeadingRad":-2.971426921735892},"runAfter":[],"runBefore":[],"runDuring":[],"target":[1.7446513569870508,0.8992230535939789],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[],"startHeadingRad":-1.9819018230705774},"runAfter":[],"runBefore":[],"runDuring":[],"target":[7.627023944835951,2.396054216183333],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"junction":{"fraction":1.0,"type":"smooth"},"rotation":{"faceTravel":false,"keyframes":[[1.0,-2.352361274104914,null]],"startHeadingRad":-1.9819018230705774},"runAfter":[],"runBefore":[],"runDuring":[],"target":[9.337061025942683,1.49915659057903],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"junction":{"fraction":1.0,"type":"smooth"},"rotation":{"faceTravel":true,"keyframes":[],"startHeadingRad":-2.352361274104914},"runAfter":[],"runBefore":[],"runDuring":[],"target":[8.140163547357112,4.544455664912878],"triggers":[]},
    {"constraints":[4.5,6.0,8.0,0.0,0.0,0.0],"curveStyle":"SMOOTH","followBase":"TRAJECTORY","followScalar":0.0,"hasUntil":false,"rotation":{"faceTravel":false,"keyframes":[],"startHeadingRad":1.9452806991008436},"runAfter":[],"runBefore":[],"runDuring":[],"target":[12.91096398255423,2.638306078124332],"triggers":[]}
]}"#;

fn let_background_finish() {
    let deadline = Instant::now() + Duration::from_secs(600);
    while tempo_core::worker_pool::outstanding() + tempo_core::worker_pool::running() > 0
        && Instant::now() < deadline
    {
        std::thread::sleep(Duration::from_micros(50));
    }
}

/// The largest step (m/s) between the reference velocities of two
/// consecutive loops across a change of leg made moving, and the largest
/// distance (m) between the robot and its reference, over the route driven
/// by a robot that moves exactly as commanded.
fn drive(pack: &str, route: &str) -> (f64, f64) {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let toml = std::fs::read_to_string(root.join(pack)).expect("pack");
    let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
    let (mut config, start_pose, segments) = route_from_json(route).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    let (translation, rotation) = (
        config.default_translation_tolerance_m,
        config.default_rotation_tolerance_rad,
    );
    let mut runtime = AutoRuntime::new(pack, config, start_pose, segments, Alliance::Red);
    let_background_finish();
    runtime.warm();
    let_background_finish();
    let start = runtime.runtime_start_pose();
    let mut sim = SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 42,
        },
    );
    let (mut pose, mut t) = (start, 0.0);
    let (mut step, mut gap) = (0.0_f64, 0.0_f64);
    let mut last: Option<(usize, (f64, f64))> = None;
    while t <= 40.0 && !runtime.is_complete() {
        let command = loop {
            match runtime.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => runtime.notify_blocking_done(t),
            AutoPhase::Driving => {
                let arrived = runtime.current_segment_target().is_some_and(|target| {
                    (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= translation
                        && runtime
                            .current_target_heading_rad()
                            .map_or(true, |heading| {
                                tempo_core::field::wrap_pi(pose.theta_rad - heading).abs()
                                    <= rotation
                            })
                });
                if arrived {
                    runtime.notify_segment_arrived_by_tolerance(t);
                }
            }
            _ => {}
        }
        runtime.drain_fired();
        let_background_finish();
        if runtime.phase() == AutoPhase::Driving {
            if let Some(state) = runtime.current_target_state(t) {
                let leg = runtime.current_segment_index();
                let velocity = (state.velocity.dx_m, state.velocity.dy_m);
                gap = gap.max((state.position.x_m - pose.x_m).hypot(state.position.y_m - pose.y_m));
                if let Some((before, was)) = last {
                    if before != leg && velocity.0.hypot(velocity.1) > 1e-9 {
                        step = step.max((velocity.0 - was.0).hypot(velocity.1 - was.1));
                    }
                }
                last = Some((leg, velocity));
            }
        }
        let stepped = sim.step(command);
        pose = stepped.true_pose;
        t = stepped.t_s;
    }
    assert!(runtime.is_complete(), "the auto ended at {t} s");
    (step, gap)
}

/// The acceleration limit of every leg of the route is 6 m/s^2, so one loop
/// moves a command by 0.12 m/s and the two loops a join's velocity step is
/// given by 0.24 m/s. A reference that also slows into the junction along
/// its way adds to that; 0.5 m/s is twice the join's step.
#[test]
fn a_junction_passed_at_speed_hands_over_within_the_joins_velocity_step() {
    let (step, gap) = drive(
        "tests/fixtures/planning/fields/rebuilt2026Field.toml",
        TURNING_ARRIVAL,
    );
    assert!(
        step <= 0.5,
        "the reference stepped {step} m/s at a junction"
    );
    assert!(gap <= 0.2, "the robot stood {gap} m from its reference");
}

/// A robot passing a junction at 3.9 m/s covers 7.9 cm a loop, more than the
/// 5 cm arrival tolerance, so the loop its next leg is planned on finds it
/// 5.7 cm from the waypoint, along the junction's tangent. The plan made
/// from there leaves along that tangent as one made inside the tolerance
/// does. The route is a ten-leg auto on the shipped pack whose fifth leg,
/// planned from there without the tangent, left 21 degrees off the robot's
/// motion, a step of 1.5 m/s at that speed, and the robot stood 0.15 m from
/// its reference.
#[test]
fn a_junction_passed_faster_than_the_tolerance_a_loop_keeps_its_tangent() {
    let (step, gap) = drive("assets/fields/rebuilt-2026.toml", FAST_JUNCTION);
    assert!(
        step <= 0.5,
        "the reference stepped {step} m/s at a junction"
    );
    assert!(gap <= 0.1, "the robot stood {gap} m from its reference");
}
