//! bit-level parity of the two preview exports between the native build and
//! the wasm32 package.
//!
//! run natively, this computes `plan_preview` and `plan_preview_routed` on
//! fixed inputs and checks both are deterministic. With
//! `TEMPO_PREVIEW_DUMP=<path>` it also writes those inputs and the f64 bit
//! patterns of both outputs as JSON; `tests/wasmPreviewParity.mjs` replays
//! the inputs through a wasm-pack `nodejs` package and compares the bits.
//! every f64 is carried as its 16-hex-digit IEEE-754 pattern, so a one-ULP
//! difference in a libm port or an optimizer rewrite fails the comparison.

#![allow(clippy::disallowed_methods)]

use serde_json::{json, Value};
use wasm::{plan_preview, plan_preview_routed, plan_preview_routed_with_waypoints, PackHandle};

/// A 20 x 20 m field with one wall at x in [9, 11], y in [4, 16]: every route
/// from the west half to the east half detours, so the routed cases exercise
/// pathfinding as well as the spline.
const PACK_TOML: &str = r#"
[meta]
name = "Walled"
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

const ROBOT_RADIUS_M: f64 = 0.3;

/// routed requests: a swerve route with a stop-delimited group, vias, a fixed
/// and a facing keyframe and a footprint with an extension; a tank route.
fn routed_requests() -> Vec<Value> {
    let mut requests = vec![
        json!({
            "alliance": 0,
            "start": {"x": 2.0, "y": 10.0, "heading": 0.3},
            "targets": [
                {"x": 6.0, "y": 3.0, "speed_cap_mps": 0.0},
                {"x": 14.0, "y": 3.0, "vias": [[10.0, 2.0]], "speed_cap_mps": 1.5},
                {"x": 18.0, "y": 10.0, "straight": true}
            ],
            "constraints": {"max_velocity_mps": 3.5, "max_acceleration_mps2": 2.5,
                            "max_centripetal_mps2": 2.0,
                            "start_velocity_mps": 0.0, "end_velocity_mps": 0.5},
            "drivetrain": 0,
            "track_m": 0.0,
            "samples": 240,
            "keyframes": [
                {"seg": 1, "at": 0.5, "angle": 1.2, "turn_rate": 3.0},
                {"seg": 3, "at": 1.0, "aim": [18.0, 14.0]}
            ],
            "footprint": {"vertices": [[-0.45, -0.4], [0.45, -0.4], [0.45, 0.4], [-0.45, 0.4]],
                          "extension": {"front_m": 0.2}}
        }),
        json!({
            "alliance": 1,
            "start": {"x": 2.0, "y": 10.0, "heading": 0.0},
            "targets": [{"x": 18.0, "y": 10.0}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0,
                            "max_centripetal_mps2": 2.0},
            "drivetrain": 1,
            "track_m": 0.6,
            "samples": 200
        }),
    ];
    for margin in [0.0, 0.1, 0.25] {
        requests.push(json!({
            "alliance": 0,
            "start": {"x": 2.0, "y": 2.0, "heading": 0.0},
            "targets": [{"x": 14.0, "y": 2.0}],
            "constraints": {"max_velocity_mps": 4.0, "max_acceleration_mps2": 3.0,
                "max_centripetal_mps2": 8.1},
            "drivetrain": 0, "track_m": 0.0, "samples": 401,
            "mecanum": {"strafe_efficiency": 0.8, "turn_radius_m": 0.5, "mecanum_margin": margin},
            "keyframes": [{"seg": 1, "at": 0.2, "until": 0.8, "aim": [8.0, 19.0], "turn_rate": 2.0}]
        }));
    }
    requests.push(json!({
        "alliance": 0,
        "start": {"x": 3.0, "y": 3.0, "heading": 0.0},
        "targets": [{"x": 11.0, "y": 11.0}],
        "constraints": {"max_velocity_mps": 4.0, "max_acceleration_mps2": 3.0,
            "max_centripetal_mps2": 8.1},
        "drivetrain": 0, "track_m": 0.0, "samples": 401,
        "mecanum": {"strafe_efficiency": 0.8, "turn_radius_m": 0.5},
        "keyframes": [{"seg": 1, "at": 0.0, "aim": [3.0, 19.0],
            "turn_rate": 8.0, "reactive": true}]
    }));
    for mode in 0..4 {
        for stopped in [false, true] {
            let mut request = json!({
                "alliance": 0,
                "start": {"x": 2.0, "y": 10.0, "heading": -0.25},
                "targets": if stopped {
                    json!([
                        {"x": 6.0, "y": 3.0, "speed_cap_mps": 0.0},
                        {"x": 14.0, "y": 3.0, "speed_cap_mps": 1.0},
                        {"x": 18.0, "y": 10.0, "straight": true, "speed_cap_mps": 0.0}
                    ])
                } else { json!([{"x": 18.0, "y": 10.0}]) },
                "constraints": {"max_velocity_mps": 3.5, "max_acceleration_mps2": 2.5,
                    "max_centripetal_mps2": 2.0, "end_velocity_mps": 0.5},
                "drivetrain": u8::from(mode == 3), "track_m": 0.6, "samples": 240
            });
            if mode == 1 {
                request["keyframes"] =
                    json!([{"seg": 1, "at": 0.5, "angle": 1.2, "turn_rate": 3.0}]);
            } else if mode == 2 {
                request["keyframes"] =
                    json!([{"seg": 1, "at": 0.5, "aim": [18.0, 14.0], "turn_rate": 3.0}]);
            }
            requests.push(request);
        }
    }
    for aim in [false, true] {
        requests.push(json!({
            "alliance": 0,
            "start": {"x": 7.0, "y": 16.5, "heading": 0.0},
            "targets": [{"x": 13.0, "y": 16.5, "no_narrow_turns": true}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0,
                "max_centripetal_mps2": 2.0},
            "max_angular_velocity_rad_s": 2.0,
            "max_angular_acceleration_rad_s2": 4.0,
            "keyframes": if aim {
                json!([{"seg": 1, "at": 1.0, "aim": [13.0, 19.0]}])
            } else {
                json!([{"seg": 1, "at": 1.0, "angle": std::f64::consts::FRAC_PI_2}])
            },
            "footprint": {"vertices": [[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]},
            "drivetrain": 0, "track_m": 0.0, "samples": 401
        }));
    }
    let mut limited = requests[0].clone();
    limited["targets"][1]["constraints"] = json!({
        "max_velocity_mps": 1.0, "max_acceleration_mps2": 0.5,
        "max_centripetal_mps2": 1.2
    });
    requests.push(limited);
    let mut angular = requests[0].clone();
    angular["max_angular_velocity_rad_s"] = json!(1.5);
    angular["max_angular_acceleration_rad_s2"] = json!(0.8);
    requests.push(angular);
    for margin in [0.0, 0.12] {
        let mut request = requests[0].clone();
        request["obstacle_margin_m"] = json!(margin);
        requests.push(request);
    }
    // a route that ends moving into the next one under the wall, its speed
    // negotiated against the next one's first plan, and the next one
    // entered moving, along its way and 30 degrees off it
    let next = json!({
        "alliance": 0,
        "start": {"x": 8.0, "y": 2.0, "heading": 0.0},
        "targets": [{"x": 14.0, "y": 2.0}, {"x": 18.0, "y": 6.0}],
        "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0,
            "max_centripetal_mps2": 2.0},
        "drivetrain": 0, "track_m": 0.0, "samples": 240
    });
    requests.push(json!({
        "alliance": 0,
        "start": {"x": 2.0, "y": 10.0, "heading": 0.0},
        "targets": [{"x": 8.0, "y": 2.0}],
        "constraints": {"max_velocity_mps": 3.5, "max_acceleration_mps2": 2.5,
            "max_centripetal_mps2": 2.0},
        "drivetrain": 0, "track_m": 0.0, "samples": 240,
        "flow_out": {"cap_mps": 2.5, "next": next}
    }));
    for (vx, vy) in [(2.0, 0.0), (1.7320508075688772, -1.0)] {
        let mut entered = next.clone();
        entered["entry"] = json!({"velocity": [vx, vy], "omega": 0.0, "heading": 0.0});
        requests.push(entered);
    }
    requests
}

/// `plan_preview` arguments, keyed by parameter name so the node replay can
/// spread them positionally without a second copy of the values.
fn preview_args() -> Vec<Value> {
    let mut cases = vec![
        json!({
            "xs": [1.0, 5.0, 9.0, 13.0],
            "ys": [4.0, 6.0, 2.0, 4.0],
            "max_velocity_mps": 4.0,
            "max_acceleration_mps2": 3.0,
            "max_centripetal_mps2": 3.0,
            "samples": 240,
            "modes": [0, 1, 0],
            "tx": [],
            "ty": [],
            "start_heading_rad": 0.25,
            "start_velocity_mps": 0.5,
            "end_velocity_mps": 1.0,
            "drivetrain": 0,
            "track_m": 0.0,
            "kf_seg": [1, 3],
            "kf_at": [0.5, 1.0],
            "kf_angle": [1.25, 0.0],
            "kf_turn": [2.0, 4.0],
            "kf_is_facing": [0, 1],
            "kf_aim_x": [0.0, 13.0],
            "kf_aim_y": [0.0, 8.0]
        }),
        json!({
            "xs": [1.0, 8.0, 15.0],
            "ys": [4.0, 5.0, 4.0],
            "max_velocity_mps": 4.0,
            "max_acceleration_mps2": 3.0,
            "max_centripetal_mps2": 3.0,
            "samples": 120,
            "modes": [],
            "tx": [0.0, 1.0, 0.0],
            "ty": [0.0, 0.25, 0.0],
            "start_heading_rad": 0.0,
            "start_velocity_mps": 0.0,
            "end_velocity_mps": 0.0,
            "drivetrain": 1,
            "track_m": 0.6,
            "kf_seg": [],
            "kf_at": [],
            "kf_angle": [],
            "kf_turn": [],
            "kf_is_facing": [],
            "kf_aim_x": [],
            "kf_aim_y": []
        }),
    ];
    for mode in 0..4 {
        for count in [2, 240] {
            let mut args = cases[0].clone();
            args["samples"] = json!(count);
            args["drivetrain"] = json!(u8::from(mode == 3));
            args["track_m"] = json!(0.6);
            if mode == 0 || mode == 3 {
                for key in [
                    "kf_seg",
                    "kf_at",
                    "kf_angle",
                    "kf_turn",
                    "kf_is_facing",
                    "kf_aim_x",
                    "kf_aim_y",
                ] {
                    args[key] = json!([]);
                }
            } else if mode == 1 {
                args["kf_is_facing"] = json!([0, 0]);
            }
            cases.push(args);
        }
    }
    cases
}

fn f64s(value: &Value, key: &str) -> Vec<f64> {
    value[key]
        .as_array()
        .unwrap_or_else(|| panic!("{key} must be an array"))
        .iter()
        .map(|v| {
            v.as_f64()
                .unwrap_or_else(|| panic!("{key} must hold numbers"))
        })
        .collect()
}

fn u32s(value: &Value, key: &str) -> Vec<u32> {
    f64s(value, key).into_iter().map(|v| v as u32).collect()
}

fn u8s(value: &Value, key: &str) -> Vec<u8> {
    f64s(value, key).into_iter().map(|v| v as u8).collect()
}

fn f64_at(value: &Value, key: &str) -> f64 {
    value[key]
        .as_f64()
        .unwrap_or_else(|| panic!("{key} must be a number"))
}

fn run_preview(args: &Value) -> Vec<f64> {
    plan_preview(
        &f64s(args, "xs"),
        &f64s(args, "ys"),
        f64_at(args, "max_velocity_mps"),
        f64_at(args, "max_acceleration_mps2"),
        f64_at(args, "max_centripetal_mps2"),
        f64_at(args, "samples"),
        &u8s(args, "modes"),
        &f64s(args, "tx"),
        &f64s(args, "ty"),
        f64_at(args, "start_heading_rad"),
        f64_at(args, "start_velocity_mps"),
        f64_at(args, "end_velocity_mps"),
        f64_at(args, "drivetrain") as u8,
        f64_at(args, "track_m"),
        &u32s(args, "kf_seg"),
        &f64s(args, "kf_at"),
        &f64s(args, "kf_angle"),
        &f64s(args, "kf_turn"),
        &u8s(args, "kf_is_facing"),
        &f64s(args, "kf_aim_x"),
        &f64s(args, "kf_aim_y"),
    )
    .unwrap_or_else(|_| panic!("plan_preview must succeed on the parity inputs"))
}

fn run_routed(handle: &PackHandle, request: &Value) -> Vec<f64> {
    plan_preview_routed(handle, &request.to_string())
        .unwrap_or_else(|_| panic!("plan_preview_routed must succeed on the parity inputs"))
}

fn bits(values: &[f64]) -> Vec<String> {
    values
        .iter()
        .map(|v| format!("{:016x}", v.to_bits()))
        .collect()
}

fn offset_target_crossings() -> Value {
    let source = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap();
    let pack = source
        .replace("minM = [4.1, 4.65]\nmaxM = [5.18, 6.45]", "minM = [4.061, 4.628]\nmaxM = [5.19, 6.485]\nmirrorH = \"bumpRight\"")
        .replace("[[terrain]]\nid = \"bumpRight\"\nshape = \"rectangle\"\nminM = [4.1, 1.6]\nmaxM = [5.18, 3.42]\n", "");
    assert!(pack.contains("mirrorH"));
    let handle =
        PackHandle::new(&pack, 0.56).unwrap_or_else(|_| panic!("crossing pack must parse"));
    let mut cases = Vec::new();
    for red in [false, true] {
        let point = |x, y| {
            if red {
                (16.541 - x, 8.0693 - y)
            } else {
                (x, y)
            }
        };
        let start = point(2.686, 2.717);
        let first = point(7.752, 4.571);
        let end = point(6.243, 5.69);
        let target = point(4.626, 2.51);
        let request = json!({
            "alliance": u8::from(red),
            "start": {"x": start.0, "y": start.1, "heading": 0.0},
            "targets": [
                {"x": first.0, "y": first.1, "cross": [{"id": "bumpRight", "target": {"xM": target.0, "yM": target.1}}]},
                {"x": end.0, "y": end.1}
            ],
            "constraints": {"max_velocity_mps": 2.0, "max_acceleration_mps2": 2.0, "max_centripetal_mps2": 2.0},
            "samples": 4000
        });
        let samples = run_routed(&handle, &request);
        assert_eq!(bits(&samples), bits(&run_routed(&handle, &request)));
        let mut nearest = f64::INFINITY;
        for sample in samples.chunks_exact(5) {
            let p = point(sample[1], sample[2]);
            assert!(p.1 >= 2.50, "crossing hook at {p:?}");
            nearest = nearest.min((p.0 - 4.626).hypot(p.1 - 2.51));
        }
        assert!(nearest < 0.005, "target miss: {nearest}");
        let last = &samples[samples.len() - 5..];
        assert!((last[1] - end.0).hypot(last[2] - end.1) < 1e-8);
        cases.push(json!({"request": request, "bits": bits(&samples)}));
    }
    json!({"pack_toml": pack, "robot_radius_m": 0.56, "cases": cases})
}

/// routes from and to points parked against the shipped pack's obstacles,
/// where the edges out of the band are held no deeper than the end stands.
/// A point robot of 0.51 m behind the tower, where no corner node stands,
/// goes both ways through a slide-out node, placed with arithmetic and
/// square roots alone; a held 0.88 m square leaves the trench cap it
/// overlaps by 3 cm, its depth read against the outline's hull. The wasm32
/// build must put every sample on the native bits.
fn parked_routes() -> Value {
    let pack = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap();
    let radius = 0.51;
    let handle = PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("the pack must parse"));
    let behind = (0.5625, 3.75);
    let open = (3.47, 0.67);
    let square = json!({"vertices": [[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]});
    let requests = [
        (behind, open, None),
        (open, behind, None),
        ((4.6, 7.2), (8.0, 5.5), Some(square)),
    ];
    let mut cases = Vec::new();
    for (start, goal, footprint) in requests {
        let mut request = json!({
            "alliance": 0,
            "start": {"x": start.0, "y": start.1, "heading": 0.0},
            "targets": [{"x": goal.0, "y": goal.1}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.5,
                            "max_centripetal_mps2": 2.0},
            "samples": 400
        });
        let point = footprint.is_none();
        if let Some(footprint) = footprint {
            request["footprint"] = footprint;
        }
        let samples = run_routed(&handle, &request);
        assert!(!samples.is_empty());
        assert_eq!(bits(&samples), bits(&run_routed(&handle, &request)));
        if point {
            // the route runs along the slide line through the parked end,
            // past the tower's end (y 3.1 to 4.4)
            let slides = samples.as_chunks::<5>().0.iter().any(|sample| {
                (sample[1] - behind.0).abs() < 1e-6 && (sample[2] < 3.0 || sample[2] > 4.5)
            });
            assert!(
                slides,
                "{start:?}: no sample on the slide line past the tower"
            );
        }
        cases.push(json!({"request": request, "bits": bits(&samples)}));
    }
    json!({"pack_toml": pack, "robot_radius_m": radius, "cases": cases})
}

/// routes between the shipped pack's towers, depots and walls at the
/// 0.622 m radius, where the field bounds hold every corner node the reach
/// off the wall. A point robot 0.21 m off the wall behind the tower goes
/// down the tower's back through an arc node at its own wall distance, and
/// a held 0.88 m square turned 45 degrees reaches a goal between the red
/// tower, the red depot and the wall through an arc node past the bounds.
/// The wasm32 build must put every sample on the native bits.
fn wall_band_routes() -> Value {
    let pack = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap();
    let radius = 0.622;
    let handle = PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("the pack must parse"));
    let square = json!({"vertices": [[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]});
    let turned = std::f64::consts::FRAC_PI_4;
    let reach = 0.44 * std::f64::consts::SQRT_2;
    let requests = [
        ((0.2065, 4.9245), (0.9748, 2.9336), 0.0, None),
        ((13.6956, 2.9607), (16.5118, 2.9168), turned, Some(square)),
    ];
    let mut cases = Vec::new();
    for (start, goal, heading, footprint) in requests {
        let mut request = json!({
            "alliance": 0, "obstacle_margin_m": 0.0,
            "start": {"x": start.0, "y": start.1, "heading": heading},
            "targets": [{"x": goal.0, "y": goal.1}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.5,
                            "max_centripetal_mps2": 2.0},
            "samples": 400
        });
        let point = footprint.is_none();
        if let Some(footprint) = footprint {
            request["footprint"] = footprint;
        }
        let samples = run_routed(&handle, &request);
        assert!(!samples.is_empty());
        assert_eq!(bits(&samples), bits(&run_routed(&handle, &request)));
        // past the ends' own stretch of the band: beside the tower's back
        // (below its top, y 4.4), or beside the red tower's east corner
        // (above the goal)
        let banded = samples.as_chunks::<5>().0.iter().any(|sample| {
            if point {
                sample[1] < radius && sample[2] < 4.4
            } else {
                sample[1] > 16.541 - reach && sample[2] > 3.3
            }
        });
        assert!(banded, "{start:?}: no sample in the wall band");
        cases.push(json!({"request": request, "bits": bits(&samples)}));
    }
    json!({"pack_toml": pack, "robot_radius_m": radius, "cases": cases})
}

/// routes only a plan's last retry finds, and a concave obstacle read by
/// its convex pieces. A point robot of 0.622 m parked against the Field
/// pack's hexagonal hub follows it round at its own distance through
/// contact nodes; a held 0.88 m square turned 45 degrees in the pocket
/// behind the shipped blue tower passes the depot by an outline corner;
/// and a held square parked in a U's notch leaves by its mouth. The wasm32
/// build must put every sample on the native bits.
fn retry_routes() -> Value {
    let read = |path: &str| {
        std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(path))
            .unwrap()
    };
    let field = read("../../tests/fixtures/planning/fields/rebuilt2026Field.toml");
    let shipped = read("../../assets/fields/rebuilt-2026.toml");
    let notch = "[meta]\nname = \"Notch\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 12.0\n\
                 widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n[[obstacles]]\n\
                 id = \"u\"\nshape = \"polygon\"\nverticesM = [[2.0, 2.0], [6.0, 2.0], [6.0, 5.0], \
                 [5.6, 5.0], [5.6, 2.3], [2.4, 2.3], [2.4, 5.0], [2.0, 5.0]]\n"
        .to_string();
    let square = json!({"vertices": [[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]});
    let turned = std::f64::consts::FRAC_PI_4;
    let cases = [
        (field, 0.622, 0, (3.7212, 3.4751), (7.0, 3.0), 0.0, None),
        (
            shipped,
            0.622,
            1,
            (0.3828942091025544, 4.635347955482562),
            (4.123427538614157, 7.9456455101471635),
            turned,
            Some(square.clone()),
        ),
        (notch, 0.622, 0, (3.5, 2.65), (9.0, 6.0), 0.0, Some(square)),
    ];
    let mut dumped = Vec::new();
    for (index, (pack, radius, alliance, start, goal, heading, footprint)) in
        cases.into_iter().enumerate()
    {
        let handle =
            PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("the pack must parse"));
        let mut request = json!({
            "alliance": alliance,
            "start": {"x": start.0, "y": start.1, "heading": heading},
            "targets": [{"x": goal.0, "y": goal.1}],
            "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.5,
                            "max_centripetal_mps2": 2.0},
            "samples": 400
        });
        if let Some(footprint) = footprint {
            request["footprint"] = footprint;
        }
        let samples = run_routed(&handle, &request);
        assert!(!samples.is_empty());
        assert_eq!(bits(&samples), bits(&run_routed(&handle, &request)));
        let points = samples.as_chunks::<5>().0;
        let shows = match index {
            // along the hub's underside at the start's own 0.46 m
            0 => points
                .iter()
                .any(|p| (p[2] - 2.971826).abs() < 1e-5 && p[1] > 4.1 && p[1] < 5.2),
            // past the depot's corner by the outline corner, the square just
            // clear of it
            1 => points
                .iter()
                .any(|p| (p[1] - 0.682).hypot(p[2] - 4.8077) < 0.05),
            // out of the notch's mouth, above the arms
            _ => points
                .iter()
                .any(|p| p[2] > 5.3 && p[1] > 2.4 && p[1] < 5.6),
        };
        assert!(shows, "retry route {index}: {start:?} -> {goal:?}");
        dumped.push(json!({"pack_toml": pack, "robot_radius_m": radius, "request": request, "bits": bits(&samples)}));
    }
    Value::Array(dumped)
}

/// A fixed handoff tangent on the long diagonal keeps the rounded exit
/// from inheriting a corner-sized handle. The robot has a 0.8255 m square
/// bumper, four Kraken X60 FOC motors at 80 A, 6.12 gearing, 2 in wheels,
/// 54 kg mass and 1.1 friction, with hardware-derived angular limits.
fn rounded_diagonal_handoff() -> Value {
    use std::sync::Arc;
    use tempo_core::{
        auto_runtime::prepare_junction_plans,
        field::{parse_game_pack, Alliance, Point2d, RobotExtension, RobotFootprint},
        follower::{FollowerGains, FollowerKind},
        replanner::{ReplanSettings, Replanner, ReplannerConfig},
        rotation::{HeadingSpec, RotationKeyframe},
        spline::SegmentMode,
        trajectory::TrajectoryConstraints,
    };

    let pack_toml = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap();
    let radius = 0.583716647869495;
    let top = 5.041605988309895;
    let grip = 10.791000000000002;
    let omega = 12.759319192572057;
    let alpha = 58.65975075732031;
    let vertices = [
        [0.41275, 0.41275],
        [-0.41275, 0.41275],
        [-0.41275, -0.41275],
        [0.41275, -0.41275],
    ];
    let request = json!({
        "alliance": 0, "start": {"x": 13.796, "y": 4.414, "heading": 0.0},
        "targets": [{"x": 6.673, "y": 4.414}, {"x": 2.638, "y": 1.554}],
        "constraints": {"max_velocity_mps": top, "max_acceleration_mps2": grip,
            "max_centripetal_mps2": grip, "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
        "max_angular_velocity_rad_s": omega, "max_angular_acceleration_rad_s2": alpha,
        "drivetrain": 0, "track_m": 0.0, "samples": 4001,
        "footprint": {"vertices": vertices},
        "keyframes": [{"seg": 1, "at": 1.0, "angle": -0.208},
            {"seg": 2, "at": 1.0, "angle": -2.111}],
    });
    let handle = PackHandle::new(&pack_toml, radius).unwrap();
    let mut receipt = plan_preview_routed_with_waypoints(&handle, &request.to_string()).unwrap();
    let preview = receipt.take_samples();
    let waypoint_times = receipt.take_waypoint_times();
    let pack = Arc::new(parse_game_pack(&pack_toml).unwrap());
    let footprint = RobotFootprint::new(
        vertices.iter().map(|v| Point2d::new(v[0], v[1])).collect(),
        RobotExtension::none(),
    )
    .unwrap();
    let starts = [Point2d::new(13.796, 4.414), Point2d::new(6.673, 4.414)];
    let mut configs: Vec<_> = [(6.673, 4.414, 0.0, -0.208), (2.638, 1.554, -0.208, -2.111)]
        .into_iter()
        .enumerate()
        .map(|(i, (x, y, start_heading, end_heading))| ReplannerConfig {
            pack: Arc::clone(&pack),
            alliance: Alliance::Blue,
            robot_radius_m: radius,
            obstacle_margin_m: tempo_core::clearance_margin::DEFAULT_MARGIN_M,
            robot_footprint: Some(footprint.clone()),
            constraints: TrajectoryConstraints {
                max_velocity_mps: top,
                max_acceleration_mps2: grip,
                max_centripetal_mps2: grip,
                start_velocity_mps: if i == 0 { 0.0 } else { top },
                end_velocity_mps: if i == 0 { top } else { 0.0 },
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            },
            gains: FollowerGains::defaults(),
            heading: HeadingSpec {
                start_heading_rad: start_heading,
                face_travel: false,
                keyframes: vec![RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: end_heading,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                }],
                max_angular_velocity_rad_s: omega,
                max_angular_acceleration_rad_s2: alpha,
                initial_angular_velocity_rad_s: 0.0,
                no_narrow_turns: false,
                planned_aims: Vec::new(),
                rotation_locks: Vec::new(),
                free_heading: false,
                module_speed: None,
            },
            end_position: Point2d::new(x, y),
            settings: ReplanSettings::default(),
            avoid_zone_mask: pack.default_avoid_mask(),
            custom_obstacles: vec![],
            keep_in: vec![],
            cross_order: vec![],
            terrain_cross_speed_mps: vec![],
            follower_kind: FollowerKind::Trajectory,
            track_m: 0.0,
            curve_mode: SegmentMode::Smooth,
            via_points: vec![],
            via_speed_caps: vec![],
            leg_curve_modes: vec![],
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: Some(Vec::new()),
            follower_latency_s: 0.0,
        })
        .collect();
    let prepared = prepare_junction_plans(&mut configs, &starts, &[0.0, top], None);
    let plans: Vec<_> = prepared
        .plans
        .into_iter()
        .enumerate()
        .map(|(i, plan)| {
            plan.map(|p| p.0)
                .unwrap_or_else(|| Replanner::plan_route(&configs[i], starts[i]).unwrap())
        })
        .collect();
    let first = plans[0].duration_s();
    assert_eq!(waypoint_times, [0.0, first, first + plans[1].duration_s()]);
    assert!(
        waypoint_times[2] < 4.6,
        "the short corner handle must not cap the diagonal"
    );
    for sample in preview.chunks_exact(5) {
        let state = if sample[0] <= first {
            plans[0].sample(sample[0])
        } else {
            plans[1].sample(sample[0] - first)
        };
        assert_eq!(
            &sample[1..],
            &[
                state.position.x_m,
                state.position.y_m,
                state.target_heading_rad,
                state.velocity.magnitude()
            ]
        );
    }
    let arrow = preview
        .chunks_exact(5)
        .filter(|s| s[0] < first)
        .min_by(|a, b| {
            let distance =
                |s: &[f64]| (s[1] - 10.250913203442286).powi(2) + (s[2] - 7.02757528933284).powi(2);
            distance(a).total_cmp(&distance(b))
        })
        .unwrap();
    assert!(
        (4.5..5.2).contains(&arrow[4]),
        "diagonal exit speed: {}",
        arrow[4]
    );
    let exit: Vec<_> = preview
        .chunks_exact(5)
        .filter(|s| s[0] < first && (9.8..10.7).contains(&s[1]))
        .collect();
    assert!(exit.len() > 20);
    // a robot already near its top speed may ease off for what is left of the
    // turn
    for pair in exit.windows(2) {
        assert!(
            pair[1][4] + 0.001 >= pair[0][4] || pair[1][4] > 0.95 * top,
            "corner exit must accelerate: {pair:?}"
        );
    }
    json!({"pack_toml": pack_toml, "robot_radius_m": radius, "request": request,
        "bits": bits(&preview), "waypoint_times": waypoint_times})
}

#[test]
fn previews_are_deterministic_and_dump_their_bits_on_request() {
    let handle = PackHandle::new(PACK_TOML, ROBOT_RADIUS_M)
        .unwrap_or_else(|_| panic!("the parity pack must parse"));
    let overlay: Value = serde_json::from_str(&handle.overlay_json()).unwrap();
    assert!(overlay["shapes"]
        .as_array()
        .unwrap()
        .iter()
        .any(|shape| shape["cat"] == "obstacle" && shape["id"] == "wall"));

    let routed: Vec<Value> = routed_requests()
        .into_iter()
        .map(|request| {
            let first = run_routed(&handle, &request);
            let again = run_routed(&handle, &request);
            assert!(!first.is_empty());
            if request["targets"].as_array().unwrap().len() == 1 {
                assert!(
                    first
                        .as_chunks::<5>()
                        .0
                        .iter()
                        .any(|sample| (sample[2] - 10.0).abs() > 5.0),
                    "the wall must force a real detour"
                );
            }
            assert_eq!(
                bits(&first),
                bits(&again),
                "routed preview must be deterministic"
            );
            json!({"request": request, "bits": bits(&first)})
        })
        .collect();
    let preview: Vec<Value> = preview_args()
        .into_iter()
        .map(|args| {
            let first = run_preview(&args);
            let again = run_preview(&args);
            assert!(!first.is_empty());
            assert_eq!(
                bits(&first),
                bits(&again),
                "plan_preview must be deterministic"
            );
            json!({"args": args, "bits": bits(&first)})
        })
        .collect();

    let narrow_routes = shipped_narrow_routes();
    let clear_short_legs = clear_short_legs();
    let narrow = narrow_turns();
    let start_alignment = narrow_start_alignment(&narrow);
    let tied_headings = narrow_tied_headings(&start_alignment);
    let retimed_holds = narrow_retimed_holds(&narrow);
    let crossings = offset_target_crossings();
    let flow = flowing_target_crossings();
    let leg_rotations = extended_trench_rotations();
    let detour_crossings = extended_crossing_detours();
    let bounded_crossings = bounded_crossing_turns();
    let parked = parked_routes();
    let walls = wall_band_routes();
    let retries = retry_routes();
    let diagonal = rounded_diagonal_handoff();
    let trench = trench_departure();
    if let Some(path) = std::env::var_os("TEMPO_PREVIEW_DUMP") {
        let dump = json!({
            "pack_toml": PACK_TOML,
            "robot_radius_m": ROBOT_RADIUS_M,
            "routed": routed,
            "narrow": narrow,
            "narrow_routes": narrow_routes,
            "clear_short_legs": clear_short_legs,
            "start_alignment": start_alignment,
            "tied_headings": tied_headings,
            "retimed_holds": retimed_holds,
            "preview": preview,
            "crossings": crossings,
            "flow": flow,
            "leg_rotations": leg_rotations,
            "detour_crossings": detour_crossings,
            "bounded_crossings": bounded_crossings,
            "parked": parked,
            "walls": walls,
            "retries": retries,
            "runtime_facing": runtime_facing_cases(),
            "runtime_wait": runtime_wait_case(),
            "free_heading": free_heading_case(),
            "diagonal": diagonal,
            "trench": trench,
        });
        std::fs::write(&path, serde_json::to_vec_pretty(&dump).unwrap())
            .unwrap_or_else(|error| panic!("write {}: {error}", path.to_string_lossy()));
    }
}

fn narrow_retimed_holds(narrow: &[Value]) -> Vec<Value> {
    let cases: Value = serde_json::from_str(
        &std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../tests/fixtures/planning/narrowTurns/matchingHolds.json"),
        )
        .unwrap(),
    )
    .unwrap();
    cases
        .as_array()
        .unwrap()
        .iter()
        .map(|case| {
            let request = case["request"].clone();
            let aligned = request["keyframes"][1]["angle"].as_f64().unwrap();
            let mut entry = narrow[0].clone();
            entry["request"] = request.clone();
            entry["robot_radius_m"] = case["robot_radius_m"].clone();
            let handle = PackHandle::new(
                entry["pack_toml"].as_str().unwrap(),
                case["robot_radius_m"].as_f64().unwrap(),
            )
            .unwrap_or_else(|_| panic!("retimed hold pack"));
            let samples = run_routed(&handle, &request);
            assert!((samples[500 * 5 + 3] - aligned).abs() < 1e-9);
            for row in samples.chunks_exact(5) {
                if (4.061..=5.19).contains(&row[1]) {
                    assert!((row[3] - aligned).abs() < 1e-9);
                }
            }
            entry["bits"] = json!(bits(&samples));
            entry
        })
        .collect()
}

fn narrow_tied_headings(alignment: &[Value]) -> Vec<Value> {
    let mut cases = Vec::new();
    for fraction in [0.0, 0.5, 1.0] {
        for enabled in [false, true] {
            let mut entry = alignment[0].clone();
            let request = &mut entry["request"];
            request["targets"][0]["no_narrow_turns"] = json!(enabled);
            request["keyframes"] = json!([
                {"seg": 1, "at": fraction, "angle": 0.0},
                {"seg": 1, "at": fraction, "angle": std::f64::consts::FRAC_PI_2}
            ]);
            let request = request.clone();
            let handle = PackHandle::new(entry["pack_toml"].as_str().unwrap(), 0.6222539674441618)
                .unwrap_or_else(|_| panic!("tied heading pack"));
            let samples = run_routed(&handle, &request);
            // the first sample at or past the keyframe's fraction of the
            // path's distance; fraction 0 is due before translation.
            let rows: Vec<_> = samples.chunks_exact(5).collect();
            let mut along = vec![0.0];
            for pair in rows.windows(2) {
                let step = (pair[1][1] - pair[0][1]).hypot(pair[1][2] - pair[0][2]);
                along.push(along.last().unwrap() + step);
            }
            let total = *along.last().unwrap();
            let index = if fraction == 0.0 {
                rows.len() - 1
            } else {
                along
                    .iter()
                    .position(|&d| d >= fraction * total - 1e-9)
                    .unwrap()
            };
            assert!((rows[index][3] - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
            entry["bits"] = json!(bits(&samples));
            entry["fraction"] = json!(fraction);
            cases.push(entry);
        }
    }
    cases
}

fn narrow_start_alignment(narrow: &[Value]) -> Vec<Value> {
    let empty = r#"
[meta]
name = "Start alignment"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 8
origin = "alwaysBlue"
"#;
    let mut cases = Vec::new();
    for variant in 0..3 {
        for enabled in [false, true] {
            let mut request = narrow[if variant == 2 { 3 } else { 0 }]["request"].clone();
            let pack = if variant == 2 {
                narrow[3]["pack_toml"].as_str().unwrap()
            } else {
                request["start"] = json!({"x": 2.0, "y": 4.0, "heading": 0.0});
                request["targets"][0] = json!({"x": 7.0, "y": 4.0});
                empty
            };
            request["targets"][0]["no_narrow_turns"] = json!(enabled);
            request["keyframes"] =
                json!([{"seg": 1, "at": 0.0, "angle": std::f64::consts::FRAC_PI_2}]);
            if variant == 1 {
                request["keyframes"]
                    .as_array_mut()
                    .unwrap()
                    .push(json!({"seg": 1, "at": 0.5, "angle": 0.0}));
            }
            let radius = 0.6222539674441618;
            let handle = PackHandle::new(pack, radius).unwrap_or_else(|_| panic!("alignment pack"));
            let samples = run_routed(&handle, &request);
            assert!(!samples.is_empty());
            assert!(samples[3].abs() < 1e-9);
            // the quarter turn from rest at the request's caps: up to the
            // rate cap, a cruise there and braking, or a triangle short of it
            let (rate, acceleration) = (
                request["max_angular_velocity_rad_s"].as_f64().unwrap(),
                request["max_angular_acceleration_rad_s2"].as_f64().unwrap(),
            );
            let turn = std::f64::consts::FRAC_PI_2;
            let prefix = if rate * rate >= acceleration * turn {
                2.0 * (turn / acceleration).sqrt()
            } else {
                turn / rate + rate / acceleration
            };
            for row in samples.chunks_exact(5).take_while(|row| row[0] < prefix) {
                assert_eq!(row[1], request["start"]["x"].as_f64().unwrap());
                assert_eq!(row[2], request["start"]["y"].as_f64().unwrap());
            }
            if enabled && variant == 1 {
                // the keyframe at 0.5 is due halfway along the 5 m path, at x = 4.5.
                let past_half = samples.chunks_exact(5).find(|row| row[1] >= 4.5).unwrap();
                assert!(past_half[3].abs() < 1e-9);
            }
            cases.push(
                json!({"pack_toml": pack, "robot_radius_m": radius, "request": request,
                "variant": variant, "bits": bits(&samples)}),
            );
        }
    }
    cases
}

fn narrow_turns() -> Vec<Value> {
    let shipped = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap();
    let corridor = r#"
[meta]
name = "Narrow corridor"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 4
origin = "alwaysBlue"
[[obstacles]]
id = "lower"
shape = "rectangle"
minM = [4, 0]
maxM = [6, 1.5]
[[obstacles]]
id = "upper"
shape = "rectangle"
minM = [4, 2.5]
maxM = [6, 4]
"#;
    let crossing = r#"
[meta]
name = "Inside terrain"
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
    let request = json!({
        "alliance": 0, "start": {"x": 2.5, "y": 7.35, "heading": 0.0},
        "targets": [{"x": 6.3, "y": 7.35, "no_narrow_turns": true}],
        "constraints": {"max_velocity_mps": 5.0, "max_acceleration_mps2": 6.0, "max_centripetal_mps2": 8.1},
        "max_angular_velocity_rad_s": 2.0, "max_angular_acceleration_rad_s2": 4.0,
        "obstacle_margin_m": 0.0,
        "footprint": {"vertices": [[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]]},
        "keyframes": [{"seg": 1, "at": 1.0, "angle": angle}], "samples": 1001
    });
    let mut cases = vec![(shipped.clone(), request.clone())];
    let mut deadline = request.clone();
    deadline["keyframes"][0]["at"] = json!(0.5);
    cases.push((shipped.clone(), deadline));
    let mut sideways = request.clone();
    sideways["start"] = json!({"x": 2.0, "y": 2.0, "heading": angle});
    sideways["targets"][0] = json!({"x": 8.0, "y": 2.0, "no_narrow_turns": true});
    sideways["footprint"]["vertices"] = json!([[-0.2, -0.8], [0.2, -0.8], [0.2, 0.8], [-0.2, 0.8]]);
    cases.push((corridor.to_owned(), sideways));
    let mut inside = request;
    inside["start"] = json!({"x": 5.0, "y": 2.0, "heading": 0.0});
    inside["targets"][0] = json!({"x": 8.0, "y": 2.0, "no_narrow_turns": true,
        "cross": [{"id": "crossing", "target": {"xM": 5.5, "yM": 2.0, "headingRad": angle}}]});
    inside["keyframes"] = json!([]);
    cases.push((crossing.to_owned(), inside));
    let top: Value = serde_json::from_str(
        &std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../tests/fixtures/planning/narrowTurns/topLane.json"),
        )
        .unwrap(),
    )
    .unwrap();
    cases.push((shipped, top["request"].clone()));
    cases.into_iter().map(|(pack, request)| {
        let radius = if request == top["request"] { top["robot_radius_m"].as_f64().unwrap() }
            else { 0.6222539674441618 };
        let handle = PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("narrow pack"));
        let samples = run_routed(&handle, &request);
        assert_eq!(bits(&samples), bits(&run_routed(&handle, &request)));
        assert!(!samples.is_empty());
        json!({"pack_toml": pack, "robot_radius_m": radius, "request": request, "bits": bits(&samples)})
    }).collect()
}

fn bounded_crossing_turns() -> Value {
    let pack = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap();
    let (half_x, half_y) = (0.4128_f64, 0.4636_f64);
    let radius = half_x.hypot(half_y);
    let handle = PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("crossing pack"));
    let mut cases = Vec::new();
    for red in [false, true] {
        let point = |x, y| {
            if red {
                (16.541 - x, 8.0693 - y)
            } else {
                (x, y)
            }
        };
        let angle = |radians| {
            tempo_core::field::wrap_pi(radians + if red { std::f64::consts::PI } else { 0.0 })
        };
        let positions = [
            (7.292, 5.63, -1.821),
            (8.789, 3.307, -0.926),
            (10.314, 7.337, -2.991),
            (7.814, 6.928, 0.164),
            (6.319, 2.186, -3.109),
        ];
        let mut targets: Vec<_> = positions
            .iter()
            .enumerate()
            .map(|(i, &(x, y, _))| {
                let (x, y) = point(x, y);
                let mut target = json!({"x": x, "y": y});
                if i < 4 {
                    target["speed_cap_mps"] = json!(3.815);
                }
                target
            })
            .collect();
        let crossing = point(4.626, 5.559);
        targets[4]["cross"] =
            json!([{"id": "bumpLeft", "target": {"xM": crossing.0, "yM": crossing.1}}]);
        let start = point(2.283, 5.63);
        let keys: Vec<_> = positions
            .iter()
            .enumerate()
            .map(|(i, &(_, _, heading))| json!({"seg": i + 1, "at": 1.0, "angle": angle(heading)}))
            .collect();
        let mut request = json!({
            "alliance": u8::from(red), "start": {"x": start.0, "y": start.1, "heading": angle(1.245)},
            "targets": targets, "keyframes": keys, "samples": 8001,
            "constraints": {"max_velocity_mps": 5.45, "max_acceleration_mps2": 11.56030548349672,
                "max_centripetal_mps2": 22.12155, "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
            "footprint": {"vertices": [[half_x,half_y],[-half_x,half_y],[-half_x,-half_y],[half_x,-half_y]]}
        });
        let mut plain = plan_preview_routed_with_waypoints(&handle, &request.to_string())
            .unwrap_or_else(|_| panic!("uncapped crossing must plan"));
        let plain_times = plain.take_waypoint_times();
        request["max_angular_velocity_rad_s"] = json!(13.792884600811325);
        request["max_angular_acceleration_rad_s2"] = json!(53.90987313620899);
        let mut bounded = plan_preview_routed_with_waypoints(&handle, &request.to_string())
            .unwrap_or_else(|_| panic!("bounded crossing must plan"));
        let times = bounded.take_waypoint_times();
        let samples = bounded.take_samples();
        assert_eq!(times.len(), 6);
        for (actual, expected) in times.iter().zip(&plain_times) {
            assert!(
                (actual - expected).abs() < 1e-8,
                "feasible turns must preserve the translation clock"
            );
        }
        let peak = samples
            .chunks_exact(5)
            .filter(|sample| sample[0] >= times[4])
            .map(|sample| sample[4])
            .fold(0.0_f64, f64::max);
        assert!(peak > 5.4 && peak <= 5.45 + 1e-8);
        let mut previous: Option<(f64, f64)> = None;
        for pair in samples.chunks_exact(5).collect::<Vec<_>>().windows(2) {
            let dt = pair[1][0] - pair[0][0];
            let omega = tempo_core::field::wrap_pi(pair[1][3] - pair[0][3]) / dt;
            assert!(omega.abs() <= 13.792884600811325 + 1e-6);
            if let Some((last, last_dt)) = previous {
                assert!((omega - last).abs() <= 53.90987313620899 * (dt + last_dt) * 0.5 + 1e-6);
            }
            previous = Some((omega, dt));
        }
        assert!(
            tempo_core::field::wrap_pi(samples[samples.len() - 2] - angle(-3.109)).abs() < 1e-9
        );
        cases.push(json!({"request": request, "bits": bits(&samples), "waypoint_times": times}));
    }
    json!({"pack_toml": pack, "robot_radius_m": radius, "cases": cases})
}

fn extended_crossing_detours() -> Value {
    let pack = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap();
    let half = 0.41275_f64;
    let radius = half.hypot(half);
    let handle =
        PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("crossing pack must parse"));
    let mut cases = Vec::new();
    for red in [false, true] {
        let point = |x, y| {
            if red {
                (16.541 - x, 8.0693 - y)
            } else {
                (x, y)
            }
        };
        let angle = |radians| {
            tempo_core::field::wrap_pi(radians + if red { std::f64::consts::PI } else { 0.0 })
        };
        let start = point(6.483, 6.243);
        let positions = [
            (8.774, 2.301),
            (1.167, 2.039),
            (2.693, 6.8),
            (9.421, 7.25),
            (14.698, 2.922),
        ];
        let mut targets: Vec<_> = positions
            .into_iter()
            .enumerate()
            .map(|(i, (x, y))| {
                let (x, y) = point(x, y);
                let mut target = json!({"x": x, "y": y});
                if i < 4 {
                    target["speed_cap_mps"] = json!(3.815);
                }
                target
            })
            .collect();
        targets[0]["constraints"] = json!({"max_velocity_mps": 5.45, "max_acceleration_mps2": 8.847,
            "max_centripetal_mps2": 11.772, "end_velocity_mps": 5.0});
        let crossing = point(4.626, 5.559);
        targets[4]["cross"] =
            json!([{"id": "bumpLeft", "target": {"xM": crossing.0, "yM": crossing.1}}]);
        let request = json!({
            "alliance": u8::from(red), "start": {"x": start.0, "y": start.1, "heading": angle(0.028)},
            "targets": targets, "samples": 4001,
            "constraints": {"max_velocity_mps": 5.45, "max_acceleration_mps2": 8.847,
                "max_centripetal_mps2": 11.772, "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
            "keyframes": [{"seg": 1, "at": 1.0, "angle": angle(-0.847)},
                {"seg": 2, "at": 1.0, "angle": angle(-2.157)},
                {"seg": 3, "at": 0.788, "angle": angle(std::f64::consts::FRAC_PI_2)},
                {"seg": 3, "at": 1.0, "angle": angle(-3.139)}],
            "footprint": {"vertices": [[half,half],[-half,half],[-half,-half],[half,-half]],
                "extension": {"front_m": 0.1}}
        });
        let mut receipt = plan_preview_routed_with_waypoints(&handle, &request.to_string())
            .unwrap_or_else(|_| panic!("extended multi-leg terrain detour must plan, red={red}"));
        let samples = receipt.take_samples();
        let times = receipt.take_waypoint_times();
        assert_eq!(times.len(), 6);
        assert!(times.windows(2).all(|pair| pair[1] > pair[0]));
        assert!(samples.iter().all(|value| value.is_finite()));
        assert!(samples
            .chunks_exact(5)
            .all(|sample| sample[4] >= 0.0 && sample[4] <= 5.45 + 1e-8));
        for ((x, y), time) in positions.into_iter().zip(times.iter().skip(1)) {
            let (x, y) = point(x, y);
            let nearest = samples
                .chunks_exact(5)
                .min_by(|a, b| (a[0] - time).abs().total_cmp(&(b[0] - time).abs()))
                .unwrap();
            assert!(
                (nearest[1] - x).hypot(nearest[2] - y) < 0.03,
                "waypoint miss at {time}"
            );
        }
        let nearest_crossing = samples
            .chunks_exact(5)
            .filter(|sample| sample[0] >= times[4])
            .map(|sample| (sample[1] - crossing.0).hypot(sample[2] - crossing.1))
            .fold(f64::INFINITY, f64::min);
        assert!(
            nearest_crossing < 0.03,
            "required terrain target miss: {nearest_crossing}"
        );
        assert_eq!(bits(&samples), bits(&run_routed(&handle, &request)));
        cases.push(json!({"request": request, "bits": bits(&samples), "waypoint_times": times}));
    }
    json!({"pack_toml": pack, "robot_radius_m": radius, "cases": cases})
}

fn extended_trench_rotations() -> Value {
    let pack = std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap();
    let mut cases = Vec::new();
    for frame_inches in [26.0, 30.0] {
        let half = (frame_inches / 2.0 + 3.25) * 0.0254;
        let radius = half * 2.0_f64.sqrt();
        let handle =
            PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("trench pack must parse"));
        for red in [false, true] {
            let point = |x, y| {
                if red {
                    (16.541 - x, 8.0693 - y)
                } else {
                    (x, y)
                }
            };
            let angle = |radians| {
                if red {
                    tempo_core::field::wrap_pi(radians + std::f64::consts::PI)
                } else {
                    radians
                }
            };
            let start = point(1.628, 7.098);
            let targets: Vec<_> = [
                (2.126, 4.893),
                (6.189, 0.55),
                (2.126, 3.023),
                (3.169, 6.621),
            ]
            .into_iter()
            .enumerate()
            .map(|(i, (x, y))| {
                let (x, y) = point(x, y);
                json!({"x":x,"y":y,"break_before":i >= 2})
            })
            .collect();
            let request = json!({
                "alliance":u8::from(red), "start":{"x":start.0,"y":start.1,"heading":angle(0.0)},
                "targets":targets,
                "keyframes":[{"seg":1,"at":1.0,"angle":angle(-0.003)}, {"seg":4,"at":1.0,"angle":angle(-3.139)}],
                "constraints":{"max_velocity_mps":4.5,"max_acceleration_mps2":12.0,"max_centripetal_mps2":8.1},
                "footprint":{"vertices":[[-half,-half],[half,-half],[half,half],[-half,half]],"extension":{"front_m":0.2}},
                "samples":2001
            });
            let samples = run_routed(&handle, &request);
            let mut receipt = plan_preview_routed_with_waypoints(&handle, &request.to_string())
                .unwrap_or_else(|_| panic!("the extended trench route must plan"));
            assert_eq!(bits(&samples), bits(&receipt.take_samples()));
            let times = receipt.take_waypoint_times();
            assert_eq!(times.len(), 5);
            for sample in samples.chunks_exact(5) {
                if sample[0] >= times[1] && sample[0] <= times[3] {
                    assert!((sample[3] - angle(-0.003)).abs() < 1e-8);
                }
            }
            cases.push(json!({"request":request,"robot_radius_m":radius,"bits":bits(&samples),"waypoint_times":times}));
        }
    }
    json!({"pack_toml":pack,"cases":cases})
}

fn flowing_target_crossings() -> Value {
    let pack = PACK_TOML.replace("[[obstacles]]", "[[terrain]]");
    let handle =
        PackHandle::new(&pack, ROBOT_RADIUS_M).unwrap_or_else(|_| panic!("flow pack must parse"));
    let mut cases = Vec::new();
    for stopped in [false, true] {
        for heading in [false, true] {
            let mut crossing = json!({"id": "wall", "target": {"xM": 10.0, "yM": 10.0}});
            if heading {
                crossing["target"]["headingRad"] = json!(1.0);
            }
            let request = json!({
                "alliance": 0, "start": {"x": 2.0, "y": 10.0, "heading": 0.0},
                "targets": [
                    {"x": 6.0, "y": 10.0, "speed_cap_mps": if stopped {0.0} else {1.0}},
                    {"x": 14.0, "y": 10.0, "cross": [crossing], "speed_cap_mps": if stopped {0.0} else {1.0}},
                    {"x": 18.0, "y": 10.0}
                ],
                "constraints": {"max_velocity_mps": 3.0, "max_acceleration_mps2": 2.0, "max_centripetal_mps2": 2.0},
                "samples": 2001
            });
            let samples = run_routed(&handle, &request);
            for junction in [6.0, 14.0] {
                let nearest = samples
                    .chunks_exact(5)
                    .min_by(|a, b| (a[1] - junction).abs().total_cmp(&(b[1] - junction).abs()))
                    .unwrap();
                assert!((nearest[1] - junction).abs() < 0.02);
                if stopped || heading {
                    assert!(nearest[4] < 0.05, "stopped junction speed {}", nearest[4]);
                } else {
                    assert!(
                        (nearest[4] - 1.0).abs() < 0.03,
                        "flow junction speed {}",
                        nearest[4]
                    );
                }
            }
            cases.push(json!({"request": request, "bits": bits(&samples)}));
        }
    }
    json!({"pack_toml": pack, "robot_radius_m": ROBOT_RADIUS_M, "cases": cases})
}

fn trench_departure() -> Value {
    use serde_json::json;
    use std::sync::Arc;
    use tempo_core::{
        field::{parse_game_pack, Alliance, Point2d, RobotExtension, RobotFootprint},
        follower::{FollowerGains, FollowerKind},
        replanner::{ReplanSettings, Replanner, ReplannerConfig},
        rotation::HeadingSpec,
        spline::SegmentMode,
        trajectory::TrajectoryConstraints,
    };
    use wasm::{plan_preview_routed_with_waypoints, PackHandle};

    let pack_toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    let pack = Arc::new(parse_game_pack(&pack_toml).unwrap());
    let radius = 0.583716647869495;
    let top = 5.041605988309895;
    let grip = 10.791000000000002;
    let omega = 12.759319192572057;
    let alpha = 58.65975075732031;
    let vertices = [
        [0.41275, 0.41275],
        [-0.41275, 0.41275],
        [-0.41275, -0.41275],
        [0.41275, -0.41275],
    ];
    let footprint = RobotFootprint::new(
        vertices.iter().map(|v| Point2d::new(v[0], v[1])).collect(),
        RobotExtension::none(),
    )
    .unwrap();
    let mut cases = Vec::new();
    for margin in [0.0, 0.1] {
        let first_case = cases.len();
        for (name, targets) in [
            (
                "duplicate",
                vec![
                    (2.304, 0.729),
                    (9.574, 1.749),
                    (7.918, 7.061),
                    (7.401, 4.255),
                ],
            ),
            (
                "clean",
                vec![(9.574, 1.749), (7.918, 7.061), (7.401, 4.255)],
            ),
            ("leg2", vec![(9.574, 1.749)]),
            (
                "cap_0_5",
                vec![
                    (2.304, 0.729),
                    (9.574, 1.749),
                    (7.918, 7.061),
                    (7.401, 4.255),
                ],
            ),
            (
                "cap_1_2",
                vec![
                    (2.304, 0.729),
                    (9.574, 1.749),
                    (7.918, 7.061),
                    (7.401, 4.255),
                ],
            ),
            (
                "cap_1_5",
                vec![
                    (2.304, 0.729),
                    (9.574, 1.749),
                    (7.918, 7.061),
                    (7.401, 4.255),
                ],
            ),
            (
                "accel_0_5",
                vec![
                    (2.304, 0.729),
                    (9.574, 1.749),
                    (7.918, 7.061),
                    (7.401, 4.255),
                ],
            ),
        ] {
            let top = match name {
                "cap_0_5" => 0.5,
                "cap_1_2" => 1.2,
                "cap_1_5" => 1.5,
                _ => top,
            };
            let acceleration = if name == "accel_0_5" { 0.5 } else { grip };
            let config = ReplannerConfig {
                pack: Arc::clone(&pack),
                alliance: Alliance::Blue,
                robot_radius_m: radius,
                obstacle_margin_m: margin,
                robot_footprint: Some(footprint.clone()),
                constraints: TrajectoryConstraints {
                    max_velocity_mps: top,
                    max_acceleration_mps2: acceleration,
                    max_centripetal_mps2: grip,
                    start_velocity_mps: 0.0,
                    end_velocity_mps: 0.0,
                    max_steer_rate_radps: 0.0,
                    mecanum: None,
                    drive: None,
                },
                gains: FollowerGains::defaults(),
                heading: HeadingSpec {
                    max_angular_velocity_rad_s: omega,
                    max_angular_acceleration_rad_s2: alpha,
                    ..HeadingSpec::hold(0.0)
                },
                end_position: Point2d::new(targets.last().unwrap().0, targets.last().unwrap().1),
                settings: ReplanSettings::default(),
                avoid_zone_mask: pack.default_avoid_mask(),
                custom_obstacles: vec![],
                keep_in: vec![],
                cross_order: vec![],
                terrain_cross_speed_mps: vec![],
                follower_kind: FollowerKind::Trajectory,
                track_m: 0.0,
                curve_mode: SegmentMode::Smooth,
                via_points: targets[..targets.len() - 1]
                    .iter()
                    .map(|p| Point2d::new(p.0, p.1))
                    .collect(),
                via_speed_caps: vec![],
                leg_curve_modes: vec![],
                boundary_tangents: [None; 2],
                biased_boundaries: [false; 2],
                curve: Some(Vec::new()),
                follower_latency_s: 0.0,
            };
            // the runtime shapes a route of one group before it plans it
            let start = Point2d::new(2.304, 0.729);
            let mut configs = [config];
            let _ = tempo_core::auto_runtime::prepare_junction_plans(
                &mut configs,
                &[start],
                &[0.0],
                None,
            );
            let (core, core_times) =
                Replanner::plan_route_cached_with_waypoints(&configs[0], start, None)
                    .expect("core route");
            let request = json!({
                "alliance":0,"obstacle_margin_m":margin,"start":{"x":2.304,"y":0.729,"heading":0.0},
                "targets":targets.iter().map(|p| json!({"x":p.0,"y":p.1})).collect::<Vec<_>>(),
                "constraints":{"max_velocity_mps":top,"max_acceleration_mps2":acceleration,"max_centripetal_mps2":grip,"start_velocity_mps":0.0,"end_velocity_mps":0.0},
                "max_angular_velocity_rad_s":omega,"max_angular_acceleration_rad_s2":alpha,
                "samples":4001,"footprint":{"vertices":vertices}
            });
            let handle = PackHandle::new(&pack_toml, radius).unwrap();
            let mut receipt =
                plan_preview_routed_with_waypoints(&handle, &request.to_string()).unwrap();
            let preview = receipt.take_samples();
            let times = receipt.take_waypoint_times();
            let stride = wasm::preview_stride() as usize;
            let mut previous_bearing = f64::NEG_INFINITY;
            for chunk in preview.chunks(stride) {
                let state = core.sample(chunk[0]);
                assert_eq!(
                    &chunk[1..],
                    &[
                        state.position.x_m,
                        state.position.y_m,
                        state.target_heading_rad,
                        state.velocity.magnitude()
                    ]
                );
                if matches!(name, "duplicate" | "clean")
                    && (5.0..9.5).contains(&state.position.x_m)
                    && chunk[0] < times[times.len() - 3]
                {
                    let bearing = state.velocity.dy_m.atan2(state.velocity.dx_m);
                    // The fastest line swings a few centimetres off the wall and
                    // back to open the left turn, 15 degrees at the most measured.
                    assert!(
                        bearing >= previous_bearing - 0.3,
                        "trench departure reverses its turn"
                    );
                    previous_bearing = previous_bearing.max(bearing);
                }
            }
            assert_eq!(core_times, times);
            cases.push(
            json!({"name":format!("{name}_{margin}"),"request":request,"bits":bits(&preview),"waypoint_times":times}),
        );
        }
        assert_eq!(cases[first_case]["bits"], cases[first_case + 1]["bits"]);
        let duplicate_times = cases[first_case]["waypoint_times"].as_array().unwrap();
        assert_eq!(duplicate_times[0], duplicate_times[1]);
        assert_eq!(
            &duplicate_times[1..],
            cases[first_case + 1]["waypoint_times"].as_array().unwrap()
        );
    }
    json!({"pack_toml":pack_toml,"robot_radius_m":radius,"cases":cases})
}

/// Native robot references, sampled with ideal tracking on a 20 ms loop.
/// Each display time has its own run so it cannot change the loop's slew history.
fn runtime_facing_cases() -> Value {
    use tempo_core::ffi::*;
    let handle = PackHandle::new(PACK_TOML, ROBOT_RADIUS_M).unwrap();
    let mut cases = Vec::new();
    for mode in [
        "point", "delayed", "capped", "layered", "wrap", "hold", "travel",
    ] {
        let frames = match mode {
            "point" => json!([{"seg":1,"at":0.0,"aim":[10.0,18.0]}]),
            "wrap" => json!([{"seg":1,"at":0.0,"aim":[0.0,10.0]}]),
            "delayed" => json!([{"seg":1,"at":0.4,"aim":[10.0,18.0]}]),
            "capped" => json!([{"seg":1,"at":0.0,"aim":[10.0,10.5],"turn_rate":0.15}]),
            "layered" => json!([{"seg":1,"at":0.4,"aim":[2.0,18.0]},
                               {"seg":1,"at":0.0,"aim":[10.0,18.0]}]),
            _ => json!([]),
        };
        let travel = mode == "travel";
        let start = if mode == "wrap" {
            [2.0, 9.0, 0.3]
        } else if travel {
            [2.0, 2.0, 0.0]
        } else {
            [2.0, 10.0, 0.3]
        };
        let end = if mode == "wrap" {
            [18.0, 11.0]
        } else if travel {
            [8.0, 2.0]
        } else {
            [18.0, 10.0]
        };
        let request = json!({
            "alliance":0,"start":{"x":start[0],"y":start[1],"heading":start[2]},
            "targets":[{"x":end[0],"y":end[1]}],
            "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
            "drivetrain":u8::from(travel),"track_m":0.6,"keyframes":frames,"samples":81
        });
        let aims: Vec<_> = frames.as_array().unwrap().iter().map(|frame| json!({
            "kind":"TOWARD_POINT","x":frame["aim"][0],"y":frame["aim"][1],"atFraction":frame["at"],
            "turnRateRadS":frame.get("turn_rate").unwrap_or(&Value::Null),
        })).collect();
        let route = json!({
            "schema":"tempo.sequencing-route/v1","route":"preview-facing","originAlliance":"BLUE",
            "startPose":start,"avoidZoneMask":"0",
            "config":{"robotRadiusM":ROBOT_RADIUS_M,"planningMode":if mode == "point" { "robot" } else { "replay" },
                      "translationTolM":0.05,"rotationTolRad":0.05,"preplanAhead":0,"maxAngularVelocityRadS":0.0,
                      "replan":{"enabled":false,"trackingErrorThresholdM":0.25,"minIntervalS":0.1,"blendDurationS":0.25},"gains":[8.0,0.0,0.0,6.0,0.0,0.0],"followerLatencyS":0.0},
            "segments":[{"target":end,"constraints":[3.0,2.0,2.0,0.0,0.0,0.0],
                "rotation":{"startHeadingRad":start[2],"faceTravel":travel,"keyframes":[]},
                "aims":aims,"runBefore":[],"runDuring":[],"runAfter":[],"triggers":[],
                "hasUntil":true,"hookPaced":true,"followBase":if travel {"DIFFERENTIAL"} else {"TRAJECTORY"},
                "followScalar":0.6,"curveStyle":"SMOOTH"}]
        }).to_string();
        let samples = run_routed(&handle, &request);
        let mut references = Vec::new();
        let mut max_heading_error = 0.0_f64;
        unsafe {
            let pack = tempo_load_pack(PACK_TOML.as_ptr(), PACK_TOML.len() as u32);
            assert!(!pack.is_null());
            for sample in samples.chunks_exact(5) {
                let auto = tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0);
                assert!(
                    !auto.is_null(),
                    "{mode}: {}",
                    std::ffi::CStr::from_ptr(tempo_last_error()).to_string_lossy()
                );
                let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
                while tempo_auto_warm(auto) != 1 {
                    assert!(
                        std::time::Instant::now() < deadline,
                        "native warm-up timed out"
                    );
                    std::thread::yield_now();
                }
                let tick = |time: f64, pose: [f64; 3]| {
                    let mut speeds = [0.0; 3];
                    assert!(
                        tempo_auto_tick(
                            auto,
                            pose[0],
                            pose[1],
                            pose[2],
                            time,
                            0,
                            0,
                            0,
                            std::ptr::null(),
                            0,
                            speeds.as_mut_ptr(),
                            std::ptr::null_mut(),
                            0
                        ) >= 0
                    );
                };
                while tempo_auto_phase(auto) != 2 {
                    assert!(
                        std::time::Instant::now() < deadline,
                        "native leg start timed out"
                    );
                    tick(0.0, start);
                    tempo_auto_notify_blocking_done(auto, 0.0);
                    std::thread::yield_now();
                }
                let mut reference = [0.0; 7];
                let mut last_heading = start[2];
                let mut step = 0;
                loop {
                    let time = (step as f64 * 0.02).min(sample[0]);
                    let mut pose = [0.0; 3];
                    assert_eq!(tempo_auto_expected_pose(auto, time, pose.as_mut_ptr()), 1);
                    pose[2] = last_heading;
                    tick(time, pose);
                    assert_eq!(
                        tempo_auto_control_reference(auto, time, reference.as_mut_ptr()),
                        1,
                        "{mode} at {time}"
                    );
                    last_heading = reference[2];
                    if time == sample[0] {
                        break;
                    }
                    step += 1;
                }
                tempo_auto_free(auto);
                let position_error = (reference[0] - sample[1]).hypot(reference[1] - sample[2]);
                let error = tempo_core::field::wrap_pi(reference[2] - sample[3]).abs();
                assert!(
                    position_error < 1e-9,
                    "{mode} at {}: position error {position_error}",
                    sample[0]
                );
                assert!(
                    error < 1e-9,
                    "{mode} at {}: heading error {error}, runtime {}, preview {}",
                    sample[0],
                    reference[2],
                    sample[3]
                );
                if mode == "point" {
                    let bearing = (18.0 - sample[2]).atan2(10.0 - sample[1]);
                    assert!(tempo_core::field::wrap_pi(sample[3] - bearing).abs() < 1e-12);
                }
                max_heading_error = max_heading_error.max(error);
                references.push(reference[..3].to_vec());
            }
            tempo_free_pack(pack);
        }
        eprintln!(
            "{mode}: {} runtime/preview samples, max heading error {max_heading_error:e} rad",
            references.len()
        );
        cases.push(
            json!({"mode":mode,"request":request,"references":references,"bits":bits(&samples)}),
        );
    }
    json!({"pack_toml":PACK_TOML,"robot_radius_m":ROBOT_RADIUS_M,"cases":cases})
}

#[test]
fn preview_facing_matches_robot_runtime() {
    runtime_facing_cases();
}

fn runtime_wait_case() -> Value {
    use tempo_core::ffi::*;
    let request = json!({
        "alliance":0,"start":{"x":2.0,"y":2.0,"heading":0.3},
        "targets":[{"x":8.0,"y":3.0,"speed_cap_mps":0.0},{"x":12.0,"y":3.0}],
        "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
        "keyframes":[{"seg":1,"at":0.0,"aim":[8.0,8.0]},{"seg":2,"at":0.0,"aim":[8.0,-2.0]}],"samples":240
    });
    let handle = PackHandle::new(PACK_TOML, ROBOT_RADIUS_M).unwrap();
    let mut preview =
        wasm::plan_preview_routed_with_waypoints_checked(&handle, &request.to_string()).unwrap();
    let times = preview.take_waypoint_times();
    let headings = preview.take_waypoint_headings();
    let samples = preview.take_samples();
    let segment = |target, aim_y| {
        json!({
            "target":target,"constraints":[3.0,2.0,2.0,0.0,0.0,0.0],
            "rotation":{"startHeadingRad":0.3,"faceTravel":false,"keyframes":[]},
            "aims":[{"kind":"TOWARD_POINT","x":8.0,"y":aim_y,"atFraction":0.0}],
            "runBefore":[],"runDuring":[],"runAfter":[],"triggers":[],
            "hasUntil":true,"hookPaced":true,"followBase":"TRAJECTORY","followScalar":0.6,"curveStyle":"SMOOTH"
        })
    };
    let mut second = segment(json!([12.0, 3.0]), -2.0);
    second["junction"] = json!({"type":"wait","durationS":2.0});
    let route = json!({
        "schema":"tempo.sequencing-route/v1","route":"preview-wait","originAlliance":"BLUE",
        "startPose":[2.0,2.0,0.3],"avoidZoneMask":"0",
        "config":{"robotRadiusM":ROBOT_RADIUS_M,"planningMode":"robot","translationTolM":0.05,"rotationTolRad":0.05,
            "preplanAhead":0,"maxAngularVelocityRadS":0.0,"followerLatencyS":0.0,
            "replan":{"enabled":false,"trackingErrorThresholdM":0.25,"minIntervalS":0.1,"blendDurationS":0.25},"gains":[8.0,0.0,0.0,6.0,0.0,0.0]},
        "segments":[segment(json!([8.0,3.0]), 8.0),second]
    }).to_string();
    let mut wait_headings = Vec::new();
    unsafe {
        let pack = tempo_load_pack(PACK_TOML.as_ptr(), PACK_TOML.len() as u32);
        assert!(!pack.is_null());
        let auto = tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0);
        assert!(!auto.is_null());
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while tempo_auto_warm(auto) != 1 {
            assert!(std::time::Instant::now() < deadline);
            std::thread::yield_now();
        }
        let tick = |time: f64, pose: [f64; 3]| {
            let mut speeds = [0.0; 3];
            assert!(
                tempo_auto_tick(
                    auto,
                    pose[0],
                    pose[1],
                    pose[2],
                    time,
                    0,
                    0,
                    0,
                    std::ptr::null(),
                    0,
                    speeds.as_mut_ptr(),
                    std::ptr::null_mut(),
                    0
                ) >= 0
            );
            speeds
        };
        while tempo_auto_phase(auto) != 2 {
            assert!(std::time::Instant::now() < deadline);
            tick(0.0, [2.0, 2.0, 0.3]);
            tempo_auto_notify_blocking_done(auto, 0.0);
            std::thread::yield_now();
        }
        let mut pose = [2.0, 2.0, 0.3];
        let mut reference = [0.0; 7];
        let mut step = 0;
        loop {
            let time = (step as f64 * 0.02).min(times[1]);
            assert_eq!(tempo_auto_expected_pose(auto, time, pose.as_mut_ptr()), 1);
            tick(time, pose);
            assert_eq!(
                tempo_auto_control_reference(auto, time, reference.as_mut_ptr()),
                1
            );
            pose[2] = reference[2];
            if time == times[1] {
                break;
            }
            step += 1;
        }
        assert!((pose[2] - headings[1]).abs() < 1e-12);
        assert!((pose[2] - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        tick(times[1], pose);
        tempo_auto_notify_arrived(auto, times[1]);
        tempo_auto_notify_blocking_done(auto, times[1]);
        for step in 0..100 {
            let time = times[1] + step as f64 * 0.02;
            assert_eq!(tempo_auto_phase(auto), 4);
            let speeds = tick(time, pose);
            assert_eq!(speeds, [0.0; 3]);
            pose[2] += speeds[2] * 0.02;
            assert!((pose[2] - headings[1]).abs() < 1e-12);
            wait_headings.push(pose[2]);
        }
        tempo_auto_free(auto);
        tempo_free_pack(pack);
    }
    eprintln!(
        "junction wait: {} native samples hold +90 deg, max heading error 0 rad",
        wait_headings.len()
    );
    json!({"pack_toml":PACK_TOML,"robot_radius_m":ROBOT_RADIUS_M,"request":request,
        "bits":bits(&samples),"waypoint_times":times,"waypoint_headings":headings,"wait_headings":wait_headings})
}

#[test]
fn junction_wait_preserves_the_native_incoming_aim_heading() {
    runtime_wait_case();
}

/// Waypoints that name no heading, before one that faces 1.2 rad, under a
/// 1 rad/s turn rate, with stops between them: the routed preview and the
/// native robot runtime choose the same heading at every waypoint.
fn free_heading_case() -> Value {
    use tempo_core::auto_runtime::{
        route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs,
    };
    use tempo_core::field::{parse_game_pack, Alliance, Pose2d};
    let targets = [[5.0, 2.0], [6.0, 6.0], [3.0, 8.0]];
    let request = json!({
        "alliance":0,"start":{"x":2.0,"y":2.0,"heading":0.3},
        "targets":[{"x":5.0,"y":2.0,"speed_cap_mps":0.0,"free_heading":true},
                   {"x":6.0,"y":6.0,"speed_cap_mps":0.0,"free_heading":true},
                   {"x":3.0,"y":8.0}],
        "constraints":{"max_velocity_mps":3.0,"max_acceleration_mps2":2.0,"max_centripetal_mps2":2.0},
        "max_angular_velocity_rad_s":1.0,
        "keyframes":[{"seg":3,"at":1.0,"angle":1.2}],"samples":240
    });
    let handle = PackHandle::new(PACK_TOML, ROBOT_RADIUS_M).unwrap();
    let mut preview =
        wasm::plan_preview_routed_with_waypoints_checked(&handle, &request.to_string()).unwrap();
    let headings = preview.take_waypoint_headings();
    let samples = preview.take_samples();
    let segments: Vec<Value> = targets
        .iter()
        .enumerate()
        .map(|(index, target)| {
            let mut segment = json!({
                "target":target,"constraints":[3.0,2.0,2.0,0.0,0.0,0.0,1.0,0.0],
                "rotation":{"startHeadingRad":0.3,"faceTravel":false,"keyframes":[]},
                "runBefore":[],"runDuring":[],"runAfter":[],"triggers":[],
                "hasUntil":false,"followBase":"TRAJECTORY","followScalar":0.0,"curveStyle":"SMOOTH"
            });
            if index < 2 {
                segment["rotation"]["freeHeading"] = json!(true);
            } else {
                segment["rotation"]["keyframes"] = json!([[1.0, 1.2, null]]);
            }
            if index > 0 {
                segment["junction"] = json!({"type":"stop"});
            }
            segment
        })
        .collect();
    let route = json!({
        "schema":"tempo.sequencing-route/v1","route":"preview-free","originAlliance":"BLUE",
        "startPose":[2.0,2.0,0.3],"avoidZoneMask":"0",
        "config":{"robotRadiusM":ROBOT_RADIUS_M,"translationTolM":0.05,"rotationTolRad":0.05,
            "preplanAhead":2,"maxAngularVelocityRadS":1.0,"followerLatencyS":0.0,
            "replan":{"enabled":false,"trackingErrorThresholdM":0.25,"minIntervalS":0.1,"blendDurationS":0.25},
            "gains":[8.0,0.0,0.0,6.0,0.0,0.0]},
        "segments":segments
    })
    .to_string();
    let (mut config, start, segments) = route_from_json(&route).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let pack = std::sync::Arc::new(parse_game_pack(PACK_TOML).unwrap());
    let mut runtime = AutoRuntime::new(pack, config, start, segments, Alliance::Blue);
    // perfect tracking: the robot is where its reference is
    let mut pose = Pose2d::new(2.0, 2.0, 0.3);
    let mut arrivals = vec![0.3];
    let mut leg = 0;
    let mut time = 0.0;
    while time < 30.0 && !runtime.is_complete() {
        loop {
            match runtime.tick(pose, time, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        if matches!(
            runtime.phase(),
            AutoPhase::PreBlocking | AutoPhase::PostBlocking
        ) {
            runtime.notify_blocking_done(time);
        }
        if runtime.current_segment_index() != leg {
            leg = runtime.current_segment_index();
            arrivals.push(pose.theta_rad);
        }
        if let Some(reference) = runtime.expected_pose(time + 0.02) {
            pose = reference;
        }
        time += 0.02;
    }
    arrivals.push(pose.theta_rad);
    assert_eq!(arrivals.len(), headings.len(), "{arrivals:?} {headings:?}");
    for (index, (robot, preview)) in arrivals.iter().zip(&headings).enumerate() {
        assert!(
            tempo_core::field::wrap_pi(robot - preview).abs() < 1e-9,
            "waypoint {index}: robot {robot}, preview {preview}"
        );
    }
    // the free waypoints turn toward 1.2 rad, each no more than 1 rad/s
    // allows at top speed
    assert!(headings[1] > 0.3 && headings[1] < headings[2] && headings[2] < 1.2);
    json!({"pack_toml":PACK_TOML,"robot_radius_m":ROBOT_RADIUS_M,"request":request,
        "bits":bits(&samples),"waypoint_headings":headings,"robot_headings":arrivals})
}

#[test]
fn free_headings_match_the_native_robot_runtime() {
    free_heading_case();
}

#[path = "../../core/tests/support/narrow_routes.rs"]
mod narrow_routes;

fn shipped_narrow_routes() -> Value {
    let pack = narrow_routes::pack();
    let pack_toml = narrow_routes::pack_text();
    let baseline: Value = serde_json::from_slice(
        &std::fs::read(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../tests/fixtures/planning/narrowTurns/shippedRouteTimes.json"),
        )
        .unwrap(),
    )
    .unwrap();
    let mut cases = Vec::new();
    let mut narrow_count = 0;
    for (case, request) in narrow_routes::requests().into_iter().enumerate() {
        let configs: Vec<_> = (0..request["targets"].as_array().unwrap().len())
            .map(|leg| narrow_routes::config(&pack, &request, leg))
            .collect();
        let radius = configs[0].1.robot_radius_m;
        let handle = PackHandle::new(&pack_toml, radius).unwrap();
        let mut plan =
            wasm::plan_preview_routed_with_waypoints_checked(&handle, &request.to_string())
                .unwrap_or_else(|error| panic!("case {case}: {error}"));
        let samples = plan.take_samples();
        let times = plan.take_waypoint_times();
        let warnings = plan.take_warnings();
        let baseline_times = &baseline["waypoint_times_s"][case];
        // With a preferred gap, a curve that keeps more of it may take up to
        // 2.5% longer; without one the curve is never slower, beyond the tenth
        // of a millisecond by which the baseline's finer samples of a short
        // segment read its time apart.
        let allowance = if request["obstacle_margin_m"] == json!(0.0) {
            1.0
        } else {
            1.025
        };
        let baseline_s = baseline_times.as_array().unwrap().last().unwrap();
        let drive_s = *times.last().unwrap();
        let limit_s = allowance * baseline_s.as_f64().unwrap() + 1e-4;
        assert!(
            drive_s <= limit_s,
            "case {case}: drive time grew to {drive_s} from {baseline_s}"
        );
        let mut narrow_pairs = Vec::new();
        for (index, pair) in samples
            .chunks_exact(5)
            .collect::<Vec<_>>()
            .windows(2)
            .enumerate()
        {
            let leg = times
                .partition_point(|t| *t <= pair[0][0])
                .saturating_sub(1);
            let Some((start, cfg)) = configs.get(leg) else {
                continue;
            };
            if !cfg.heading.no_narrow_turns || pair[1][0] >= times[leg + 1] {
                continue;
            }
            if [pair[0], pair[1]].iter().all(|s| {
                narrow_routes::narrow(cfg, *start, tempo_core::field::Point2d::new(s[1], s[2]))
            }) {
                narrow_pairs.push((index, leg + 1));
                let turn = tempo_core::field::wrap_pi(pair[1][3] - pair[0][3]).abs();
                assert!(
                    turn < 1e-8
                        || warnings
                            .iter()
                            .any(|w| w.starts_with(&format!("Leg {}:", leg + 1))),
                    "case {case}, leg {}, time {}: unreported narrow turn {turn}",
                    leg + 1,
                    pair[0][0]
                );
            }
        }
        narrow_count += narrow_pairs.len();
        cases.push(
            json!({"request": request, "radius": radius, "bits": bits(&samples),
            "times": times, "drive_time_limit_s": limit_s,
            "warnings": warnings, "narrow_pairs": narrow_pairs}),
        );
    }
    assert_eq!(cases.len(), 25);
    assert!(narrow_count > 250, "narrow pairs {narrow_count}");
    json!({"pack_toml": pack_toml, "cases": cases})
}

#[path = "../../core/tests/support/narrow_boundaries.rs"]
mod narrow_boundaries;

fn clear_short_legs() -> Value {
    let mut entries = Vec::new();
    for (case, (text, request)) in narrow_boundaries::cases().into_iter().enumerate() {
        let pack = std::sync::Arc::new(tempo_core::field::parse_game_pack(&text).unwrap());
        let (start, config) = narrow_routes::config(&pack, &request, 0);
        let handle = PackHandle::new(&text, config.robot_radius_m).unwrap();
        let mut original_request = request.clone();
        original_request["obstacle_margin_m"] = json!(0.0);
        let mut original = wasm::plan_preview_routed_with_waypoints_checked(
            &handle,
            &original_request.to_string(),
        )
        .unwrap();
        let original_times = original.take_waypoint_times();
        let original_samples = original.take_samples();
        let mut plan =
            wasm::plan_preview_routed_with_waypoints_checked(&handle, &request.to_string())
                .unwrap();
        let samples = plan.take_samples();
        let times = plan.take_waypoint_times();
        let warnings = plan.take_warnings();
        assert_eq!(bits(&times), bits(&original_times), "case {case}");
        if warnings
            .iter()
            .any(|warning| warning.contains("turning in a narrow spot was needed"))
        {
            assert_eq!(bits(&samples), bits(&original_samples), "case {case}");
        }
        assert!(
            !warnings
                .iter()
                .any(|warning| warning.contains("moved inward")),
            "case {case}"
        );
        for pair in samples.chunks_exact(5).collect::<Vec<_>>().windows(2) {
            if pair.iter().all(|sample| {
                narrow_routes::narrow(
                    &config,
                    start,
                    tempo_core::field::Point2d::new(sample[1], sample[2]),
                )
            }) {
                assert!(
                    tempo_core::field::wrap_pi(pair[1][3] - pair[0][3]).abs() < 1e-8
                        || warnings.iter().any(|warning| warning.starts_with("Leg 1:")),
                    "case {case}"
                );
            }
        }
        entries.push(
            json!({"pack_toml": text, "radius": config.robot_radius_m, "request": request,
            "bits": bits(&samples), "times": times, "warnings": warnings}),
        );
    }
    json!(entries)
}

/// A rotation target on a leg that crosses at a target point is reached at
/// its fraction of the path, as the editor asks for the leg on the REBUILT
/// pack from (1.524, 6.72) to (10.099, 4.37), which names no heading, over
/// `bumpLeft` at (4.626, 5.559) with -89.966 deg due at 75.23%. The crossing
/// names no heading, so the preview holds one heading over the bump and makes
/// the turn before and after it.
#[test]
fn a_rotation_target_past_a_targeted_crossing_is_reached_at_its_fraction() {
    let pack = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    let handle = PackHandle::new(&pack, 0.6293250352560272).unwrap_or_else(|_| panic!("pack"));
    let target = (-89.966_f64).to_radians();
    let request = json!({
        "alliance": 0, "obstacle_margin_m": 0.1,
        "start": {"x": 1.524, "y": 6.72, "heading": 0.0},
        "targets": [{"x": 10.099, "y": 4.37, "free_heading": true,
            "cross": [{"id": "bumpLeft", "allowance_m": 0,
                "target": {"xM": 4.626, "yM": 5.559}}]}],
        "keyframes": [{"seg": 1, "at": 0.7523, "angle": target}],
        "constraints": {"max_velocity_mps": 4.571056096067638,
            "max_acceleration_mps2": 10.791, "max_centripetal_mps2": 10.791},
        "max_angular_velocity_rad_s": 10.774082542378444,
        "max_angular_acceleration_rad_s2": 34.67920892920406,
        "footprint": {"vertices":
            [[0.445, -0.445], [0.445, 0.445], [-0.445, 0.445], [-0.445, -0.445]]},
        "samples": 600
    });
    let samples = run_routed(&handle, &request);
    // rows of time, x, y, heading and speed
    let rows: Vec<_> = samples.chunks(wasm::preview_stride()).collect();
    let step = |pair: &[&[f64]]| (pair[1][1] - pair[0][1]).hypot(pair[1][2] - pair[0][2]);
    let total: f64 = rows.windows(2).map(step).sum();
    let off = |a: f64, b: f64| tempo_core::field::wrap_pi(a - b).abs();
    let mut covered = 0.0;
    let mut checked = 0;
    for pair in rows.windows(2) {
        covered += step(pair);
        if covered >= 0.7523 * total {
            checked += 1;
            assert!(
                off(pair[1][3], target) < 1e-3,
                "{:?} at {} of the path",
                pair[1],
                covered / total
            );
        }
    }
    assert!(checked > 100);
    let on_bump: Vec<_> = rows
        .iter()
        .filter(|row| row[1] > 4.061 && row[1] < 5.19)
        .collect();
    assert!(on_bump.len() > 10);
    let held = on_bump[0][3];
    assert!(
        held < -0.5 && held > -1.4,
        "the preview holds {held} rad over the bump"
    );
    for row in &on_bump {
        assert!(off(row[3], held) < 1e-9, "{row:?} turns on the bump");
        assert!(row[2] > 4.633 && row[2] < 6.485, "{row:?} leaves the bump");
    }
}
