//! Cold route queries and validation shared by the authoring bindings.

use crate::field::{FieldOrigin, GamePack};
use crate::portable_math::PortableMath;
use crate::rotation::{HeadingSpec, RotationKeyframe};
use crate::rotation_locks::{apply_spans, markers_from_json, resolve_spans};
use serde::Serialize;
use serde_json::{json, Value};

#[derive(Debug, Serialize)]
pub struct Problem {
    /// Refusal codes retain each binding's exception type.
    pub code: &'static str,
    pub message: String,
}

pub(crate) fn number(value: &Value) -> f64 {
    match value.as_str() {
        Some("inf" | "Infinity") => f64::INFINITY,
        Some("-inf" | "-Infinity") => f64::NEG_INFINITY,
        Some(text) => text.parse().unwrap_or(f64::NAN),
        _ => value.as_f64().unwrap_or(f64::NAN),
    }
}

fn flag(value: &Value) -> bool {
    value.as_bool().unwrap_or(false)
}

/// The authored exit heading, before free-heading planning and live aim evaluation.
pub fn exit_heading(legs: &[Value]) -> Result<Option<f64>, String> {
    let markers = legs
        .iter()
        .map(|leg| {
            if flag(&leg["differential"]) {
                Ok(Vec::new())
            } else {
                markers_from_json(leg.get("rotationLocks"), "rotationLocks")
            }
        })
        .collect::<Result<Vec<_>, _>>()?;
    let marker_refs: Vec<_> = markers.iter().map(Vec::as_slice).collect();
    let (spans, open) = resolve_spans(&marker_refs);
    let mut moved_end = None;
    let mut dynamic = false;
    let mut exit = None;
    for (i, leg) in legs.iter().enumerate() {
        let rotation = &leg["rotation"];
        let mut spec = HeadingSpec::hold(number(&rotation["startHeadingRad"]));
        spec.face_travel = flag(&rotation["faceTravel"]);
        for key in rotation["keyframes"]
            .as_array()
            .ok_or("rotation.keyframes must be an array")?
        {
            spec.keyframes.push(RotationKeyframe {
                at_fraction: number(&key[0]),
                angle_rad: number(&key[1]),
                max_turn_rate_rad_s: key.get(2).and_then(Value::as_f64),
                max_turn_acceleration_rad_s2: None,
            });
        }
        let authored_end = spec
            .keyframes
            .last()
            .map_or(spec.start_heading_rad, |k| k.angle_rad);
        if let Some((authored, resolved)) = moved_end {
            if spec.start_heading_rad == authored {
                spec.start_heading_rad = resolved;
            }
        }
        let locked_at_end = spans[i]
            .iter()
            .any(|span| span.to == 1.0 && span.from < 1.0)
            && spans.get(i + 1).map_or(open.is_some(), |next| {
                next.first().is_some_and(|span| span.entered_locked)
            });
        apply_spans(&mut spec, spans[i].clone());
        let resolved_end = spec
            .keyframes
            .last()
            .map_or(spec.start_heading_rad, |k| k.angle_rad);
        moved_end = if !spec.faces_travel_to_its_end() && authored_end != resolved_end {
            Some((authored_end, resolved_end))
        } else {
            None
        };
        let coupled = flag(&leg["differential"]);
        let holds = spec.keyframes.is_empty() && !spec.face_travel && !coupled;
        let aimed = (flag(&leg["hasAim"]) || flag(&leg["suppliedTarget"]))
            && (spec.keyframes.is_empty() || locked_at_end)
            && !spec.face_travel
            && !coupled;
        dynamic = aimed || holds && dynamic;
        exit = if dynamic || spec.faces_travel_to_its_end() || !resolved_end.is_finite() {
            None
        } else {
            Some(resolved_end)
        };
    }
    Ok(exit)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Language {
    Java,
    Python,
    Cpp,
}

impl Language {
    pub(crate) fn from_request(request: &Value) -> Result<Self, String> {
        match request["language"].as_str() {
            None | Some("java") => Ok(Self::Java),
            Some("python") => Ok(Self::Python),
            Some("cpp") => Ok(Self::Cpp),
            _ => Err("unknown authoring language".into()),
        }
    }

    fn missing_start(self) -> &'static str {
        match self {
            Self::Java => "Composer requires an authored start pose",
            Self::Python => "Composer requires start_at(pose) before first use",
            Self::Cpp => "Composer requires start_at(pose) before use",
        }
    }

    fn empty_route(self) -> &'static str {
        match self {
            Self::Java => "Composer requires at least one completed segment",
            Self::Python => "Composer requires at least one completed segment before first use",
            Self::Cpp => "Composer requires at least one completed segment before use",
        }
    }

    pub(crate) fn missing_track(self) -> &'static str {
        match self {
            Self::Java => "Control.standard() needs a differential drivetrain configured with TempoConfig.withTank(...), or an explicit track width",
            Self::Python => "Control.standard() needs a differential drivetrain configured with TempoConfig.with_tank(...), or an explicit track width",
            Self::Cpp => "Control::standard() needs a differential drivetrain configured with TempoConfig::with_tank(...), or an explicit track width",
        }
    }
}

pub fn cross_problem(pack: &GamePack, id: &str, language: Language) -> Option<Problem> {
    if pack.terrain.iter().any(|terrain| terrain.obstacle.id == id) {
        return None;
    }
    let found = if pack.avoid_zones.iter().any(|zone| zone.obstacle.id == id) {
        ": the pack has an avoid zone with that id, not a crossable terrain feature"
    } else if pack.element_bounds(id).is_some() {
        ": the pack has an obstacle or region with that id, not a crossable terrain feature"
    } else {
        ": no terrain in the game pack has that id"
    };
    let (named, configure, has_element) = match language {
        Language::Java => (
            format!("Terrain.named(\"{id}\")"),
            "Tempo.configure",
            "GamePack.hasElement",
        ),
        Language::Python => (
            format!("Terrain.named(\"{id}\")"),
            "Tempo.configure",
            "GamePack.has_element",
        ),
        Language::Cpp => (
            format!("Terrain::named(\"{id}\")"),
            "Tempo::configure",
            "GamePack::has_element",
        ),
    };
    Some(Problem {
        code: "pack",
        message: format!(
            "cross({named}){found}. .cross() takes a [[terrain]] id; check it against \
             the pack you load in {configure}(...), or ask it with {has_element}(id)"
        ),
    })
}

/// The off-field problems of `point`, a route `what`. A binding that spells
/// numbers its own way hands the coordinate over as text, so the caller's
/// language changes nothing here.
pub fn bounds_problems(
    pack: &GamePack,
    point: &Value,
    radius: f64,
    what: &str,
    _language: Language,
) -> Vec<Problem> {
    let (min, max) = pack.coordinate_bounds();
    let center = if pack.origin == FieldOrigin::FieldCenter {
        " with its origin at the center"
    } else {
        ""
    };
    ["x", "y"]
        .into_iter()
        .zip([(min.x_m, max.x_m), (min.y_m, max.y_m)])
        .enumerate()
        .filter_map(|(i, (axis, (low, high)))| {
            let value = number(&point[i]);
            if value.is_finite() && value >= low - radius && value <= high + radius {
                return None;
            }
            // Java and Python supply their own numeric spelling before JSON
            // parsing; a C++ number is spelled the shortest way that reads
            // back as the same value.
            let value = point[i]
                .as_str()
                .map_or_else(|| format!("{value:?}"), str::to_owned);
            Some(Problem {
                code: "argument",
                message: format!(
                    "route {what} {axis} = {value} m is off the field; the pack is {:.3} x {:.3} m{center} \
                     and a route coordinate may sit at most {radius:.3} m (one robot circumradius) outside it. \
                     Check for transposed x/y, centimetres, or inches",
                    pack.length_m, pack.width_m
                ),
            })
        })
        .collect()
}

/// The largest sine of the angle between a differential drive's start bias
/// and its start heading or the heading's reverse: an angle written to
/// four decimal places passes (`tests/fixtures/api/bias.json`
/// `startHeadingTolerance`, which the editor reads too).
pub const START_BIAS_HEADING_TOLERANCE: f64 = 1e-4;

/// Whether `route`'s start bias (`startBias`, `[dx, dy]`), where it has one,
/// points along `first` leg's start heading or straight back from it: the
/// only ways a differential drive can leave its start.
fn start_bias_along_heading(route: &Value, first: &Value) -> bool {
    let Some([dx, dy]) = route["startBias"]
        .as_array()
        .and_then(|pair| <&[Value; 2]>::try_from(pair.as_slice()).ok())
    else {
        return true;
    };
    let (dx, dy) = (number(dx), number(dy));
    let heading = number(&first["rotation"]["startHeadingRad"]);
    let length = dx.hypot_p(dy);
    // the sine of the angle between the bias and the heading, times its length
    let off = (dx * heading.sin_p() - dy * heading.cos_p()).abs();
    !length.is_finite() || length <= 0.0 || off <= START_BIAS_HEADING_TOLERANCE * length
}

pub fn validate(route: &Value, pack: Option<&GamePack>) -> Result<Vec<Problem>, String> {
    let language = Language::from_request(route)?;
    let legs = route["legs"].as_array().ok_or("legs must be an array")?;
    let mut problems = Vec::new();
    let mut state = |code, message: String| problems.push(Problem { code, message });
    if route["start"].is_null() && !flag(&route["liveStart"]) {
        state("missing_start", language.missing_start().into());
    }
    if flag(&route["liveStart"]) && flag(&route["reset"]) {
        state("state", "[Tempo] a Composer with no start pose starts wherever the robot is and has no pose to reset odometry to; give it a start pose or stop resetting odometry".into());
    }
    if legs.is_empty() {
        state("empty_route", language.empty_route().into());
    }
    for (index, leg) in legs.iter().enumerate() {
        let mut state = |code, message| problems.push(Problem { code, message });
        if flag(&leg["differential"]) {
            if number(&leg["trackM"]) <= 0.0 && number(&route["trackM"]) <= 0.0 {
                state("missing_track_width", language.missing_track().into());
            }
            let prefix = format!("[Tempo] leg {}: a differential drivetrain", index + 1);
            if flag(&leg["rotationRequested"]) {
                state("state", format!("{prefix} faces along its path and cannot turn to a rotation target; remove the rotation target from that leg"));
            }
            if flag(&leg["aimRequested"]) {
                state("state", format!("{prefix} faces along its path and cannot aim at a target; remove the aim target from that leg"));
            }
            let ends_at_rest = index + 1 == legs.len()
                || flag(&leg["arriveWith"])
                || number(&legs[index + 1]["incomingSpeed"]).partial_cmp(&0.0)
                    != Some(std::cmp::Ordering::Greater);
            if flag(&leg["waypointHeading"]) && !ends_at_rest {
                state("state", format!("{prefix} accepts a waypoint heading only where it stops, since it faces along its path while it moves; stop at that waypoint or remove the heading"));
            }
            if index == 0 && !start_bias_along_heading(route, leg) {
                state("state", format!("{prefix} leaves its start along its heading, so a start bias must point along the start heading or straight back from it; turn the bias or remove it"));
            }
        }
        if let Some(pack) = pack {
            if let Some(ids) = leg["crossings"].as_array() {
                for id in ids {
                    if let Some(problem) =
                        cross_problem(pack, id.as_str().ok_or("crossing must be an id")?, language)
                    {
                        problems.push(problem);
                    }
                }
            }
        }
    }
    if let Some(pack) = pack {
        if !route["start"].is_null() {
            problems.extend(bounds_problems(
                pack,
                &route["start"],
                number(&route["radius"]),
                "start pose",
                language,
            ));
        }
        for leg in legs {
            if !flag(&leg["suppliedTarget"]) {
                problems.extend(bounds_problems(
                    pack,
                    &leg["target"],
                    number(&route["radius"]),
                    "target",
                    language,
                ));
            }
        }
    }
    Ok(problems)
}

/// A connecting drive inherits route geometry and limits, and stops at the next
/// entry. A holonomic drive arrives on the entry's heading too, whether or not
/// the next route's first waypoint names one: it replans from where the robot
/// is to the start the route authors. A differential drive's heading follows
/// its path, so it arrives facing the entry heading only when the next route
/// names one (`freeHeading` false).
pub fn connector(request: &Value) -> Result<Value, String> {
    let mut route = request["route"].clone();
    let start = request["start"]
        .as_array()
        .ok_or("connector.start must be a pose")?;
    let entry = request["entry"]
        .as_array()
        .ok_or("connector.entry must be a pose")?;
    if start.len() != 3
        || entry.len() != 3
        || start.iter().chain(entry).any(|v| !number(v).is_finite())
    {
        return Err("connector poses must contain three finite numbers".into());
    }
    let mut constraints = request["constraints"]
        .as_array()
        .filter(|c| c.len() == 6 || c.len() == 8)
        .ok_or("connector.constraints must contain six or eight limits")?
        .clone();
    constraints[3] = json!(0.0);
    constraints[4] = json!(0.0);
    let free = flag(&request["freeHeading"]) && flag(&request["differential"]);
    let mut rotation = json!({
        "startHeadingRad": start[2], "faceTravel": false,
        "keyframes": if free { json!([]) } else { json!([[1.0, entry[2], null]]) }
    });
    if free {
        rotation["freeHeading"] = json!(true);
    }
    let mut segment = json!({
        "target": [entry[0], entry[1]], "constraints": constraints, "rotation": rotation,
        "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
        "hasUntil": false, "followBase": if flag(&request["differential"]) { "DIFFERENTIAL" } else { "TRAJECTORY" },
        "followScalar": 0.0, "curveStyle": "SMOOTH"
    });
    if flag(&request["differential"]) {
        segment["followTrackM"] = request["trackM"].clone();
    }
    route["startPose"] = json!(start);
    route["segments"] = json!([segment]);
    Ok(route)
}

/// The console settings a `console` query asks for: `quiet`, and the bits
/// of the warning codes `silenced` names (`warningCodes` in the logging
/// fixture). A fatal code may be named; its lines print regardless. The
/// query answers the settings now in force.
fn console_settings(request: &Value) -> Result<(bool, u32), String> {
    let mut silenced = 0;
    for name in request["silenced"]
        .as_array()
        .map_or(&[][..], Vec::as_slice)
    {
        let name = name
            .as_str()
            .ok_or("silenced must hold warning code names")?;
        let code = crate::auto_log::WarningCode::ALL
            .into_iter()
            .find(|code| code.name() == name)
            .ok_or_else(|| format!("unknown warning code '{name}'"))?;
        silenced |= 1 << code.code();
    }
    Ok((flag(&request["quiet"]), silenced))
}

/// Configuration, freeze, and Setlist joins use this query; route ticks do not.
pub fn query(request: &Value, pack: Option<&GamePack>) -> Result<Value, String> {
    let language = Language::from_request(request)?;
    match request["op"].as_str() {
        Some("connector") => {
            if let Some(pack) = pack {
                let problems = bounds_problems(
                    pack,
                    request.get("startText").unwrap_or(&request["start"]),
                    number(&request["radius"]),
                    "start pose",
                    language,
                );
                if !problems.is_empty() {
                    return Ok(json!({"problems": problems}));
                }
            }
            connector(request)
        }
        Some("spans") => {
            let legs = request["legs"].as_array().ok_or("legs must be an array")?;
            let markers = legs
                .iter()
                .map(|leg| markers_from_json(Some(leg), "rotationLocks"))
                .collect::<Result<Vec<_>, _>>()?;
            let refs: Vec<_> = markers.iter().map(Vec::as_slice).collect();
            let (spans, _) = resolve_spans(&refs);
            Ok(json!(spans
                .into_iter()
                .map(|leg| {
                    leg.into_iter().map(|span|
                json!({"from": span.from, "to": span.to, "enteredLocked": span.entered_locked}))
                .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>()))
        }
        Some("headings") => Ok(
            json!({"exitHeading": exit_heading(request["legs"].as_array().ok_or("legs must be an array")?)?}),
        ),
        Some("route") => Ok(json!({
            "problems": validate(request, pack)?,
            "exitHeading": exit_heading(request["legs"].as_array().ok_or("legs must be an array")?)?
        })),
        Some("cross") => Ok(
            json!({"problems": pack.and_then(|p| cross_problem(p, request["id"].as_str().unwrap_or(""), language)).into_iter().collect::<Vec<_>>()}),
        ),
        Some("bounds") => Ok(
            json!({"problems": pack.map(|p| bounds_problems(p, &request["point"], number(&request["radius"]), request["what"].as_str().unwrap_or("target"), language)).unwrap_or_default()}),
        ),
        Some("drive") => {
            let input = serde_json::from_value(request.clone()).map_err(|e| e.to_string())?;
            serde_json::to_value(crate::drive_model::derive(&input)).map_err(|e| e.to_string())
        }
        Some("speed") => {
            let caps = std::array::from_fn(|i| number(&request["constraints"][i]));
            let physics = request
                .get("physics")
                .filter(|p| !p.is_null())
                .map(|p| std::array::from_fn(|i| number(&p[i])));
            let angular = request
                .get("angular")
                .filter(|p| !p.is_null())
                .map(|p| std::array::from_fn(|i| number(&p[i])));
            Ok(
                match crate::drive_model::speed_limits(
                    request["level"].as_u64().unwrap_or(u64::MAX),
                    caps,
                    physics,
                    match request.get("ceilings").filter(|c| !c.is_null()) {
                        Some(c) => std::array::from_fn(|i| number(&c[i])),
                        None => [f64::INFINITY; 3],
                    },
                    angular,
                ) {
                    Ok(limits) => json!({"limits": limits}),
                    Err(message) => json!({"problems": [{"code": "argument", "message": message}]}),
                },
            )
        }
        Some("latency") => Ok(json!(crate::drive_model::feedforward_latency(
            number(&request["mass"]),
            number(&request["radius"]),
            number(&request["speed"]),
            number(&request["torque"])
        ))),
        Some("angularCeilings") => {
            let config = crate::drive_model::ResolvedConfig::from_json(
                request["config"]
                    .as_str()
                    .ok_or("config must be a route config blob")?,
            )?;
            Ok(json!(config
                .angular_ceilings()
                .map(|value| value.is_finite().then_some(value))))
        }
        Some("commandCeilings") => {
            let config = crate::drive_model::ResolvedConfig::from_json(
                request["config"]
                    .as_str()
                    .ok_or("config must be a route config blob")?,
            )?;
            Ok(json!(config.command_ceilings().map(
                |ceilings| ceilings.map(|value| value.is_finite().then_some(value))
            )))
        }
        Some("effectiveAngular") => Ok(json!(crate::drive_model::effective_angular(
            number(&request["stated"]),
            number(&request["derived"])
        ))),
        Some("angularCaps") => Ok(json!([
            crate::drive_model::angular_limit(
                0.0,
                number(&request["velocity"]),
                number(&request["radius"])
            ),
            crate::drive_model::angular_limit(
                0.0,
                number(&request["acceleration"]),
                number(&request["radius"])
            )
        ])),
        Some("radius") => {
            let points = |key: &str| {
                request[key]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .map(|p| crate::field::Point2d {
                        x_m: number(&p[0]),
                        y_m: number(&p[1]),
                    })
                    .collect::<Vec<_>>()
            };
            Ok(json!(crate::drive_model::drive_radius(
                request["kind"].as_str().unwrap_or("swerve"),
                &points("moduleOffsets"),
                &points("vertices"),
                request
                    .get("mecanumTurnRadius")
                    .filter(|v| !v.is_null())
                    .map(number),
                number(&request["robotRadius"])
            )))
        }
        Some("gyration") => {
            let vertices = request["vertices"]
                .as_array()
                .into_iter()
                .flatten()
                .map(|p| crate::field::Point2d {
                    x_m: number(&p[0]),
                    y_m: number(&p[1]),
                })
                .collect::<Vec<_>>();
            Ok(json!(crate::drive_model::gyration_radius_sq(
                request
                    .get("frame")
                    .filter(|v| !v.is_null())
                    .map(|f| [number(&f[0]), number(&f[1])]),
                match request.get("bumpers").filter(|v| !v.is_null()) {
                    Some(b) => std::array::from_fn(|i| number(&b[i])),
                    None => [0.0; 4],
                },
                &vertices,
                number(&request["robotRadius"]),
            )))
        }
        Some("angularAcceleration") => {
            let points = |key: &str| {
                request[key]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .map(|p| crate::field::Point2d {
                        x_m: number(&p[0]),
                        y_m: number(&p[1]),
                    })
                    .collect::<Vec<_>>()
            };
            Ok(json!(crate::drive_model::default_angular_acceleration(
                request["kind"].as_str().unwrap_or("swerve"),
                &points("moduleOffsets"),
                &points("vertices"),
                request
                    .get("frame")
                    .filter(|v| !v.is_null())
                    .map(|f| [number(&f[0]), number(&f[1])]),
                match request.get("bumpers").filter(|v| !v.is_null()) {
                    Some(b) => std::array::from_fn(|i| number(&b[i])),
                    None => [0.0; 4],
                },
                request
                    .get("mecanumTurnRadius")
                    .filter(|v| !v.is_null())
                    .map(number),
                number(&request["robotRadius"]),
                request
                    .get("gyrationSq")
                    .filter(|v| !v.is_null())
                    .map(number),
                number(&request["acceleration"]),
            )))
        }
        Some("limits") => {
            let triple = |value: &Value| [number(&value[0]), number(&value[1]), number(&value[2])];
            let legs = request["legs"]
                .as_array()
                .ok_or("legs must be an array")?
                .iter()
                .map(triple)
                .collect::<Vec<_>>();
            Ok(json!(crate::drive_model::limits_warning(
                request["route"].as_str(),
                triple(&request["full"]),
                &legs
            )))
        }
        Some("angular") => Ok(json!(crate::drive_model::angular_limit(
            number(&request["stated"]),
            number(&request["linear"]),
            number(&request["radius"])
        ))),
        Some("console") => {
            let (quiet, silenced) = console_settings(request)?;
            crate::worker_pool::set_console(quiet, silenced);
            let (quiet, silenced) = crate::worker_pool::console_settings();
            let names: Vec<_> = crate::auto_log::WarningCode::ALL
                .into_iter()
                .filter(|code| silenced & (1 << code.code()) != 0)
                .map(crate::auto_log::WarningCode::name)
                .collect();
            Ok(json!({"quiet": quiet, "silenced": names}))
        }
        _ => Err("unknown authoring query".into()),
    }
}

#[cfg(test)]
mod console_tests {
    use super::*;

    #[test]
    fn a_console_query_reads_quiet_and_the_named_codes() {
        assert_eq!(console_settings(&json!({"op": "console"})), Ok((false, 0)));
        assert_eq!(
            console_settings(&json!({"quiet": true, "silenced": ["crossingFailed", "bias"]})),
            Ok((true, (1 << 8) | (1 << 10)))
        );
        assert_eq!(
            console_settings(&json!({"silenced": ["crossing"]})),
            Err("unknown warning code 'crossing'".to_string())
        );
    }
}
