//! a route whose JSON names no planning mode takes the
//! `TEMPO_PLANNING_MODE` environment variable, and is `Robot` without it or
//! with a value the variable does not take.
//! The variable is the process's, so this file holds one test, which sets it
//! in turn.

use serde_json::json;
use tempo_core::auto_runtime::{route_from_json, PlanningMode};

#[test]
fn a_route_without_a_planning_mode_takes_the_environment_variable() {
    let route = json!({
        "startPose": [1.0, 1.0, 0.0],
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.4,
            "gains": [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            "replan": {
                "enabled": false,
                "trackingErrorThresholdM": 0.5,
                "minIntervalS": 0.5,
                "blendDurationS": 0.25
            },
            "translationTolM": 0.05,
            "rotationTolRad": 0.05,
            "preplanAhead": 1
        },
        "segments": [{
            "target": [3.0, 1.0],
            "constraints": [3.0, 2.0, 2.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
            "followScalar": 0.0,
            "followBase": "TRAJECTORY",
            "curveStyle": "SMOOTH",
            "hasUntil": false,
            "runBefore": [],
            "runDuring": [],
            "runAfter": [],
            "triggers": []
        }]
    })
    .to_string();
    let mode = || route_from_json(&route).map(|(config, _, _)| config.planning_mode);
    std::env::remove_var("TEMPO_PLANNING_MODE");
    assert_eq!(mode(), Ok(PlanningMode::Robot));
    std::env::set_var("TEMPO_PLANNING_MODE", "replay");
    assert_eq!(mode(), Ok(PlanningMode::Replay));
    std::env::set_var("TEMPO_PLANNING_MODE", "robot");
    assert_eq!(mode(), Ok(PlanningMode::Robot));
    std::env::set_var("TEMPO_PLANNING_MODE", "fast");
    assert_eq!(mode(), Ok(PlanningMode::Robot));
    // the route's own key wins over the variable
    std::env::set_var("TEMPO_PLANNING_MODE", "replay");
    let mut named: serde_json::Value = serde_json::from_str(&route).unwrap();
    named["config"]["planningMode"] = json!("robot");
    let (config, _, _) = route_from_json(&named.to_string()).unwrap();
    assert_eq!(config.planning_mode, PlanningMode::Robot);
    std::env::remove_var("TEMPO_PLANNING_MODE");
}
