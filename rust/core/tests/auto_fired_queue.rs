//! the fired-hook queue across the C ABI: a host buffer smaller than one
//! tick's firings takes the oldest ones and the rest wait for the next drain,
//! and a runtime a panic poisoned hands out nothing it queued.

use std::ffi::c_void;

use tempo_core::ffi::{
    tempo_auto_drain_fired, tempo_auto_free, tempo_auto_new, tempo_auto_tick, tempo_free_pack,
    tempo_load_pack,
};

const PACK: &str = r#"
[meta]
name = "Test"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;

/// one leg that fires three runDuring hooks as it starts driving, its plan
/// made in the tick that starts it (`planningMode`).
const ROUTE: &str = r#"{
  "schema": "tempo.sequencing-route/v1",
  "originAlliance": "BLUE",
  "startPose": [2.0, 5.0, 0.0],
  "config": {
    "planningMode": "replay",
    "robotRadiusM": 0.4,
    "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
    "replan": {
      "enabled": false,
      "trackingErrorThresholdM": 0.25,
      "minIntervalS": 0.1,
      "blendDurationS": 0.25,
      "asyncReplan": false
    },
    "translationTolM": 0.05,
    "rotationTolRad": 0.05,
    "preplanAhead": 0,
    "maxAngularVelocityRadS": 0.0,
    "followerLatencyS": 0.0,
    "footprintPlainCircle": true
  },
  "avoidZoneMask": "0",
  "segments": [
    {
      "target": [6.0, 5.0],
      "constraints": [2.0, 2.0, 5.0, 0.0, 0.0, 0.0],
      "rotation": { "startHeadingRad": 0.0, "faceTravel": false, "keyframes": [] },
      "runBefore": [],
      "runDuring": ["a", "b", "c"],
      "runAfter": [],
      "triggers": [],
      "hasUntil": false,
      "followBase": "TRAJECTORY",
      "followScalar": 0.0,
      "curveStyle": "SMOOTH",
      "advanced": false
    }
  ]
}"#;

fn auto() -> (*mut c_void, *mut c_void) {
    let pack = unsafe { tempo_load_pack(PACK.as_ptr(), PACK.len() as u32) };
    assert!(!pack.is_null());
    let auto = unsafe { tempo_auto_new(pack, ROUTE.as_ptr(), ROUTE.len() as u32, 0) };
    assert!(!auto.is_null());
    (pack, auto)
}

unsafe fn tick(auto: *mut c_void, now_s: f64, fired: &mut [u32]) -> i32 {
    let mut speeds = [f64::NAN; 3];
    tempo_auto_tick(
        auto,
        2.0,
        5.0,
        0.0,
        now_s,
        0,
        0,
        0,
        std::ptr::null(),
        0,
        speeds.as_mut_ptr(),
        fired.as_mut_ptr(),
        (fired.len() / 3) as u32,
    )
}

#[test]
fn firings_past_the_buffer_stay_queued_for_the_next_drain() {
    let (pack, auto) = auto();
    let mut fired = [u32::MAX; 6];
    let rc = unsafe { tick(auto, 0.0, &mut fired) };
    assert_eq!(rc, 3, "the tick reports every firing");
    assert_eq!(fired, [0, 0, 0, 0, 0, 1], "the first two, oldest first");
    let n = unsafe { tempo_auto_drain_fired(auto, fired.as_mut_ptr(), 2) };
    assert_eq!(n, 1, "the third was kept, not dropped");
    assert_eq!(&fired[..3], &[0, 0, 2]);
    let n = unsafe { tempo_auto_drain_fired(auto, fired.as_mut_ptr(), 2) };
    assert_eq!(n, 0);
    unsafe { tempo_auto_free(auto) };
    unsafe { tempo_free_pack(pack) };
}

// the injected panic is armed only under debug_assertions.
#[cfg(debug_assertions)]
#[test]
fn a_poisoned_runtime_drains_nothing() {
    let (pack, auto) = auto();
    let mut fired = [u32::MAX; 3];
    assert_eq!(unsafe { tick(auto, 0.0, &mut fired) }, 3);
    unsafe { tempo_core::ffi::auto_runtime_test_inject_panic_once(auto) };
    assert_eq!(unsafe { tick(auto, 0.02, &mut fired) }, -1);
    let n = unsafe { tempo_auto_drain_fired(auto, fired.as_mut_ptr(), 1) };
    assert_eq!(n, 0, "two firings are queued, but the handle is poisoned");
    unsafe { tempo_auto_free(auto) };
    unsafe { tempo_free_pack(pack) };
}
