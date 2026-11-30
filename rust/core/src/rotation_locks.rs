//! Rotation Locks and Keys.
//!
//! A Rotation Lock freezes whatever heading the robot has where it is placed;
//! a Rotation Key lets it turn again. Both sit on a leg at a fraction of that
//! leg's path distance. A Lock stays in force across waypoints until a Key,
//! so a route resolves its markers in drive order into one held stretch per
//! leg it touches ([`resolve_spans`]). A rotation target, a waypoint heading
//! or an aim inside a stretch is ignored, with a warning ([`LockWarning`]).
//! The texts are pinned by
//! `tests/fixtures/api/rotationLocks.json`, which the bindings and the editor
//! also read.

use crate::rotation::HeadingSpec;
use serde::{Deserialize, Serialize};

/// Which marker: a Lock starts a held stretch, a Key ends it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarkerKind {
    Lock,
    Key,
}

/// One authored marker on a leg.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LockMarker {
    /// Fraction of the leg's path distance, in [0, 1].
    pub at: f64,
    pub kind: MarkerKind,
}

/// A stretch of one leg where the heading stays fixed, as fractions of the
/// leg's path distance. A stretch that a Lock on an earlier leg carried in
/// starts at 0 and holds there too; one that a Lock on this leg opens holds
/// only after its Lock, so a rotation target at the Lock itself is reached
/// before the hold begins.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LockSpan {
    pub from: f64,
    pub to: f64,
    /// The leg starts locked: a Lock on an earlier leg is still in force.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub entered_locked: bool,
}

impl LockSpan {
    /// Whether a heading due at fraction `at` falls inside the hold.
    pub fn holds(&self, at: f64) -> bool {
        at <= self.to && (at > self.from || self.entered_locked)
    }

    /// Whether anything active from fraction `from` to the leg's end meets
    /// the hold for more than a point.
    fn meets(&self, from: f64) -> bool {
        self.to > from.max(self.from) || self.entered_locked && from <= self.to
    }
}

/// A conflict the Lock wins, or a Lock with no Key after it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LockWarning {
    /// A rotation target or waypoint heading inside a held stretch is
    /// ignored. Both reach the core as keyframes, so one text names both.
    HeadingIgnored,
    /// An aim does not turn the robot inside a held stretch.
    AimIgnored,
    /// A Lock is never released; the robot holds its heading to the end.
    NeverReleased,
}

impl LockWarning {
    /// The fixture key for this warning.
    pub fn key(self) -> &'static str {
        match self {
            Self::HeadingIgnored => "headingInLock",
            Self::AimIgnored => "aimInLock",
            Self::NeverReleased => "lockNeverReleased",
        }
    }

    /// The warning text naming leg `leg`, counted from 1.
    pub fn message(self, leg: usize) -> String {
        let reason = match self {
            Self::HeadingIgnored => {
                "a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored"
            }
            Self::AimIgnored => {
                "an aim is inside a Rotation Lock; the Lock wins and the aim does not turn the robot until a Rotation Key"
            }
            Self::NeverReleased => {
                "a Rotation Lock is never released by a Rotation Key; the robot holds its heading to the end of the route"
            }
        };
        format!("Leg {leg}: {reason}.")
    }
}

/// Read a leg's `rotationLocks` (route JSON) or `rotation_locks` (preview
/// JSON): an array of `{"at": fraction, "kind": "lock" | "key"}`. A missing
/// field is no markers.
pub fn markers_from_json(
    value: Option<&serde_json::Value>,
    context: &str,
) -> Result<Vec<LockMarker>, String> {
    let Some(value) = value else {
        return Ok(Vec::new());
    };
    let entries = value
        .as_array()
        .ok_or_else(|| format!("{context}: expected an array"))?;
    entries
        .iter()
        .enumerate()
        .map(|(i, entry)| {
            let here = format!("{context}[{i}]");
            let fields = entry
                .as_object()
                .ok_or_else(|| format!("{here}: expected an object"))?;
            for key in fields.keys() {
                if !matches!(key.as_str(), "at" | "kind") {
                    return Err(format!("{here}: unknown field '{key}'"));
                }
            }
            let at = fields
                .get("at")
                .and_then(serde_json::Value::as_f64)
                .filter(|at| (0.0..=1.0).contains(at))
                .ok_or_else(|| format!("{here}.at: expected a fraction from 0 to 1"))?;
            let kind = match fields.get("kind").and_then(serde_json::Value::as_str) {
                Some("lock") => MarkerKind::Lock,
                Some("key") => MarkerKind::Key,
                _ => return Err(format!("{here}.kind: expected \"lock\" or \"key\"")),
            };
            Ok(LockMarker { at, kind })
        })
        .collect()
}

/// Resolve each leg's markers, in drive order, into the stretches each leg
/// holds. Markers on one leg apply in order of fraction; at one fraction
/// every Lock applies before every Key, so a Lock and a Key at the same place
/// leave the robot free to turn from there. A Lock while locked and a Key
/// while unlocked change nothing. Also returns the leg (index) whose Lock is
/// still in force at the route's end.
pub fn resolve_spans(legs: &[&[LockMarker]]) -> (Vec<Vec<LockSpan>>, Option<usize>) {
    let mut open: Option<usize> = None;
    let mut spans = Vec::with_capacity(legs.len());
    for (leg, markers) in legs.iter().enumerate() {
        let mut ordered: Vec<LockMarker> = markers.to_vec();
        ordered.sort_by(|a, b| {
            a.at.total_cmp(&b.at)
                .then_with(|| (a.kind == MarkerKind::Key).cmp(&(b.kind == MarkerKind::Key)))
        });
        let mut here = Vec::new();
        let mut from = open.map(|_| (0.0, true));
        for marker in ordered {
            match (marker.kind, from) {
                (MarkerKind::Lock, None) => {
                    from = Some((marker.at, false));
                    open = Some(leg);
                }
                (MarkerKind::Key, Some((start, entered_locked))) => {
                    if marker.at > start || entered_locked {
                        here.push(LockSpan {
                            from: start,
                            to: marker.at,
                            entered_locked,
                        });
                    }
                    from = None;
                    open = None;
                }
                _ => {}
            }
        }
        if let Some((start, entered_locked)) = from {
            if start < 1.0 || entered_locked {
                here.push(LockSpan {
                    from: start,
                    to: 1.0,
                    entered_locked,
                });
            }
        }
        spans.push(here);
    }
    (spans, open)
}

/// Give `spec` its held stretches and drop every keyframe inside one, with
/// one warning when any was dropped.
pub fn apply_spans(spec: &mut HeadingSpec, spans: Vec<LockSpan>) -> Vec<LockWarning> {
    let mut warnings = Vec::new();
    spec.keyframes.retain(|key| {
        if !spans.iter().any(|span| span.holds(key.at_fraction)) {
            return true;
        }
        if !warnings.contains(&LockWarning::HeadingIgnored) {
            warnings.push(LockWarning::HeadingIgnored);
        }
        false
    });
    spec.rotation_locks = spans;
    warnings
}

/// Whether an aim active from fraction `from` to the leg's end meets any
/// held stretch of `spans`.
pub fn aim_meets(spans: &[LockSpan], from: f64) -> bool {
    spans.iter().any(|span| span.meets(from))
}

/// Whether fraction `at` of a leg's path lies in one of its held stretches,
/// both ends included: the robot is between a Lock and its Key.
pub fn locked_at(spans: &[LockSpan], at: f64) -> bool {
    spans
        .iter()
        .any(|span| at <= span.to && (at >= span.from || span.entered_locked))
}

/// The stretches of a leg still ahead after a replan that keeps `covered`
/// meters of a `covered + ahead` meter path behind it, as fractions of the
/// path ahead. The rescaling matches the one a replan applies to keyframes.
pub fn spans_ahead(spans: &[LockSpan], covered: f64, ahead: f64) -> Vec<LockSpan> {
    if ahead <= 1e-9 {
        return Vec::new();
    }
    let total = covered + ahead;
    spans
        .iter()
        .filter_map(|span| {
            let to = if span.to >= 1.0 {
                1.0
            } else {
                ((span.to * total - covered) / ahead).min(1.0)
            };
            if to < 0.0 {
                return None;
            }
            let from = (span.from * total - covered) / ahead;
            Some(if from <= 0.0 {
                LockSpan {
                    from: 0.0,
                    to,
                    entered_locked: true,
                }
            } else {
                LockSpan {
                    from: from.min(1.0),
                    to,
                    entered_locked: false,
                }
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lock(at: f64) -> LockMarker {
        LockMarker {
            at,
            kind: MarkerKind::Lock,
        }
    }

    fn key(at: f64) -> LockMarker {
        LockMarker {
            at,
            kind: MarkerKind::Key,
        }
    }

    #[test]
    fn a_lock_carries_across_waypoints_until_its_key() {
        let legs: [&[LockMarker]; 4] = [&[lock(0.4)], &[], &[key(0.3), lock(0.8)], &[key(0.5)]];
        let (spans, open) = resolve_spans(&legs);
        assert_eq!(open, None);
        assert_eq!(
            spans,
            vec![
                vec![LockSpan {
                    from: 0.4,
                    to: 1.0,
                    entered_locked: false
                }],
                vec![LockSpan {
                    from: 0.0,
                    to: 1.0,
                    entered_locked: true
                }],
                vec![
                    LockSpan {
                        from: 0.0,
                        to: 0.3,
                        entered_locked: true
                    },
                    LockSpan {
                        from: 0.8,
                        to: 1.0,
                        entered_locked: false
                    }
                ],
                vec![LockSpan {
                    from: 0.0,
                    to: 0.5,
                    entered_locked: true
                }],
            ]
        );
    }

    #[test]
    fn an_unreleased_lock_names_its_leg_and_extra_markers_change_nothing() {
        let legs: [&[LockMarker]; 3] = [&[key(0.2)], &[lock(0.7), lock(0.9)], &[]];
        let (spans, open) = resolve_spans(&legs);
        assert_eq!(open, Some(1));
        assert!(spans[0].is_empty());
        assert_eq!(spans[1].len(), 1);
        assert_eq!(spans[1][0].from, 0.7);
        assert!(spans[2][0].entered_locked);
    }

    #[test]
    fn markers_out_of_order_apply_by_fraction() {
        let legs: [&[LockMarker]; 1] = [&[key(0.6), lock(0.2)]];
        let (spans, open) = resolve_spans(&legs);
        assert_eq!(open, None);
        assert_eq!(
            spans[0],
            vec![LockSpan {
                from: 0.2,
                to: 0.6,
                entered_locked: false
            }]
        );
    }

    #[test]
    fn a_target_at_the_lock_is_kept_and_one_inside_is_dropped() {
        let mut spec = HeadingSpec::hold(0.0);
        for (at, angle) in [(0.3, 0.5), (0.5, 0.7), (1.0, 1.0)] {
            spec.keyframes.push(crate::rotation::RotationKeyframe {
                at_fraction: at,
                angle_rad: angle,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
        }
        let warnings = apply_spans(
            &mut spec,
            vec![LockSpan {
                from: 0.3,
                to: 1.0,
                entered_locked: false,
            }],
        );
        assert_eq!(spec.keyframes.len(), 1);
        assert_eq!(spec.keyframes[0].at_fraction, 0.3);
        assert_eq!(warnings, vec![LockWarning::HeadingIgnored]);
        assert!(spec.holds_enabled());
    }

    #[test]
    fn a_replan_keeps_each_stretch_at_its_place_on_the_path() {
        let spans = [
            LockSpan {
                from: 0.2,
                to: 0.4,
                entered_locked: false,
            },
            LockSpan {
                from: 0.6,
                to: 1.0,
                entered_locked: false,
            },
        ];
        // 3 m of a 10 m leg are behind the robot: it stands inside the first
        // stretch, which now starts where it stands.
        let ahead = spans_ahead(&spans, 3.0, 7.0);
        assert_eq!(ahead.len(), 2);
        assert!(ahead[0].entered_locked && (ahead[0].to - 1.0 / 7.0).abs() < 1e-12);
        assert!((ahead[1].from - 3.0 / 7.0).abs() < 1e-12 && ahead[1].to == 1.0);
        assert!(spans_ahead(&spans, 5.0, 5.0)[0].from > 0.0);
    }

    #[test]
    fn ties_resolve_as_the_shared_fixture_lists() {
        let fixture: serde_json::Value = serde_json::from_str(
            &std::fs::read_to_string(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../tests/fixtures/api/rotationLocks.json"
            ))
            .unwrap(),
        )
        .unwrap();
        for case in fixture["ties"].as_array().unwrap() {
            let markers: Vec<_> = case["markers"]
                .as_array()
                .unwrap()
                .iter()
                .map(|entry| match entry[0].as_str().unwrap() {
                    "lock" => lock(entry[1].as_f64().unwrap()),
                    _ => key(entry[1].as_f64().unwrap()),
                })
                .collect();
            let before = [lock(1.0)];
            let legs: Vec<&[LockMarker]> = if case["enteredLocked"].as_bool().unwrap() {
                vec![&before, &markers]
            } else {
                vec![&markers]
            };
            let (_, open) = resolve_spans(&legs);
            assert_eq!(
                open.is_some(),
                case["lockedAtEnd"].as_bool().unwrap(),
                "{case}"
            );
        }
    }

    #[test]
    fn a_leg_holds_its_heading_inside_its_spans_or_everywhere_under_the_switch() {
        let mut spec = HeadingSpec::hold(0.0);
        assert!(!spec.holds_enabled() && !spec.holds_heading_at(0.5));
        spec.rotation_locks = vec![LockSpan {
            from: 0.4,
            to: 0.6,
            entered_locked: false,
        }];
        assert!(spec.holds_enabled());
        assert!(spec.holds_heading_at(0.5) && spec.holds_heading_at(0.4));
        assert!(!spec.holds_heading_at(0.2) && !spec.holds_heading_at(0.7));
        spec.rotation_locks.clear();
        spec.no_narrow_turns = true;
        assert!(spec.holds_enabled() && spec.holds_heading_at(0.2));
    }

    #[test]
    fn markers_parse_and_refuse_bad_entries() {
        let json: serde_json::Value =
            serde_json::from_str(r#"[{"at": 0.25, "kind": "lock"}, {"at": 1, "kind": "key"}]"#)
                .unwrap();
        assert_eq!(
            markers_from_json(Some(&json), "rotationLocks").unwrap(),
            vec![lock(0.25), key(1.0)]
        );
        for bad in [
            r#"{"at": 0.2}"#,
            r#"[{"at": 1.5, "kind": "lock"}]"#,
            r#"[{"at": 0.5, "kind": "hold"}]"#,
            r#"[{"at": 0.5, "kind": "lock", "angle": 1}]"#,
        ] {
            let json: serde_json::Value = serde_json::from_str(bad).unwrap();
            assert!(
                markers_from_json(Some(&json), "rotationLocks").is_err(),
                "{bad}"
            );
        }
    }
}
