//! What a route's runtime reports to the bindings' `TempoLogging` consumers.
//!
//! A binding sets one mask per runtime ([`AutoLog::set_mask`]) from the
//! items its consumers asked for. An item whose bit is clear is never
//! computed or queued, so a runtime nobody logs pays one mask test at each
//! place an item could arise and never allocates for it.
//!
//! Two channels carry the items across the C ABI:
//!
//! - Events (replans, give-ups, arrivals, rotation events, warnings) wait in
//!   a capped queue the binding drains after each tick, oldest first. The
//!   queue's storage is reserved when an event bit is first set, so a push
//!   never allocates; a warning's text is the one allocation, made only
//!   when a warning arises and its bit is set.
//! - Per-tick values (planned pose, target, error, planned speeds, timing)
//!   are computed when the binding reads them, into a fixed frame, only for
//!   the bits that are set.
//!
//! The planned path and the zones in use are read on demand, by plan key
//! and by leg, never per tick.

/// Bit positions of the logging items, shared by every binding
/// (`tests/fixtures/api/logging.json`). The core acts on the bits named
/// below; the others are the bindings' own and the core ignores them.
pub mod item {
    pub const POSE: u32 = 0;
    pub const PLANNED_POSE: u32 = 1;
    pub const PATH: u32 = 2;
    pub const TARGET: u32 = 3;
    pub const ERROR: u32 = 4;
    pub const SPEEDS: u32 = 5;
    pub const PLANNED_SPEEDS: u32 = 6;
    pub const REPLANS: u32 = 7;
    pub const CONNECTS: u32 = 8;
    pub const GIVE_UPS: u32 = 9;
    pub const COMMANDS: u32 = 10;
    pub const ROTATION_EVENTS: u32 = 11;
    pub const ARRIVALS: u32 = 12;
    pub const WARNINGS: u32 = 13;
    pub const STATE: u32 = 14;
    pub const ZONES: u32 = 15;
    pub const TIMING: u32 = 16;
    pub const PRE_PLAN: u32 = 17;
    pub const CALIBRATION: u32 = 18;
    /// How many items there are.
    pub const COUNT: u32 = 19;
}

/// The mask bit of item `bit`.
pub const fn bit(bit: u32) -> u32 {
    1 << bit
}

/// The bits whose items arrive as events.
pub const EVENT_BITS: u32 = bit(item::REPLANS)
    | bit(item::GIVE_UPS)
    | bit(item::ARRIVALS)
    | bit(item::ROTATION_EVENTS)
    | bit(item::WARNINGS);

/// The most events one runtime holds between drains. A binding drains after
/// every tick, so the queue holds one loop's events; past this many the
/// newest are counted in [`AutoLog::dropped`] and not kept, and frame slot 20
/// reports the count.
pub const EVENT_CAPACITY: usize = 64;

/// Why a leg's follower asked for a new plan mid-leg.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplanReason {
    /// The robot was farther from the planned path than the replan threshold.
    OffPath,
    /// The robot was on its path but more than twice the replan threshold
    /// behind the reference's clock.
    BehindSchedule,
    /// The pose estimate jumped farther than the robot can move in one loop.
    Relocalized,
    /// The leg started on a partial route made for speed, and asked for its
    /// full route.
    FullRoute,
    /// The robot reached a point of a terrain crossing after the plan in
    /// flight was asked for, so it is asked for again from there.
    Crossing,
}

impl ReplanReason {
    /// The code a binding reads (`replanReasons` in the logging fixture).
    pub fn code(self) -> u32 {
        match self {
            ReplanReason::OffPath => 0,
            ReplanReason::BehindSchedule => 1,
            ReplanReason::Relocalized => 2,
            ReplanReason::FullRoute => 3,
            ReplanReason::Crossing => 4,
        }
    }
}

/// How a replan ended: its plan installed, or no plan came of it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReplanOutcome {
    pub reason: ReplanReason,
    pub installed: bool,
    /// The robot's distance from the planned path when the replan was asked
    /// for, meters.
    pub tracking_error_m: f64,
}

/// Why a leg gave up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GiveUpCause {
    /// The leg's `giveUpAfter` time ran out.
    Timeout,
    /// No route to the leg's target exists; the leg was skipped.
    NoRoute,
    /// The leg's plan did not land within the hold watchdog; the leg was
    /// skipped.
    PlanStuck,
    /// The leg stalled: the binding's stall watchdog ended it, or the robot
    /// rested short of the leg's heading (the core's heading-stall watchdog).
    Stalled,
    /// A terrain crossing the leg named failed.
    Crossing,
}

impl GiveUpCause {
    /// The code a binding reads (`giveUpCauses` in the logging fixture).
    pub fn code(self) -> u32 {
        match self {
            GiveUpCause::Timeout => 0,
            GiveUpCause::NoRoute => 1,
            GiveUpCause::PlanStuck => 2,
            GiveUpCause::Stalled => 3,
            GiveUpCause::Crossing => 4,
        }
    }
}

/// What kind of console line a warning is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WarningCode {
    /// A leg's accepted narrow-turn exception.
    NarrowTurn,
    /// A leg held at rest for its plan.
    PlanWait,
    /// A leg gave up while it held for its plan or short of its heading,
    /// or a leg with no route holds a heading its outline does not fit at.
    LegGaveUp,
    /// A planning worker panicked; the auto stops.
    WorkerFault,
    /// The route's junctions were not negotiated in time.
    Junctions,
    /// A coast toward a stop was slowed to stay clear of an obstacle.
    Coast,
    /// An `arrival(through)` corner carries no speed, or a stopping leg misses its arrival.
    Arrival,
    /// The follower holds its path but not its profile's speed.
    SpeedDeficit,
    /// A terrain crossing was left out of its leg's plan, left the leg
    /// without a route, failed, or was still owed when the leg ended.
    CrossingFailed,
    /// The pose getter did not show the route's odometry reset in time.
    PoseReset,
    /// A waypoint's bias was shortened or left out to clear an obstacle.
    Bias,
    /// A replan found no clear way back onto the planned path ahead and
    /// drove a new path to the target.
    Rejoin,
}

impl WarningCode {
    /// The code a binding reads (`warningCodes` in the logging fixture).
    pub const fn code(self) -> u32 {
        match self {
            WarningCode::NarrowTurn => 0,
            WarningCode::PlanWait => 1,
            WarningCode::LegGaveUp => 2,
            WarningCode::WorkerFault => 3,
            WarningCode::Junctions => 4,
            WarningCode::Coast => 5,
            WarningCode::Arrival => 6,
            WarningCode::SpeedDeficit => 7,
            WarningCode::CrossingFailed => 8,
            WarningCode::PoseReset => 9,
            WarningCode::Bias => 10,
            WarningCode::Rejoin => 11,
        }
    }

    /// Every code, in the order of [`Self::code`].
    pub const ALL: [WarningCode; 12] = [
        WarningCode::NarrowTurn,
        WarningCode::PlanWait,
        WarningCode::LegGaveUp,
        WarningCode::WorkerFault,
        WarningCode::Junctions,
        WarningCode::Coast,
        WarningCode::Arrival,
        WarningCode::SpeedDeficit,
        WarningCode::CrossingFailed,
        WarningCode::PoseReset,
        WarningCode::Bias,
        WarningCode::Rejoin,
    ];

    /// The name a binding and the logging fixture give the code, such as
    /// `planWait`.
    pub fn name(self) -> &'static str {
        match self {
            WarningCode::NarrowTurn => "narrowTurn",
            WarningCode::PlanWait => "planWait",
            WarningCode::LegGaveUp => "legGaveUp",
            WarningCode::WorkerFault => "workerFault",
            WarningCode::Junctions => "junctions",
            WarningCode::Coast => "coast",
            WarningCode::Arrival => "arrival",
            WarningCode::SpeedDeficit => "speedDeficit",
            WarningCode::CrossingFailed => "crossingFailed",
            WarningCode::PoseReset => "poseReset",
            WarningCode::Bias => "bias",
            WarningCode::Rejoin => "rejoin",
        }
    }

    /// Whether the line ends the auto. Such a line prints whatever the
    /// console settings ([`crate::worker_pool::set_console`]).
    pub fn is_fatal(self) -> bool {
        self == WarningCode::WorkerFault
    }
}

/// One queued event. `leg` is the index of the leg it concerns.
#[derive(Debug, Clone, PartialEq)]
pub enum LogEvent {
    Replan {
        leg: u32,
        outcome: ReplanOutcome,
    },
    GiveUp {
        leg: u32,
        cause: GiveUpCause,
        /// The robot's pose as the leg gave up, NaN where none was known.
        x_m: f64,
        y_m: f64,
        heading_rad: f64,
    },
    Arrival {
        leg: u32,
        /// Whether the robot ended inside the leg's arrival tolerance.
        reached: bool,
        /// Distance from the leg's target, meters.
        translation_error_m: f64,
        /// Heading error against the leg's end heading, radians in
        /// (-pi, pi]; NaN for a leg with no end heading.
        rotation_error_rad: f64,
    },
    /// A reactive aim took over the heading.
    Aim {
        leg: u32,
        aim: u32,
        heading_rad: f64,
    },
    Warning {
        code: WarningCode,
        text: String,
    },
}

impl LogEvent {
    /// The event kind a binding reads (`eventKinds` in the logging fixture).
    pub fn kind(&self) -> u32 {
        match self {
            LogEvent::Replan { .. } => 1,
            LogEvent::GiveUp { .. } => 2,
            LogEvent::Arrival { .. } => 3,
            LogEvent::Aim { .. } => 4,
            LogEvent::Warning { .. } => 5,
        }
    }
}

/// How many f64 slots one event takes in `tempo_auto_log_v1`'s buffer.
pub const EVENT_SLOTS: usize = 8;

impl LogEvent {
    /// The event's slots: `[kind, leg, a, b, c, d, e, text bytes]`. Each
    /// kind's `a` to `e` are documented on `tempo_auto_log_v1`.
    pub fn slots(&self) -> [f64; EVENT_SLOTS] {
        let flag = |value: bool| if value { 1.0 } else { 0.0 };
        let kind = f64::from(self.kind());
        match self {
            LogEvent::Replan { leg, outcome } => [
                kind,
                f64::from(*leg),
                f64::from(outcome.reason.code()),
                flag(outcome.installed),
                outcome.tracking_error_m,
                f64::NAN,
                f64::NAN,
                0.0,
            ],
            LogEvent::GiveUp {
                leg,
                cause,
                x_m,
                y_m,
                heading_rad,
            } => [
                kind,
                f64::from(*leg),
                f64::from(cause.code()),
                *x_m,
                *y_m,
                *heading_rad,
                f64::NAN,
                0.0,
            ],
            LogEvent::Arrival {
                leg,
                reached,
                translation_error_m,
                rotation_error_rad,
            } => [
                kind,
                f64::from(*leg),
                flag(*reached),
                *translation_error_m,
                *rotation_error_rad,
                f64::NAN,
                f64::NAN,
                0.0,
            ],
            LogEvent::Aim {
                leg,
                aim,
                heading_rad,
            } => [
                kind,
                f64::from(*leg),
                f64::from(*aim),
                *heading_rad,
                f64::NAN,
                f64::NAN,
                f64::NAN,
                0.0,
            ],
            LogEvent::Warning { code, text } => [
                kind,
                f64::NAN,
                f64::from(code.code()),
                f64::NAN,
                f64::NAN,
                f64::NAN,
                f64::NAN,
                text.len() as f64,
            ],
        }
    }

    /// The UTF-8 text the event carries, empty for every kind but a warning.
    pub fn text(&self) -> &str {
        match self {
            LogEvent::Warning { text, .. } => text,
            _ => "",
        }
    }
}

/// How many f64 slots the per-tick frame of `tempo_auto_log_v1` holds.
pub const FRAME_SLOTS: usize = 21;

/// One runtime's logging state: which items are on, the queued events, and
/// the timing the last tick measured.
#[derive(Debug, Default)]
pub struct AutoLog {
    mask: u32,
    events: std::collections::VecDeque<LogEvent>,
    dropped: u64,
    /// the wall time of the last tick, seconds, NaN until one is measured
    pub(crate) tick_s: f64,
}

impl AutoLog {
    /// The warning events queued, oldest first.
    #[cfg(test)]
    pub(crate) fn warnings(&self) -> Vec<(WarningCode, String)> {
        self.events
            .iter()
            .filter_map(|event| match event {
                LogEvent::Warning { code, text } => Some((*code, text.clone())),
                _ => None,
            })
            .collect()
    }

    pub fn new() -> Self {
        AutoLog {
            mask: 0,
            events: std::collections::VecDeque::new(),
            dropped: 0,
            tick_s: f64::NAN,
        }
    }

    /// The items on, a bit each ([`item`]).
    pub fn mask(&self) -> u32 {
        self.mask
    }

    /// Turn on exactly the items in `mask`. Turning an event item off drops
    /// the events of that kind still queued.
    pub fn set_mask(&mut self, mask: u32) {
        self.mask = mask;
        if mask & EVENT_BITS != 0 && self.events.capacity() < EVENT_CAPACITY {
            self.events.reserve_exact(EVENT_CAPACITY);
        }
        self.events.retain(|event| mask & event_bit(event) != 0);
        if mask & bit(item::TIMING) == 0 {
            self.tick_s = f64::NAN;
        }
    }

    /// Whether item `bit_index` is on.
    #[inline]
    pub fn on(&self, bit_index: u32) -> bool {
        self.mask & bit(bit_index) != 0
    }

    /// Queue `event` if its item is on and the queue has room.
    pub fn push(&mut self, event: LogEvent) {
        if self.mask & event_bit(&event) == 0 {
            return;
        }
        if self.events.len() >= EVENT_CAPACITY {
            self.dropped += 1;
            return;
        }
        self.events.push_back(event);
    }

    /// How many events wait.
    pub fn pending(&self) -> usize {
        self.events.len()
    }

    /// The oldest event, if any.
    pub fn front(&self) -> Option<&LogEvent> {
        self.events.front()
    }

    /// Take the oldest event.
    pub fn pop(&mut self) -> Option<LogEvent> {
        self.events.pop_front()
    }

    /// Events not kept because the queue was full.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Take the oldest events into `events`, [`EVENT_SLOTS`] slots each, with
    /// their text one after another in `text`, while an event fits both;
    /// returns how many were taken. The rest stay queued. A text longer than
    /// all of `text` is cut, at a character boundary, to fit, so no warning
    /// holds the queue; its last slot gives the bytes written.
    pub fn drain_into(&mut self, events: &mut [f64], text: &mut [u8]) -> usize {
        let mut written = 0;
        let mut text_used = 0;
        while (written + 1) * EVENT_SLOTS <= events.len() {
            let Some(event) = self.events.front() else {
                break;
            };
            let full = event.text();
            let room = text.len() - text_used;
            let mut length = full.len();
            if length > room {
                if text_used > 0 {
                    // the next drain has the whole buffer for it
                    break;
                }
                length = room;
                while length > 0 && !full.is_char_boundary(length) {
                    length -= 1;
                }
            }
            let mut slots = event.slots();
            slots[EVENT_SLOTS - 1] = length as f64;
            events[written * EVENT_SLOTS..(written + 1) * EVENT_SLOTS].copy_from_slice(&slots);
            text[text_used..text_used + length].copy_from_slice(&full.as_bytes()[..length]);
            text_used += length;
            self.events.pop_front();
            written += 1;
        }
        written
    }
}

fn event_bit(event: &LogEvent) -> u32 {
    bit(match event {
        LogEvent::Replan { .. } => item::REPLANS,
        LogEvent::GiveUp { .. } => item::GIVE_UPS,
        LogEvent::Arrival { .. } => item::ARRIVALS,
        LogEvent::Aim { .. } => item::ROTATION_EVENTS,
        LogEvent::Warning { .. } => item::WARNINGS,
    })
}

/// The kind of a zone in use ([`ZoneOutline`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZoneKind {
    /// Permanent field structure.
    Obstacle,
    /// A pack avoid zone the route's mask keeps the plan out of.
    Avoid,
    /// An obstacle the route added.
    Custom,
    /// A region the leg's route must stay inside.
    KeepIn,
    /// Terrain: an obstacle unless the leg crosses it.
    Terrain,
}

impl ZoneKind {
    /// The code a binding reads (`zoneKinds` in the logging fixture).
    pub fn code(self) -> u32 {
        match self {
            ZoneKind::Obstacle => 0,
            ZoneKind::Avoid => 1,
            ZoneKind::Custom => 2,
            ZoneKind::KeepIn => 3,
            ZoneKind::Terrain => 4,
        }
    }
}

/// One zone a leg's plan was made around, in the runtime frame.
#[derive(Debug, Clone, PartialEq)]
pub struct ZoneOutline {
    pub kind: ZoneKind,
    pub name: String,
    /// The outline's corners in order; a circle is drawn with
    /// [`CIRCLE_SIDES`] of them.
    pub points: Vec<crate::field::Point2d>,
}

/// How many corners a circle's outline takes.
pub const CIRCLE_SIDES: usize = 24;

/// The outline of `shape`.
pub fn shape_outline(shape: &crate::field::Shape) -> Vec<crate::field::Point2d> {
    use crate::field::Point2d;
    use crate::portable_math::PortableMath;
    match shape {
        crate::field::Shape::Rectangle { min, max } => vec![
            Point2d::new(min.x_m, min.y_m),
            Point2d::new(max.x_m, min.y_m),
            Point2d::new(max.x_m, max.y_m),
            Point2d::new(min.x_m, max.y_m),
        ],
        crate::field::Shape::Polygon { vertices } => vertices.clone(),
        crate::field::Shape::Circle { center, radius_m } => (0..CIRCLE_SIDES)
            .map(|i| {
                let angle = std::f64::consts::TAU * i as f64 / CIRCLE_SIDES as f64;
                let (sin, cos) = angle.sin_cos_p();
                Point2d::new(center.x_m + radius_m * cos, center.y_m + radius_m * sin)
            })
            .collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn warning() -> LogEvent {
        LogEvent::Warning {
            code: WarningCode::Coast,
            text: "w".to_string(),
        }
    }

    #[test]
    fn the_warning_codes_are_the_fixtures_in_code_order() {
        let fixture: serde_json::Value = serde_json::from_str(
            &std::fs::read_to_string(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../tests/fixtures/api/logging.json"
            ))
            .unwrap(),
        )
        .unwrap();
        let names: Vec<&str> = WarningCode::ALL.iter().map(|code| code.name()).collect();
        assert_eq!(serde_json::json!(names), fixture["warningCodes"]);
        for (index, code) in WarningCode::ALL.iter().enumerate() {
            assert_eq!(code.code() as usize, index, "{code:?}");
        }
    }

    #[test]
    fn an_item_that_is_off_queues_nothing() {
        let mut log = AutoLog::new();
        log.push(warning());
        assert_eq!(log.pending(), 0);
        log.set_mask(bit(item::WARNINGS));
        log.push(warning());
        assert_eq!(log.pending(), 1);
    }

    #[test]
    fn a_full_queue_counts_what_it_drops_and_never_grows() {
        let mut log = AutoLog::new();
        log.set_mask(EVENT_BITS);
        let capacity = log.events.capacity();
        for _ in 0..EVENT_CAPACITY + 3 {
            log.push(LogEvent::Aim {
                leg: 0,
                aim: 0,
                heading_rad: 0.0,
            });
        }
        assert_eq!(log.pending(), EVENT_CAPACITY);
        assert_eq!(log.dropped(), 3);
        assert_eq!(log.events.capacity(), capacity);
    }

    #[test]
    fn turning_an_item_off_drops_its_queued_events() {
        let mut log = AutoLog::new();
        log.set_mask(EVENT_BITS);
        log.push(warning());
        log.push(LogEvent::Aim {
            leg: 1,
            aim: 0,
            heading_rad: 0.5,
        });
        log.set_mask(bit(item::ROTATION_EVENTS));
        assert_eq!(log.pending(), 1);
        assert_eq!(log.front().map(LogEvent::kind), Some(4));
    }

    #[test]
    fn a_warning_longer_than_the_text_buffer_is_cut_to_fit() {
        let mut log = AutoLog::new();
        log.set_mask(bit(item::WARNINGS));
        log.push(LogEvent::Warning {
            code: WarningCode::Coast,
            text: "ab\u{e9}cd".to_string(),
        });
        log.push(LogEvent::Warning {
            code: WarningCode::Coast,
            text: "wxyz".to_string(),
        });
        let mut events = [0.0; 2 * EVENT_SLOTS];
        let mut text = [0u8; 3];
        // 'e-acute' takes bytes 2 and 3, so a cut at 3 falls back to 2
        assert_eq!(log.drain_into(&mut events, &mut text), 1);
        assert_eq!(events[EVENT_SLOTS - 1], 2.0);
        assert_eq!(&text[..2], b"ab");
        assert_eq!(
            log.pending(),
            1,
            "the next warning waits for a fresh buffer"
        );
        assert_eq!(log.drain_into(&mut events, &mut text), 1);
        assert_eq!(events[EVENT_SLOTS - 1], 3.0);
        assert_eq!(&text, b"wxy");
        assert_eq!(log.pending(), 0);
    }

    #[test]
    fn events_beyond_the_buffer_wait_for_the_next_drain() {
        let mut log = AutoLog::new();
        log.set_mask(EVENT_BITS);
        for aim in 0..3 {
            log.push(LogEvent::Aim {
                leg: 0,
                aim,
                heading_rad: 0.0,
            });
        }
        let mut events = [0.0; 2 * EVENT_SLOTS];
        assert_eq!(log.drain_into(&mut events, &mut []), 2);
        assert_eq!(events[EVENT_SLOTS + 2], 1.0);
        assert_eq!(log.drain_into(&mut events, &mut []), 1);
        assert_eq!(events[2], 2.0);
    }

    #[test]
    fn a_circle_outline_is_closed_around_its_center() {
        let outline = shape_outline(&crate::field::Shape::Circle {
            center: crate::field::Point2d::new(1.0, 2.0),
            radius_m: 0.5,
        });
        assert_eq!(outline.len(), CIRCLE_SIDES);
        for p in outline {
            let r = ((p.x_m - 1.0).powi(2) + (p.y_m - 2.0).powi(2)).sqrt();
            assert!((r - 0.5).abs() < 1e-12);
        }
    }
}
