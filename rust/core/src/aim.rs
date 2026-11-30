//! Reactive heading selection shared by route execution and preview sampling.

use crate::field::{wrap_pi, Point2d};
use crate::portable_math::PortableMath;

/// Bearing from the robot's position to a field point, in radians.
pub fn point_heading(position: Point2d, target: Point2d) -> f64 {
    (target.y_m - position.y_m).atan2_p(target.x_m - position.x_m)
}

/// The fraction of a drive's path distance covered after `done_m` of
/// `total_m`, in [0, 1]: 0 leaving the previous waypoint, 1 arriving. A
/// drive with no length has arrived. Aim activation, progress triggers and
/// rotation keyframes all measure positions this way.
pub fn distance_fraction(done_m: f64, total_m: f64) -> f64 {
    if total_m.is_nan() || total_m <= 1e-9 {
        1.0
    } else {
        (done_m / total_m).clamp(0.0, 1.0)
    }
}

/// Activation order and turn-rate state for one driving plan.
///
/// An aim arms once and stays armed until its window ends (it retires and
/// never arms again on that plan) or, for an aim that follows a state
/// condition, until the condition stops holding (it releases and may arm
/// again). The most recently armed aim steers.
///
/// A change of steering never steps the heading. An aim that starts while
/// the plan steers slews from the planned heading at its cap, else the
/// robot's angular-velocity limit. When one aim hands over to another, the
/// heading slews at the incoming aim's cap, else the outgoing aim's cap,
/// else that limit. When the last aim stops steering, or a live aim has no
/// value, the heading slews back to the planned heading at the outgoing
/// aim's cap or that limit, and the plan takes over once it is reached.
#[derive(Clone)]
pub struct AimState {
    order: Vec<u32>,
    retired: Vec<bool>,
    next_order: u32,
    last_commanded_rad: f64,
    last_active: Option<usize>,
    last_cap: Option<f64>,
    handoff_rate: Option<f64>,
    last_tick_s: f64,
    /// the turn rate of the last limited command ([`AimState::command_limited`])
    last_rate_rad_s: f64,
    following_plan: bool,
    /// the heading the last [`AimState::command`] slewed toward and the rate
    /// it slewed at, which a limited command steps toward under its own
    /// acceleration bound rather than toward the one-loop slew
    goal_rad: f64,
    goal_rate_rad_s: f64,
}

/// The turn a mecanum robot's wheels leave an aim: its rate (rad/s) and the
/// change of that rate (rad/s^2). Both are at least zero.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnLimit {
    pub rate_rad_s: f64,
    pub acceleration_rad_s2: f64,
}

/// One limited step from `from` toward `target` over `dt` seconds, the
/// last step's rate `last_rate`: the rate toward the target, within
/// `limit.rate_rad_s` and slow enough to stop at the target within
/// `limit.acceleration_rad_s2`, then within the acceleration of `last_rate`.
/// The acceleration bound wins when they disagree. Returns the heading and
/// the step's rate.
pub fn limited_step(
    from: f64,
    target: f64,
    last_rate: f64,
    dt: f64,
    limit: TurnLimit,
) -> (f64, f64) {
    if dt <= 0.0 || !dt.is_finite() {
        return (from, last_rate);
    }
    let error = wrap_pi(target - from);
    let acceleration = limit.acceleration_rad_s2.max(0.0);
    // the fastest rate from which the turn still stops at the target
    let stopping = (2.0 * acceleration * error.abs()).sqrt();
    step_with_stopping_rate(from, error, last_rate, dt, limit, stopping)
}

/// [`limited_step`] with the stopping rate of a turn that slows in steps of
/// `dt`: a rate `r` covers `r dt / 2 + r^2 / (2 a)` before it stops, so the
/// turn ends on the target instead of up to `sqrt(2 a e) dt / 2` past it.
pub fn limited_step_discrete(
    from: f64,
    target: f64,
    last_rate: f64,
    dt: f64,
    limit: TurnLimit,
) -> (f64, f64) {
    if dt <= 0.0 || !dt.is_finite() {
        return (from, last_rate);
    }
    let error = wrap_pi(target - from);
    let acceleration = limit.acceleration_rad_s2.max(0.0);
    let step = acceleration * dt;
    let stopping = if step > 0.0 && step.is_finite() {
        stepped_stopping_rate(error.abs(), step, dt)
    } else {
        (2.0 * acceleration * error.abs()).sqrt()
    };
    step_with_stopping_rate(from, error, last_rate, dt, limit, stopping)
}

/// The fastest rate `r` whose loops of `dt`, each `step` slower than the
/// last until rest, cover at most `distance`: with `n` the whole steps in
/// `r`, they cover `dt ((n + 1) r - step n (n + 1) / 2)`.
pub(crate) fn stepped_stopping_rate(distance: f64, step: f64, dt: f64) -> f64 {
    // the continuous estimate, `r dt / 2 + r^2 / (2 a)` = distance, picks n
    let estimate = step * ((0.25 + 2.0 * distance / (step * dt)).sqrt() - 0.5);
    let mut n = (estimate / step).floor().max(0.0);
    for _ in 0..4 {
        let rate = (distance / dt + step * n * (n + 1.0) / 2.0) / (n + 1.0);
        if rate < n * step && n > 0.0 {
            n -= 1.0;
        } else if rate >= (n + 1.0) * step {
            n += 1.0;
        } else {
            return rate;
        }
    }
    estimate
}

fn step_with_stopping_rate(
    from: f64,
    error: f64,
    last_rate: f64,
    dt: f64,
    limit: TurnLimit,
    stopping: f64,
) -> (f64, f64) {
    let acceleration = limit.acceleration_rad_s2.max(0.0);
    let cap = limit.rate_rad_s.max(0.0).min(stopping);
    let wanted = (error / dt).clamp(-cap, cap);
    let (lowest, highest) = (last_rate - acceleration * dt, last_rate + acceleration * dt);
    let rate = wanted.clamp(lowest.min(highest), highest.max(lowest));
    (wrap_pi(from + rate * dt), rate)
}

impl Default for AimState {
    fn default() -> Self {
        Self {
            order: Vec::new(),
            retired: Vec::new(),
            next_order: 1,
            last_commanded_rad: f64::NAN,
            last_active: None,
            last_cap: None,
            handoff_rate: None,
            last_tick_s: f64::NAN,
            last_rate_rad_s: 0.0,
            following_plan: true,
            goal_rad: f64::NAN,
            goal_rate_rad_s: f64::INFINITY,
        }
    }
}

/// `from` moved toward `target` by at most `rate * dt`, and whether it got
/// there. A rate that is not positive and finite is no limit.
fn slew(from: f64, target: f64, rate: f64, dt: f64) -> (f64, bool) {
    if !(rate > 0.0 && rate.is_finite()) {
        return (target, true);
    }
    let max_step = rate * dt;
    let error = wrap_pi(target - from);
    if error.abs() <= max_step {
        (target, true)
    } else {
        (wrap_pi(from + error.clamp(-max_step, max_step)), false)
    }
}

impl AimState {
    /// Reset when a new plan installs, retaining allocated storage.
    pub fn reset(&mut self, count: usize) {
        self.order.clear();
        self.order.resize(count, 0);
        self.retired.clear();
        self.retired.resize(count, false);
        self.next_order = 1;
        self.following_plan = true;
        self.last_commanded_rad = f64::NAN;
        self.last_active = None;
        self.last_cap = None;
        self.handoff_rate = None;
        self.last_tick_s = f64::NAN;
        self.last_rate_rad_s = 0.0;
        self.goal_rad = f64::NAN;
        self.goal_rate_rad_s = f64::INFINITY;
    }

    /// The heading last commanded, `None` while the plan steers.
    pub fn commanded(&self) -> Option<f64> {
        (!self.last_commanded_rad.is_nan()).then_some(self.last_commanded_rad)
    }

    /// The aim that set the last heading command, `None` before one did or
    /// once none steers.
    pub fn active(&self) -> Option<usize> {
        self.last_active
    }

    /// The heading the active aim last commanded, `None` while none has.
    pub fn last_commanded(&self) -> Option<f64> {
        self.last_active
            .filter(|_| !self.last_commanded_rad.is_nan())
            .map(|_| self.last_commanded_rad)
    }

    /// Keep the heading at `heading_rad` this tick without resolving an aim,
    /// as a Rotation Lock does. A capped aim that takes over again slews from
    /// the held heading, starting at the tick that releases the lock, and a
    /// limited command accelerates from rest, the rate the hold commanded.
    pub fn hold(&mut self, now_s: f64, heading_rad: f64) {
        self.last_commanded_rad = heading_rad;
        self.last_tick_s = now_s;
        self.last_rate_rad_s = 0.0;
    }

    /// Hold the heading the last command left, as a Rotation Lock does, with
    /// a turn still under way stopped within `limit`: the heading slows at
    /// the angular acceleration limit and holds where the turn stops, the
    /// nearest heading a robot turning at that rate can keep. Without a
    /// finite acceleration limit, or with no turn under way, it is
    /// [`Self::hold`]. `None` while the plan steers.
    pub fn hold_limited(&mut self, now_s: f64, limit: Option<TurnLimit>) -> Option<f64> {
        let held = self.commanded()?;
        let rate = self.last_rate_rad_s;
        let Some(limit) = limit.filter(|limit| {
            limit.acceleration_rad_s2.is_finite() && limit.acceleration_rad_s2 > 0.0 && rate != 0.0
        }) else {
            self.hold(now_s, held);
            return Some(held);
        };
        let dt = if self.last_tick_s.is_nan() {
            0.0
        } else {
            (now_s - self.last_tick_s).max(0.0)
        };
        let slowed = rate.signum() * (rate.abs() - limit.acceleration_rad_s2 * dt).max(0.0);
        let heading = wrap_pi(held + slowed * dt);
        self.last_commanded_rad = heading;
        self.last_rate_rad_s = slowed;
        self.last_tick_s = now_s;
        Some(heading)
    }

    pub fn rebase_time(&mut self, offset_s: f64) {
        self.last_tick_s += offset_s;
    }

    /// Test unarmed aims in authoring order. Later activations take precedence.
    pub fn arm_when(&mut self, mut fires: impl FnMut(usize) -> bool) {
        for (index, order) in self.order.iter_mut().enumerate() {
            if *order == 0 && !self.retired[index] && fires(index) {
                *order = self.next_order;
                self.next_order += 1;
            }
        }
    }

    /// Retire armed aims whose window has ended. A retired aim stops steering
    /// and never arms again on this plan.
    pub fn retire_when(&mut self, mut ends: impl FnMut(usize) -> bool) {
        for (index, order) in self.order.iter_mut().enumerate() {
            if *order > 0 && ends(index) {
                *order = 0;
                self.retired[index] = true;
            }
        }
    }

    /// Release armed aims whose state condition no longer holds. A released
    /// aim stops steering and arms again, as the most recent, when its
    /// condition holds again.
    pub fn release_when(&mut self, mut released: impl FnMut(usize) -> bool) {
        for (index, order) in self.order.iter_mut().enumerate() {
            if *order > 0 && released(index) {
                *order = 0;
            }
        }
    }

    /// The heading command for this tick, or `None` while the plan steers.
    /// `resolve` gives the active aim's heading (`None` when its supplier
    /// has no value this tick) and its turn-rate cap. `planned_rad` is the
    /// plan's own heading now, NaN when unknown, and `max_rate_rad_s` the
    /// robot's angular-velocity limit, not positive or not finite for none.
    pub fn command(
        &mut self,
        now_s: f64,
        planned_rad: f64,
        max_rate_rad_s: f64,
        resolve: impl FnOnce(usize) -> (Option<f64>, Option<f64>),
    ) -> Option<f64> {
        let active = self
            .order
            .iter()
            .enumerate()
            .filter(|(_, order)| **order > 0)
            .max_by_key(|(_, order)| **order)
            .map(|(index, _)| index);
        let dt = if self.last_tick_s.is_nan() {
            0.0
        } else {
            (now_s - self.last_tick_s).max(0.0)
        };
        let previous = self.last_commanded_rad;
        let Some(index) = active else {
            // the last aim stopped steering: slew back to the plan's heading.
            if previous.is_nan() || planned_rad.is_nan() {
                self.hand_back(now_s);
                return None;
            }
            if self.last_active.is_some() {
                self.handoff_rate = Some(self.last_cap.unwrap_or(max_rate_rad_s));
                self.last_active = None;
                self.last_cap = None;
            }
            let rate = self.handoff_rate.unwrap_or(max_rate_rad_s);
            self.goal_rad = planned_rad;
            self.goal_rate_rad_s = rate;
            let (commanded, reached) = slew(previous, planned_rad, rate, dt);
            if reached {
                self.hand_back(now_s);
                return None;
            }
            self.last_commanded_rad = commanded;
            self.last_tick_s = now_s;
            return Some(commanded);
        };
        let (target, cap) = resolve(index);
        let cap = cap.filter(|cap| *cap > 0.0);
        let Some(target) = target else {
            // no value this tick: slew back to the plan's heading as a retiring
            // aim does, keeping the aim armed for when its value returns.
            if previous.is_nan() || planned_rad.is_nan() {
                self.last_tick_s = now_s;
                return None;
            }
            self.last_active = active;
            self.last_cap = cap;
            let rate = cap.unwrap_or(max_rate_rad_s);
            self.handoff_rate = Some(rate);
            self.goal_rad = planned_rad;
            self.goal_rate_rad_s = rate;
            let (commanded, reached) = slew(previous, planned_rad, rate, dt);
            self.last_tick_s = now_s;
            if reached {
                self.last_commanded_rad = f64::NAN;
                return None;
            }
            self.last_commanded_rad = commanded;
            return Some(commanded);
        };
        let start = if previous.is_nan() {
            // the plan was steering: start from its heading, at the aim's cap
            // or the robot's limit.
            if planned_rad.is_nan() {
                self.handoff_rate = None;
                target
            } else {
                self.handoff_rate = Some(cap.unwrap_or(max_rate_rad_s));
                planned_rad
            }
        } else {
            if self.last_active != active {
                self.handoff_rate = Some(cap.or(self.last_cap).unwrap_or(max_rate_rad_s));
            }
            previous
        };
        let rate = self.handoff_rate.or(cap).unwrap_or(f64::INFINITY);
        self.goal_rad = target;
        self.goal_rate_rad_s = rate;
        let (commanded, reached) = slew(start, target, rate, dt);
        if reached {
            self.handoff_rate = None;
        }
        self.last_active = active;
        self.last_cap = cap;
        self.last_commanded_rad = commanded;
        self.last_tick_s = now_s;
        Some(commanded)
    }

    /// [`Self::command`] on a robot whose wheels bound the turn (a mecanum
    /// drivetrain): the heading follows the command's slew one
    /// [`limited_step`] at a time under `limit`, from the heading last
    /// commanded or, when the plan was steering, from the planned heading at
    /// rest. While a limited heading has not yet returned to the planned
    /// heading it keeps steering there. `None` for `limit` is
    /// [`Self::command`].
    pub fn command_limited(
        &mut self,
        now_s: f64,
        planned_rad: f64,
        max_rate_rad_s: f64,
        limit: Option<TurnLimit>,
        resolve: impl FnOnce(usize) -> (Option<f64>, Option<f64>),
    ) -> Option<f64> {
        self.limited(now_s, planned_rad, max_rate_rad_s, limit, false, resolve)
    }

    /// [`Self::command_limited`] stepping toward the heading the slew is
    /// headed for rather than its next loop: the turn reaches its rate cap
    /// and slows only for its end, within `limit`'s acceleration.
    pub fn command_toward(
        &mut self,
        now_s: f64,
        planned_rad: f64,
        max_rate_rad_s: f64,
        limit: Option<TurnLimit>,
        resolve: impl FnOnce(usize) -> (Option<f64>, Option<f64>),
    ) -> Option<f64> {
        self.limited(now_s, planned_rad, max_rate_rad_s, limit, true, resolve)
    }

    fn limited(
        &mut self,
        now_s: f64,
        planned_rad: f64,
        max_rate_rad_s: f64,
        limit: Option<TurnLimit>,
        toward_goal: bool,
        resolve: impl FnOnce(usize) -> (Option<f64>, Option<f64>),
    ) -> Option<f64> {
        let Some(limit) = limit else {
            return self.command(now_s, planned_rad, max_rate_rad_s, resolve);
        };
        let limit = TurnLimit {
            rate_rad_s: if max_rate_rad_s > 0.0 {
                limit.rate_rad_s.min(max_rate_rad_s)
            } else {
                limit.rate_rad_s
            },
            ..limit
        };
        let previous = self.last_commanded_rad;
        let dt = if self.last_tick_s.is_nan() {
            0.0
        } else {
            (now_s - self.last_tick_s).max(0.0)
        };
        self.goal_rad = f64::NAN;
        self.goal_rate_rad_s = f64::INFINITY;
        let commanded = self.command(now_s, planned_rad, max_rate_rad_s, resolve);
        let (from, last_rate) = if previous.is_nan() {
            (planned_rad, 0.0)
        } else {
            (previous, self.last_rate_rad_s)
        };
        // toward the goal, the limited heading steps toward the heading the
        // slew is headed for, at the slew's rate, so its acceleration bound
        // brakes for the end of the turn rather than for the next loop's slew
        let limit = if toward_goal && self.goal_rate_rad_s > 0.0 {
            TurnLimit {
                rate_rad_s: limit.rate_rad_s.min(self.goal_rate_rad_s),
                ..limit
            }
        } else {
            limit
        };
        let target = match commanded {
            Some(_) if toward_goal && self.goal_rad.is_finite() => self.goal_rad,
            Some(heading) => heading,
            // the plan steers again once the limited heading reaches it
            None if !from.is_nan() && !planned_rad.is_nan() => {
                if wrap_pi(planned_rad - from).abs() <= 1e-9 && last_rate.abs() <= 1e-9 {
                    self.last_rate_rad_s = 0.0;
                    return None;
                }
                planned_rad
            }
            None => {
                self.last_rate_rad_s = 0.0;
                return None;
            }
        };
        if from.is_nan() {
            self.last_rate_rad_s = 0.0;
            return commanded;
        }
        let (heading, rate) = if toward_goal {
            limited_step_discrete(from, target, last_rate, dt, limit)
        } else {
            limited_step(from, target, last_rate, dt, limit)
        };
        self.last_commanded_rad = heading;
        self.last_rate_rad_s = rate;
        self.last_tick_s = now_s;
        Some(heading)
    }

    /// Planned aims participate in activation order while their profile supplies the heading.
    /// A reactive interruption slews back before the profile takes over again.
    #[allow(clippy::too_many_arguments)]
    pub fn command_mixed(
        &mut self,
        now_s: f64,
        planned_rad: f64,
        planned_rate: f64,
        rotation_tolerance_rad: f64,
        max_rate: f64,
        limit: Option<TurnLimit>,
        resolve: impl Fn(usize) -> (Option<f64>, Option<f64>, bool),
    ) -> Option<f64> {
        let selected = self
            .order
            .iter()
            .enumerate()
            .filter(|(_, order)| **order > 0)
            .max_by_key(|(_, order)| **order)
            .map(|(i, _)| i);
        let planned = selected.map_or(true, |i| resolve(i).2);
        let dt = if self.last_tick_s.is_finite() {
            (now_s - self.last_tick_s).max(0.0)
        } else {
            0.0
        };
        let rate_tolerance = limit.map_or(f64::INFINITY, |bound| bound.acceleration_rad_s2 * dt);
        if planned
            && (self.following_plan
                || (wrap_pi(self.last_commanded_rad - planned_rad).abs() <= rotation_tolerance_rad
                    && (self.last_rate_rad_s - planned_rate).abs() <= rate_tolerance + 1e-9))
        {
            self.following_plan = true;
            self.last_commanded_rad = planned_rad;
            self.last_rate_rad_s = planned_rate;
            self.last_tick_s = now_s;
            self.last_active = selected;
            self.last_cap = selected.and_then(|i| resolve(i).1);
            self.handoff_rate = None;
            return None;
        }
        self.following_plan = false;
        self.command_limited(now_s, planned_rad, max_rate, limit, |i| {
            let (target, cap, is_planned) = resolve(i);
            (
                if is_planned {
                    Some(planned_rad)
                } else {
                    target
                },
                cap,
            )
        })
    }

    fn hand_back(&mut self, now_s: f64) {
        self.last_active = None;
        self.last_cap = None;
        self.handoff_rate = None;
        self.last_commanded_rad = f64::NAN;
        self.last_tick_s = now_s;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_stepped_turn_stops_on_its_target() {
        for (target, acceleration) in [
            (1.2, 6.0 / 0.46),
            (1.2, 6.0 / 0.2),
            (0.37, 27.7),
            (3.0, 5.0),
        ] {
            let limit = TurnLimit {
                rate_rad_s: f64::INFINITY,
                acceleration_rad_s2: acceleration,
            };
            let (mut heading, mut rate) = (0.0, 0.0);
            for _ in 0..400 {
                let (next, next_rate) = limited_step_discrete(heading, target, rate, 0.02, limit);
                assert!(
                    next <= target + 1e-12,
                    "{next} passes {target} at {acceleration}"
                );
                assert!((next_rate - rate).abs() <= acceleration * 0.02 * (1.0 + 1e-9));
                (heading, rate) = (next, next_rate);
            }
            assert!(
                (heading - target).abs() < 1e-12,
                "{heading} short of {target}"
            );
            assert!(rate.abs() < 1e-12);
        }
    }

    #[test]
    fn a_limited_turn_released_from_a_hold_starts_from_rest() {
        let limit = TurnLimit {
            rate_rad_s: 3.0,
            acceleration_rad_s2: 1.0,
        };
        let mut state = AimState::default();
        state.reset(1);
        state.arm_when(|_| true);
        let mut now = 0.0;
        for _ in 0..60 {
            state.command_limited(now, 0.0, 3.0, Some(limit), |_| (Some(3.0), None));
            now += 0.02;
        }
        assert!(
            state.last_rate_rad_s > 0.3,
            "the aim was turning: {}",
            state.last_rate_rad_s
        );
        let held = state.commanded().unwrap();
        for _ in 0..10 {
            state.hold(now, held);
            now += 0.02;
        }
        let next = state
            .command_limited(now, 0.0, 3.0, Some(limit), |_| (Some(3.0), None))
            .unwrap();
        let rate = wrap_pi(next - held) / 0.02;
        assert!(rate.abs() <= 0.02 + 1e-9, "released at {rate} rad/s");
    }

    const NONE: f64 = f64::INFINITY;

    #[test]
    fn a_live_interruption_rejoins_a_moving_plan_within_arrival_tolerance() {
        let fixture: serde_json::Value = serde_json::from_str(
            &std::fs::read_to_string(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../tests/fixtures/api/mecanumAimLimit.json"
            ))
            .unwrap(),
        )
        .unwrap();
        for case in [
            &fixture["movingPlanRejoin"],
            &fixture["tightMovingPlanRejoin"],
            &fixture["faceTravelMovingPlanRejoin"],
        ] {
            let rate = case["rate"].as_f64().unwrap();
            let mut state = AimState::default();
            state.reset(1);
            for row in case["ticks"].as_array().unwrap() {
                let armed = row["armed"].as_bool().unwrap();
                state.arm_when(|_| armed);
                state.release_when(|_| !armed);
                let time = row["t"].as_f64().unwrap();
                let actual = state.command_mixed(
                    time,
                    rate * time,
                    rate,
                    case["rotationTolerance"].as_f64().unwrap(),
                    4.0,
                    Some(TurnLimit {
                        rate_rad_s: 4.0,
                        acceleration_rad_s2: 4.0,
                    }),
                    |_| (Some(1.0), None, false),
                );
                if let Some(expected) = row["expected"].as_f64() {
                    assert!((actual.unwrap() - expected).abs() < 1e-12);
                } else {
                    assert_eq!(actual, None, "at {time}");
                }
            }
            assert!((state.last_rate_rad_s - rate).abs() < 1e-12);
        }
    }

    #[test]
    fn a_retired_aim_hands_over_and_never_arms_again() {
        let mut state = AimState::default();
        state.reset(2);
        let resolve = |i: usize| (Some(i as f64), None);
        state.arm_when(|i| i == 0);
        state.arm_when(|_| true);
        assert_eq!(state.command(0.0, 0.5, NONE, resolve), Some(1.0));
        state.retire_when(|i| i == 1);
        assert_eq!(state.command(0.02, 0.5, NONE, resolve), Some(0.0));
        state.arm_when(|_| true);
        assert_eq!(state.command(0.04, 0.5, NONE, resolve), Some(0.0));
        state.retire_when(|_| true);
        assert_eq!(state.command(0.06, 0.5, NONE, resolve), None);
        state.reset(2);
        state.arm_when(|_| true);
        assert_eq!(state.command(0.08, 0.5, NONE, resolve), Some(1.0));
    }

    #[test]
    fn a_handoff_slews_at_the_incoming_cap_then_the_outgoing_cap_then_the_robot_limit() {
        // incoming capped at 1 rad/s: from 0 toward 1 takes 1 s.
        let mut state = AimState::default();
        state.reset(2);
        let caps = [None, Some(1.0)];
        let resolve = |i: usize| (Some(i as f64), caps[i]);
        state.arm_when(|i| i == 0);
        assert_eq!(state.command(0.0, 0.0, 4.0, resolve), Some(0.0));
        state.arm_when(|_| true);
        assert_eq!(state.command(0.1, 0.0, 4.0, resolve), Some(0.1));
        assert!((state.command(0.6, 0.0, 4.0, resolve).unwrap() - 0.6).abs() < 1e-12);

        // uncapped incoming after a capped outgoing: the outgoing cap.
        let mut state = AimState::default();
        state.reset(2);
        let caps = [Some(0.5), None];
        let resolve = |i: usize| (Some(i as f64), caps[i]);
        state.arm_when(|i| i == 0);
        assert_eq!(state.command(0.0, 0.0, 4.0, resolve), Some(0.0));
        state.arm_when(|_| true);
        assert_eq!(state.command(0.0, 0.0, 4.0, resolve), Some(0.0));
        assert!((state.command(1.0, 0.0, 4.0, resolve).unwrap() - 0.5).abs() < 1e-12);
        assert_eq!(state.command(2.0, 0.0, 4.0, resolve), Some(1.0));
        // once reached, the uncapped aim follows its target exactly.
        let follow = |_: usize| (Some(3.0), None);
        assert_eq!(state.command(2.02, 0.0, 4.0, follow), Some(3.0));

        // neither capped: the robot's limit.
        let mut state = AimState::default();
        state.reset(2);
        let resolve = |i: usize| (Some(i as f64), None);
        state.arm_when(|i| i == 0);
        state.command(0.0, 0.0, 2.0, resolve);
        state.arm_when(|_| true);
        state.command(0.0, 0.0, 2.0, resolve);
        assert!((state.command(0.25, 0.0, 2.0, resolve).unwrap() - 0.5).abs() < 1e-12);
    }

    #[test]
    fn a_retiring_aim_slews_back_to_the_planned_heading_and_then_hands_over() {
        let mut state = AimState::default();
        state.reset(1);
        let resolve = |_: usize| (Some(1.0), Some(0.5));
        state.arm_when(|_| true);
        // the plan already faces the aim when it starts.
        assert_eq!(state.command(0.0, 1.0, 4.0, resolve), Some(1.0));
        state.retire_when(|_| true);
        assert_eq!(state.command(0.0, 0.0, 4.0, resolve), Some(1.0));
        assert!((state.command(1.0, 0.0, 4.0, resolve).unwrap() - 0.5).abs() < 1e-12);
        assert_eq!(state.command(2.0, 0.0, 4.0, resolve), None);
        assert_eq!(state.active(), None);
    }

    #[test]
    fn a_released_aim_arms_again_as_the_most_recent() {
        let mut state = AimState::default();
        state.reset(2);
        let resolve = |i: usize| (Some(i as f64), None);
        state.arm_when(|i| i == 1);
        state.arm_when(|_| true);
        assert_eq!(state.command(0.0, 0.0, NONE, resolve), Some(0.0));
        state.release_when(|i| i == 0);
        assert_eq!(state.command(0.02, 0.0, NONE, resolve), Some(1.0));
        state.arm_when(|_| true);
        assert_eq!(state.command(0.04, 0.0, NONE, resolve), Some(0.0));
    }

    #[test]
    fn an_aim_that_starts_while_the_plan_steers_slews_from_the_planned_heading() {
        // capped: from the planned 0 toward 1 at 0.5 rad/s.
        let mut state = AimState::default();
        state.reset(1);
        state.arm_when(|_| true);
        let capped = |_: usize| (Some(1.0), Some(0.5));
        assert_eq!(state.command(0.0, 0.0, 4.0, capped), Some(0.0));
        assert!((state.command(1.0, 0.0, 4.0, capped).unwrap() - 0.5).abs() < 1e-12);
        // uncapped: the robot's limit, then the target exactly once reached.
        let mut state = AimState::default();
        state.reset(1);
        state.arm_when(|_| true);
        let uncapped = |_: usize| (Some(1.0), None);
        assert_eq!(state.command(0.0, 0.0, 2.0, uncapped), Some(0.0));
        assert!((state.command(0.25, 0.0, 2.0, uncapped).unwrap() - 0.5).abs() < 1e-12);
        assert_eq!(state.command(1.0, 0.0, 2.0, uncapped), Some(1.0));
        let moving = |_: usize| (Some(2.5), None);
        assert_eq!(state.command(1.02, 0.0, 2.0, moving), Some(2.5));
        // no limit at all: the heading is taken at once.
        let mut state = AimState::default();
        state.reset(1);
        state.arm_when(|_| true);
        assert_eq!(state.command(0.0, 0.0, NONE, uncapped), Some(1.0));
    }

    #[test]
    fn an_aim_that_arms_again_slews_from_the_planned_heading() {
        let mut state = AimState::default();
        state.reset(1);
        let resolve = |_: usize| (Some(1.0), None);
        state.arm_when(|_| true);
        state.command(0.0, 1.0, 2.0, resolve);
        state.release_when(|_| true);
        assert_eq!(state.command(1.0, 0.0, 2.0, resolve), None);
        state.arm_when(|_| true);
        // one quarter second since the plan took over: 0.5 rad at 2 rad/s.
        assert!((state.command(1.25, 0.0, 2.0, resolve).unwrap() - 0.5).abs() < 1e-12);
    }

    #[test]
    fn a_live_aim_without_a_value_slews_back_to_the_plan_and_returns_from_it() {
        let mut state = AimState::default();
        state.reset(1);
        state.arm_when(|_| true);
        let value = |_: usize| (Some(1.0), Some(0.5));
        let missing = |_: usize| (None, Some(0.5));
        state.command(0.0, 1.0, 4.0, value);
        assert!((state.command(1.0, 0.0, 4.0, missing).unwrap() - 0.5).abs() < 1e-12);
        assert_eq!(state.command(2.0, 0.0, 4.0, missing), None);
        // the value returns: from the planned heading at the cap again.
        assert!((state.command(3.0, 0.0, 4.0, value).unwrap() - 0.5).abs() < 1e-12);
        assert_eq!(state.command(4.0, 0.0, 4.0, value), Some(1.0));
    }
}
