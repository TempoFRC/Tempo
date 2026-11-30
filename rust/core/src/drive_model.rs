//! Hardware-derived drive quantities shared by native bindings and browser previews.

use serde::{Deserialize, Serialize};

/// One geared motor's WPILib constants, in SI units.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Motor {
    pub nominal_voltage: f64,
    pub stall_torque: f64,
    pub stall_current: f64,
    pub free_current: f64,
    pub free_speed: f64,
}

#[derive(Debug, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct DriveInput {
    pub motor: Motor,
    pub current: f64,
    pub count: f64,
    pub speed: f64,
    pub radius: f64,
    pub fraction: f64,
    #[serde(default)]
    pub group: String,
    /// Duck-typed host motors can provide current samples without WPILib constants.
    #[serde(default)]
    pub stall_sample: Option<f64>,
    #[serde(default)]
    pub speed_sample: Option<f64>,
}

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct DriveModel {
    /// Wheel torque (N m, every motor) left from standstill: the drive
    /// current's torque less the static share of the loss.
    pub net_torque: f64,
    pub gross_torque: f64,
    /// Loss torque at the supplied 12 V speed.
    pub loss_torque: f64,
    pub gross_current: f64,
    /// Loss current at the supplied 12 V speed.
    pub loss_current: f64,
    /// Loss current at standstill, [`STATIC_LOSS_SHARE`] of `loss_current`.
    pub static_loss_current: f64,
    pub budget_current: f64,
    pub free_speed: f64,
    /// Wheel torque (N m, every motor) the current-limited torque loses per
    /// m/s of wheel speed as the loss grows with speed.
    pub torque_fade: f64,
    /// Wheel torque (N m, every motor) per m/s of headroom under the
    /// supplied 12 V speed where the motor's back EMF, not the current
    /// limit, bounds its current: `voltage_torque_slope * (speed - v)` at
    /// wheel speed `v`.
    pub voltage_torque_slope: f64,
    /// 0: no warning, 1: above free speed, 2: loss consumes at least 70% of the budget.
    pub warning_code: u8,
    pub warning: Option<String>,
}

/// Share of the loss inferred at the supplied 12 V speed that a drive carries
/// at standstill; the rest grows in proportion to wheel speed.
///
/// The gap between a motor's free speed and the drive's measured 12 V speed
/// is the voltage the drive's losses take at that speed. Coulomb friction of
/// the gearbox, bearings and tread rolling is the part present at standstill,
/// what SysId reports as `kS`: 0.1 to 0.25 V on FRC swerve drives. A drive
/// measured 10% under its free speed has about 1.2 V of loss at top speed, of
/// which that `kS` is 8 to 20%. The remainder, viscous drag in the gearbox and
/// seals and the resistive drop of the current that sustains top speed, grows
/// with speed. A model that charges the whole top-speed loss at standstill
/// underestimates a launch from rest by the moving share: a Kraken X60 at
/// 57 A whose measured speed infers 36 A of loss keeps 21 A from rest under
/// that model and 51.6 A under this one.
pub const STATIC_LOSS_SHARE: f64 = 0.15;

// Share of the per-motor drive current budget that inferred drivetrain loss may take
// before the supplied 12 V speed stops describing a measurement.
//
// Loss current falls linearly with the supplied speed,
//   I_loss = I_stall - (I_stall - I_free) * v_12V / v_free,
// so its share of the budget is about I_stall * (1 - v_12V / v_free) / I_budget. A real
// 12 V measurement lands a few percent under the model free speed, the gap being bearing,
// seal and gear drag; FRC drivetrain calculators model a swerve reduction at 0.95 to 0.97
// efficiency per stage. An operating speed cap sits much further down, and the inferred
// loss climbs as the gap widens.
//
// At 0.70 the acceleration near top speed is under a third of what the configured current
// limit alone would buy. A Kraken X60 (366 A stall, 2 A free, 6000 rpm) behind 6.75:1 on a
// 0.05715 m wheel has a 5.31976 m/s model free speed: an 80 A limit with a 4.5 m/s ceiling,
// 15.4% under that free speed, infers 58.09 A of loss, 72.6% of the budget, and leaves
// 21.91 A. The same motor behind 5.143:1 on a 0.048 m wheel, measured at 5.45 m/s, 7.1%
// under its 5.86414 m/s free speed, infers 27.71 A: 69.3% of a low 40 A budget, and quiet.

/// The drive torque a group of geared motors gives, with its loss modeled as
/// [`STATIC_LOSS_SHARE`] of the loss at the supplied 12 V speed plus a part
/// proportional to wheel speed. The motor tops out at the supplied speed as
/// before, while a launch from rest pays only the static share. Current and
/// torque retain WPILib's operation order, including its rounded reciprocals.
pub fn derive(input: &DriveInput) -> DriveModel {
    let m = input.motor;
    let resistance = m.nominal_voltage / m.stall_current;
    let kv = m.free_speed / (m.nominal_voltage - resistance * m.free_current);
    let kt = m.stall_torque / m.stall_current;
    let current_at = |omega: f64| -1.0 / kv / resistance * omega + 1.0 / resistance * 12.0;
    let stall = input
        .stall_sample
        .unwrap_or_else(|| current_at(0.0))
        .max(0.0);
    let budget_current = input.current.min(stall);
    let loss_current = input
        .speed_sample
        .unwrap_or_else(|| current_at(input.speed / input.radius))
        .min(budget_current)
        .max(0.0);
    let gross_current = (input.current * input.fraction).min(stall);
    let gross_torque = gross_current * kt;
    let loss_torque = loss_current * kt;
    let static_loss_current = STATIC_LOSS_SHARE * loss_current;
    // A loss that takes the whole effort at the supplied speed leaves the
    // drive unable to reach that speed on that current.
    let reaches = loss_current < gross_current;
    let net_current = if reaches {
        (gross_current - static_loss_current).max(0.0)
    } else {
        0.0
    };
    // The motor's current falls linearly from `stall` at standstill to
    // `loss_current` at the supplied speed, so the current left over the
    // loss, `(stall - static) (1 - v / speed)`, reaches zero there.
    let speed = input.speed;
    let (fade, voltage_slope) = if reaches && speed > 0.0 && speed.is_finite() {
        (
            (1.0 - STATIC_LOSS_SHARE) * loss_current / speed,
            (stall - static_loss_current).max(0.0) / speed,
        )
    } else {
        (0.0, 0.0)
    };
    let free_speed = m.free_speed * input.radius;
    // Nine-decimal generated speeds can round just above the model's free speed.
    let warning_code = if input.speed >= free_speed * (1.0 + 1e-6) {
        1
    } else if budget_current > 0.0 && loss_current >= 0.70 * budget_current {
        2
    } else {
        0
    };
    let group = &input.group;
    let warning = match warning_code {
        1 => Some(format!(
            "[Tempo] WARNING: {group}: the supplied 12 V drive speed {speed:.3} m/s is at or above the \
             motor model's free speed {free_speed:.3} m/s, so the calibrated drivetrain loss falls \
             to {loss_current:.2} A and the derived acceleration is optimistic. Check the motor type, \
             gearing and wheel radius."
        )),
        2 => Some(format!(
            "[Tempo] WARNING: {group}: the supplied 12 V drive speed {speed:.3} m/s infers {loss_current:.2} A of \
             drivetrain loss from the {budget_current:.2} A drive current budget, {:.1}% of it, and \
             leaves {:.2} A to accelerate with near that speed. A measured 12 V speed leaves the loss \
             below 70% of the budget; a larger share is an operating speed cap supplied where a \
             measurement belongs. Measure the wheel surface speed at 12 V, and cap path speed with \
             the trajectory velocity limit instead.",
            100.0 * loss_current / budget_current,
            budget_current - loss_current
        )),
        _ => None,
    };
    DriveModel {
        net_torque: net_current * kt * input.count,
        gross_torque: gross_torque * input.count,
        loss_torque: loss_torque * input.count,
        gross_current,
        loss_current,
        static_loss_current,
        budget_current,
        free_speed,
        torque_fade: fade * kt * input.count,
        voltage_torque_slope: voltage_slope * kt * input.count,
        warning_code,
        warning,
    }
}

/// Conservative feedforward lead from reflected chassis inertia and wheel stall torque.
/// The closed velocity loop responds faster than the open-loop time constant; a 0.4
/// fraction under-leads, and the 50 ms cap limits corner cutting on heavy drivetrains.
pub fn feedforward_latency(mass: f64, radius: f64, speed: f64, torque: f64) -> f64 {
    if torque <= 0.0 || !mass.is_finite() || mass <= 0.0 {
        return 0.0;
    }
    (0.4 * (mass * radius * speed / torque)).clamp(0.0, 0.05)
}

/// A stated infinite angular cap asks for none here, and zero inherits the
/// physical default. A config with a drive model applies the drivetrain's
/// ceiling to the result afterwards.
pub fn angular_limit(stated: f64, linear: f64, radius: f64) -> f64 {
    let rate = linear / radius;
    let derived = if radius > 0.0 && radius.is_finite() && rate.is_finite() && rate > 0.0 {
        rate
    } else {
        0.0
    };
    effective_angular(stated, derived)
}

pub fn effective_angular(stated: f64, derived: f64) -> f64 {
    if stated == f64::INFINITY {
        return 0.0;
    }
    if stated > 0.0 {
        stated
    } else {
        derived
    }
}

/// A route's first limit above FULL and the count of later legs exceeding it.
/// The tolerance excludes floating-point serialization noise; decimals round ties to even.
pub fn limits_warning(name: Option<&str>, full: [f64; 3], legs: &[[f64; 3]]) -> Option<String> {
    let exceeded = |limits: &[f64; 3]| {
        (0..3)
            .filter(|&i| limits[i] > full[i] * (1.0 + 1e-9))
            .collect::<Vec<_>>()
    };
    let over: Vec<_> = legs
        .iter()
        .enumerate()
        .filter(|(_, limits)| !exceeded(limits).is_empty())
        .collect();
    let (first, limits) = *over.first()?;
    let quantities = [
        ("velocity", "m/s"),
        ("acceleration", "m/s^2"),
        ("centripetal acceleration", "m/s^2"),
    ];
    let items = exceeded(limits)
        .into_iter()
        .map(|i| {
            let (quantity, unit) = quantities[i];
            format!(
                "{quantity} {:.2} {unit} against {:.2} {unit}",
                limits[i], full[i]
            )
        })
        .collect::<Vec<_>>()
        .join(", ");
    let more = match over.len() - 1 {
        0 => String::new(),
        1 => "; so does 1 later leg".into(),
        n => format!("; so do {n} later legs"),
    };
    let where_ = name.map_or_else(String::new, |name| format!("route \"{name}\", "));
    Some(format!(
        "[Tempo] {where_}leg {} asks for more than this drivetrain's Speed.FULL: \
        {items}{more}. Tempo lowers them to Speed.FULL.",
        first + 1
    ))
}

/// Resolve a speed preset from scalar caps or rated speed, net wheel force, grip and mass.
/// HALF and CRAWL scale FULL after physical limits and inherited angular caps resolve.
///
/// With a drive model, the model's estimates (the 12 V speed, the net force
/// after the loss estimate over the mass within grip, grip) are FULL's
/// limits where nothing above them is stated. A stated limit above an
/// estimate stands up to `ceilings`, the drivetrain's velocity, acceleration
/// and centripetal acceleration from simple physics ([`Ceilings`]; infinite
/// where unknown, and never below the estimate). A cap within serialization
/// noise of an estimate, which a binding writes for a limit nobody stated,
/// resolves as the estimate. CAREFUL budgets the model's estimates.
pub fn speed_limits(
    level: u64,
    mut caps: [f64; 8],
    physics: Option<[f64; 4]>,
    ceilings: [f64; 3],
    angular: Option<[f64; 2]>,
) -> Result<[f64; 8], &'static str> {
    let (scalar, budget, share) = match level {
        0 => ([1.0, 1.0, 1.0], [1.0, 1.0], 1.0),
        1 => ([0.80, 0.50, 0.71], [0.95, 0.90], 1.0),
        2 => ([1.0, 1.0, 1.0], [1.0, 1.0], 0.50),
        3 => ([1.0, 1.0, 1.0], [1.0, 1.0], 0.25),
        _ => return Err("unknown speed preset"),
    };
    if let Some([velocity, force, grip, mass]) = physics {
        if force <= 0.0 {
            return Err(
                "Drive current budget cannot overcome calibrated drivetrain losses at 12 V",
            );
        }
        let estimates = [
            velocity * budget[0],
            (force / mass).min(grip * budget[1]),
            grip * budget[1],
        ];
        for i in 0..3 {
            caps[i] = if level != 1 && caps[i] > estimates[i] * (1.0 + 1e-9) {
                caps[i].min(ceilings[i].max(estimates[i]))
            } else {
                caps[i].min(estimates[i])
            };
        }
    } else {
        for i in 0..3 {
            caps[i] *= scalar[i];
        }
    }
    if share != 1.0 {
        if let Some(angular) = angular {
            for i in 0..2 {
                if caps[6 + i] <= 0.0 {
                    caps[6 + i] = if angular[i] > 0.0 && angular[i].is_finite() {
                        angular[i]
                    } else {
                        0.0
                    };
                }
            }
        }
        for i in [0, 1, 2, 6, 7] {
            caps[i] *= share;
        }
    }
    Ok(caps)
}

/// Wheel lever arm for unstated chassis angular limits.
pub fn drive_radius(
    kind: &str,
    offsets: &[crate::field::Point2d],
    vertices: &[crate::field::Point2d],
    stated_mecanum: Option<f64>,
    robot_radius: f64,
) -> f64 {
    match kind {
        "differential" => 0.0,
        "mecanum" => stated_mecanum.unwrap_or_else(|| {
            crate::trajectory::MecanumLimits::outline_turn_radius(vertices, robot_radius)
        }),
        _ if offsets.is_empty() => robot_radius,
        _ => offsets
            .iter()
            .map(|p| crate::portable_math::hypot(p.x_m, p.y_m))
            .fold(0.0, f64::max),
    }
}

/// The squared radius of gyration (m^2) of a chassis whose moment of inertia
/// is not stated, taken as a uniform plate about the robot's center: over the
/// bumper outline, the rectangular drivetrain frame `L` by `W` grown by its
/// `[front, back, left, right]` bumper thicknesses, which places the bumpers'
/// share of the mass at the perimeter; over the frame alone without bumpers,
/// `(L^2 + W^2) / 12`; over the robot's outline when no frame is known, the
/// outline's polar second moment over its area; and a disc of the robot
/// radius, `r^2 / 2`, without an outline. 0 where none of them is a finite
/// positive size.
pub fn gyration_radius_sq(
    frame: Option<[f64; 2]>,
    bumpers: [f64; 4],
    vertices: &[crate::field::Point2d],
    robot_radius: f64,
) -> f64 {
    let positive = |value: f64| {
        if value.is_finite() && value > 0.0 {
            value
        } else {
            0.0
        }
    };
    if let Some([length, width]) = frame {
        if length.is_finite() && length > 0.0 && width.is_finite() && width > 0.0 {
            // bumper thicknesses that are not sizes leave the frame alone
            let [front, back, left, right] = if bumpers.iter().all(|t| t.is_finite() && *t >= 0.0) {
                bumpers
            } else {
                [0.0; 4]
            };
            let (xf, xb) = (length / 2.0 + front, -(length / 2.0 + back));
            let (yl, yr) = (width / 2.0 + left, -(width / 2.0 + right));
            // a rectangle's polar second moment about the origin over its area
            return positive(
                (xf * xf + xf * xb + xb * xb) / 3.0 + (yl * yl + yl * yr + yr * yr) / 3.0,
            );
        }
    }
    if vertices.len() >= 3 {
        let (mut area2, mut second12) = (0.0, 0.0);
        for (i, a) in vertices.iter().enumerate() {
            let b = vertices[(i + 1) % vertices.len()];
            let cross = a.x_m * b.y_m - b.x_m * a.y_m;
            area2 += cross;
            second12 += cross
                * (a.x_m * a.x_m
                    + a.x_m * b.x_m
                    + b.x_m * b.x_m
                    + a.y_m * a.y_m
                    + a.y_m * b.y_m
                    + b.y_m * b.y_m);
        }
        // J = second12 / 12 and A = area2 / 2, so J / A = second12 / (6 area2)
        let k2 = second12 / (6.0 * area2);
        if k2.is_finite() && k2 > 0.0 {
            return k2;
        }
    }
    positive(robot_radius * robot_radius / 2.0)
}

/// The lever arm (m) a holonomic drive's wheels turn the chassis through,
/// from their positions: the mean swerve module offset, or the mean
/// `|x| + |y|` over mecanum wheel offsets (a 45 deg roller turns the chassis
/// through that arm). With every wheel pushing the same force `F` the chassis
/// torque is `N F r`. None without wheel positions.
pub fn lever_arm(kind: &str, offsets: &[crate::field::Point2d]) -> Option<f64> {
    if offsets.is_empty() {
        return None;
    }
    let arm = |p: &crate::field::Point2d| match kind {
        "mecanum" => p.x_m.abs() + p.y_m.abs(),
        _ => crate::portable_math::hypot(p.x_m, p.y_m),
    };
    let sum: f64 = offsets.iter().map(arm).sum();
    Some(sum / offsets.len() as f64)
}

/// The chassis angular acceleration (rad/s^2) a holonomic drive can give
/// when the robot states none. The wheels push with the force that gives the
/// robot its linear acceleration `a` (`Speed.FULL`'s: the drive motors' net
/// force within the current limit, and grip), `m a` in all, tangentially
/// through the lever arm `r`, against the moment of inertia `m k^2`:
/// `a r / k^2`, so the mass cancels. 0 where that is not a finite positive
/// rate.
pub fn angular_acceleration(acceleration: f64, lever_arm: f64, gyration_sq: f64) -> f64 {
    let alpha = acceleration * lever_arm / gyration_sq;
    if alpha.is_finite() && alpha > 0.0 && gyration_sq > 0.0 {
        alpha
    } else {
        0.0
    }
}

/// The default chassis angular acceleration (rad/s^2) of a drive of `kind`
/// (`"swerve"`, `"mecanum"` or `"differential"`) with linear acceleration
/// `acceleration`: [`angular_acceleration`] over the mean lever arm of its
/// wheel offsets and the squared radius of gyration (`gyration_sq` where the
/// robot states one, else [`gyration_radius_sq`] of the frame, bumpers and
/// outline). Without wheel positions the drive radius, at or outside the
/// wheels, would overstate the lever arm in `a r / k^2`, so the cap is
/// `a / r` over the drive radius, the cap with all the mass at that radius.
/// A differential drive takes none (0).
#[allow(clippy::too_many_arguments)]
pub fn default_angular_acceleration(
    kind: &str,
    offsets: &[crate::field::Point2d],
    vertices: &[crate::field::Point2d],
    frame: Option<[f64; 2]>,
    bumpers: [f64; 4],
    stated_mecanum: Option<f64>,
    robot_radius: f64,
    gyration_sq: Option<f64>,
    acceleration: f64,
) -> f64 {
    if kind == "differential" {
        return 0.0;
    }
    let Some(arm) = lever_arm(kind, offsets) else {
        return angular_limit(
            0.0,
            acceleration,
            drive_radius(kind, offsets, vertices, stated_mecanum, robot_radius),
        );
    };
    let gyration_sq =
        gyration_sq.unwrap_or_else(|| gyration_radius_sq(frame, bumpers, vertices, robot_radius));
    angular_acceleration(acceleration, arm, gyration_sq)
}

/// The schema a [`ResolvedConfig`] is read from.
pub const ROUTE_CONFIG_SCHEMA: &str = "tempo.route-config/v1";

/// One drive group's share of the wheel force a speed level's acceleration
/// comes from.
#[derive(Debug, Clone)]
struct ForceGroup {
    /// The group's geared motors, or the net torque (N m, every motor of the
    /// group) at full current and at CAREFUL's 85% where the motor exposes
    /// no current model.
    torque: GroupTorque,
    radius: f64,
    /// How many such wheel groups push the robot: a swerve robot's module
    /// count, one per differential side.
    wheels: f64,
}

#[derive(Debug, Clone)]
enum GroupTorque {
    Motor {
        motor: Motor,
        current: f64,
        /// Each motor's supply (battery-side) current limit (A), if any.
        supply: Option<f64>,
        count: f64,
        stall_sample: Option<f64>,
        speed_sample: Option<f64>,
    },
    Net([f64; 2]),
}

/// A robot configuration resolved for routes (`tempo.route-config/v1`): the
/// route block every runtime starts from, each speed level's limits and the
/// angular caps a route runs under. Immutable once read, so any thread may
/// share it.
///
/// The blob holds:
///
/// - `route`: a serialized route's `config` block without `preplanAhead`,
///   `planningMode`, `planWaitS` (a route's and a runtime's) and without
///   `maxAngularVelocityRadS` and `outputAngularAccelerationRadS2`, which come
///   from the angular caps, and without `driveAcceleration` and `moduleSpeed`,
///   which come from `physics` and the wheel offsets.
/// - `constraints`: the robot's eight limits, `angular`: its stated
///   `[velocity, acceleration]` caps.
/// - `drivetrain`: `"swerve"`, `"mecanum"` or `"differential"`.
/// - `physics`: null without a drive model, else `speedMps` (the drive's
///   12 V speed), `wheelCof`, `massKg` and `groups`, each with `radius`,
///   `wheels` and either `motor` (WPILib constants), `current` and `count`
///   with optional `stallSample` and `speedSample` (a host motor's current
///   at stall and at speed) and `supplyCurrent` (each motor's supply current
///   limit, absent for none), or `netTorque` `[full, careful]`. Groups that
///   state a `supplyCurrent` share one motor, radius, current and supply
///   limit.
/// - `wheelOffsets` (swerve module or mecanum wheel offsets), optional
///   `outline` (the vertices the drive radius and the moment of inertia are
///   taken over; the route's footprint without it), `frame` `[length,
///   width]` and `bumpers` `[front, back, left, right]`.
/// - `trackWidthM`, `terrainCaps` (`{id: capMps}`, where null leaves that
///   terrain uncapped whatever the default) and `terrainDefaultCapMps`, the
///   cap of a terrain without one of its own.
/// - `measured`: optional limits measured on the robot
///   ([`crate::calibration::MeasuredLimits`]). Each measured value takes the
///   place of the one the drive model derives; a limit in `constraints` or
///   `angular` stays a ceiling over it. The acceleration routes plan with is
///   the smaller of the measured acceleration and deceleration, and it
///   replaces the motor model's acceleration curve at every speed. A swerve
///   drive's turns share the module speed and lever arm fitted to the
///   measured turning headroom
///   ([`crate::calibration::TurnHeadroom::module_speed`]) in place of the
///   derived ones.
///
/// Numbers outside `route` may be the strings `"inf"`, `"-inf"` and `"nan"`.
#[derive(Debug, Clone)]
pub struct ResolvedConfig {
    settings: crate::auto_runtime::RouteSettings,
    block: serde_json::Value,
    levels: [Result<[f64; 8], &'static str>; 4],
    angular: Result<[f64; 2], &'static str>,
    track_width_m: f64,
    /// Each terrain's own cap; `None` for one that runs uncapped.
    terrain_caps: Vec<(String, Option<f64>)>,
    terrain_default_cap_mps: f64,
    /// Whether the drivetrain is differential, whose standard control
    /// couples heading to travel.
    differential: bool,
    /// The limits measured on the robot, and the warning where they differ
    /// from the drive model's by more than a quarter.
    measured: Option<crate::calibration::MeasuredLimits>,
    measured_warning: Option<String>,
    /// The drivetrain's `[turn rate, angular acceleration]` ceilings,
    /// infinite where unknown.
    angular_ceilings: [f64; 2],
}

impl ResolvedConfig {
    /// Read a `tempo.route-config/v1` blob. A speed level the drive model
    /// cannot give is kept as its refusal, raised only where a route or a
    /// binding reads that level.
    pub fn from_json(json: &str) -> Result<Self, String> {
        use crate::authoring::number;
        let value: serde_json::Value =
            serde_json::from_str(json).map_err(|e| format!("route config json: {e}"))?;
        if value["schema"] != ROUTE_CONFIG_SCHEMA {
            return Err(format!("schema: expected \"{ROUTE_CONFIG_SCHEMA}\""));
        }
        let block = &value["route"];
        if !block.is_object() {
            return Err("route: expected an object".into());
        }
        for (key, owner) in [
            (
                "preplanAhead",
                "is a route's; it travels in its tempo.authored-route/v1 blob",
            ),
            ("planningMode", "is a runtime's; tempo_auto_new_v2 takes it"),
            ("planWaitS", "is a runtime's; tempo_auto_new_v2 takes it"),
            ("maxAngularVelocityRadS", "comes from the angular caps"),
            ("driveAcceleration", "comes from physics"),
            (
                "outputAngularAccelerationRadS2",
                "comes from the angular caps",
            ),
            ("moduleSpeed", "comes from the drive model"),
            ("commandCeilings", "comes from the drive model"),
            ("followerSteeringLatencyS", "comes from the measured limits"),
        ] {
            if block.get(key).is_some() {
                return Err(format!("route.{key}: {owner}"));
            }
        }
        let mut settings = crate::auto_runtime::RouteSettings::from_json(block)?;
        // a binding's configuration is the robot's: its routes share the one
        // lag the robot's drivetrain is read to have
        settings.runtime.measured_lead = settings.runtime.measured_lead.of_the_robot();
        let numbers = |key: &str, count: usize| -> Result<Vec<f64>, String> {
            value[key]
                .as_array()
                .filter(|values| values.len() == count)
                .map(|values| values.iter().map(number).collect())
                .ok_or_else(|| format!("{key}: expected {count} numbers"))
        };
        let caps: [f64; 8] = numbers("constraints", 8)?.try_into().expect("8 numbers");
        let stated: [f64; 2] = numbers("angular", 2)?.try_into().expect("2 numbers");
        let measured = match value.get("measured") {
            None | Some(serde_json::Value::Null) => None,
            Some(block) => Some(crate::calibration::MeasuredLimits::from_value(block)?)
                .filter(|m| !m.is_empty()),
        };
        // a measured turn rate or angular acceleration is the robot's own
        // ceiling under any stated one
        let stated_or_measured = {
            let mut out = stated;
            if let Some(m) = &measured {
                for (slot, reading) in out.iter_mut().zip([
                    m.max_angular_velocity_rad_s,
                    m.max_angular_acceleration_rad_s2,
                ]) {
                    if let Some(reading) = reading {
                        *slot = if *slot > 0.0 {
                            slot.min(reading)
                        } else {
                            reading
                        };
                    }
                }
            }
            out
        };
        let kind = match value["drivetrain"].as_str() {
            Some(kind @ ("swerve" | "mecanum" | "differential")) => kind,
            _ => {
                return Err(
                    "drivetrain: expected \"swerve\", \"mecanum\" or \"differential\"".into(),
                )
            }
        };
        // a calibration reads the lag of a swerve's wheel speed and of its
        // steering apart. Where the follower latency is the calibrated lag,
        // which the binding that resolved it says, the direction of the
        // feedforward leads by the steering's; a latency the team stated
        // leads both, as one number always has, whatever its value
        let calibrated = match block.get("followerLatencyCalibrated") {
            None | Some(serde_json::Value::Null) => false,
            Some(flag) => flag
                .as_bool()
                .ok_or("route.followerLatencyCalibrated: expected a boolean")?,
        };
        if calibrated && settings.runtime.measured_lead.is_estimated() {
            return Err(
                "route.followerLatencyCalibrated: a latency is the calibrated lag or the \
                 drive model's estimate, not both"
                    .into(),
            );
        }
        settings.runtime.follower_steering_latency_s = measured
            .as_ref()
            .filter(|_| kind == "swerve" && calibrated)
            .and_then(|m| m.steering_lag_s);
        let points = |key: &str| -> Result<Option<Vec<crate::field::Point2d>>, String> {
            match value.get(key) {
                None | Some(serde_json::Value::Null) => Ok(None),
                Some(points) => points
                    .as_array()
                    .and_then(|points| {
                        points
                            .iter()
                            .map(|p| {
                                p.as_array().filter(|p| p.len() == 2).map(|p| {
                                    crate::field::Point2d::new(number(&p[0]), number(&p[1]))
                                })
                            })
                            .collect::<Option<Vec<_>>>()
                    })
                    .map(Some)
                    .ok_or_else(|| format!("{key}: expected [x, y] pairs")),
            }
        };
        let offsets = points("wheelOffsets")?.unwrap_or_default();
        let outline =
            points("outline")?.unwrap_or_else(|| settings.runtime.footprint_vertices.clone());
        let frame = match value.get("frame") {
            None | Some(serde_json::Value::Null) => None,
            Some(_) => Some(numbers("frame", 2)?.try_into().expect("2 numbers")),
        };
        let bumpers: [f64; 4] = match value.get("bumpers") {
            None | Some(serde_json::Value::Null) => [0.0; 4],
            Some(_) => numbers("bumpers", 4)?.try_into().expect("4 numbers"),
        };
        let stated_mecanum = block
            .get("mecanum")
            .and_then(|mecanum| mecanum.get("turnRadiusM"))
            .and_then(serde_json::Value::as_f64);
        let physics = match value.get("physics") {
            None | Some(serde_json::Value::Null) => None,
            Some(physics) => Some(physics_from_json(physics)?),
        };
        let track_width_m = match value.get("trackWidthM") {
            None | Some(serde_json::Value::Null) => 0.0,
            Some(track) => number(track),
        };
        let terrain_default_cap_mps = match value.get("terrainDefaultCapMps") {
            None | Some(serde_json::Value::Null) => f64::NAN,
            Some(cap) => number(cap),
        };
        let terrain_caps = match value.get("terrainCaps") {
            None | Some(serde_json::Value::Null) => Vec::new(),
            Some(caps) => caps
                .as_object()
                .ok_or("terrainCaps: expected an object of caps by terrain id")?
                .iter()
                .map(|(id, cap)| (id.clone(), (!cap.is_null()).then(|| number(cap))))
                .collect(),
        };

        // the supply current limit's share of the current-limited line, which
        // the model's curve and the simple-physics ceiling share
        let supply = match &physics {
            Some((speed, groups, _, mass)) => supply_limit(*speed, groups, *mass)?,
            None => None,
        };
        // every group's torque terms at full current, where each has a motor model
        let drive = physics.as_ref().and_then(|(speed, groups, _, mass)| {
            let mut curve = crate::trajectory::DriveAcceleration {
                rest_mps2: 0.0,
                current_slope: 0.0,
                voltage_slope: 0.0,
                top_mps: *speed,
                supply,
                measured: None,
            };
            for group in groups {
                let model = group.model(*speed, 1.0)?;
                let per_torque = group.wheels / group.radius / mass;
                curve.rest_mps2 += model.net_torque * per_torque;
                curve.current_slope += model.torque_fade * per_torque;
                curve.voltage_slope += model.voltage_torque_slope * per_torque;
            }
            curve.is_valid().then_some(curve)
        });
        // the acceleration curve measured on the robot replaces the motor
        // model's. A measured acceleration alone keeps the model's shape,
        // scaled by the measured share of the acceleration the model gives at
        // rest within grip; with no model it leaves no curve, and routes plan
        // with the scalar
        let measured_curve = measured
            .as_ref()
            .and_then(|m| crate::trajectory::DriveAcceleration::measured(&m.acceleration));
        let measured_launch = measured.as_ref().and_then(|m| m.max_acceleration_mps2);
        settings.drive = match (measured_curve, drive, measured_launch) {
            (Some(curve), _, _) => Some(curve),
            (None, Some(model), Some(launch)) => {
                let grip = physics.as_ref().map_or(f64::INFINITY, |p| p.2);
                let at_rest = model.at(0.0).min(grip);
                Some(model.scaled(launch / at_rest)).filter(|curve| curve.is_valid())
            }
            (None, model, _) => model,
        };
        // the CAREFUL level budgets 85% of the drive current
        let physics_of = |level: usize| {
            let fraction = if level == 1 { 0.85 } else { 1.0 };
            physics.as_ref().map(|(speed, groups, grip, mass)| {
                let force = groups.iter().fold(0.0, |force, group| {
                    force + group.net_torque(*speed, fraction) / group.radius * group.wheels
                });
                [*speed, force, *grip, *mass]
            })
        };
        let robot_radius = settings.runtime.robot_radius_m;
        // the drivetrain's ceilings: simple physics, each replaced by its
        // measurement where one was made; a stated limit lowers them only
        let simple = physics.as_ref().map(|(speed, groups, grip, mass)| {
            SimplePhysics::of(*speed, groups, *grip, *mass, supply)
        });
        let radius = || drive_radius(kind, &offsets, &outline, stated_mecanum, robot_radius);
        let angular_acceleration = |acceleration| {
            default_angular_acceleration(
                kind,
                &offsets,
                &outline,
                frame,
                bumpers,
                stated_mecanum,
                robot_radius,
                None,
                acceleration,
            )
        };
        let ceilings = Ceilings::of(
            kind,
            simple.as_ref(),
            measured.as_ref(),
            radius,
            angular_acceleration,
        );
        // the commands a route sends are bounded by the drivetrain's
        // ceilings from simple physics alone, not by the limits its legs
        // plan with: a limit measured under its ceiling is one the plans
        // keep to, and feedback needs the room above it. No measurement
        // moves them, so the speed ceiling over the turn-rate ceiling stays
        // the farthest module's radius, which the bound on the modules'
        // speed reads. A limit measured above its ceiling is one of its
        // leg's own limits, and no bound on a leg's commands is below those
        // (`auto_runtime::leg_command_limits`).
        settings.runtime.command_ceilings = simple.as_ref().map(|simple| {
            let unmeasured = Ceilings::of(kind, Some(simple), None, radius, angular_acceleration);
            let [speed, acceleration, centripetal] = unmeasured.physics;
            let [turn_rate, turn_acceleration] = unmeasured.angular;
            [
                speed,
                acceleration,
                centripetal,
                turn_rate,
                turn_acceleration,
            ]
        });
        let stated_or_measured = ceilings.lower_angular(stated_or_measured);
        let stated_within = ceilings.lower_angular(stated);
        let level_caps = {
            let mut out = caps;
            for i in 0..2 {
                out[6 + i] = within_finite(out[6 + i], ceilings.angular[i]);
            }
            out
        };
        let levels: [Result<[f64; 8], &'static str>; 4] =
            std::array::from_fn(|level| match &measured {
                None => speed_limits(
                    level as u64,
                    level_caps,
                    physics_of(level),
                    ceilings.physics,
                    Some(stated_within),
                ),
                Some(m) => measured_limits(
                    level,
                    level_caps,
                    physics_of(level),
                    ceilings.physics,
                    physics.is_some(),
                    m,
                    stated_or_measured,
                ),
            });
        // a stated speed or acceleration above the model's estimate plans
        // along the simple-physics curve in place of the model's: the current
        // limit's force from rest, falling with back EMF to zero at the free
        // speed, with no loss estimate
        if let (None, None, Some(_), Some(simple), Ok(full), Some([speed, force, grip, mass])) = (
            measured_curve,
            measured_launch,
            settings.drive,
            simple.as_ref(),
            levels[0],
            physics_of(0),
        ) {
            if full[0] > speed * (1.0 + 1e-9) || full[1] > (force / mass).min(grip) * (1.0 + 1e-9) {
                if let Some(curve) = simple.curve() {
                    settings.drive = Some(curve);
                }
            }
        }
        // the measured limits against the drive model's estimates under the
        // stated caps
        let measured_warning = measured.as_ref().and_then(|m| {
            let mut derived = caps;
            if let Some([speed, force, grip, mass]) = physics_of(0) {
                if force <= 0.0 {
                    return None;
                }
                derived[0] = derived[0].min(speed);
                derived[1] = derived[1].min((force / mass).min(grip));
                derived[2] = derived[2].min(grip);
            }
            measured_disagreement(m, derived, physics.as_ref().map(|p| &p.1))
        });
        let angular = if kind == "differential" {
            Ok([
                effective_angular(stated_or_measured[0], 0.0),
                effective_angular(stated_or_measured[1], 0.0),
            ])
        } else {
            levels[0].map(|full| {
                let velocity = angular_limit(
                    0.0,
                    full[0],
                    drive_radius(kind, &offsets, &outline, stated_mecanum, robot_radius),
                );
                let acceleration = default_angular_acceleration(
                    kind,
                    &offsets,
                    &outline,
                    frame,
                    bumpers,
                    stated_mecanum,
                    robot_radius,
                    None,
                    full[1],
                );
                [
                    effective_angular(stated_or_measured[0], velocity),
                    effective_angular(stated_or_measured[1], acceleration),
                ]
            })
        };
        if let Ok([velocity, acceleration]) = angular {
            // the spellings a serialized route's block reads them in
            settings.runtime.max_angular_velocity_rad_s = if velocity.is_finite() && velocity > 0.0
            {
                velocity
            } else {
                f64::INFINITY
            };
            settings.runtime.output_angular_acceleration_rad_s2 = if acceleration > 0.0 {
                acceleration
            } else {
                f64::INFINITY
            };
        }
        // a stated angular acceleration the route block carries plans under
        // the drivetrain's too
        settings.runtime.max_angular_acceleration_rad_s2 = within_finite(
            settings.runtime.max_angular_acceleration_rad_s2,
            ceilings.angular[1],
        );
        // the module speed and lever arm fitted to the measured turning
        // headroom where a calibration gives them, else the drive's 12 V wheel
        // speed where a model gives one, or FULL's velocity, over the
        // farthest module
        let headroom = measured
            .as_ref()
            .and_then(crate::calibration::MeasuredLimits::headroom);
        let measured_module = headroom
            .as_ref()
            .and_then(crate::calibration::TurnHeadroom::module_speed)
            .map(|(speed_mps, radius_m)| crate::rotation::ModuleSpeed {
                speed_mps,
                radius_m,
                turn_acceleration: None,
            })
            .filter(crate::rotation::ModuleSpeed::is_usable);
        // the angular acceleration the drive reaches at each translational
        // speed: the measured turning curve, else, where the angular
        // acceleration is the one derived from FULL's or one measured in
        // place and the drive has an acceleration curve, that angular
        // acceleration scaled by the share of FULL's acceleration the curve
        // gives at each speed. The derived angular acceleration is linear in
        // the linear one ([`angular_acceleration`]), a module's wheel force at
        // a wheel speed is the one translation reads from the same curve, and
        // a turn measured in place draws on the same wheel force. A stated
        // angular acceleration is the team's own cap and stays flat.
        let measured_angular = measured
            .as_ref()
            .and_then(|m| m.max_angular_acceleration_rad_s2)
            .is_some_and(|alpha| stated[1] <= 0.0 || alpha < stated[1]);
        let turn_acceleration = match &headroom {
            Some(headroom) => crate::rotation::TurnAcceleration::new(
                &headroom
                    .points()
                    .iter()
                    .map(|point| [point[0], point[2]])
                    .collect::<Vec<_>>(),
            ),
            None => match (settings.drive, levels[0], angular) {
                (Some(drive), Ok(full), Ok([_, acceleration]))
                    if (stated_or_measured[1] <= 0.0 || measured_angular)
                        && acceleration.is_finite()
                        && acceleration > 0.0
                        && full[1].is_finite()
                        && full[1] > 0.0 =>
                {
                    // sampled closer together toward the top speed, where the
                    // curve falls
                    let count = crate::rotation::TurnAcceleration::CAPACITY;
                    crate::rotation::TurnAcceleration::new(
                        &(0..count)
                            .map(|i| {
                                let rest = 1.0 - i as f64 / count as f64;
                                let speed = drive.top_mps * (1.0 - rest * rest);
                                [speed, acceleration * (drive.at(speed) / full[1]).min(1.0)]
                            })
                            .collect::<Vec<_>>(),
                    )
                }
                _ => None,
            },
        };
        settings.module_speed = (kind == "swerve" && !offsets.is_empty())
            .then(|| {
                let module = measured_module.unwrap_or_else(|| crate::rotation::ModuleSpeed {
                    // a stated speed above the 12 V speed takes its place
                    speed_mps: physics
                        .as_ref()
                        .map(|(speed, ..)| match levels[0] {
                            Ok(full) if full[0] > *speed * (1.0 + 1e-9) => full[0],
                            _ => *speed,
                        })
                        .or_else(|| levels[0].ok().map(|full| full[0]))
                        .unwrap_or(f64::NAN),
                    radius_m: drive_radius(kind, &offsets, &outline, stated_mecanum, robot_radius),
                    turn_acceleration: None,
                });
                crate::rotation::ModuleSpeed {
                    turn_acceleration,
                    ..module
                }
            })
            .filter(crate::rotation::ModuleSpeed::is_usable);
        Ok(Self {
            settings,
            block: block.clone(),
            levels,
            angular,
            track_width_m,
            terrain_caps,
            terrain_default_cap_mps,
            differential: kind == "differential",
            measured,
            measured_warning,
            angular_ceilings: ceilings.angular,
        })
    }

    /// The limits measured on the robot, None where the blob gave none.
    pub fn measured(&self) -> Option<&crate::calibration::MeasuredLimits> {
        self.measured.as_ref()
    }

    /// The drivetrain's `[turn rate, angular acceleration]` ceilings
    /// ([`Ceilings`]), which a leg's finite angular limits are lowered to;
    /// infinite where unknown.
    pub fn angular_ceilings(&self) -> [f64; 2] {
        self.angular_ceilings
    }

    /// The ceilings a route's commands are bounded by: `[speed,
    /// acceleration, centripetal acceleration, turn rate, angular
    /// acceleration]` from simple physics (the wheel free speed, the motor
    /// force at the current limit within traction, traction) and the turn
    /// those give through the drive radius and the moment of inertia,
    /// infinite where unknown. Measured limits do not move them: the speed
    /// ceiling over the turn-rate ceiling is the farthest module's radius.
    /// `None` without a drive model, where each leg's limits bound its
    /// commands.
    pub fn command_ceilings(&self) -> Option<[f64; 5]> {
        self.settings.runtime.command_ceilings
    }

    /// The lag (s) the routes lead the direction of their feedforward by,
    /// where a calibration read the steering's apart from the drive's and
    /// the follower latency is the calibrated one; `None` leads both by the
    /// follower latency.
    pub fn steering_latency(&self) -> Option<f64> {
        self.settings.runtime.follower_steering_latency_s
    }

    /// Where the measured limits differ from what the drive model derives by
    /// more than a quarter, the warning a binding prints once.
    pub fn measured_warning(&self) -> Option<&str> {
        self.measured_warning.as_deref()
    }

    /// The configuration a serialized route's own `config` block gives:
    /// no speed level, track width or terrain cap of its own.
    pub(crate) fn from_settings(settings: crate::auto_runtime::RouteSettings) -> Self {
        let angular = [
            settings.runtime.max_angular_velocity_rad_s,
            settings.runtime.output_angular_acceleration_rad_s2,
        ]
        .map(|cap| if cap.is_finite() { cap } else { 0.0 });
        Self {
            settings,
            block: serde_json::Value::Null,
            levels: [Err("a serialized route's configuration holds no speed levels"); 4],
            angular: Ok(angular),
            track_width_m: 0.0,
            terrain_caps: Vec::new(),
            terrain_default_cap_mps: f64::NAN,
            differential: false,
            measured: None,
            measured_warning: None,
            angular_ceilings: [f64::INFINITY; 2],
        }
    }

    /// The eight limits of speed level `level` (`0` FULL, `1` CAREFUL, `2`
    /// HALF, `3` CRAWL), or the refusal a binding raises as an argument
    /// error.
    pub fn speed(&self, level: u8) -> Result<[f64; 8], &'static str> {
        match self.levels.get(level as usize) {
            Some(limits) => *limits,
            None => Err("unknown speed preset"),
        }
    }

    /// The acceleration the drive motors give at each speed, at full
    /// current; `None` without a motor model for every drive group.
    pub fn drive_acceleration(&self) -> Option<crate::trajectory::DriveAcceleration> {
        self.settings.drive
    }

    /// The `[velocity, acceleration]` angular caps routes run under, 0 for
    /// none, or FULL's refusal where the defaults need FULL.
    pub fn angular(&self) -> Result<[f64; 2], &'static str> {
        self.angular
    }

    /// The route settings every runtime starts from, or the refusal of the
    /// angular caps they hold.
    pub fn route_settings(&self) -> Result<&crate::auto_runtime::RouteSettings, &'static str> {
        self.angular.map(|_| &self.settings)
    }

    /// The route block as the blob gave it.
    pub fn block(&self) -> &serde_json::Value {
        &self.block
    }

    /// The module speed and offset a swerve drive's planned turns share
    /// with translation; `None` for any other drive or one without module
    /// offsets.
    pub fn module_speed(&self) -> Option<crate::rotation::ModuleSpeed> {
        self.settings.module_speed
    }

    pub fn track_width_m(&self) -> f64 {
        self.track_width_m
    }

    /// Whether the drivetrain is differential: a connecting drive's leg
    /// follows it as one and turns only along its path.
    pub fn is_differential(&self) -> bool {
        self.differential
    }

    /// The speed cap a crossing of terrain `id` runs under: none where the
    /// terrain's own entry is null, else the terrain's own where it is finite
    /// and positive, else the default where that is, else none.
    pub fn terrain_cap_mps(&self, id: &str) -> Option<f64> {
        let usable = |cap: &f64| cap.is_finite() && *cap > 0.0;
        match self.terrain_caps.iter().find(|(terrain, _)| terrain == id) {
            Some((_, None)) => None,
            own => own
                .and_then(|(_, cap)| *cap)
                .filter(usable)
                .or(Some(self.terrain_default_cap_mps).filter(usable)),
        }
    }

    /// Whether every route resolves the same under `self` and `other`: the
    /// same route block, levels, angular caps and ceilings, track width,
    /// terrain caps, drive curve and module speed.
    /// Numbers compare bit for bit. Only configurations read from a blob
    /// compare; one taken from a serialized route's block is never the same.
    pub fn same_route(&self, other: &Self) -> bool {
        fn same(a: &[f64], b: &[f64]) -> bool {
            a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.to_bits() == b.to_bits())
        }
        fn same_result<const N: usize>(
            a: &Result<[f64; N], &'static str>,
            b: &Result<[f64; N], &'static str>,
        ) -> bool {
            match (a, b) {
                (Ok(a), Ok(b)) => same(a, b),
                (Err(a), Err(b)) => a == b,
                _ => false,
            }
        }
        !self.block.is_null()
            && self.block == other.block
            && self
                .levels
                .iter()
                .zip(&other.levels)
                .all(|(a, b)| same_result(a, b))
            && same_result(&self.angular, &other.angular)
            && same(&self.angular_ceilings, &other.angular_ceilings)
            && match (self.command_ceilings(), other.command_ceilings()) {
                (Some(a), Some(b)) => same(&a, &b),
                (None, None) => true,
                _ => false,
            }
            && self.track_width_m.to_bits() == other.track_width_m.to_bits()
            && self.terrain_caps.len() == other.terrain_caps.len()
            && self
                .terrain_caps
                .iter()
                .zip(&other.terrain_caps)
                .all(|((a, x), (b, y))| a == b && x.map(f64::to_bits) == y.map(f64::to_bits))
            && self.terrain_default_cap_mps.to_bits() == other.terrain_default_cap_mps.to_bits()
            && drive_bits(self.settings.drive) == drive_bits(other.settings.drive)
            && module_bits(self.settings.module_speed) == module_bits(other.settings.module_speed)
            && self.measured == other.measured
    }
}

/// A module speed's terms as bits, for [`ResolvedConfig::same_route`].
fn module_bits(module: Option<crate::rotation::ModuleSpeed>) -> Option<Vec<u64>> {
    module.map(|m| {
        let mut bits = vec![m.speed_mps.to_bits(), m.radius_m.to_bits()];
        for point in m.turn_acceleration.iter().flat_map(|curve| curve.points()) {
            bits.extend([point[0].to_bits(), point[1].to_bits()]);
        }
        bits
    })
}

/// A drive curve's terms and measured points as bits, for
/// [`ResolvedConfig::same_route`].
fn drive_bits(drive: Option<crate::trajectory::DriveAcceleration>) -> Option<Vec<u64>> {
    drive.map(|d| d.identity())
}

impl ForceGroup {
    /// The group's net wheel torque from rest at the 12 V speed `speed` with
    /// `fraction` of its drive current, the `drive` query's `netTorque`.
    fn net_torque(&self, speed: f64, fraction: f64) -> f64 {
        match &self.torque {
            GroupTorque::Net([full, careful]) => {
                if fraction == 1.0 {
                    *full
                } else {
                    *careful
                }
            }
            GroupTorque::Motor { .. } => self
                .model(speed, fraction)
                .map_or(0.0, |model| model.net_torque),
        }
    }

    /// The `drive` query of a group with a motor model; `None` for one that
    /// states its net torque.
    fn model(&self, speed: f64, fraction: f64) -> Option<DriveModel> {
        match &self.torque {
            GroupTorque::Net(_) => None,
            GroupTorque::Motor {
                motor,
                current,
                count,
                stall_sample,
                speed_sample,
                ..
            } => Some(derive(&DriveInput {
                motor: *motor,
                current: *current,
                count: *count,
                speed,
                radius: self.radius,
                fraction,
                group: String::new(),
                stall_sample: *stall_sample,
                speed_sample: *speed_sample,
            })),
        }
    }
}

/// `limit` lowered to `ceiling` where it is above it; zero (unstated) stays
/// zero, and an infinite limit, which states no cap, takes the ceiling.
fn within(limit: f64, ceiling: f64) -> f64 {
    if limit > ceiling {
        ceiling
    } else {
        limit
    }
}

/// `limit` lowered to `ceiling` where it is a finite number above it; a
/// limit that is not finite leaves the cap to another setting.
fn within_finite(limit: f64, ceiling: f64) -> f64 {
    if limit.is_finite() {
        within(limit, ceiling)
    } else {
        limit
    }
}

/// A drive model read with simple physics, as PathPlanner's `RobotConfig`
/// and Choreo's drivetrain model read one: no loss estimate.
#[derive(Debug, Clone, Copy)]
struct SimplePhysics {
    /// The theoretical wheel free speed (m/s): each group's geared motor
    /// free speed at the wheel, the slowest group's; infinite where a group
    /// states only its net torque.
    free_mps: f64,
    /// The 12 V speed the drive model states.
    speed_mps: f64,
    /// The force at the drive current limit from rest over the mass (m/s^2).
    rest_mps2: f64,
    /// The force at 12 V stall over the mass (m/s^2), the back-EMF line's
    /// value at rest; None where a group states only its net torque.
    stall_mps2: Option<f64>,
    /// Grip, `mu g` (m/s^2).
    grip_mps2: f64,
    /// The supply current limit's share of the current limit's line.
    supply: Option<crate::trajectory::SupplyLimit>,
}

impl SimplePhysics {
    fn of(
        speed: f64,
        groups: &[ForceGroup],
        grip: f64,
        mass: f64,
        supply: Option<crate::trajectory::SupplyLimit>,
    ) -> Self {
        // forces summed as the speed levels sum them, then over the mass
        let (mut free, mut rest, mut stall) = (f64::INFINITY, 0.0, Some(0.0));
        for group in groups {
            match &group.torque {
                GroupTorque::Net([full, _]) => {
                    rest += full / group.radius * group.wheels;
                    stall = None;
                }
                GroupTorque::Motor {
                    motor,
                    count,
                    stall_sample,
                    ..
                } => {
                    free = free.min(motor.free_speed * group.radius);
                    let model = group.model(speed, 1.0).expect("a motor model");
                    rest += model.gross_torque / group.radius * group.wheels;
                    let current = stall_sample
                        .unwrap_or(12.0 * motor.stall_current / motor.nominal_voltage)
                        .max(0.0);
                    let torque = current * (motor.stall_torque / motor.stall_current) * count;
                    stall = stall.map(|sum| sum + torque / group.radius * group.wheels);
                }
            }
        }
        Self {
            free_mps: free,
            speed_mps: speed,
            rest_mps2: rest / mass,
            stall_mps2: stall.map(|force| force / mass),
            grip_mps2: grip,
            supply,
        }
    }

    /// Velocity, acceleration and centripetal acceleration ceilings: the
    /// free speed (the stated 12 V speed where that is faster), the current
    /// limit's force from rest within grip, and grip.
    fn linear(&self) -> [f64; 3] {
        [
            self.free_mps.max(self.speed_mps),
            self.rest_mps2.min(self.grip_mps2),
            self.grip_mps2,
        ]
    }

    /// The acceleration at each speed with no loss estimate: the current
    /// limit's force from rest, lowered at speed by a supply current limit,
    /// and the back-EMF line from the 12 V stall force to zero at the free
    /// speed. None where a group has no motor model.
    fn curve(&self) -> Option<crate::trajectory::DriveAcceleration> {
        let top_mps = self.free_mps.max(self.speed_mps);
        let curve = crate::trajectory::DriveAcceleration {
            rest_mps2: self.rest_mps2,
            current_slope: 0.0,
            voltage_slope: self.stall_mps2? / top_mps,
            top_mps,
            supply: self.supply,
            measured: None,
        };
        curve.is_valid().then_some(curve)
    }
}

/// The drivetrain's ceilings: the most a stated limit may raise a limit to.
/// Each is infinite where nothing physical is known.
#[derive(Debug, Clone, Copy)]
struct Ceilings {
    /// Velocity, acceleration and centripetal acceleration from simple
    /// physics, what [`speed_limits`] lets a stated limit rise to.
    physics: [f64; 3],
    /// Turn rate and angular acceleration: a measured one, else the free
    /// speed (or a measured top speed) over the drive radius and the angular
    /// acceleration the linear ceiling (or a measured acceleration) gives
    /// through the wheels' lever arm and the moment of inertia. A
    /// differential drive's turn follows its path and has none.
    angular: [f64; 2],
}

impl Ceilings {
    fn of(
        kind: &str,
        simple: Option<&SimplePhysics>,
        measured: Option<&crate::calibration::MeasuredLimits>,
        radius: impl FnOnce() -> f64,
        angular_acceleration: impl FnOnce(f64) -> f64,
    ) -> Self {
        let usable = |value: f64| {
            if value.is_finite() && value > 0.0 {
                value
            } else {
                f64::INFINITY
            }
        };
        let physics = simple.map_or([f64::INFINITY; 3], |simple| simple.linear().map(usable));
        let reading = |pick: fn(&crate::calibration::MeasuredLimits) -> Option<f64>| {
            measured.and_then(pick).map(usable)
        };
        let linear = [
            reading(|m| m.max_velocity_mps).unwrap_or(physics[0]),
            measured
                .and_then(|m| m.planning_acceleration())
                .map(usable)
                .unwrap_or(physics[1]),
        ];
        let angular = if kind == "differential" {
            [f64::INFINITY; 2]
        } else {
            [
                reading(|m| m.max_angular_velocity_rad_s).unwrap_or_else(|| {
                    if linear[0].is_finite() {
                        usable(angular_limit(0.0, linear[0], radius()))
                    } else {
                        f64::INFINITY
                    }
                }),
                reading(|m| m.max_angular_acceleration_rad_s2).unwrap_or_else(|| {
                    if linear[1].is_finite() {
                        usable(angular_acceleration(linear[1]))
                    } else {
                        f64::INFINITY
                    }
                }),
            ]
        };
        Self { physics, angular }
    }

    /// Angular caps lowered to the drivetrain's: zero (unstated) stays zero,
    /// and an infinite cap takes the drivetrain's where it is known.
    fn lower_angular(&self, stated: [f64; 2]) -> [f64; 2] {
        std::array::from_fn(|i| within(stated[i], self.angular[i]))
    }
}

/// Speed level `level`'s limits where the robot's limits were measured: the
/// measured top speed and acceleration take the place of the drive model's,
/// under the stated `caps`, then scale as [`speed_limits`] scales them
/// (CAREFUL keeps 95% of the speed and 85% of the acceleration with a drive
/// model, 80% and 50% without; HALF and CRAWL share FULL's).
fn measured_limits(
    level: usize,
    caps: [f64; 8],
    physics: Option<[f64; 4]>,
    ceilings: [f64; 3],
    has_physics: bool,
    measured: &crate::calibration::MeasuredLimits,
    angular: [f64; 2],
) -> Result<[f64; 8], &'static str> {
    let unmeasured = speed_limits(level as u64, caps, physics, ceilings, Some(angular));
    let base = |reading: Option<f64>, i: usize| reading.map(|r| caps[i].min(r));
    let (velocity, acceleration) = (
        base(measured.max_velocity_mps, 0),
        base(measured.planning_acceleration(), 1),
    );
    if velocity.is_none() && acceleration.is_none() {
        return unmeasured;
    }
    // the shape of the unmeasured level for what was not measured; a drive
    // model the measurement replaces may not refuse it
    let mut out = match unmeasured {
        Ok(limits) => limits,
        Err(_) => speed_limits(level as u64, caps, None, ceilings, Some(angular))?,
    };
    let (speed_share, accel_share) = match (level, has_physics) {
        (1, true) => (0.95, 0.85),
        (1, false) => (0.80, 0.50),
        (2, _) => (0.50, 0.50),
        (3, _) => (0.25, 0.25),
        _ => (1.0, 1.0),
    };
    if let Some(v) = velocity {
        out[0] = v * speed_share;
    }
    if let Some(a) = acceleration {
        out[1] = a * accel_share;
    }
    Ok(out)
}

/// The warning where `measured` differs from the drive model's `derived`
/// FULL limits by more than a quarter, or its wheel radius from the drive
/// groups' by more than 2%.
fn measured_disagreement(
    measured: &crate::calibration::MeasuredLimits,
    derived: [f64; 8],
    groups: Option<&Vec<ForceGroup>>,
) -> Option<String> {
    let mut items = Vec::new();
    let mut compare = |what: &str, unit: &str, reading: Option<f64>, model: f64| {
        if let Some(reading) = reading {
            if model.is_finite() && model > 0.0 && (reading / model - 1.0).abs() > 0.25 {
                items.push(format!(
                    "{what} {reading:.2} {unit} against {model:.2} {unit}"
                ));
            }
        }
    };
    compare("top speed", "m/s", measured.max_velocity_mps, derived[0]);
    compare(
        "acceleration",
        "m/s^2",
        measured.planning_acceleration(),
        derived[1],
    );
    if let (Some(reading), Some(groups)) = (measured.wheel_radius_m, groups) {
        if let Some(group) = groups.first() {
            if (reading / group.radius - 1.0).abs() > 0.02 {
                items.push(format!(
                    "wheel radius {reading:.4} m against {:.4} m",
                    group.radius
                ));
            }
        }
    }
    if items.is_empty() {
        return None;
    }
    Some(format!(
        "[Tempo] WARNING: the measured limits differ from the drive model: {}. Routes plan with the measured values; check the motor, gearing, current \
         limit, wheel radius, wheel friction and mass in the config, and any speed cap in the \
         drivetrain's own code.",
        items.join(", ")
    ))
}

/// The supply current limit's share of the drive's current-limited line
/// ([`crate::trajectory::SupplyLimit`]) at full current: each motor's
/// current at the stator limit and the motor current the supply limit allows
/// at each speed from the 12 V bus, the motor's winding resistance and its
/// back EMF at the wheel, as [`derive`] models the motor. None where no group
/// states a supply limit; groups that state one must share it, their motor,
/// radius and current.
fn supply_limit(
    speed: f64,
    groups: &[ForceGroup],
    mass: f64,
) -> Result<Option<crate::trajectory::SupplyLimit>, String> {
    let mut out: Option<crate::trajectory::SupplyLimit> = None;
    for group in groups {
        let GroupTorque::Motor {
            motor,
            supply: Some(supply),
            count,
            ..
        } = &group.torque
        else {
            continue;
        };
        let Some(model) = group.model(speed, 1.0) else {
            continue;
        };
        let resistance = motor.nominal_voltage / motor.stall_current;
        let kv = motor.free_speed / (motor.nominal_voltage - resistance * motor.free_current);
        let term = crate::trajectory::SupplyLimit {
            per_amp_mps2: motor.stall_torque / motor.stall_current * count * group.wheels
                / group.radius
                / mass,
            stator_a: model.gross_current,
            supply_w: supply * 12.0,
            resistance_ohm: resistance,
            emf_v_per_mps: 1.0 / (kv * group.radius),
        };
        if !term.is_valid() {
            return Err(
                "physics.groups: a supplyCurrent needs a motor model with a positive \
                        stall current and free speed"
                    .into(),
            );
        }
        out = Some(match out {
            None => term,
            Some(sum)
                if [
                    sum.stator_a,
                    sum.supply_w,
                    sum.resistance_ohm,
                    sum.emf_v_per_mps,
                ]
                .map(f64::to_bits)
                    == [
                        term.stator_a,
                        term.supply_w,
                        term.resistance_ohm,
                        term.emf_v_per_mps,
                    ]
                    .map(f64::to_bits) =>
            {
                crate::trajectory::SupplyLimit {
                    per_amp_mps2: sum.per_amp_mps2 + term.per_amp_mps2,
                    ..sum
                }
            }
            Some(_) => {
                return Err(
                    "physics.groups: groups with a supplyCurrent must share their \
                            motor, radius, current and supplyCurrent"
                        .into(),
                )
            }
        });
    }
    Ok(out)
}

/// `(speed, groups, grip, mass)` of a route config's `physics`.
fn physics_from_json(
    physics: &serde_json::Value,
) -> Result<(f64, Vec<ForceGroup>, f64, f64), String> {
    use crate::authoring::number;
    let field = |value: &serde_json::Value, key: &str, what: &str| -> Result<f64, String> {
        value
            .get(key)
            .filter(|v| !v.is_null())
            .map(number)
            .ok_or_else(|| format!("{what}.{key}: expected a number"))
    };
    let groups = physics["groups"]
        .as_array()
        .filter(|groups| !groups.is_empty())
        .ok_or("physics.groups: expected at least one drive group")?;
    let mut out = Vec::with_capacity(groups.len());
    for (gi, group) in groups.iter().enumerate() {
        let what = format!("physics.groups[{gi}]");
        let torque = match group.get("netTorque") {
            Some(net) => GroupTorque::Net(
                net.as_array()
                    .filter(|net| net.len() == 2)
                    .map(|net| [number(&net[0]), number(&net[1])])
                    .ok_or_else(|| format!("{what}.netTorque: expected [full, careful]"))?,
            ),
            None => {
                let motor = &group["motor"];
                if !motor.is_object() {
                    return Err(format!("{what}: expected motor or netTorque"));
                }
                let motor_what = format!("{what}.motor");
                let optional = |key: &str| group.get(key).filter(|v| !v.is_null()).map(number);
                GroupTorque::Motor {
                    motor: Motor {
                        nominal_voltage: field(motor, "nominalVoltage", &motor_what)?,
                        stall_torque: field(motor, "stallTorque", &motor_what)?,
                        stall_current: field(motor, "stallCurrent", &motor_what)?,
                        free_current: field(motor, "freeCurrent", &motor_what)?,
                        free_speed: field(motor, "freeSpeed", &motor_what)?,
                    },
                    current: field(group, "current", &what)?,
                    supply: match optional("supplyCurrent") {
                        Some(amps) if !(amps.is_finite() && amps > 0.0) => {
                            return Err(format!(
                                "{what}.supplyCurrent: expected a finite number above 0"
                            ))
                        }
                        amps => amps,
                    },
                    count: field(group, "count", &what)?,
                    stall_sample: optional("stallSample"),
                    speed_sample: optional("speedSample"),
                }
            }
        };
        out.push(ForceGroup {
            torque,
            radius: field(group, "radius", &what)?,
            wheels: match group.get("wheels") {
                None | Some(serde_json::Value::Null) => 1.0,
                Some(wheels) => number(wheels),
            },
        });
    }
    Ok((
        field(physics, "speedMps", "physics")?,
        out,
        field(physics, "wheelCof", "physics")? * 9.81,
        field(physics, "massKg", "physics")?,
    ))
}
