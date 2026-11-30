//! Calibration routines: short drives that measure the limits Tempo plans
//! with, on the robot itself.
//!
//! A [`Calibration`] runs one or more [`Routine`]s in order. Each control loop
//! the binding hands it the robot's pose, its measured robot-relative speeds
//! when the drivetrain reports them and its drive wheel positions when it was
//! given them, and sends the robot-relative command it returns to the
//! drivetrain. Every test drives along the robot's forward axis at the start
//! (both ways from the start, at most `space_m` from it) or spins in place,
//! so no field layout is assumed. A drive brakes early enough to stop inside
//! the space by the deceleration and lag measured so far; a robot that still
//! leaves it ends the calibration with a zero command.
//!
//! What each routine measures, in the order a full calibration runs them:
//!
//! - [`Routine::Translation`]: four drives, two each way (six in a space
//!   under 2 m, where each drive reads fewer speeds), each a step to more
//!   than the drive's top speed, held until the speed stops rising or the
//!   space runs out, then a step to rest. The rises give the acceleration at
//!   each speed, from just after the launch to the fastest reached: the
//!   stator and supply current limits and back EMF all take acceleration away
//!   as the speed rises. Where the space ends every drive first, the curve
//!   above the fastest speed reached runs straight down to an estimated top
//!   speed, marked extrapolated in the result. The deceleration is the slope
//!   of the speed between 90% and 15% of the speed braked from, where the
//!   current limit holds the torque; the top speed is the speed the drives
//!   settle at.
//! - [`Routine::Lag`]: a speed ramp at 0.3 of the acceleration limit, and no
//!   slower than 0.5 m/s^2, out and back. A drivetrain that answers `L` late follows the pose the ramp's
//!   commands give with a delay of `L`; the lag is the delay whose pose fits
//!   the measured one best, the quantity `followerLatencyS` leads by. A
//!   swerve then drives the same line out and back at a steady speed while
//!   the direction it is sent swings from side to side. The wheels hold one
//!   speed, so how far the robot's path across the line trails the commands
//!   is the lag of its steering alone, which the direction of the
//!   feedforward leads by.
//! - [`Routine::Turning`]: a drive at each fraction of the top speed (25%,
//!   50%, 75% and 100% by default, lowered to what the space allows) which,
//!   once its speed settles, ramps the turn rate past the in-place top. The
//!   drivetrain shares its modules between driving and turning, so each drive
//!   gives the turn rate and angular acceleration it reaches at the speed it
//!   holds: the turning headroom curve ([`TurnHeadroom`]).
//! - [`Routine::Rotation`]: four spins in place, two each way, with the same
//!   steps and readings on the turn rate.
//! - [`Routine::WheelRadius`]: a slow spin in place. The wheels travel the
//!   gyro's turn times their lever arm, so the wheel radius is that distance
//!   over the turn the wheels report, the method of AdvantageKit's wheel
//!   radius characterization.
//!
//! - [`Routine::TopSpeed`], run on its own: one drive forward, a step to more
//!   than the top speed held until the speed settles, then a step to rest.
//!   The speed it settles at is the measured top speed, which replaces one
//!   estimated in a short space when the result is saved. A space too short
//!   for the speed to settle reads the fastest speed reached as a lower bound
//!   and the floor the drive model says the routine needs.
//!
//! The straight drives run first, while the robot still faces the way it was
//! aimed. Every routine that turns the robot ends with a slow turn back to the
//! heading the calibration started at, after its readings are taken.
//!
//! No step waits on the robot forever. A step that stops making progress
//! (static friction or a deadband holding the robot still under a small
//! command) ends where it stands, and each routine has a time budget; a
//! routine over its budget ends with a zero command and a note.
//!
//! The configured limits do not cap the routines unless the settings ask
//! them to (`respectLimits`): by default the routines command beyond the
//! drive model's limits and measure the robot. With `respectLimits`, every
//! command stays within the configured top speed, acceleration, turn rate and
//! angular acceleration, and a reading at one of them is marked capped.

use crate::field::{wrap_pi, Pose2d};
use crate::follower::ChassisSpeeds;
use crate::portable_math::PortableMath;
use serde::Serialize;
use serde_json::Value;
use std::collections::VecDeque;

/// The schema of a calibration's result, the file the bindings save.
pub const RESULT_SCHEMA: &str = "tempo.calibration/v1";
/// The schema of the settings a calibration is made from.
pub const SETTINGS_SCHEMA: &str = "tempo.calibration-settings/v1";

/// One test a calibration runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub enum Routine {
    WheelRadius,
    Lag,
    Translation,
    Rotation,
    Turning,
    /// One long straight drive held until its speed settles, which no full
    /// calibration runs: it needs more floor than the others.
    TopSpeed,
}

impl Routine {
    /// Every routine, in the order a full calibration runs them: the
    /// straight drives first, while the robot faces the clear floor it was
    /// aimed at, then the routines that turn it.
    pub const ALL: [Routine; 5] = [
        Routine::Translation,
        Routine::Lag,
        Routine::Turning,
        Routine::Rotation,
        Routine::WheelRadius,
    ];

    /// The longest a routine may run (s) before it ends with a zero command.
    fn budget_s(self) -> f64 {
        match self {
            Routine::Translation | Routine::Turning => 90.0,
            Routine::Lag | Routine::Rotation => 40.0,
            Routine::WheelRadius | Routine::TopSpeed => 60.0,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Routine::WheelRadius => "wheelRadius",
            Routine::Lag => "lag",
            Routine::Translation => "translation",
            Routine::Rotation => "rotation",
            Routine::Turning => "turning",
            Routine::TopSpeed => "topSpeed",
        }
    }

    fn from_name(name: &str) -> Option<Self> {
        Self::ALL
            .into_iter()
            .chain([Routine::TopSpeed])
            .find(|routine| routine.name() == name)
    }

    /// The name the report prints.
    pub fn title(self) -> &'static str {
        match self {
            Routine::WheelRadius => "Wheel radius",
            Routine::Lag => "Command lag",
            Routine::Translation => "Translation",
            Routine::Rotation => "Rotation",
            Routine::Turning => "Turning while driving",
            Routine::TopSpeed => "Top speed",
        }
    }
}

/// The drivetrain a calibration drives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveKind {
    Swerve,
    Mecanum,
    Differential,
}

/// What a calibration needs to know before it drives: the limits it starts
/// from and the space it may use.
#[derive(Debug, Clone)]
pub struct CalibrationSettings {
    pub routines: Vec<Routine>,
    /// The farthest the robot may go from where it starts (m), along its
    /// forward axis either way.
    pub space_m: f64,
    pub drivetrain: DriveKind,
    /// The drive model's `Speed.FULL` velocity and acceleration and its
    /// angular limits without any stated limit, which the tests command
    /// beyond and brake by until they measure the robot's own. With
    /// `respect_limits`, the configured ones.
    pub max_velocity_mps: f64,
    pub max_acceleration_mps2: f64,
    pub max_angular_velocity_rad_s: f64,
    pub max_angular_acceleration_rad_s2: f64,
    /// The drive's 12 V wheel speed (m/s), 0 where unknown.
    pub free_speed_mps: f64,
    /// The distance (m) a wheel travels per radian of chassis turn: the mean
    /// swerve module offset, the mean mecanum `|x| + |y|`, half a
    /// differential drive's track width. 0 where unknown.
    pub lever_arm_m: f64,
    /// The configured wheel radius (m), 0 where unknown.
    pub wheel_radius_m: f64,
    /// Whether the wheel positions a tick takes are distances (m) the wheels
    /// rolled rather than turns (rad). Distances are divided by the
    /// configured wheel radius; the drivetrain converted its turns to
    /// distance by its own radius, so the radius read is right when the two
    /// are the same value, whatever that value is.
    pub wheel_positions_in_meters: bool,
    /// The fractions of the top speed the turning routine drives at.
    pub turning_fractions: Vec<f64>,
    /// The drive model's acceleration at each speed without stated limits,
    /// None without a motor model: the shape a curve the space cut short
    /// takes above the fastest speed reached.
    pub drive_model: Option<crate::trajectory::DriveAcceleration>,
    /// Whether every command stays within `limits`.
    pub respect_limits: bool,
    /// Whether the binding saves the result to the robot's calibration file:
    /// the report's config line is then the result merged with `previous`.
    pub save_to_robot: bool,
    /// The calibration file saved before this run (`tempo.calibration/v1`),
    /// where the binding found one and saves.
    pub previous: Option<String>,
    /// Where the binding saves, for the report.
    pub saved_file: Option<String>,
    /// The limits the team stated below the drive model's, `[velocity,
    /// acceleration, turn rate, angular acceleration]`, infinite where none
    /// is stated.
    pub limits: [f64; 4],
}

/// What a route config gives a calibration: the drive model's limits
/// without the stated ones, the stated limits below them, the 12 V wheel
/// speed, the lever arm and the wheel radius.
struct FromConfig {
    model: [f64; 4],
    stated: [f64; 4],
    free_speed_mps: f64,
    lever_arm_m: f64,
    wheel_radius_m: f64,
    drive_model: Option<crate::trajectory::DriveAcceleration>,
}

impl FromConfig {
    fn read(config: &Value) -> Result<Self, String> {
        use crate::authoring::number;
        let config: Value = match config {
            Value::String(text) => {
                serde_json::from_str(text).map_err(|e| format!("config: {e}"))?
            }
            other => other.clone(),
        };
        let mut config = config;
        if let Some(object) = config.as_object_mut() {
            object.remove("measured");
        }
        let limits = |blob: &Value| -> Result<_, String> {
            let resolved = crate::drive_model::ResolvedConfig::from_json(&blob.to_string())
                .map_err(|e| format!("config: {e}"))?;
            let full = resolved.speed(0).ok();
            let angular = resolved.angular().ok();
            Ok((
                [
                    full.map_or(f64::NAN, |f| f[0]),
                    full.map_or(f64::NAN, |f| f[1]),
                    angular.map_or(f64::NAN, |a| a[0]),
                    angular.map_or(f64::NAN, |a| a[1]),
                ],
                resolved.drive_acceleration(),
            ))
        };
        let (configured, _) = limits(&config)?;
        // the drive model's own: no stated speed, acceleration, cornering or
        // angular limit
        let mut bare = config.clone();
        if let Some(caps) = bare["constraints"].as_array_mut() {
            if caps.len() == 8 {
                for cap in caps.iter_mut().take(3) {
                    *cap = Value::from("inf");
                }
                caps[6] = Value::from(0.0);
                caps[7] = Value::from(0.0);
            }
        }
        bare["angular"] = serde_json::json!([0.0, 0.0]);
        let (derived, drive_model) = limits(&bare)?;
        let usable = |x: f64| x.is_finite() && x > 0.0;
        let mut model = [0.0; 4];
        let mut stated = [f64::INFINITY; 4];
        for i in 0..4 {
            model[i] = if usable(derived[i]) {
                derived[i]
            } else {
                configured[i]
            };
            if usable(configured[i])
                && (!usable(derived[i]) || configured[i] < derived[i] * (1.0 - 1e-9))
            {
                stated[i] = configured[i];
            }
        }
        let physics = &config["physics"];
        let free_speed_mps = number(&physics["speedMps"]);
        let wheel_radius_m = physics["groups"]
            .as_array()
            .and_then(|groups| groups.first())
            .map_or(0.0, |group| number(&group["radius"]));
        let offsets: Vec<[f64; 2]> = config["wheelOffsets"]
            .as_array()
            .map(|points| {
                points
                    .iter()
                    .filter_map(|p| p.as_array().filter(|p| p.len() == 2))
                    .map(|p| [number(&p[0]), number(&p[1])])
                    .collect()
            })
            .unwrap_or_default();
        let mean = |values: Vec<f64>| {
            if values.is_empty() {
                0.0
            } else {
                values.iter().sum::<f64>() / values.len() as f64
            }
        };
        let lever_arm_m = match config["drivetrain"].as_str() {
            Some("differential") => 0.5 * number(&config["trackWidthM"]),
            Some("mecanum") => mean(offsets.iter().map(|p| p[0].abs() + p[1].abs()).collect()),
            _ => mean(offsets.iter().map(|p| p[0].hypot_p(p[1])).collect()),
        };
        let or_zero = |x: f64| if usable(x) { x } else { 0.0 };
        Ok(Self {
            model,
            stated,
            free_speed_mps: or_zero(free_speed_mps),
            lever_arm_m: or_zero(lever_arm_m),
            wheel_radius_m: or_zero(wheel_radius_m),
            drive_model,
        })
    }
}

impl CalibrationSettings {
    /// Read `tempo.calibration-settings/v1`.
    ///
    /// `config` is the robot's route config (`tempo.route-config/v1`, an
    /// object or its JSON text) without measured limits; the limits, the
    /// 12 V wheel speed, the lever arm and the wheel radius come from it.
    /// `maxVelocityMps`, `maxAccelerationMps2`, `maxAngularVelocityRadS`,
    /// `maxAngularAccelerationRadS2`, `freeSpeedMps`, `leverArmM` and
    /// `wheelRadiusM` give them instead, where present. `respectLimits`
    /// keeps every command within the limits the config states;
    /// `wheelPositions` is `"radians"` (the default) or `"meters"`.
    pub fn from_json(json: &str) -> Result<Self, String> {
        use crate::authoring::number;
        let value: Value =
            serde_json::from_str(json).map_err(|e| format!("calibration settings json: {e}"))?;
        if value["schema"] != SETTINGS_SCHEMA {
            return Err(format!("schema: expected \"{SETTINGS_SCHEMA}\""));
        }
        let routines = match value.get("routines") {
            None | Some(Value::Null) => Routine::ALL.to_vec(),
            Some(list) => list
                .as_array()
                .ok_or("routines: expected a list of routine names")?
                .iter()
                .map(|name| {
                    name.as_str()
                        .and_then(Routine::from_name)
                        .ok_or_else(|| format!("routines: unknown routine {name}"))
                })
                .collect::<Result<Vec<_>, _>>()?,
        };
        if routines.is_empty() {
            return Err("routines: expected at least one routine".into());
        }
        let drivetrain = match value["drivetrain"]
            .as_str()
            .or_else(|| value["config"]["drivetrain"].as_str())
        {
            Some("swerve") => DriveKind::Swerve,
            Some("mecanum") => DriveKind::Mecanum,
            Some("differential") => DriveKind::Differential,
            _ => {
                return Err(
                    "drivetrain: expected \"swerve\", \"mecanum\" or \"differential\"".into(),
                )
            }
        };
        let from_config = match value.get("config") {
            None | Some(Value::Null) => None,
            Some(config) => Some(FromConfig::read(config)?),
        };
        let respect_limits = value["respectLimits"].as_bool().unwrap_or(false);
        let given = |key: &str| -> Option<f64> {
            let x = number(&value[key]);
            (x.is_finite() && x > 0.0).then_some(x)
        };
        let limit = |key: &str, i: usize| -> Option<f64> {
            given(key)
                .or_else(|| {
                    from_config.as_ref().map(|c| {
                        if respect_limits {
                            c.model[i].min(c.stated[i])
                        } else {
                            c.model[i]
                        }
                    })
                })
                .filter(|x| x.is_finite() && *x > 0.0)
        };
        let max_velocity_mps = limit("maxVelocityMps", 0)
            .ok_or("maxVelocityMps: expected a finite positive number")?;
        let max_acceleration_mps2 = limit("maxAccelerationMps2", 1)
            .ok_or("maxAccelerationMps2: expected a finite positive number")?;
        let space_m = given("spaceM").ok_or("spaceM: expected a finite positive number")?;
        let turning_fractions = match value.get("turningFractions") {
            None | Some(Value::Null) => vec![0.25, 0.5, 0.75, 1.0],
            Some(list) => {
                let fractions = list
                    .as_array()
                    .ok_or("turningFractions: expected a list of numbers")?
                    .iter()
                    .map(number)
                    .collect::<Vec<_>>();
                if fractions.is_empty()
                    || fractions
                        .iter()
                        .any(|f| !(f.is_finite() && *f > 0.0 && *f <= 1.0))
                {
                    return Err("turningFractions: expected fractions in (0, 1]".into());
                }
                fractions
            }
        };
        let wheel_positions_in_meters = match value.get("wheelPositions") {
            None | Some(Value::Null) => false,
            Some(unit) => match unit.as_str() {
                Some("radians") => false,
                Some("meters") => true,
                _ => return Err("wheelPositions: expected \"radians\" or \"meters\"".into()),
            },
        };
        let from = |key: &str, field: fn(&FromConfig) -> f64| -> f64 {
            given(key)
                .or_else(|| from_config.as_ref().map(field))
                .unwrap_or(0.0)
        };
        let lever_arm_m = from("leverArmM", |c| c.lever_arm_m);
        let fallback_radius = if lever_arm_m > 0.0 { lever_arm_m } else { 0.4 };
        // `limits`, where given, states them in place of the config's
        let stated_limits = value["limits"]
            .as_array()
            .filter(|l| l.len() == 4)
            .map(|l| {
                let mut out = [f64::INFINITY; 4];
                for (slot, x) in out.iter_mut().zip(l.iter().map(number)) {
                    if x.is_finite() && x > 0.0 {
                        *slot = x;
                    }
                }
                out
            });
        let save_to_robot = value["saveToRobot"].as_bool().unwrap_or(false);
        let previous = match value.get("previous") {
            None | Some(Value::Null) => None,
            Some(Value::String(text)) => Some(text.clone()),
            Some(other) => Some(other.to_string()),
        };
        let saved_file = value["savedFile"].as_str().map(str::to_string);
        let limits = match (stated_limits, &from_config, respect_limits) {
            (_, _, false) => [f64::INFINITY; 4],
            (Some(stated), _, true) => stated,
            (None, Some(c), true) => c.stated,
            (None, None, true) => [f64::INFINITY; 4],
        };
        Ok(Self {
            routines,
            space_m,
            drivetrain,
            max_velocity_mps: max_velocity_mps.min(limits[0]),
            max_acceleration_mps2: max_acceleration_mps2.min(limits[1]),
            max_angular_velocity_rad_s: limit("maxAngularVelocityRadS", 2)
                .unwrap_or(max_velocity_mps / fallback_radius)
                .min(limits[2]),
            max_angular_acceleration_rad_s2: limit("maxAngularAccelerationRadS2", 3)
                .unwrap_or(max_acceleration_mps2 / fallback_radius)
                .min(limits[3]),
            free_speed_mps: from("freeSpeedMps", |c| c.free_speed_mps),
            lever_arm_m,
            wheel_radius_m: from("wheelRadiusM", |c| c.wheel_radius_m),
            wheel_positions_in_meters,
            turning_fractions,
            drive_model: from_config.as_ref().and_then(|c| c.drive_model),
            respect_limits,
            save_to_robot,
            previous,
            saved_file,
            limits,
        })
    }
}

/// Limits measured on the robot. `None` (or an empty curve) leaves the
/// configuration's own value. Serialized in a route config's `measured`
/// block and in a calibration result's `measured`.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MeasuredLimits {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_velocity_mps: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_acceleration_mps2: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_deceleration_mps2: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_angular_velocity_rad_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_angular_acceleration_rad_s2: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lag_s: Option<f64>,
    /// How far the direction a swerve travels in trails the direction
    /// commanded (s), where `lag_s` is how far its wheel speed trails the
    /// speed commanded.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub steering_lag_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wheel_radius_m: Option<f64>,
    /// `[speed (m/s), acceleration (m/s^2)]`: the acceleration the drive
    /// reached at each speed, slowest first. Routes plan with it as the
    /// drive's acceleration curve.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub acceleration: Vec<[f64; 2]>,
    /// `[speed (m/s), turn rate (rad/s), angular acceleration (rad/s^2)]`:
    /// the turning headroom at each speed measured.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub turning: Vec<[f64; 3]>,
}

impl MeasuredLimits {
    /// Read a `measured` block. A missing or null value is unmeasured; any
    /// other value must be a finite positive number (the lag may be zero).
    pub fn from_value(value: &Value) -> Result<Self, String> {
        use crate::authoring::number;
        if !value.is_object() {
            return Err("measured: expected an object".into());
        }
        let read = |key: &str, zero_ok: bool| -> Result<Option<f64>, String> {
            match value.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(v) => {
                    let x = number(v);
                    if x.is_finite() && (x > 0.0 || (zero_ok && x == 0.0)) {
                        Ok(Some(x))
                    } else {
                        Err(format!("measured.{key}: expected a finite positive number"))
                    }
                }
            }
        };
        let turning = match value.get("turning") {
            None | Some(Value::Null) => Vec::new(),
            Some(points) => points
                .as_array()
                .ok_or("measured.turning: expected [speed, rate, acceleration] triples")?
                .iter()
                .map(|p| {
                    let p = p
                        .as_array()
                        .filter(|p| p.len() == 3)
                        .map(|p| [number(&p[0]), number(&p[1]), number(&p[2])])
                        .ok_or("measured.turning: expected [speed, rate, acceleration] triples")?;
                    if p.iter().all(|x| x.is_finite() && *x >= 0.0) && p[2] > 0.0 {
                        Ok(p)
                    } else {
                        Err(
                            "measured.turning: each speed, rate and acceleration must be finite, \
                             not negative, and the acceleration positive"
                                .to_string(),
                        )
                    }
                })
                .collect::<Result<Vec<_>, _>>()?,
        };
        let acceleration = match value.get("acceleration") {
            None | Some(Value::Null) => Vec::new(),
            Some(points) => {
                const POINTS: &str = "measured.acceleration: expected [speed, acceleration] \
                                      pairs, finite and not negative, the slowest with a \
                                      positive acceleration";
                let mut points = points
                    .as_array()
                    .ok_or(POINTS)?
                    .iter()
                    .map(|p| {
                        p.as_array()
                            .filter(|p| p.len() == 2)
                            .map(|p| [number(&p[0]), number(&p[1])])
                            .filter(|p| p.iter().all(|x| x.is_finite() && *x >= 0.0))
                            .ok_or(POINTS)
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                points.sort_by(|a, b| a[0].total_cmp(&b[0]));
                if !points.is_empty() && points[0][1] <= 0.0 {
                    return Err(POINTS.into());
                }
                points
            }
        };
        Ok(Self {
            max_velocity_mps: read("maxVelocityMps", false)?,
            max_acceleration_mps2: read("maxAccelerationMps2", false)?,
            max_deceleration_mps2: read("maxDecelerationMps2", false)?,
            max_angular_velocity_rad_s: read("maxAngularVelocityRadS", false)?,
            max_angular_acceleration_rad_s2: read("maxAngularAccelerationRadS2", false)?,
            lag_s: read("lagS", true)?,
            steering_lag_s: read("steeringLagS", true)?,
            wheel_radius_m: read("wheelRadiusM", false)?,
            acceleration,
            turning,
        })
    }

    /// The measured acceleration from rest: the stated one, else the
    /// measured curve's slowest point.
    pub fn launch_acceleration(&self) -> Option<f64> {
        self.max_acceleration_mps2
            .or_else(|| self.acceleration.first().map(|p| p[1]))
    }

    /// The acceleration routes plan with: the smaller of the measured
    /// acceleration and deceleration, since one limit shapes both ends of
    /// every drive and the braking end decides where the robot stops. The
    /// drive's acceleration curve lowers it further where the robot speeds
    /// up.
    pub fn planning_acceleration(&self) -> Option<f64> {
        match (self.launch_acceleration(), self.max_deceleration_mps2) {
            (Some(a), Some(d)) => Some(a.min(d)),
            (a, d) => a.or(d),
        }
    }

    /// The turning headroom curve, with the in-place limits as its point at
    /// rest when the curve does not start there. None without a measured
    /// curve.
    pub fn headroom(&self) -> Option<TurnHeadroom> {
        if self.turning.is_empty() {
            return None;
        }
        let mut points = self.turning.clone();
        if let (Some(w), Some(a)) = (
            self.max_angular_velocity_rad_s,
            self.max_angular_acceleration_rad_s2,
        ) {
            if points.iter().all(|p| p[0] > 1e-6) {
                points.push([0.0, w, a]);
            }
        }
        TurnHeadroom::new(points)
    }

    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }

    /// Every value rounded to the digits a report prints, so that the report
    /// and the saved file hold the same numbers: speeds, accelerations and
    /// rates to 0.001, the lags to 0.0001 s and the wheel radius to
    /// 0.00001 m.
    pub fn tidy(&mut self) {
        let at = |x: f64, places: i32| {
            let scale = 10f64.powi(places);
            (x * scale).round() / scale
        };
        for (value, places) in [
            (&mut self.max_velocity_mps, 3),
            (&mut self.max_acceleration_mps2, 3),
            (&mut self.max_deceleration_mps2, 3),
            (&mut self.max_angular_velocity_rad_s, 3),
            (&mut self.max_angular_acceleration_rad_s2, 3),
            (&mut self.lag_s, 4),
            (&mut self.steering_lag_s, 4),
            (&mut self.wheel_radius_m, 5),
        ] {
            if let Some(x) = value {
                *x = at(*x, places);
            }
        }
        for point in &mut self.acceleration {
            for x in point.iter_mut() {
                *x = at(*x, 3);
            }
        }
        for point in &mut self.turning {
            for x in point.iter_mut() {
                *x = at(*x, 3);
            }
        }
    }
}

/// How fast the robot can still turn while it drives: the turn rate and
/// angular acceleration it reached at each measured speed. A drive's module
/// speed is shared between translation and rotation, so the rate falls as the
/// speed rises.
///
/// The planner reads [`TurnHeadroom::module_speed`]: the module speed and
/// lever arm of the straight line `omega = (S - v) / r` through the readings,
/// the form the planner's combined translation and rotation module budget
/// ([`crate::rotation::ModuleSpeed`]) takes.
#[derive(Debug, Clone, PartialEq)]
pub struct TurnHeadroom {
    /// `[speed, rate, acceleration]`, sorted by speed
    points: Vec<[f64; 3]>,
}

impl TurnHeadroom {
    pub fn new(mut points: Vec<[f64; 3]>) -> Option<Self> {
        points.retain(|p| p.iter().all(|x| x.is_finite()) && p[0] >= 0.0 && p[2] > 0.0);
        if points.is_empty() {
            return None;
        }
        points.sort_by(|a, b| a[0].total_cmp(&b[0]));
        Some(Self { points })
    }

    pub fn points(&self) -> &[[f64; 3]] {
        &self.points
    }

    /// The module speed `S` (m/s) and lever arm `r` (m) of the least-squares
    /// line `omega = (S - v) / r` through the measured rates, None with fewer
    /// than two speeds or a rate that does not fall with speed.
    pub fn module_speed(&self) -> Option<(f64, f64)> {
        let n = self.points.len() as f64;
        if self.points.len() < 2 {
            return None;
        }
        let mean_v = self.points.iter().map(|p| p[0]).sum::<f64>() / n;
        let mean_w = self.points.iter().map(|p| p[1]).sum::<f64>() / n;
        let (mut sxy, mut sxx) = (0.0, 0.0);
        for p in &self.points {
            sxy += (p[0] - mean_v) * (p[1] - mean_w);
            sxx += (p[0] - mean_v) * (p[0] - mean_v);
        }
        if sxx <= 1e-12 {
            return None;
        }
        let slope = sxy / sxx;
        if slope >= 0.0 {
            return None;
        }
        let radius = -1.0 / slope;
        let speed = (mean_w - slope * mean_v) * radius;
        (speed.is_finite() && speed > 0.0).then_some((speed, radius))
    }
}

/// The configured values a calibration compares its readings with.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Configured {
    pub max_velocity_mps: f64,
    pub max_acceleration_mps2: f64,
    pub max_angular_velocity_rad_s: f64,
    pub max_angular_acceleration_rad_s2: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wheel_radius_m: Option<f64>,
}

/// How one routine ended.
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct RoutineOutcome {
    pub routine: Routine,
    /// `"measured"`, `"partial"`, `"skipped"` or `"stopped"`
    pub outcome: &'static str,
    #[serde(skip_serializing_if = "String::is_empty")]
    pub note: String,
}

/// What a calibration measured (`tempo.calibration/v1`).
#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CalibrationResult {
    pub schema: &'static str,
    pub measured: MeasuredLimits,
    /// Whether a translation drive settled at its top speed; false where the
    /// space ended every drive first and the top speed is the fastest seen.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub top_speed_reached: Option<bool>,
    /// Where the space ended every drive below the top speed: the fastest
    /// speed the acceleration was measured at. Above it the curve runs
    /// straight down to the top speed, which is estimated
    /// (`top_speed_estimate`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub extrapolated_above_mps: Option<f64>,
    /// How a top speed the drives did not reach was estimated: `"fit"`, the
    /// speed where the line through the acceleration measured on the upper
    /// half of the speeds reached falls to zero, or `"motorModel"`, the drive
    /// model's top speed where no falling acceleration was measured.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub top_speed_estimate: Option<&'static str>,
    /// Where the top speed routine's drive never settled: the fastest speed it
    /// reached, which the top speed is at least.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub top_speed_at_least_mps: Option<f64>,
    /// The floor in a straight line (m) the top speed routine needs, by the
    /// drive model, where the space given was too short for its speed to
    /// settle.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub floor_needed_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_angular_deceleration_rad_s2: Option<f64>,
    /// Whether the routines kept every command within the configured limits.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub respect_limits: bool,
    /// The `measured` readings at a configured limit the routines kept to:
    /// the robot may reach more than they read.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub capped: Vec<&'static str>,
    pub configured: Configured,
    pub routines: Vec<RoutineOutcome>,
    pub notes: Vec<String>,
}

/// Where a calibration stands.
#[derive(Debug, Clone, PartialEq)]
pub enum Status {
    Running,
    Finished,
    /// Ended early: the robot left the space, the loop stalled, or the
    /// binding stopped it.
    Stopped(String),
}

const DT_NOMINAL: f64 = 0.02;
/// The share of the drive's 12 V wheel speed under which a settled top speed
/// gets a note naming a speed cap.
const PLATEAU_SHARE: f64 = 0.85;
/// The share of the drive model's top speed or turn rate under which a drive
/// or spin reads as the robot not moving.
const STILL_SHARE: f64 = 0.1;
/// The overshoot the space allows past its limit before the calibration
/// stops the robot (m).
const SPACE_OVERRUN_M: f64 = 0.3;
/// How far inside the space the drives turn round (m), and the margin a
/// drive keeps to that point when it brakes.
const END_MARGIN_M: f64 = 0.1;
const STOP_MARGIN_M: f64 = 0.15;
/// The share above the configured limit the steps command, so that the
/// robot rather than the command sets the speed it reaches.
const OVERCOMMAND: f64 = 1.3;
const CREEP_MPS: f64 = 0.8;
/// The multiple of the in-place angular acceleration known so far a turning
/// drive ramps its turn rate at: well past it, since the turning routine runs
/// before the rotation routine measures it and the ramp, if slower than the
/// robot, is what the turning points would read.
const TURN_RAMP: f64 = 4.0;
/// The shortest space (m, either way) the drives run in.
const DRIVE_SPACE_M: f64 = 0.6;
const CREEP_MPS2: f64 = 1.5;
/// A loop gap longer than this stops the calibration (s).
const LONGEST_LOOP_S: f64 = 0.25;
/// How close to the starting heading a turning routine leaves the robot
/// (rad), about 3 degrees.
const FACE_TOLERANCE_RAD: f64 = 0.05;
/// How far short of its two turns a wheel radius spin may stop (rad), about
/// 2 degrees, before the result notes it.
const STALL_NOTE_RAD: f64 = 0.035;
/// A weave's swing: the largest speed across the line as a share of the
/// speed driven (0.5 turns the direction 30 degrees either way), the least
/// time one swing to both sides takes, and the most swings a weave makes. At
/// 0.6 s a steering lag of 30 ms moves the path across the line by a tenth
/// of its swing, and three swings at 1.5 m/s cover 2.7 m.
const WEAVE_SWING: f64 = 0.5;
const WEAVE_PERIOD_S: f64 = 0.6;
const WEAVE_SWINGS: f64 = 3.0;
/// The farthest a weave swings to one side of its line (m), and the least
/// speed (m/s) one drives at: slower, a steering lag of 30 ms moves the
/// path across the line by under 5 mm.
const WEAVE_ACROSS_M: f64 = 0.25;
const WEAVE_LEAST_MPS: f64 = 0.3;
/// What a weave's samples must show for its fit to be a steering lag: the
/// share of the motion across the line the commands explain at the fitted
/// delay, and the least of the commanded motion the robot made. Noise in
/// the pose correlates with no command, and a drivetrain that does not
/// steer makes none of the motion.
const WEAVE_EXPLAINED: f64 = 0.5;
const WEAVE_GAIN: f64 = 0.5;

/// The lag fit's grid: delays of 0 to `LAG_STEPS` steps of `LAG_STEP_S`.
const LAG_STEP_S: f64 = 0.0005;
const LAG_STEPS: usize = 600;
/// How many of a finished ramp's lag costs each loop evaluates while the
/// routine goes on. The fit evaluates the whole grid, about 30 ms of a
/// roboRIO loop in one; spread over the loops after the ramp ends, the loop
/// that ends the routine has little or none of it left.
const LAG_COSTS_PER_LOOP: usize = 48;

#[derive(Debug, Clone, Copy, PartialEq)]
enum RunKind {
    Ramp,
    /// a drive at a steady speed whose direction swings; its samples hold
    /// the position and the command across the axis
    Weave,
    Dash,
    Spin,
    TurningDash,
}

#[derive(Debug, Clone, Copy)]
struct Sample {
    t: f64,
    /// position along the axis and across it (m), heading unwrapped (rad)
    s: f64,
    heading: f64,
    /// measured speed along the axis and turn rate, NaN where not reported
    v: f64,
    w: f64,
    /// commanded speed along the axis and turn rate
    cmd_v: f64,
    cmd_w: f64,
}

#[derive(Debug, Clone)]
struct Run {
    kind: RunKind,
    /// the direction a drive or spin goes, +1 or -1
    dir: f64,
    samples: Vec<Sample>,
    /// sample indices where its spin step and its braking began
    spin_at: Option<usize>,
    brake_at: Option<usize>,
    /// whether its rising speed or rate settled before it braked
    settled: bool,
    /// whether it reached the speed or rate it commanded, so the command and
    /// not the robot set what it read
    command_limited: bool,
    /// a ramp's lag fit costs evaluated so far, from the zero delay up
    /// ([`fit_lag`])
    lag_costs: Vec<f64>,
}

impl Run {
    fn new(kind: RunKind, dir: f64) -> Self {
        Self {
            kind,
            dir,
            samples: Vec::new(),
            spin_at: None,
            brake_at: None,
            settled: false,
            command_limited: false,
            lag_costs: Vec::new(),
        }
    }
}

#[derive(Debug, Clone)]
enum Step {
    Begin(Routine),
    Finish(Routine),
    Settle {
        held_s: f64,
        since: f64,
    },
    Align {
        held_s: f64,
        since: f64,
    },
    Creep {
        to_s: f64,
        speed: f64,
        since: f64,
        /// the position and time of its latest progress
        progress: (f64, f64),
    },
    /// a slow turn back to the heading the calibration started at, holding
    /// its place
    Face {
        held_s: f64,
        since: f64,
        progress: (f64, f64),
        hold: (f64, f64),
    },
    Mark {
        end: bool,
    },
    Ramp {
        dir: f64,
        rate: f64,
        top: f64,
        phase: u8,
        since: f64,
        v: f64,
    },
    /// a drive at `speed` whose direction swings from side to side
    /// ([`WEAVE_SWING`]) every `period` once it is at speed
    /// ([`weave_plan`])
    Weave {
        dir: f64,
        rate: f64,
        speed: f64,
        period: f64,
        /// the most the velocity across the line changes by (m/s^2)
        accel: f64,
        phase: u8,
        since: f64,
        v: f64,
        /// when the swing began, NaN before it
        swing_since: f64,
        /// the velocity across the line last commanded
        across: f64,
    },
    Dash {
        dir: f64,
        speed: f64,
        spin: Option<f64>,
        phase: u8,
        since: f64,
        settle_since: f64,
        /// the turn rate a turning drive commands, and the speed it held
        /// when its turn began
        turn: f64,
        v_ref: f64,
        /// when its turn rate stopped ramping, NaN while it ramps
        frozen: f64,
    },
    Spin {
        dir: f64,
        rate: f64,
        phase: u8,
        since: f64,
        settle_since: f64,
        hold: (f64, f64),
    },
    SlowSpin {
        turn_rad: f64,
        rate: f64,
        start: f64,
        w: f64,
        hold: (f64, f64),
        since: f64,
        /// the heading and time of its latest progress
        progress: (f64, f64),
    },
}

#[derive(Debug, Clone, Copy)]
struct Estimates {
    acceleration: f64,
    deceleration: f64,
    top_speed: f64,
    lag_s: f64,
    angular_velocity: f64,
    angular_acceleration: f64,
    angular_deceleration: f64,
    /// the least a step drive or spin commands, raised past a robot that
    /// reached what an earlier one commanded
    dash_speed: f64,
    spin_rate: f64,
}

/// One calibration run: a sequence of routines and what they measured.
#[derive(Debug, Clone)]
pub struct Calibration {
    settings: CalibrationSettings,
    steps: VecDeque<Step>,
    /// the pose at the first tick: its heading sets the axis
    origin: Option<Pose2d>,
    last: Option<(f64, f64, f64, f64)>,
    heading_unwrapped: f64,
    /// recent (t, s, heading) for the speeds the steps steer by
    recent: VecDeque<(f64, f64, f64)>,
    held_heading: f64,
    est: Estimates,
    runs: Vec<Run>,
    current_run: Option<Run>,
    routine: Option<Routine>,
    /// when the routine running began
    routine_since: f64,
    /// what a wheel-radius spin that stopped short turned (rad)
    spin_stalled: Option<f64>,
    /// the heading and wheel positions where a wheel-radius spin began and
    /// ended, and the latest wheel positions read with the heading of the
    /// same loop: a loop whose wheel positions are not all finite keeps the
    /// pair from before it, so a mark never pairs old wheels with a newer
    /// heading
    wheel_marks: [Option<(f64, Vec<f64>)>; 2],
    latest_wheels: Option<(f64, Vec<f64>)>,
    /// recent (t, speed along the axis, turn rate) the steps steer by
    online: VecDeque<(f64, f64, f64)>,
    result: CalibrationResult,
    status: Status,
    last_command: (f64, f64, f64),
    /// whether the binding wrote the merged result to the saved file, with
    /// the reason it could not; None until it has tried
    save_outcome: Option<Result<(), String>>,
}

/// The motion a step asks for: speed along and across the axis (m/s) and
/// turn rate (rad/s).
#[derive(Debug, Clone, Copy, Default)]
struct Ask {
    along: f64,
    across: f64,
    turn: f64,
}

impl Calibration {
    pub fn new(settings: CalibrationSettings) -> Self {
        let est = Estimates {
            acceleration: settings.max_acceleration_mps2,
            // the first drives brake as though the robot stopped at half the
            // configured acceleration, so a robot weaker than its
            // configuration still stops inside the space
            deceleration: 0.5 * settings.max_acceleration_mps2,
            top_speed: settings.max_velocity_mps,
            lag_s: 0.1,
            angular_velocity: settings.max_angular_velocity_rad_s,
            angular_acceleration: settings.max_angular_acceleration_rad_s2,
            angular_deceleration: 0.5 * settings.max_angular_acceleration_rad_s2,
            dash_speed: 0.0,
            spin_rate: 0.0,
        };
        let mut steps = VecDeque::new();
        for routine in &settings.routines {
            steps.push_back(Step::Begin(*routine));
        }
        let result = CalibrationResult {
            schema: RESULT_SCHEMA,
            measured: MeasuredLimits::default(),
            top_speed_reached: None,
            extrapolated_above_mps: None,
            top_speed_estimate: None,
            top_speed_at_least_mps: None,
            floor_needed_m: None,
            max_angular_deceleration_rad_s2: None,
            respect_limits: settings.respect_limits,
            capped: Vec::new(),
            configured: Configured {
                max_velocity_mps: settings.max_velocity_mps,
                max_acceleration_mps2: settings.max_acceleration_mps2,
                max_angular_velocity_rad_s: settings.max_angular_velocity_rad_s,
                max_angular_acceleration_rad_s2: settings.max_angular_acceleration_rad_s2,
                wheel_radius_m: (settings.wheel_radius_m > 0.0).then_some(settings.wheel_radius_m),
            },
            routines: Vec::new(),
            notes: Vec::new(),
        };
        Self {
            settings,
            steps,
            origin: None,
            last: None,
            heading_unwrapped: 0.0,
            recent: VecDeque::with_capacity(16),
            held_heading: 0.0,
            est,
            runs: Vec::new(),
            current_run: None,
            routine: None,
            routine_since: f64::NAN,
            spin_stalled: None,
            wheel_marks: [None, None],
            latest_wheels: None,
            online: VecDeque::with_capacity(32),
            result,
            status: Status::Running,
            last_command: (0.0, 0.0, 0.0),
            save_outcome: None,
        }
    }

    pub fn status(&self) -> &Status {
        &self.status
    }

    pub fn result(&self) -> &CalibrationResult {
        &self.result
    }

    /// The routine running, None before the first and after the last.
    pub fn routine(&self) -> Option<Routine> {
        self.routine
    }

    /// Stop the calibration where it stands, as on disable: the routine
    /// running counts as stopped and those not yet begun as skipped.
    pub fn stop(&mut self, why: &str) {
        if self.status != Status::Running {
            return;
        }
        self.end(Status::Stopped(why.to_string()));
    }

    /// Record whether the binding wrote the merged result to the saved file
    /// (`Err` with the reason it could not), which the report then states.
    pub fn saved(&mut self, outcome: Result<(), String>) {
        self.save_outcome = Some(outcome);
    }

    fn end(&mut self, status: Status) {
        if let Some(routine) = self.routine.take() {
            let note = match &status {
                Status::Stopped(why) => why.clone(),
                _ => String::new(),
            };
            self.result.routines.push(RoutineOutcome {
                routine,
                outcome: "stopped",
                note,
            });
        }
        for step in std::mem::take(&mut self.steps) {
            if let Step::Begin(routine) = step {
                self.result.routines.push(RoutineOutcome {
                    routine,
                    outcome: "skipped",
                    note: "the calibration ended before it began".into(),
                });
            }
        }
        self.current_run = None;
        self.status = status;
    }

    /// One control loop at `t_s` with the robot at `pose`. `measured` is the
    /// drivetrain's measured robot-relative speed where it reports one, and
    /// `wheels` its drive wheel positions (rad) where it was given them.
    /// Returns the robot-relative command; zero once the calibration is not
    /// running.
    pub fn tick(
        &mut self,
        t_s: f64,
        pose: Pose2d,
        measured: Option<ChassisSpeeds>,
        wheels: Option<&[f64]>,
    ) -> ChassisSpeeds {
        if self.status != Status::Running {
            return ChassisSpeeds::ZERO;
        }
        if !(t_s.is_finite() && pose.x_m.is_finite() && pose.y_m.is_finite())
            || !pose.theta_rad.is_finite()
        {
            self.end(Status::Stopped(
                "the pose or clock is not a finite number".into(),
            ));
            return ChassisSpeeds::ZERO;
        }
        let origin = *self.origin.get_or_insert(pose);
        let (sin0, cos0) = origin.theta_rad.sin_cos_p();
        let (dx, dy) = (pose.x_m - origin.x_m, pose.y_m - origin.y_m);
        let s = dx * cos0 + dy * sin0;
        let across = -dx * sin0 + dy * cos0;
        match self.last {
            None => {
                self.heading_unwrapped = pose.theta_rad;
                self.held_heading = pose.theta_rad;
            }
            Some((then, _, _, raw)) => {
                // a long gap while the robot was sent zero (the first loops,
                // where the binding loads, or a pause between steps) moves
                // nothing; one while it was sent motion ends the run
                let (along, across, turn) = self.last_command;
                let moving = along.abs() + across.abs() + turn.abs() > 1e-9;
                if t_s <= then || (moving && t_s - then > LONGEST_LOOP_S) {
                    self.end(Status::Stopped(format!(
                        "the loop stalled: {:.3} s between loops",
                        t_s - then
                    )));
                    return ChassisSpeeds::ZERO;
                }
                self.heading_unwrapped += wrap_pi(pose.theta_rad - raw);
            }
        }
        self.last = Some((t_s, s, across, pose.theta_rad));
        if dx.hypot_p(dy) > self.settings.space_m + SPACE_OVERRUN_M {
            self.end(Status::Stopped(format!(
                "the robot left the {:.2} m space",
                self.settings.space_m
            )));
            return ChassisSpeeds::ZERO;
        }
        if self.recent.len() == 16 {
            self.recent.pop_front();
        }
        self.recent.push_back((t_s, s, self.heading_unwrapped));
        let usable = |x: f64| x.is_finite().then_some(x);
        let measured = measured.and_then(|m| {
            Some(ChassisSpeeds {
                vx_mps: usable(m.vx_mps)?,
                vy_mps: usable(m.vy_mps)?,
                omega_rad_ps: usable(m.omega_rad_ps)?,
            })
        });
        let (v_along, w_now) = match measured {
            Some(m) => {
                let (sin, cos) = (pose.theta_rad - origin.theta_rad).sin_cos_p();
                (m.vx_mps * cos - m.vy_mps * sin, m.omega_rad_ps)
            }
            None => (self.recent_rate(1), self.recent_rate(2)),
        };
        if let Some(w) = wheels {
            let radius = self.settings.wheel_radius_m;
            let meters = self.settings.wheel_positions_in_meters;
            if w.iter().all(|x| x.is_finite()) && !w.is_empty() && (!meters || radius > 0.0) {
                self.latest_wheels = Some((
                    self.heading_unwrapped,
                    if meters {
                        w.iter().map(|d| d / radius).collect()
                    } else {
                        w.to_vec()
                    },
                ));
            }
        }
        if self.online.len() == 32 {
            self.online.pop_front();
        }
        self.online.push_back((t_s, v_along, w_now));
        let dt = match self.recent.len() {
            n if n >= 2 => (t_s - self.recent[n - 2].0).clamp(1e-3, LONGEST_LOOP_S),
            _ => DT_NOMINAL,
        };
        let state = Now {
            t: t_s,
            dt,
            s,
            across,
            heading: self.heading_unwrapped,
            v: v_along,
            w: w_now,
        };
        let mut ask = self.step(&state);
        if self.status != Status::Running {
            return ChassisSpeeds::ZERO;
        }
        if self.settings.respect_limits {
            ask = self.within_limits(ask, dt);
        }
        if let Some(run) = &mut self.current_run {
            // a weave reads the path across the line it drives
            let weaves = run.kind == RunKind::Weave;
            run.samples.push(Sample {
                t: t_s,
                s: if weaves { across } else { s },
                heading: self.heading_unwrapped,
                v: measured.map_or(f64::NAN, |_| v_along),
                w: measured.map_or(f64::NAN, |_| w_now),
                cmd_v: if weaves { ask.across } else { ask.along },
                cmd_w: ask.turn,
            });
        }
        self.last_command = (ask.along, ask.across, ask.turn);
        // the command acts after the lag, by when the robot has turned on
        let predicted = pose.theta_rad + w_now * (self.est.lag_s + 0.5 * DT_NOMINAL);
        let (sin, cos) = (origin.theta_rad - predicted).sin_cos_p();
        let mut command = ChassisSpeeds {
            vx_mps: ask.along * cos - ask.across * sin,
            vy_mps: ask.along * sin + ask.across * cos,
            omega_rad_ps: ask.turn,
        };
        if self.settings.drivetrain == DriveKind::Differential {
            command.vy_mps = 0.0;
        }
        self.fit_ahead();
        command
    }

    /// Evaluate some of the lag costs of the latest finished ramp, so the
    /// fit as the routine ends ([`fit_lag`]) finds them done. Each cost is
    /// the same number whenever it is evaluated, so the fit reads the same
    /// lag.
    fn fit_ahead(&mut self) {
        let Some(run) = self.runs.last_mut() else {
            return;
        };
        if !matches!(run.kind, RunKind::Ramp | RunKind::Weave) || run.samples.len() < 10 {
            return;
        }
        let end = (run.lag_costs.len() + LAG_COSTS_PER_LOOP).min(LAG_STEPS + 1);
        if run.lag_costs.len() < end {
            let mut costs = std::mem::take(&mut run.lag_costs);
            lag_costs(&run.samples, &mut costs, end);
            run.lag_costs = costs;
        }
    }
}

/// The robot as one loop sees it.
#[derive(Debug, Clone, Copy)]
struct Now {
    t: f64,
    dt: f64,
    s: f64,
    across: f64,
    heading: f64,
    v: f64,
    w: f64,
}

impl Calibration {
    /// The rate of the position (`which == 1`) or the heading (`2`) over the
    /// last four loops.
    fn recent_rate(&self, which: usize) -> f64 {
        let n = self.recent.len();
        if n < 2 {
            return 0.0;
        }
        let back = 4.min(n - 1);
        let (t1, s1, h1) = self.recent[n - 1];
        let (t0, s0, h0) = self.recent[n - 1 - back];
        let dt = t1 - t0;
        if dt <= 0.0 {
            return 0.0;
        }
        if which == 1 {
            (s1 - s0) / dt
        } else {
            (h1 - h0) / dt
        }
    }

    /// How much the speed along the axis and the turn rate changed over the
    /// last `window_s`, None until that long has been seen.
    fn change_over(&self, window_s: f64) -> Option<(f64, f64)> {
        let &(t1, v1, w1) = self.online.back()?;
        let &(_, v0, w0) = self
            .online
            .iter()
            .rev()
            .find(|(t, _, _)| t1 - t >= window_s)?;
        Some((v1 - v0, w1 - w0))
    }

    /// The axis position (m) the drives turn round at, either side.
    fn end_s(&self) -> f64 {
        (self.settings.space_m - END_MARGIN_M).max(0.0)
    }

    fn differential(&self) -> bool {
        self.settings.drivetrain == DriveKind::Differential
    }

    fn hold_turn(&self, now: &Now) -> f64 {
        (4.0 * (self.held_heading - now.heading)).clamp(-1.5, 1.5)
    }

    fn hold_across(&self, now: &Now) -> f64 {
        if self.differential() {
            0.0
        } else {
            (-1.5 * now.across).clamp(-0.3, 0.3)
        }
    }

    /// The command that keeps a spinning robot on `hold`.
    fn hold_place(&self, now: &Now, hold: (f64, f64)) -> (f64, f64) {
        if self.differential() {
            return (0.0, 0.0);
        }
        (
            (-2.0 * (now.s - hold.0)).clamp(-0.5, 0.5),
            (-2.0 * (now.across - hold.1)).clamp(-0.5, 0.5),
        )
    }

    /// The distance a drive moving at `u` along its direction needs to stop
    /// by the deceleration and lag measured so far (m).
    fn stopping_m(&self, u: f64, dt: f64) -> f64 {
        let u = u.max(0.0);
        u * (self.est.lag_s + 2.0 * dt) + u * u / (2.0 * self.est.deceleration) + STOP_MARGIN_M
    }

    /// `ask` within the configured limits: the speed and turn rate within
    /// their tops, and each changing from the last command by no more than
    /// the acceleration allows over `dt`. The speed along the line and
    /// across it are bounded as the one velocity they are.
    fn within_limits(&self, ask: Ask, dt: f64) -> Ask {
        let [v, a, w, alpha] = self.settings.limits;
        let (last_along, last_across, last_turn) = self.last_command;
        let slew = |to: f64, from: f64, top: f64, rate: f64| {
            let to = to.clamp(-top, top);
            from + (to - from).clamp(-rate * dt, rate * dt)
        };
        // the velocity is one vector to the wheels: its length within the
        // top speed, and its change within what the acceleration allows
        // over `dt`, whether the speed changes or the direction turns
        let speed = ask.along.hypot_p(ask.across);
        let within = if speed > v { v / speed } else { 1.0 };
        let (along, across) = (
            ask.along * within - last_along,
            ask.across * within - last_across,
        );
        let change = along.hypot_p(across);
        let kept = if change > a * dt {
            a * dt / change
        } else {
            1.0
        };
        Ask {
            along: last_along + kept * along,
            across: last_across + kept * across,
            turn: slew(ask.turn, last_turn, w, alpha),
        }
    }

    /// End the routine running where it ran past its budget: its remaining
    /// steps are dropped and the robot brought to rest before the next
    /// routine.
    fn time_out(&mut self, routine: Routine) {
        while let Some(step) = self.steps.pop_front() {
            if matches!(step, Step::Finish(r) if r == routine) {
                break;
            }
        }
        self.current_run = None;
        self.runs.clear();
        let note = format!(
            "it did not finish within {:.0} s and was ended; check that the drivetrain follows \
             the commands it is sent",
            routine.budget_s()
        );
        self.note(format!("{}: {note}", routine.title()));
        self.result.routines.push(RoutineOutcome {
            routine,
            outcome: "stopped",
            note,
        });
        self.routine = None;
        self.steps.push_front(Step::Settle {
            held_s: 0.0,
            since: f64::NAN,
        });
    }

    fn step(&mut self, now: &Now) -> Ask {
        if let Some(routine) = self.routine {
            if now.t - self.routine_since > routine.budget_s() {
                self.time_out(routine);
            }
        }
        for _ in 0..64 {
            let Some(mut step) = self.steps.pop_front() else {
                self.end(Status::Finished);
                return Ask::default();
            };
            if let Some(ask) = self.advance(&mut step, now) {
                self.steps.push_front(step);
                return ask;
            }
            if self.status != Status::Running {
                return Ask::default();
            }
        }
        Ask::default()
    }

    fn mark(&self) -> usize {
        self.current_run.as_ref().map_or(0, |run| run.samples.len())
    }

    fn close_run(&mut self) {
        if let Some(run) = self.current_run.take() {
            self.runs.push(run);
        }
    }

    /// Advance `step` by one loop: the motion it asks for, or None once it is
    /// done.
    fn advance(&mut self, step: &mut Step, now: &Now) -> Option<Ask> {
        let first = |since: &mut f64| {
            let fresh = since.is_nan();
            if fresh {
                *since = now.t;
            }
            fresh
        };
        match step {
            Step::Begin(routine) => {
                self.routine_since = now.t;
                self.begin(*routine);
                None
            }
            Step::Finish(routine) => {
                self.finish(*routine);
                None
            }
            Step::Settle { held_s, since } => {
                first(since);
                let still = now.v.abs() < 0.05 && now.w.abs() < 0.05;
                *held_s = if still { *held_s + now.dt } else { 0.0 };
                if *held_s >= 0.2 || now.t - *since > 3.0 {
                    return None;
                }
                Some(Ask::default())
            }
            Step::Align { held_s, since } => {
                if !self.differential() {
                    self.held_heading = now.heading;
                    return None;
                }
                first(since);
                let base = self.origin.map_or(0.0, |o| o.theta_rad);
                let half_turns = ((now.heading - base) / std::f64::consts::PI).round();
                let target = base + half_turns * std::f64::consts::PI;
                let error = target - now.heading;
                *held_s = if error.abs() < 0.03 {
                    *held_s + now.dt
                } else {
                    0.0
                };
                // a drivetrain that stalls short of the heading drives from
                // where it stands
                if *held_s >= 0.1 || now.t - *since > 3.0 {
                    self.held_heading = target;
                    return None;
                }
                Some(Ask {
                    turn: (3.0 * error).clamp(-2.0, 2.0),
                    ..Ask::default()
                })
            }
            Step::Creep {
                to_s,
                speed,
                since,
                progress,
            } => {
                if speed.is_nan() {
                    *speed = 0.0;
                    *since = now.t;
                    *progress = (now.s, now.t);
                    if !self.differential() {
                        self.held_heading = now.heading;
                    }
                }
                let remaining = *to_s - now.s;
                if (now.s - progress.0).abs() > 0.02 {
                    *progress = (now.s, now.t);
                }
                // a robot held still short of the mark (static friction, a
                // deadband) starts the next step from where it stands
                let stalled = now.t - progress.1 > 1.5;
                if (remaining.abs() < 0.03 && now.v.abs() < 0.05)
                    || stalled
                    || now.t - *since > 15.0
                {
                    return None;
                }
                let target =
                    remaining.signum() * CREEP_MPS.min((2.0 * CREEP_MPS2 * remaining.abs()).sqrt());
                let step_max = CREEP_MPS2 * now.dt;
                *speed += (target - *speed).clamp(-step_max, step_max);
                Some(Ask {
                    along: *speed,
                    across: self.hold_across(now),
                    turn: self.hold_turn(now),
                })
            }
            Step::Mark { end } => {
                let index = usize::from(*end);
                self.wheel_marks[index] = self.latest_wheels.clone();
                None
            }
            Step::Face {
                held_s,
                since,
                progress,
                hold,
            } => {
                if first(since) {
                    *progress = (now.heading, now.t);
                    *hold = (now.s, now.across);
                }
                let tau = 2.0 * std::f64::consts::PI;
                let base = self.origin.map_or(now.heading, |o| o.theta_rad);
                let target = base + ((now.heading - base) / tau).round() * tau;
                let error = target - now.heading;
                *held_s = if error.abs() < FACE_TOLERANCE_RAD {
                    *held_s + now.dt
                } else {
                    0.0
                };
                if (now.heading - progress.0).abs() > 0.01 {
                    *progress = (now.heading, now.t);
                }
                if *held_s >= 0.1 || now.t - progress.1 > 1.5 || now.t - *since > 10.0 {
                    if error.abs() >= FACE_TOLERANCE_RAD {
                        self.note(format!(
                            "the robot stopped {:.0} deg from the heading it started at; aim it \
                             again before the next drive",
                            error.abs().to_degrees()
                        ));
                    }
                    self.held_heading = now.heading;
                    return None;
                }
                let (along, across) = self.hold_place(now, *hold);
                // a robot standing short of the heading under static
                // friction needs more than the least turn rate to start:
                // the least rises while the heading makes no progress
                let least = (0.3 + (now.t - progress.1 - 0.3).max(0.0)).min(1.0);
                let turn = if error.abs() < FACE_TOLERANCE_RAD {
                    0.0
                } else {
                    error.signum() * (1.5 * error.abs()).clamp(least, 1.0)
                };
                Some(Ask {
                    along,
                    across,
                    turn,
                })
            }
            Step::Ramp {
                dir,
                rate,
                top,
                phase,
                since,
                v,
            } => {
                if first(since) {
                    self.current_run = Some(Run::new(RunKind::Ramp, *dir));
                    if !self.differential() {
                        self.held_heading = now.heading;
                    }
                }
                let ramp = *rate * now.dt;
                if *phase == 0 {
                    let u = *dir * now.v;
                    let remaining = *dir * (*dir * self.end_s() - now.s);
                    let stop = *v * *v / (2.0 * *rate) + self.stopping_m(u, now.dt)
                        - u.max(0.0).powi(2) / (2.0 * self.est.deceleration);
                    if *v + ramp >= *top || remaining <= stop {
                        *phase = 1;
                    } else {
                        *v += ramp;
                    }
                }
                if *phase == 1 {
                    *v -= ramp;
                    if *v <= 0.0 {
                        *v = 0.0;
                        self.close_run();
                        return None;
                    }
                }
                Some(Ask {
                    along: *dir * *v,
                    across: self.hold_across(now),
                    turn: self.hold_turn(now),
                })
            }
            Step::Weave {
                dir,
                rate,
                speed,
                period,
                accel,
                phase,
                since,
                v,
                swing_since,
                across: last_across,
            } => {
                if first(since) {
                    self.current_run = Some(Run::new(RunKind::Weave, *dir));
                    self.held_heading = now.heading;
                }
                let ramp = *rate * now.dt;
                let u = *dir * now.v;
                let remaining = *dir * (*dir * self.end_s() - now.s);
                let stop = *v * *v / (2.0 * *rate) + self.stopping_m(u, now.dt)
                    - u.max(0.0).powi(2) / (2.0 * self.est.deceleration);
                if *phase == 0 {
                    if remaining <= stop {
                        *phase = 2;
                    } else if *v + ramp >= *speed {
                        *v = *speed;
                        *phase = 1;
                        *swing_since = now.t;
                    } else {
                        *v += ramp;
                    }
                }
                let mut across = self.hold_across(now);
                let mut swings = false;
                if *phase == 1 {
                    // the swing ends on a whole one, so the robot is back
                    // on its line, once the next would not fit or it has
                    // made them all
                    let swung = (now.t - *swing_since) / *period;
                    let ends = swung.fract() * *period < now.dt && swung >= 1.0;
                    if remaining <= stop
                        || ends && (remaining <= stop + *v * *period || swung >= WEAVE_SWINGS)
                    {
                        *phase = 2;
                    } else {
                        across = WEAVE_SWING * *v * (std::f64::consts::TAU * swung).sin_p();
                        swings = true;
                    }
                }
                if *phase == 2 {
                    *v -= ramp;
                    if *v <= 0.0 {
                        *v = 0.0;
                        self.close_run();
                        return None;
                    }
                }
                // the velocity across the line changes no faster than the
                // weave may ask: into the swing, through it and out of it
                let most = *accel * now.dt;
                across = *last_across + (across - *last_across).clamp(-most, most);
                *last_across = across;
                // the speed stays as it is while the direction turns
                let along = if swings {
                    (*v * *v - across * across).max(0.0).sqrt()
                } else {
                    *v
                };
                Some(Ask {
                    along: *dir * along,
                    across,
                    turn: self.hold_turn(now),
                })
            }
            Step::Dash {
                dir,
                speed,
                spin,
                phase,
                since,
                settle_since,
                turn,
                v_ref,
                frozen,
            } => {
                if first(since) {
                    let kind = if spin.is_some() {
                        RunKind::TurningDash
                    } else {
                        *speed = speed.max(self.est.dash_speed);
                        RunKind::Dash
                    };
                    self.current_run = Some(Run::new(kind, *dir));
                    if !self.differential() {
                        self.held_heading = now.heading;
                    }
                }
                let u = *dir * now.v;
                let remaining = *dir * (*dir * self.end_s() - now.s);
                let elapsed = now.t - *since;
                if *phase < 2 && remaining <= self.stopping_m(u, now.dt) {
                    *phase = 2;
                    *settle_since = now.t;
                    let at = self.mark();
                    if let Some(run) = &mut self.current_run {
                        run.brake_at = Some(at);
                    }
                }
                let settled_run = self.current_run.as_ref().is_some_and(|run| run.settled);
                // a robot that reaches the speed it was sent ran at the
                // command, not its own top: the drives after it command more
                if *phase == 0
                    && spin.is_none()
                    && !settled_run
                    && !self.settings.respect_limits
                    && u >= 0.97 * *speed
                {
                    self.est.dash_speed = OVERCOMMAND * OVERCOMMAND * *speed;
                    *phase = 2;
                    *settle_since = now.t;
                    let at = self.mark();
                    if let Some(run) = &mut self.current_run {
                        run.brake_at = Some(at);
                        run.command_limited = true;
                    }
                }
                match *phase {
                    0 => {
                        if settled_run {
                            if now.t - *settle_since >= 0.25 {
                                *phase = 2;
                                *settle_since = now.t;
                                let at = self.mark();
                                if let Some(run) = &mut self.current_run {
                                    run.brake_at = Some(at);
                                }
                            }
                        } else if elapsed >= 0.3 {
                            let steady = self.change_over(0.2).is_some_and(|(dv, _)| {
                                dv.abs() < (0.015 * u.abs()).max(0.03)
                                    && u > 0.3 * speed.min(self.est.top_speed)
                            }) || (spin.is_some() && u >= 0.97 * *speed);
                            if steady {
                                *v_ref = self
                                    .online
                                    .iter()
                                    .rev()
                                    .take(5)
                                    .map(|(_, v, _)| *dir * v)
                                    .sum::<f64>()
                                    / self.online.len().clamp(1, 5) as f64;
                                *settle_since = now.t;
                                if spin.is_some() {
                                    *phase = 1;
                                    let at = self.mark();
                                    if let Some(run) = &mut self.current_run {
                                        run.spin_at = Some(at);
                                    }
                                } else if let Some(run) = &mut self.current_run {
                                    run.settled = true;
                                }
                            } else if elapsed > 6.0 {
                                *phase = 2;
                                *settle_since = now.t;
                                let at = self.mark();
                                if let Some(run) = &mut self.current_run {
                                    run.brake_at = Some(at);
                                }
                            }
                        }
                    }
                    1 => {
                        // the turn rate ramps at the in-place angular
                        // acceleration until the modules run out: the speed
                        // falls under the speed held, or the rate stops
                        // rising. The command then holds, and the robot
                        // settles where the drivetrain shares its modules.
                        let spun = now.t - *settle_since;
                        // faster than the drivetrain turns up, so the robot
                        // and not the ramp sets the angular acceleration read
                        let ramp = TURN_RAMP * self.est.angular_acceleration;
                        let cap = spin.map_or(0.0, f64::abs);
                        let sign = spin.map_or(1.0, f64::signum);
                        let mean_u = self
                            .online
                            .iter()
                            .rev()
                            .take(3)
                            .map(|(_, v, _)| *dir * v)
                            .sum::<f64>()
                            / self.online.len().clamp(1, 3) as f64;
                        if frozen.is_nan() {
                            // a rate that keeps rising to the cap raises it,
                            // unless the configured limits hold it there
                            if *turn >= cap && !self.settings.respect_limits {
                                *spin = spin.map(|s| s * OVERCOMMAND);
                            }
                            let cap = spin.map_or(0.0, f64::abs);
                            *turn = (*turn + ramp * now.dt).min(cap);
                            let flat = spun > self.est.lag_s + 0.15
                                && self
                                    .change_over(0.1)
                                    .is_some_and(|(_, dw)| sign * dw < 0.1 * ramp * 0.1);
                            let slowed = spun > 0.1 && mean_u < 0.95 * *v_ref - 0.03;
                            if flat || slowed || *turn >= cap {
                                *frozen = now.t;
                            }
                        } else {
                            let held = now.t - *frozen;
                            let steady = held > 0.15
                                && self.change_over(0.1).is_some_and(|(dv, dw)| {
                                    dv.abs() < 0.02 && dw.abs() < (0.004 * now.w.abs()).max(0.03)
                                });
                            if steady || held > 0.8 {
                                if let Some(run) = &mut self.current_run {
                                    run.settled = true;
                                }
                                *phase = 2;
                                *settle_since = now.t;
                                let at = self.mark();
                                if let Some(run) = &mut self.current_run {
                                    run.brake_at = Some(at);
                                }
                            }
                        }
                        if *phase == 1 && spun > 3.0 {
                            *phase = 2;
                            *settle_since = now.t;
                            let at = self.mark();
                            if let Some(run) = &mut self.current_run {
                                run.brake_at = Some(at);
                            }
                        }
                    }
                    _ => {
                        let still = u.abs() < 0.03 && now.w.abs() < 0.05;
                        if (still && now.t - *settle_since > 0.1) || now.t - *settle_since > 3.0 {
                            self.close_run();
                            return None;
                        }
                    }
                }
                Some(match *phase {
                    0 => Ask {
                        along: *dir * *speed,
                        across: self.hold_across(now),
                        turn: if spin.is_some() && self.differential() {
                            0.0
                        } else {
                            self.hold_turn(now)
                        },
                    },
                    1 => Ask {
                        along: *dir * *speed,
                        across: 0.0,
                        turn: spin.map_or(0.0, f64::signum) * *turn,
                    },
                    _ => Ask {
                        along: 0.0,
                        across: 0.0,
                        turn: if spin.is_some() {
                            0.0
                        } else {
                            self.hold_turn(now)
                        },
                    },
                })
            }
            Step::Spin {
                dir,
                rate,
                phase,
                since,
                settle_since,
                hold,
            } => {
                if first(since) {
                    *hold = (now.s, now.across);
                    *rate = rate.max(self.est.spin_rate);
                    self.current_run = Some(Run::new(RunKind::Spin, *dir));
                }
                let (along, across) = self.hold_place(now, *hold);
                let elapsed = now.t - *since;
                let settled_run = self.current_run.as_ref().is_some_and(|run| run.settled);
                if *phase == 0 {
                    let w = *dir * now.w;
                    if !settled_run && !self.settings.respect_limits && w >= 0.97 * *rate {
                        // the command, not the robot, set the rate
                        self.est.spin_rate = OVERCOMMAND * OVERCOMMAND * *rate;
                        *phase = 1;
                        if let Some(run) = &mut self.current_run {
                            run.command_limited = true;
                        }
                    } else if settled_run {
                        if now.t - *settle_since >= 0.25 {
                            *phase = 1;
                        }
                    } else if elapsed >= 0.3 {
                        let steady = self.change_over(0.2).is_some_and(|(_, dw)| {
                            dw.abs() < (0.015 * w.abs()).max(0.05) && w > 0.3 * *rate / OVERCOMMAND
                        });
                        if steady {
                            *settle_since = now.t;
                            if let Some(run) = &mut self.current_run {
                                run.settled = true;
                            }
                        } else if elapsed > 4.0 {
                            *phase = 1;
                        }
                    }
                    if *phase == 1 {
                        *settle_since = now.t;
                        let at = self.mark();
                        if let Some(run) = &mut self.current_run {
                            run.brake_at = Some(at);
                        }
                    }
                }
                if *phase == 1 {
                    if (now.w.abs() < 0.05 && now.t - *settle_since > 0.1)
                        || now.t - *settle_since > 3.0
                    {
                        self.close_run();
                        return None;
                    }
                    return Some(Ask {
                        along,
                        across,
                        turn: 0.0,
                    });
                }
                Some(Ask {
                    along,
                    across,
                    turn: *dir * *rate,
                })
            }
            Step::SlowSpin {
                turn_rad,
                rate,
                start,
                w,
                hold,
                since,
                progress,
            } => {
                const RAMP: f64 = 1.0;
                if start.is_nan() {
                    *start = now.heading;
                    *hold = (now.s, now.across);
                    *since = now.t;
                    *progress = (now.heading, now.t);
                }
                let (along, across) = self.hold_place(now, *hold);
                let turned = (now.heading - *start).abs();
                let remaining = *turn_rad - turned;
                if (now.heading - progress.0).abs() > 0.02 {
                    *progress = (now.heading, now.t);
                }
                // the robot held still under a small command (static
                // friction, a deadband): the spin ends where it stands, and
                // the radius is read over the turn it made
                if now.t - progress.1 > 1.0 || now.t - *since > 45.0 {
                    if remaining > STALL_NOTE_RAD {
                        self.spin_stalled = Some(turned);
                    }
                    return None;
                }
                if remaining <= 0.0 {
                    return None;
                }
                if remaining <= *w * *w / (2.0 * RAMP) + *w * self.est.lag_s {
                    *w -= RAMP * now.dt;
                } else {
                    *w = (*w + RAMP * now.dt).min(*rate);
                }
                if *w <= 0.0 {
                    return None;
                }
                Some(Ask {
                    along,
                    across,
                    turn: *w,
                })
            }
        }
    }

    fn skip(&mut self, routine: Routine, note: impl Into<String>) {
        self.result.routines.push(RoutineOutcome {
            routine,
            outcome: "skipped",
            note: note.into(),
        });
        self.routine = None;
    }

    /// Queue `routine`'s steps, or skip it when the robot cannot run it.
    fn begin(&mut self, routine: Routine) {
        self.routine = Some(routine);
        self.runs.clear();
        let e = self.end_s();
        let drives = |me: &Self| me.settings.space_m >= DRIVE_SPACE_M;
        let short = format!("the space is under {:.1} m in a line", 2.0 * DRIVE_SPACE_M);
        let settle = || Step::Settle {
            held_s: 0.0,
            since: f64::NAN,
        };
        let align = || Step::Align {
            held_s: 0.0,
            since: f64::NAN,
        };
        let creep = |to_s: f64| Step::Creep {
            to_s,
            speed: f64::NAN,
            since: f64::NAN,
            progress: (0.0, 0.0),
        };
        let face = || Step::Face {
            held_s: 0.0,
            since: f64::NAN,
            progress: (0.0, 0.0),
            hold: (0.0, 0.0),
        };
        let mut steps = Vec::new();
        match routine {
            Routine::WheelRadius => {
                if self.settings.lever_arm_m <= 0.0 {
                    return self.skip(
                        routine,
                        "the drive's wheel offsets are unknown, so the distance a wheel travels \
                         per turn of the robot is too",
                    );
                }
                if self.settings.wheel_positions_in_meters && self.settings.wheel_radius_m <= 0.0 {
                    return self.skip(
                        routine,
                        "wheel distances in meters need the configured wheel radius to read \
                         them by; give the wheel positions in radians",
                    );
                }
                if self.latest_wheels.is_none() {
                    return self.skip(
                        routine,
                        "no wheel positions were given; give the calibration auto the swerve \
                         module positions or the drive wheels' turns",
                    );
                }
                self.spin_stalled = None;
                steps.extend([
                    settle(),
                    Step::Mark { end: false },
                    Step::SlowSpin {
                        turn_rad: 4.0 * std::f64::consts::PI,
                        rate: 1.0,
                        start: f64::NAN,
                        w: 0.0,
                        hold: (0.0, 0.0),
                        since: f64::NAN,
                        progress: (0.0, 0.0),
                    },
                    settle(),
                    Step::Mark { end: true },
                    face(),
                    settle(),
                ]);
            }
            Routine::Lag => {
                if !drives(self) {
                    return self.skip(routine, short);
                }
                let rate = (0.3
                    * self
                        .est
                        .acceleration
                        .min(self.settings.max_acceleration_mps2))
                .max(0.5);
                let top = (0.6 * self.est.top_speed).min((rate * 1.6 * e).sqrt());
                let ramp = |dir: f64| Step::Ramp {
                    dir,
                    rate,
                    top,
                    phase: 0,
                    since: f64::NAN,
                    v: 0.0,
                };
                steps.extend([
                    settle(),
                    align(),
                    creep(-e),
                    settle(),
                    ramp(1.0),
                    settle(),
                    ramp(-1.0),
                    settle(),
                ]);
                // a swerve steers its wheels to turn its travel, and a weave
                // reads how far that trails. Turning the travel asks the
                // wheels for acceleration across it, no more than the
                // drivetrain is known to reach, which with `respectLimits`
                // is the stated limit. A space or a limit no weave fits
                // leaves the weave out
                if self.settings.drivetrain == DriveKind::Swerve {
                    let known = self
                        .est
                        .acceleration
                        .min(self.settings.max_acceleration_mps2);
                    let accel = if self.settings.respect_limits {
                        known.min(self.settings.limits[1])
                    } else {
                        known
                    };
                    let rate = rate.min(accel);
                    let top = 0.4 * self.est.top_speed;
                    if let Some((speed, period)) = weave_plan(1.6 * e, rate, top, accel) {
                        let weave = |dir: f64| Step::Weave {
                            dir,
                            rate,
                            speed,
                            period,
                            accel,
                            phase: 0,
                            since: f64::NAN,
                            v: 0.0,
                            swing_since: f64::NAN,
                            across: 0.0,
                        };
                        steps.extend([weave(1.0), settle(), weave(-1.0), settle()]);
                    }
                }
            }
            Routine::Translation => {
                if !drives(self) {
                    return self.skip(routine, short);
                }
                let speed = OVERCOMMAND
                    * self
                        .settings
                        .max_velocity_mps
                        .max(self.settings.free_speed_mps)
                        .max(self.est.top_speed);
                steps.extend([settle(), align(), creep(-e), settle()]);
                for k in 0..self.dashes() {
                    let dir = if k % 2 == 0 { 1.0 } else { -1.0 };
                    steps.push(creep(-dir * e));
                    steps.push(settle());
                    steps.push(Step::Dash {
                        dir,
                        speed,
                        spin: None,
                        phase: 0,
                        since: f64::NAN,
                        settle_since: f64::NAN,
                        turn: 0.0,
                        v_ref: 0.0,
                        frozen: f64::NAN,
                    });
                    steps.push(settle());
                }
                steps.push(creep(0.0));
                steps.push(settle());
            }
            Routine::TopSpeed => {
                if !drives(self) {
                    return self.skip(routine, short);
                }
                let speed = OVERCOMMAND
                    * self
                        .settings
                        .max_velocity_mps
                        .max(self.settings.free_speed_mps)
                        .max(self.est.top_speed);
                steps.extend([
                    settle(),
                    align(),
                    creep(-e),
                    settle(),
                    Step::Dash {
                        dir: 1.0,
                        speed,
                        spin: None,
                        phase: 0,
                        since: f64::NAN,
                        settle_since: f64::NAN,
                        turn: 0.0,
                        v_ref: 0.0,
                        frozen: f64::NAN,
                    },
                    settle(),
                    creep(0.0),
                    settle(),
                ]);
            }
            Routine::Rotation => {
                let rate = OVERCOMMAND
                    * self
                        .settings
                        .max_angular_velocity_rad_s
                        .max(self.est.angular_velocity);
                steps.push(settle());
                for dir in [1.0, -1.0, 1.0, -1.0] {
                    steps.push(Step::Spin {
                        dir,
                        rate,
                        phase: 0,
                        since: f64::NAN,
                        settle_since: f64::NAN,
                        hold: (0.0, 0.0),
                    });
                    steps.push(settle());
                }
                steps.push(face());
                steps.push(settle());
            }
            Routine::Turning => {
                if self.differential() {
                    return self.skip(routine, "a differential drive turns only along its path");
                }
                if !drives(self) {
                    return self.skip(routine, short);
                }
                let rate = OVERCOMMAND * self.est.angular_velocity;
                let reach = self.turning_reach();
                let mut speeds: Vec<f64> = Vec::new();
                for fraction in self.settings.turning_fractions.clone() {
                    let speed = (fraction * self.est.top_speed).min(reach);
                    if speeds.iter().all(|s| (s - speed).abs() > 0.1) {
                        speeds.push(speed);
                    }
                }
                if self
                    .settings
                    .turning_fractions
                    .iter()
                    .any(|f| f * self.est.top_speed > reach + 1e-9)
                {
                    self.note(format!(
                        "turning: the space holds a turning drive up to {reach:.2} m/s, so the \
                         faster ones ran at that speed; the turn rate above it follows the line \
                         through the speeds read"
                    ));
                }
                steps.extend([settle(), align(), creep(-e), settle()]);
                let mut dir = 1.0;
                let mut sign = 1.0;
                for speed in speeds {
                    steps.push(creep(-dir * e));
                    steps.push(settle());
                    steps.push(Step::Dash {
                        dir,
                        speed,
                        spin: Some(sign * rate),
                        phase: 0,
                        since: f64::NAN,
                        settle_since: f64::NAN,
                        turn: 0.0,
                        v_ref: 0.0,
                        frozen: f64::NAN,
                    });
                    steps.push(settle());
                    dir = -dir;
                    sign = -sign;
                }
                steps.push(creep(0.0));
                steps.push(settle());
                steps.push(face());
                steps.push(settle());
            }
        }
        steps.push(Step::Finish(routine));
        for step in steps.into_iter().rev() {
            self.steps.push_front(step);
        }
    }

    /// How many drives the translation routine makes: six in a space under
    /// 2 m either way, where each drive reads fewer speeds, else four.
    fn dashes(&self) -> usize {
        if self.settings.space_m < 2.0 {
            6
        } else {
            4
        }
    }

    /// The fastest a turning drive can go and still settle, turn and stop
    /// inside the space (m/s): speeding up at 70% of the acceleration
    /// measured, holding its speed about 1.2 s, then braking as the drives
    /// brake.
    fn turning_reach(&self) -> f64 {
        let length = 2.0 * self.end_s() - STOP_MARGIN_M;
        let a = 0.7 * self.est.acceleration;
        let quadratic = 1.0 / (2.0 * a) + 1.0 / (2.0 * self.est.deceleration);
        let linear = 1.2 + self.est.lag_s + 2.0 * DT_NOMINAL;
        if length <= 0.0 || !quadratic.is_finite() {
            return 0.0;
        }
        (-linear + (linear * linear + 4.0 * quadratic * length).sqrt()) / (2.0 * quadratic)
    }

    /// Read what `routine`'s runs measured into the result and the
    /// estimates the later routines drive by.
    fn finish(&mut self, routine: Routine) {
        let runs = std::mem::take(&mut self.runs);
        let (outcome, note) = match routine {
            Routine::WheelRadius => self.read_wheel_radius(),
            Routine::TopSpeed => self.read_top_speed(&runs),
            Routine::Lag => self.read_lag(&runs),
            Routine::Translation => self.read_translation(&runs),
            Routine::Rotation => self.read_rotation(&runs),
            Routine::Turning => self.read_turning(&runs),
        };
        self.result.routines.push(RoutineOutcome {
            routine,
            outcome,
            note,
        });
        self.result.measured.tidy();
        self.routine = None;
    }

    fn note(&mut self, text: String) {
        self.result.notes.push(text);
    }

    fn capped(&mut self, key: &'static str) {
        if !self.result.capped.contains(&key) {
            self.result.capped.push(key);
        }
    }

    /// Mark `reading` capped where the routines respected the configured
    /// limits and it reads at least `share` of limit `index`.
    fn mark_capped(
        &mut self,
        key: &'static str,
        what: &str,
        unit: &str,
        reading: Option<f64>,
        index: usize,
        share: f64,
    ) {
        let limit = self.settings.limits[index];
        let Some(reading) = reading else { return };
        if self.settings.respect_limits && limit.is_finite() && reading >= share * limit {
            self.capped(key);
            self.note(format!(
                "the {what} {reading:.2} {unit} is at the configured limit {limit:.2} {unit}, \
                 which the routines kept to; the robot may reach more. Run the calibration \
                 without respecting the limits to measure its own"
            ));
        }
    }

    /// The top speed of a drive whose rises the space ended at `fastest`,
    /// and how it was found: where the least-squares line through the
    /// readings `[speed, acceleration]` above half of `fastest` falls to
    /// zero, when it falls and reaches zero above `fastest` within 10% of the
    /// drive model's top speed; else the drive model's top speed. Back EMF
    /// takes the drive's acceleration down along a line to zero at the
    /// speed it settles at, so a line through the falling part runs to the
    /// top speed. None without a model's top speed above `fastest` to fall
    /// back on.
    fn top_speed_estimate(
        &self,
        samples: &[[f64; 2]],
        fastest: f64,
    ) -> Option<(f64, &'static str)> {
        let model = if self.settings.free_speed_mps > 0.0 {
            self.settings
                .free_speed_mps
                .min(self.settings.max_velocity_mps)
        } else {
            self.settings.max_velocity_mps
        };
        let upper: Vec<&[f64; 2]> = samples.iter().filter(|p| p[0] >= 0.5 * fastest).collect();
        let speeds: Vec<f64> = upper.iter().map(|p| p[0]).collect();
        let accels: Vec<f64> = upper.iter().map(|p| p[1]).collect();
        let fit = (upper.len() >= 8)
            .then(|| line_slope(&speeds, &accels))
            .flatten()
            .and_then(|slope| {
                let n = speeds.len() as f64;
                let (vm, am) = (
                    speeds.iter().sum::<f64>() / n,
                    accels.iter().sum::<f64>() / n,
                );
                // a fall of at least 10% of the acceleration across the speeds
                // read tells back EMF from noise on a flat current limit
                let span = speeds.iter().copied().fold(f64::NEG_INFINITY, f64::max)
                    - speeds.iter().copied().fold(f64::INFINITY, f64::min);
                (slope < 0.0 && -slope * span >= 0.1 * am).then(|| vm - am / slope)
            })
            .filter(|zero| *zero > fastest && *zero <= 1.1 * model);
        match fit {
            Some(zero) => Some((zero, "fit")),
            None => (model > fastest).then_some((model, "motorModel")),
        }
    }

    /// A note where `measured` differs from `configured` by more than a
    /// quarter of it.
    fn compare(&mut self, what: &str, unit: &str, measured: f64, configured: f64) {
        if configured > 0.0 && (measured / configured - 1.0).abs() > 0.25 {
            self.note(format!(
                "the measured {what} {measured:.2} {unit} is {:.0}% of the configured \
                 {configured:.2} {unit}. Check the motor, gearing, current limit, wheel friction \
                 and mass Tempo was given, and any speed cap in the drivetrain's own code.",
                100.0 * measured / configured
            ));
        }
    }

    fn read_wheel_radius(&mut self) -> (&'static str, String) {
        let (Some((h0, w0)), Some((h1, w1))) = (&self.wheel_marks[0], &self.wheel_marks[1]) else {
            return ("stopped", "no wheel positions at the start or end".into());
        };
        let turned = (h1 - h0).abs();
        if w0.len() != w1.len() || turned < 3.0 {
            return (
                "stopped",
                "the robot did not turn far enough to read".into(),
            );
        }
        let wheel = w0.iter().zip(w1).map(|(a, b)| (b - a).abs()).sum::<f64>() / w0.len() as f64;
        if wheel <= 0.0 {
            return ("stopped", "the wheel positions did not change".into());
        }
        let radius = turned * self.settings.lever_arm_m / wheel;
        self.result.measured.wheel_radius_m = Some(radius);
        if let Some(stalled) = self.spin_stalled {
            self.note(format!(
                "wheel radius: the spin stopped making progress after {:.0} deg of its 720 deg, \
                 so the radius is read over the {:.0} deg the robot turned",
                stalled.to_degrees(),
                turned.to_degrees()
            ));
        }
        let configured = self.settings.wheel_radius_m;
        if configured > 0.0 && (radius / configured - 1.0).abs() > 0.02 {
            self.note(format!(
                "the measured wheel radius {radius:.4} m differs from the configured \
                 {configured:.4} m by {:.1}%. Set it in the drivetrain's odometry and in Tempo's \
                 config, then run the calibration again: every distance the other routines read \
                 comes through it.",
                100.0 * (radius / configured - 1.0)
            ));
        }
        ("measured", String::new())
    }

    fn read_lag(&mut self, runs: &[Run]) -> (&'static str, String) {
        // a ramp the robot did not follow most of the way has no lag to read
        let followed = |run: &&Run| {
            let ideal: f64 = run
                .samples
                .windows(2)
                .map(|w| w[0].cmd_v * (w[1].t - w[0].t))
                .sum();
            let moved = match (run.samples.first(), run.samples.last()) {
                (Some(a), Some(b)) => b.s - a.s,
                _ => 0.0,
            };
            ideal.abs() > 0.0 && moved / ideal >= 0.5
        };
        let lags: Vec<f64> = runs
            .iter()
            .filter(|run| run.kind == RunKind::Ramp)
            .filter(followed)
            .filter_map(fit_lag)
            .collect();
        if lags.is_empty() {
            return ("stopped", "no ramp to read".into());
        }
        let lag = lags.iter().sum::<f64>() / lags.len() as f64;
        self.result.measured.lag_s = Some(lag);
        self.est.lag_s = lag;
        // a weave reads a lag only where its fit shows the drivetrain
        // steering to what it was sent
        let steering: Vec<f64> = runs
            .iter()
            .filter(|run| run.kind == RunKind::Weave)
            .filter_map(fit_steering_lag)
            .collect();
        if !steering.is_empty() {
            self.result.measured.steering_lag_s =
                Some(steering.iter().sum::<f64>() / steering.len() as f64);
        }
        (
            if lags.len() == 2 {
                "measured"
            } else {
                "partial"
            },
            String::new(),
        )
    }

    fn read_translation(&mut self, runs: &[Run]) -> (&'static str, String) {
        let (mut accels, mut decels, mut tops, mut fastest) = (vec![], vec![], vec![], 0.0_f64);
        let dashes: Vec<&Run> = runs
            .iter()
            .filter(|run| run.kind == RunKind::Dash && !run.command_limited)
            .collect();
        for run in &dashes {
            let reading = read_step(run, false);
            if let Some(a) = reading.rise {
                accels.push(a);
            }
            if let Some(d) = reading.fall {
                decels.push(d);
            }
            if let Some(top) = reading.plateau {
                tops.push(top);
            }
            fastest = fastest.max(reading.peak);
        }
        if accels.is_empty() && decels.is_empty() {
            return ("stopped", "no drive to read".into());
        }
        if fastest < STILL_SHARE * self.settings.max_velocity_mps {
            return (
                "stopped",
                format!(
                    "the robot did not drive: its speed stayed under {fastest:.2} m/s; check \
                     that the drivetrain follows the speeds it is sent"
                ),
            );
        }
        let mean = |xs: &[f64]| (!xs.is_empty()).then(|| xs.iter().sum::<f64>() / xs.len() as f64);
        let reached = !tops.is_empty();
        let mut top = mean(&tops).or((fastest > 0.0).then_some(fastest));
        let mut curve = Vec::new();
        if let Some(seen) = top {
            let samples: Vec<[f64; 2]> = dashes
                .iter()
                .flat_map(|run| rise_samples(run, seen))
                .collect();
            curve = acceleration_curve(&samples, seen, reached);
            if !reached {
                if let Some((estimate, how)) = self.top_speed_estimate(&samples, seen) {
                    if let Some(&[v, a]) = curve.last() {
                        self.result.extrapolated_above_mps = Some(v);
                        // the drive model's fall with speed, scaled to the
                        // acceleration measured at the fastest point
                        if let (Some(model), "motorModel") = (self.settings.drive_model, how) {
                            let base = model.at(v);
                            if base > 0.0 {
                                let mut previous = a;
                                for k in 1..8 {
                                    let speed = v + (estimate - v) * k as f64 / 8.0;
                                    let next = (a / base * model.at(speed)).min(previous);
                                    curve.push([speed, next.max(0.0)]);
                                    previous = next;
                                }
                            }
                        }
                        curve.push([estimate, 0.0]);
                    }
                    // no band to read: nothing above the fastest speed seen
                    // was measured
                    self.result.extrapolated_above_mps.get_or_insert(seen);
                    self.result.top_speed_estimate = Some(how);
                    top = Some(estimate);
                }
            }
        }
        let m = &mut self.result.measured;
        m.max_acceleration_mps2 = curve.first().map(|p| p[1]).or_else(|| mean(&accels));
        m.acceleration = curve;
        m.max_deceleration_mps2 = mean(&decels);
        m.max_velocity_mps = top;
        self.result.top_speed_reached = Some(reached);
        let (v, a, d) = (
            m.max_velocity_mps,
            m.max_acceleration_mps2,
            m.max_deceleration_mps2,
        );
        if let Some(v) = v {
            self.est.top_speed = v;
            if reached {
                self.compare("top speed", "m/s", v, self.settings.max_velocity_mps);
            }
            let free = self.settings.free_speed_mps;
            let cap = self.settings.limits[0];
            if reached && free > 0.0 && v < PLATEAU_SHARE * free && v < 0.97 * cap {
                self.note(format!(
                    "translation: the top speed plateaued at {v:.2} m/s, below the motor's free \
                     speed {free:.2} m/s, while the command asked for more; a drivetrain speed \
                     cap or wheel speed desaturation may be limiting it"
                ));
            }
        }
        if let Some(a) = a {
            self.est.acceleration = a;
            self.compare(
                "acceleration",
                "m/s^2",
                a,
                self.settings.max_acceleration_mps2,
            );
        }
        if let Some(d) = d {
            self.est.deceleration = 0.9 * d;
        }
        let mut note = String::new();
        if !reached {
            note = match (
                self.result.extrapolated_above_mps,
                self.result.top_speed_estimate,
                top,
            ) {
                (Some(above), Some(how), Some(top)) => format!(
                    "the space ended every drive before the speed settled, at up to \
                     {fastest:.2} m/s; the acceleration is measured to {above:.2} m/s and \
                     extrapolated above it to an estimated top speed of {top:.2} m/s ({})",
                    if how == "fit" {
                        "where the acceleration measured falls to zero"
                    } else {
                        "the drive model's, since the acceleration measured had not begun to fall"
                    }
                ),
                _ => format!(
                    "the space ended every drive before the speed settled; {fastest:.2} m/s is \
                     the fastest seen"
                ),
            };
            self.note(format!("translation: {note}"));
        }
        self.mark_capped("maxVelocityMps", "top speed", "m/s", v, 0, 0.97);
        self.mark_capped("maxAccelerationMps2", "acceleration", "m/s^2", a, 1, 0.9);
        self.mark_capped("maxDecelerationMps2", "deceleration", "m/s^2", d, 1, 0.9);
        let outcome = if reached && accels.len() == self.dashes() && decels.len() == self.dashes() {
            "measured"
        } else {
            "partial"
        };
        (outcome, note)
    }

    /// The top speed routine's reading: the speed its drive settled at, or
    /// where the space ended it first, the fastest speed it reached as a lower
    /// bound and the floor it needs.
    fn read_top_speed(&mut self, runs: &[Run]) -> (&'static str, String) {
        let Some(run) = runs
            .iter()
            .find(|run| run.kind == RunKind::Dash && !run.command_limited)
        else {
            return ("stopped", "no drive to read".into());
        };
        let reading = read_step(run, false);
        if reading.peak < STILL_SHARE * self.settings.max_velocity_mps {
            return (
                "stopped",
                format!(
                    "the robot did not drive: its speed stayed under {:.2} m/s; check that the \
                     drivetrain follows the speeds it is sent",
                    reading.peak
                ),
            );
        }
        if let Some(d) = reading.fall {
            self.result.measured.max_deceleration_mps2 = Some(d);
        }
        match reading.plateau {
            Some(top) => {
                self.result.measured.max_velocity_mps = Some(top);
                self.result.top_speed_reached = Some(true);
                self.est.top_speed = top;
                self.compare("top speed", "m/s", top, self.settings.max_velocity_mps);
                let free = self.settings.free_speed_mps;
                let cap = self.settings.limits[0];
                if free > 0.0 && top < PLATEAU_SHARE * free && top < 0.97 * cap {
                    self.note(format!(
                        "top speed: the speed settled at {top:.2} m/s, below the motor's free \
                         speed {free:.2} m/s, while the command asked for more; a drivetrain \
                         speed cap or wheel speed desaturation may be limiting it"
                    ));
                }
                self.mark_capped("maxVelocityMps", "top speed", "m/s", Some(top), 0, 0.97);
                ("measured", String::new())
            }
            None => {
                let floor = self.floor_needed_m();
                self.result.top_speed_reached = Some(false);
                self.result.top_speed_at_least_mps = Some(reading.peak);
                self.result.floor_needed_m = Some(floor);
                let note = format!(
                    "the space ended the drive before its speed settled: the top speed is at \
                     least {:.2} m/s. Measuring it takes about {floor:.1} m of floor in a line; \
                     this run had {:.1} m",
                    reading.peak,
                    2.0 * self.settings.space_m
                );
                self.note(format!("top speed: {note}"));
                ("partial", note)
            }
        }
    }

    /// The floor in a straight line (m) the top speed routine needs by the
    /// drive model: speeding up to 98% of the 12 V wheel speed along the
    /// model's acceleration curve, about 0.6 s at that speed while it
    /// settles, and braking as the drives brake, with the margins at either
    /// end. Without a curve, the acceleration is the model's flat value until
    /// back EMF takes it away linearly over the last quarter of the speed.
    pub fn floor_needed_m(&self) -> f64 {
        let free = if self.settings.free_speed_mps > 0.0 {
            self.settings.free_speed_mps
        } else {
            self.settings.max_velocity_mps
        };
        let flat = self.settings.max_acceleration_mps2;
        let accel = |v: f64| match self.settings.drive_model {
            Some(model) => model.at(v),
            None => flat.min(4.0 * flat * (1.0 - v / free)),
        };
        let target = 0.98 * free;
        let steps = 400;
        let dv = target / steps as f64;
        let mut speeding = 0.0;
        for k in 0..steps {
            let v = (k as f64 + 0.5) * dv;
            let a = accel(v);
            if a <= 0.0 {
                return f64::INFINITY;
            }
            speeding += v * dv / a;
        }
        let path = speeding + 0.6 * target + self.stopping_m(target, DT_NOMINAL);
        path + 2.0 * END_MARGIN_M
    }

    fn read_rotation(&mut self, runs: &[Run]) -> (&'static str, String) {
        let (mut accels, mut decels, mut tops, mut fastest) = (vec![], vec![], vec![], 0.0_f64);
        for run in runs
            .iter()
            .filter(|run| run.kind == RunKind::Spin && !run.command_limited)
        {
            let reading = read_step(run, true);
            accels.extend(reading.rise);
            decels.extend(reading.fall);
            tops.extend(reading.plateau);
            fastest = fastest.max(reading.peak);
        }
        if fastest < STILL_SHARE * self.settings.max_angular_velocity_rad_s {
            return (
                "stopped",
                format!(
                    "the robot did not turn: its turn rate stayed under {fastest:.2} rad/s; check \
                     that the drivetrain follows the turn rates it is sent"
                ),
            );
        }
        if tops.is_empty() && accels.is_empty() {
            return ("stopped", "no spin to read".into());
        }
        let mean = |xs: &[f64]| (!xs.is_empty()).then(|| xs.iter().sum::<f64>() / xs.len() as f64);
        let m = &mut self.result.measured;
        m.max_angular_velocity_rad_s = mean(&tops);
        m.max_angular_acceleration_rad_s2 = mean(&accels);
        self.result.max_angular_deceleration_rad_s2 = mean(&decels);
        let (w, a) = (
            m.max_angular_velocity_rad_s,
            m.max_angular_acceleration_rad_s2,
        );
        if let Some(w) = w {
            self.est.angular_velocity = w;
            self.compare(
                "top turn rate",
                "rad/s",
                w,
                self.settings.max_angular_velocity_rad_s,
            );
        }
        if let Some(a) = a {
            self.est.angular_acceleration = a;
            self.compare(
                "angular acceleration",
                "rad/s^2",
                a,
                self.settings.max_angular_acceleration_rad_s2,
            );
        }
        if let Some(d) = self.result.max_angular_deceleration_rad_s2 {
            self.est.angular_deceleration = d;
        }
        self.mark_capped(
            "maxAngularVelocityRadS",
            "top turn rate",
            "rad/s",
            w,
            2,
            0.97,
        );
        self.mark_capped(
            "maxAngularAccelerationRadS2",
            "angular acceleration",
            "rad/s^2",
            a,
            3,
            0.9,
        );
        let outcome = if tops.len() == 4 && accels.len() == 4 {
            "measured"
        } else {
            "partial"
        };
        (outcome, String::new())
    }

    fn read_turning(&mut self, runs: &[Run]) -> (&'static str, String) {
        let mut points = Vec::new();
        let mut short = Vec::new();
        for run in runs.iter().filter(|run| run.kind == RunKind::TurningDash) {
            match read_turning_dash(run) {
                Ok(point) => points.push(point),
                Err(speed) => short.push(speed),
            }
        }
        points.sort_by(|a, b| a[0].total_cmp(&b[0]));
        self.result.measured.turning = points.clone();
        let [_, _, w_cap, alpha_cap] = self.settings.limits;
        if self.settings.respect_limits
            && points
                .iter()
                .any(|p| p[1] >= 0.97 * w_cap || p[2] >= 0.9 * alpha_cap)
        {
            self.capped("turning");
            self.note(
                "turning: a turn rate or angular acceleration read at the configured limit; the \
                 robot may turn faster while it drives than these points say"
                    .into(),
            );
        }
        let mut note = String::new();
        if !short.is_empty() {
            note = format!(
                "the space ended the drives at {} m/s before their turn rate settled; give the \
                 calibration more space to read them",
                short
                    .iter()
                    .map(|v| format!("{v:.2}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            );
            self.note(format!("turning: {note}"));
        }
        match (points.is_empty(), short.is_empty()) {
            (true, _) => ("stopped", note),
            (false, true) => ("measured", note),
            (false, false) => ("partial", note),
        }
    }

    /// The result with the readings of an earlier saved result
    /// (`tempo.calibration/v1` JSON) kept where this run measured nothing:
    /// what a binding saves, so that routines run one at a time add up. An
    /// earlier result that does not read keeps nothing. The drive's lag and
    /// the steering's are kept or replaced together.
    ///
    /// A top speed measured where a drive settled (`topSpeedReached`) is kept
    /// over one estimated in a short space, whichever run came first, and the
    /// extrapolated part of the acceleration curve (above
    /// `extrapolatedAboveMps`) is stretched to end at it. The routines an
    /// earlier run reported and this one did not run keep their outcomes.
    pub fn merged(&self, previous: &str) -> CalibrationResult {
        let mut out = self.result.clone();
        let Some((whole, earlier)) = serde_json::from_str::<Value>(previous)
            .ok()
            .filter(|v| v["schema"] == RESULT_SCHEMA)
            .and_then(|v| {
                let m = MeasuredLimits::from_value(&v["measured"]).ok()?;
                Some((v, m))
            })
        else {
            return out;
        };
        let earlier_top_measured = whole["topSpeedReached"] == Value::Bool(true);
        let earlier_above = whole["extrapolatedAboveMps"].as_f64();
        let m = &mut out.measured;
        let keep = |now: &mut Option<f64>, then: Option<f64>| {
            if now.is_none() {
                *now = then;
            }
        };
        let now_top_measured = out.top_speed_reached == Some(true);
        keep(&mut m.max_velocity_mps, earlier.max_velocity_mps);
        keep(&mut m.max_acceleration_mps2, earlier.max_acceleration_mps2);
        keep(&mut m.max_deceleration_mps2, earlier.max_deceleration_mps2);
        keep(
            &mut m.max_angular_velocity_rad_s,
            earlier.max_angular_velocity_rad_s,
        );
        keep(
            &mut m.max_angular_acceleration_rad_s2,
            earlier.max_angular_acceleration_rad_s2,
        );
        // the drive's lag and the steering's are one reading of the lag
        // routine. A run that read the drive's replaces the pair, so a
        // steering lag saved before does not stand beside a drive lag read
        // since; a run that read neither keeps both
        if m.lag_s.is_none() && m.steering_lag_s.is_none() {
            m.lag_s = earlier.lag_s;
            m.steering_lag_s = earlier.steering_lag_s;
        }
        keep(&mut m.wheel_radius_m, earlier.wheel_radius_m);
        // an earlier curve belongs with the earlier acceleration it starts at
        if m.acceleration.is_empty() && m.max_acceleration_mps2 == earlier.max_acceleration_mps2 {
            m.acceleration = earlier.acceleration.clone();
            if out.extrapolated_above_mps.is_none() {
                out.extrapolated_above_mps = earlier_above;
            }
        }
        if m.turning.is_empty() {
            m.turning = earlier.turning;
        }
        // a measured top speed over an estimated one
        if !now_top_measured && earlier_top_measured {
            m.max_velocity_mps = earlier.max_velocity_mps;
        }
        if now_top_measured || earlier_top_measured {
            out.top_speed_reached = Some(true);
            out.top_speed_estimate = None;
            out.top_speed_at_least_mps = None;
            out.floor_needed_m = None;
            if let (Some(top), Some(above)) = (m.max_velocity_mps, out.extrapolated_above_mps) {
                stretch_tail(&mut m.acceleration, above, top);
            }
        }
        let ran: Vec<Routine> = out.routines.iter().map(|o| o.routine).collect();
        let mut kept: Vec<RoutineOutcome> = whole["routines"]
            .as_array()
            .map(|list| {
                list.iter()
                    .filter_map(|o| {
                        let routine = Routine::from_name(o["routine"].as_str()?)?;
                        let outcome = match o["outcome"].as_str()? {
                            "measured" => "measured",
                            "partial" => "partial",
                            "skipped" => "skipped",
                            "stopped" => "stopped",
                            _ => return None,
                        };
                        let note = o["note"].as_str().unwrap_or("").to_string();
                        Some(RoutineOutcome {
                            routine,
                            outcome,
                            note,
                        })
                    })
                    .filter(|o| !ran.contains(&o.routine))
                    .collect()
            })
            .unwrap_or_default();
        kept.append(&mut out.routines);
        out.routines = kept;
        out.measured.tidy();
        out
    }

    /// The report the bindings print: what each routine measured, notes, the
    /// `MeasuredConfigs` block and the wheel radius's module line in
    /// `language` (`"java"`, `"python"` or `"cpp"`).
    ///
    /// With `save_to_robot`, the block and the module line hold the result
    /// merged with the file saved before, which is what the binding writes,
    /// and the report says whether the write succeeded once the binding has
    /// recorded it ([`Calibration::saved`]).
    pub fn report(&self, language: &str) -> String {
        let mut out = report(&self.result, &self.status);
        let snake = language != "java";
        let (save, with_measured) = if snake {
            ("save_to_robot()", "with_measured(...)")
        } else {
            ("saveToRobot()", "withMeasured(...)")
        };
        let saved = if language == "cpp" {
            "tempo::MeasuredConfigs::saved()"
        } else {
            "MeasuredConfigs.saved()"
        };
        let (measured, lead) = if self.settings.save_to_robot {
            let merged = self.merged(self.settings.previous.as_deref().unwrap_or(""));
            let file = self
                .settings
                .saved_file
                .as_deref()
                .unwrap_or("the robot's calibration file");
            let lead = match &self.save_outcome {
                Some(Err(why)) => {
                    out.push_str(&format!("  Could not save to {file}: {why}\n"));
                    format!(
                        "  Paste this into {with_measured}. It holds this run's readings and \
                         those\n  saved on this robot before:"
                    )
                }
                outcome => {
                    if outcome.is_some() {
                        out.push_str(&format!("  Saved to {file}\n"));
                    }
                    format!(
                        "  Paste this into {with_measured}, or load the saved file with\n  \
                         {saved}. It holds every reading saved on this robot:"
                    )
                }
            };
            (merged.measured, lead)
        } else {
            (
                self.result.measured.clone(),
                format!(
                    "  Paste this into {with_measured}. It holds this run's readings only;\n  \
                     copy another run's calls into it to keep those, or run with {save} to\n  \
                     merge every run in the robot's calibration file:"
                ),
            )
        };
        let block = config_line(&measured, language);
        let module = module_line(&measured, language);
        if let Some(config) = &block {
            out.push_str(&lead);
            out.push('\n');
            for text in config.lines() {
                out.push_str(&format!("    {text}\n"));
            }
        }
        if let Some(module) = &module {
            out.push_str(module);
            out.push('\n');
        }
        if block.is_none() && module.is_none() {
            out.push_str("  Nothing was measured, so there is no config line.\n");
        }
        out
    }
}

/// The points of `curve` above `above` moved so that its last point, the
/// top speed it falls to zero at, sits at `top`: each speed above `above`
/// scaled by the same share of the way to the top. A curve whose last point
/// is not above `above` is left alone.
fn stretch_tail(curve: &mut [[f64; 2]], above: f64, top: f64) {
    let Some(&[end, _]) = curve.last() else {
        return;
    };
    if end <= above + 1e-9 || top <= above + 1e-9 {
        return;
    }
    let share = (top - above) / (end - above);
    for point in curve.iter_mut().filter(|p| p[0] > above + 1e-9) {
        point[0] = above + (point[0] - above) * share;
    }
}

/// What one step drive or spin read: its rising slope, its top where it
/// settled, the fastest it went and its falling slope, all positive.
struct StepReading {
    rise: Option<f64>,
    plateau: Option<f64>,
    peak: f64,
    fall: Option<f64>,
}

/// The speeds along the axis (`turn` false) or turn rates (`turn` true) of
/// `run`, in its direction: the drivetrain's measured ones where it reported
/// them on every loop, else the position's or heading's least-squares slope
/// over nine loops.
fn rates(run: &Run, turn: bool) -> Vec<f64> {
    let measured: Vec<f64> = run
        .samples
        .iter()
        .map(|s| if turn { s.w } else { s.v })
        .collect();
    let values = if measured.iter().all(|x| x.is_finite()) {
        measured
    } else {
        let t: Vec<f64> = run.samples.iter().map(|s| s.t).collect();
        let x: Vec<f64> = run
            .samples
            .iter()
            .map(|s| if turn { s.heading } else { s.s })
            .collect();
        slopes(&t, &x, 4)
    };
    values.into_iter().map(|x| x * run.dir).collect()
}

/// The least-squares slope of `x` over `t` around each sample, `half`
/// samples either side where the record allows.
fn slopes(t: &[f64], x: &[f64], half: usize) -> Vec<f64> {
    let n = t.len();
    (0..n)
        .map(|i| {
            let h = half.min(i).min(n.saturating_sub(1) - i);
            let (lo, hi) = if h == 0 {
                if n < 2 {
                    return 0.0;
                }
                if i == 0 {
                    (0, 1)
                } else {
                    (i - 1, i)
                }
            } else {
                (i - h, i + h)
            };
            line_slope(&t[lo..=hi], &x[lo..=hi]).unwrap_or(0.0)
        })
        .collect()
}

fn line_slope(t: &[f64], x: &[f64]) -> Option<f64> {
    let n = t.len() as f64;
    if t.len() < 2 {
        return None;
    }
    let tm = t.iter().sum::<f64>() / n;
    let xm = x.iter().sum::<f64>() / n;
    let (mut sxy, mut sxx) = (0.0, 0.0);
    for (a, b) in t.iter().zip(x) {
        sxy += (a - tm) * (b - xm);
        sxx += (a - tm) * (a - tm);
    }
    (sxx > 0.0).then(|| sxy / sxx)
}

/// The slope of `x` between where it first reaches `from` and where it then
/// first reaches `to`, within `range`: rising when `to > from`.
fn band_slope(
    t: &[f64],
    x: &[f64],
    range: std::ops::Range<usize>,
    from: f64,
    to: f64,
) -> Option<f64> {
    let rising = to > from;
    let reached = |v: f64, level: f64| if rising { v >= level } else { v <= level };
    let start = range.clone().find(|&i| reached(x[i], from))?;
    let end = (start..range.end).find(|&i| reached(x[i], to))?;
    if end < start + 3 {
        // a band crossed in under three loops: the slope over the loops
        // either side of it as well
        let lo = start.saturating_sub(1).max(range.start);
        let hi = (end + 1).min(range.end.saturating_sub(1));
        if hi < lo + 2 {
            return None;
        }
        return line_slope(&t[lo..=hi], &x[lo..=hi]);
    }
    line_slope(&t[start..=end], &x[start..=end])
}

/// The mean of `x` over the `window_s` before index `end`.
fn mean_before(t: &[f64], x: &[f64], end: usize, window_s: f64) -> Option<f64> {
    if end == 0 {
        return None;
    }
    let last = t[end - 1];
    let values: Vec<f64> = (0..end)
        .rev()
        .take_while(|&i| last - t[i] <= window_s)
        .map(|i| x[i])
        .collect();
    (!values.is_empty()).then(|| values.iter().sum::<f64>() / values.len() as f64)
}

fn read_step(run: &Run, turn: bool) -> StepReading {
    let t: Vec<f64> = run.samples.iter().map(|s| s.t).collect();
    let x = rates(run, turn);
    let n = x.len();
    let brake = run.brake_at.unwrap_or(n).min(n);
    let peak = x[..brake].iter().copied().fold(0.0, f64::max);
    let plateau = if run.settled {
        mean_before(&t, &x, brake, 0.25)
    } else {
        None
    };
    let top = plateau.unwrap_or(peak);
    let rise = band_slope(&t, &x, 0..brake, 0.1 * top, 0.6 * top).filter(|a| *a > 0.0);
    let fall = if brake < n {
        let start_speed = mean_before(&t, &x, brake + 1, 0.06).unwrap_or(x[brake]);
        band_slope(&t, &x, brake..n, 0.9 * start_speed, 0.15 * start_speed)
            .map(|d| -d)
            .filter(|d| *d > 0.0)
    } else {
        None
    };
    StepReading {
        rise,
        plateau,
        peak,
        fall,
    }
}

/// The speed bands the translation routine reads the acceleration in, as
/// fractions of the top speed: narrower toward the top, where the
/// acceleration falls fastest.
const ACCELERATION_BANDS: [f64; 13] = [
    0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.85, 0.9, 0.94, 0.97, 0.99,
];
/// The speed bands of drives the space ended before they settled, as
/// fractions of the fastest speed seen.
const UNSETTLED_BANDS: [f64; 10] = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0];
/// The fewest readings a band takes to give a point.
const BAND_READINGS: usize = 3;

/// `[speed, acceleration]` along a drive's rise, from its launch to its
/// brake: the least-squares slope of the speed ([`rates`]) over five loops,
/// and the speed's mean over them. A reading's loops, and with speeds from
/// the pose the loops each speed spans, start after the loop where the speed
/// first passes 5% of the top, while the drivetrain is still building
/// torque, and end before the braking.
fn rise_samples(run: &Run, top: f64) -> Vec<[f64; 2]> {
    const HALF: usize = 2;
    let t: Vec<f64> = run.samples.iter().map(|s| s.t).collect();
    let n = t.len();
    let brake = run.brake_at.unwrap_or(n).min(n);
    let v = rates(run, false);
    let reach = if run.samples.iter().all(|s| s.v.is_finite()) {
        0
    } else {
        4
    };
    let Some(launch) = (0..brake).find(|&i| v[i] >= 0.05 * top) else {
        return Vec::new();
    };
    let (first, end) = (launch + reach, brake.saturating_sub(reach));
    (first + HALF + 1..end.saturating_sub(HALF))
        .filter_map(|i| {
            let (lo, hi) = (i - HALF, i + HALF);
            let a = line_slope(&t[lo..=hi], &v[lo..=hi])?;
            let speed = v[lo..=hi].iter().sum::<f64>() / (hi - lo + 1) as f64;
            (speed.is_finite() && a.is_finite()).then_some([speed, a])
        })
        .collect()
}

/// The acceleration curve through `samples`, `[speed, acceleration]`,
/// slowest first: in each speed band of [`ACCELERATION_BANDS`] with enough
/// readings, the median speed and the median acceleration, then pooled
/// where a faster band reads more than a slower one (least squares under the
/// acceleration not rising with speed, each band weighted by its readings),
/// since the stator limit, the supply limit and back EMF all take
/// acceleration away as the speed rises. Where the drives settled at `top`,
/// the curve ends there at zero. Empty without a band to read.
///
/// A slope over five loops is the mean acceleration across them, so where
/// the acceleration bends sharply with speed the curve reads a little under
/// the drive on either side of the bend.
fn acceleration_curve(samples: &[[f64; 2]], top: f64, settled: bool) -> Vec<[f64; 2]> {
    let median = |mut xs: Vec<f64>| {
        xs.sort_by(f64::total_cmp);
        let n = xs.len();
        if n % 2 == 1 {
            xs[n / 2]
        } else {
            0.5 * (xs[n / 2 - 1] + xs[n / 2])
        }
    };
    // a drive that never settled has no fall to its top to read finely: even
    // bands up to the fastest speed seen
    let edges: &[f64] = if settled {
        &ACCELERATION_BANDS
    } else {
        &UNSETTLED_BANDS
    };
    // (speed, acceleration, readings) per band, slowest first
    let mut bands: Vec<(f64, f64, f64)> = edges
        .windows(2)
        .filter_map(|edge| {
            let (lo, hi) = (edge[0] * top, edge[1] * top);
            let inside: Vec<[f64; 2]> = samples
                .iter()
                .copied()
                .filter(|p| p[0] >= lo && p[0] < hi)
                .collect();
            (inside.len() >= BAND_READINGS).then(|| {
                (
                    median(inside.iter().map(|p| p[0]).collect()),
                    median(inside.iter().map(|p| p[1]).collect()),
                    inside.len() as f64,
                )
            })
        })
        .collect();
    // pool adjacent violators: blocks of bands share their weighted mean
    let mut blocks: Vec<(f64, f64, usize)> = Vec::new();
    for &(_, a, weight) in &bands {
        blocks.push((a, weight, 1));
        while blocks.len() > 1 {
            let (a1, w1, c1) = blocks[blocks.len() - 1];
            let (a0, w0, c0) = blocks[blocks.len() - 2];
            if a1 <= a0 {
                break;
            }
            blocks.pop();
            let last = blocks.len() - 1;
            blocks[last] = ((a0 * w0 + a1 * w1) / (w0 + w1), w0 + w1, c0 + c1);
        }
    }
    let mut i = 0;
    for (a, _, count) in blocks {
        for band in &mut bands[i..i + count] {
            band.1 = a;
        }
        i += count;
    }
    let mut curve: Vec<[f64; 2]> = bands
        .into_iter()
        .filter(|band| band.1 > 0.0)
        .map(|(v, a, _)| [v, a])
        .collect();
    if settled && curve.last().is_some_and(|p| p[0] < top) {
        curve.push([top, 0.0]);
    }
    curve
}

/// The turning headroom point a turning drive read, `[speed, rate,
/// acceleration]`, or the speed it drove at where its turn rate never
/// settled.
fn read_turning_dash(run: &Run) -> Result<[f64; 3], f64> {
    let t: Vec<f64> = run.samples.iter().map(|s| s.t).collect();
    let speeds = rates(run, false);
    let n = speeds.len();
    let brake = run.brake_at.unwrap_or(n).min(n);
    let spin_at = run.spin_at.unwrap_or(brake).min(brake);
    let sign = if run.samples[spin_at..brake]
        .iter()
        .map(|s| s.cmd_w)
        .sum::<f64>()
        < 0.0
    {
        -1.0
    } else {
        1.0
    };
    let turn: Vec<f64> = rates(run, true)
        .into_iter()
        .map(|w| w * run.dir * sign)
        .collect();
    let speed_seen = mean_before(&t, &speeds, brake, 0.06).unwrap_or(0.0).abs();
    if !run.settled || spin_at >= brake {
        return Err(speed_seen);
    }
    let rate = mean_before(&t, &turn, brake, 0.06).ok_or(speed_seen)?;
    let acceleration = band_slope(&t, &turn, spin_at..brake, 0.1 * rate, 0.6 * rate)
        .filter(|a| *a > 0.0)
        .ok_or(speed_seen)?;
    Ok([speed_seen, rate.max(0.0), acceleration])
}

/// The lag of a ramp: the delay `L` for which the positions the commands
/// give, delayed by `L`, fit the measured ones best (least squares over an
/// offset and a steady shortfall of speed, [`lag_costs`]), searched over 0
/// to 0.3 s in 0.5 ms and refined by a parabola.
fn fit_lag(run: &Run) -> Option<f64> {
    if run.samples.len() < 10 {
        return None;
    }
    let mut costs = run.lag_costs.clone();
    lag_costs(&run.samples, &mut costs, LAG_STEPS + 1);
    least_cost(&costs).map(|(_, lag)| lag.max(0.0))
}

/// The delay of the grid whose cost is least, and that delay (s) refined by
/// a parabola through the costs beside it.
fn least_cost(costs: &[f64]) -> Option<(usize, f64)> {
    let step = LAG_STEP_S;
    let best = costs
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.total_cmp(b.1))
        .map(|(i, _)| i)?;
    let mut lag = best as f64 * step;
    if best > 0 && best < costs.len() - 1 {
        let (a, b, c) = (costs[best - 1], costs[best], costs[best + 1]);
        let curve = a - 2.0 * b + c;
        if curve > 0.0 {
            lag += 0.5 * step * (a - c) / curve;
        }
    }
    Some((best, lag))
}

/// The steering lag a weave read: [`fit_lag`] of its path across the line,
/// where the samples show the drivetrain steering to its commands. A best
/// delay at the longest of those searched is not one the fit found. At the
/// best delay the commands must explain [`WEAVE_EXPLAINED`] of the motion
/// measured across the line and the robot must have made [`WEAVE_GAIN`] of
/// the motion commanded ([`weave_response`]). A steering that follows with
/// no lag passes both at a delay of zero, and its lag is zero: a known
/// value the direction leads by, where a weave that reads nothing leaves
/// the direction to lead by the drive's lag. On CTRE's simulated swerve
/// (2026-11-14, 120 runs an auto), in the runs where its direction of
/// travel trailed the module targets by under 10 ms, a calibrated steering
/// lag of zero ran an L 5.8 cm off its line and a half turn 11.1 cm,
/// against 13.4 and 15.3 cm with the direction led by the drive's lag. Pose noise of 5 mm either
/// side adds up to 0.9 m of steps over three swings that command 0.57 m,
/// so the distance the pose covered says nothing: on a drivetrain that
/// drives straight on whatever it is sent across its line, that noise is
/// explained by no command and the weave reads no lag.
fn fit_steering_lag(run: &Run) -> Option<f64> {
    if run.samples.len() < 10 {
        return None;
    }
    let mut costs = run.lag_costs.clone();
    lag_costs(&run.samples, &mut costs, LAG_STEPS + 1);
    let (best, lag) = least_cost(&costs)?;
    if best + 1 >= costs.len() {
        return None;
    }
    let (gain, explained) = weave_response(&run.samples, best as f64 * LAG_STEP_S)?;
    (gain >= WEAVE_GAIN && explained >= WEAVE_EXPLAINED).then_some(lag.max(0.0))
}

/// How a weave's measured path across its line answers the path its
/// commands give `lag` earlier: the share of the commanded motion the robot
/// made (the least-squares gain of the measured path on the commanded one)
/// and the share of the measured motion the commands explain (their
/// correlation, squared), with an offset and a line in time taken out of
/// both paths as [`lag_costs`] takes them out. `None` where the commands
/// moved the robot under 5 cm across the line or either path is flat.
fn weave_response(samples: &[Sample], lag: f64) -> Option<(f64, f64)> {
    let t0 = samples[0].t;
    let mut ideal = Vec::with_capacity(samples.len());
    let (mut s, mut told) = (0.0, 0.0);
    for (i, sample) in samples.iter().enumerate() {
        ideal.push(s);
        if let Some(next) = samples.get(i + 1) {
            let step = sample.cmd_v * (next.t - sample.t);
            s += step;
            told += step.abs();
        }
    }
    if told <= 0.05 {
        return None;
    }
    let mut commanded = Vec::with_capacity(samples.len());
    let mut i = 0;
    for sample in samples {
        let time = sample.t - lag;
        commanded.push(if time <= t0 {
            0.0
        } else {
            while i + 1 < samples.len() && samples[i + 1].t <= time {
                i += 1;
            }
            ideal[i] + samples[i].cmd_v * (time - samples[i].t)
        });
    }
    let count = samples.len() as f64;
    let mean_t = samples.iter().map(|sample| sample.t).sum::<f64>() / count;
    let spread_t: f64 = samples
        .iter()
        .map(|sample| (sample.t - mean_t) * (sample.t - mean_t))
        .sum();
    let level = |path: &[f64]| -> Vec<f64> {
        let mean = path.iter().sum::<f64>() / count;
        let slope = if spread_t > 0.0 {
            path.iter()
                .zip(samples)
                .map(|(x, sample)| (x - mean) * (sample.t - mean_t))
                .sum::<f64>()
                / spread_t
        } else {
            0.0
        };
        path.iter()
            .zip(samples)
            .map(|(x, sample)| x - mean - slope * (sample.t - mean_t))
            .collect()
    };
    let measured: Vec<f64> = samples.iter().map(|sample| sample.s).collect();
    let (commanded, measured) = (level(&commanded), level(&measured));
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let (told2, moved2, both) = (
        dot(&commanded, &commanded),
        dot(&measured, &measured),
        dot(&commanded, &measured),
    );
    (told2 > 0.0 && moved2 > 0.0).then(|| (both / told2, both * both / (told2 * moved2)))
}

/// The speed (m/s) and the time one swing takes (s) of a weave in `room` m
/// of line, or `None` where no weave that reads a lag fits. It speeds up
/// and slows at `rate` over `speed^2 / rate` and makes two swings over
/// `2 speed period`. Its travel turns at up to `WEAVE_SWING 2 pi / period`,
/// which asks the wheels for `speed` times that across the line, no more
/// than `accel`: where a swing of [`WEAVE_PERIOD_S`] asks more, the swing
/// takes as long as `accel` needs at the speed that still fits two. It
/// drives no faster than `top`, swings no farther than [`WEAVE_ACROSS_M`]
/// to a side, and is left out under [`WEAVE_LEAST_MPS`].
fn weave_plan(room: f64, rate: f64, top: f64, accel: f64) -> Option<(f64, f64)> {
    if !(room > 0.0 && rate > 0.0 && top > 0.0 && accel > 0.0) {
        return None;
    }
    let turn = WEAVE_SWING * std::f64::consts::TAU;
    let mut period = WEAVE_PERIOD_S;
    let mut speed =
        (0.5 * rate * ((4.0 * period * period + 4.0 * room / rate).sqrt() - 2.0 * period)).min(top);
    if speed * turn / period > accel {
        speed = (room / (1.0 / rate + 2.0 * turn / accel)).sqrt().min(top);
        period = (speed * turn / accel).max(WEAVE_PERIOD_S);
    }
    let across = WEAVE_SWING * speed * period / std::f64::consts::PI;
    if across > WEAVE_ACROSS_M {
        speed *= WEAVE_ACROSS_M / across;
    }
    (speed.is_finite() && period.is_finite() && speed > WEAVE_LEAST_MPS).then_some((speed, period))
}

/// Extend `costs`, the ramp's lag fit costs from the zero delay up, to the
/// first `end` delays of the grid. The cost of a delay is the spread of the
/// measured positions about where the commands alone put the robot that
/// much earlier, each command holding from its loop to the next, less the
/// part of that spread a line in time accounts for. A drive that runs a
/// steady amount slower than it is told (static friction no feedforward
/// covers, a velocity gain set low) falls behind by that amount times the
/// time driven, which is not a delay: fitted as one, 0.076 m/s short on a
/// 42 ms drive read 52 to 56 ms, and 0.3 m/s short read 108 ms. With the
/// line taken out both read 41 to 43 ms.
fn lag_costs(samples: &[Sample], costs: &mut Vec<f64>, end: usize) {
    if costs.len() >= end {
        return;
    }
    let t0 = samples[0].t;
    let mean_t = samples.iter().map(|sample| sample.t).sum::<f64>() / samples.len() as f64;
    let spread_t: f64 = samples
        .iter()
        .map(|sample| (sample.t - mean_t) * (sample.t - mean_t))
        .sum();
    let mut ideal = Vec::with_capacity(samples.len());
    let mut s = 0.0;
    for (i, sample) in samples.iter().enumerate() {
        ideal.push(s);
        if let Some(next) = samples.get(i + 1) {
            s += sample.cmd_v * (next.t - sample.t);
        }
    }
    let mut residuals = Vec::with_capacity(samples.len());
    while costs.len() < end {
        let lag = costs.len() as f64 * LAG_STEP_S;
        residuals.clear();
        // the latest sample at or before each delayed time; the times rise
        // with the samples, so it only moves forward
        let mut i = 0;
        for sample in samples {
            let time = sample.t - lag;
            let position = if time <= t0 {
                0.0
            } else {
                while i + 1 < samples.len() && samples[i + 1].t <= time {
                    i += 1;
                }
                ideal[i] + samples[i].cmd_v * (time - samples[i].t)
            };
            residuals.push(sample.s - position);
        }
        let offset = residuals.iter().sum::<f64>() / residuals.len() as f64;
        let spread: f64 = residuals.iter().map(|r| (r - offset) * (r - offset)).sum();
        let along: f64 = residuals
            .iter()
            .zip(samples)
            .map(|(r, sample)| (r - offset) * (sample.t - mean_t))
            .sum();
        costs.push(if spread_t > 0.0 {
            (spread - along * along / spread_t).max(0.0)
        } else {
            spread
        });
    }
}

/// The report's line that sets a measured wheel radius on the module in
/// `language`, None without one.
fn module_line(measured: &MeasuredLimits, language: &str) -> Option<String> {
    let method = match language {
        "python" | "cpp" => "wheel_radius",
        _ => "wheelRadius",
    };
    measured
        .wheel_radius_m
        .map(|r| format!("  Set this on the module: .{method}({r:.5})"))
}

/// The `MeasuredConfigs` block that loads `measured` in `language`. None when
/// it holds no reading the block carries: the wheel radius is a module
/// setting with its own line in the report.
pub fn config_line(measured: &MeasuredLimits, language: &str) -> Option<String> {
    let carried = MeasuredLimits {
        wheel_radius_m: None,
        ..measured.clone()
    };
    if carried.is_empty() {
        return None;
    }
    let (head, snake) = match language {
        "python" => ("MeasuredConfigs()", true),
        "cpp" => ("tempo::MeasuredConfigs{}", true),
        _ => ("new MeasuredConfigs()", false),
    };
    let name =
        |camel: &'static str, snake_name: &'static str| if snake { snake_name } else { camel };
    let mut out = String::from(head);
    let mut call = |method: &str, args: String| {
        out.push_str("\n    .");
        out.push_str(method);
        out.push('(');
        out.push_str(&args);
        out.push(')');
    };
    if let Some(v) = measured.max_velocity_mps {
        call(name("maxVelocity", "max_velocity"), format!("{v:.3}"));
    }
    if let Some(a) = measured.max_acceleration_mps2 {
        call(
            name("maxAcceleration", "max_acceleration"),
            format!("{a:.3}"),
        );
    }
    for [v, a] in &measured.acceleration {
        call(
            name("accelerationAt", "acceleration_at"),
            format!("{v:.3}, {a:.3}"),
        );
    }
    if let Some(d) = measured.max_deceleration_mps2 {
        call(
            name("maxDeceleration", "max_deceleration"),
            format!("{d:.3}"),
        );
    }
    if let Some(w) = measured.max_angular_velocity_rad_s {
        call(
            name("maxAngularVelocity", "max_angular_velocity"),
            format!("{w:.3}"),
        );
    }
    if let Some(a) = measured.max_angular_acceleration_rad_s2 {
        call(
            name("maxAngularAcceleration", "max_angular_acceleration"),
            format!("{a:.3}"),
        );
    }
    if let Some(lag) = measured.lag_s {
        call("lag", format!("{lag:.4}"));
    }
    if let Some(lag) = measured.steering_lag_s {
        call(name("steeringLag", "steering_lag"), format!("{lag:.4}"));
    }
    for [v, w, a] in &measured.turning {
        call(
            name("turningAt", "turning_at"),
            format!("{v:.3}, {w:.3}, {a:.3}"),
        );
    }
    Some(out)
}

/// The printed report of `result`, without the config line
/// ([`Calibration::report`] adds it).
pub fn report(result: &CalibrationResult, status: &Status) -> String {
    let mut out = String::new();
    let mut line = |text: String| {
        out.push_str(&text);
        out.push('\n');
    };
    line(match status {
        Status::Running => "[Tempo] Calibration running.".into(),
        Status::Finished => "[Tempo] Calibration finished.".into(),
        Status::Stopped(why) => format!("[Tempo] Calibration stopped: {why}."),
    });
    let m = &result.measured;
    let c = &result.configured;
    let fmt = |x: Option<f64>, digits: usize, unit: &str| {
        x.map_or("not measured".to_string(), |x| {
            format!("{x:.digits$} {unit}")
        })
    };
    for outcome in &result.routines {
        let title = outcome.routine.title();
        let body = match outcome.routine {
            Routine::TopSpeed => match (m.max_velocity_mps, result.top_speed_at_least_mps) {
                (_, Some(least)) => format!(
                    "at least {least:.2} m/s{}",
                    result
                        .floor_needed_m
                        .map_or(String::new(), |f| format!(", measuring it needs about {f:.1} m"))
                ),
                (Some(v), None) => format!("{v:.2} m/s (configured {:.2} m/s)", c.max_velocity_mps),
                _ => "not measured".into(),
            },
            Routine::WheelRadius => format!(
                "{}{}",
                fmt(m.wheel_radius_m, 4, "m"),
                c.wheel_radius_m
                    .map_or(String::new(), |r| format!(" (configured {r:.4} m)"))
            ),
            Routine::Lag => match m.steering_lag_s {
                Some(steering) => format!("{}, steering {steering:.3} s", fmt(m.lag_s, 3, "s")),
                None => fmt(m.lag_s, 3, "s"),
            },
            Routine::Translation => format!(
                "top speed {}{}, acceleration {}, deceleration {} (configured {:.2} m/s, {:.2} m/s^2)",
                fmt(m.max_velocity_mps, 2, "m/s"),
                match (result.top_speed_reached, result.top_speed_estimate) {
                    (Some(false), Some(_)) => " (estimated)",
                    (Some(false), None) => " or more",
                    _ => "",
                },
                fmt(m.max_acceleration_mps2, 2, "m/s^2"),
                fmt(m.max_deceleration_mps2, 2, "m/s^2"),
                c.max_velocity_mps,
                c.max_acceleration_mps2
            ),
            Routine::Rotation => format!(
                "top turn rate {}, angular acceleration {} (configured {:.2} rad/s, {:.2} rad/s^2)",
                fmt(m.max_angular_velocity_rad_s, 2, "rad/s"),
                fmt(m.max_angular_acceleration_rad_s2, 2, "rad/s^2"),
                c.max_angular_velocity_rad_s,
                c.max_angular_acceleration_rad_s2
            ),
            Routine::Turning => {
                if m.turning.is_empty() {
                    "not measured".into()
                } else {
                    m.turning
                        .iter()
                        .map(|[v, w, a]| format!("{w:.2} rad/s and {a:.2} rad/s^2 at {v:.2} m/s"))
                        .collect::<Vec<_>>()
                        .join("; ")
                }
            }
        };
        let tail = match outcome.outcome {
            "measured" => String::new(),
            other => format!(
                " [{other}{}]",
                if outcome.note.is_empty() {
                    String::new()
                } else {
                    format!(": {}", outcome.note)
                }
            ),
        };
        line(format!("  {title}: {body}{tail}"));
        if outcome.routine == Routine::Translation && !m.acceleration.is_empty() {
            let above = result.extrapolated_above_mps.unwrap_or(f64::INFINITY);
            line(format!(
                "    Acceleration by speed: {}",
                m.acceleration
                    .iter()
                    .map(|[v, a]| format!(
                        "{a:.2} m/s^2 at {v:.2} m/s{}",
                        if *v > above + 1e-9 {
                            " (extrapolated)"
                        } else {
                            ""
                        }
                    ))
                    .collect::<Vec<_>>()
                    .join("; ")
            ));
        }
    }
    if !result.capped.is_empty() {
        line(format!(
            "  At a configured limit the routines kept to: {}",
            result.capped.join(", ")
        ));
    }
    for note in &result.notes {
        line(format!("  Note: {note}"));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The lag fit as one pass over the grid with a search per sample: what
    /// [`fit_lag`] must read to the bit, however much of the grid it found
    /// done.
    fn fit_lag_in_one_pass(run: &Run) -> Option<f64> {
        let samples = &run.samples;
        if samples.len() < 10 {
            return None;
        }
        let t0 = samples[0].t;
        let mut ideal = Vec::with_capacity(samples.len());
        let mut s = 0.0;
        for (i, sample) in samples.iter().enumerate() {
            ideal.push(s);
            if let Some(next) = samples.get(i + 1) {
                s += sample.cmd_v * (next.t - sample.t);
            }
        }
        let position_at = |time: f64| -> f64 {
            if time <= t0 {
                return 0.0;
            }
            let i = samples.partition_point(|sample| sample.t <= time) - 1;
            ideal[i] + samples[i].cmd_v * (time - samples[i].t)
        };
        let mean_t = samples.iter().map(|sample| sample.t).sum::<f64>() / samples.len() as f64;
        let spread_t: f64 = samples
            .iter()
            .map(|sample| (sample.t - mean_t) * (sample.t - mean_t))
            .sum();
        let cost = |lag: f64| -> f64 {
            let residuals: Vec<f64> = samples
                .iter()
                .map(|sample| sample.s - position_at(sample.t - lag))
                .collect();
            let offset = residuals.iter().sum::<f64>() / residuals.len() as f64;
            let spread: f64 = residuals.iter().map(|r| (r - offset) * (r - offset)).sum();
            let along: f64 = residuals
                .iter()
                .zip(samples)
                .map(|(r, sample)| (r - offset) * (sample.t - mean_t))
                .sum();
            (spread - along * along / spread_t).max(0.0)
        };
        let step = 0.0005;
        let costs: Vec<f64> = (0..=600).map(|i| cost(i as f64 * step)).collect();
        let best = costs
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i)?;
        let mut lag = best as f64 * step;
        if best > 0 && best < costs.len() - 1 {
            let (a, b, c) = (costs[best - 1], costs[best], costs[best + 1]);
            let curve = a - 2.0 * b + c;
            if curve > 0.0 {
                lag += 0.5 * step * (a - c) / curve;
            }
        }
        Some(lag.max(0.0))
    }

    /// A ramp out and back at uneven loop times, followed `lag_s` late.
    fn ramp(lag_s: f64) -> Run {
        ramp_short_of(lag_s, 0.0)
    }

    /// [`ramp`] by a drive that runs `short_mps` slower than it is told.
    fn ramp_short_of(lag_s: f64, short_mps: f64) -> Run {
        let mut run = Run::new(RunKind::Ramp, 1.0);
        let (mut t, mut s, mut v) = (3.0, 0.0, 0.0);
        let told = |t: f64| (2.0 * (t - 3.0)).min(2.0 * (8.0 - t)).max(0.0);
        let command = |t: f64| (told(t) - short_mps).max(0.0);
        for i in 0..250 {
            let dt = 0.02 + 0.003 * ((i * 7 % 11) as f64 - 5.0) / 5.0;
            run.samples.push(Sample {
                t,
                s,
                heading: 0.0,
                v,
                w: 0.0,
                cmd_v: told(t),
                cmd_w: 0.0,
            });
            v = command(t + dt - lag_s);
            s += v * dt;
            t += dt;
        }
        run
    }

    #[test]
    fn a_drive_that_runs_short_of_its_command_reads_its_lag() {
        for lag_s in [0.0, 0.04, 0.08] {
            let exact = fit_lag(&ramp(lag_s)).unwrap();
            for short_mps in [0.08, 0.3] {
                let read = fit_lag(&ramp_short_of(lag_s, short_mps)).unwrap();
                assert!(
                    (read - exact).abs() < 0.004,
                    "lag {lag_s} at {short_mps} m/s short reads {read}, {exact} without"
                );
            }
        }
    }

    #[test]
    fn the_lag_fit_reads_the_same_lag_however_much_of_it_ran_ahead() {
        for lag_s in [0.0, 0.012, 0.037, 0.11] {
            let mut run = ramp(lag_s);
            let whole = fit_lag_in_one_pass(&run).unwrap();
            for done in [0, 1, LAG_COSTS_PER_LOOP, 300, LAG_STEPS, LAG_STEPS + 1] {
                run.lag_costs.clear();
                lag_costs(&run.samples, &mut run.lag_costs, done);
                assert_eq!(run.lag_costs.len(), done);
                assert_eq!(
                    fit_lag(&run).unwrap().to_bits(),
                    whole.to_bits(),
                    "lag {lag_s} with {done} costs ahead"
                );
            }
        }
    }
}
