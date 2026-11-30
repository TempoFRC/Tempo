//! Calibration against a simulated swerve drive whose limits differ from its
//! configuration: the routines recover the plant's own limits.
#![allow(clippy::disallowed_methods)]

use std::collections::VecDeque;
use tempo_core::calibration::{
    config_line, Calibration, CalibrationSettings, MeasuredLimits, Routine, Status,
};
use tempo_core::field::Pose2d;
use tempo_core::follower::ChassisSpeeds;

/// A swerve drive: commands act after a transport lag, a velocity loop of
/// gain `kp` drives toward them, the current limit caps the acceleration at
/// `accel` (`decel` braking, `alpha` turning) until back EMF takes over
/// above 75% of the module speed, and the modules share `module_speed`
/// between driving and turning (`|v| + |w| r`), desaturated as WPILib's
/// `desaturateWheelSpeeds` does. With `motors`, the drive's acceleration
/// comes from its motors instead ([`Motors`]).
struct Plant {
    motors: Option<Motors>,
    module_speed: f64,
    radius: f64,
    accel: f64,
    decel: f64,
    alpha: f64,
    alpha_decel: f64,
    kp: f64,
    lag_s: f64,
    wheel_radius: f64,
    noise_xy: f64,
    noise_heading: f64,
    noise_speed: f64,
    report_speeds: bool,
    /// a turn or speed command under these is not acted on (rad/s, m/s)
    deadband_w: f64,
    deadband_v: f64,
    /// the turn rate a robot at rest needs commanded to break away (rad/s)
    breakaway_w: f64,
    /// a drivetrain-side cap on the speed commanded (m/s)
    speed_cap: f64,
    /// a drivetrain that ignores every command
    stuck: bool,
    // state
    x: f64,
    y: f64,
    heading: f64,
    vx: f64,
    vy: f64,
    w: f64,
    wheels: [f64; 4],
    queue: VecDeque<(f64, ChassisSpeeds)>,
    applied: ChassisSpeeds,
    t: f64,
    rng: u64,
}

/// Four drive motors under a stator and a supply current limit: Team 180's
/// 2026 swerve (Kraken X60 FOC, 7.03:1, 3.98 in wheels, 68 kg, 120 A stator)
/// at a 50 A supply limit. Each motor's stator current is the least of the
/// stator limit, what the 12 V left over back EMF drives through its
/// resistance, and the current `I` whose supply draw `I (I R + e) / 12`
/// stays within the supply limit. The acceleration is the wheel force over
/// the mass, within grip (COF 1.5): 14.7 m/s^2 up to 34% of the top speed,
/// then falling as the supply limit takes over (8.85 m/s^2 at 75%), and to
/// zero at the free speed.
struct Motors {
    supply_a: f64,
}

impl Motors {
    const STALL_TORQUE: f64 = 9.37;
    const STALL_CURRENT: f64 = 483.0;
    const FREE_CURRENT: f64 = 2.0;
    const FREE_SPEED: f64 = 5800.0 * std::f64::consts::PI / 30.0;
    const GEARING: f64 = 7.03125;
    const WHEEL_RADIUS: f64 = 0.050546;
    const MASS: f64 = 68.0;
    const STATOR_A: f64 = 120.0;
    const GRIP: f64 = 1.5 * 9.81;

    fn top_speed() -> f64 {
        Self::FREE_SPEED / Self::GEARING * Self::WHEEL_RADIUS
    }

    /// The acceleration the motors give at wheel speed `v`.
    fn accel(&self, v: f64) -> f64 {
        let r = 12.0 / Self::STALL_CURRENT;
        let emf = 12.0 * (v.abs() / Self::top_speed()).min(1.0);
        let supply = (-emf + (emf * emf + 4.0 * r * 12.0 * self.supply_a).sqrt()) / (2.0 * r);
        let current = Self::STATOR_A.min((12.0 - emf) / r).min(supply);
        let torque = Self::STALL_TORQUE / (Self::STALL_CURRENT - Self::FREE_CURRENT)
            * (current - Self::FREE_CURRENT).max(0.0);
        (4.0 * torque * Self::GEARING / Self::WHEEL_RADIUS / Self::MASS).min(Self::GRIP)
    }
}

impl Plant {
    /// Team 180's drive at a `supply_a` supply limit ([`Motors`]), braking
    /// within grip.
    fn supply_limited(supply_a: f64, lag_s: f64) -> Self {
        let mut plant = Self::new(1.0, lag_s);
        plant.motors = Some(Motors { supply_a });
        plant.module_speed = Motors::top_speed();
        plant.accel = Motors { supply_a }.accel(0.0);
        plant.decel = Motors::GRIP;
        plant
    }

    /// The acceleration the drive reaches speeding up at wheel speed
    /// `wheel`.
    fn speeding_up(&self, wheel: f64) -> f64 {
        match &self.motors {
            Some(motors) => motors.accel(wheel),
            None => self.accel * self.back_emf(wheel),
        }
    }

    fn new(scale: f64, lag_s: f64) -> Self {
        Self {
            motors: None,
            module_speed: 4.5 * scale,
            radius: 0.36,
            accel: 9.0 * scale,
            decel: 10.0 * scale,
            alpha: 30.0 * scale,
            alpha_decel: 34.0 * scale,
            kp: 25.0,
            lag_s,
            wheel_radius: 0.0495,
            noise_xy: 0.002,
            noise_heading: 0.002,
            noise_speed: 0.02,
            report_speeds: true,
            deadband_w: 0.0,
            deadband_v: 0.0,
            breakaway_w: 0.0,
            speed_cap: f64::INFINITY,
            stuck: false,
            x: 1.0,
            y: 2.0,
            heading: 0.4,
            vx: 0.0,
            vy: 0.0,
            w: 0.0,
            wheels: [0.0; 4],
            queue: VecDeque::new(),
            applied: ChassisSpeeds::ZERO,
            t: 0.0,
            rng: 0x9E37_79B9_7F4A_7C15,
        }
    }

    fn gauss(&mut self) -> f64 {
        let mut next = || {
            self.rng ^= self.rng << 13;
            self.rng ^= self.rng >> 7;
            self.rng ^= self.rng << 17;
            ((self.rng >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let (u, v) = (next(), next());
        (-2.0 * u.ln()).sqrt() * (2.0 * std::f64::consts::PI * v).cos()
    }

    fn back_emf(&self, wheel: f64) -> f64 {
        ((self.module_speed - wheel) / (0.25 * self.module_speed)).clamp(0.0, 1.0)
    }

    /// The top speed, turn rate in place, and turn rate at speed `v`.
    fn top_speed(&self) -> f64 {
        self.module_speed
    }
    fn top_rate(&self) -> f64 {
        self.module_speed / self.radius
    }

    fn step(&mut self, command: ChassisSpeeds, dt: f64) {
        self.queue.push_back((self.t + self.lag_s, command));
        let substeps = 20;
        let h = dt / substeps as f64;
        for _ in 0..substeps {
            while let Some(&(at, c)) = self.queue.front() {
                if at <= self.t + 1e-12 {
                    self.applied = c;
                    self.queue.pop_front();
                } else {
                    break;
                }
            }
            let (s, c) = self.heading.sin_cos();
            let mut c_cmd = self.applied;
            if self.stuck {
                c_cmd = ChassisSpeeds::ZERO;
            }
            if c_cmd.vx_mps.hypot(c_cmd.vy_mps) < self.deadband_v {
                c_cmd.vx_mps = 0.0;
                c_cmd.vy_mps = 0.0;
            }
            let translating = c_cmd.vx_mps.hypot(c_cmd.vy_mps);
            if translating > self.speed_cap {
                c_cmd.vx_mps *= self.speed_cap / translating;
                c_cmd.vy_mps *= self.speed_cap / translating;
            }
            if c_cmd.omega_rad_ps.abs() < self.deadband_w
                || (self.w.abs() < 1e-3 && c_cmd.omega_rad_ps.abs() < self.breakaway_w)
            {
                c_cmd.omega_rad_ps = 0.0;
            }
            let mut dvx = c_cmd.vx_mps * c - c_cmd.vy_mps * s;
            let mut dvy = c_cmd.vx_mps * s + c_cmd.vy_mps * c;
            let mut dw = c_cmd.omega_rad_ps;
            let demand = dvx.hypot(dvy) + dw.abs() * self.radius;
            if demand > self.module_speed {
                let k = self.module_speed / demand;
                dvx *= k;
                dvy *= k;
                dw *= k;
            }
            let speed = self.vx.hypot(self.vy);
            let wheel = speed + self.w.abs() * self.radius;
            let headroom = self.back_emf(wheel);
            // translation
            let (ex, ey) = (dvx - self.vx, dvy - self.vy);
            let err = ex.hypot(ey);
            if err > 0.0 {
                let speeding = dvx.hypot(dvy) > speed;
                let cap = if speeding {
                    self.speeding_up(wheel)
                } else {
                    self.decel
                };
                let a = (self.kp * err).min(cap);
                self.vx += ex / err * a * h;
                self.vy += ey / err * a * h;
            }
            let ew = dw - self.w;
            let speeding = dw.abs() > self.w.abs();
            let cap = if speeding {
                self.alpha * headroom
            } else {
                self.alpha_decel
            };
            self.w += (self.kp * ew).clamp(-cap, cap) * h;
            self.x += self.vx * h;
            self.y += self.vy * h;
            self.heading += self.w * h;
            // each wheel's surface travel while spinning in place and driving
            let (s, c) = self.heading.sin_cos();
            let (rvx, rvy) = (self.vx * c + self.vy * s, -self.vx * s + self.vy * c);
            let r = self.radius / 2f64.sqrt();
            for (i, (mx, my)) in [(r, r), (r, -r), (-r, r), (-r, -r)].into_iter().enumerate() {
                let (wx, wy) = (rvx - self.w * my, rvy + self.w * mx);
                self.wheels[i] += wx.hypot(wy) * h / self.wheel_radius;
            }
            self.t += h;
        }
    }

    fn pose(&mut self) -> Pose2d {
        Pose2d {
            x_m: self.x + self.noise_xy * self.gauss(),
            y_m: self.y + self.noise_xy * self.gauss(),
            theta_rad: self.heading + self.noise_heading * self.gauss(),
        }
    }

    fn speeds(&mut self) -> Option<ChassisSpeeds> {
        if !self.report_speeds {
            return None;
        }
        let (s, c) = self.heading.sin_cos();
        let n = self.noise_speed;
        Some(ChassisSpeeds {
            vx_mps: self.vx * c + self.vy * s + n * self.gauss(),
            vy_mps: -self.vx * s + self.vy * c + n * self.gauss(),
            omega_rad_ps: self.w + n * self.gauss(),
        })
    }
}

fn settings(routines: &[Routine], configured_scale: f64) -> CalibrationSettings {
    let json = serde_json::json!({
        "schema": "tempo.calibration-settings/v1",
        "routines": routines.iter().map(|r| r.name()).collect::<Vec<_>>(),
        "spaceM": 4.0,
        "drivetrain": "swerve",
        "maxVelocityMps": 4.5 * configured_scale,
        "maxAccelerationMps2": 9.0 * configured_scale,
        "maxAngularVelocityRadS": 4.5 * configured_scale / 0.36,
        "maxAngularAccelerationRadS2": 30.0 * configured_scale,
        "leverArmM": 0.36,
        "wheelRadiusM": 0.0508,
    });
    CalibrationSettings::from_json(&json.to_string()).unwrap()
}

/// Run `routines` on `plant` until they end; returns the calibration and the
/// farthest the robot went from its start.
fn run(plant: &mut Plant, routines: &[Routine], configured_scale: f64) -> (Calibration, f64) {
    let mut calibration = Calibration::new(settings(routines, configured_scale));
    let (x0, y0) = (plant.x, plant.y);
    let mut farthest: f64 = 0.0;
    let dt = 0.02;
    let mut t = 0.0;
    for _ in 0..20_000 {
        let pose = plant.pose();
        let speeds = plant.speeds();
        let wheels = plant.wheels;
        let command = calibration.tick(t, pose, speeds, Some(&wheels));
        if *calibration.status() != Status::Running {
            break;
        }
        plant.step(command, dt);
        farthest = farthest.max((plant.x - x0).hypot(plant.y - y0));
        t += dt;
    }
    (calibration, farthest)
}

fn within(name: &str, measured: Option<f64>, truth: f64, share: f64) {
    let measured = measured.unwrap_or_else(|| panic!("{name}: not measured"));
    let error = measured / truth - 1.0;
    assert!(
        error.abs() <= share,
        "{name}: measured {measured:.4} against {truth:.4} ({:+.2}%)",
        100.0 * error
    );
    println!(
        "{name}: {measured:.4} vs {truth:.4} ({:+.2}%)",
        100.0 * error
    );
}

fn check_all(scale: f64, lag_s: f64, report_speeds: bool) -> MeasuredLimits {
    let mut plant = Plant::new(scale, lag_s);
    plant.report_speeds = report_speeds;
    let (calibration, farthest) = run(&mut plant, &Routine::ALL, 1.0);
    println!("{}", calibration.report("java"));
    assert_eq!(*calibration.status(), Status::Finished);
    assert!(farthest <= 4.0, "went {farthest:.2} m from the start");
    let m = calibration.result().measured.clone();
    let tolerance = if report_speeds { 0.03 } else { 0.05 };
    within(
        "top speed",
        m.max_velocity_mps,
        plant.top_speed(),
        tolerance,
    );
    // the acceleration from rest is the curve's slowest point, read from
    // fewer loops than the rest of the curve
    within(
        "acceleration",
        m.max_acceleration_mps2,
        plant.accel,
        if report_speeds { 0.03 } else { 0.08 },
    );
    check_curve(&plant, &m, if report_speeds { 0.04 } else { 0.07 });
    within(
        "deceleration",
        m.max_deceleration_mps2,
        plant.decel,
        tolerance,
    );
    within(
        "top turn rate",
        m.max_angular_velocity_rad_s,
        plant.top_rate(),
        tolerance,
    );
    within(
        "angular acceleration",
        m.max_angular_acceleration_rad_s2,
        plant.alpha,
        tolerance,
    );
    within("wheel radius", m.wheel_radius_m, plant.wheel_radius, 0.01);
    // the ramp trails by the transport lag plus the velocity loop's 1 / kp
    let lag = m.lag_s.expect("lag");
    let truth = lag_s + 1.0 / plant.kp;
    assert!(
        (lag - truth).abs() < 0.008,
        "lag {lag:.4} against {truth:.4}"
    );
    println!("lag: {lag:.4} vs {truth:.4}");
    // this plant's velocity loop turns its travel as late as it changes its
    // speed, so the weave reads the same lag for the steering
    let steering = m.steering_lag_s.expect("steering lag");
    assert!(
        (steering - truth).abs() < 0.010,
        "steering lag {steering:.4} against {truth:.4}"
    );
    println!("steering lag: {steering:.4} vs {truth:.4}");
    assert!(m.turning.len() >= 3, "turning points: {:?}", m.turning);
    for [v, w, _] in &m.turning {
        let truth = (plant.module_speed - v) / plant.radius;
        assert!(
            (w - truth).abs() <= 0.05 * plant.top_rate(),
            "turn rate {w:.3} at {v:.3} m/s against {truth:.3}"
        );
    }
    m
}

#[test]
fn a_plant_at_three_quarters_of_its_configuration_reads_its_own_limits() {
    let m = check_all(0.75, 0.03, true);
    let headroom = m.headroom().expect("headroom");
    let (speed, radius) = headroom.module_speed().expect("module speed");
    assert!(
        (speed / (4.5 * 0.75) - 1.0).abs() < 0.05,
        "module speed {speed}"
    );
    assert!((radius / 0.36 - 1.0).abs() < 0.08, "radius {radius}");
}

#[test]
fn a_plant_at_seventy_percent_read_from_its_pose_alone() {
    check_all(0.7, 0.04, false);
}

#[test]
fn a_plant_above_its_configuration_reads_its_own_limits() {
    check_all(1.1, 0.02, true);
}

#[test]
fn a_space_too_small_for_the_top_speed_stays_inside_it() {
    let mut plant = Plant::new(1.0, 0.03);
    let mut s = settings(&[Routine::Translation], 0.6);
    s.space_m = 1.5;
    let mut calibration = Calibration::new(s);
    let (x0, y0) = (plant.x, plant.y);
    let mut farthest: f64 = 0.0;
    let mut t = 0.0;
    for _ in 0..5000 {
        let pose = plant.pose();
        let speeds = plant.speeds();
        let command = calibration.tick(t, pose, speeds, None);
        if *calibration.status() != Status::Running {
            break;
        }
        plant.step(command, 0.02);
        farthest = farthest.max((plant.x - x0).hypot(plant.y - y0));
        t += 0.02;
    }
    assert_eq!(*calibration.status(), Status::Finished);
    assert!(farthest <= 1.5, "went {farthest:.2} m");
    assert_eq!(calibration.result().top_speed_reached, Some(false));
}

#[test]
fn stopping_ends_the_routine_and_commands_nothing() {
    let mut plant = Plant::new(1.0, 0.02);
    let mut calibration = Calibration::new(settings(&[Routine::Rotation], 1.0));
    let mut t = 0.0;
    for _ in 0..60 {
        let pose = plant.pose();
        let command = calibration.tick(t, pose, None, None);
        plant.step(command, 0.02);
        t += 0.02;
    }
    calibration.stop("the robot was disabled");
    let pose = plant.pose();
    let command = calibration.tick(t, pose, None, None);
    assert_eq!(command, ChassisSpeeds::ZERO);
    assert_eq!(
        *calibration.status(),
        Status::Stopped("the robot was disabled".into())
    );
    assert_eq!(calibration.result().routines[0].outcome, "stopped");
}

/// The calibration's acceleration curve against the plant's, in shares of
/// the plant's acceleration from rest: its points on average within `share`,
/// none more than `share` above the plant, and at no speed up to 97% of the
/// top more than 3% above it with measured speeds (`share` from the pose). A slope over five loops is the mean
/// acceleration across them, so a point beside a sharp bend in the plant's
/// curve (where grip, the stator, the supply or back EMF takes over) reads
/// under it: by at most 12% with measured speeds, 18% with speeds from the
/// pose, whose slope spans nine more loops.
fn check_curve(plant: &Plant, m: &MeasuredLimits, share: f64) {
    let under = if plant.report_speeds { 0.12 } else { 0.18 };
    let over = if plant.report_speeds { 0.03 } else { share };
    let top = plant.top_speed();
    let launch = plant.speeding_up(0.0);
    let curve = tempo_core::trajectory::MeasuredAcceleration::new(&m.acceleration)
        .expect("an acceleration curve");
    assert!(m.acceleration.len() >= 6, "{:?}", m.acceleration);
    assert_eq!(m.max_acceleration_mps2, Some(m.acceleration[0][1]));
    let mut error = 0.0;
    for [v, a] in &m.acceleration {
        let truth = plant.speeding_up(*v);
        println!("  {v:.3} m/s: {a:.3} m/s^2 against {truth:.3}");
        assert!(
            *a <= truth + share * launch && *a >= truth - under * launch,
            "{a:.3} m/s^2 at {v:.3} m/s against {truth:.3}"
        );
        error += (a - truth).abs() / launch;
    }
    let mean = error / m.acceleration.len() as f64;
    assert!(mean <= share, "mean error {:.1}%", 100.0 * mean);
    for k in 0..=97 {
        let v = top * k as f64 / 100.0;
        let (read, truth) = (curve.at(v), plant.speeding_up(v));
        assert!(
            read <= truth + over * launch,
            "{read:.3} m/s^2 at {v:.3} m/s against {truth:.3}"
        );
    }
}

/// Team 180's drive at a 50 A supply limit: the curve follows the drive's
/// acceleration as the supply limit takes it away from a third of the top
/// speed, and the braking deceleration stays the one measured.
fn read_supply_limited(report_speeds: bool) -> (Plant, MeasuredLimits) {
    let mut plant = Plant::supply_limited(50.0, 0.03);
    plant.report_speeds = report_speeds;
    let (calibration, farthest) = run(&mut plant, &[Routine::Lag, Routine::Translation], 1.0);
    println!("{}", calibration.report("java"));
    assert_eq!(*calibration.status(), Status::Finished);
    assert!(farthest <= 4.0, "went {farthest:.2} m from the start");
    let m = calibration.result().measured.clone();
    within("top speed", m.max_velocity_mps, plant.top_speed(), 0.03);
    within("deceleration", m.max_deceleration_mps2, plant.decel, 0.05);
    (plant, m)
}

#[test]
fn a_supply_limited_drive_reads_its_acceleration_at_each_speed() {
    let (plant, m) = read_supply_limited(true);
    check_curve(&plant, &m, 0.04);
    // the slowest speed read is 1.6 m/s, where the supply limit has taken 4%
    // of the acceleration from rest
    within("acceleration", m.max_acceleration_mps2, plant.accel, 0.06);
    // the speed-dependent fall the old 10% to 60% slope averaged away: three
    // quarters of the way to the top the drive has 60% of its launch
    let curve = tempo_core::trajectory::MeasuredAcceleration::new(&m.acceleration).unwrap();
    let at = 0.75 * plant.top_speed();
    within(
        "acceleration at 75%",
        Some(curve.at(at)),
        plant.speeding_up(at),
        0.04,
    );
}

#[test]
fn a_supply_limited_drive_read_from_its_pose_alone() {
    // speeds from the pose span nine loops, so the curve starts at a higher
    // speed and holds its slowest point below it
    let (plant, m) = read_supply_limited(false);
    check_curve(&plant, &m, 0.07);
    assert!(m.max_acceleration_mps2.unwrap() <= plant.accel * 1.03);
}

/// Team 180's route config: the motor model of [`Motors`] without its supply
/// limit, which a route config has no term for, and `measured` limits.
fn team_180_config(measured: serde_json::Value) -> tempo_core::drive_model::ResolvedConfig {
    tempo_core::drive_model::ResolvedConfig::from_json(&team_180_blob(measured).to_string())
        .unwrap()
}

fn team_180_blob(measured: serde_json::Value) -> serde_json::Value {
    serde_json::json!({
        "schema": tempo_core::drive_model::ROUTE_CONFIG_SCHEMA,
        "route": {
            "robotRadiusM": 0.5,
            "obstacleMarginM": 0.0,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                       "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05,
            "followerLatencyS": 0.0,
            "footprint": [[0.37, 0.37], [-0.37, 0.37], [-0.37, -0.37], [0.37, -0.37]],
            "footprintPlainCircle": false
        },
        "constraints": [5.0, 20.0, 20.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "angular": [0.0, 0.0],
        "drivetrain": "swerve",
        "physics": {"speedMps": Motors::top_speed(), "wheelCof": 1.5, "massKg": Motors::MASS,
                    "groups": [{
            "radius": Motors::WHEEL_RADIUS, "wheels": 4, "current": Motors::STATOR_A, "count": 1,
            "motor": {"nominalVoltage": 12.0,
                      "stallTorque": Motors::STALL_TORQUE * Motors::GEARING,
                      "stallCurrent": Motors::STALL_CURRENT,
                      "freeCurrent": Motors::FREE_CURRENT,
                      "freeSpeed": Motors::FREE_SPEED / Motors::GEARING},
        }]},
        "wheelOffsets": [[0.28, 0.28], [0.28, -0.28], [-0.28, 0.28], [-0.28, -0.28]],
        "measured": measured,
    })
}

/// The most a straight 8 m leg planned under `config` accelerates past the
/// plant's acceleration at the speed it speeds up from, in shares of the
/// plant's acceleration from rest.
fn overdraw(config: &tempo_core::drive_model::ResolvedConfig, plant: &Plant) -> f64 {
    use tempo_core::field::Point2d;
    use tempo_core::rotation::HeadingSpec;
    use tempo_core::spline::Spline;
    use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};
    let full = config.speed(0).unwrap();
    let constraints = TrajectoryConstraints {
        max_velocity_mps: full[0],
        max_acceleration_mps2: full[1],
        max_centripetal_mps2: full[2],
        drive: config.drive_acceleration(),
        ..TrajectoryConstraints::defaults()
    };
    let spline =
        Spline::fit_catmull_rom(&[Point2d::new(1.0, 4.0), Point2d::new(9.0, 4.0)]).unwrap();
    let plan = Trajectory::build(&spline, constraints, 50, &HeadingSpec::hold(0.0));
    let launch = plant.speeding_up(0.0);
    let dt = 0.002;
    (0..(plan.duration_s() / dt) as usize)
        .map(|k| {
            let (t0, t1) = (k as f64 * dt, (k + 1) as f64 * dt);
            let v0 = plan.sample(t0).velocity.magnitude();
            let a = (plan.sample(t1).velocity.magnitude() - v0) / dt;
            (a - plant.speeding_up(v0)) / launch
        })
        .fold(f64::NEG_INFINITY, f64::max)
}

/// Planned with the calibrated curve, a leg speeds up within the plant's
/// acceleration at every speed. Planned with the motor model, which has no
/// supply limit, or with one measured acceleration at every speed, it asks
/// more of the plant than it gives once the supply limit takes over.
#[test]
fn a_calibrated_plan_speeds_up_within_the_drive_at_every_speed() {
    let (plant, m) = read_supply_limited(true);
    let calibrated = team_180_config(serde_json::to_value(&m).unwrap());
    let curve = calibrated.drive_acceleration().expect("a drive curve");
    assert_eq!(
        curve.measured.map(|c| c.points().to_vec()),
        Some(m.acceleration.clone())
    );
    let calibrated_over = overdraw(&calibrated, &plant);
    assert!(calibrated_over <= 0.03, "{:.1}%", 100.0 * calibrated_over);
    let model_over = overdraw(&team_180_config(serde_json::Value::Null), &plant);
    assert!(model_over > 0.2, "{:.1}%", 100.0 * model_over);
    // one value at every speed: the acceleration from rest, with no motor
    // model to shape it
    let flat = tempo_core::drive_model::ResolvedConfig::from_json(
        &serde_json::json!({
            "schema": tempo_core::drive_model::ROUTE_CONFIG_SCHEMA,
            "route": {
                "robotRadiusM": 0.5, "obstacleMarginM": 0.0,
                "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
                "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                           "blendDurationS": 0.25, "asyncReplan": false},
                "translationTolM": 0.05, "rotationTolRad": 0.05, "followerLatencyS": 0.0,
                "footprint": [[0.37, 0.37], [-0.37, 0.37], [-0.37, -0.37], [0.37, -0.37]],
                "footprintPlainCircle": false
            },
            "constraints": [Motors::top_speed(), 20.0, 14.7, 0.0, 0.0, 0.0, 0.0, 0.0],
            "angular": [0.0, 0.0],
            "drivetrain": "swerve",
            "measured": {"maxAccelerationMps2": m.max_acceleration_mps2.unwrap()},
        })
        .to_string(),
    )
    .unwrap();
    assert!(flat.drive_acceleration().is_none());
    let flat_over = overdraw(&flat, &plant);
    assert!(flat_over > 0.3, "{:.1}%", 100.0 * flat_over);
    println!(
        "overdraw: calibrated {:.1}%, motor model {:.1}%, one value {:.1}%",
        100.0 * calibrated_over,
        100.0 * model_over,
        100.0 * flat_over
    );
}

/// Settings read from JSON with `extra` keys over [`settings`]'s.
fn settings_with(
    routines: &[Routine],
    configured_scale: f64,
    extra: serde_json::Value,
) -> CalibrationSettings {
    let mut json = serde_json::json!({
        "schema": "tempo.calibration-settings/v1",
        "routines": routines.iter().map(|r| r.name()).collect::<Vec<_>>(),
        "spaceM": 4.0,
        "drivetrain": "swerve",
        "maxVelocityMps": 4.5 * configured_scale,
        "maxAccelerationMps2": 9.0 * configured_scale,
        "maxAngularVelocityRadS": 4.5 * configured_scale / 0.36,
        "maxAngularAccelerationRadS2": 30.0 * configured_scale,
        "leverArmM": 0.36,
        "wheelRadiusM": 0.0508,
    });
    for (key, value) in extra.as_object().unwrap() {
        json[key] = value.clone();
    }
    CalibrationSettings::from_json(&json.to_string()).unwrap()
}

/// Run `settings` on `plant` for at most `limit_s`; returns the calibration,
/// the farthest the robot went, the seconds it ran and the largest command
/// `[speed, change of speed per second, turn rate, change of turn rate per
/// second]` it sent.
fn run_settings(
    plant: &mut Plant,
    settings: CalibrationSettings,
    wheels_in_meters: bool,
    limit_s: f64,
) -> (Calibration, f64, f64, [f64; 4]) {
    let mut calibration = Calibration::new(settings);
    let (x0, y0) = (plant.x, plant.y);
    let mut farthest: f64 = 0.0;
    let dt = 0.02;
    let mut t = 0.0;
    let mut most = [0.0_f64; 4];
    let mut last = ChassisSpeeds::ZERO;
    while t < limit_s {
        let pose = plant.pose();
        let speeds = plant.speeds();
        let wheels: Vec<f64> = plant
            .wheels
            .iter()
            .map(|w| {
                if wheels_in_meters {
                    w * plant.wheel_radius
                } else {
                    *w
                }
            })
            .collect();
        let command = calibration.tick(t, pose, speeds, Some(&wheels));
        if *calibration.status() != Status::Running {
            break;
        }
        let speed = command.vx_mps.hypot(command.vy_mps);
        most[0] = most[0].max(speed);
        most[1] = most[1].max((speed - last.vx_mps.hypot(last.vy_mps)).abs() / dt);
        most[2] = most[2].max(command.omega_rad_ps.abs());
        most[3] = most[3].max((command.omega_rad_ps - last.omega_rad_ps).abs() / dt);
        last = command;
        plant.step(command, dt);
        farthest = farthest.max((plant.x - x0).hypot(plant.y - y0));
        t += dt;
    }
    (calibration, farthest, t, most)
}

fn outcome(calibration: &Calibration, routine: Routine) -> &str {
    calibration
        .result()
        .routines
        .iter()
        .find(|o| o.routine == routine)
        .map_or("missing", |o| o.outcome)
}

/// A drivetrain that does not act on a small turn command (a deadband) and
/// needs more than one to start turning (static friction) once held the
/// wheel radius spin forever: the spin slowed short of two turns, the robot
/// stopped, and the command hovered near the deadband. The spin now ends
/// where the robot stopped, the radius is read over the turn it made, and the
/// robot turns back to its starting heading.
#[test]
fn a_spin_held_still_by_friction_ends_and_reads_the_radius() {
    for routines in [&[Routine::WheelRadius][..], &Routine::ALL[..]] {
        let mut plant = Plant::new(1.0, 0.03);
        plant.deadband_w = 0.15;
        plant.breakaway_w = 0.35;
        let heading0 = plant.heading;
        let (calibration, _, t, _) = run_settings(
            &mut plant,
            settings_with(routines, 1.0, serde_json::json!({})),
            false,
            600.0,
        );
        println!("{}", calibration.report("java"));
        assert_eq!(*calibration.status(), Status::Finished, "after {t:.1} s");
        assert_eq!(outcome(&calibration, Routine::WheelRadius), "measured");
        let m = &calibration.result().measured;
        within("wheel radius", m.wheel_radius_m, plant.wheel_radius, 0.01);
        let off = (plant.heading - heading0).rem_euclid(std::f64::consts::TAU);
        let off = off.min(std::f64::consts::TAU - off);
        assert!(
            off < 0.08,
            "ended {:.1} deg from its start",
            off.to_degrees()
        );
    }
}

/// A drivetrain that ignores every command still ends every routine, with
/// nothing measured and a note, inside the routines' budgets.
#[test]
fn a_drivetrain_that_never_moves_ends_every_routine() {
    let mut plant = Plant::new(1.0, 0.03);
    plant.stuck = true;
    let (calibration, _, t, _) = run_settings(
        &mut plant,
        settings_with(&Routine::ALL, 1.0, serde_json::json!({})),
        false,
        600.0,
    );
    println!("{}", calibration.report("java"));
    assert_eq!(*calibration.status(), Status::Finished, "after {t:.1} s");
    assert_eq!(calibration.result().routines.len(), 5);
    for o in &calibration.result().routines {
        assert_ne!(o.outcome, "measured", "{:?}", o.routine);
    }
    assert!(calibration.result().measured.wheel_radius_m.is_none());
}

/// Without wheel positions the wheel radius routine says it was skipped and
/// why, in the result and the report.
#[test]
fn a_wheel_radius_without_wheel_positions_says_it_was_skipped() {
    let mut plant = Plant::new(1.0, 0.03);
    let mut calibration = Calibration::new(settings(&[Routine::WheelRadius], 1.0));
    let mut t = 0.0;
    for _ in 0..50 {
        let pose = plant.pose();
        let command = calibration.tick(t, pose, None, None);
        if *calibration.status() != Status::Running {
            break;
        }
        plant.step(command, 0.02);
        t += 0.02;
    }
    assert_eq!(*calibration.status(), Status::Finished);
    let o = &calibration.result().routines[0];
    assert_eq!(o.outcome, "skipped");
    assert!(o.note.contains("no wheel positions"), "{}", o.note);
    assert!(calibration.result().measured.is_empty());
    let report = calibration.report("java");
    assert!(report.contains("[skipped: no wheel positions"), "{report}");
    assert!(
        report.ends_with("  Nothing was measured, so there is no config line.\n"),
        "{report}"
    );
    assert!(!report.contains("Set this on the module"), "{report}");
    assert!(!report.contains("MeasuredConfigs"), "{report}");
}

/// Wheel distances in meters, divided by the configured radius, read the
/// same radius as turns in radians when the drivetrain converts by that
/// radius: the radius itself cancels.
#[test]
fn wheel_distances_in_meters_read_the_radius() {
    let mut plant = Plant::new(1.0, 0.03);
    let configured = plant.wheel_radius;
    let (calibration, ..) = run_settings(
        &mut plant,
        settings_with(
            &[Routine::WheelRadius],
            1.0,
            serde_json::json!({"wheelPositions": "meters", "wheelRadiusM": configured}),
        ),
        true,
        120.0,
    );
    within(
        "wheel radius from meters",
        calibration.result().measured.wheel_radius_m,
        plant.wheel_radius,
        0.01,
    );
}

/// Wheel positions that turn NaN partway through the spin and stay NaN past
/// its end still read the radius: each mark pairs the last finite wheel
/// positions with the heading of the loop they were read on, so the radius is
/// read over the turn those readings span.
#[test]
fn wheel_positions_lost_mid_spin_read_the_radius_over_the_turn_they_span() {
    let mut plant = Plant::new(1.0, 0.03);
    let heading0 = plant.heading;
    let mut calibration = Calibration::new(settings_with(
        &[Routine::WheelRadius],
        1.0,
        serde_json::json!({}),
    ));
    let dt = 0.02;
    let mut t = 0.0;
    let mut lost = false;
    while t < 120.0 {
        let pose = plant.pose();
        let speeds = plant.speeds();
        // lost after one and a half of the spin's two turns, for the rest of the run
        lost = lost || (plant.heading - heading0).abs() > 3.0 * std::f64::consts::PI;
        let wheels: Vec<f64> = if lost {
            vec![f64::NAN; plant.wheels.len()]
        } else {
            plant.wheels.to_vec()
        };
        let command = calibration.tick(t, pose, speeds, Some(&wheels));
        if *calibration.status() != Status::Running {
            break;
        }
        plant.step(command, dt);
        t += dt;
    }
    assert!(lost, "the spin never turned far enough to lose the wheels");
    assert_eq!(*calibration.status(), Status::Finished, "after {t:.1} s");
    assert_eq!(outcome(&calibration, Routine::WheelRadius), "measured");
    within(
        "wheel radius with the wheels lost mid-spin",
        calibration.result().measured.wheel_radius_m,
        plant.wheel_radius,
        0.01,
    );
}

/// The full calibration drives straight first and turns last, and every
/// routine that turns the robot leaves it facing the heading it started at.
#[test]
fn the_straight_drives_run_first_and_the_robot_ends_facing_its_start() {
    assert_eq!(Routine::ALL[0], Routine::Translation);
    assert_eq!(Routine::ALL[4], Routine::WheelRadius);
    for routine in [Routine::Turning, Routine::Rotation, Routine::WheelRadius] {
        let mut plant = Plant::new(1.0, 0.03);
        let heading0 = plant.heading;
        let (calibration, ..) = run_settings(
            &mut plant,
            settings_with(&[routine], 1.0, serde_json::json!({})),
            false,
            300.0,
        );
        assert_eq!(*calibration.status(), Status::Finished);
        let off = (plant.heading - heading0).rem_euclid(std::f64::consts::TAU);
        let off = off.min(std::f64::consts::TAU - off);
        assert!(
            off < 0.06,
            "{routine:?} ended {:.1} deg off",
            off.to_degrees()
        );
    }
}

/// Respecting the configured limits, no command passes them and the readings
/// at them are marked capped; by default the same limits cap nothing and the
/// plant's own limits are read.
#[test]
fn respecting_the_limits_caps_the_commands_and_marks_the_readings() {
    let limits = [3.0, 5.0, 6.0, 12.0];
    let mut plant = Plant::new(1.0, 0.03);
    let (calibration, _, _, most) = run_settings(
        &mut plant,
        settings_with(
            &[Routine::Translation, Routine::Rotation],
            1.0,
            serde_json::json!({"respectLimits": true, "limits": limits}),
        ),
        false,
        300.0,
    );
    println!("{}", calibration.report("java"));
    assert_eq!(*calibration.status(), Status::Finished);
    assert!(most[0] <= limits[0] + 0.31, "speed {:.2}", most[0]);
    assert!(most[2] <= limits[2] + 1e-9, "turn rate {:.2}", most[2]);
    let r = calibration.result();
    assert!(r.respect_limits);
    for key in [
        "maxVelocityMps",
        "maxAngularVelocityRadS",
        "maxAngularAccelerationRadS2",
    ] {
        assert!(r.capped.contains(&key), "{key} not capped: {:?}", r.capped);
    }
    assert!(r.measured.max_velocity_mps.unwrap() <= limits[0] * 1.02);
    assert!(calibration.report("java").contains("At a configured limit"));

    let mut plant = Plant::new(1.0, 0.03);
    let (calibration, ..) = run_settings(
        &mut plant,
        settings_with(
            &[Routine::Translation, Routine::Rotation],
            1.0,
            serde_json::json!({"limits": limits}),
        ),
        false,
        300.0,
    );
    let r = calibration.result();
    assert!(r.capped.is_empty());
    within(
        "top speed",
        r.measured.max_velocity_mps,
        plant.top_speed(),
        0.03,
    );
    within(
        "angular acceleration",
        r.measured.max_angular_acceleration_rad_s2,
        plant.alpha,
        0.03,
    );
}

/// A route config whose stated limits sit under the drive model: the
/// calibration starts from the model's own limits, and respects the stated
/// ones only when asked.
#[test]
fn the_settings_take_the_drive_model_under_the_stated_limits() {
    let mut config = team_180_blob(serde_json::Value::Null);
    config["constraints"] = serde_json::json!([2.0, 3.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    config["angular"] = serde_json::json!([3.0, 6.0]);
    let read = |respect: bool| {
        CalibrationSettings::from_json(
            &serde_json::json!({
                "schema": "tempo.calibration-settings/v1",
                "spaceM": 1.5,
                "config": config,
                "respectLimits": respect,
            })
            .to_string(),
        )
        .unwrap()
    };
    let free = read(false);
    assert!(free.max_velocity_mps > 4.0, "{}", free.max_velocity_mps);
    assert!(
        free.max_acceleration_mps2 > 10.0,
        "{}",
        free.max_acceleration_mps2
    );
    assert!(free.max_angular_acceleration_rad_s2 > 6.0);
    assert!(free.limits.iter().all(|x| x.is_infinite()));
    assert!((free.free_speed_mps - Motors::top_speed()).abs() < 1e-9);
    assert!((free.lever_arm_m - 0.28 * 2f64.sqrt()).abs() < 1e-9);
    assert!((free.wheel_radius_m - Motors::WHEEL_RADIUS).abs() < 1e-9);
    let kept = read(true);
    assert_eq!(kept.max_velocity_mps, 2.0);
    assert_eq!(kept.max_acceleration_mps2, 3.0);
    assert_eq!(kept.limits[3], 6.0);
}

/// The plateau of a drivetrain that caps its own speed well under the
/// motor's free speed gets a note naming the cap.
#[test]
fn a_drivetrain_speed_cap_gets_a_note() {
    let mut plant = Plant::new(1.0, 0.03);
    plant.speed_cap = 3.0;
    let (calibration, ..) = run_settings(
        &mut plant,
        settings_with(
            &[Routine::Translation],
            1.0,
            serde_json::json!({"freeSpeedMps": 4.5}),
        ),
        false,
        300.0,
    );
    let notes = calibration.result().notes.join("\n");
    assert!(notes.contains("plateaued at 3.0"), "{notes}");
}

/// The acceleration curve read in `space_m` either way against the plant's,
/// sampled every 1% of the top speed: the mean and the largest error in
/// shares of the plant's acceleration from rest, and the top speed's error.
/// `model` is the drive model the settings carry, its 12 V speed the model's
/// top speed.
fn curve_error(
    plant_of: fn() -> Plant,
    space_m: f64,
    model: Option<tempo_core::trajectory::DriveAcceleration>,
) -> (f64, f64, f64, Calibration) {
    let mut plant = plant_of();
    let model_top = model.map_or(plant.top_speed() * 1.02, |m| m.top_mps);
    let mut settings = settings_with(
        &[Routine::Translation],
        1.0,
        serde_json::json!({"spaceM": space_m, "freeSpeedMps": model_top,
                           "maxVelocityMps": model_top}),
    );
    settings.drive_model = model;
    let (calibration, farthest, ..) = run_settings(&mut plant, settings, false, 300.0);
    assert_eq!(*calibration.status(), Status::Finished);
    assert!(
        farthest <= space_m + 0.3,
        "went {farthest:.2} m in {space_m} m"
    );
    let m = &calibration.result().measured;
    let curve = tempo_core::trajectory::MeasuredAcceleration::new(&m.acceleration).unwrap();
    let top = plant.top_speed();
    let launch = plant.speeding_up(0.0);
    let (mut sum, mut worst) = (0.0, 0.0_f64);
    for k in 0..=100 {
        let v = top * k as f64 / 100.0;
        let error = (curve.at(v) - plant.speeding_up(v)).abs() / launch;
        sum += error;
        worst = worst.max(error);
    }
    let top_error = m.max_velocity_mps.unwrap() / top - 1.0;
    (sum / 101.0, worst, top_error, calibration)
}

fn simple_plant() -> Plant {
    Plant::new(1.0, 0.03)
}

fn supply_plant() -> Plant {
    Plant::supply_limited(50.0, 0.03)
}

/// A drive model of [`simple_plant`] as a config gives one: a launch 20%
/// over the plant's, a 12 V speed 2% over its top speed, and back EMF from
/// 75% of that speed.
fn simple_model() -> tempo_core::trajectory::DriveAcceleration {
    let top = 4.5 * 1.02;
    tempo_core::trajectory::DriveAcceleration {
        rest_mps2: 10.8,
        current_slope: 0.0,
        voltage_slope: 10.8 / (0.25 * top),
        top_mps: top,
        supply: None,
        measured: None,
    }
}

/// A plant, the drive model the settings carry, and the mean curve error
/// allowed in a short space.
type ShortCase = (
    &'static str,
    fn() -> Plant,
    Option<tempo_core::trajectory::DriveAcceleration>,
    f64,
);

/// The curve read in 2 m and 3 m of floor (1 m and 1.5 m either way) against
/// the one read in 6 m. Above the fastest speed reached the curve follows the
/// drive model's fall, scaled to the acceleration measured, to the model's
/// top speed: close where the model has the drive's shape (the back EMF
/// plant), further off where the drive has a supply limit the model lacks.
/// Without a model it runs straight to the top speed.
#[test]
fn a_short_space_reads_the_curve_and_estimates_the_top_speed() {
    let team_180 = team_180_config(serde_json::Value::Null).drive_acceleration();
    let cases: [ShortCase; 3] = [
        ("back EMF, model", simple_plant, Some(simple_model()), 0.05),
        ("back EMF, no model", simple_plant, None, 0.14),
        (
            "supply limit, stator-only model",
            supply_plant,
            team_180,
            0.07,
        ),
    ];
    for (name, plant_of, model, share) in cases {
        for space in [3.0, 1.5, 1.0] {
            let (mean, worst, top, calibration) = curve_error(plant_of, space, model);
            let r = calibration.result();
            println!(
                "{name}, {:.0} m of floor: mean error {:.1}%, worst {:.1}%, top speed {:+.1}% \
                 ({:?}, measured to {:.2} m/s)",
                2.0 * space,
                100.0 * mean,
                100.0 * worst,
                100.0 * top,
                r.top_speed_estimate,
                r.extrapolated_above_mps.unwrap_or(f64::NAN),
            );
            if space < 3.0 {
                assert_eq!(r.top_speed_reached, Some(false));
                assert!(r.top_speed_estimate.is_some());
                assert!(r.extrapolated_above_mps.is_some());
                assert!(
                    mean <= share,
                    "{name} in {space} m: mean {:.1}%",
                    100.0 * mean
                );
            } else {
                assert!(
                    mean <= 0.03,
                    "{name} in {space} m: mean {:.1}%",
                    100.0 * mean
                );
            }
            assert!(
                top.abs() <= 0.06,
                "{name} in {space} m: top {:+.1}%",
                100.0 * top
            );
        }
    }
}

/// Without a drive model, the configured limits are where the commands
/// start. A robot that reaches what it was sent ran at the command, so the
/// drives and spins after it command more until the robot sets the speed.
#[test]
fn a_robot_twice_its_configured_limits_reads_its_own() {
    let mut plant = Plant::new(1.0, 0.03);
    let (calibration, ..) = run_settings(
        &mut plant,
        settings_with(
            &[Routine::Translation, Routine::Rotation, Routine::Turning],
            0.5,
            serde_json::json!({}),
        ),
        false,
        400.0,
    );
    println!("{}", calibration.report("java"));
    let m = &calibration.result().measured;
    within("top speed", m.max_velocity_mps, plant.top_speed(), 0.03);
    within(
        "top turn rate",
        m.max_angular_velocity_rad_s,
        plant.top_rate(),
        0.03,
    );
    assert!(!m.turning.is_empty());
}

/// The top speed routine is not part of a full calibration. In room for its
/// drive to settle it reads the plant's top speed.
#[test]
fn the_top_speed_routine_measures_the_top_speed_in_room_for_it() {
    assert!(!Routine::ALL.contains(&Routine::TopSpeed));
    let mut plant = Plant::new(1.0, 0.03);
    let settings = settings_with(
        &[Routine::TopSpeed],
        1.0,
        serde_json::json!({"spaceM": 5.0}),
    );
    let (calibration, farthest, ..) = run_settings(&mut plant, settings, false, 120.0);
    println!("{}", calibration.report("java"));
    assert_eq!(*calibration.status(), Status::Finished);
    assert!(farthest <= 5.3, "went {farthest:.2} m");
    let r = calibration.result();
    assert_eq!(outcome(&calibration, Routine::TopSpeed), "measured");
    assert_eq!(r.top_speed_reached, Some(true));
    within(
        "top speed",
        r.measured.max_velocity_mps,
        plant.top_speed(),
        0.03,
    );
    assert!(r.top_speed_at_least_mps.is_none());
}

/// In a space too short for the speed to settle, the top speed routine reads
/// the fastest speed as a lower bound, leaves the measured top speed alone,
/// and says how much floor it needs.
#[test]
fn a_top_speed_run_cut_short_gives_a_lower_bound_and_the_floor_it_needs() {
    let mut plant = Plant::new(1.0, 0.03);
    let settings = settings_with(
        &[Routine::TopSpeed],
        1.0,
        serde_json::json!({"spaceM": 1.0}),
    );
    let (calibration, farthest, ..) = run_settings(&mut plant, settings, false, 120.0);
    let report = calibration.report("java");
    println!("{report}");
    assert!(farthest <= 1.3, "went {farthest:.2} m");
    let r = calibration.result();
    assert_eq!(outcome(&calibration, Routine::TopSpeed), "partial");
    assert_eq!(r.top_speed_reached, Some(false));
    assert!(r.measured.max_velocity_mps.is_none());
    let least = r.top_speed_at_least_mps.expect("a lower bound");
    assert!(least > 1.0 && least < plant.top_speed(), "{least}");
    let floor = r.floor_needed_m.expect("the floor it needs");
    assert!(floor > 2.0, "{floor}");
    assert!(report.contains("at least"), "{report}");
}

/// The floor the routine says a 5 m/s robot with 10 m/s^2 needs, by the
/// drive model without a curve: the figure the docs give.
#[test]
fn the_floor_a_five_meter_per_second_robot_needs() {
    let settings = settings_with(
        &[Routine::TopSpeed],
        1.0,
        serde_json::json!({"maxVelocityMps": 5.0, "freeSpeedMps": 5.0,
                           "maxAccelerationMps2": 10.0}),
    );
    let floor = Calibration::new(settings).floor_needed_m();
    println!("floor for 5 m/s at 10 m/s^2: {floor:.2} m");
    assert!(floor > 6.0 && floor < 11.0, "{floor}");
}

/// A top speed measured in room for it replaces the one a short translation
/// run estimated, whichever was saved first: the merged result keeps the
/// measured value, stretches the extrapolated part of the curve to end at
/// it, and keeps both runs' routine outcomes.
#[test]
fn a_measured_top_speed_replaces_an_estimated_one_when_saved() {
    let model = Some(simple_model());
    let short = |plant: &mut Plant| {
        let mut s = settings_with(
            &[Routine::Translation],
            1.0,
            serde_json::json!({"spaceM": 1.0, "freeSpeedMps": 4.59, "maxVelocityMps": 4.59}),
        );
        s.drive_model = model;
        run_settings(plant, s, false, 300.0).0
    };
    let long = |plant: &mut Plant| {
        let s = settings_with(
            &[Routine::TopSpeed],
            1.0,
            serde_json::json!({"spaceM": 5.0}),
        );
        run_settings(plant, s, false, 120.0).0
    };
    let mut plant = Plant::new(1.0, 0.03);
    let estimated = short(&mut plant);
    assert_eq!(estimated.result().top_speed_estimate, Some("motorModel"));
    let first = serde_json::to_string(&estimated.merged("")).unwrap();
    let measured = long(&mut plant);
    let top = measured.result().measured.max_velocity_mps.unwrap();
    let merged = measured.merged(&first);
    assert_eq!(merged.measured.max_velocity_mps, Some(top));
    assert_eq!(merged.top_speed_reached, Some(true));
    assert!(merged.top_speed_estimate.is_none());
    assert_eq!(merged.measured.acceleration.last().map(|p| p[0]), Some(top));
    assert_eq!(
        merged.measured.max_acceleration_mps2,
        estimated.result().measured.max_acceleration_mps2
    );
    let routines: Vec<Routine> = merged.routines.iter().map(|o| o.routine).collect();
    assert_eq!(routines, vec![Routine::Translation, Routine::TopSpeed]);
    // a later short run keeps the measured top speed
    let second = serde_json::to_string(&merged).unwrap();
    let again = short(&mut plant).merged(&second);
    assert_eq!(again.measured.max_velocity_mps, Some(top));
    assert_eq!(again.measured.acceleration.last().map(|p| p[0]), Some(top));
    assert_eq!(again.top_speed_reached, Some(true));
}

/// The report ends with the config block, then the module line for a measured
/// wheel radius. Saving to the robot, they hold the result merged with the
/// file saved before; not saving, they hold this run's readings and say so.
/// The readings are rounded to the digits printed, so the report and the file
/// hold the same numbers.
#[test]
fn the_report_ends_with_the_config_line_merged_when_saving() {
    let previous = serde_json::json!({
        "schema": "tempo.calibration/v1",
        "measured": {"wheelRadiusM": 0.05012, "lagS": 0.0312},
        "configured": {}, "routines": [], "notes": [],
    })
    .to_string();
    let run = |extra: serde_json::Value| {
        let mut plant = Plant::new(1.0, 0.03);
        run_settings(
            &mut plant,
            settings_with(&[Routine::Rotation], 1.0, extra),
            false,
            120.0,
        )
        .0
    };
    let mut saving = run(
        serde_json::json!({"saveToRobot": true, "previous": previous,
                                        "savedFile": "tempo/calibration.json"}),
    );
    // before the binding has written the file the report claims no save
    assert!(!saving.report("python").contains("Saved to"));
    saving.saved(Ok(()));
    let report = saving.report("python");
    println!("{report}");
    assert!(
        report.contains("Saved to tempo/calibration.json"),
        "{report}"
    );
    assert!(report.contains("with_measured(...)"), "{report}");
    assert!(report.contains("MeasuredConfigs.saved()"), "{report}");
    assert!(
        report.contains("\n  Set this on the module: .wheel_radius(0.05012)\n"),
        "{report}"
    );
    assert_eq!(report.matches("wheel_radius(").count(), 1, "{report}");
    assert!(report.contains(".lag(0.0312)"), "{report}");
    let w = saving.result().measured.max_angular_velocity_rad_s.unwrap();
    assert_eq!(w, (w * 1000.0).round() / 1000.0);
    assert!(
        report.contains(&format!(".max_angular_velocity({w:.3})")),
        "{report}"
    );
    assert!(report.trim_end().ends_with(')'), "{report}");
    let java = saving.report("java");
    println!("{java}");
    assert!(java.contains("withMeasured(...)"), "{java}");
    assert!(java.contains("MeasuredConfigs.saved()"), "{java}");
    let cpp = saving.report("cpp");
    assert!(cpp.contains("with_measured(...)"), "{cpp}");
    assert!(cpp.contains("tempo::MeasuredConfigs::saved()"), "{cpp}");
    // a write that failed says so, with its reason, and points at no saved file
    saving.saved(Err("Read-only file system".into()));
    let report = saving.report("java");
    assert!(!report.contains("Saved to"), "{report}");
    assert!(
        report.contains("Could not save to tempo/calibration.json: Read-only file system"),
        "{report}"
    );
    assert!(!report.contains("MeasuredConfigs.saved()"), "{report}");
    assert!(
        report.contains("\n  Set this on the module: .wheelRadius(0.05012)\n"),
        "{report}"
    );

    let alone = run(serde_json::json!({}));
    let report = alone.report("java");
    println!("{report}");
    assert!(report.contains("this run's readings only"), "{report}");
    assert!(report.contains("saveToRobot()"), "{report}");
    assert!(!report.contains("wheelRadius("), "{report}");
    assert!(report.contains("\n    new MeasuredConfigs()\n"), "{report}");
    assert!(!report.contains("Saved to"), "{report}");
}

/// Every reading but the wheel radius goes in the block, under each binding's
/// names.
#[test]
fn the_config_block_uses_each_bindings_names() {
    let measured = MeasuredLimits {
        max_velocity_mps: Some(4.6),
        max_acceleration_mps2: Some(8.1),
        max_deceleration_mps2: Some(10.0),
        max_angular_velocity_rad_s: Some(9.5),
        max_angular_acceleration_rad_s2: Some(30.0),
        lag_s: Some(0.04),
        steering_lag_s: Some(0.03),
        wheel_radius_m: Some(0.05012),
        acceleration: vec![[1.0, 8.1]],
        turning: vec![[0.6, 9.1, 34.0]],
    };
    assert_eq!(
        config_line(&measured, "java").unwrap(),
        "new MeasuredConfigs()\n    .maxVelocity(4.600)\n    .maxAcceleration(8.100)\n    \
         .accelerationAt(1.000, 8.100)\n    .maxDeceleration(10.000)\n    \
         .maxAngularVelocity(9.500)\n    .maxAngularAcceleration(30.000)\n    .lag(0.0400)\n    \
         .steeringLag(0.0300)\n    .turningAt(0.600, 9.100, 34.000)"
    );
    let snake = "\n    .max_velocity(4.600)\n    .max_acceleration(8.100)\n    \
                 .acceleration_at(1.000, 8.100)\n    .max_deceleration(10.000)\n    \
                 .max_angular_velocity(9.500)\n    .max_angular_acceleration(30.000)\n    \
                 .lag(0.0400)\n    .steering_lag(0.0300)\n    \
                 .turning_at(0.600, 9.100, 34.000)";
    assert_eq!(
        config_line(&measured, "python").unwrap(),
        format!("MeasuredConfigs(){snake}")
    );
    assert_eq!(
        config_line(&measured, "cpp").unwrap(),
        format!("tempo::MeasuredConfigs{{}}{snake}")
    );
}

/// A run that measured only the wheel radius prints the module line and no
/// block. The reading counts as measured, so the result is not empty: it is
/// saved, and the drive model compares it with the configured radius.
#[test]
fn a_run_that_read_only_the_wheel_radius_prints_the_module_line_and_no_block() {
    let mut plant = Plant::new(1.0, 0.03);
    let (mut calibration, ..) = run_settings(
        &mut plant,
        settings_with(
            &[Routine::WheelRadius],
            1.0,
            serde_json::json!({"saveToRobot": true, "savedFile": "tempo/calibration.json"}),
        ),
        false,
        120.0,
    );
    calibration.saved(Ok(()));
    let measured = &calibration.result().measured;
    let radius = measured.wheel_radius_m.expect("a wheel radius");
    assert_eq!(
        *measured,
        MeasuredLimits {
            wheel_radius_m: Some(radius),
            ..MeasuredLimits::default()
        }
    );
    assert!(!measured.is_empty());
    for (language, method) in [
        ("java", "wheelRadius"),
        ("python", "wheel_radius"),
        ("cpp", "wheel_radius"),
    ] {
        assert_eq!(config_line(measured, language), None);
        let report = calibration.report(language);
        if language == "java" {
            println!("{report}");
        }
        assert!(
            report.contains("Saved to tempo/calibration.json"),
            "{report}"
        );
        assert!(
            report.ends_with(&format!(
                "\n  Set this on the module: .{method}({radius:.5})\n"
            )),
            "{report}"
        );
        for absent in ["MeasuredConfigs", "Paste this", "Nothing was measured"] {
            assert!(!report.contains(absent), "{report}");
        }
    }
}

#[path = "support/swerve_plant.rs"]
mod swerve_plant;

/// What a lag routine showed on a simulated swerve.
struct LagRun {
    calibration: Calibration,
    /// the farthest the robot went across the line it drove, and the
    /// farthest from where it started while it swung (m)
    across: f64,
    farthest: f64,
    /// each loop's time and command, in the robot's frame, whose heading is
    /// held on the line driven
    commands: Vec<(f64, ChassisSpeeds)>,
}

impl LagRun {
    /// The largest change of the commanded velocity over one loop, as an
    /// acceleration (m/s^2), over the loops `of` picks by the commands
    /// before and after.
    fn hardest(&self, of: impl Fn(ChassisSpeeds, ChassisSpeeds) -> bool) -> f64 {
        self.commands
            .windows(2)
            .filter(|pair| of(pair[0].1, pair[1].1))
            .map(|pair| {
                (pair[1].1.vx_mps - pair[0].1.vx_mps).hypot(pair[1].1.vy_mps - pair[0].1.vy_mps)
                    / (pair[1].0 - pair[0].0)
            })
            .fold(0.0, f64::max)
    }

    /// The largest change of the velocity commanded across the line over
    /// one loop, as an acceleration (m/s^2).
    fn hardest_across(&self) -> f64 {
        self.commands
            .windows(2)
            .map(|pair| (pair[1].1.vy_mps - pair[0].1.vy_mps).abs() / (pair[1].0 - pair[0].0))
            .fold(0.0, f64::max)
    }
}

/// How a simulated swerve differs from one that follows its commands and
/// reports its pose exactly.
#[derive(Clone, Copy, Default)]
struct Fault {
    /// the drivetrain drives along its heading only, whatever it is sent
    /// across it
    ignores_across: bool,
    /// the pose reads up to this far (m) to either side of the line, evenly
    noise_m: f64,
}

/// The lag routine under `settings` (the keys of
/// `tempo.calibration-settings/v1` to state beside a swerve's of 4.5 m/s,
/// 9 m/s^2 and 3 m either way) on a swerve whose wheel speed trails its
/// commands by `drive_s` and whose direction of travel by `steer_s`, each
/// first order.
fn lag_routine(settings: serde_json::Value, drive_s: f64, steer_s: f64, fault: Fault) -> LagRun {
    let mut json = serde_json::json!({
        "schema": "tempo.calibration-settings/v1",
        "routines": ["lag"],
        "spaceM": 3.0,
        "drivetrain": "swerve",
        "maxVelocityMps": 4.5,
        "maxAccelerationMps2": 9.0,
        "maxAngularVelocityRadS": 12.5,
        "maxAngularAccelerationRadS2": 30.0,
        "leverArmM": 0.36,
        "wheelRadiusM": 0.0508,
    });
    for (key, value) in settings.as_object().expect("settings") {
        json[key] = value.clone();
    }
    let settings = CalibrationSettings::from_json(&json.to_string()).unwrap();
    let mut calibration = Calibration::new(settings);
    let start = Pose2d {
        x_m: 2.0,
        y_m: 3.0,
        theta_rad: 0.3,
    };
    let mut plant = swerve_plant::SwervePlant::new(start, drive_s, steer_s);
    let (sin, cos) = start.theta_rad.sin_cos();
    let (mut across, mut farthest): (f64, f64) = (0.0, 0.0);
    let mut commands = Vec::new();
    let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut t = 0.0;
    for _ in 0..8_000 {
        let mut pose = plant.pose();
        seed = seed
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        let off = fault.noise_m * (((seed >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0);
        pose.x_m -= off * sin;
        pose.y_m += off * cos;
        let mut command = calibration.tick(t, pose, None, None);
        if *calibration.status() != Status::Running {
            break;
        }
        commands.push((t, command));
        if fault.ignores_across {
            command.vy_mps = 0.0;
        }
        plant.step(command, 0.02);
        let (dx, dy) = (plant.pose().x_m - start.x_m, plant.pose().y_m - start.y_m);
        across = across.max((-dx * sin + dy * cos).abs());
        // only a weave sends the robot across its line at more than the
        // few mm/s that hold it on the line
        if command.vy_mps.abs() > 0.05 {
            farthest = farthest.max(dx.hypot(dy));
        }
        t += 0.02;
    }
    LagRun {
        calibration,
        across,
        farthest,
        commands,
    }
}

/// [`lag_routine`] for a drivetrain of `kind`: the calibration and the
/// farthest the robot went across the line it drove.
fn lag_routine_on_a_swerve(drive_s: f64, steer_s: f64, kind: &str) -> (Calibration, f64) {
    let mut settings = serde_json::json!({"drivetrain": kind});
    if kind == "differential" {
        settings["trackWidthM"] = serde_json::json!(0.6);
    }
    let run = lag_routine(settings, drive_s, steer_s, Fault::default());
    (run.calibration, run.across)
}

/// A weave turns the robot's travel, which asks the wheels for acceleration
/// across it: the speed driven times the rate its direction turns at. It
/// asks no more than the drivetrain accelerates at, from its first loop to
/// its last, and stays inside the space. At 4.5 m/s and 9 m/s^2 a weave at
/// 1.8 m/s swinging every 0.6 s would ask 9.4 m/s^2.
#[test]
fn a_weave_asks_no_more_than_the_drivetrain_accelerates_at() {
    let run = lag_routine(serde_json::json!({}), 0.045, 0.030, Fault::default());
    assert_eq!(*run.calibration.status(), Status::Finished);
    let across = run.hardest_across();
    assert!(
        across > 4.0 && across <= 9.0 * 1.02,
        "the velocity across the line changes by {across:.2} m/s^2"
    );
    // nothing but a weave sends more than 0.3 m/s across the line
    let swinging = run.hardest(|before, after| before.vy_mps.abs().max(after.vy_mps.abs()) > 0.31);
    assert!(
        swinging <= 9.0 * 1.02,
        "a swing changes the velocity by {swinging:.2} m/s^2"
    );
    assert!(
        run.farthest > 1.0 && run.farthest <= 3.0,
        "the weave went {} m from the start",
        run.farthest
    );
    let m = &run.calibration.result().measured;
    assert!((m.steering_lag_s.expect("steering lag") - 0.030).abs() < 0.005);
}

/// With `respectLimits` every command of the weave keeps to the stated
/// acceleration, as a vector: under 1 m/s^2 in 3 m of floor it drives slower
/// and swings slower, and still reads the steering's lag. A weave at the
/// 0.8 m/s that fits two swings of 0.6 s would ask 4.2 m/s^2 across its
/// line on its first loop.
#[test]
fn a_weave_under_respected_limits_keeps_to_the_stated_acceleration() {
    let run = lag_routine(
        serde_json::json!({"spaceM": 1.5, "respectLimits": true, "limits": [4.5, 1.0, 0.0, 0.0]}),
        0.045,
        0.030,
        Fault::default(),
    );
    assert_eq!(*run.calibration.status(), Status::Finished);
    let hardest = run.hardest(|_, _| true);
    assert!(
        hardest <= 1.0 * 1.02,
        "a command changes the velocity by {hardest:.2} m/s^2 under a limit of 1"
    );
    assert!(
        run.farthest > 0.5 && run.farthest <= 1.5,
        "the weave went {} m from the start",
        run.farthest
    );
    assert!(
        run.across > 0.03,
        "the weave swung {} m across its line",
        run.across
    );
    let m = &run.calibration.result().measured;
    let (lag, steering) = (
        m.lag_s.expect("lag"),
        m.steering_lag_s.expect("steering lag"),
    );
    println!("read {lag:.4} for the drive and {steering:.4} for the steering");
    assert!((lag - 0.045).abs() < 0.006, "read {lag:.4} for the drive");
    assert!(
        (steering - 0.030).abs() < 0.006,
        "read {steering:.4} for the steering"
    );
}

/// Where no weave that reads a lag fits the stated acceleration and the
/// space, the routine leaves it out: the ramps' lag is reported and no
/// steering lag.
#[test]
fn a_weave_that_does_not_fit_its_limits_is_left_out() {
    let run = lag_routine(
        serde_json::json!({"spaceM": 0.75, "respectLimits": true, "limits": [4.5, 0.6, 0.0, 0.0]}),
        0.045,
        0.030,
        Fault::default(),
    );
    assert_eq!(*run.calibration.status(), Status::Finished);
    let hardest = run.hardest(|_, _| true);
    assert!(
        hardest <= 0.6 * 1.02,
        "a command changes the velocity by {hardest:.2} m/s^2 under a limit of 0.6"
    );
    assert!(
        run.across < 0.01,
        "{} m across the line with no weave",
        run.across
    );
    let m = &run.calibration.result().measured;
    assert!(m.lag_s.is_some(), "the ramps read the drive's lag");
    assert_eq!(m.steering_lag_s, None);
    assert!(!run.calibration.report("java").contains("steering"));
}

/// A drivetrain that does not steer to what it is sent across its line
/// reads no steering lag, also where the pose reads 5 mm to either side of
/// it: over three swings that noise adds up to more than the weave was sent
/// across the line, and a delay fitted to it is no lag.
#[test]
fn a_drivetrain_that_does_not_steer_reads_no_steering_lag() {
    let fault = Fault {
        ignores_across: true,
        noise_m: 0.005,
    };
    let run = lag_routine(serde_json::json!({}), 0.045, 0.030, fault);
    assert_eq!(*run.calibration.status(), Status::Finished);
    let m = &run.calibration.result().measured;
    let lag = m.lag_s.expect("lag");
    assert!((lag - 0.045).abs() < 0.005);
    assert_eq!(m.steering_lag_s, None);
    assert!(!run.calibration.report("java").contains("steering"));
    // the two lags are one reading: saved over a file that holds both, the
    // drive lag read now does not keep the steering lag read then
    let merged = run
        .calibration
        .merged(&saved_lags(0.05, Some(0.03)))
        .measured;
    assert_eq!(merged.lag_s, Some(lag));
    assert_eq!(merged.steering_lag_s, None);
    assert_eq!(merged.wheel_radius_m, Some(0.05012));
}

/// A calibration file saved earlier with a wheel radius and the lags given.
fn saved_lags(lag_s: f64, steering_lag_s: Option<f64>) -> String {
    let mut measured = serde_json::json!({"wheelRadiusM": 0.05012, "lagS": lag_s});
    if let Some(steering) = steering_lag_s {
        measured["steeringLagS"] = serde_json::json!(steering);
    }
    serde_json::json!({
        "schema": "tempo.calibration/v1",
        "measured": measured,
        "configured": {}, "routines": [], "notes": [],
    })
    .to_string()
}

/// A steering that follows its commands with no lag fits a delay of zero
/// with the whole of its motion explained, and reads a steering lag of
/// zero: a known value, reported, saved in place of an earlier one and read
/// back as zero. It is not the reading of a drivetrain that did not steer.
#[test]
fn a_steering_that_follows_at_once_reads_a_lag_of_zero_and_saves_it() {
    let run = lag_routine(serde_json::json!({}), 0.045, 0.0, Fault::default());
    assert_eq!(*run.calibration.status(), Status::Finished);
    let m = &run.calibration.result().measured;
    assert!((m.lag_s.expect("lag") - 0.045).abs() < 0.005);
    assert_eq!(m.steering_lag_s, Some(0.0));
    let report = run.calibration.report("java");
    assert!(report.contains(".steeringLag(0.0000)"), "{report}");
    assert!(report.contains(", steering 0.000 s"), "{report}");
    let merged = run.calibration.merged(&saved_lags(0.05, Some(0.03)));
    assert_eq!(merged.measured.steering_lag_s, Some(0.0));
    let saved = serde_json::to_value(&merged.measured).unwrap();
    assert_eq!(saved["steeringLagS"], serde_json::json!(0.0));
    let read = MeasuredLimits::from_value(&saved).unwrap();
    assert_eq!(read.steering_lag_s, Some(0.0));
    // through the same pose noise that hides a drivetrain that does not steer
    let noisy = Fault {
        ignores_across: false,
        noise_m: 0.005,
    };
    let run = lag_routine(serde_json::json!({}), 0.045, 0.0, noisy);
    let steering = run.calibration.result().measured.steering_lag_s;
    assert!(
        steering.is_some_and(|lag| lag < 0.003),
        "read {steering:?} through the noise"
    );
}

/// A run that read no lag keeps the pair saved before it.
#[test]
fn a_run_without_the_lag_routine_keeps_the_saved_lags() {
    let mut plant = Plant::new(1.0, 0.03);
    let (calibration, _) = run(&mut plant, &[Routine::Rotation], 1.0);
    let merged = calibration.merged(&saved_lags(0.05, Some(0.03))).measured;
    assert_eq!(merged.lag_s, Some(0.05));
    assert_eq!(merged.steering_lag_s, Some(0.03));
    let merged = calibration.merged(&saved_lags(0.05, Some(0.0))).measured;
    assert_eq!(merged.steering_lag_s, Some(0.0));
}

/// The same noise on a drivetrain that steers leaves its steering lag
/// within a few milliseconds.
#[test]
fn a_steering_lag_reads_through_pose_noise() {
    for (drive_s, steer_s) in [(0.045, 0.030), (0.030, 0.050)] {
        let fault = Fault {
            ignores_across: false,
            noise_m: 0.005,
        };
        let run = lag_routine(serde_json::json!({}), drive_s, steer_s, fault);
        assert_eq!(*run.calibration.status(), Status::Finished);
        let m = &run.calibration.result().measured;
        let steering = m.steering_lag_s.expect("steering lag");
        println!("steering {steer_s} read {steering:.4} through the noise");
        assert!(
            (steering - steer_s).abs() < 0.004,
            "steering {steer_s}: read {steering:.4}"
        );
    }
}

/// A swerve's steering answers through its own loop. The ramps read the lag
/// of the wheel speed and the weaves the lag of the direction of travel,
/// whichever is the longer.
#[test]
fn a_swerve_reads_the_lag_of_its_steering_apart_from_its_drives() {
    for (drive_s, steer_s) in [
        (0.045, 0.030),
        (0.045, 0.045),
        (0.030, 0.050),
        (0.060, 0.015),
    ] {
        let (calibration, across) = lag_routine_on_a_swerve(drive_s, steer_s, "swerve");
        assert_eq!(*calibration.status(), Status::Finished);
        let m = &calibration.result().measured;
        let lag = m.lag_s.expect("lag");
        let steering = m.steering_lag_s.expect("steering lag");
        println!("drive {drive_s} read {lag:.4}, steering {steer_s} read {steering:.4}, {across:.3} m across");
        assert!(
            (lag - drive_s).abs() < 0.005,
            "drive {drive_s}, steering {steer_s}: read {lag:.4} for the drive"
        );
        assert!(
            (steering - steer_s).abs() < 0.005,
            "drive {drive_s}, steering {steer_s}: read {steering:.4} for the steering"
        );
        // the weave swings to one side of its line and back, by the speed
        // across it over the swing's rate: 0.5 * 1.8 m/s * 2 / (2 pi / 0.63 s)
        assert!(across > 0.02 && across < 0.20, "{across} m across the line");
        let report = calibration.report("java");
        assert!(
            report.contains(&format!(".steeringLag({steering:.4})")),
            "{report}"
        );
        assert!(
            report.contains(&format!(
                "Command lag: {lag:.3} s, steering {steering:.3} s"
            )),
            "{report}"
        );
        let report = calibration.report("python");
        assert!(
            report.contains(&format!(".steering_lag({steering:.4})")),
            "{report}"
        );
    }
}

/// A differential drive has no steering to lag: its lag routine drives the
/// ramps alone.
#[test]
fn a_differential_drive_reads_no_steering_lag() {
    let (calibration, across) = lag_routine_on_a_swerve(0.045, 0.045, "differential");
    assert_eq!(*calibration.status(), Status::Finished);
    let m = &calibration.result().measured;
    assert!((m.lag_s.expect("lag") - 0.045).abs() < 0.005);
    assert_eq!(m.steering_lag_s, None);
    assert!(across < 0.01, "{across} m across the line");
    assert!(!calibration.report("java").contains("steering"));
}

/// A long loop while the robot is held at rest, as the first loops are on a
/// roboRIO while the binding loads, does not end the run; one while it is
/// sent motion does.
#[test]
fn a_long_loop_ends_the_run_only_while_the_robot_is_sent_motion() {
    let mut plant = Plant::new(1.0, 0.03);
    let mut calibration = Calibration::new(settings(&[Routine::Rotation], 1.0));
    let mut t = 0.0;
    let mut gap_while_moving = false;
    for k in 0..4000 {
        let pose = plant.pose();
        let speeds = plant.speeds();
        let command = calibration.tick(t, pose, speeds, None);
        if *calibration.status() != Status::Running {
            break;
        }
        plant.step(command, 0.02);
        // the second loop comes 0.7 s late, with the robot held still
        t += if k == 0 { 0.7 } else { 0.02 };
        if k > 100 && command.omega_rad_ps.abs() > 1.0 && !gap_while_moving {
            gap_while_moving = true;
            t += 0.5;
        }
    }
    match calibration.status() {
        Status::Stopped(why) => assert!(why.contains("loop stalled"), "{why}"),
        other => panic!("{other:?}"),
    }
    assert!(gap_while_moving);
    // the run got past its first loops
    assert!(calibration.result().routines[0]
        .note
        .contains("loop stalled"));
}

/// The saved-calibration cases the Java, Python and C++ bindings replay
/// (`tests/fixtures/api/savedCalibration.json`) are decided the same way by
/// the core's reading of a `measured` block, so a file a binding loads is one
/// a configuration accepts.
#[test]
fn the_shared_saved_calibration_cases_match_the_core() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/api/savedCalibration.json");
    let fixture: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let cases = fixture["cases"].as_array().unwrap();
    assert!(cases.len() >= 20);
    for case in cases {
        let name = case["name"].as_str().unwrap();
        let text = case["text"].as_str().unwrap();
        let accepted = serde_json::from_str::<serde_json::Value>(text)
            .ok()
            .filter(|root| root.is_object())
            .map(|root| match root.get("measured") {
                Some(block) => MeasuredLimits::from_value(block).is_ok(),
                None => MeasuredLimits::from_value(&root).is_ok(),
            })
            .unwrap_or(false);
        assert_eq!(accepted, case["valid"].as_bool().unwrap(), "{name}");
    }
}

/// A calibration's steering lag leads the direction of a route's
/// feedforward where the follower latency is the calibrated lag, which the
/// binding says (`route.followerLatencyCalibrated`). A latency the team
/// stated leads both, as one number always has, whatever its value, and so
/// does an estimate, which the route replaces with the lags it reads.
#[test]
fn a_calibrated_steering_lag_leads_where_the_latency_is_the_calibrated_lag() {
    /// where a binding took the follower latency from
    #[derive(Clone, Copy)]
    enum Source {
        Stated,
        Calibrated,
        Estimated,
    }
    let with = |latency: f64, source: Source, measured: serde_json::Value, kind: &str| {
        let mut blob = team_180_blob(measured);
        blob["route"]["followerLatencyS"] = serde_json::json!(latency);
        match source {
            Source::Stated => {}
            Source::Calibrated => {
                blob["route"]["followerLatencyCalibrated"] = serde_json::json!(true)
            }
            Source::Estimated => {
                blob["route"]["followerLatencyEstimated"] = serde_json::json!(true)
            }
        }
        blob["drivetrain"] = serde_json::json!(kind);
        tempo_core::drive_model::ResolvedConfig::from_json(&blob.to_string())
    };
    let both = serde_json::json!({"lagS": 0.0466, "steeringLagS": 0.0342});
    // the binding wrote the calibrated lag as the latency
    let calibrated = with(0.0466, Source::Calibrated, both.clone(), "swerve").unwrap();
    assert_eq!(calibrated.steering_latency(), Some(0.0342));
    // the team stated a latency: another value, or the calibrated lag's own
    let stated = with(0.03, Source::Stated, both.clone(), "swerve").unwrap();
    assert_eq!(stated.steering_latency(), None);
    let stated_alike = with(0.0466, Source::Stated, both.clone(), "swerve").unwrap();
    assert_eq!(stated_alike.steering_latency(), None);
    assert!(!calibrated.same_route(&stated_alike));
    let estimated = with(0.0466, Source::Estimated, both.clone(), "swerve").unwrap();
    assert_eq!(estimated.steering_latency(), None);
    let drive_only = with(
        0.0466,
        Source::Calibrated,
        serde_json::json!({"lagS": 0.0466}),
        "swerve",
    )
    .unwrap();
    assert_eq!(drive_only.steering_latency(), None);
    // a latency is one or the other
    let mut blob = team_180_blob(both.clone());
    blob["route"]["followerLatencyCalibrated"] = serde_json::json!(true);
    blob["route"]["followerLatencyEstimated"] = serde_json::json!(true);
    let refused = tempo_core::drive_model::ResolvedConfig::from_json(&blob.to_string());
    assert!(
        refused.is_err_and(|why| why.contains("followerLatencyCalibrated")),
        "a latency cannot be both calibrated and estimated"
    );
    // a mecanum drive steers nothing
    let mecanum = with(0.0466, Source::Calibrated, both.clone(), "mecanum");
    assert_eq!(
        mecanum.ok().and_then(|config| config.steering_latency()),
        None
    );
    // the two configurations plan the same legs and lead them differently
    assert!(!calibrated.same_route(&drive_only));
    // a route's own block cannot name it: it comes from the measured limits
    let mut blob = team_180_blob(both);
    blob["route"]["followerSteeringLatencyS"] = serde_json::json!(0.03);
    let refused = tempo_core::drive_model::ResolvedConfig::from_json(&blob.to_string());
    assert!(
        refused.is_err_and(|why| why.contains("followerSteeringLatencyS")),
        "a binding's route block may not state the steering latency"
    );
}
