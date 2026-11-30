//! The drive model's acceleration against the current limit's own torque.
//!
//! A plan may not ask a drivetrain for more than its stated motors, gearing,
//! current limit and mass can give. The torque the current limit buys with
//! no loss at all is that ceiling: `current * kt` per motor through the
//! reduction. The model's launch torque is that less the static share of the
//! loss, and its torque at speed only falls from there, reaching zero at the
//! stated 12 V speed.
//!
//! The follower benchmark's drivetrain (`tests/robot/java_sim`,
//! `FollowerBench.planForPlant`) is the worked case: one Kraken X60 a module
//! at 60 A through 6.03:1 on a 2 in wheel, 55 kg, 4.81584 m/s at 12 V. The
//! current limit gives 10.03 m/s^2 and the model plans 9.16 m/s^2 from rest.
//! The maple-sim plant that benchmark drives leaves rest at 7.0 m/s^2 and
//! tops out at 4.13 m/s (2026-11-13): it damps the chassis velocity at 1.4
//! per second, which no motor constant states, so the benchmark plans with
//! measured limits instead.

use tempo_core::drive_model::{derive, DriveInput, Motor};

const WHEEL_RADIUS_M: f64 = 0.0508;
const MASS_KG: f64 = 55.0;
const MODULES: f64 = 4.0;

/// A Kraken X60 behind `reduction`, as WPILib's `DCMotor.getKrakenX60(1)
/// .withReduction(reduction)` states it.
fn kraken_x60(reduction: f64) -> Motor {
    Motor {
        nominal_voltage: 12.0,
        stall_torque: 7.09 * reduction,
        stall_current: 366.0,
        free_current: 2.0,
        free_speed: 6000.0 * std::f64::consts::TAU / 60.0 / reduction,
    }
}

fn input(current: f64, speed: f64) -> DriveInput {
    DriveInput {
        motor: kraken_x60(6.03),
        current,
        count: MODULES,
        speed,
        radius: WHEEL_RADIUS_M,
        fraction: 1.0,
        group: "drive".into(),
        stall_sample: None,
        speed_sample: None,
    }
}

/// Chassis acceleration (m/s^2) of a wheel torque summed over the modules.
fn acceleration(torque_nm: f64) -> f64 {
    torque_nm / WHEEL_RADIUS_M / MASS_KG
}

#[test]
fn the_benchmark_drivetrain_launches_under_its_current_limit() {
    let model = derive(&input(60.0, 4.81584));
    let ceiling = acceleration(model.gross_torque);
    let launch = acceleration(model.net_torque);
    assert!(
        (ceiling - 10.03).abs() < 0.01,
        "60 A through the reduction gives {ceiling:.3} m/s^2"
    );
    assert!(
        (launch - 9.16).abs() < 0.01,
        "the model launches at {launch:.3} m/s^2"
    );
    assert!(launch < ceiling);
}

#[test]
fn no_speed_asks_for_more_than_the_current_limit_gives() {
    for current in [20.0, 40.0, 60.0, 80.0, 120.0] {
        for speed in [3.0, 4.0, 4.5, 4.81584, 5.2] {
            let model = derive(&input(current, speed));
            assert!(
                model.net_torque <= model.gross_torque,
                "{current} A, {speed} m/s: launch {} N m over the limit's {} N m",
                model.net_torque,
                model.gross_torque
            );
            assert!(model.torque_fade >= 0.0 && model.voltage_torque_slope >= 0.0);
            // the two lines the planner takes the smaller of at each speed
            for step in 0..=20 {
                let v = speed * f64::from(step) / 20.0;
                let limited = model.net_torque - model.torque_fade * v;
                let voltage = model.voltage_torque_slope * (speed - v);
                let torque = limited.min(voltage).max(0.0);
                assert!(
                    torque <= model.gross_torque * (1.0 + 1e-12),
                    "{current} A, {speed} m/s at {v:.2} m/s: {torque} N m over {} N m",
                    model.gross_torque
                );
            }
        }
    }
}
