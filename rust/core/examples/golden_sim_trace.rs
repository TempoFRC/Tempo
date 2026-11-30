use tempo_core::field::Pose2d;
use tempo_core::follower::ChassisSpeeds;
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

// prints the two cross-binding golden traces pinned in sim_physics.rs and in
// the Java, Python and C++ suites: the seeded realism trace, then the
// noise-free field-frame trace every binding's TempoSimulator also replays.
fn main() {
    let cfg = SimPhysicsConfig {
        tick_s: 0.02,
        motor_lag_tau_s: 0.10,
        accel_limit_mps2: 6.0,
        odom_sigma_xy_m: 0.002,
        odom_sigma_theta_rad: 0.001,
        loop_jitter_sigma_s: 0.002,
        seed: 42,
    };
    let mut sim = SimPhysics::new(
        Pose2d {
            x_m: 1.0,
            y_m: 2.0,
            theta_rad: 0.5,
        },
        cfg,
    );
    let cmds = [(1.0, 0.5, 0.25), (1.0, 0.5, 0.25), (2.0, -0.5, -0.25)];
    for (vx, vy, om) in cmds {
        let s = sim.step(ChassisSpeeds {
            vx_mps: vx,
            vy_mps: vy,
            omega_rad_ps: om,
        });
        println!(
            "{:.17e}, {:.17e}, {:.17e}, {:.17e},",
            s.reported_pose.x_m, s.reported_pose.y_m, s.reported_pose.theta_rad, s.t_s
        );
    }

    println!();
    let field_frame = SimPhysicsConfig {
        tick_s: 0.02,
        motor_lag_tau_s: 0.10,
        accel_limit_mps2: 6.0,
        odom_sigma_xy_m: 0.0,
        odom_sigma_theta_rad: 0.0,
        loop_jitter_sigma_s: 0.0,
        seed: 42,
    };
    let mut sim = SimPhysics::new(
        Pose2d {
            x_m: 1.0,
            y_m: 2.0,
            theta_rad: 0.5,
        },
        field_frame,
    );
    for step in 1..=50 {
        let s = sim.step(ChassisSpeeds {
            vx_mps: 2.0,
            vy_mps: 0.5,
            omega_rad_ps: 3.0,
        });
        if step % 10 == 0 {
            println!(
                "{:.17e}, {:.17e}, {:.17e},",
                s.true_pose.x_m, s.true_pose.y_m, s.true_pose.theta_rad
            );
        }
    }
}
