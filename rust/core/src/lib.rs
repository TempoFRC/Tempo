//! Rust core of the Tempo FRC path planning framework.
//!
//! game-pack geometry feeds visibility-graph routing, spline smoothing, and
//! time-parameterized trajectories. Followers and replanners execute routes;
//! the auto runtime coordinates route and event progression.
//! Java, Python, and C++ share the C ABI in [`ffi`].

#![cfg_attr(test, allow(clippy::disallowed_methods))]

extern crate self as tempo_core;

pub mod aim;
pub mod authoring;
pub mod auto_log;
pub mod auto_runtime;
pub mod calibration;
pub mod clearance_margin;
pub(crate) mod contact_sweep;
pub mod drive_model;
pub mod ffi;
pub mod field;
pub mod follower;
pub mod free_heading;
pub mod geometry;
pub mod output_limit;
pub mod pathfinding;
pub(crate) mod plan_reuse;
pub mod portable_math;
pub mod replanner;
pub mod rotation;
pub mod rotation_locks;
pub mod route_join;
pub mod sampled_follower;
pub mod shape;
pub mod sim_physics;
pub mod spline;
pub mod trajectory;
pub mod traversal;
pub mod visibility_graph;
pub mod worker_pool;

pub const VERSION: &str = env!("CARGO_PKG_VERSION");
