//! complete held-heading builds retain only the spatial, velocity and output buffers.

#![allow(clippy::disallowed_methods)]

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use tempo_core::field::Point2d;
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::Spline;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};

struct CountingAllocator;

thread_local! {
    static ALLOCATIONS: Cell<Option<usize>> = const { Cell::new(None) };
}

fn count_allocation() {
    let _ = ALLOCATIONS.try_with(|count| {
        if let Some(value) = count.get() {
            count.set(Some(value + 1));
        }
    });
}

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        count_allocation();
        System.alloc(layout)
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        count_allocation();
        System.alloc_zeroed(layout)
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        count_allocation();
        System.realloc(pointer, layout, size)
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        System.dealloc(pointer, layout);
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

#[test]
fn held_build_uses_one_velocity_buffer() {
    for segments in [1, 10, 100] {
        let points: Vec<_> = (0..=segments)
            .map(|index| {
                let fraction = index as f64 / segments as f64;
                Point2d::new(1.0 + 12.0 * fraction, 4.0 + (12.0 * fraction).sin())
            })
            .collect();
        let spline = Spline::fit_catmull_rom(&points).unwrap();
        let heading = HeadingSpec::hold(0.3);
        ALLOCATIONS.with(|count| count.set(Some(0)));
        let trajectory =
            Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
        let allocations = ALLOCATIONS.with(|count| count.replace(None).unwrap());
        assert_eq!(allocations, 3, "{segments} segments");
        assert!(trajectory.duration_s().is_finite() && trajectory.duration_s() > 0.0);
        assert!(trajectory.arc_length_m() >= 12.0);
        let midpoint = trajectory.sample(trajectory.duration_s() * 0.5);
        assert!(midpoint.velocity.magnitude() > 0.0);
    }
}
