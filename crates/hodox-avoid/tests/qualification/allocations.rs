//! Standalone V20 check using the workspace oracle's counting allocator.
//! Run from the workspace root with an external `CARGO_TARGET_DIR`.
//!
//! ```sh
//! cargo build --locked --all-targets -p allocation-counter
//! cargo build --locked -p hodox-avoid -p verim
//! dir="$CARGO_TARGET_DIR/debug"
//! rustc --edition 2024 --test crates/hodox-avoid/tests/qualification/allocations.rs \
//!   -L "dependency=$dir" --extern hodox_avoid="$dir/libhodox_avoid.rlib" \
//!   --extern allocation_counter="$dir/liballocation_counter.rlib" -o "$dir/check_allocations"
//! "$dir/check_allocations"
//! ```

#![forbid(unsafe_code)]

use hodox_avoid::*;
use verim::{Vec2, fp_guard::DeterministicFpGuard};

fn assert_no_allocations(run: impl FnOnce()) {
    let counts = allocation_counter::measure(run);
    assert_eq!((counts.count_total, counts.bytes_total), (0, 0));
}

#[test]
fn provisioned_solves_and_capacity_errors_allocate_nothing() {
    let _guard = DeterministicFpGuard::enter();
    const N: usize = 64;
    let agents: [_; N] = core::array::from_fn(|i| {
        let id = ((i * 23) % N) as u64;
        AvoidAgentInput::new(
            AvoidAgentId(id),
            Vec2::X * (i as f32 * 0.125),
            0.25,
            2.0,
            2.0,
        )
        .avoidance_mask((i % 3 != 1) as u32)
        .preferred_velocity(Vec2::X)
    });
    let peers = agents.map(|a| a.agent);
    let obstacles = [PassiveObstacle::new(-Vec2::X * 0.5, 0.25)];
    let walls = [WallSegment::new(
        [-Vec2::X + Vec2::Y, Vec2::X + Vec2::Y],
        WallClearanceConvention::SolidBoundary,
    )];
    let mut out = [AvoidOutcome::Feasible(Vec2::ZERO); N];
    let mut single = AvoidScratch::default();
    let mut batch = AvoidBatchScratch::default();
    let solve_one = |scratch: &mut AvoidScratch| {
        solve_orca_agent(&agents[0], &peers[1..], &obstacles, &walls, 0.125, scratch)
    };
    let solve_all = |scratch: &mut AvoidBatchScratch, out: &mut [AvoidOutcome]| {
        solve_orca_batch(&agents, &obstacles, &walls, 0.125, scratch, out)
    };
    assert_no_allocations(|| {
        assert_eq!(solve_one(&mut single), Err(AvoidError::ScratchTooSmall));
        assert_eq!(
            solve_all(&mut batch, &mut out),
            Err(AvoidError::ScratchTooSmall)
        );
    });
    single.reserve_for(N - 1, obstacles.len(), walls.len());
    batch.reserve_for(N, obstacles.len(), walls.len());
    for _ in 0..2 {
        assert_no_allocations(|| solve_all(&mut batch, &mut out).unwrap());
        assert!(matches!(out[0], AvoidOutcome::Infeasible { .. }));
        assert_no_allocations(|| assert_eq!(solve_one(&mut single), Ok(out[0])));
    }
}
