use hodox::{filter::*, identity::*, *};
use hodox_oracle::{
    ddmin::{ddmin, ddmin_checked, ddmin_indices},
    parity::{run_gate_a_parity, run_gate_a_parity_with_probe},
};
use std::sync::Arc;
use verim::{DVec2 as P, fp_guard::DeterministicFpGuard};

fn assert_minimal(items: &[usize], fails: impl Fn(&[usize]) -> bool) {
    assert!(fails(items));
    for i in 0..items.len() {
        let mut smaller = items.to_vec();
        smaller.remove(i);
        assert!(!fails(&smaller), "redundant item at {i} in {items:?}");
    }
}

#[test]
fn all_four_item_predicates_including_nonmonotone_and_empty_triggers() {
    // Each truth table has one bit for every subset, including the empty set.
    for table in 0..=u16::MAX {
        let fails = |items: &[usize]| {
            let subset = items.iter().fold(0usize, |mask, i| mask | (1 << i));
            table & (1 << subset) != 0
        };
        let result = ddmin_indices(4, fails);
        assert_eq!(result.is_some(), fails(&[0, 1, 2, 3]));
        if let Some(items) = result {
            assert!(items.windows(2).all(|w| w[0] < w[1]));
            assert_minimal(&items, fails);
        }
    }
    assert_eq!(ddmin_indices(0, |_| true), Some(vec![]));
    assert_eq!(ddmin_indices(0, |_| false), None);
    assert_eq!(ddmin_checked(&[1], |_| true), Some(vec![]));
    assert!(ddmin(&[1], |_| false).is_empty());
}

#[test]
fn odd_partitions_test_chunks_before_complements_in_stable_order() {
    let run = || {
        let mut probes = Vec::new();
        let result = ddmin(&[0, 1, 2, 3, 4, 5, 6], |items| {
            probes.push(items.to_vec());
            items.contains(&0) && items.contains(&6)
        });
        assert_eq!(result, [0, 6]);
        probes
    };
    let probes = run();
    assert_eq!(probes, run());
    assert_eq!(
        &probes[2..9],
        &[
            vec![0, 1, 2, 3],
            vec![4, 5, 6],
            vec![0, 1],
            vec![2, 3],
            vec![4, 5],
            vec![6],
            vec![2, 3, 4, 5, 6],
        ]
    );
}

#[test]
fn minimize_twenty_four_world_edits_to_the_two_that_open_a_route() {
    let _guard = DeterministicFpGuard::enter();
    let mut world = NavWorld2d::new();
    let area = NavAreaId::new(0).unwrap();
    let profile = AgentProfile::new(0.125, 0.5, 0.5, 1.).unwrap();
    let mut tx = world.begin_transaction();
    for i in 0..3 {
        let offset = P::X * f64::from(i * 2);
        let vertices = [P::ZERO, P::X, P::ONE, P::Y].map(|p| p + offset);
        let tile = NavTile::new(
            vertices,
            [[0, 1, 2], [0, 2, 3]],
            [area; 2],
            profile,
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap();
        tx.mount_tile(TileCoord(i, 0), Arc::new(tile));
    }
    world.commit(tx).unwrap();
    // All 24 edits admit real directed links. Only two go east, one across
    // each gap. The failure oracle observes reachability without reading IDs.
    let log: Vec<_> = (0..24)
        .map(|step| {
            let (from, to) = match step {
                5 => (0.75, 2.25),
                18 => (2.75, 4.25),
                _ => (4.25, 0.75),
            };
            let y = (step + 4) as f64 / 32.;
            (
                world.allocate_link_id().unwrap(),
                OffMeshLinkDesc2d {
                    start: P::new(from, y).into(),
                    end: P::new(to, y).into(),
                    bidirectional: false,
                    area,
                    cost_multiplier: 1.,
                    tag: step,
                    traversal: OffMeshKind(1),
                    max_snap_distance: 0.01,
                },
            )
        })
        .collect();
    let root = world.capture();
    let fails = |indices: &[usize]| {
        let mut replay = NavWorld2d::new();
        replay.restore(&root);
        for &index in indices {
            let (id, desc) = log[index];
            let mut tx = replay.begin_transaction_at(index as u64 + 1);
            tx.upsert_link(id, desc, OffMeshLinkPolicy::Open);
            replay.commit(tx).unwrap();
        }
        let outcome = replay.view().query().find_path(
            P::new(0.25, 0.5),
            P::new(4.75, 0.5),
            NavQueryFilter::new(profile, NavAreaMask::ALL),
            QueryBudget(10_000),
            &mut QueryScratch::with_capacity(256, 128),
            &mut PathOutput::with_capacity(128),
        );
        assert!(matches!(
            outcome,
            SearchOutcome::Complete | SearchOutcome::Unreachable
        ));
        outcome == SearchOutcome::Complete
    };
    let reduced = ddmin_indices(log.len(), fails).unwrap();
    assert_eq!(reduced, [5, 18]);
    assert_minimal(&reduced, fails);
}

#[test]
fn gate_a_repeats_all_observations_with_backend_checks() {
    let first = run_gate_a_parity();
    assert_eq!(run_gate_a_parity(), first);
    // Pin the combined stream so a repeatable target-specific drift fails too.
    assert_eq!(
        first.gate_a_digest,
        [
            0x27, 0xf5, 0x18, 0x9c, 0x47, 0xfc, 0x56, 0x95, 0xa1, 0xd5, 0x38, 0xec, 0xd2, 0x52,
            0x20, 0xca, 0x69, 0xf9, 0x69, 0xd0, 0xca, 0x39, 0xee, 0xe9, 0xf4, 0x53, 0x9b, 0x2f,
            0xe4, 0xe3, 0x06, 0x1d,
        ]
    );
}

#[test]
fn provisioned_hot_queries_allocate_nothing_in_all_five_scenarios() {
    let control = allocation_counter::measure(|| {
        core::hint::black_box(QueryScratch::with_capacity(32, 32));
    });
    assert!(control.count_total > 0);
    let mut calls = [0; 5];
    let _report = run_gate_a_parity_with_probe(|scenario, query| {
        let counts = allocation_counter::measure(query);
        assert_eq!(
            (counts.count_total, counts.bytes_total),
            (0, 0),
            "scenario {scenario}"
        );
        calls[usize::from(scenario - 1)] += 1;
    });
    assert!(calls.into_iter().all(|count| count > 0));
    // Scenario 5 measures 3 searches at 4 budgets, 8 rays, 2 ranges,
    // 2 FOVs, 6 steering calls and 3 before/after recovery path pairs.
    assert_eq!(calls[4], 3 * 4 + 8 + 2 + 2 + 6 + 3 * 2);
}
