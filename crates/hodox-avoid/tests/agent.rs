//! Single-agent and batch contracts for directed avoidance.

use hodox_avoid::*;
use verim::{DVec2, Vec2, fp_guard::DeterministicFpGuard};

const DT: f32 = 0.125;
const STILL: AvoidOutcome = AvoidOutcome::Feasible(Vec2::ZERO);
const OWNER: AvoidAgentInput = AvoidAgentInput::new(AvoidAgentId(9), Vec2::ZERO, 0.5, 2.0, 1.0);

fn bits(outcome: AvoidOutcome) -> [u32; 4] {
    let (tag, v, loss) = match outcome {
        AvoidOutcome::Feasible(v) => (0, v, 0.0),
        AvoidOutcome::Infeasible {
            fallback,
            violation,
        } => (1, fallback, violation),
    };
    [tag, v.x.to_bits(), v.y.to_bits(), loss.to_bits()]
}

// Compare both paths with reversed scene and neighbor order. Reuse the
// same buffers across owners with different visibility and constraint counts.
fn parity(
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
) -> Vec<AvoidOutcome> {
    let _guard = DeterministicFpGuard::enter();
    let mut batch = AvoidBatchScratch::with_capacity(agents.len(), obstacles.len(), walls.len());
    let mut single = AvoidScratch::with_capacity(agents.len() - 1, obstacles.len(), walls.len());
    let mut out = vec![STILL; agents.len()];
    solve_orca_batch(agents, obstacles, walls, DT, &mut batch, &mut out).unwrap();
    let reversed: Vec<_> = agents.iter().copied().rev().collect();
    let obstacles: Vec<_> = obstacles.iter().copied().rev().collect();
    let walls: Vec<_> = walls.iter().copied().rev().collect();
    let mut other = vec![STILL; agents.len()];
    solve_orca_batch(&reversed, &obstacles, &walls, DT, &mut batch, &mut other).unwrap();
    for (i, owner) in agents.iter().enumerate() {
        let mut peers: Vec<_> = reversed
            .iter()
            .map(|a| a.agent)
            .filter(|a| a.id != owner.agent.id)
            .collect();
        assert_eq!(bits(out[i]), bits(other[agents.len() - 1 - i]));
        for _ in 0..2 {
            let result =
                solve_orca_agent(owner, &peers, &obstacles, &walls, DT, &mut single).unwrap();
            assert_eq!(bits(out[i]), bits(result), "owner {owner:?}");
            peers.reverse();
        }
    }
    out
}

#[test]
fn directed_masks_choose_the_correct_horizon_and_share() {
    let a = AvoidAgentInput::new(AvoidAgentId(99), Vec2::ZERO, 0.5, 2.0, 4.0)
        .avoidance_group(1)
        .preferred_velocity(Vec2::X * 1.5);
    let b = AvoidNeighbor::new(AvoidAgentId(3), Vec2::X * 2.0, 0.5, 2.0, 1.0).priority(2);
    // A has four seconds to close a one-unit gap unilaterally. Reciprocal
    // motion uses B's one-second window with shares 3/4 and 1/4.
    for (ma, mb, va, vb) in [
        (0, 0, 1.5, 1.5),
        (0, 1, 1.5, 1.0),
        (2, 0, 0.25, 1.5),
        (2, 1, 0.75, 0.25),
    ] {
        let b = AvoidAgentInput::from_neighbor(b.avoidance_layers(2, mb))
            .preferred_velocity(-Vec2::X * 1.5);
        let out = parity(&[a.avoidance_mask(ma), b], &[], &[]);
        assert_eq!(
            out,
            [
                AvoidOutcome::Feasible(Vec2::X * va),
                AvoidOutcome::Feasible(-Vec2::X * vb)
            ]
        );
    }
}

#[test]
fn one_way_peers_share_the_passive_tier_and_outrank_reciprocal_peers() {
    let right = AvoidAgentInput::new(AvoidAgentId(8), Vec2::X, 0.5, 2.0, 1.0).avoidance_mask(0);
    let left = AvoidAgentInput::new(AvoidAgentId(1), -Vec2::X * 0.75, 0.5, 2.0, 1.0);
    let deficit = |outcome| {
        let AvoidOutcome::Infeasible {
            fallback,
            violation,
        } = outcome
        else {
            panic!("conflicting constraints")
        };
        (fallback.x, violation)
    };
    // Right requires vx <= 0. The overlapping reciprocal peer asks for vx >= 1.
    assert_eq!(
        deficit(parity(&[OWNER, left, right], &[], &[])[0]),
        (0.0, 0.125)
    );
    // Make the same left disc prescribed. Its vx >= 2 is now balanced
    // against the right peer in the same tier.
    let obstacle = PassiveObstacle::new(left.agent.position, left.agent.radius);
    assert_eq!(
        deficit(parity(&[OWNER, right], &[obstacle], &[])[0]),
        (1.0, 0.125)
    );
}

#[test]
fn power_of_two_reach_across_zero_keeps_the_boundary_pair() {
    for scale in [0.125, 1.0, 32.0] {
        for axis in [Vec2::X, Vec2::Y] {
            let disc = |id, x| {
                AvoidAgentInput::new(
                    AvoidAgentId(id),
                    axis * (x * scale),
                    0.25 * scale,
                    0.25 * scale,
                    1.0,
                )
            };
            let a = disc(5, -1e-17_f32)
                .preferred_velocity(axis * scale)
                .priority(2);
            let b = disc(1, 1.0);
            assert_eq!(
                parity(&[a, b], &[], &[])[0],
                AvoidOutcome::Feasible(axis * (0.125 * scale))
            );
        }
    }
}

#[test]
fn one_way_reach_uses_the_owners_window_and_the_peers_actual_speed() {
    let a = AvoidAgentInput::new(AvoidAgentId(7), -Vec2::X * 0.25, 0.5, 0.0, 4.0);
    let b = AvoidAgentInput::new(AvoidAgentId(5), Vec2::X * 33.0, 0.5, 0.0, DT)
        .velocity(-Vec2::X * 16.0);
    assert_eq!(parity(&[a, b], &[], &[])[0], STILL);
    assert!(matches!(parity(&[a, b.avoidance_mask(0)], &[], &[])[0],
        AvoidOutcome::Infeasible { violation, .. } if violation > 0.0));
}

#[test]
fn retry_limits_only_the_speed_disc_and_reciprocal_reach_uses_the_shorter_window() {
    let a = AvoidAgentInput::new(AvoidAgentId(7), Vec2::ZERO, 0.5, 2.0, 4.0)
        .preferred_velocity(Vec2::X)
        .speed_limit(0.5)
        .priority(6);
    let peer = |x| AvoidAgentInput::new(AvoidAgentId(1), Vec2::X * x, 0.5, 0.0, 1.0);
    // With a one-second window the exact reach is 3 even on a slower retry.
    assert_eq!(
        parity(&[a, peer(3.0)], &[], &[])[0],
        AvoidOutcome::Feasible(Vec2::X * 0.25)
    );
    assert_eq!(
        parity(&[a, peer(3.0_f32.next_up())], &[], &[])[0],
        AvoidOutcome::Feasible(Vec2::X * 0.5)
    );
}

#[test]
fn height_overlap_includes_a_shared_endpoint_in_both_directions() {
    let a = OWNER.height_span([0.0, 1.0]).preferred_velocity(Vec2::X);
    let b =
        AvoidAgentInput::new(AvoidAgentId(1), Vec2::X, 0.5, 1.0, 1.0).preferred_velocity(-Vec2::X);
    assert_eq!(
        parity(&[a, b.height_span([1.0, 2.0])], &[], &[]),
        [STILL, STILL]
    );
    assert_eq!(
        parity(&[a, b.height_span([1.0_f32.next_up(), 2.0])], &[], &[]),
        [
            AvoidOutcome::Feasible(Vec2::X),
            AvoidOutcome::Feasible(-Vec2::X)
        ]
    );
}

#[test]
fn scene_permutations_preserve_feasible_and_fallback_bits() {
    let walls = [0.25, -1.0].map(|x| {
        WallSegment::new(
            [Vec2::new(x, -2.0), Vec2::new(x, 2.0)],
            WallClearanceConvention::SolidBoundary,
        )
    });
    let obstacles = [
        PassiveObstacle::new(Vec2::Y, 0.5).velocity(-Vec2::Y),
        PassiveObstacle::new(-Vec2::Y, 0.3),
    ];
    let mut inputs: [_; 24] = core::array::from_fn(|i| {
        let id = (i * 7) % 24;
        let p = Vec2::new((i % 6) as f32, (i / 6) as f32) * 0.375;
        let peer = AvoidNeighbor::new(
            AvoidAgentId(id as u64),
            p,
            0.25,
            1.0,
            DT * (1 + i % 5) as f32,
        )
        .avoidance_layers(1 << (i % 2), (i % 4) as u32)
        .priority((id * 11) as u8)
        .velocity(Vec2::new(-0.25, 0.125) * i as f32);
        AvoidAgentInput::from_neighbor(peer)
            .preferred_velocity(Vec2::new(0.75, -0.25))
            .wall_horizon(0.5)
            .speed_limit(0.75)
    });
    inputs[23] = inputs[23].height_span([2.0, 4.0]);
    let out = parity(&inputs, &obstacles, &walls);
    assert!(
        out.iter()
            .any(|v| matches!(v, AvoidOutcome::Infeasible {violation, ..} if *violation > 0.0))
    );
    assert!(matches!(out[23], AvoidOutcome::Feasible(_)));
}

#[test]
fn distant_passive_disc_still_clips_an_off_axis_preference() {
    let preferred = Vec2::new(0.75, -0.5);
    let owner = AvoidAgentInput::new(AvoidAgentId(7), Vec2::ZERO, 0.5, 1.0, 1.0)
        .velocity(Vec2::Y)
        .preferred_velocity(preferred);
    let obstacle = PassiveObstacle::new(Vec2::X * 2.0625, 0.5);
    // A neighbor here is out of reach. A prescribed obstacle still contributes
    // its oblique cutoff plane, even though its swept box misses the owner.
    let peer =
        AvoidAgentInput::new(AvoidAgentId(2), obstacle.position, 0.5, 0.0, 1.0).avoidance_mask(0);
    assert_eq!(
        parity(&[owner, peer], &[], &[])[0],
        AvoidOutcome::Feasible(preferred)
    );
    let AvoidOutcome::Feasible(v) = parity(&[owner], &[obstacle], &[])[0] else {
        panic!("expected an oblique projection")
    };
    // Project onto the tangent at the nearest point of the unit cutoff circle.
    let center = DVec2::from(obstacle.position);
    let radial = DVec2::Y - center;
    let normal = radial / radial.length();
    let goal = DVec2::from(preferred);
    let projected = goal + normal * (center + normal - goal).dot(normal);
    assert!((DVec2::from(v) - projected).length() < 1e-6);
}

#[test]
fn platform_velocity_2d_uses_positive_z_and_world_space_lever_arm() {
    let island = Vec2::new(3.0, -2.0);
    let arm = Vec2::new(4.0, 1.0);
    let yaw = core::f32::consts::FRAC_PI_2;
    let world = platform_world_velocity_2d(island, 2.0, arm, yaw, Vec2::X);
    assert!((world - Vec2::new(1.0, 7.0)).length() < 1e-6);
    let back = platform_local_velocity_2d(island, 2.0, arm, yaw, world);
    assert!((back - Vec2::X).length() < 1e-6);
    let huge = Vec2::Y * f32::MAX;
    assert_eq!(
        platform_world_velocity_2d(-huge, 2.0, Vec2::X * f32::MAX, 0.0, Vec2::ZERO),
        huge
    );
}

#[test]
fn invalid_inputs_are_rejected_before_filtering_or_writing_any_output() {
    let peer = AvoidNeighbor::new(AvoidAgentId(2), Vec2::X, 0.5, 1.0, DT).avoidance_layers(0, 0);
    let mut single = AvoidScratch::with_capacity(2, 1, 1);
    let mut batch = AvoidBatchScratch::with_capacity(3, 1, 1);
    let mut reject = |owner: AvoidAgentInput,
                      peers: &[AvoidNeighbor],
                      obstacles: &[PassiveObstacle],
                      walls: &[WallSegment],
                      dt| {
        assert_eq!(
            solve_orca_agent(&owner, peers, obstacles, walls, dt, &mut single),
            Err(AvoidError::InvalidInput)
        );
        let mut inputs: Vec<_> = peers
            .iter()
            .copied()
            .map(AvoidAgentInput::from_neighbor)
            .collect();
        inputs.push(owner);
        let sentinel = [
            AvoidOutcome::Feasible(Vec2::X),
            STILL,
            AvoidOutcome::Feasible(-Vec2::Y),
        ];
        let mut out = sentinel;
        assert_eq!(
            solve_orca_batch(&inputs, obstacles, walls, dt, &mut batch, &mut out),
            Err(AvoidError::InvalidInput)
        );
        assert_eq!(out.map(bits), sentinel.map(bits));
    };
    for dt in [0.0, -1.0, f32::NAN, f32::INFINITY] {
        reject(OWNER, &[peer], &[], &[], dt);
    }
    for invalid in [
        OWNER.wall_horizon(DT.next_down()),
        OWNER.wall_horizon(f32::INFINITY),
        OWNER.speed_limit(-0.1),
        OWNER.speed_limit(OWNER.agent.max_speed.next_up()),
        OWNER.speed_limit(f32::NAN),
        OWNER.preferred_velocity(Vec2::splat(f32::NAN)),
    ] {
        reject(invalid, &[peer], &[], &[], DT);
    }
    for invalid in [
        AvoidNeighbor {
            horizon: DT.next_down(),
            ..peer
        },
        AvoidNeighbor {
            horizon: f32::INFINITY,
            ..peer
        },
        AvoidNeighbor {
            position: Vec2::splat(f32::NAN),
            ..peer
        },
        AvoidNeighbor {
            radius: 0.0,
            ..peer
        },
        AvoidNeighbor {
            radius: f32::INFINITY,
            ..peer
        },
        AvoidNeighbor {
            max_speed: -1.0,
            ..peer
        },
        AvoidNeighbor {
            max_speed: f32::INFINITY,
            ..peer
        },
        peer.height_span([1.0, 0.0]),
        peer.height_span([0.0, f32::NAN]),
        peer.velocity(Vec2::splat(f32::INFINITY)),
    ] {
        reject(OWNER, &[invalid], &[], &[], DT);
        reject(
            AvoidAgentInput::from_neighbor(invalid)
                .wall_horizon(DT)
                .speed_limit(0.0),
            &[OWNER.agent],
            &[],
            &[],
            DT,
        );
    }
    reject(OWNER, &[peer, peer], &[], &[], DT);
    reject(OWNER, &[OWNER.agent], &[], &[], DT);
    reject(
        OWNER,
        &[peer],
        &[PassiveObstacle::new(Vec2::ZERO, -0.1)],
        &[],
        DT,
    );
    reject(
        OWNER,
        &[peer],
        &[],
        &[WallSegment::new(
            [Vec2::X; 2],
            WallClearanceConvention::SolidBoundary,
        )],
        DT,
    );
}

#[test]
fn scratch_checks_full_slice_lengths_before_solving_and_can_grow_for_retry() {
    let peer = AvoidNeighbor::new(AvoidAgentId(1), Vec2::Y, 0.5, 1.0, DT).avoidance_mask(0);
    let agents = [OWNER, AvoidAgentInput::from_neighbor(peer)];
    let obstacles = [PassiveObstacle::new(Vec2::X, 0.5).height_span([3.0, 4.0])];
    let walls = [WallSegment::new(
        [Vec2::ZERO, Vec2::X],
        WallClearanceConvention::SolidBoundary,
    )
    .height_span([3.0, 4.0])];
    let sentinel = [AvoidOutcome::Infeasible {
        fallback: -Vec2::Y,
        violation: 0.75,
    }; 3];
    for (n, o, w) in [(0, 1, 1), (1, 0, 1), (1, 1, 0)] {
        let mut single = AvoidScratch::with_capacity(n, o, w);
        let mut batch = AvoidBatchScratch::with_capacity(n + 1, o, w);
        assert!(!single.can_fit(1, 1, 1));
        assert!(!batch.can_fit(2, 1, 1));
        let mut out = sentinel;
        assert_eq!(
            solve_orca_agent(&OWNER, &[peer], &obstacles, &walls, DT, &mut single),
            Err(AvoidError::ScratchTooSmall)
        );
        assert_eq!(
            solve_orca_batch(&agents, &obstacles, &walls, DT, &mut batch, &mut out),
            Err(AvoidError::ScratchTooSmall)
        );
        assert_eq!(out.map(bits), sentinel.map(bits));
        assert!(!single.can_fit(1, 1, 1));
        assert!(!batch.can_fit(2, 1, 1));
        single.reserve_for(1, 1, 1);
        batch.reserve_for(2, 1, 1);
        assert!(single.can_fit(1, 1, 1));
        assert!(batch.can_fit(2, 1, 1));
        assert_eq!(
            solve_orca_batch(&agents, &obstacles, &walls, DT, &mut batch, &mut out[..1]),
            Err(AvoidError::ScratchTooSmall)
        );
        assert_eq!(out.map(bits), sentinel.map(bits));
        solve_orca_batch(&agents, &obstacles, &walls, DT, &mut batch, &mut out).unwrap();
        assert_eq!(out[2], sentinel[2]);
        assert_eq!(
            solve_orca_agent(&OWNER, &[peer], &obstacles, &walls, DT, &mut single),
            Ok(out[0])
        );
        single.reserve_for(3, 2, 2);
        batch.reserve_for(4, 2, 2);
        assert!(single.can_fit(3, 2, 2));
        assert!(batch.can_fit(4, 2, 2));
    }
}

#[test]
fn common_velocity_does_not_hide_passive_or_reciprocal_separation() {
    let _guard = DeterministicFpGuard::enter();
    let speed = 2.0_f32.powi(54);
    let velocity = Vec2::X * speed;
    let owner = AvoidAgentInput::new(AvoidAgentId(1), Vec2::ZERO, 0.5, speed, 1.0)
        .velocity(velocity)
        .preferred_velocity(velocity);
    let mut scratch = AvoidScratch::with_capacity(1, 1, 0);
    for sign in [1.0, -1.0] {
        let position = Vec2::X * (sign * 0.5);
        let obstacle = PassiveObstacle::new(position, 0.5).velocity(velocity);
        let peer =
            AvoidNeighbor::new(AvoidAgentId(2), position, 0.5, speed, 1.0).velocity(velocity);
        for (neighbors, obstacles, required) in [
            (&[][..], &[obstacle][..], 0.5),
            (&[peer][..], &[][..], 0.25),
            (&[peer.avoidance_mask(0)][..], &[][..], 0.5),
        ] {
            let result =
                solve_orca_agent(&owner, neighbors, obstacles, &[], 1.0, &mut scratch).unwrap();
            if sign > 0.0 {
                let AvoidOutcome::Feasible(v) = result else {
                    panic!("{result:?}")
                };
                assert!(f64::from(speed) - f64::from(v.x) >= required);
            } else {
                // Separating to the right would exceed the speed limit.
                assert_eq!(
                    result,
                    AvoidOutcome::Infeasible {
                        fallback: velocity,
                        violation: required as f32
                    }
                );
            }
        }
    }
}

#[test]
fn speed_disc_rejects_a_positive_square_below_half_a_binary64_ulp() {
    let tiny = f32::from_bits((127 - 27) << 23);
    let inward = 1.0_f32.next_down();
    for (preferred, expected) in [
        (Vec2::new(1.0, tiny), Vec2::new(inward, tiny)),
        (Vec2::new(tiny, -1.0), Vec2::new(tiny, -inward)),
    ] {
        let owner = OWNER.preferred_velocity(preferred).speed_limit(1.0);
        assert_eq!(DVec2::from(preferred).length_squared(), 1.0);
        assert_eq!(
            parity(&[owner], &[], &[])[0],
            AvoidOutcome::Feasible(expected)
        );
    }
}

#[test]
fn inward_rounding_cannot_bypass_contact_constraints_or_restore_an_overspeed_neighbor() {
    let tiny = f32::from_bits((127 - 27) << 23);
    let preferred = Vec2::new(1.0, tiny);
    let owner = OWNER.preferred_velocity(preferred).speed_limit(1.0);
    // At contact these require vx >= 1 and vy >= 2^-27. Moving inward
    // breaks contact clearance, and restoring vx would break the speed cap.
    let obstacles = [
        PassiveObstacle::new(-Vec2::X, 0.5).velocity(Vec2::X),
        PassiveObstacle::new(-Vec2::Y, 0.5).velocity(Vec2::Y * tiny),
    ];
    let result = parity(&[owner], &obstacles, &[])[0];
    let AvoidOutcome::Infeasible {
        fallback,
        violation,
    } = result
    else {
        panic!("{result:?}")
    };
    assert_eq!(fallback, Vec2::new(1.0_f32.next_down(), tiny));
    assert!(violation > 0.0);
}

fn crowd(count: usize, outliers: bool) -> Vec<AvoidAgentInput> {
    (0..count)
        .map(|i| {
            let x = (i % 20) as f32 * 0.875 - 2.0;
            let y = (i / 20) as f32 * 0.75 - 1.0;
            let floor = (i % 3) as f32;
            let speed = if outliers && i == 31 { 4096.0 } else { 0.375 };
            let horizon = if outliers && i == 1 {
                65536.0
            } else {
                DT * (1 + i % 5) as f32
            };
            AvoidAgentInput::new(
                AvoidAgentId((i * 73 % 211) as u64),
                Vec2::new(x, y),
                0.375,
                1.25,
                horizon,
            )
            .velocity(Vec2::new(-speed, 0.25))
            .height_span([floor, floor + 1.0])
            .avoidance_group(1 << (i % 2))
            .avoidance_mask([0, 3, 1, 2][i % 4])
            .priority((i * 37) as u8)
            .wall_horizon(0.5)
            .preferred_velocity(Vec2::new(1.0, -0.625))
        })
        .collect()
}

fn layered_scene() -> (Vec<PassiveObstacle>, Vec<WallSegment>) {
    let mut obstacles = Vec::new();
    let mut walls = Vec::new();
    // Sparse floors straddle multiple mask words and share closed endpoints.
    for i in (0..73).rev() {
        let bottom = if i % 17 == 0 { (i % 3) as f32 } else { 5.0 };
        let height = [bottom, bottom + 1.0];
        let x = (i as f32 - 8.0) * 0.25;
        obstacles.push(
            PassiveObstacle::new(Vec2::new(x, 0.25), 0.5)
                .height_span(height)
                .velocity(-Vec2::Y),
        );
        let clearance = if i % 2 == 0 {
            WallClearanceConvention::SolidBoundary
        } else {
            WallClearanceConvention::ErodedAgentCenter
        };
        walls.push(
            WallSegment::new([Vec2::new(x, -2.0), Vec2::new(x, 5.0)], clearance)
                .height_span(height),
        );
    }
    (obstacles, walls)
}

#[test]
fn prepared_and_csr_match_full_neighborhood_and_original_batch_bits() {
    let _guard = DeterministicFpGuard::enter();
    let (mut obstacles, mut walls) = layered_scene();
    let scene = PreparedAvoidScene::new(&obstacles, &walls).unwrap();
    obstacles.reverse();
    walls.reverse();
    let mut prepared = scene.scratch_with_capacity(199);
    let mut single = AvoidScratch::with_capacity(199, obstacles.len(), walls.len());
    let mut batch = AvoidBatchScratch::with_capacity(200, obstacles.len(), walls.len());
    let mut out = [STILL; 201];
    // Original batch fingerprints include the outcome tag, both velocity
    // components and the violation. Reuse all buffers across size changes.
    for (n, outliers, expected) in [
        (200, true, 0xcabf_810d_98da_9a04),
        (0, false, 0),
        (1, false, 0xc8ab_a449_ab47_feab),
        (32, false, 0xa38b_5992_fb58_0c76),
        (200, false, 0x3414_90e0_ec6b_d56c),
    ] {
        let agents = crowd(n, outliers);
        let sentinel = bits(out[n]);
        solve_orca_batch(&agents, &obstacles, &walls, DT, &mut batch, &mut out).unwrap();
        assert_eq!(bits(out[n]), sentinel);
        let mut digest = 0u64;
        for (owner, &result) in agents.iter().zip(&out) {
            let peers: Vec<_> = agents
                .iter()
                .rev()
                .map(|a| a.agent)
                .filter(|p| p.id != owner.agent.id)
                .collect();
            let reference =
                solve_orca_agent(owner, &peers, &obstacles, &walls, DT, &mut single).unwrap();
            let cached = scene
                .solve_orca_agent(owner, &peers, DT, &mut prepared)
                .unwrap();
            assert_eq!(
                bits(result),
                bits(reference),
                "batch owner {:?}",
                owner.agent.id
            );
            assert_eq!(
                bits(cached),
                bits(reference),
                "prepared owner {:?}",
                owner.agent.id
            );
            for word in bits(result) {
                digest = digest.wrapping_mul(0x100000001b3) ^ u64::from(word);
            }
        }
        assert_eq!(digest, expected, "n={n}, outliers={outliers}");
    }
}

#[test]
fn prepared_scene_rejects_invalid_inputs_and_checks_worker_capacity() {
    let obstacle = PassiveObstacle::new(Vec2::ZERO, 0.5);
    let bad_wall = WallSegment::new([Vec2::X; 2], WallClearanceConvention::SolidBoundary);
    assert_eq!(
        PreparedAvoidScene::new(&[], &[bad_wall]).unwrap_err(),
        AvoidError::InvalidInput
    );
    assert_eq!(
        PreparedAvoidScene::new(&[obstacle.height_span([1.0, 0.0])], &[]).unwrap_err(),
        AvoidError::InvalidInput
    );
    let scene = PreparedAvoidScene::new(&[obstacle], &[]).unwrap();
    let mut scratch = AvoidScratch::default();
    assert_eq!(
        scene.solve_orca_agent(&OWNER, &[], DT, &mut scratch),
        Err(AvoidError::ScratchTooSmall)
    );
    scratch = scene.scratch_with_capacity(1);
    assert_eq!(
        scene.solve_orca_agent(&OWNER, &[OWNER.agent], DT, &mut scratch),
        Err(AvoidError::InvalidInput)
    );
    assert_eq!(
        scene.solve_orca_agent(&OWNER, &[], 0.0, &mut scratch),
        Err(AvoidError::InvalidInput)
    );
}
