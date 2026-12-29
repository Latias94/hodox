use super::{DeterministicFpGuard, MODES, SimdMode, Trace};
use hodox_avoid::*;
use verim::{
    Vec2,
    simd::{Simd, SimdBinaryOp},
};

const DT: f32 = 0.1;
const HEIGHT: [f32; 2] = [0., 1.8];

struct Integrate;
impl SimdBinaryOp for Integrate {
    fn eval<S: Simd>(&self, s: S, position: S::F32s, velocity: S::F32s) -> S::F32s {
        s.add(position, s.mul(velocity, s.splat_f32(DT)))
    }
}

fn direction(index: usize) -> f32 {
    if index % 2 == 0 { 1. } else { -1. }
}

fn agent(index: usize) -> AvoidAgentInput {
    let side = direction(index);
    let rank = (index / 10) as f32;
    let row = ((index / 2) % 5) as f32 - 2.;
    let neighbor = AvoidNeighbor::new(
        AvoidAgentId(index as u64 + 1),
        Vec2::new(-side * (0.45 + rank * 0.5), row * 0.5 + side * 0.18),
        0.15,
        1.25,
        0.45,
    )
    .priority((200 - index) as u8)
    .height_span(HEIGHT)
    .avoidance_layers(1 << (index % 2), 3);
    AvoidAgentInput::from_neighbor(neighbor)
        .avoidance_mask(if index % 7 == 0 { 1 << (index % 2) } else { 3 })
        .speed_limit(1.125)
        .wall_horizon(0.5)
}

fn doorway() -> [WallSegment; 2] {
    [
        WallSegment {
            ends: [Vec2::new(0., -4.), Vec2::new(0., -0.6)],
            clearance: WallClearanceConvention::SolidBoundary,
            height_span: HEIGHT,
        },
        WallSegment {
            ends: [Vec2::new(0., 0.45), Vec2::new(0., 4.)],
            clearance: WallClearanceConvention::ErodedAgentCenter,
            height_span: HEIGHT,
        },
    ]
}

fn velocity(trace: &mut Trace<'_>, outcome: AvoidOutcome) -> [f32; 2] {
    let v = match outcome {
        AvoidOutcome::Feasible(v) => {
            trace.hash.field(&[0]);
            v
        }
        AvoidOutcome::Infeasible {
            fallback,
            violation,
        } => {
            trace.hash.field(&[1]);
            trace.hash.field(&violation.to_bits().to_le_bytes());
            fallback
        }
    };
    [v.x, v.y]
}

pub(super) fn run(trace: &mut Trace<'_>) {
    let walls = doorway();
    for count in [30, 200] {
        trace.hash.field(&(count as u32).to_le_bytes());
        let mut agents: Vec<_> = (0..count).map(agent).collect();
        let mut scratch = AvoidBatchScratch::with_capacity(count, 0, walls.len());
        let mut out = vec![AvoidOutcome::Feasible(Vec2::ZERO); count];
        let mut single = AvoidScratch::with_capacity(count - 1, 0, walls.len());
        let mut peers = Vec::with_capacity(count - 1);
        let mut positions = vec![[0.; 2]; count];
        let mut velocities = vec![[0.; 2]; count];
        let mut next = vec![0.; 2 * count];
        let mut check = vec![0.; 2 * count];
        for step in 0..20 {
            let _guard = DeterministicFpGuard::enter();
            for (i, a) in agents.iter_mut().enumerate() {
                let side = direction(i);
                let steer = (side * 0.18 - a.agent.position.y).clamp(-0.6, 0.6);
                a.preferred_velocity = Vec2::new(side, steer);
                positions[i] = [a.agent.position.x, a.agent.position.y];
            }
            trace
                .hot(|| solve_orca_batch(&agents, &[], &walls, DT, &mut scratch, &mut out))
                .unwrap();
            // Compare both directions of asymmetric pairs and a reciprocal pair.
            for owner in 0..4 {
                peers.clear();
                peers.extend(
                    agents
                        .iter()
                        .enumerate()
                        .filter(|(i, _)| *i != owner)
                        .map(|(_, a)| a.agent),
                );
                let one = trace
                    .hot(|| solve_orca_agent(&agents[owner], &peers, &[], &walls, DT, &mut single))
                    .unwrap();
                assert_eq!(one, out[owner]);
                for value in velocity(trace, one) {
                    trace.hash.field(&value.to_bits().to_le_bytes());
                }
            }
            for (v, &outcome) in velocities.iter_mut().zip(&out) {
                *v = velocity(trace, outcome);
            }
            // ORCA has no backend selector. Compare every component of the
            // host motion update before committing the next batch of inputs.
            trace.hot(|| {
                let integrate = |mode, dst: &mut [f32]| {
                    verim::zip_map_f32_slice(
                        mode,
                        positions.as_flattened(),
                        velocities.as_flattened(),
                        dst,
                        0.,
                        0.,
                        Integrate,
                    )
                    .unwrap()
                };
                integrate(SimdMode::Scalar4, &mut next);
                for &mode in MODES {
                    integrate(mode, &mut check);
                    for (i, (&a, &b)) in next.iter().zip(&check).enumerate() {
                        assert_eq!(
                            a.to_bits(),
                            b.to_bits(),
                            "{mode:?} crowd {count} step {step} component {i}"
                        );
                    }
                }
            });
            for (i, agent) in agents.iter_mut().enumerate() {
                agent.agent.velocity = Vec2::new(velocities[i][0], velocities[i][1]);
                agent.agent.position = Vec2::new(next[2 * i], next[2 * i + 1]);
                for value in [
                    agent.agent.velocity.x,
                    agent.agent.velocity.y,
                    agent.agent.position.x,
                    agent.agent.position.y,
                ] {
                    assert!(value.is_finite());
                    trace.hash.field(&value.to_bits().to_le_bytes());
                }
            }
        }
        for side in [1., -1.] {
            assert!(
                agents
                    .iter()
                    .enumerate()
                    .any(|(i, a)| direction(i) == side && a.agent.position.x * side > 0.)
            );
        }
    }
}
