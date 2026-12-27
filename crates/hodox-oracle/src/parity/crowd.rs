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
    AvoidAgentInput {
        id: AvoidAgentId(index as u64 + 1),
        position: Vec2::new(-side * (0.45 + rank * 0.5), row * 0.5 + side * 0.18),
        velocity: Vec2::ZERO,
        preferred_velocity: Vec2::ZERO,
        radius: 0.15,
        max_speed: 1.25,
        height_span: HEIGHT,
    }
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

pub(super) fn run(trace: &mut Trace<'_>) {
    let walls = doorway();
    for count in [30, 200] {
        trace.hash.field(&(count as u32).to_le_bytes());
        let mut agents: Vec<_> = (0..count).map(agent).collect();
        let mut scratch = AvoidScratch::with_batch_capacities(count, 0, walls.len());
        let mut out = vec![AvoidOutcome::Feasible(Vec2::ZERO); count];
        let mut positions = vec![[0.; 2]; count];
        let mut velocities = vec![[0.; 2]; count];
        let mut next = vec![0.; 2 * count];
        let mut check = vec![0.; 2 * count];
        for step in 0..20 {
            let _guard = DeterministicFpGuard::enter();
            for (i, a) in agents.iter_mut().enumerate() {
                let side = direction(i);
                let steer = (side * 0.18 - a.position.y).clamp(-0.6, 0.6);
                a.preferred_velocity = Vec2::new(side, steer);
                positions[i] = [a.position.x, a.position.y];
            }
            trace
                .hot(|| {
                    solve_orca_batch_with_options(
                        &agents,
                        &[],
                        &walls,
                        AvoidParams { horizon: 0.45 },
                        AvoidOptions {
                            time_step: DT,
                            ..AvoidOptions::default()
                        },
                        &mut scratch,
                        &mut out,
                    )
                })
                .unwrap();
            for (v, &outcome) in velocities.iter_mut().zip(&out) {
                let velocity = match outcome {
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
                *v = [velocity.x, velocity.y];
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
                agent.velocity = Vec2::new(velocities[i][0], velocities[i][1]);
                agent.position = Vec2::new(next[2 * i], next[2 * i + 1]);
                for value in [
                    agent.velocity.x,
                    agent.velocity.y,
                    agent.position.x,
                    agent.position.y,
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
                    .any(|(i, a)| direction(i) == side && a.position.x * side > 0.)
            );
        }
    }
}
