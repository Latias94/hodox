//! Two queues share a doorway just wide enough for two discs abreast.
#![forbid(unsafe_code)]

use hodox_avoid::{
    AvoidAgentId, AvoidAgentInput, AvoidOutcome, AvoidParams, AvoidScratch,
    WallClearanceConvention,
    WallClearanceConvention::*,
    WallSegment, solve_orca_batch,
    verim::{Vec2, fp_guard::DeterministicFpGuard},
};

const COUNT: usize = 30;
const RADIUS: f32 = 0.2;
const HALF_OPENING: f32 = 0.5;
const DT: f32 = 1. / 60.;

fn direction(i: usize) -> f32 {
    if i % 2 == 0 { 1. } else { -1. }
}

fn run(clearance: WallClearanceConvention) {
    // The same physical jambs can be supplied as raw or center-space geometry.
    let gap = match clearance {
        SolidBoundary => HALF_OPENING,
        ErodedAgentCenter => HALF_OPENING - RADIUS,
    };
    let walls = [-1., 1.]
        .map(|side| WallSegment::new([Vec2::Y * (side * gap), Vec2::Y * (side * 5.)], clearance));
    let mut agents: [_; COUNT] = core::array::from_fn(|i| {
        let distance = 1.5 + (i / 2) as f32 * 0.65;
        AvoidAgentInput::new(
            AvoidAgentId(i as u64),
            Vec2::new(-direction(i) * distance, 0.),
            RADIUS,
            1.5,
        )
    });
    let mut scratch = AvoidScratch::with_batch_capacities(COUNT, 0, walls.len());
    let mut out = [AvoidOutcome::Feasible(Vec2::ZERO); COUNT];
    let mut corrections = 0;
    // No allocations in the tick loop. Read the entire batch before applying motion.
    for _ in 0..600 {
        let _guard = DeterministicFpGuard::enter();
        for (i, agent) in agents.iter_mut().enumerate() {
            // Both streams keep right. A deterministic preference breaks head-on symmetry.
            let lane = -direction(i) * 0.25;
            agent.preferred_velocity =
                Vec2::new(direction(i) * 1.4, (lane - agent.position.y) * 2.);
        }
        solve_orca_batch(
            &agents,
            &[],
            &walls,
            AvoidParams::new(0.15),
            &mut scratch,
            &mut out,
        )
        .unwrap();
        for (agent, result) in agents.iter_mut().zip(out) {
            let AvoidOutcome::Feasible(v) = result else {
                panic!("Crowd needs replanning: {result:?}")
            };
            if (v - agent.preferred_velocity).length_squared() > 1e-8 {
                corrections += 1;
            }
            agent.velocity = v;
            agent.position += v * DT;
            if agent.position.x.abs() <= RADIUS {
                assert!(agent.position.y.abs() + RADIUS <= HALF_OPENING);
            }
        }
        for (i, a) in agents.iter().enumerate() {
            for b in &agents[..i] {
                assert!((a.position - b.position).length() >= 2. * RADIUS - 1e-5);
            }
        }
    }
    let crossed = agents
        .iter()
        .enumerate()
        .filter(|(i, a)| direction(*i) * a.position.x > RADIUS)
        .count();
    println!(
        "{clearance:?} sent {crossed}/{COUNT} agents through the door with {corrections} steering corrections"
    );
    assert!(corrections > 0);
    assert_eq!(crossed, COUNT);
}

fn main() {
    run(SolidBoundary);
    run(ErodedAgentCenter);
}
