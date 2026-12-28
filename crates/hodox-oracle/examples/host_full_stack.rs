//! A fixed-step host with one pedestrian, a local edit and an unrelated edit.
//! Run with `cargo run -p hodox-oracle --example host_full_stack`.
#![forbid(unsafe_code)]

use hodox::{NavChangeSet, NavView2d, d2::prelude::*};
use hodox_avoid::{
    self as avoid, AvoidAgentId, AvoidAgentInput, AvoidOutcome, AvoidParams, AvoidScratch,
    WallSegment, verim::Vec2,
};
use hodox_cook::{
    BinaryBudget, CookedBundle2d, PortableCheckpoint, RawMesh2d, SparseDelta, TileGridSpec,
    apply_delta, compute_delta, diff::diff_checkpoints, export_checkpoint_2d, mount_bundle_2d,
    restore_checkpoint_2d,
};

const ORIGIN: DVec2 = DVec2::new(16_777_216., 0.);
const DT: f64 = 1. / 60.;
const WALLS: usize = 64;

fn level() -> CookedBundle2d {
    let profile = AgentProfile::new(0.25, 1.8, 0.45, 0.75).unwrap();
    let vertices = [0., 16.]
        .into_iter()
        .flat_map(|x| {
            [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y]
                .map(|p| (ORIGIN + DVec2::X * x + p * 8.).to_array())
        })
        .collect();
    RawMesh2d::new(
        vertices,
        vec![[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
        profile,
    )
    .compile(TileGridSpec::new(ORIGIN.to_array(), 8.))
    .unwrap()
}

// The host snapshots its own components alongside the navigation root.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Walker {
    position: DVec2,
    velocity: Vec2,
    goal: DVec2,
}

// This lane has a straight visible goal and no links. A general follower
// also saves its waypoint cursor and any active traversal in the host ring.
struct Planner {
    filter: NavQueryFilter,
    route: PathOutput2d,
    search: QueryScratch,
    solver: AvoidScratch,
    walls: Vec<WallSegment>,
    fragments: [NavWallSegment2d; WALLS],
}

impl Planner {
    fn new(profile: AgentProfile) -> Self {
        Self {
            filter: NavQueryFilter::all(profile),
            route: PathOutput2d::with_capacity(128),
            search: QueryScratch::with_capacity(512, 128),
            solver: AvoidScratch::with_batch_capacities(1, 0, WALLS),
            walls: Vec::with_capacity(WALLS),
            fragments: [NavWallSegment2d::default(); WALLS],
        }
    }

    fn tick(&mut self, world: &mut NavWorld2d, walker: &mut Walker, frame: u64) {
        let _guard = DeterministicFpGuard::enter();
        // Physics(F) has finished. These scripted collider arrivals are our input log.
        let mut tx = world.begin_transaction_at(frame);
        if let Some(x) = match frame {
            1 => Some(4.),
            2 => Some(20.),
            _ => None,
        } {
            let center = ORIGIN + DVec2::new(x, 4.);
            let half = DVec2::splat(0.5);
            tx.upsert_obstacle(
                ObstacleId(frame),
                DynamicObstacle2d::new(center - half, center + half),
            );
        }
        let (masks, _) = world.commit(tx).unwrap();
        let valid_at =
            |changes: &NavChangeSet, view: &NavView2d| self.route.corridor.validate(changes, view);
        let mut valid = valid_at(&masks, &world.view());

        // Plan(F+1). Consume every publication, even if another group was deferred.
        let report = world
            .step_tier1_carving_at(frame + 1, 1, CarveBudget::default())
            .unwrap();
        let view = world.view();
        for publication in &report.publications {
            valid &= valid_at(&publication.changes, &view);
        }
        if frame == 1 || frame == 2 {
            assert_eq!(report.publications.len(), 1);
            assert_eq!(
                valid,
                frame == 2,
                "only the local edit invalidates this corridor"
            );
        }
        if !valid {
            let status = view.query().find_path(
                walker.position,
                walker.goal,
                self.filter,
                QueryBudget(8192),
                &mut self.search,
                &mut self.route,
            );
            if status != SearchOutcome::Complete {
                // Keep the agent stopped if a conservative mask still covers its route.
                walker.velocity = Vec2::ZERO;
                return;
            }
        }
        assert_eq!(
            self.route.steps.last(),
            Some(&NavPathStep::Surface(walker.goal))
        );
        self.steer(&view, walker);
    }

    fn steer(&mut self, view: &NavView2d, walker: &mut Walker) {
        let query = view.query();
        let batch_origin = walker.position;
        let range = DVec2::splat(3.);
        let count = query
            .collect_wall_segments(
                batch_origin - range,
                batch_origin + range,
                self.filter,
                &mut self.fragments,
            )
            .unwrap();
        self.walls.clear();
        for fragment in &self.fragments[..count] {
            // The two crates are independent. Preserve each fragment's convention.
            let clearance = match fragment.clearance {
                WallClearanceConvention::SolidBoundary => {
                    avoid::WallClearanceConvention::SolidBoundary
                }
                WallClearanceConvention::ErodedAgentCenter => {
                    avoid::WallClearanceConvention::ErodedAgentCenter
                }
            };
            let ends = fragment.rebased_ends_f32(batch_origin);
            self.walls.push(
                WallSegment::new(ends, clearance).height_span(fragment.rebased_height_span_f32(0.)),
            );
        }
        if view.has_overlay(TileCoord(0, 0)) {
            // Original perimeter and new carve edges can share the very same batch.
            for kind in [
                avoid::WallClearanceConvention::SolidBoundary,
                avoid::WallClearanceConvention::ErodedAgentCenter,
            ] {
                assert!(self.walls.iter().any(|wall| wall.clearance == kind));
            }
        }
        let Some(&NavPathStep::Surface(next)) = self.route.steps.get(1) else {
            walker.velocity = Vec2::ZERO;
            return;
        };
        let offset = next.sub_to_f32(walker.position);
        let desired = offset.normalize_or_zero() * (offset.length() / DT as f32).min(1.);
        let radius = self.filter.profile.radius() as f32;
        let agent = AvoidAgentInput::new(
            AvoidAgentId(7),
            walker.position.sub_to_f32(batch_origin),
            radius,
            1.,
        )
        .velocity(walker.velocity)
        .preferred_velocity(desired);
        let mut output = [AvoidOutcome::Feasible(Vec2::ZERO)];
        avoid::solve_orca_batch(
            &[agent],
            &[],
            &self.walls,
            AvoidParams::new(1.),
            &mut self.solver,
            &mut output,
        )
        .unwrap();
        let proposed = match output[0] {
            AvoidOutcome::Feasible(v) => v,
            AvoidOutcome::Infeasible { .. } => {
                self.route.clear();
                Vec2::ZERO // Hold for host recovery.
            }
        };
        // A velocity is a proposal. Commit only displacement on this connected surface.
        let start = walker.position;
        let ray = query.nav_raycast(start, start + DVec2::from(proposed) * DT, self.filter);
        walker.position = ray.position;
        walker.velocity = ((ray.position - start) / DT).sub_to_f32(DVec2::ZERO);
        if !ray.last.is_some_and(|key| self.route.corridor.advance(key))
            || ray.outcome != NavRaycastOutcome::Clear
        {
            self.route.clear(); // Replan on the next tick.
        }
    }
}

fn main() {
    let bundle = level();
    let mut world = mount_bundle_2d(&bundle).unwrap();
    let start = Walker {
        position: ORIGIN + DVec2::ONE,
        velocity: Vec2::ZERO,
        goal: ORIGIN + DVec2::new(7., 1.),
    };
    let snapshot = world.capture();
    let base = export_checkpoint_2d(&world, &bundle).unwrap();
    let replay = |world: &mut NavWorld2d| {
        let mut walker = start;
        let mut planner = Planner::new(bundle.profiles[0].profile);
        for frame in 0..4 {
            planner.tick(world, &mut walker, frame);
        }
        assert!(walker.position.x > start.position.x);
        (world.digest(), walker)
    };
    let expected = replay(&mut world);
    let target = export_checkpoint_2d(&world, &bundle).unwrap();
    world.restore(&snapshot);
    assert_eq!(replay(&mut world), expected);

    // The receiver already has this bundle. Send the base once, then a sparse update.
    let cp = base.encode().unwrap();
    let dl = compute_delta(&base, &target).encode().unwrap();
    let mut budget = BinaryBudget::default();
    let remote = PortableCheckpoint::decode_with_budget(&cp, &mut budget).unwrap();
    let delta = SparseDelta::decode_with_budget(&dl, &mut budget).unwrap();
    let stale = diff_checkpoints(&remote, &target);
    let first = stale
        .0
        .first()
        .expect("the edited world must differ from the base");
    println!(
        "Before delta, first differing field {} / {}",
        first.section, first.path
    );
    let updated = apply_delta(&remote, &delta).unwrap();
    assert!(diff_checkpoints(&updated, &target).is_empty());
    assert_eq!(updated.encode().unwrap(), target.encode().unwrap());
    let restored = restore_checkpoint_2d(&updated, &bundle).unwrap();
    assert_eq!(restored.digest(), expected.0);
    println!(
        "Replayed four ticks. HODXCP {} bytes, HODXDL {} bytes. Digests match.",
        cp.len(),
        dl.len()
    );
}
