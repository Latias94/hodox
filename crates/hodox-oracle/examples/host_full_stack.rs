//! A fixed-step host with one pedestrian, a local edit and an unrelated edit.
//! Run with `cargo run -p hodox-oracle --example host_full_stack`.
#![forbid(unsafe_code)]

use hodox::{NavChangeSet, NavView2d, d2::prelude::*};
use hodox_avoid::{
    self as avoid, AvoidAgentId, AvoidAgentInput, AvoidOutcome, AvoidScratch, WallSegment,
    verim::Vec2,
};
use hodox_cook::{
    BinaryBudget, CaptureScope, CookedBundle2d, PortableCheckpoint, RawMesh2d, RootProductSource,
    SparseDelta, TileGridSpec, apply_delta, apply_delta_owned, capture_portable_2d, compute_delta,
    diff::diff_checkpoints, mount_bundle_2d, restore_portable_2d,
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
            solver: AvoidScratch::with_capacity(0, 0, WALLS),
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
                DynamicObstacle2d::aabb(center - half, center + half),
            );
        }
        let masks = world.commit(tx).unwrap().changes;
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
            // Rebase in f64 before narrowing so walls at 2^24 keep their width,
            // and map each fragment's clearance explicitly across crate boundaries.
            let rebased = fragment
                .try_rebase_f32(batch_origin)
                .expect("walls within 3 m of the walker rebase cleanly");
            let clearance = match rebased.clearance {
                WallClearanceConvention::SolidBoundary => {
                    avoid::WallClearanceConvention::SolidBoundary
                }
                WallClearanceConvention::ErodedAgentCenter => {
                    avoid::WallClearanceConvention::ErodedAgentCenter
                }
            };
            self.walls
                .push(WallSegment::new(rebased.ends, clearance).height_span(rebased.height_span));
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
            1.,
        )
        .velocity(walker.velocity)
        .preferred_velocity(desired);
        let proposed = match avoid::solve_orca_agent(
            &agent,
            &[],
            &[],
            &self.walls,
            DT as f32,
            &mut self.solver,
        )
        .unwrap()
        {
            AvoidOutcome::Feasible(v) => v,
            AvoidOutcome::Infeasible { .. } => {
                self.route.clear();
                Vec2::ZERO // Hold for host recovery.
            }
        };
        // A velocity is a proposal. Commit only displacement on this connected surface.
        let start = walker.position;
        let Some(key) = self.route.corridor.first_surface() else {
            walker.velocity = Vec2::ZERO;
            return;
        };
        let mut visits = [SurfaceVisit::default(); 16];
        let motion = query.move_along_surface(
            SurfaceMotionRequest::stop(
                SurfaceLocation { key, point: start },
                DVec2::from(proposed) * DT,
                QueryBudget(512),
            ),
            self.filter,
            &mut self.search,
            &mut visits,
        );
        walker.position = motion.location.point;
        walker.velocity = ((walker.position - start) / DT).sub_to_f32(DVec2::ZERO);
        // Large world coordinates can leave a sub-step residual. Keep the
        // reached prefix when rounding stopped travel without a wall hit.
        let advanced = motion.outcome == SurfaceMotionOutcome::Complete
            || (motion.outcome == SurfaceMotionOutcome::StoppedAtWall
                && motion.hit_wall.is_none()
                && walker.position != start
                && motion.remaining_distance <= start.x.abs().max(start.y.abs()) * f64::EPSILON);
        if !advanced
            || !matches!(
                self.route.corridor.move_position(
                    motion.location,
                    &visits[..motion.visited_count],
                    view,
                    self.filter
                ),
                CorridorMoveOutcome::Valid
                    | CorridorMoveOutcome::Spliced
                    | CorridorMoveOutcome::CostChanged
            )
            || query.pull_funnel_from(
                motion.location,
                &self.route.corridor,
                128,
                QueryBudget(8192),
                &mut self.search,
                &mut self.route.steps,
            ) != SearchOutcome::Complete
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
    let capture = |world: &NavWorld2d| {
        capture_portable_2d(
            world,
            RootProductSource::Installed(&bundle),
            None,
            CaptureScope::Full,
        )
        .unwrap()
    };
    let installed = capture(&world);
    let base = installed.checkpoint;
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
    let target = capture(&world).checkpoint;
    world.restore(&snapshot);
    assert_eq!(replay(&mut world), expected);

    // The receiver already has this bundle. Send the base once, then a sparse update.
    let cp = base.encode().unwrap();
    let dl = compute_delta(&base, &target).encode().unwrap();
    assert_eq!(&cp[..8], b"HODXCP\x02\0");
    assert_eq!(&dl[..8], b"HODXDL\x02\0");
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
    let owned = apply_delta_owned(remote, &delta).unwrap();
    assert_eq!(owned.encode().unwrap(), updated.encode().unwrap());
    assert!(diff_checkpoints(&updated, &target).is_empty());
    assert_eq!(updated.encode().unwrap(), target.encode().unwrap());
    let restored = restore_portable_2d(&updated, &installed.bundles, &mut budget).unwrap();
    assert_eq!(restored.digest(), expected.0);
    println!(
        "Replayed four ticks. HODXCP {} bytes, HODXDL {} bytes. Digests match.",
        cp.len(),
        dl.len()
    );
}
