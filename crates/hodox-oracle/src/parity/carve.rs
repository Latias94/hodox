use super::*;
use hodox_avoid as avoid;
use std::sync::Arc;
use verim::Vec2;

const F: u64 = 10;
const ID: ObstacleId = ObstacleId(19);

fn courtyard() -> NavWorld2d {
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction_at(F - 1);
    for (coord, offset) in [(A, P::ZERO), (B, P::X)] {
        let vertices = [P::ZERO, P::X, P::ONE, P::Y].map(|p| p + offset);
        let tile = NavTile::new(vertices, TRIANGLES, [area(); 2], profile(), SOLID).unwrap();
        tx.mount_tile(coord, Arc::new(tile));
    }
    tx.register_seam(seam());
    world.commit(tx).unwrap();
    world
}

fn bridge() -> NavWorld3d {
    // Floor zero and a sloping deck at y = 3 + x / 4 share a footprint.
    let floor = [Q::ZERO, Q::X * 4., Q::new(4., 0., 2.), Q::Z * 2.];
    let deck = floor.map(|p| p + Q::Y * (3. + p.x * 0.25));
    let vertices = [floor, deck].concat();
    let triangles = [TRIANGLES, TRIANGLES.map(|tri| tri.map(|i| i + 4))].concat();
    let tile = NavTile::new(vertices, triangles, [area(); 4], profile(), SOLID).unwrap();
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction_at(F - 1);
    tx.mount_tile(A, Arc::new(tile));
    world.commit(tx).unwrap();
    world
}

fn single_radius(trace: &mut Trace<'_>, cut: &NavWallSegment2d) {
    assert_eq!(cut.clearance, WallClearanceConvention::ErodedAgentCenter);
    let wall = avoid::WallSegment {
        ends: cut.ends.map(|p| Vec2::new(p.x as f32, p.y as f32)),
        height_span: cut.height_span.map(|v| v as f32),
        clearance: avoid::WallClearanceConvention::ErodedAgentCenter,
    };
    let x = wall.ends[0].x;
    let agent = avoid::AvoidAgentInput {
        id: avoid::AvoidAgentId(1),
        position: Vec2::new(x - 0.25, 0.5),
        velocity: Vec2::ZERO,
        preferred_velocity: Vec2::X,
        radius: profile().radius() as f32,
        max_speed: 1.,
        height_span: [0., 0.5],
    };
    let mut scratch = avoid::AvoidScratch::with_batch_capacities(1, 0, 1);
    let mut out = [avoid::AvoidOutcome::Feasible(Vec2::ZERO)];
    trace
        .hot(|| {
            avoid::solve_orca_batch(
                &[agent],
                &[],
                &[wall],
                avoid::AvoidParams { horizon: 1. },
                &mut scratch,
                &mut out,
            )
        })
        .unwrap();
    let avoid::AvoidOutcome::Feasible(v) = out[0] else {
        panic!("infeasible cut wall")
    };
    assert_eq!(agent.position.x + v.x, x);
    for value in [v.x, v.y] {
        trace.hash.field(&value.to_bits().to_le_bytes());
    }
}

fn ray<V: SurfacePoint>(
    trace: &mut Trace<'_>,
    view: &NavView<V>,
    a: V,
    b: V,
    expected: NavRaycastOutcome,
) -> V {
    let hit = trace.hot(|| view.query().nav_raycast(a, b, filter()));
    assert_eq!(hit.outcome, expected);
    trace.hash.field(&[hit.outcome as u8]);
    trace.hash.field(&hit.t.to_bits().to_le_bytes());
    trace.point(hit.position);
    trace.point(hit.normal);
    hit.position
}

fn inspect_box(trace: &mut Trace<'_>, view: &NavView2d) {
    let intervals = view.seam_intervals(BORDER).unwrap();
    assert_eq!(intervals, [[0., 0.3125], [0.6875, 1.]]);
    for value in intervals.iter().flatten() {
        trace.hash.field(&value.to_bits().to_le_bytes());
    }
    let a = P::new(0.25, 0.5);
    let b = P::new(1.75, 0.5);
    trace.path(view, a, b);
    let hit = ray(trace, view, a, b, NavRaycastOutcome::Hit);
    assert_eq!(hit, P::new(0.8125, 0.5));
    let mut walls = [NavWallSegment2d::default(); 64];
    let n = trace
        .hot(|| {
            view.query()
                .collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut walls)
        })
        .unwrap();
    let cut = walls[..n]
        .iter()
        .find(|wall| {
            let [a, b] = wall.ends;
            a.x == hit.x && b.x == hit.x && (a.y.min(b.y)..=a.y.max(b.y)).contains(&hit.y)
        })
        .unwrap();
    single_radius(trace, cut);
}

fn inspect_deck(trace: &mut Trace<'_>, view: &NavView3d, base: &NavTile3d) {
    let tile = view.tile(A).unwrap();
    let mut floor = tile
        .sheets()
        .iter()
        .enumerate()
        .filter(|(_, s)| **s == SurfaceSheetId(0));
    for i in 0..2 {
        let (face, _) = floor.next().unwrap();
        assert_eq!(tile.logical_faces()[face], base.logical_faces()[i]);
        assert_eq!(
            tile.triangles()[face].map(|j| tile.vertices()[j as usize]),
            base.triangles()[i].map(|j| base.vertices()[j as usize])
        );
    }
    assert!(floor.next().is_none());
    let a = Q::new(0.5, 0., 1.);
    let b = Q::new(3., 0., 1.);
    trace.path(view, a, b);
    ray(trace, view, a, b, NavRaycastOutcome::Clear);
    let deck = |p: Q| p + Q::Y * (3. + p.x * 0.25);
    let hit = ray(trace, view, deck(a), deck(b), NavRaycastOutcome::Hit);
    assert_eq!(hit.x, 0.875);
    assert!(
        trace
            .hot(|| view
                .query()
                .nearest_surface(deck(Q::new(1.25, 0., 1.)), Q::ZERO, filter()))
            .is_none()
    );
}

fn replay(trace: &mut Trace<'_>, yard: &mut NavWorld2d, span: &mut NavWorld3d) {
    let before = span.view();
    for tick in F..=F + 2 {
        let _guard = DeterministicFpGuard::enter();
        if tick == F {
            let mut tx = yard.begin_transaction_at(tick);
            tx.upsert_obstacle(
                ID,
                DynamicObstacle::new(P::new(0.9375, 0.4375), P::new(1.0625, 0.5625)),
            );
            trace.delta(&yard.commit(tx).unwrap().1);
            let mut tx = span.begin_transaction_at(tick);
            tx.upsert_obstacle(
                ID,
                DynamicObstacle::new(Q::new(1., 3.25, 0.75), Q::new(1.5, 4.25, 1.25)),
            );
            trace.delta(&span.commit(tx).unwrap().1);
        } else {
            let report = yard
                .step_tier1_carving_at(tick, 1, CarveBudget::default())
                .unwrap();
            assert!(report.deferred.is_empty());
            if tick == F + 1 {
                assert!(report.publications.is_empty());
                let deck = span
                    .step_tier1_carving_at(tick, 1, CarveBudget::default())
                    .unwrap();
                assert!(deck.deferred.is_empty());
                assert_eq!(deck.publications.len(), 1);
                trace.delta(&deck.publications[0].delta);
                inspect_deck(trace, &span.view(), before.tile(A).unwrap());
            } else {
                assert_eq!(report.publications.len(), 1);
                assert_eq!(report.publications[0].changes.tiles, [A, B]);
                trace.delta(&report.publications[0].delta);
                inspect_box(trace, &yard.view());
            }
        }
        if tick < F + 2 {
            let view = yard.view();
            assert!(view.seam_intervals(BORDER).unwrap().is_empty());
            assert!([A, B].iter().all(|&c| !view.masked_faces(c).is_empty()));
        }
        trace.hash.field(&yard.digest());
        trace.hash.field(&span.digest());
    }
}

pub(super) fn run(trace: &mut Trace<'_>) {
    let mut yard = courtyard();
    let mut span = bridge();
    let (yard_root, yard_digest) = yard.capture_with_digest();
    let (span_root, span_digest) = span.capture_with_digest();
    trace.hash.field(&yard_digest);
    trace.hash.field(&span_digest);
    let initial = trace.hash.clone();
    replay(trace, &mut yard, &mut span);
    let expected = trace.hash.finish();
    yard.restore(&yard_root);
    span.restore(&span_root);
    assert_eq!(yard.digest(), yard_digest);
    assert_eq!(span.digest(), span_digest);
    trace.hash = initial;
    replay(trace, &mut yard, &mut span);
    assert_eq!(trace.hash.finish(), expected, "carving replay diverged");
}
