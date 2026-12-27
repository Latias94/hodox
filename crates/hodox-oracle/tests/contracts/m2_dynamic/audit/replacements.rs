use super::*;
use hodox_avoid as avoid;
use verim::Vec2;

// The binary64 radius 0.1 expands 0.5 past both nearest decimal endpoints.
const SPANS: [[f64; 2]; 2] = [[0., 0.4f64.next_down()], [0.6f64.next_up(), 1.]];
fn split(key: TileCoord) -> TileReplacement<P> {
    let x = f64::from(key.0);
    let spans = SPANS;
    let vertices = spans
        .into_iter()
        .flat_map(|[a, b]| {
            [
                P::new(x, a),
                P::new(x + 1., a),
                P::new(x + 1., b),
                P::new(x, b),
            ]
        })
        .collect::<Vec<_>>();
    let tile = NavTile2d::new(
        vertices,
        [[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
        [area(); 4],
        profile(),
        SOLID,
    )
    .unwrap()
    .with_surface_ids(Some(vec![SurfaceSheetId(0); 4]), None)
    .unwrap();
    let seams = spans
        .into_iter()
        .enumerate()
        .map(|(i, interval)| ReplacementSeam {
            border: 7,
            interval,
            edge: if key == A {
                (2 * i as u32, 1)
            } else {
                (2 * i as u32 + 1, 2)
            },
        })
        .collect();
    TileReplacement::Surface {
        tile: Arc::new(tile),
        seams,
    }
}
#[test]
fn two_openings_publish_together_with_exact_reciprocal_edges() {
    let mut w = pair();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ID, point(1., 0.5));
    w.commit(tx).unwrap();
    let token = w.issue_publication_token();
    let group = w.next_dirty_tile().unwrap().group;
    assert!(
        w.stage_tile_replacement(&token, group, A, split(A))
            .unwrap()
            .is_none()
    );
    let saved = w.capture();
    restore_logical(&w);
    let mut bad = split(B);
    if let TileReplacement::Surface { seams, .. } = &mut bad {
        seams[1].edge = (1, 2);
    }
    assert_eq!(
        w.stage_tile_replacement(&token, group, B, bad),
        Err(TransactionError::Surface(SurfaceError::InvalidSeam))
    );
    // Both local lists are legal, but only one side kept the second opening.
    let mut one = split(B);
    if let TileReplacement::Surface { seams, .. } = &mut one {
        seams.pop();
    }
    assert_eq!(
        w.stage_tile_replacement(&token, group, B, one),
        Err(TransactionError::Surface(SurfaceError::InvalidSeam))
    );
    assert!(Arc::ptr_eq(&saved, &w.capture()));
    assert_blocked(&w.view());
    let (_, delta) = w
        .stage_tile_replacement(&token, group, B, split(B))
        .unwrap()
        .unwrap();
    assert_eq!(delta.1.len(), 4);
    let rebuilt = restore_logical(&w);
    let v = rebuilt.view();
    assert_eq!(v.seam_intervals(7).unwrap(), SPANS);
    for y in [0.2, 0.8] {
        for (x, z) in [(0.25, 1.75), (1.75, 0.25)] {
            let (a, b) = (P::new(x, y), P::new(z, y));
            assert_eq!(path(&v, a, b), SearchOutcome::Complete);
            assert_eq!(
                v.query().nav_raycast(a, b, filter()).outcome,
                NavRaycastOutcome::Clear
            );
        }
    }
    // This ray would cross the original seam at t=0.5. Its endpoints
    // remain walkable, but it must hit the cut before reaching the seam.
    let (from, to) = (P::new(0.5, 0.25), P::new(1.5, 0.75));
    let hit = v.query().nav_raycast(from, to, filter());
    assert_eq!(hit.outcome, NavRaycastOutcome::Hit);
    assert!(hit.t < 0.5);
    assert_eq!(path(&v, from, to), SearchOutcome::Unreachable);
    let a = P::new(0.75, 0.5);
    let b = P::new(1.25, 0.5);
    assert_eq!(path(&v, a, b), SearchOutcome::Unknown);
    assert_eq!(
        v.query().nav_raycast(a, b, filter()).outcome,
        NavRaycastOutcome::NoSurface
    );
    let mut tx = w.begin_transaction();
    tx.remove_obstacle(ID);
    w.commit(tx).unwrap();
    w.step_dirty_queue(3, 2, |d| Some(d.base.clone())).unwrap();
    assert_eq!(w.view().seam_intervals(7).unwrap(), [[0., 1.]]);
    assert_eq!(path(&w.view(), a, b), SearchOutcome::Complete);
}
fn independent() -> NavWorld2d {
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction_at(11);
    tx.mount_tile(A, tile(A, 1., 1));
    tx.upsert_obstacle(ID, DynamicObstacle2d::new(P::ZERO, P::ONE));
    tx.mount_tile(B, rect(P::new(2., 0.), P::new(3., 1.), profile()));
    tx.upsert_obstacle(ObstacleId(10), obstacle(2.5));
    w.commit(tx).unwrap();
    w
}
fn lower() -> BuildStepResult<P> {
    BuildStepResult::Ready(rect(P::new(2., 0.), P::new(3., 0.3), profile()).into())
}
#[test]
fn blocked_tile_finishes_and_restores_the_immutable_base() {
    let mut w = independent();
    let result = w
        .step_dirty_queue(13, 2, |d| {
            if d.key.1 == A {
                BuildStepResult::Ready(TileReplacement::FullyBlocked)
            } else {
                lower()
            }
        })
        .unwrap();
    assert_eq!(result.len(), 2);
    assert!(w.next_dirty_tile().is_none());
    assert!(w.view().tile(A).unwrap().triangles().is_empty());
    restore_logical(&w);
    assert!(w.view().has_overlay(B));
    assert!(
        w.view()
            .query()
            .nearest_surface(START, P::ONE * 0.1, filter())
            .is_none()
    );
    let mut tx = w.begin_transaction();
    tx.remove_obstacle(ID);
    w.commit(tx).unwrap();
    w.step_dirty_queue(14, 1, |d| Some(d.base.clone())).unwrap();
    assert_eq!(w.view().tile(A), Some(tile(A, 1., 1).as_ref()));
    assert!(!w.view().has_overlay(A));
}
#[test]
fn fully_blocked_endpoint_closes_the_shared_border_until_removal() {
    let mut w = pair();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ID, DynamicObstacle2d::new(P::ZERO, P::ONE));
    w.commit(tx).unwrap();
    let result = w
        .step_dirty_queue(2, 2, |d| {
            BuildStepResult::Ready(if d.key.1 == A {
                TileReplacement::FullyBlocked
            } else {
                TileReplacement::Surface {
                    tile: rect(P::new(1.25, 0.), P::new(2., 1.), profile()),
                    seams: vec![],
                }
            })
        })
        .unwrap();
    assert_eq!(result.len(), 1);
    assert!(w.view().seam_intervals(7).unwrap().is_empty());
    assert!(w.view().regional_graph().portals().is_empty());
    let mut tx = w.begin_transaction();
    tx.remove_obstacle(ID);
    w.commit(tx).unwrap();
    w.step_dirty_queue(3, 2, |d| Some(d.base.clone())).unwrap();
    assert_eq!(path(&w.view(), START, END), SearchOutcome::Complete);
}
#[test]
fn deferral_keeps_age_and_allows_an_independent_publication() {
    let mut w = independent();
    let mut order = Vec::new();
    assert!(
        w.step_dirty_queue(11, 1, |_| BuildStepResult::BudgetExhausted)
            .unwrap()
            .is_empty()
    );
    let events = w
        .step_dirty_queue(12, 1, |d| {
            order.push(d.key.1);
            if d.key.1 == A {
                BuildStepResult::Deferred
            } else {
                lower()
            }
        })
        .unwrap();
    assert_eq!(order, [A, B]);
    assert_eq!(events.len(), 1);
    assert!(w.view().has_overlay(B));
    assert!(!w.view().masked_faces(A).is_empty());
    let next = w.next_dirty_tile().unwrap();
    assert_eq!((next.key.1, next.first_enqueued_tick), (A, 11));
}
#[test]
fn carved_edges_reach_orca_with_exactly_one_radius() {
    let agent = AgentProfile::new(0.125, 1.8, 0.5, 1.).unwrap();
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, rect(P::ZERO, P::ONE, agent));
    tx.upsert_obstacle(ID, DynamicObstacle2d::new(P::new(0.5, 0.), P::ONE));
    w.commit(tx).unwrap();
    let cut = rect(P::ZERO, P::new(0.375, 1.), agent);
    let mislabeled = Arc::new((*cut).clone().with_edge_clearance(0, 1, SOLID).unwrap());
    assert_eq!(
        w.step_dirty_queue(2, 1, |_| Some(mislabeled.clone())),
        Err(TransactionError::InvalidOverlay)
    );
    w.step_dirty_queue(2, 1, |_| Some(cut.clone())).unwrap();
    let mut walls = [NavWallSegment2d::default(); 4];
    let f = NavQueryFilter::new(agent, NavAreaMask::ALL);
    assert_eq!(
        w.view()
            .query()
            .collect_wall_segments(P::ZERO, P::ONE, f, &mut walls),
        Ok(4)
    );
    let segments = walls.map(|wall| {
        let cut = wall.ends.iter().all(|p| p.x == 0.375);
        assert_eq!(
            wall.clearance,
            if cut {
                WallClearanceConvention::ErodedAgentCenter
            } else {
                SOLID
            }
        );
        avoid::WallSegment {
            ends: wall.ends.map(|p| Vec2::new(p.x as f32, p.y as f32)),
            height_span: wall.height_span.map(|v| v as f32),
            clearance: match wall.clearance {
                SOLID => avoid::WallClearanceConvention::SolidBoundary,
                WallClearanceConvention::ErodedAgentCenter => {
                    avoid::WallClearanceConvention::ErodedAgentCenter
                }
            },
        }
    });
    let a = avoid::AvoidAgentInput {
        id: avoid::AvoidAgentId(1),
        position: Vec2::new(0.125, 0.5),
        velocity: Vec2::ZERO,
        preferred_velocity: Vec2::new(1., 0.),
        radius: 0.125,
        max_speed: 1.,
        height_span: [0., 1.8],
    };
    let mut out = [avoid::AvoidOutcome::Feasible(Vec2::ZERO)];
    avoid::solve_orca_batch(
        &[a],
        &[],
        &segments,
        avoid::AvoidParams { horizon: 1. },
        &mut avoid::AvoidScratch::with_batch_capacities(1, 0, 4),
        &mut out,
    )
    .unwrap();
    let avoid::AvoidOutcome::Feasible(v) = out[0] else {
        panic!("{out:?}")
    };
    assert_eq!(a.position.x + v.x, 0.375);
}
