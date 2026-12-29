use super::*;

pub(super) fn shape(flags: u8, center: P, yaw: f64) -> DynamicObstacle2d {
    let half = P::new(0.125, 0.0625);
    let obstacle = if flags & 1 == 0 {
        DynamicObstacle::obb(center, half, yaw)
    } else {
        let corners = [P::X, P::Y, -P::X, -P::Y].map(|p| center + p * half);
        DynamicObstacle::convex(CarvePolygon2d::new(corners).unwrap(), [-0.25, 0.5])
    };
    obstacle.on_island(if flags & 2 == 0 { IslandId(0) } else { SHIP })
}

pub(super) fn policy(world: &mut NavWorld2d, face: BaseFaceRef, clear: bool) {
    let label = NavAreaId::new(3).unwrap();
    let prior = world.capture();
    let view = world.view();
    let mut tx = world.begin_transaction();
    if clear {
        tx.clear_face_area(face);
    } else {
        tx.set_face_area(face, label);
    }
    let publication = world.commit(tx).unwrap();
    assert_eq!(publication, NavSnapshot::diff(&prior, &world.capture()));
    assert_eq!(publication.changes.topology, view.topology_revision());
    let expected = if clear { area() } else { label };
    assert_eq!(world.view().base_face_area(face), Some(expected));
    let changed = view.base_face_area(face) != Some(expected);
    assert_eq!(
        publication.changes.admission.0,
        view.admission_revision().0 + u64::from(changed)
    );
}

// Run the same two commits in both orders. Clearing starts with a real label.
pub(super) fn commute(data: &[u8]) {
    let mut bytes = Bytes(data);
    let flags = bytes.byte();
    let offset = |n: u8| 0.375 + f64::from(n) / 1024.;
    let center = P::new(offset(bytes.byte()), offset(bytes.byte()));
    let obstacle = shape(flags, center, f64::from(bytes.byte()) / 128.);
    let island = obstacle.island;
    let face = BaseFaceRef {
        product: TileProductKey {
            island,
            ..Default::default()
        },
        face: u32::from((flags >> 3) & 1),
    };
    let clear = flags & 4 != 0;
    let (mut initial, _) = harbor();
    initial
        .set_island_pose(SHIP, IslandPose2d::new(P::new(3., 1.), 0.35).unwrap())
        .unwrap();
    if clear {
        policy(&mut initial, face, false);
    }
    let build = |early| {
        let mut world = NavWorld2d::new();
        world.restore(&initial.capture());
        if early {
            policy(&mut world, face, clear);
        }
        let mut tx = world.begin_transaction_at(5);
        tx.upsert_obstacle(ObstacleId(0), obstacle.clone());
        world.commit(tx).unwrap();
        let report = world
            .step_tier1_carving_at(6, 4, CarveBudget::default())
            .unwrap();
        if report.deferred.is_empty() {
            assert_eq!(report.publications.len(), 1, "{report:?}");
        } else {
            assert!(report.publications.is_empty());
            assert!(
                report
                    .deferred
                    .iter()
                    .all(|d| d.reason == CarveFailure::Construction(CarveError::PrecisionLoss))
            );
            assert!(world.view().dirty_tile_count() > 0);
        }
        if !early {
            policy(&mut world, face, clear);
        }
        world
    };
    let world = build(true);
    let other = build(false);
    assert_eq!(world.digest(), other.digest());
    assert_eq!(world.logical_state(), other.logical_state());
    let view = world.view();
    let filter = NavQueryFilter::new(profile(), NavAreaMask::ALL);
    assert!(
        view.query()
            .nearest_surface_on_island(island, center, P::ZERO, filter)
            .is_none()
    );
    let state = world.logical_state();
    if !state.dirty_queue.is_empty() {
        assert!(!state.face_masks[&(island, A)].is_empty());
        portable::round_trip(&world);
        return;
    }
    let overlay = state.tiles[&(island, A)].overlay.as_ref().unwrap();
    let Some(ReplacementFaceOrigins::Parents(parents)) = overlay.origins() else {
        panic!("carve lost its parents")
    };
    let tile = view.tile_on_island(island, A).unwrap();
    assert_eq!(parents.len(), tile.triangles().len());
    for (i, &parent) in parents.iter().enumerate() {
        let key = SurfaceKey {
            island,
            incarnation: view.island(island).unwrap().incarnation,
            tile: A,
            sheet: tile.sheets()[i],
            face: tile.logical_faces()[i],
        };
        let base = BaseFaceRef {
            face: parent,
            ..face
        };
        assert!(parent < 2);
        assert_eq!(view.base_face(key), Some(base));
        assert_eq!(view.effective_area(key), view.base_face_area(base));
        assert_eq!(tile.areas()[i], area());
    }
    let restored = portable::round_trip(&world);
    motion(&restored, flags);
}

pub(super) fn motion(world: &NavWorld2d, arg: u8) {
    let view = world.view();
    let q = view.query();
    let filter = NavQueryFilter::new(profile(), NavAreaMask::ALL);
    let point = P::new(0.1875, 0.125);
    let Some(start) = q.nearest_surface(point, P::ZERO, filter) else {
        return;
    };
    let goal = if arg & 2 == 0 {
        P::new(1.875, 0.75)
    } else {
        view.island(SHIP)
            .unwrap()
            .pose
            .local_to_world(P::new(0.75, 0.25))
    };
    let mut scratch = QueryScratch::with_capacity(256, 128);
    let mut out = PathOutput2d::with_capacity(128);
    let path = q.find_path(
        point,
        goal,
        filter,
        QueryBudget(10000),
        &mut scratch,
        &mut out,
    );
    let displacement = P::new(1.5, f64::from(arg % 8) * 0.375 - 0.5);
    let budget = if arg & 8 == 0 {
        QueryBudget(256)
    } else {
        QueryBudget(2)
    };
    let request = if arg & 1 == 0 {
        SurfaceMotionRequest::stop(start.location(), displacement, budget)
    } else {
        SurfaceMotionRequest::slide(start.location(), displacement, budget)
    };
    let mut visits = [SurfaceVisit::default(); 64];
    let capacity = if arg & 4 == 0 { visits.len() } else { 1 };
    let result = q.move_along_surface(request, filter, &mut scratch, &mut visits[..capacity]);
    assert_ne!(result.outcome, SurfaceMotionOutcome::InvalidStart);
    assert!((1..=capacity).contains(&result.visited_count));
    let walk = &visits[..result.visited_count];
    assert_eq!(walk[0].surface, start.key);
    assert_eq!(walk.last().unwrap().surface, result.location.key);
    assert!(walk.iter().all(|v| v.surface.island == start.key.island
        && view.resolve_surface(v.surface).is_some_and(|f| !f.masked)));
    if path != SearchOutcome::Complete {
        return;
    }
    let corridor = &mut out.corridor;
    let before = corridor.clone();
    match corridor.move_position(result.location, walk, &view, filter) {
        CorridorMoveOutcome::Valid
        | CorridorMoveOutcome::Spliced
        | CorridorMoveOutcome::CostChanged => {
            assert_eq!(corridor.current_surface(), Some(result.location.key));
            assert_eq!(corridor.goal(&view), before.goal(&view));
            assert!(corridor.link_crossings().eq(before.link_crossings()));
            assert_eq!(corridor.revalidate(&view, filter), CorridorStatus::Valid);
            let state = corridor.export_state();
            assert_eq!(
                PathCorridor::rebind(&state, &view, filter)
                    .unwrap()
                    .export_state(),
                state
            );
        }
        _ => assert_eq!(*corridor, before),
    }
    // An invalid first visit must be rejected atomically, even after a splice.
    let before = corridor.clone();
    let mut bad = walk[0];
    bad.surface.island = SHIP;
    assert_eq!(
        corridor.move_position(result.location, &[bad], &view, filter),
        CorridorMoveOutcome::Invalidated
    );
    assert_eq!(*corridor, before);
}
