use super::*;
use alloc::{boxed::Box, format};
use hodox::seam::{SeamHeightProfile, SeamProvenance};
use hodox_cook::{ProfileProduct, TileKey, diff::DiffKind};

const ADDRESS: (IslandId, TileCoord) = (SHIP, BERTH);
const ALT: TileVariantId = TileVariantId(7);
const ERODED: WallClearanceConvention = WallClearanceConvention::ErodedAgentCenter;

pub(super) fn clearance<V: SurfacePoint, const D: usize>(fixture: &Fixture<V, D>) {
    let original = fixture.mount();
    let before = fixture.export(&original);
    for id in [TileVariantId(0), ALT] {
        // Keep every revision, epoch and seam identical to isolate the edge label.
        let mut state = original.logical_state();
        let package = Arc::make_mut(&mut state.tiles.get_mut(&ADDRESS).unwrap().package);
        let product = if id == ALT {
            package.variants.get_mut(&id).unwrap()
        } else {
            &mut package.base
        };
        let (face, side) = product
            .opposite()
            .iter()
            .enumerate()
            .find_map(|(face, sides)| {
                sides
                    .iter()
                    .position(Option::is_none)
                    .map(|side| (face as u32, side as u8))
            })
            .unwrap();
        *product = Arc::new(
            product
                .as_ref()
                .clone()
                .with_edge_clearance(face, side, ERODED)
                .unwrap(),
        );
        let mut live = NavWorld::from_logical_state(state).unwrap();
        assert_ne!(fixture.digest(&original), fixture.digest(&live));
        let after = decoded(&fixture.export(&live));
        let diff = diff_checkpoints(&before, &after);
        assert_eq!(diff.0.len(), 1);
        assert_eq!(diff.0[0].section, "TILES");
        assert_eq!(diff.0[0].kind, DiffKind::MissingLeft);
        assert_eq!(
            diff.0[0].path,
            format!("[{ADDRESS:?}].variant_edge_clearance[{id:?}][({face}, {side})]")
        );
        assert_eq!(compute_delta(&before, &after).tiles.len(), 1);
        close_delta(fixture, &before, &after, &live);
        close_delta(fixture, &after, &before, &original);
        let mut restored = fixture.restore(&after);
        assert_eq!(fixture.digest(&restored), fixture.digest(&live));
        for world in [&mut live, &mut restored] {
            let mut tx = world.begin_transaction();
            tx.set_tile_variant_on_island(SHIP, BERTH, ALT);
            world.commit(tx).unwrap();
        }
        assert_eq!(fixture.digest(&restored), fixture.digest(&live));
        // The unselected zero-epoch base is implicit in package_epochs.
        let switched = decoded(&fixture.export(&live));
        assert_eq!(
            fixture.digest(&fixture.restore(&switched)),
            fixture.digest(&live)
        );
        assert_eq!(
            switched.tiles[&ADDRESS].variant_edge_clearance[&id][&(face, side)],
            ERODED
        );
    }
}

pub(super) fn backing<V: SurfacePoint, const D: usize>(fixture: &Fixture<V, D>) {
    let world = fixture.mount();
    let key = TileKey {
        island: SHIP,
        coord: BERTH,
        variant: ALT,
    };
    let mut other = fixture.bundle.clone();
    other.tiles.get_mut(&key).unwrap().area_costs[0] = 2.;
    assert_eq!(
        (fixture.export_world)(&world, &other),
        Err(CookError::InvalidReference)
    );
    let mut state = world.logical_state();
    let yard = state.tiles[&(STATIC, YARD)].package.base.clone();
    Arc::make_mut(&mut state.tiles.get_mut(&ADDRESS).unwrap().package)
        .variants
        .insert(ALT, yard);
    let synthetic = NavWorld::from_logical_state(state).unwrap();
    assert_eq!(
        (fixture.export_world)(&synthetic, &fixture.bundle),
        Err(CookError::InvalidReference)
    );
    let mut bad = fixture.export(&world);
    bad.tiles
        .get_mut(&ADDRESS)
        .unwrap()
        .variant_edge_clearance
        .entry(ALT)
        .or_default()
        .insert((999, 0), ERODED);
    assert_eq!(
        (fixture.restore_world)(&decoded(&bad), &fixture.bundle).err(),
        Some(CookError::InvalidReference)
    );
}

pub(super) fn profiles<V: SurfacePoint, const D: usize>(mut fixture: Fixture<V, D>) {
    let b = &mut fixture.bundle;
    b.profiles.push(ProfileProduct {
        profile: profile(),
        wall_clearance: ERODED,
    });
    b.tiles
        .get_mut(&TileKey {
            island: SHIP,
            coord: BERTH,
            variant: ALT,
        })
        .unwrap()
        .profile_index = 1;
    let bytes = b.encode().unwrap();
    *b = CookedBundle::decode(&bytes).unwrap();
    assert_eq!(b.encode().unwrap(), bytes);
    let state = fixture.mount().logical_state();
    let package = &state.tiles[&ADDRESS].package;
    assert_eq!(package.base.profile(), package.variants[&ALT].profile());
    assert_eq!(
        package.base.wall_convention(),
        WallClearanceConvention::SolidBoundary
    );
    assert_eq!(package.variants[&ALT].wall_convention(), ERODED);
}

pub(super) fn provenance<V: SurfacePoint, const D: usize>(mut fixture: Fixture<V, D>) {
    let mut cp = fixture.export(&fixture.mount());
    let mut candidate = cp.clone();
    candidate.meta.topology.0 += 1;
    candidate.seams.values_mut().next().unwrap().seam.incoming =
        SeamHeightProfile::new(vec![(0., 0.), (0.5, 1.), (1., 0.)]).unwrap();
    cp.provisional = Some(Box::new(candidate));
    assert_eq!(
        (fixture.restore_world)(&decoded(&cp), &fixture.bundle).err(),
        Some(CookError::InvalidReference)
    );
    cp.provisional = None;
    let tile = cp.tiles.get_mut(&ADDRESS).unwrap();
    tile.variant = ALT;
    tile.package_epochs.remove(&ALT);
    assert_eq!(
        (fixture.restore_world)(&decoded(&cp), &fixture.bundle).err(),
        Some(CookError::InvalidReference)
    );

    // Start with a real shared edge, then give the second wall independent
    // source indices on the same sheet without moving either endpoint.
    let mesh = RawMesh {
        vertices: [[1., 0.], [1., 1.], [0., 0.], [2., 0.]]
            .map(|[x, z]| {
                let mut p = [0.; D];
                p[0] = x;
                p[D - 1] = z;
                p
            })
            .to_vec(),
        triangles: vec![[0, 1, 2], [0, 3, 1]],
        areas: vec![NavAreaId::new(0).unwrap(); 2],
        area_costs: [1.; AREA_COUNT],
        profile: profile(),
        wall_clearance: WallClearanceConvention::SolidBoundary,
    };
    fixture.bundle = mesh.compile(fixture.bundle.grid).unwrap();
    let genuine = decoded(&fixture.export(&fixture.mount()));
    assert_eq!(fixture.export(&fixture.restore(&genuine)), genuine);
    let (_, source) = fixture.bundle.seams.pop_first().unwrap();
    assert!(matches!(
        source.seam.provenance,
        SeamProvenance::SharedSourceEdge(_)
    ));
    for id in &mut fixture
        .bundle
        .tiles
        .get_mut(&source.tile_b)
        .unwrap()
        .vertex_sources
    {
        *id += (4 << 32) + 4;
    }
    let mut walls = fixture.export(&fixture.mount());
    assert!(walls.seams.is_empty());
    let key = (STATIC, source.seam.border);
    walls.seams.insert(key, source.to_binding());
    for claim in [
        source.seam.provenance,
        SeamProvenance::ContinuousSourceFace(0),
    ] {
        walls.seams.get_mut(&key).unwrap().seam.provenance = claim;
        assert_eq!(
            (fixture.restore_world)(&decoded(&walls), &fixture.bundle).err(),
            Some(CookError::InvalidReference)
        );
    }
    walls.seams.get_mut(&key).unwrap().seam.provenance = SeamProvenance::ExplicitBorderContract(7);
    assert_eq!(fixture.export(&fixture.restore(&decoded(&walls))), walls);
}

// The moving platform carries a pinned anchor away from a world anchor.
// This can change snapped points and put a world link to sleep.
pub(super) fn pose_only_candidate<V: SurfacePoint, const D: usize>(
    fixture: &Fixture<V, D>,
    before: &PortableCheckpoint,
    dormant: OffMeshLinkId,
) {
    let mut live = fixture.restore(before);
    let mut tx = live.begin_transaction();
    tx.set_island_pose(SHIP, pose(12.));
    live.publish_provisional(tx).unwrap();
    let cp = decoded(&fixture.export(&live));
    let candidate = cp.provisional.as_ref().unwrap();
    assert_eq!(
        candidate.links[&dormant].binding.as_ref().unwrap().state,
        LinkBindingState::Suspended
    );
    assert_eq!(cp.meta.topology, candidate.meta.topology);
    assert!(cp.meta.pose < candidate.meta.pose);
    assert_eq!(fixture.digest(&fixture.restore(&cp)), fixture.digest(&live));
}

pub(super) fn provisional_obstacle<V: SurfacePoint, const D: usize>(fixture: &Fixture<V, D>) {
    for x in [100., 0.75] {
        let mut live = fixture.mount();
        let mut tx = live.begin_transaction();
        tx.upsert_obstacle(ObstacleId(90), obstacle([x, 0.], [x + 0.5, 1.], true));
        live.publish_provisional(tx).unwrap();
        let cp = decoded(&fixture.export(&live));
        let after = cp.provisional.as_ref().unwrap();
        assert_ne!(cp.obstacles, after.obstacles);
        if x == 100. {
            assert_eq!(cp.meta.topology, after.meta.topology);
            assert_eq!(cp.meta.next_group, after.meta.next_group);
            assert!(after.dirty_queue.is_empty());
        } else {
            assert!(cp.meta.next_group < after.meta.next_group);
            assert!(!after.dirty_queue.is_empty());
        }
        assert_eq!(fixture.export(&fixture.restore(&cp)), cp);
    }
}

pub(super) fn third_party_motion<V: SurfacePoint, const D: usize>(mut fixture: Fixture<V, D>) {
    let third = IslandId(3);
    let (&source, yard) = fixture
        .bundle
        .tiles
        .iter()
        .find(|(key, _)| key.coord == YARD)
        .unwrap();
    let mut key = source;
    key.island = third;
    fixture.bundle.tiles.insert(key, yard.clone());
    let mut live = fixture.mount();
    let id = live.allocate_link_id().unwrap();
    let mut tx = live.begin_transaction();
    tx.set_island_pose(SHIP, pose(8.));
    // The yard corner is inside the landing's snap box but outside the
    // snap radius. It will be rejected when the ship departs.
    tx.set_island_pose(third, IslandPose::new(point(4.35, 0.35), 0.).unwrap());
    tx.upsert_link(
        id,
        link(point::<V>(0.25, 0.25), point::<V>(8.25, 0.25)),
        OffMeshLinkPolicy::Open,
    );
    live.commit(tx).unwrap();
    live.set_island_pose(SHIP, pose(12.)).unwrap();
    let mut tx = live.begin_transaction();
    tx.set_island_pose(third, pose(20.));
    live.publish_provisional(tx).unwrap();
    let cp = decoded(&fixture.export(&live));
    let after = cp.provisional.as_ref().unwrap();
    let availability = |root: &PortableCheckpoint| {
        let binding = root.links[&id].binding.as_ref().unwrap();
        assert!(binding.incident_faces[0].iter().all(|f| f.island == STATIC));
        assert!(binding.incident_faces[1].is_empty());
        binding.state
    };
    assert_eq!(availability(&cp), LinkBindingState::Suspended);
    assert_eq!(availability(after), LinkBindingState::WaitingForDestination);
    assert!(
        diff_checkpoints(&cp, after)
            .0
            .iter()
            .any(|d| d.section == "LINKS" && d.path.ends_with(".binding.state"))
    );
    assert_eq!(cp.meta.topology, after.meta.topology);
    assert!(cp.meta.pose < after.meta.pose);
    assert_eq!(fixture.export(&fixture.restore(&cp)), cp);
}
