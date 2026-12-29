//! Real 2D and 3D checkpoint continuation through public runtime transactions.
#![forbid(unsafe_code)]
#![no_std]
#![cfg(any(feature = "2d", feature = "3d"))]

extern crate alloc;

use alloc::{sync::Arc, vec, vec::Vec};
use hodox::{
    DynamicObstacle, IslandPose, LinkAnchor, LinkBindingState, NavTile, NavWorld, OffMeshLinkDesc,
    PathOutput, QueryBudget, QueryScratch, SearchOutcome, SurfacePoint, TileOwner, TileReplacement,
    TransactionError, filter::*, identity::*,
};
use hodox_cook::{
    AuthoredLink, CookError, CookedBundle, DVec3, PortableAnchor, PortableCheckpoint,
    PortableReplacement, RawMesh, SparseDelta, TileGridSpec, apply_delta, compute_delta,
    diff::diff_checkpoints,
};

#[path = "checkpoint_world/products.rs"]
mod products;

const SHIP: IslandId = IslandId(1);
const STATIC: IslandId = IslandId(0);
const BERTH: TileCoord = TileCoord(0, 0);
const PIER: TileCoord = TileCoord(1, 0);
const YARD: TileCoord = TileCoord(4, 0);
const BUDGET: QueryBudget = QueryBudget(10_000);
const OWNER: TileOwner = TileOwner {
    region: 8,
    instance: 3,
    generation: 9,
};

fn profile() -> AgentProfile {
    AgentProfile::new(0.0625, 1., 0.25, 1.).unwrap()
}
fn point<V: SurfacePoint>(x: f64, z: f64) -> V {
    V::from_xyz(DVec3::new(x, 0., z))
}
fn pose<V: SurfacePoint>(x: f64) -> IslandPose<V> {
    IslandPose::new(point(x, 0.), 0.).unwrap()
}
fn bundle<const D: usize>() -> CookedBundle<D> {
    let geometry = [
        [0., 0.],
        [2., 0.],
        [2., 1.],
        [0., 1.],
        [4., 0.],
        [5., 0.],
        [4., 1.],
    ];
    let mut bundle = RawMesh {
        vertices: geometry
            .into_iter()
            .map(|[x, z]| {
                core::array::from_fn(|axis| {
                    if axis == 0 {
                        x
                    } else if axis == D - 1 {
                        z
                    } else {
                        0.
                    }
                })
            })
            .collect(),
        triangles: vec![[0, 1, 2], [0, 2, 3], [4, 5, 6]],
        areas: vec![NavAreaId::new(0).unwrap(); 3],
        area_costs: [1.; AREA_COUNT],
        profile: profile(),
        wall_clearance: WallClearanceConvention::SolidBoundary,
    }
    .compile(TileGridSpec {
        origin: [0.; 2],
        tile_size: 1.,
    })
    .unwrap();
    for (mut key, tile) in bundle.tiles.clone() {
        if key.coord == YARD {
            continue;
        }
        key.island = SHIP;
        bundle.tiles.insert(key, tile.clone());
        key.variant = TileVariantId(7);
        bundle.tiles.insert(key, tile);
    }
    for (id, mut seam) in bundle.seams.clone() {
        seam.tile_a.island = SHIP;
        seam.tile_b.island = SHIP;
        seam.seam.border = id + 20;
        bundle.seams.insert(id + 20, seam.clone());
        seam.tile_a.variant = TileVariantId(7);
        seam.tile_b.variant = TileVariantId(7);
        seam.seam.border = id + 40;
        bundle.seams.insert(id + 40, seam);
    }
    bundle.links.insert(
        OffMeshLinkId(4),
        AuthoredLink {
            start: [0.25, 0., 0.25],
            end: [1.75, 0., 0.75],
            bidirectional: true,
            cost_multiplier: 1.,
            area: NavAreaId::new(0).unwrap(),
            tag: 4,
            traversal: OffMeshKind(4),
            max_snap_distance: 0.125,
        },
    );
    bundle
}

fn path<V: SurfacePoint>(world: &NavWorld<V>, x: f64) -> PathOutput<V> {
    let view = world.view();
    let query = view.query();
    let start = point(x + 0.25, 0.875);
    let goal = point(x + 1.75, 0.875);
    let filter = NavQueryFilter::new(profile(), NavAreaMask::ALL);
    let projection = query
        .nearest_surface(start, point(0.25, 0.25), filter)
        .unwrap();
    assert_eq!(projection.key.island, SHIP);
    assert_eq!(projection.point, start);
    assert_eq!(projection.distance_squared.to_bits(), 0f64.to_bits());
    let mut output = PathOutput::with_capacity(64);
    let mut scratch = QueryScratch::with_capacity(128, 128);
    assert_eq!(
        query.find_path(start, goal, filter, BUDGET, &mut scratch, &mut output),
        SearchOutcome::Complete
    );
    let mut pulled = Vec::with_capacity(64);
    assert_eq!(
        query.pull_funnel(&output.corridor, BUDGET, &mut scratch, &mut pulled),
        SearchOutcome::Complete
    );
    assert_eq!(pulled, output.steps);
    output
}

fn decoded(checkpoint: &PortableCheckpoint) -> PortableCheckpoint {
    let bytes = checkpoint.encode().unwrap();
    let decoded = PortableCheckpoint::decode(&bytes).unwrap();
    assert_eq!(&bytes[..8], b"HODXCP\x02\0");
    assert_eq!(decoded.encode().unwrap(), bytes);
    decoded
}

fn observe_pose<V: SurfacePoint, const D: usize>(fixture: &Fixture<V, D>) {
    let mut left = fixture.mount();
    let mut right = fixture.mount();
    left.set_island_pose(SHIP, pose(8.)).unwrap();
    right.set_island_pose(SHIP, pose(4.)).unwrap();
    let lhs = fixture.export(&left);
    let rhs = fixture.export(&right);
    assert_eq!(
        lhs.islands[&SHIP].pose_revision,
        rhs.islands[&SHIP].pose_revision
    );
    assert_ne!(lhs.digest(), rhs.digest());
    assert_ne!(lhs.encode().unwrap(), rhs.encode().unwrap());
    let differences = diff_checkpoints(&lhs, &rhs);
    assert_eq!(differences.0.len(), 1);
    assert_eq!(differences.0[0].section, "ISLANDS");
    assert_eq!(differences.0[0].path, "[IslandId(1)].translation[0]");
    for (world, checkpoint, x) in [(left, lhs, 8.), (right, rhs, 4.)] {
        let restored = fixture.restore(&decoded(&checkpoint));
        assert_eq!(fixture.digest(&restored), fixture.digest(&world));
        assert_eq!(path(&world, x), path(&restored, x));
    }
}

fn retire_remount<V: SurfacePoint, const D: usize>(fixture: &Fixture<V, D>) {
    let mut live = fixture.mount();
    let mounted = live.logical_state();
    let mut transaction = live.begin_transaction();
    transaction.unmount_island(SHIP);
    live.commit(transaction).unwrap();
    let checkpoint = decoded(&fixture.export(&live));
    assert_eq!(checkpoint.retired_islands[&SHIP], IslandIncarnation(1));
    let mut restored = fixture.restore(&checkpoint);
    assert_eq!(fixture.digest(&live), fixture.digest(&restored));
    for world in [&mut live, &mut restored] {
        let mut transaction = world.begin_transaction();
        transaction.mount_island(SHIP, pose(4.));
        for (&(island, coord), tile) in &mounted.tiles {
            if island == SHIP {
                transaction.mount_tile_on_island(island, coord, tile.package.as_ref().clone());
            }
        }
        for (&(island, _), binding) in &mounted.seams {
            if island == SHIP {
                transaction.register_seam_on_island(island, binding.clone());
            }
        }
        world.commit(transaction).unwrap();
        assert_eq!(
            world.view().island(SHIP).unwrap().incarnation,
            IslandIncarnation(2)
        );
    }
    assert_eq!(fixture.digest(&live), fixture.digest(&restored));
}

fn obstacle<V: SurfacePoint>(min: [f64; 2], max: [f64; 2], active: bool) -> DynamicObstacle<V> {
    DynamicObstacle::aabb(point(min[0], min[1]), point(max[0], max[1]))
        .with_padding(0.0625)
        .active(active)
}
fn link<V: Copy>(
    start: impl Into<LinkAnchor<V>>,
    end: impl Into<LinkAnchor<V>>,
) -> OffMeshLinkDesc<V> {
    OffMeshLinkDesc {
        start: start.into(),
        end: end.into(),
        bidirectional: true,
        cost_multiplier: 0.75,
        area: NavAreaId::new(0).unwrap(),
        tag: 93,
        traversal: OffMeshKind(7),
        max_snap_distance: 0.125,
    }
}

fn lifecycle<V: SurfacePoint, const D: usize>(fixture: &Fixture<V, D>) {
    let mut live = fixture.mount();
    live.set_island_pose(SHIP, pose(8.)).unwrap();
    let mixed = live.allocate_link_id().unwrap();
    let dormant = live.allocate_link_id().unwrap();
    let unused = live.allocate_link_id().unwrap();
    let mut transaction = live.begin_transaction();
    transaction.upsert_link(
        mixed,
        link(
            LinkAnchor::World(point(0.25, 0.25)),
            LinkAnchor::IslandLocal {
                island: SHIP,
                point: point(0.25, 0.25),
            },
        ),
        OffMeshLinkPolicy::Open,
    );
    transaction.upsert_link(
        dormant,
        link(point::<V>(8.25, 0.25), point::<V>(9.75, 0.75)),
        OffMeshLinkPolicy::Open,
    );
    live.commit(transaction).unwrap();
    let before = fixture.export(&live);
    products::pose_only_candidate(fixture, &before, dormant);

    let mut transaction = live.begin_transaction_at(3);
    transaction.set_island_pose(SHIP, pose(12.));
    transaction.set_link_policy(mixed, OffMeshLinkPolicy::DrainOnly);
    transaction.upsert_obstacle(ObstacleId(10), obstacle([4.5, 0.], [5., 1.], true));
    transaction.upsert_obstacle(ObstacleId(11), obstacle([1., 0.], [1., 1.], false));
    live.commit(transaction).unwrap();
    let after = fixture.export(&live);
    assert_eq!(
        after.links[&dormant].binding.as_ref().unwrap().state,
        LinkBindingState::Suspended
    );
    assert!(after.links[&unused].binding.is_none());
    let desc = after.links[&mixed].binding.as_ref().unwrap().desc;
    assert!(matches!(
        [desc.start, desc.end],
        [
            PortableAnchor::World(_),
            PortableAnchor::IslandLocal { island: SHIP, .. }
        ]
    ));
    close_delta(fixture, &before, &after, &live);

    let builder = |_: hodox::DirtyTile<'_, V>| {
        let tile = NavTile::new(
            vec![point(4., 0.), point(4.25, 0.), point(4., 0.25)],
            vec![[0, 1, 2]],
            vec![NavAreaId::new(0).unwrap()],
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap()
        .with_epoch(TileEpoch(13));
        TileReplacement::Surface {
            tile: Arc::new(
                tile.with_surface_ids(Some(vec![SurfaceSheetId(2)]), None)
                    .unwrap(),
            ),
            origins: hodox::ReplacementFaceOrigins::Identity,
            seams: vec![],
        }
    };
    assert_eq!(live.next_dirty_tile().unwrap().key, (STATIC, YARD));
    assert_eq!(
        live.step_dirty_queue(4, 1, |work| hodox::BuildStepResult::Ready(builder(work)))
            .unwrap()
            .len(),
        1
    );
    assert!(live.view().has_overlay(YARD));

    let mut transaction = live.begin_transaction_at(5);
    transaction.upsert_obstacle(ObstacleId(12), obstacle([0.75, 0.], [1.25, 1.], true));
    live.commit(transaction).unwrap();
    let work = live.next_dirty_tile().unwrap();
    assert_eq!(work.key, (STATIC, BERTH));
    assert_eq!(
        live.stage_tile_replacement(
            &live.issue_publication_token(),
            work.group,
            (STATIC, BERTH),
            TileReplacement::FullyBlocked
        )
        .unwrap(),
        None
    );
    let staged = fixture.export(&live);
    live.step_dirty_queue(5, 1, |_| hodox::BuildStepResult::Deferred)
        .unwrap();
    let pending = fixture.export(&live);
    assert!(
        pending
            .dirty_queue
            .values()
            .all(|work| work.deferral_count == 1)
    );
    close_delta(fixture, &staged, &pending, &live);
    assert_eq!(pending.work_order(), [(STATIC, PIER)]);
    assert_eq!(
        pending.work_order().first().copied(),
        live.next_dirty_tile().map(|work| work.key)
    );
    assert!(!pending.face_masks.is_empty() && !pending.seam_masks.is_empty());
    assert!(matches!(
        pending.tiles[&(STATIC, YARD)].overlay,
        Some(PortableReplacement::Surface { .. })
    ));
    let mut inherited = pending.clone();
    let yard = inherited.tiles.get_mut(&(STATIC, YARD)).unwrap();
    let Some(PortableReplacement::Surface {
        tile,
        seams,
        origins,
    }) = yard.overlay.take()
    else {
        unreachable!();
    };
    assert!(seams.is_empty());
    assert!(!tile.edge_clearance.is_empty());
    yard.overlay = Some(PortableReplacement::Inherited { tile, origins });
    let inherited_world = fixture.restore(&decoded(&inherited));
    assert_eq!(fixture.export(&inherited_world), inherited);
    let differences = diff_checkpoints(&pending, &inherited);
    assert_eq!(differences.0.len(), 1);
    assert!(differences.0[0].path.ends_with(".overlay.kind"));
    let yard = inherited.tiles.get_mut(&(STATIC, YARD)).unwrap();
    let Some(PortableReplacement::Inherited { tile, .. }) = yard.overlay.as_mut() else {
        unreachable!();
    };
    tile.profile = AgentProfile::new(0.125, 1., 0.25, 1.).unwrap();
    assert_eq!(
        (fixture.restore_world)(&inherited, &fixture.bundle).err(),
        Some(CookError::InvalidReference)
    );

    let logical = live.logical_state();
    let mut package = logical.tiles[&(SHIP, BERTH)].package.as_ref().clone();
    package.base = Arc::new(package.base.as_ref().clone().with_epoch(TileEpoch(6)));
    let alternative = package.variants.get_mut(&TileVariantId(7)).unwrap();
    *alternative = Arc::new(alternative.as_ref().clone().with_epoch(TileEpoch(7)));
    package.owner = Some(OWNER);
    let mut transaction = live.begin_transaction_at(6);
    transaction.mount_tile_on_island(SHIP, BERTH, package);
    transaction.set_tile_variant_on_island(SHIP, BERTH, TileVariantId(7));
    transaction.set_tile_variant_on_island(SHIP, PIER, TileVariantId(7));
    for seam in fixture
        .bundle
        .seams
        .values()
        .filter(|seam| seam.tile_a.island == SHIP && seam.tile_a.variant == TileVariantId(7))
    {
        transaction.register_seam_on_island(SHIP, seam.to_binding());
    }
    let stale = live.publish_provisional(transaction).unwrap();
    let open = fixture.export(&live);
    close_delta(fixture, &pending, &open, &live);
    let mut restored = fixture.restore(&decoded(&open));
    assert_eq!(fixture.digest(&live), fixture.digest(&restored));
    assert_eq!(path(&live, 12.), path(&restored, 12.));
    assert!(!restored.validate_publication_token(&live.issue_publication_token()));
    assert_eq!(
        restored.finalize_provisional(&stale),
        Err(TransactionError::StaleToken)
    );

    let mut cancelled = fixture.restore(&open);
    cancelled
        .cancel_provisional(&cancelled.provisional_token().unwrap())
        .unwrap();
    assert_eq!(fixture.export(&cancelled), pending);

    assert_eq!(
        live.finalize_provisional(&stale),
        restored.finalize_provisional(&restored.provisional_token().unwrap())
    );
    assert_eq!(
        restored.view().tile_owner_on_island(SHIP, BERTH),
        Some(OWNER)
    );
    assert_eq!(
        restored.view().tile_on_island(SHIP, BERTH).unwrap().epoch(),
        TileEpoch(7)
    );
    assert_eq!(fixture.digest(&live), fixture.digest(&restored));
    assert_eq!(path(&live, 12.), path(&restored, 12.));
    let finish = |world: &mut NavWorld<V>| {
        world
            .step_dirty_queue(7, 1, |_| {
                hodox::BuildStepResult::Ready(TileReplacement::FullyBlocked)
            })
            .unwrap()
    };
    let publication = finish(&mut live);
    assert_eq!(publication.len(), 1);
    assert_eq!(publication, finish(&mut restored));
    assert_eq!(fixture.digest(&live), fixture.digest(&restored));
    close_delta(fixture, &open, &fixture.export(&live), &live);
}

fn close_delta<V: SurfacePoint, const D: usize>(
    fixture: &Fixture<V, D>,
    before: &PortableCheckpoint,
    after: &PortableCheckpoint,
    expected: &NavWorld<V>,
) {
    let bytes = compute_delta(before, after).encode().unwrap();
    assert_eq!(&bytes[..8], b"HODXDL\x02\0");
    let delta = SparseDelta::decode(&bytes).unwrap();
    assert_eq!(delta.encode().unwrap(), bytes);
    let applied = apply_delta(before, &delta).unwrap();
    assert_eq!(applied.encode().unwrap(), after.encode().unwrap());
    assert!(diff_checkpoints(after, &applied).is_empty());
    assert_eq!(
        fixture.digest(&fixture.restore(&applied)),
        fixture.digest(expected)
    );
}

fn reject_bad_references<V: SurfacePoint, const D: usize>(fixture: &Fixture<V, D>) {
    let checkpoint = fixture.export(&fixture.mount());
    let restore = |checkpoint| (fixture.restore_world)(checkpoint, &fixture.bundle).err();

    let mut wrong_bundle = checkpoint.clone();
    let hodox_cook::ProductBinding::Bundle { digest } = &mut wrong_bundle.meta.binding else {
        unreachable!()
    };
    digest[0] ^= 1;
    assert_eq!(
        restore(&wrong_bundle),
        Some(CookError::BundleDigestMismatch)
    );

    let mut unknown_variant = checkpoint.clone();
    unknown_variant
        .tiles
        .get_mut(&(SHIP, BERTH))
        .unwrap()
        .variant = TileVariantId(u16::MAX);
    assert_eq!(restore(&unknown_variant), Some(CookError::InvalidReference));

    let mut bad_seam = checkpoint.clone();
    bad_seam.seams.values_mut().next().unwrap().edge_a.0 = u32::MAX;
    assert_eq!(restore(&bad_seam), Some(CookError::InvalidReference));

    let mut removed_seams = checkpoint;
    removed_seams.seams.clear();
    let restored = fixture.restore(&decoded(&removed_seams));
    assert_eq!(fixture.export(&restored), removed_seams);
}

struct Fixture<V, const D: usize> {
    bundle: CookedBundle<D>,
    mount_world: fn(&CookedBundle<D>) -> Result<NavWorld<V>, CookError>,
    export_world: fn(&NavWorld<V>, &CookedBundle<D>) -> Result<PortableCheckpoint, CookError>,
    restore_world: fn(&PortableCheckpoint, &CookedBundle<D>) -> Result<NavWorld<V>, CookError>,
    digest_world: fn(&NavWorld<V>) -> [u8; 32],
}
impl<V, const D: usize> Fixture<V, D> {
    fn mount(&self) -> NavWorld<V> {
        (self.mount_world)(&self.bundle).unwrap()
    }
    fn restore(&self, checkpoint: &PortableCheckpoint) -> NavWorld<V> {
        (self.restore_world)(checkpoint, &self.bundle).unwrap()
    }
    fn export(&self, world: &NavWorld<V>) -> PortableCheckpoint {
        (self.export_world)(world, &self.bundle).unwrap()
    }
    fn digest(&self, world: &NavWorld<V>) -> [u8; 32] {
        (self.digest_world)(world)
    }
}

macro_rules! qualify {
    ($feature:literal, $module:ident, $point:ty, $dim:literal, $mount:ident, $export:ident, $restore:ident) => {
        #[cfg(feature = $feature)]
        mod $module {
            use super::*;
            fn fixture() -> Fixture<$point, $dim> {
                Fixture {
                    bundle: bundle(),
                    mount_world: hodox_cook::$mount,
                    export_world: hodox_cook::$export,
                    restore_world: hodox_cook::$restore,
                    digest_world: NavWorld::<$point>::digest,
                }
            }
            #[test]
            fn selected_and_unselected_edge_clearance() {
                products::clearance(&fixture());
            }
            #[test]
            fn all_products_need_bundle_backing() {
                products::backing(&fixture());
            }
            #[test]
            fn source_seams_need_selected_product_evidence() {
                products::provenance(fixture());
            }
            #[test]
            fn same_agent_with_different_wall_conventions() {
                products::profiles(fixture());
            }
            #[test]
            fn pose_bits_at_equal_revision() {
                observe_pose(&fixture());
            }
            #[test]
            fn retired_incarnation_survives() {
                retire_remount(&fixture());
            }
            #[test]
            fn obstacle_with_and_without_dirty_tiles() {
                products::provisional_obstacle(&fixture());
            }
            #[test]
            fn dormant_world_landing_loses_a_rejected_third_party_candidate() {
                products::third_party_motion(fixture());
            }
            #[test]
            fn full_lifecycle_and_delta() {
                lifecycle(&fixture());
            }
            #[test]
            fn validates_bundle_and_selected_product_references() {
                reject_bad_references(&fixture());
            }
        }
    };
}
qualify!(
    "2d",
    planar,
    hodox_cook::DVec2,
    2,
    mount_bundle_2d,
    export_checkpoint_2d,
    restore_checkpoint_2d
);
qualify!(
    "3d",
    spatial,
    DVec3,
    3,
    mount_bundle_3d,
    export_checkpoint_3d,
    restore_checkpoint_3d
);
