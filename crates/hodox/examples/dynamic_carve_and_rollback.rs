//! Stage one side per tick. Replay from the conservative mask, including the queue.
#![forbid(unsafe_code)]

use hodox::{d2::prelude::*, identity::SurfaceSheetId, seam::*};

const WEST: TileCoord = TileCoord(0, 0);
const EAST: TileCoord = TileCoord(1, 0);
const BORDER: u64 = 7;

fn blocked_world() -> NavWorld2d {
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::new(0.125, 1., 0.25, 1.).unwrap();
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    for coord in [WEST, EAST] {
        let offset = DVec2::X * f64::from(coord.0);
        let tile = NavTile2d::from_triangles(
            [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|p| p + offset),
            [[0, 1, 2], [0, 2, 3]],
            profile,
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap();
        tx.mount_tile(coord, tile);
    }
    // Explicitly connect the two authored half-edges, in west-edge parameter order.
    tx.register_seam(SeamBinding {
        tile_a: WEST,
        tile_b: EAST,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: BORDER,
            interval: [0., 1.],
            sheet: SurfaceSheetId(0),
            provenance: SeamProvenance::ExplicitBorderContract(BORDER),
            outgoing: SeamHeightProfile::flat(0.).unwrap(),
            incoming: SeamHeightProfile::flat(0.).unwrap(),
        },
    });
    world.commit(tx).unwrap();
    assert_eq!(world.view().seam_intervals(BORDER).unwrap(), [[0., 1.]]);
    let mut tx = world.begin_transaction_at(40);
    let center = DVec2::new(1., 0.5);
    let half = DVec2::splat(0.0625);
    tx.upsert_obstacle(
        ObstacleId(1),
        DynamicObstacle2d::aabb(center - half, center + half),
    );
    world.commit(tx).unwrap();
    assert_masked(&world);
    world
}

fn assert_masked(world: &NavWorld2d) {
    let view = world.view();
    assert!(view.seam_intervals(BORDER).unwrap().is_empty());
    for tile in [WEST, EAST] {
        assert!(!view.masked_faces(tile).is_empty());
        assert!(!view.has_overlay(tile));
    }
}

fn replay(world: &mut NavWorld2d) -> [[u8; 32]; 3] {
    [41, 42, 43].map(|tick| {
        let _guard = DeterministicFpGuard::enter();
        let mut limits = CarveBudget::default();
        if tick == 41 {
            limits.max_output_faces = 0;
        }
        let report = world.step_tier1_carving_at(tick, 1, limits).unwrap();
        assert_eq!(report.deferred.len(), usize::from(tick == 41));
        if tick < 43 {
            assert!(report.publications.is_empty());
            assert_masked(world);
        } else {
            assert_eq!(report.publications.len(), 1);
            assert_eq!(
                report.publications[0]
                    .changes
                    .static_tiles()
                    .collect::<Vec<_>>(),
                [WEST, EAST]
            );
            assert_eq!(
                world.view().seam_intervals(BORDER).unwrap(),
                [[0., 0.3125], [0.6875, 1.]]
            );
        }
        world.digest()
    })
}

fn main() {
    let mut world = blocked_world();
    let (masked, digest) = world.capture_with_digest();
    let expected = replay(&mut world);
    world.restore(&masked);
    assert_eq!(world.digest(), digest);
    assert_eq!(replay(&mut world), expected);
    println!("Both tiles published at tick 43. All three BLAKE3 digests replayed exactly.");
}
