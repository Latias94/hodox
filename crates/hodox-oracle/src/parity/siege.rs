use super::*;
use OffMeshLinkPolicy::{Closed, DrainOnly, Open};
use hodox_cook::{
    self as cook, AuthoredLink, CookedBundle, PortableCheckpoint, RawMesh, SparseDelta,
    TileGridSpec,
};

const BRIDGE: OffMeshLinkId = OffMeshLinkId(4);
const BREACH: TileVariantId = TileVariantId(1);

// Compile the two separated banks and the continuous breached surface from
// different source meshes. Only the latter has evidence for crossing x = 1.
fn banks<const D: usize>(spans: &[[f64; 2]]) -> CookedBundle<D> {
    let mut mesh = RawMesh {
        vertices: Vec::new(),
        triangles: Vec::new(),
        areas: Vec::new(),
        area_costs: [1.; AREA_COUNT],
        profile: profile(),
        wall_clearance: SOLID,
    };
    for &[lo, hi] in spans {
        let base = mesh.vertices.len() as u32;
        for (x, z) in [(lo, 0.), (hi, 0.), (hi, 1.), (lo, 1.)] {
            let mut p = [0.; D];
            p[0] = x;
            p[D - 1] = z;
            mesh.vertices.push(p);
        }
        mesh.triangles
            .extend(TRIANGLES.map(|tri| tri.map(|i| i + base)));
        mesh.areas.extend([area(); 2]);
    }
    mesh.compile(TileGridSpec {
        origin: [0.; 2],
        tile_size: 1.,
    })
    .unwrap()
}

fn castle<const D: usize>() -> CookedBundle<D> {
    let mut castle = banks(&[[0., 0.875], [1.125, 2.]]);
    let breach = banks(&[[0., 2.]]);
    for (mut key, tile) in breach.tiles {
        key.variant = BREACH;
        castle.tiles.insert(key, tile);
    }
    for (id, mut binding) in breach.seams {
        binding.tile_a.variant = BREACH;
        binding.tile_b.variant = BREACH;
        castle.seams.insert(id, binding);
    }
    castle.links.insert(
        BRIDGE,
        AuthoredLink {
            start: [0.75, 0., 0.5],
            end: [1.25, 0., 0.5],
            bidirectional: true,
            cost_multiplier: 1.,
            area: area(),
            tag: 4,
            traversal: NavTraversalKind::OffMesh(4),
            max_snap_distance: 0.0625,
        },
    );
    castle
}

fn exercise<V: SurfacePoint, const D: usize>(
    trace: &mut Trace<'_>,
    bundle: &CookedBundle<D>,
    mut world: NavWorld<V>,
    export: impl Fn(&NavWorld<V>) -> PortableCheckpoint,
    restore: impl Fn(&PortableCheckpoint) -> NavWorld<V>,
    digest: fn(&NavWorld<V>) -> [u8; 32],
) {
    let start = V::from_xyz(Q::new(0.25, 0., 0.75));
    let end = V::from_xyz(Q::new(1.75, 0., 0.25));
    let mut previous = None;
    for (tick, policy) in [Open, DrainOnly, Closed].into_iter().enumerate() {
        let _guard = DeterministicFpGuard::enter();
        if policy != Open {
            let mut tx = world.begin_transaction_at(tick as u64);
            tx.set_link_policy(BRIDGE, policy);
            if policy == Closed {
                for tile in [A, B] {
                    tx.set_tile_variant(tile, BREACH);
                }
                for seam in bundle.seams.values() {
                    tx.register_seam(seam.to_binding());
                }
            }
            let (_, delta) = world.commit(tx).unwrap();
            assert_eq!(delta.0, [(BRIDGE, policy)]);
            if policy == DrainOnly {
                assert_eq!(delta.1.len(), 2);
                for (event, reverse) in delta.1.iter().zip([false, true]) {
                    let PortalChange::Removed(portal) = event else {
                        panic!("drawbridge did not drain");
                    };
                    assert_eq!(portal.id, PortalId::Link(BRIDGE, reverse));
                }
            } else {
                assert!(!bundle.seams.is_empty());
                assert_eq!(delta.1.len(), 2 * bundle.seams.len());
                assert!(delta.1.iter().all(
                    |e| matches!(e, PortalChange::Added(p) if matches!(p.id, PortalId::Seam(..)))
                ));
            }
            trace.delta(&delta);
        }
        let checkpoint = export(&world);
        let bytes = checkpoint.encode().unwrap();
        assert_eq!(&bytes[..8], b"HODXCP\x01\0");
        let decoded = PortableCheckpoint::decode(&bytes).unwrap();
        assert_eq!(decoded.encode().unwrap(), bytes);
        let restored = restore(&decoded);
        let state = digest(&world);
        assert_eq!(digest(&restored), state);
        assert_eq!(export(&restored).encode().unwrap(), bytes);
        trace.hash.field(&state);
        trace.hash.field(&bytes);
        if let Some(base) = previous {
            let wire = cook::compute_delta(&base, &checkpoint).encode().unwrap();
            assert_eq!(&wire[..8], b"HODXDL\x01\0");
            let delta = SparseDelta::decode(&wire).unwrap();
            assert_eq!(delta.encode().unwrap(), wire);
            let applied = cook::apply_delta(&base, &delta).unwrap();
            assert!(cook::diff::diff_checkpoints(&checkpoint, &applied).is_empty());
            assert_eq!(applied.encode().unwrap(), bytes);
            assert_eq!(digest(&restore(&applied)), state);
            trace.hash.field(&wire);
        }
        previous = Some(decoded);
        world = restored;
        let view = world.view();
        assert_eq!(view.policy(BRIDGE), Some(policy));
        if policy == DrainOnly {
            let mut scratch = QueryScratch::with_capacity(128, 64);
            let mut out = PathOutput::with_capacity(64);
            assert_eq!(
                trace.hot(|| view.query().find_path(
                    start,
                    end,
                    filter(),
                    WORK,
                    &mut scratch,
                    &mut out
                )),
                SearchOutcome::Unreachable
            );
        } else {
            let path = trace.path(&view, start, end);
            let crossed = path
                .steps
                .iter()
                .any(|s| matches!(s, NavPathStep::OffMeshLink { id: BRIDGE, .. }));
            assert_eq!(crossed, policy == Open);
        }
    }
}

pub(super) fn run(trace: &mut Trace<'_>) {
    let planar = castle();
    exercise(
        trace,
        &planar,
        cook::mount_bundle_2d(&planar).unwrap(),
        |w| cook::export_checkpoint_2d(w, &planar).unwrap(),
        |cp| cook::restore_checkpoint_2d(cp, &planar).unwrap(),
        NavWorld2d::digest,
    );
    let spatial = castle();
    exercise(
        trace,
        &spatial,
        cook::mount_bundle_3d(&spatial).unwrap(),
        |w| cook::export_checkpoint_3d(w, &spatial).unwrap(),
        |cp| cook::restore_checkpoint_3d(cp, &spatial).unwrap(),
        NavWorld3d::digest,
    );
}
