#![forbid(unsafe_code)]

use hodox::{filter::*, identity::*, seam::*, *};
use hodox_cook::{CookedBundle2d, CookedBundle3d, PortableCheckpoint, SparseDelta};
use std::sync::Arc;
use verim::{DVec2 as P, DVec3 as Q, fp_guard::DeterministicFpGuard};

// decode() starts a fresh BinaryLimits::default() budget for each frame.
pub fn fuzz_hodxbn_decode(data: &[u8]) {
    if let Ok(b) = CookedBundle2d::decode(data) {
        assert_eq!(b.encode(), Ok(data.to_vec()));
    }
    if let Ok(b) = CookedBundle3d::decode(data) {
        assert_eq!(b.encode(), Ok(data.to_vec()));
    }
}

pub fn fuzz_hodxcp_decode(data: &[u8]) {
    if let Ok(c) = PortableCheckpoint::decode(data) {
        assert!(c.validate().is_ok());
        assert_eq!(c.encode(), Ok(data.to_vec()));
    }
}

pub fn fuzz_hodxdl_decode(data: &[u8]) {
    if let Ok(d) = SparseDelta::decode(data) {
        assert_eq!(d.encode(), Ok(data.to_vec()));
    }
}

const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const SHIP: IslandId = IslandId(1);
fn profile() -> AgentProfile {
    AgentProfile::new(0.0625, 0.5, 0.5, 1.).unwrap()
}

fn area() -> NavAreaId {
    NavAreaId::new(0).unwrap()
}

fn quad<V: SurfacePoint>(left: f64, right: f64, slope: f64) -> Arc<NavTile<V>> {
    let vertices = [(left, 0.), (right, 0.), (right, 1.), (left, 1.)]
        .map(|(x, z)| V::from_xyz(Q::new(x, slope * x, z)));
    Arc::new(
        NavTile::new(
            vertices,
            [[0, 1, 2], [0, 2, 3]],
            [area(); 2],
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap(),
    )
}

fn pair() -> NavWorld2d {
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, quad(0., 1., 0.));
    tx.mount_tile(B, quad(1., 2., 0.));
    let flat = SeamHeightProfile::new(vec![(0., 0.), (1., 0.)]).unwrap();
    tx.register_seam(SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: 1,
            interval: [0., 1.],
            sheet: SurfaceSheetId(0),
            provenance: SeamProvenance::SharedSourceEdge(1),
            outgoing: flat.clone(),
            incoming: flat,
        },
    });
    w.commit(tx).unwrap();
    w
}

struct Bytes<'a>(&'a [u8]);
impl Bytes<'_> {
    fn byte(&mut self) -> u8 {
        self.0.split_off_first().copied().unwrap_or(0)
    }

    fn coordinate(&mut self, extent: f64) -> f64 {
        match self.byte() {
            0 => -f64::MAX,
            1 => f64::MAX,
            2 => f64::from_bits(1),
            3..=15 => {
                let raw = f64::from_le_bytes(std::array::from_fn(|_| self.byte()));
                if raw.is_finite() { raw } else { 0. }
            }
            n => extent * (f64::from(n) - 16.) / 240.,
        }
    }
}

// Intersect each open box with the known plane y = slope * x. A ray
// crossing either end of this interval must stop before its interior.
fn verify<V: SurfacePoint>(w: &NavWorld<V>, boxes: &[DynamicObstacle<V>], slope: f64) {
    let view = w.view();
    let query = view.query();
    let filter = NavQueryFilter::new(profile(), NavAreaMask::ALL);
    for b in boxes {
        let (lo, hi) = (b.min.xyz(), b.max.xyz());
        let (mut left, mut right) = (lo.x.max(0.), hi.x.min(2.));
        if slope > 0. {
            left = left.max(lo.y / slope);
            right = right.min(hi.y / slope);
        }
        let (bottom, top) = (lo.z.max(0.), hi.z.min(1.));
        let z = (bottom + top) * 0.5;
        let point = |x| V::from_xyz(Q::new(x, x * slope, z));
        let middle = (left + right) * 0.5;
        if !(left < middle && middle < right && bottom < z && z < top) {
            continue;
        }
        assert!(
            query
                .nearest_surface(point(middle), V::default(), filter)
                .is_none()
        );
        // For a downhill hit, 2 - 2*t may round just inside the open box.
        // Check the actual exit face against the box, independently of t,
        // and ensure the rounded point itself admits no surface.
        if slope > 0. {
            let ray = query.nav_raycast(point(2.), point(0.), filter);
            if ray.outcome != NavRaycastOutcome::NoSurface {
                assert_eq!(ray.outcome, NavRaycastOutcome::Hit);
                if ray.position.xyz().x < right {
                    let last = ray.last.unwrap();
                    let tile = view.tile(last.tile).unwrap();
                    let index = tile
                        .logical_faces()
                        .iter()
                        .position(|&face| face == last.face)
                        .unwrap();
                    let xs = tile.triangles()[index].map(|i| tile.vertices()[i as usize].xyz().x);
                    assert!(xs.into_iter().all(|x| x >= right), "{ray:?} crossed {b:?}");
                    assert!(right - ray.position.xyz().x <= 4. * f64::EPSILON);
                    assert!(
                        query
                            .nearest_surface(ray.position, V::default(), filter)
                            .is_none()
                    );
                }
            }
        }
        // Trace across the seam in 2D and along a contour on the ramp.
        // A contour keeps the vertical test independent of ray interpolation.
        let (end, min, max) = if slope == 0. {
            (2., left, right)
        } else {
            (1., bottom, top)
        };
        let at = |u| {
            if slope == 0. {
                point(u)
            } else {
                V::from_xyz(Q::new(middle, middle * slope, u))
            }
        };
        for (from, to, edge) in [(0., end, min), (end, 0., max)] {
            let ray = query.nav_raycast(at(from), at(to), filter);
            if ray.outcome != NavRaycastOutcome::NoSurface {
                assert_eq!(ray.outcome, NavRaycastOutcome::Hit);
                let hit = ray.position.xyz();
                let u = if slope == 0. { hit.x } else { hit.z };
                assert!(
                    if from < to { u <= edge } else { u >= edge },
                    "{ray:?} crossed {b:?}"
                );
            }
        }
    }
}

fn carve<V: SurfacePoint>(
    mut world: NavWorld<V>,
    boxes: &[DynamicObstacle<V>],
    slope: f64,
    budget: CarveBudget,
) {
    let mut tx = world.begin_transaction_at(1);
    for (i, &b) in boxes.iter().enumerate() {
        tx.upsert_obstacle(ObstacleId(i as u64), b);
    }
    // Outward radius expansion can overflow even for finite input corners.
    let prior = world.capture();
    if let Err(error) = world.commit(tx) {
        assert_eq!(error, TransactionError::InvalidObstacle);
        assert!(Arc::ptr_eq(&prior, &world.capture()));
        return;
    }
    let report = world.step_tier1_carving_at(2, 2, budget).unwrap();
    if !report.publications.is_empty() {
        verify(&world, boxes, slope);
    }
}

pub fn fuzz_tier1_carve(data: &[u8]) {
    let _fp = DeterministicFpGuard::enter();
    let mut input = Bytes(data);
    let count = 1 + input.byte() % 4;
    let budget = if input.byte() % 4 == 0 {
        CarveBudget {
            max_pieces_per_face: usize::from(input.byte()),
            max_output_faces: usize::from(input.byte()),
            max_limbs: usize::from(input.byte()),
        }
    } else {
        CarveBudget::default()
    };
    let mut flat = Vec::new();
    let mut spatial = Vec::new();
    for _ in 0..count {
        let mut corner = || {
            Q::new(
                input.coordinate(2.),
                input.coordinate(1.),
                input.coordinate(1.),
            )
        };
        let (p, q) = (corner(), corner());
        let (lo, hi) = (p.min(q), p.max(q));
        flat.push(DynamicObstacle::new(lo.plane(), hi.plane()));
        spatial.push(DynamicObstacle::new(lo, hi));
    }
    carve(pair(), &flat, 0., budget);
    let mut w = NavWorld3d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, quad(0., 2., 0.5));
    w.commit(tx).unwrap();
    carve(w, &spatial, 0.5, budget);
}

fn harbor() -> (NavWorld2d, OffMeshLinkId) {
    let mut w = pair();
    let link = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    tx.mount_island(SHIP, IslandPose2d::new(P::X * 3., 0.).unwrap());
    let mut pkg = TilePackage::new(quad(0., 1., 0.));
    pkg.variants.insert(TileVariantId(1), quad(0., 1.25, 0.));
    tx.mount_tile_on_island(SHIP, A, pkg);
    tx.upsert_anchored_link(
        link,
        OffMeshLinkDesc {
            start: LinkAnchor::IslandLocal {
                island: IslandId(0),
                point: P::new(1.875, 0.25),
            },
            end: LinkAnchor::IslandLocal {
                island: SHIP,
                point: P::new(0.125, 0.25),
            },
            area: area(),
            tag: 3,
            traversal: NavTraversalKind::OffMesh(1),
            bidirectional: true,
            max_snap_distance: 0.05,
            cost_multiplier: 1.,
        },
        OffMeshLinkPolicy::Open,
    );
    w.commit(tx).unwrap();
    (w, link)
}

fn replay(world: &mut NavWorld2d, link: OffMeshLinkId, data: &[u8]) -> Vec<[u8; 32]> {
    let mut saved = world.capture_with_digest();
    let mut trace = Vec::new();
    for (i, &byte) in data.iter().take(64).enumerate() {
        let _fp = DeterministicFpGuard::enter();
        let tick = i as u64 + 1;
        let op = byte % 11;
        let arg = byte / 11;
        let id = ObstacleId(u64::from(arg % 3));
        let decision = world.provisional_token();
        match op {
            2 if decision.is_none() => {
                world
                    .step_tier1_carving_at(tick, 1 + usize::from(arg % 2), CarveBudget::default())
                    .unwrap();
            }
            7 | 8 => {
                if let Some(token) = decision {
                    if op == 7 {
                        world.finalize_provisional(&token).unwrap();
                    } else {
                        world.cancel_provisional(&token).unwrap();
                    }
                }
            }
            9 => saved = world.capture_with_digest(),
            10 => {
                world.restore(&saved.0);
                assert_eq!(world.digest(), saved.1);
            }
            2..=6 if decision.is_some() => {}
            _ => {
                let mut tx = world.begin_transaction_at(tick);
                match op {
                    0 => {
                        let center = P::new(
                            0.75 + f64::from(arg % 9) / 16.,
                            0.25 + f64::from(arg % 5) / 8.,
                        );
                        let half = P::splat(0.0625);
                        tx.upsert_obstacle(id, DynamicObstacle::new(center - half, center + half));
                    }
                    1 => tx.remove_obstacle(id),
                    3 => tx.set_island_pose(
                        SHIP,
                        IslandPose2d::new(P::new(3., f64::from(arg) / 8.), f64::from(arg) / 16.)
                            .unwrap(),
                    ),
                    4 | 6 => {
                        let current = world.view().tile_variant_on_island(SHIP, A).unwrap();
                        tx.set_tile_variant_on_island(SHIP, A, TileVariantId(current.0 ^ 1));
                    }
                    5 => tx.set_link_policy(
                        link,
                        [
                            OffMeshLinkPolicy::Open,
                            OffMeshLinkPolicy::DrainOnly,
                            OffMeshLinkPolicy::Closed,
                        ][usize::from(arg % 3)],
                    ),
                    _ => unreachable!(),
                }
                if op == 6 {
                    world.publish_provisional(tx).unwrap();
                } else {
                    world.commit(tx).unwrap();
                }
            }
        }
        let digest = world.digest();
        assert_eq!(
            NavWorld2d::from_logical_state(world.logical_state())
                .unwrap()
                .digest(),
            digest
        );
        trace.push(digest);
    }
    trace
}

pub fn fuzz_rollback_state_machine(data: &[u8]) {
    let (mut world, link) = harbor();
    let (start, digest) = world.capture_with_digest();
    let trace = replay(&mut world, link, data);
    world.restore(&start);
    assert_eq!(world.digest(), digest);
    assert_eq!(replay(&mut world, link, data), trace);
}

#[cfg(test)]
mod smoke {
    use super::*;
    use hodox_cook::{RawMesh, TileGridSpec, compute_delta};
    struct SplitMix64(u64);
    impl SplitMix64 {
        fn next(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
            let z = (self.0 ^ (self.0 >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            let z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
            z ^ (z >> 31)
        }

        fn mutate(&mut self, seed: &[u8]) -> Vec<u8> {
            let mut bytes = seed.to_vec();
            let i = (self.next() % bytes.len() as u64) as usize;
            match self.next() % 6 {
                0 => bytes.truncate(i),
                1 => bytes[i..(i + 8).min(seed.len())].fill(255),
                2 => bytes.extend(self.next().to_le_bytes()),
                3 => bytes.iter_mut().for_each(|x| *x = self.next() as u8),
                _ => bytes[i] ^= 1 << (self.next() % 8),
            }
            bytes
        }
    }

    fn bundle<const D: usize>() -> Vec<u8> {
        RawMesh::<D> {
            vertices: vec![
                [0.; D],
                std::array::from_fn(|i| if i == 0 { 1. } else { 0. }),
                std::array::from_fn(|i| if i == D - 1 { 1. } else { 0. }),
            ],
            triangles: vec![[0, 1, 2]],
            areas: vec![area()],
            profile: profile(),
            wall_clearance: WallClearanceConvention::SolidBoundary,
            area_costs: [1.; AREA_COUNT],
        }
        .compile(TileGridSpec {
            origin: [0.; 2],
            tile_size: 1.,
        })
        .unwrap()
        .encode()
        .unwrap()
    }

    fn run(driver: fn(&[u8]), seeds: &[Vec<u8>]) {
        let mut rng = SplitMix64(0xdead_beef);
        for seed in seeds {
            driver(seed);
        }
        let mut seen = std::collections::BTreeSet::new();
        for seed in seeds.iter().cycle().take(8192) {
            let bytes = rng.mutate(seed);
            if !seen.contains(&bytes) && !seeds.contains(&bytes) {
                driver(&bytes);
                seen.insert(bytes);
                if seen.len() == 1024 {
                    break;
                }
            }
        }
        assert_eq!(seen.len(), 1024);
    }

    #[test]
    fn hodxbn() {
        run(fuzz_hodxbn_decode, &[bundle::<2>(), bundle::<3>()]);
    }

    fn checkpoints() -> (PortableCheckpoint, PortableCheckpoint) {
        let asset = CookedBundle2d::decode(&bundle::<2>()).unwrap();
        let mut world = hodox_cook::mount_bundle_2d(&asset).unwrap();
        let base = hodox_cook::export_checkpoint_2d(&world, &asset).unwrap();
        let mut tx = world.begin_transaction_at(7);
        tx.upsert_obstacle(
            ObstacleId(1),
            DynamicObstacle::new(P::splat(0.125), P::splat(0.25)),
        );
        world.commit(tx).unwrap();
        let pending = hodox_cook::export_checkpoint_2d(&world, &asset).unwrap();
        assert!(!pending.dirty_queue.is_empty());
        (base, pending)
    }

    #[test]
    fn hodxcp() {
        let (base, pending) = checkpoints();
        run(
            fuzz_hodxcp_decode,
            &[base.encode().unwrap(), pending.encode().unwrap()],
        );
    }

    #[test]
    fn hodxdl() {
        let (base, pending) = checkpoints();
        run(
            fuzz_hodxdl_decode,
            &[
                compute_delta(&base, &pending).encode().unwrap(),
                compute_delta(&pending, &base).encode().unwrap(),
            ],
        );
    }

    #[test]
    fn downhill_height_boundary() {
        let mut world = NavWorld3d::new();
        let mut tx = world.begin_transaction();
        tx.mount_tile(A, quad(0., 2., 0.5));
        let b = DynamicObstacle::new(
            Q::new(0., 0.23333333333333334, 0.37916666666666665),
            Q::new(1., 0.45416666666666666, 0.5541666666666667),
        );
        tx.upsert_obstacle(ObstacleId(0), b);
        world.commit(tx).unwrap();
        assert_eq!(
            world
                .step_tier1_carving_at(1, 1, CarveBudget::default())
                .unwrap()
                .publications
                .len(),
            1
        );
        verify(&world, &[b], 0.5);
    }

    #[test]
    fn tier1() {
        run(
            fuzz_tier1_carve,
            &[vec![0, 1, 120, 64, 112, 152, 192, 160], vec![3; 32]],
        );
    }

    #[test]
    fn rollback() {
        run(
            fuzz_rollback_state_machine,
            &[
                vec![44, 2, 9, 2, 10, 2, 3, 4, 16, 27, 5, 6, 9, 7, 10, 8, 45, 2],
                (0..32).collect(),
            ],
        );
    }
}
