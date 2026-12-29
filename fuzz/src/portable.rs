use super::*;
use hodox::wire::WireError;
use hodox_cook::{
    BinaryBudget, BinaryLimits, CaptureScope, CookError, CookedBundle, CookedBundle2d,
    CookedBundle3d, PortableCapture, PortableCheckpoint, ProductBinding, RootProductSource,
    SparseDelta, TileGridSpec, apply_delta, capture_portable_2d, capture_portable_3d,
    compute_delta, restore_portable_2d, restore_portable_3d,
};

fn limited(total: u64) -> BinaryBudget {
    BinaryBudget::new(BinaryLimits {
        max_total_bytes: total,
        ..BinaryLimits::default()
    })
}

// Exercise malformed inputs under a small allowance too. For valid frames
// cut one byte from the measured charge, including collection storage.
fn decode<T>(
    data: &[u8],
    read: impl Fn(&[u8], &mut BinaryBudget) -> Result<T, CookError>,
) -> Option<(T, BinaryBudget)> {
    let mut budget = BinaryBudget::default();
    let frame = read(data, &mut budget);
    let cap = budget.used().saturating_sub(1);
    let mut tight = limited(cap);
    let retry = read(data, &mut tight);
    assert!(tight.used() <= cap);
    let value = frame.ok()?;
    assert_eq!(
        retry.err(),
        Some(CookError::Wire(WireError::BudgetExhausted))
    );
    Some((value, budget))
}

pub fn fuzz_hodxbn_decode(data: &[u8]) {
    let _fp = DeterministicFpGuard::enter();
    if let Some((b, _)) = decode(data, CookedBundle2d::decode_with_budget) {
        assert_eq!(b.encode().unwrap(), data);
    }
    if let Some((b, _)) = decode(data, CookedBundle3d::decode_with_budget) {
        assert_eq!(b.encode().unwrap(), data);
    }
}

fn capture(world: &NavWorld2d) -> PortableCapture<2> {
    let grid = TileGridSpec::origin_zero(1.);
    let source = if world.view().tiles().is_empty() {
        RootProductSource::Empty { grid }
    } else {
        RootProductSource::Runtime { grid }
    };
    let candidate = world.provisional_token().map(|_| source);
    capture_portable_2d(world, source, candidate, CaptureScope::Full).unwrap()
}

// Keep the same concrete products available to both decoder drivers, so
// mutations can get past structural validation into restore and delta apply.
fn fixture() -> &'static PortableCapture<2> {
    static BASE: std::sync::OnceLock<PortableCapture<2>> = std::sync::OnceLock::new();
    BASE.get_or_init(|| capture(&harbor().0))
}

type Bundles<const D: usize> = std::collections::BTreeMap<[u8; 32], Arc<CookedBundle<D>>>;

#[derive(Default)]
struct Fixtures {
    roots: Vec<PortableCheckpoint>,
    planar: Bundles<2>,
    spatial: Bundles<3>,
}

fn fixtures() -> &'static Fixtures {
    static FIXTURES: std::sync::OnceLock<Fixtures> = std::sync::OnceLock::new();
    FIXTURES.get_or_init(build_seeds)
}

fn try_restore(root: &PortableCheckpoint, mut budget: BinaryBudget) -> Result<(), CookError> {
    let bank = fixtures();
    let restore = |budget: &mut BinaryBudget| {
        let (actual, replay) = match root.meta.dimension {
            2 => {
                let world = restore_portable_2d(root, &bank.planar, budget)?;
                (
                    world.digest(),
                    NavWorld2d::from_logical_state(world.logical_state())
                        .unwrap()
                        .digest(),
                )
            }
            3 => {
                let world = restore_portable_3d(root, &bank.spatial, budget)?;
                (
                    world.digest(),
                    NavWorld3d::from_logical_state(world.logical_state())
                        .unwrap()
                        .digest(),
                )
            }
            _ => unreachable!("validated dimension"),
        };
        assert_eq!(actual, replay);
        Ok(())
    };
    let before = budget.used();
    restore(&mut budget)?;
    assert!(budget.used() > before);
    let mut tight = limited(budget.used() - 1);
    tight.charge(before).unwrap();
    assert_eq!(
        restore(&mut tight),
        Err(CookError::Wire(WireError::BudgetExhausted))
    );
    Ok(())
}

pub fn fuzz_hodxcp_decode(data: &[u8]) {
    let _fp = DeterministicFpGuard::enter();
    if let Some((root, budget)) = decode(data, PortableCheckpoint::decode_with_budget) {
        assert!(root.validate().is_ok());
        assert_eq!(root.encode().unwrap(), data);
        let _ = try_restore(&root, budget);
    }
}

pub fn fuzz_hodxdl_decode(data: &[u8]) {
    let _fp = DeterministicFpGuard::enter();
    if let Some((delta, budget)) = decode(data, SparseDelta::decode_with_budget) {
        assert_eq!(delta.encode().unwrap(), data);
        let base = seeds()
            .iter()
            .find(|cp| cp.digest() == delta.base_digest)
            .unwrap_or(&fixture().checkpoint);
        if let Ok(root) = apply_delta(base, &delta) {
            assert_eq!(root.digest(), delta.target_digest);
            let _ = try_restore(&root, budget);
        }
    }
}

pub(super) fn round_trip(world: &NavWorld2d) -> NavWorld2d {
    let saved = capture(world);
    let ProductBinding::Bundle { digest } = saved.checkpoint.meta.binding else {
        panic!("missing products")
    };
    assert!(saved.bundles.contains_key(&digest));
    let base = &fixture().checkpoint;
    let cp = base.encode().unwrap();
    let dl = compute_delta(base, &saved.checkpoint).encode().unwrap();
    let restore = |budget: &mut BinaryBudget| {
        let base = PortableCheckpoint::decode_with_budget(&cp, budget)?;
        let patch = SparseDelta::decode_with_budget(&dl, budget)?;
        let applied = apply_delta(&base, &patch)?;
        assert_eq!(applied, saved.checkpoint);
        restore_portable_2d(&applied, &saved.bundles, budget)
    };
    let mut budget = BinaryBudget::default();
    let copy = restore(&mut budget).unwrap();
    assert_eq!(copy.digest(), world.digest());
    assert_eq!(copy.logical_state(), world.logical_state());
    let mut tight = limited(budget.used() - 1);
    assert_eq!(
        restore(&mut tight).err(),
        Some(CookError::Wire(WireError::BudgetExhausted))
    );
    assert!(tight.used() < budget.used());
    copy
}

#[cfg(any(test, feature = "libfuzzer"))]
pub(super) fn bundle_frames() -> Vec<Vec<u8>> {
    let bank = fixtures();
    bank.planar
        .values()
        .map(|b| b.encode().unwrap())
        .chain(bank.spatial.values().map(|b| b.encode().unwrap()))
        .collect()
}

pub(super) fn seeds() -> &'static [PortableCheckpoint] {
    &fixtures().roots
}

// Produce real candidate roots with independently assembled products. Each
// transition is also a base for sparse patches in the opposite direction.
fn swaps<V: SurfacePoint, const D: usize>(
    roots: &mut Vec<PortableCheckpoint>,
    bundles: &mut Bundles<D>,
    capture: impl Fn(
        &NavWorld<V>,
        RootProductSource<'_, D>,
        Option<RootProductSource<'_, D>>,
        CaptureScope,
    ) -> Result<PortableCapture<D>, CookError>,
) {
    let grid = TileGridSpec::origin_zero(1.);
    let empty = RootProductSource::Empty { grid };
    let runtime = RootProductSource::Runtime { grid };
    let mut world = NavWorld::<V>::new();
    let mut tx = world.begin_transaction();
    tx.mount_island(SHIP, IslandPose::default());
    world.commit(tx).unwrap();
    let mut tx = world.begin_transaction();
    tx.unmount_island(SHIP);
    world.commit(tx).unwrap();
    roots.push(
        capture(&world, empty, None, CaptureScope::Full)
            .unwrap()
            .checkpoint,
    );

    for (before, after, width) in [
        (empty, runtime, Some(1.)),
        (runtime, runtime, Some(0.875)),
        (runtime, empty, None),
    ] {
        let mut tx = world.begin_transaction();
        if let Some(width) = width {
            tx.mount_tile(A, quad(0., width, 0.25));
        } else {
            tx.unmount_tile(A);
            tx.mount_island(SHIP, IslandPose::default());
        }
        let token = world.publish_provisional(tx).unwrap();
        let saved = capture(&world, before, Some(after), CaptureScope::Full).unwrap();
        let candidate = saved.checkpoint.provisional.as_ref().unwrap();
        assert_ne!(candidate.meta.binding, saved.checkpoint.meta.binding);
        bundles.extend(saved.bundles);
        roots.push(saved.checkpoint);
        world.finalize_provisional(&token).unwrap();
    }
    // Exercise convex volume reconstruction and dirty-work footprints on
    // the sloped mesh as well as on its planar projection.
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, quad(0., 1., 0.25));
    let hull = CarvePolygon2d::new([P::splat(0.25), P::new(0.75, 0.25), P::splat(0.75)]).unwrap();
    tx.upsert_obstacle(ObstacleId(2), DynamicObstacle::convex(hull, [0., 0.5]));
    world.commit(tx).unwrap();
    world
        .step_dirty_queue(1, 1, |_| BuildStepResult::Deferred)
        .unwrap();
    let saved = capture(&world, runtime, None, CaptureScope::Full).unwrap();
    assert_eq!(
        saved.checkpoint.dirty_queue[&(IslandId(0), A)].deferral_count,
        1
    );
    bundles.extend(saved.bundles);
    roots.push(saved.checkpoint);
}

fn build_seeds() -> Fixtures {
    let _fp = DeterministicFpGuard::enter();
    let (mut world, _) = harbor();
    let empty = capture(&NavWorld2d::new()).checkpoint;
    assert!(matches!(empty.meta.binding, ProductBinding::Empty { .. }));
    let mut tx = world.begin_transaction_at(7);
    tx.set_face_area(BaseFaceRef::default(), NavAreaId::new(1).unwrap());
    tx.upsert_obstacle(
        ObstacleId(1),
        DynamicObstacle::obb(P::splat(0.5), P::new(0.125, 0.0625), 0.35),
    );
    world.commit(tx).unwrap();
    let pending = capture(&world).checkpoint;
    assert!(!pending.dirty_queue.is_empty());
    assert_eq!(pending.area_overrides.len(), 1);
    world.step_tier1_carving(4, CarveBudget::default()).unwrap();
    let mut tx = world.begin_transaction();
    tx.create_link(crossing(), OffMeshLinkPolicy::Open).unwrap();
    world.publish_provisional(tx).unwrap();
    let mut bank = Fixtures {
        planar: fixture().bundles.clone(),
        roots: vec![
            empty,
            fixture().checkpoint.clone(),
            pending,
            capture(&world).checkpoint,
        ],
        ..Default::default()
    };
    swaps(&mut bank.roots, &mut bank.planar, capture_portable_2d);
    swaps(&mut bank.roots, &mut bank.spatial, capture_portable_3d);
    bank
}

#[test]
fn all_seed_roots_reach_budgeted_restore_in_their_own_dimension() {
    let _fp = DeterministicFpGuard::enter();
    let bank = fixtures();
    assert!(bank.planar.len() >= 2 && bank.spatial.len() >= 2);
    for cp in seeds() {
        let (decoded, budget) = decode(
            &cp.encode().unwrap(),
            PortableCheckpoint::decode_with_budget,
        )
        .unwrap();
        try_restore(&decoded, budget).unwrap();
    }
}

#[test]
fn delta_seeds_reject_stale_remounts_and_lost_retirements_in_both_dimensions() {
    let _fp = DeterministicFpGuard::enter();
    let mut rejected = [[false; 2]; 2];
    for frame in corpus::hodxdl() {
        let (delta, budget) = decode(&frame, SparseDelta::decode_with_budget).unwrap();
        let base = seeds()
            .iter()
            .find(|cp| cp.digest() == delta.base_digest)
            .unwrap();
        match apply_delta(base, &delta) {
            Ok(root) => try_restore(&root, budget).unwrap(),
            Err(error) => {
                assert_eq!(error, CookError::NonCanonical);
                let prior = base.retired_islands[&SHIP];
                let after = delta.provisional.unwrap().unwrap();
                assert!(!after.retired_islands.contains_key(&SHIP));
                let remount = after.islands.get(&SHIP);
                if let Some(island) = remount {
                    assert_eq!(island.incarnation, prior);
                }
                rejected[usize::from(base.meta.dimension - 2)][usize::from(remount.is_some())] =
                    true;
            }
        }
    }
    assert_eq!(rejected, [[true; 2]; 2]);
}
