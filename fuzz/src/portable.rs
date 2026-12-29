use super::*;
use hodox::wire::WireError;
use hodox_cook::{
    BinaryBudget, BinaryLimits, CaptureScope, CookError, CookedBundle2d, CookedBundle3d,
    PortableCapture, PortableCheckpoint, ProductBinding, RootProductSource, SparseDelta,
    TileGridSpec, apply_delta, capture_portable_2d, compute_delta, restore_portable_2d,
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

fn try_restore(root: &PortableCheckpoint, mut budget: BinaryBudget) {
    let before = budget.used();
    if let Ok(copy) = restore_portable_2d(root, &fixture().bundles, &mut budget) {
        assert!(budget.used() > before);
        let mut tight = limited(budget.used() - 1);
        tight.charge(before).unwrap();
        assert_eq!(
            restore_portable_2d(root, &fixture().bundles, &mut tight).err(),
            Some(CookError::Wire(WireError::BudgetExhausted))
        );
        assert_eq!(
            copy.digest(),
            NavWorld2d::from_logical_state(copy.logical_state())
                .unwrap()
                .digest()
        );
    }
}

pub fn fuzz_hodxcp_decode(data: &[u8]) {
    let _fp = DeterministicFpGuard::enter();
    if let Some((root, budget)) = decode(data, PortableCheckpoint::decode_with_budget) {
        assert!(root.validate().is_ok());
        assert_eq!(root.encode().unwrap(), data);
        try_restore(&root, budget);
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
            try_restore(&root, budget);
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

pub(super) fn seeds() -> &'static [PortableCheckpoint; 4] {
    static SEEDS: std::sync::OnceLock<[PortableCheckpoint; 4]> = std::sync::OnceLock::new();
    SEEDS.get_or_init(build_seeds)
}

fn build_seeds() -> [PortableCheckpoint; 4] {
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
    [
        empty,
        fixture().checkpoint.clone(),
        pending,
        capture(&world).checkpoint,
    ]
}
