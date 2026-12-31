//! Spatial summaries share the lifetime and split/merge path of directory pages.
use super::{Node, PagedCowMap};
use crate::{
    NavTile, SurfacePoint, TileKey,
    filter::{AREA_COUNT, NavQueryFilter},
    identity::{AgentProfile, IslandId},
    spatial::Aabb,
};
use alloc::{boxed::Box, sync::Arc};
use core::ops::Deref;
use verim::DVec3;

type TileNode<V> = Node<TileKey, Arc<NavTile<V>>>;

#[derive(Debug)]
pub(super) struct Summary {
    last: IslandId,
    bounds: Aabb<3>,
    // A mixed-profile subtree must descend to preserve profile filtering.
    profile: Option<AgentProfile>,
    // None encodes the common unit table without a separate allocation.
    minima: Option<Box<[f64; AREA_COUNT]>>,
}

// An area override applies to every matching product, so taking per-area
// minima before applying the query filter gives exactly the same A* bound.
fn summarize<V: SurfacePoint>(node: &TileNode<V>) -> Option<Arc<Summary>> {
    let mut result = Summary {
        last: IslandId(0),
        bounds: Aabb::empty(),
        profile: None,
        minima: None,
    };
    let mut include = |i, id, bounds, profile, table: Option<&[f64; AREA_COUNT]>| {
        result.last = id;
        result.bounds.include(bounds);
        if i == 0 {
            result.profile = profile;
        }
        if result.profile != profile {
            result.profile = None;
        }
        if result.profile.is_none() {
            result.minima = None;
            return;
        }
        if i == 0 {
            result.minima = table.copied().map(Box::new);
        } else if table.is_some() || result.minima.is_some() {
            let min = result
                .minima
                .get_or_insert_with(|| Box::new([1.; AREA_COUNT]));
            for (cost, &other) in min.iter_mut().zip(table.unwrap_or(&[1.; AREA_COUNT])) {
                *cost = cost.min(other);
            }
        }
    };
    match node {
        Node::Leaf(entries) => {
            for (i, ((id, _), tile)) in entries.iter().enumerate() {
                include(
                    i,
                    *id,
                    tile.indexed_bounds(),
                    Some(tile.profile()),
                    (!tile.unit_costs).then_some(tile.cooked_costs()),
                );
            }
        }
        Node::Branch(children) => {
            for (i, child) in children.iter().enumerate() {
                let s = child.summary.as_ref().expect("indexed tile child");
                include(i, s.last, s.bounds, s.profile, s.minima.as_deref());
            }
        }
    }
    Some(Arc::new(result))
}

// Only immutable access to the underlying public directory. All writes,
// including logical restores and overlay replacements, refresh summaries.
#[derive(Debug, Clone, PartialEq, Default)]
pub(crate) struct TileDirectory<V>(PagedCowMap<TileKey, Arc<NavTile<V>>>);
impl<V> Deref for TileDirectory<V> {
    type Target = PagedCowMap<TileKey, Arc<NavTile<V>>>;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
impl<V: SurfacePoint> TileDirectory<V> {
    pub(crate) fn insert(&mut self, key: TileKey, tile: Arc<NavTile<V>>) {
        self.0.insert_with(key, tile, summarize);
    }
    pub(crate) fn remove(&mut self, key: &TileKey) {
        self.0.remove_with(key, summarize);
    }
    pub(crate) fn min_cost(&self, filter: &NavQueryFilter) -> f64 {
        let unit = filter
            .min_area_cost(&[1.; AREA_COUNT])
            .unwrap_or(f64::INFINITY);
        self.root.min_cost(filter, unit)
    }
    // Rank only overlapping siblings. A mixed page spans multiple coordinate
    // frames and cannot provide a useful lower bound until we descend.
    pub(crate) fn visit_nearest<T: Copy>(
        &self,
        local: Option<IslandId>,
        mut frame: impl FnMut(IslandId) -> (DVec3, DVec3, DVec3, T),
        best: &core::cell::Cell<f64>,
        mut visit: impl FnMut(TileKey, &NavTile<V>, T),
    ) {
        let mut current = None;
        let mut rank = |id, b: Aabb<3>| {
            if current.as_ref().is_none_or(|&(cached, _)| cached != id) {
                current = Some((id, frame(id)));
            }
            let (_, (lo, hi, p, state)) = current.unwrap();
            b.overlaps(lo.to_array(), hi.to_array())
                .then(|| (b.lower_sq(p.to_array()), state))
        };
        self.root.nearest_tiles(local, &mut rank, best, &mut visit);
    }

    // Cache the query transform for the current island. Mixed pages have no
    // single world frame, so descend until a whole subtree shares one pose.
    pub(crate) fn visit<T: Copy>(
        &self,
        local: Option<IslandId>,
        mut frame: impl FnMut(IslandId) -> (DVec3, DVec3, T),
        mut visit: impl FnMut(usize, TileKey, &NavTile<V>, T) -> bool,
    ) -> bool {
        let mut current = None;
        let mut overlap = |id, b: Aabb<3>| {
            if current.as_ref().is_none_or(|&(cached, _)| cached != id) {
                current = Some((id, frame(id)));
            }
            let (_, (lo, hi, state)) = current.unwrap();
            b.overlaps(lo.to_array(), hi.to_array()).then_some(state)
        };
        self.root.visit_tiles(0, local, &mut overlap, &mut visit)
    }
}

impl<V: SurfacePoint> TileNode<V> {
    fn min_cost(&self, filter: &NavQueryFilter, unit: f64) -> f64 {
        let minimum = |table| filter.min_area_cost(table).unwrap_or(f64::INFINITY);
        match self {
            Self::Leaf(entries) => entries
                .iter()
                .filter(|(_, t)| t.profile() == filter.profile)
                .map(|(_, t)| {
                    if t.unit_costs {
                        unit
                    } else {
                        minimum(t.cooked_costs())
                    }
                })
                .fold(f64::INFINITY, f64::min),
            Self::Branch(children) => children
                .iter()
                .map(|c| {
                    let s = c.summary.as_ref().expect("indexed tile child");
                    match s.profile {
                        None => c.node.min_cost(filter, unit),
                        Some(p) if p == filter.profile => s.minima.as_deref().map_or(unit, minimum),
                        _ => f64::INFINITY,
                    }
                })
                .fold(f64::INFINITY, f64::min),
        }
    }
    fn nearest_tiles<T: Copy>(
        &self,
        local: Option<IslandId>,
        rank: &mut impl FnMut(IslandId, Aabb<3>) -> Option<(f64, T)>,
        best: &core::cell::Cell<f64>,
        visit: &mut impl FnMut(TileKey, &NavTile<V>, T),
    ) {
        let mut order = [(0., 0usize); super::CAPACITY];
        let mut n = 0;
        for i in 0..self.width() {
            let (first, last, bounds) = match self {
                Self::Branch(children) => {
                    let child = &children[i];
                    let s = child.summary.as_ref().expect("indexed tile child");
                    (child.first.0, s.last, s.bounds)
                }
                Self::Leaf(entries) => {
                    let ((id, _), tile) = &entries[i];
                    (*id, *id, tile.indexed_bounds())
                }
            };
            if local.is_some_and(|id| id < first || id > last) {
                continue;
            }
            let d = if first == last {
                let Some((d, _)) = rank(first, bounds) else {
                    continue;
                };
                d
            } else {
                0.
            };
            if d > best.get() {
                continue;
            }
            order[n] = (d, i);
            n += 1;
        }
        order[..n].sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        for &(d, i) in &order[..n] {
            if d > best.get() {
                break;
            }
            match self {
                Self::Branch(children) => children[i].node.nearest_tiles(local, rank, best, visit),
                Self::Leaf(entries) => {
                    let (key, tile) = &entries[i];
                    if let Some((_, state)) = rank(key.0, tile.indexed_bounds()) {
                        visit(*key, tile, state);
                    }
                }
            }
        }
    }

    fn visit_tiles<T>(
        &self,
        mut rank: usize,
        local: Option<IslandId>,
        overlap: &mut impl FnMut(IslandId, Aabb<3>) -> Option<T>,
        visit: &mut impl FnMut(usize, TileKey, &NavTile<V>, T) -> bool,
    ) -> bool {
        match self {
            Self::Branch(children) => {
                for child in children {
                    let s = child.summary.as_ref().expect("indexed tile child");
                    let first = child.first.0;
                    if local.is_none_or(|id| first <= id && id <= s.last)
                        && (first != s.last || overlap(first, s.bounds).is_some())
                        && !child.node.visit_tiles(rank, local, overlap, visit)
                    {
                        return false;
                    }
                    rank += child.size;
                }
            }
            Self::Leaf(entries) => {
                for (i, (key, tile)) in entries.iter().enumerate() {
                    if local.is_none_or(|id| id == key.0)
                        && let Some(state) = overlap(key.0, tile.indexed_bounds())
                        && !visit(rank + i, *key, tile, state)
                    {
                        return false;
                    }
                }
            }
        }
        true
    }
}

#[cfg(all(test, feature = "2d"))]
mod tests {
    use super::*;
    use crate::cow::CAPACITY;
    use crate::d2::prelude::*;

    #[test]
    fn pruned_descent_checks_one_path_and_keeps_the_original_ordinal() {
        let _guard = DeterministicFpGuard::enter();
        let mut dir = TileDirectory::default();
        for x in 0..2048 {
            let a = DVec2::X * f64::from(x);
            let tile = NavTile2d::new(
                [a, a + DVec2::X, a + DVec2::Y],
                [[0, 1, 2]],
                [NavAreaId::DEFAULT],
                AgentProfile::humanoid_default(),
                WallClearanceConvention::SolidBoundary,
            )
            .unwrap();
            dir.insert((IslandId(0), TileCoord(x, 0)), Arc::new(tile));
        }
        let mut checks = 0;
        let mut hits = 0;
        dir.root.visit_tiles(
            0,
            None,
            &mut |_, b| {
                checks += 1;
                let p = [1876.25, 0., 0.25];
                b.overlaps(p, p).then_some(())
            },
            &mut |rank, key, _, ()| {
                assert_eq!((rank, key.1), (1876, TileCoord(1876, 0)));
                hits += 1;
                true
            },
        );
        assert_eq!(hits, 1);
        // Root children, one internal page and one leaf at fanout 32.
        assert!(checks <= 3 * CAPACITY, "{checks} boxes tested");
        dir.visit(
            Some(IslandId(1)),
            |_| panic!("foreign island"),
            |_, _, _, (): ()| unreachable!(),
        );
    }

    #[test]
    fn cost_summaries_match_profile_and_override_scan_after_page_edits() {
        let _guard = DeterministicFpGuard::enter();
        let mut dir = TileDirectory::default();
        let first = AgentProfile::humanoid_default();
        let second = AgentProfile::new(0.25, 2., 0.5, 1.).unwrap();
        let key = |x| (IslandId(0), TileCoord(x, 0));
        let product = |profile, rate| {
            let mut costs = [1.; AREA_COUNT];
            costs[63] = rate;
            Arc::new(
                NavTile2d::new_with_costs(
                    [DVec2::ZERO, DVec2::X, DVec2::Y],
                    [[0, 1, 2]],
                    [NavAreaId::DEFAULT],
                    costs,
                    profile,
                    WallClearanceConvention::SolidBoundary,
                )
                .unwrap(),
            )
        };
        let unit = product(first, 1.);
        for i in 0..1024 {
            dir.insert(key(i), unit.clone());
        }
        dir.insert(key(121), product(first, 0.25));
        dir.insert(key(677), product(second, 0.125));
        let check = |dir: &TileDirectory<DVec2>| {
            let last = NavAreaId::new(63).unwrap();
            for profile in [first, second] {
                let filter = NavQueryFilter::all(profile);
                for f in [
                    filter,
                    filter.with_area_cost(last, 2.).unwrap(),
                    NavQueryFilter::new(profile, NavAreaMask::single(last)),
                ] {
                    let expected = dir
                        .values()
                        .filter(|t| t.profile() == profile)
                        .filter_map(|t| f.min_area_cost(t.cooked_costs()))
                        .fold(f64::INFINITY, f64::min);
                    assert_eq!(dir.min_cost(&f), expected);
                }
            }
        };
        let old = dir.clone();
        dir.insert(key(121), product(first, 2.));
        for i in 600..720 {
            dir.remove(&key(i));
        }
        check(&dir);
        check(&old);
    }
}
