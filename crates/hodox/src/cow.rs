//! Persistent B+ tree. A snapshot shares the root and a write detaches one path.
//!
//! Use [`PagedCowMap::shared_leaf_count`] to measure sharing across retained
//! roots. [`PagedCowMap::diff`] visits logical differences. Page addresses and
//! allocation counts have no place in a simulation digest.
use alloc::{sync::Arc, vec, vec::Vec};
use core::ops::{Bound, Index, Range, RangeBounds};

#[cfg(any(feature = "2d", feature = "3d"))]
mod tiles;
#[cfg(any(feature = "2d", feature = "3d"))]
use tiles::Summary;
#[cfg(any(feature = "2d", feature = "3d"))]
pub(crate) use tiles::TileDirectory;
#[cfg(not(any(feature = "2d", feature = "3d")))]
type Summary = ();

type Summarize<K, V> = fn(&Node<K, V>) -> Option<Arc<Summary>>;

const CAPACITY: usize = 32;
const MIN: usize = CAPACITY / 2;

#[derive(Debug, Clone)]
enum Node<K, V> {
    Leaf(Vec<(K, V)>),
    Branch(Vec<Child<K, V>>),
}
#[derive(Debug, Clone)]
struct Child<K, V> {
    first: K,
    size: usize,
    summary: Option<Arc<Summary>>,
    node: Arc<Node<K, V>>,
}
impl<K: Clone, V> Child<K, V> {
    fn new(node: Arc<Node<K, V>>, summarize: Summarize<K, V>) -> Self {
        Self {
            first: node.first().clone(),
            size: node.size(),
            summary: summarize(&node),
            node,
        }
    }
}
impl<K, V> Node<K, V> {
    fn first(&self) -> &K {
        match self {
            Self::Leaf(v) => &v[0].0,
            Self::Branch(v) => &v[0].first,
        }
    }
    fn width(&self) -> usize {
        match self {
            Self::Leaf(v) => v.len(),
            Self::Branch(v) => v.len(),
        }
    }
    fn size(&self) -> usize {
        match self {
            Self::Leaf(v) => v.len(),
            Self::Branch(v) => v.iter().map(|c| c.size).sum(),
        }
    }
    fn split(&mut self) -> Self {
        let mid = self.width() / 2;
        match self {
            Self::Leaf(v) => Self::Leaf(v.split_off(mid)),
            Self::Branch(v) => Self::Branch(v.split_off(mid)),
        }
    }
    fn leaves(&self, count: &mut impl FnMut(&Self) -> usize) -> usize {
        match self {
            Self::Leaf(v) => {
                if v.is_empty() {
                    0
                } else {
                    count(self)
                }
            }
            Self::Branch(v) => v.iter().map(|c| c.node.leaves(count)).sum(),
        }
    }
    fn leaf(&self, mut rank: usize) -> (&[(K, V)], usize) {
        match self {
            Self::Leaf(v) => (v, rank),
            Self::Branch(v) => {
                for child in v {
                    if rank < child.size {
                        return child.node.leaf(rank);
                    }
                    rank -= child.size;
                }
                unreachable!("rank within subtree")
            }
        }
    }
}
impl<K: Ord, V> Node<K, V> {
    fn index(v: &[Child<K, V>], key: &K) -> usize {
        v.partition_point(|c| c.first <= *key).saturating_sub(1)
    }
    fn lookup(&self, key: &K) -> (&Self, usize) {
        match self {
            Self::Leaf(_) => (self, 0),
            Self::Branch(v) => {
                let i = Self::index(v, key);
                let (leaf, offset) = v[i].node.lookup(key);
                (leaf, offset + v[..i].iter().map(|c| c.size).sum::<usize>())
            }
        }
    }
    fn locate(&self, key: &K) -> (&[(K, V)], usize, Result<usize, usize>) {
        let (Self::Leaf(v), offset) = self.lookup(key) else {
            unreachable!()
        };
        (v, offset, v.binary_search_by(|e| e.0.cmp(key)))
    }
}
impl<K: Ord + Clone, V: Clone> Node<K, V> {
    fn get_mut(&mut self, key: &K) -> Option<&mut V> {
        match self {
            Self::Leaf(v) => {
                let i = v.binary_search_by(|e| e.0.cmp(key)).ok()?;
                Some(&mut v[i].1)
            }
            Self::Branch(v) => {
                let i = Self::index(v, key);
                Arc::make_mut(&mut v[i].node).get_mut(key)
            }
        }
    }
    fn insert(&mut self, key: K, value: V, summarize: Summarize<K, V>) -> Option<V> {
        match self {
            Self::Leaf(v) => match v.binary_search_by(|e| e.0.cmp(&key)) {
                Ok(i) => return Some(core::mem::replace(&mut v[i].1, value)),
                Err(i) => v.insert(i, (key, value)),
            },
            Self::Branch(v) => {
                let i = Self::index(v, &key);
                let node = Arc::make_mut(&mut v[i].node);
                if let Some(previous) = node.insert(key, value, summarize) {
                    // Replacement can change bounds without changing the rank.
                    if v[i].summary.is_some() {
                        v[i].summary = summarize(&v[i].node);
                    }
                    return Some(previous);
                }
                if node.width() > CAPACITY {
                    let right = Child::new(Arc::new(node.split()), summarize);
                    v.insert(i + 1, right);
                }
                v[i] = Child::new(v[i].node.clone(), summarize);
            }
        }
        None
    }
    fn remove(&mut self, key: &K, summarize: Summarize<K, V>) -> V {
        match self {
            Self::Leaf(v) => {
                let i = v.binary_search_by(|e| e.0.cmp(key)).unwrap();
                v.remove(i).1
            }
            Self::Branch(v) => {
                let i = Self::index(v, key);
                let value = Arc::make_mut(&mut v[i].node).remove(key, summarize);
                if v[i].node.width() < MIN {
                    // Merge equal-height siblings, redistributing if one page is too small.
                    let left = i.saturating_sub(1);
                    let right = Arc::unwrap_or_clone(v.remove(left + 1).node);
                    let node = Arc::make_mut(&mut v[left].node);
                    match (&mut *node, right) {
                        (Self::Leaf(a), Self::Leaf(b)) => a.extend(b),
                        (Self::Branch(a), Self::Branch(b)) => a.extend(b),
                        _ => unreachable!("balanced tree"),
                    }
                    if node.width() > CAPACITY {
                        let right = Child::new(Arc::new(node.split()), summarize);
                        v.insert(left + 1, right);
                    }
                    v[left] = Child::new(v[left].node.clone(), summarize);
                } else {
                    v[i] = Child::new(v[i].node.clone(), summarize);
                }
                value
            }
        }
    }
}

/// Ordered directory with bounded fanout at every level.
#[derive(Debug)]
pub struct PagedCowMap<K, V> {
    root: Arc<Node<K, V>>,
    len: usize,
}
impl<K, V> Default for PagedCowMap<K, V> {
    fn default() -> Self {
        Self {
            root: Arc::new(Node::Leaf(Vec::new())),
            len: 0,
        }
    }
}
impl<K, V> Clone for PagedCowMap<K, V> {
    fn clone(&self) -> Self {
        Self {
            root: self.root.clone(),
            len: self.len,
        }
    }
}
impl<K: PartialEq, V: PartialEq> PartialEq for PagedCowMap<K, V> {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.root, &other.root)
            || (self.len == other.len && self.iter().eq(other.iter()))
    }
}
impl<K: Eq, V: Eq> Eq for PagedCowMap<K, V> {}

/// Ordered entries with a cached leaf and no heap-allocated traversal stack.
#[derive(Debug, Clone)]
pub struct Iter<'a, K, V> {
    root: &'a Node<K, V>,
    ranks: Range<usize>,
    start: usize,
    page: &'a [(K, V)],
}
impl<'a, K, V> Iter<'a, K, V> {
    fn at(&mut self, rank: usize) -> (&'a K, &'a V) {
        if rank < self.start || rank - self.start >= self.page.len() {
            let (leaf, i) = self.root.leaf(rank);
            self.page = leaf;
            self.start = rank - i;
        }
        let (k, v) = &self.page[rank - self.start];
        (k, v)
    }
}
impl<'a, K, V> Iterator for Iter<'a, K, V> {
    type Item = (&'a K, &'a V);
    fn next(&mut self) -> Option<Self::Item> {
        let rank = self.ranks.next()?;
        Some(self.at(rank))
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        self.ranks.size_hint()
    }
}
impl<K, V> DoubleEndedIterator for Iter<'_, K, V> {
    fn next_back(&mut self) -> Option<Self::Item> {
        let rank = self.ranks.next_back()?;
        Some(self.at(rank))
    }
}
impl<K, V> ExactSizeIterator for Iter<'_, K, V> {}
impl<K, V> core::iter::FusedIterator for Iter<'_, K, V> {}

impl<K, V> PagedCowMap<K, V> {
    /// Number of entries.
    pub fn len(&self) -> usize {
        self.len
    }
    /// Whether there are no entries.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    /// Number of nonempty leaves.
    pub fn leaf_count(&self) -> usize {
        self.root.leaves(&mut |_| 1)
    }
    /// Count leaves retained by both maps by allocation identity.
    pub fn shared_leaf_count(&self, other: &Self) -> usize {
        if Arc::ptr_eq(&self.root, &other.root) {
            return self.leaf_count();
        }
        let mut pages = alloc::collections::BTreeSet::new();
        self.root.leaves(&mut |leaf| {
            pages.insert(core::ptr::from_ref(leaf));
            0
        });
        other
            .root
            .leaves(&mut |leaf| usize::from(pages.contains(&core::ptr::from_ref(leaf))))
    }
    fn entries(&self, ranks: Range<usize>) -> Iter<'_, K, V> {
        Iter {
            root: &self.root,
            ranks,
            start: 0,
            page: &[],
        }
    }
    /// Entries in ascending key order.
    pub fn iter(&self) -> Iter<'_, K, V> {
        self.entries(0..self.len)
    }
    /// Keys in ascending order.
    pub fn keys(&self) -> impl DoubleEndedIterator<Item = &K> {
        self.iter().map(|(k, _)| k)
    }
    /// Values in ascending key order.
    pub fn values(&self) -> impl DoubleEndedIterator<Item = &V> {
        self.iter().map(|(_, v)| v)
    }
}
impl<K: Ord, V> PagedCowMap<K, V> {
    /// Borrow the value for a key.
    pub fn get(&self, key: &K) -> Option<&V> {
        // A point lookup needs no global rank or sibling subtree sizes.
        let mut node = self.root.as_ref();
        loop {
            match node {
                Node::Leaf(v) => return Some(&v[v.binary_search_by(|e| e.0.cmp(key)).ok()?].1),
                Node::Branch(children) => node = &children[Node::index(children, key)].node,
            }
        }
    }
    /// Test membership without detaching pages.
    pub fn contains_key(&self, key: &K) -> bool {
        self.get(key).is_some()
    }
    /// Ascending entries within the supplied bounds.
    pub fn range<R: RangeBounds<K>>(&self, range: R) -> impl Iterator<Item = (&K, &V)> {
        let bound = |b: Bound<&K>, end: bool| {
            let key = match b {
                Bound::Unbounded => return if end { self.len } else { 0 },
                Bound::Included(k) | Bound::Excluded(k) => k,
            };
            let (_, offset, i) = self.root.locate(key);
            offset
                + match i {
                    Ok(i) => i + usize::from(end == matches!(b, Bound::Included(_))),
                    Err(i) => i,
                }
        };
        self.entries(bound(range.start_bound(), false)..bound(range.end_bound(), true))
    }
}
impl<K: Ord, V> Index<&K> for PagedCowMap<K, V> {
    type Output = V;
    fn index(&self, key: &K) -> &V {
        self.get(key).expect("missing directory entry")
    }
}
impl<K: Ord + Clone, V: Clone> PagedCowMap<K, V> {
    /// Detach the path to the requested entry.
    pub fn get_mut(&mut self, key: &K) -> Option<&mut V> {
        self.get(key)?;
        Arc::make_mut(&mut self.root).get_mut(key)
    }
    /// Insert or replace a value.
    pub fn insert(&mut self, key: K, value: V) -> Option<V> {
        self.insert_with(key, value, |_| None)
    }
    fn insert_with(&mut self, key: K, value: V, summarize: Summarize<K, V>) -> Option<V> {
        let root = Arc::make_mut(&mut self.root);
        let old = root.insert(key, value, summarize);
        if old.is_none() {
            self.len += 1;
        }
        if root.width() > CAPACITY {
            let right = Child::new(Arc::new(root.split()), summarize);
            let left = Child::new(self.root.clone(), summarize);
            self.root = Arc::new(Node::Branch(vec![left, right]));
        }
        old
    }
    /// Remove an entry and rebalance underfilled nodes.
    pub fn remove(&mut self, key: &K) -> Option<V> {
        self.remove_with(key, |_| None)
    }
    fn remove_with(&mut self, key: &K, summarize: Summarize<K, V>) -> Option<V> {
        self.get(key)?;
        let value = Arc::make_mut(&mut self.root).remove(key, summarize);
        if let Node::Branch(v) = &*self.root
            && v.len() == 1
        {
            self.root = v[0].node.clone();
        }
        self.len -= 1;
        Some(value)
    }
}

/// One changed entry, with old values preceding new ones.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiffItem<K, V> {
    /// Newly inserted key and value.
    Added(K, V),
    /// Existing key with different values.
    Updated(K, V, V),
    /// Deleted key and value.
    Removed(K, V),
}

pub(crate) fn diff_sorted<'a, K: Ord + 'a, V: PartialEq + 'a>(
    before: impl Iterator<Item = (&'a K, &'a V)>,
    after: impl Iterator<Item = (&'a K, &'a V)>,
    mut visit: impl FnMut(DiffItem<&'a K, &'a V>),
) {
    let mut after = after.peekable();
    for (k, old) in before {
        while let Some((key, value)) = after.next_if(|(key, _)| *key < k) {
            visit(DiffItem::Added(key, value));
        }
        match after.next_if(|(key, _)| *key == k) {
            None => visit(DiffItem::Removed(k, old)),
            Some((_, new)) if old != new => visit(DiffItem::Updated(k, old, new)),
            _ => {}
        }
    }
    for (k, v) in after {
        visit(DiffItem::Added(k, v));
    }
}

impl<K: Ord, V: PartialEq> PagedCowMap<K, V> {
    /// Visit changes from this map to `other` in key order, skipping shared pages.
    pub fn diff<'a>(&'a self, other: &'a Self, mut visit: impl FnMut(DiffItem<&'a K, &'a V>)) {
        diff_range(&self.root, &other.root, None, None, &mut visit);
    }
}

// Split the larger subtree's key range. Page boundaries and even tree heights
// can diverge after a split or merge. A shared child always fits in its parent
// on the other side, so it stays intact until both cursors reach it.
fn diff_range<'a, K: Ord, V: PartialEq>(
    a: &'a Arc<Node<K, V>>,
    b: &'a Arc<Node<K, V>>,
    lo: Option<&'a K>,
    hi: Option<&'a K>,
    visit: &mut impl FnMut(DiffItem<&'a K, &'a V>),
) {
    if Arc::ptr_eq(a, b) {
        return;
    }
    let (children, left) = match (&**a, &**b) {
        (Node::Leaf(x), Node::Leaf(y)) => {
            let entries = |v: &'a [(K, V)]| {
                let start = lo.map_or(0, |k| v.partition_point(|e| &e.0 < k));
                let end = hi.map_or(v.len(), |k| v.partition_point(|e| &e.0 < k));
                v[start..end].iter().map(|(k, v)| (k, v))
            };
            return diff_sorted(entries(x), entries(y), visit);
        }
        (Node::Branch(_), Node::Branch(y)) if a.size() < b.size() => (y, false),
        (Node::Branch(x), _) => (x, true),
        (_, Node::Branch(y)) => (y, false),
    };
    let first = lo.map_or(0, |k| Node::index(children, k));
    let end = hi.map_or(children.len(), |k| {
        children.partition_point(|c| &c.first < k).max(1)
    });
    for i in first..end {
        let start = if i == first {
            lo
        } else {
            Some(&children[i].first)
        };
        let stop = if i + 1 == end {
            hi
        } else {
            Some(&children[i + 1].first)
        };
        let child = &children[i].node;
        let (x, y) = if left { (child, b) } else { (a, child) };
        diff_range(x, y, start, stop, visit);
    }
}

#[cfg(test)]
mod tests {
    use super::{DiffItem::*, *};
    use alloc::collections::BTreeSet;
    use core::cell::Cell;

    #[test]
    fn diff_compares_only_detached_leaves() {
        #[derive(Clone)]
        struct Counted<'a>(usize, &'a Cell<usize>);
        impl PartialEq for Counted<'_> {
            fn eq(&self, other: &Self) -> bool {
                self.1.set(self.1.get() + 1);
                self.0 == other.0
            }
        }
        let comparisons = Cell::new(0);
        let mut map = PagedCowMap::default();
        for key in 0..2048 {
            map.insert(key, Counted(key, &comparisons));
        }
        let old = map.clone();
        old.diff(&map, |_| panic!("identical root"));
        assert_eq!(comparisons.get(), 0);
        map.get_mut(&512).unwrap().0 = 7;
        let mut changes = 0;
        old.diff(&map, |item| {
            assert!(matches!(item, Updated(&512, a, b) if (a.0, b.0) == (512, 7)));
            changes += 1;
        });
        assert_eq!(changes, 1);
        assert!(comparisons.get() <= CAPACITY);
    }

    #[test]
    fn diff_follows_keys_across_splits_merges_and_root_collapse() {
        let mut map = PagedCowMap::default();
        let mut prior = map.clone();
        for i in 0..4096 {
            let key = i * 793 % 2048;
            if i < 2048 {
                map.insert(key, key);
            } else {
                map.remove(&key);
            }
            if i % 127 == 0 || map.is_empty() {
                if let Some(value) = map.get_mut(&1024) {
                    *value += 1;
                }
                for (a, b) in [(&prior, &map), (&map, &prior)] {
                    let keys: BTreeSet<_> = a.keys().chain(b.keys()).collect();
                    let expected = keys.into_iter().filter_map(|k| match (a.get(k), b.get(k)) {
                        (None, Some(y)) => Some(Added(k, y)),
                        (Some(x), None) => Some(Removed(k, x)),
                        (Some(x), Some(y)) if x != y => Some(Updated(k, x, y)),
                        _ => None,
                    });
                    let mut changes = Vec::new();
                    a.diff(b, |item| changes.push(item));
                    assert!(expected.eq(changes));
                }
                prior = map.clone();
            }
        }
    }
}
