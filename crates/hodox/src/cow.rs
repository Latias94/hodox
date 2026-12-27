//! Persistent B+ tree. A snapshot shares the root and a write detaches one path.
use alloc::{sync::Arc, vec, vec::Vec};
use core::ops::{Bound, Index, RangeBounds};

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
    node: Arc<Node<K, V>>,
}
impl<K: Clone, V> Child<K, V> {
    fn new(node: Arc<Node<K, V>>) -> Self {
        Self {
            first: node.first().clone(),
            size: node.size(),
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
    fn insert(&mut self, key: K, value: V) -> Option<V> {
        match self {
            Self::Leaf(v) => match v.binary_search_by(|e| e.0.cmp(&key)) {
                Ok(i) => return Some(core::mem::replace(&mut v[i].1, value)),
                Err(i) => v.insert(i, (key, value)),
            },
            Self::Branch(v) => {
                let i = Self::index(v, &key);
                let node = Arc::make_mut(&mut v[i].node);
                if let Some(previous) = node.insert(key, value) {
                    return Some(previous);
                }
                if node.width() > CAPACITY {
                    let right = Child::new(Arc::new(node.split()));
                    v.insert(i + 1, right);
                }
                v[i] = Child::new(v[i].node.clone());
            }
        }
        None
    }
    fn remove(&mut self, key: &K) -> V {
        match self {
            Self::Leaf(v) => {
                let i = v.binary_search_by(|e| e.0.cmp(key)).unwrap();
                v.remove(i).1
            }
            Self::Branch(v) => {
                let i = Self::index(v, key);
                let value = Arc::make_mut(&mut v[i].node).remove(key);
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
                        let right = Child::new(Arc::new(node.split()));
                        v.insert(left + 1, right);
                    }
                    v[left] = Child::new(v[left].node.clone());
                } else {
                    v[i] = Child::new(v[i].node.clone());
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
        // Only this diagnostic compares allocation identities. Logical
        // iteration and ordering never depend on addresses or the tree shape.
        let mut pages = alloc::collections::BTreeSet::new();
        self.root.leaves(&mut |leaf| {
            pages.insert(core::ptr::from_ref(leaf));
            0
        });
        other
            .root
            .leaves(&mut |leaf| usize::from(pages.contains(&core::ptr::from_ref(leaf))))
    }
    // Cache the current leaf so sequential iteration needs no heap stack.
    fn entries(&self, range: core::ops::Range<usize>) -> impl DoubleEndedIterator<Item = (&K, &V)> {
        let mut start = 0;
        let mut page = &[][..];
        range.map(move |rank| {
            if rank < start || rank - start >= page.len() {
                let (leaf, i) = self.root.leaf(rank);
                page = leaf;
                start = rank - i;
            }
            let (k, v) = &page[rank - start];
            (k, v)
        })
    }
    /// Entries in ascending key order.
    pub fn iter(&self) -> impl DoubleEndedIterator<Item = (&K, &V)> {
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
        let (v, _, i) = self.root.locate(key);
        Some(&v[i.ok()?].1)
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
        let root = Arc::make_mut(&mut self.root);
        let old = root.insert(key, value);
        if old.is_none() {
            self.len += 1;
        }
        if root.width() > CAPACITY {
            let right = Child::new(Arc::new(root.split()));
            let left = Child::new(self.root.clone());
            self.root = Arc::new(Node::Branch(vec![left, right]));
        }
        old
    }
    /// Remove an entry and rebalance underfilled nodes.
    pub fn remove(&mut self, key: &K) -> Option<V> {
        self.get(key)?;
        let value = Arc::make_mut(&mut self.root).remove(key);
        if let Node::Branch(v) = &*self.root
            && v.len() == 1
        {
            self.root = v[0].node.clone();
        }
        self.len -= 1;
        Some(value)
    }
}
