//! Ordered, persistent directories for snapshot state.
use alloc::{sync::Arc, vec::Vec};
use core::ops::{Bound, Index, RangeBounds};

const CAPACITY: usize = 32;
type Leaf<K, V> = Arc<Vec<(K, V)>>;

/// A sorted directory of nonempty leaves. Cloning shares the directory itself.
/// Splits move the upper half. Removal unlinks empty leaves without copying a neighbor.
#[derive(Debug)]
pub struct PagedCowMap<K, V> {
    pages: Arc<Vec<Leaf<K, V>>>,
    len: usize,
}
impl<K, V> Default for PagedCowMap<K, V> {
    fn default() -> Self {
        Self {
            pages: Arc::default(),
            len: 0,
        }
    }
}
impl<K, V> Clone for PagedCowMap<K, V> {
    fn clone(&self) -> Self {
        Self {
            pages: self.pages.clone(),
            len: self.len,
        }
    }
}
impl<K: PartialEq, V: PartialEq> PartialEq for PagedCowMap<K, V> {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.pages, &other.pages)
            || (self.len == other.len && self.iter().eq(other.iter()))
    }
}
impl<K, V> PagedCowMap<K, V> {
    /// Number of entries.
    pub fn len(&self) -> usize {
        self.len
    }
    /// True for an empty directory.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
    /// Number of nonempty leaves.
    pub fn leaf_count(&self) -> usize {
        self.pages.len()
    }
    /// Count leaves retained by both maps by allocation identity.
    pub fn shared_leaf_count(&self, other: &Self) -> usize {
        self.pages
            .iter()
            .filter(|a| other.pages.iter().any(|b| Arc::ptr_eq(a, b)))
            .count()
    }
    /// Entries in ascending key order.
    pub fn iter(&self) -> impl DoubleEndedIterator<Item = (&K, &V)> {
        self.pages
            .iter()
            .flat_map(|p| p.iter())
            .map(|(k, v)| (k, v))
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
    fn locate(&self, key: &K) -> (usize, Result<usize, usize>) {
        let page = self
            .pages
            .partition_point(|p| p[0].0 <= *key)
            .saturating_sub(1);
        (
            page,
            self.pages
                .get(page)
                .map_or(Err(0), |p| p.binary_search_by(|e| e.0.cmp(key))),
        )
    }
    /// Borrow the value for a key.
    pub fn get(&self, key: &K) -> Option<&V> {
        let (i, j) = self.locate(key);
        let j = j.ok()?;
        Some(&self.pages[i][j].1)
    }
    /// Test membership without detaching pages.
    pub fn contains_key(&self, key: &K) -> bool {
        self.get(key).is_some()
    }
    /// Ascending entries within the supplied bounds.
    pub fn range<R: RangeBounds<K>>(&self, range: R) -> impl Iterator<Item = (&K, &V)> {
        let (page, offset) = match range.start_bound() {
            Bound::Unbounded => (0, 0),
            Bound::Included(k) | Bound::Excluded(k) => {
                let (page, slot) = self.locate(k);
                let offset = match slot {
                    Ok(i) if matches!(range.start_bound(), Bound::Excluded(_)) => i + 1,
                    Ok(i) | Err(i) => i,
                };
                (page, offset)
            }
        };
        self.pages[page..]
            .iter()
            .flat_map(|p| p.iter())
            .skip(offset)
            .take_while(move |(k, _)| match range.end_bound() {
                Bound::Unbounded => true,
                Bound::Included(b) => k <= b,
                Bound::Excluded(b) => k < b,
            })
            .map(|(k, v)| (k, v))
    }
}
impl<K: Ord, V> Index<&K> for PagedCowMap<K, V> {
    type Output = V;
    fn index(&self, key: &K) -> &V {
        self.get(key).expect("missing directory entry")
    }
}
impl<K: Ord + Clone, V: Clone> PagedCowMap<K, V> {
    /// Detach only the leaf containing the requested entry.
    pub fn get_mut(&mut self, key: &K) -> Option<&mut V> {
        let (i, j) = self.locate(key);
        let j = j.ok()?;
        Some(&mut Arc::make_mut(&mut Arc::make_mut(&mut self.pages)[i])[j].1)
    }
    /// Insert or replace a value.
    pub fn insert(&mut self, key: K, value: V) -> Option<V> {
        let (i, j) = self.locate(&key);
        let pages = Arc::make_mut(&mut self.pages);
        if pages.is_empty() {
            pages.push(Arc::default());
        }
        let page = Arc::make_mut(&mut pages[i]);
        match j {
            Ok(j) => return Some(core::mem::replace(&mut page[j].1, value)),
            Err(j) => page.insert(j, (key, value)),
        }
        if page.len() > CAPACITY {
            let right = page.split_off(CAPACITY / 2);
            pages.insert(i + 1, Arc::new(right));
        }
        self.len += 1;
        None
    }
    /// Remove an entry, preserving all other leaves.
    pub fn remove(&mut self, key: &K) -> Option<V> {
        let (i, j) = self.locate(key);
        let j = j.ok()?;
        let pages = Arc::make_mut(&mut self.pages);
        let page = Arc::make_mut(&mut pages[i]);
        let (_, value) = page.remove(j);
        if page.is_empty() {
            pages.remove(i);
        }
        self.len -= 1;
        Some(value)
    }
}
