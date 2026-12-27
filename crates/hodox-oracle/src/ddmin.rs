//! Deterministic delta debugging for ordered inputs and replay traces.

/// Reduce a reproducible failure to a 1-minimal subsequence, preserving order.
/// Returns an empty vector for both a passing input and an empty trigger.
/// Use [`ddmin_checked`] to distinguish the two.
pub fn ddmin<T: Clone>(items: &[T], fails: impl FnMut(&[T]) -> bool) -> Vec<T> {
    if items.is_empty() {
        return Vec::new();
    }
    ddmin_checked(items, fails).unwrap_or_default()
}

/// Return `None` if the original input passes. For a deterministic predicate,
/// the returned sequence fails and deleting any one item makes it pass.
/// This does not promise the shortest of multiple possible triggers.
pub fn ddmin_checked<T: Clone>(items: &[T], mut fails: impl FnMut(&[T]) -> bool) -> Option<Vec<T>> {
    if !fails(items) {
        return None;
    }
    if items.is_empty() || fails(&[]) {
        return Some(Vec::new());
    }
    let mut current = items.to_vec();
    let mut n = 2;
    'reduce: while current.len() > 1 {
        let len = current.len();
        // Give the first `len % n` chunks one extra item. Every partition
        // is nonempty and smaller than the current failing sequence.
        let boundary = |i: usize| i * (len / n) + i.min(len % n);
        let parts = (0..n).map(|i| boundary(i)..boundary(i + 1));
        for range in parts.clone() {
            let part = &current[range];
            if fails(part) {
                current = part.to_vec();
                n = 2;
                continue 'reduce;
            }
        }
        // At n = 2 both complements have already been tested.
        if n > 2 {
            let mut rest = Vec::with_capacity(len);
            for range in parts {
                rest.clear();
                rest.extend_from_slice(&current[..range.start]);
                rest.extend_from_slice(&current[range.end..]);
                if fails(&rest) {
                    current = rest;
                    n -= 1;
                    continue 'reduce;
                }
            }
        }
        if n == len {
            // All single deletions passed.
            break;
        }
        n = n.saturating_mul(2).min(len);
    }
    Some(current)
}

/// Minimize the indices of a trace so the predicate can borrow its payloads.
/// Rebuild the same initial state on each replay, including the empty replay.
pub fn ddmin_indices(len: usize, fails: impl FnMut(&[usize]) -> bool) -> Option<Vec<usize>> {
    ddmin_checked(&(0..len).collect::<Vec<_>>(), fails)
}
