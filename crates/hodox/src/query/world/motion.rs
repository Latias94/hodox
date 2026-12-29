//! Island lifecycle is validated before any tile or anchor is resolved.
use super::*;
use alloc::collections::BTreeSet;
use transaction::advance;

#[derive(Debug, Default)]
pub(super) struct Motion<V> {
    pub mounts: BTreeMap<IslandId, IslandPose<V>>,
    pub removals: BTreeSet<IslandId>,
    pub poses: BTreeMap<IslandId, IslandPose<V>>,
}
impl<V> NavTransaction<V> {
    /// Install a new occupant. An explicit removal in the same transaction retires the old one first.
    pub fn mount_island(&mut self, id: IslandId, pose: IslandPose<V>) {
        self.motion.mounts.insert(id, pose);
    }
    /// Retire this occupant and its products and anchored links.
    pub fn unmount_island(&mut self, id: IslandId) {
        self.motion.removals.insert(id);
    }
    /// Move a mounted island without changing its local products.
    pub fn set_island_pose(&mut self, id: IslandId, pose: IslandPose<V>) {
        self.motion.poses.insert(id, pose);
    }
}
impl<V: SurfacePoint> NavWorld<V> {
    /// Commit one pose edit through the same validation path as a batch.
    pub fn set_island_pose(
        &mut self,
        id: IslandId,
        pose: IslandPose<V>,
    ) -> Result<NavPublication, TransactionError> {
        let mut tx = self.begin_transaction();
        tx.set_island_pose(id, pose);
        self.commit(tx)
    }
}
impl<V: SurfacePoint> Motion<V> {
    pub fn is_empty(&self) -> bool {
        self.mounts.is_empty() && self.removals.is_empty() && self.poses.is_empty()
    }
    pub fn apply(
        &self,
        next: &mut NavSnapshot<V>,
        tiles: &mut BTreeSet<TileKey>,
    ) -> Result<Vec<IslandId>, TransactionError> {
        let pose = |p: IslandPose<V>| {
            IslandPose::new(p.translation, p.yaw_rad).ok_or(TransactionError::InvalidPose)
        };
        for &id in &self.removals {
            if id.0 == 0 {
                return Err(TransactionError::InvalidIsland);
            }
            let old = next
                .islands
                .remove(&id)
                .ok_or(TransactionError::InvalidIsland)?;
            next.retired.insert(id, old.incarnation);
            for (&key, o) in next.obstacles.clone().iter() {
                if o.island == id {
                    next.obstacles.remove(&key);
                }
            }
            let first = (id, TileCoord(i32::MIN, i32::MIN));
            let last = (id, TileCoord(i32::MAX, i32::MAX));
            for (&key, _) in next.tiles.clone().range(first..=last) {
                next.tiles.remove(&key);
                next.mounted.remove(&key);
                tiles.insert(key);
            }
        }
        for (&id, &initial) in &self.mounts {
            if next.islands.contains_key(&id) {
                return Err(TransactionError::InvalidIsland);
            }
            let incarnation =
                IslandIncarnation(advance(next.retired.remove(&id).unwrap_or_default().0)?);
            next.islands.insert(
                id,
                IslandRecord {
                    incarnation,
                    pose: pose(initial)?,
                    pose_revision: PoseRevision(0),
                },
            );
        }
        let mut moved = Vec::new();
        for (&id, &input) in &self.poses {
            let value = pose(input)?;
            let current = next
                .islands
                .get(&id)
                .ok_or(TransactionError::InvalidIsland)?;
            if current.pose == value {
                continue;
            }
            if id.0 == 0 {
                return Err(TransactionError::InvalidIsland);
            }
            let rec = next.islands.get_mut(&id).unwrap();
            rec.pose = value;
            rec.pose_revision = PoseRevision(advance(rec.pose_revision.0)?);
            moved.push(id);
        }
        if !moved.is_empty() {
            next.pose = PoseRevision(advance(next.pose.0)?);
        }
        Ok(moved)
    }
}
