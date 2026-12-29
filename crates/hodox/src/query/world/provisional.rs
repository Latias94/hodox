//! A streaming gate retains both complete roots. Ordinary readers stay on the
//! committed side. Safety edits advance both roots before either can be exposed.
use super::*;
use crate::cow::DiffItem;
use alloc::collections::BTreeSet;

/// Authority for exactly one provisional decision on this branch.
#[derive(Clone, Debug)]
pub struct ProvisionalToken(Arc<()>);
impl ProvisionalToken {
    pub(super) fn fresh() -> Self {
        Self(Arc::new(()))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Candidate<V> {
    pub prior: Arc<NavSnapshot<V>>,
    pub after: Arc<NavSnapshot<V>>,
}

impl<V: SurfacePoint> NavWorld<V> {
    fn branch(&self, root: Arc<NavSnapshot<V>>) -> Self {
        Self {
            root,
            authority: self.authority.clone(),
            decision: None,
        }
    }
    fn install_candidate(&mut self, candidate: Candidate<V>) {
        let mut visible = candidate.prior.as_ref().clone();
        visible.provisional = Some(Arc::new(candidate));
        self.root = Arc::new(visible);
        self.authority = Arc::new(());
    }
    /// Validate a candidate without changing the committed query view. One gate
    /// may be open at a time. Independent obstacle transactions remain available.
    pub fn publish_provisional(
        &mut self,
        tx: NavTransaction<V>,
    ) -> Result<ProvisionalToken, TransactionError> {
        if self.root.provisional.is_some() {
            return Err(TransactionError::ProvisionalConflict);
        }
        let mut branch = self.branch(self.capture());
        branch.commit(tx)?;
        self.install_candidate(Candidate {
            prior: self.capture(),
            after: branch.root,
        });
        let token = ProvisionalToken::fresh();
        self.decision = Some(token.clone());
        Ok(token)
    }
    /// Acquire the current decision authority, including after a restore.
    pub fn provisional_token(&self) -> Option<ProvisionalToken> {
        self.decision.clone()
    }
    fn candidate(&self, token: &ProvisionalToken) -> Result<&Candidate<V>, TransactionError> {
        if !self
            .decision
            .as_ref()
            .is_some_and(|t| Arc::ptr_eq(&token.0, &t.0))
        {
            return Err(TransactionError::StaleToken);
        }
        self.root
            .provisional
            .as_deref()
            .ok_or(TransactionError::StaleToken)
    }
    /// Inspect the candidate explicitly, without exposing it to regular readers.
    pub fn provisional_view(&self) -> Option<NavView<V>> {
        Some(NavView {
            root: self.root.provisional.as_ref()?.after.clone(),
        })
    }
    /// Atomically publish the validated candidate and emit its current graph diff.
    pub fn finalize_provisional(
        &mut self,
        token: &ProvisionalToken,
    ) -> Result<NavPublication, TransactionError> {
        let gate = self.candidate(token)?;
        let result = NavSnapshot::diff(&gate.prior, &gate.after);
        self.root = gate.after.clone();
        self.decision = None;
        self.authority = Arc::new(());
        Ok(result)
    }
    /// Discard only the candidate. The prior root includes independent safety commits.
    pub fn cancel_provisional(&mut self, token: &ProvisionalToken) -> Result<(), TransactionError> {
        self.root = self.candidate(token)?.prior.clone();
        self.decision = None;
        self.authority = Arc::new(());
        Ok(())
    }
    pub(super) fn commit_safety(
        &mut self,
        tick: u64,
        edits: BTreeMap<ObstacleId, Option<DynamicObstacle<V>>>,
    ) -> Result<NavPublication, TransactionError> {
        let gate = self.root.provisional.as_ref().unwrap();
        let survives = |island| {
            island == IslandId(0)
                || gate.prior.islands.get(&island).is_some_and(|a| {
                    gate.after
                        .islands
                        .get(&island)
                        .is_some_and(|b| a.incarnation == b.incarnation)
                })
        };
        let apply = |root: &Arc<NavSnapshot<V>>, candidate: bool| {
            let mut branch = self.branch(root.clone());
            let mut tx = branch.begin_transaction_at(tick);
            for (&id, edit) in &edits {
                match edit {
                    Some(o) if !candidate || survives(o.island) => {
                        tx.upsert_obstacle(id, o.clone())
                    }
                    // A move to a retired occupant still vacates a surviving source.
                    _ if !candidate
                        || gate.prior.obstacles.get(&id).is_some_and(|old| {
                            survives(old.island)
                                && root
                                    .obstacles
                                    .get(&id)
                                    .is_some_and(|o| o.island == old.island)
                        }) =>
                    {
                        tx.remove_obstacle(id)
                    }
                    _ => {}
                }
            }
            let result = branch.commit(tx)?;
            Ok::<_, TransactionError>((branch.root, result))
        };
        let (prior, result) = apply(&gate.prior, false)?;
        let (after, _) = apply(&gate.after, true)?;
        if !Arc::ptr_eq(&gate.prior, &prior) || !Arc::ptr_eq(&gate.after, &after) {
            let topology = if gate.after.topology != gate.prior.topology
                || after.topology != gate.after.topology && prior.topology == gate.prior.topology
            {
                TopologyRevision(transaction::advance(prior.topology.0)?)
            } else {
                prior.topology
            };
            let mut after = after;
            let candidate = Arc::make_mut(&mut after);
            candidate.topology = topology;
            candidate.next_group = candidate.next_group.max(prior.next_group);
            self.install_candidate(Candidate { prior, after });
        }
        Ok(result)
    }
}

fn changed_keys<K: Ord + Copy, T: PartialEq>(
    before: &PagedCowMap<K, T>,
    after: &PagedCowMap<K, T>,
    mut visit: impl FnMut(K),
) {
    before.diff(after, |item| {
        let (DiffItem::Added(k, _) | DiffItem::Removed(k, _) | DiffItem::Updated(k, _, _)) = item;
        visit(*k);
    });
}
impl<V: SurfacePoint> NavSnapshot<V> {
    /// Compare two retained roots in publication order, including policy-only changes.
    pub fn diff(before: &Self, after: &Self) -> NavPublication {
        let (a, b) = (before, after);
        let mut tiles = BTreeSet::new();
        b.policy_diff(a, &mut tiles);
        changed_keys(&a.mounted, &b.mounted, |key| {
            tiles.insert(key);
        });
        changed_keys(&a.masks, &b.masks, |key| {
            tiles.insert(key);
        });
        changed_keys(&a.dirty, &b.dirty, |key| {
            if a.dirty.get(&key).map(|w| w.group) != b.dirty.get(&key).map(|w| w.group) {
                tiles.insert(key);
            }
        });
        let mut include_seam = |id: SeamKey| {
            for binding in [a.seams.get(&id), b.seams.get(&id)].into_iter().flatten() {
                tiles.extend([(id.0, binding.tile_a), (id.0, binding.tile_b)]);
            }
        };
        changed_keys(&a.seams, &b.seams, &mut include_seam);
        changed_keys(&a.openings, &b.openings, include_seam);
        changed_keys(&a.borders, &b.borders, |key| {
            tiles.insert(key.0);
        });
        let mut moved = Vec::new();
        a.islands.diff(&b.islands, |change| {
            if let DiffItem::Updated(&id, prior, next) = change {
                if prior.incarnation == next.incarnation {
                    moved.push(id);
                } else {
                    // Identical packages can still belong to a new island occupant.
                    let first = (id, TileCoord(i32::MIN, i32::MIN));
                    let last = (id, TileCoord(i32::MAX, i32::MAX));
                    tiles.extend(b.mounted.range(first..=last).map(|(&key, _)| key));
                }
            }
        });
        let mut policies = Vec::new();
        let mut links = BTreeSet::new();
        changed_keys(&a.links, &b.links, |id| {
            let policy = |root: &Self| {
                root.links
                    .get(&id)
                    .copied()
                    .unwrap_or(OffMeshLinkPolicy::Closed)
            };
            if policy(a) != policy(b) {
                policies.push((id, policy(b)));
            }
            links.insert(id);
        });
        changed_keys(&a.resolved, &b.resolved, |id| {
            links.insert(id);
        });
        for &id in &links {
            b.link_dependencies(a, id, &mut tiles);
        }
        let portals = b.graph.diff(&a.graph);
        PortalDelta::include_endpoints(&portals, &mut tiles);
        NavPublication {
            changes: NavChangeSet {
                topology: b.topology,
                pose: b.pose,
                admission: b.admission,
                moved,
                links: links.into_iter().collect(),
                tile_keys: tiles.into_iter().collect(),
            },
            delta: PortalDelta {
                link_policies: policies,
                portals,
            },
        }
    }
}
