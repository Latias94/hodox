//! A streaming gate retains both complete roots. Ordinary readers stay on the
//! committed side. Safety edits advance both roots before either can be exposed.
use super::*;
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
            epoch: ViewEpoch::default(),
            root: self.root.provisional.as_ref()?.after.clone(),
        })
    }
    /// Atomically publish the validated candidate and emit its current graph diff.
    pub fn finalize_provisional(
        &mut self,
        token: &ProvisionalToken,
    ) -> Result<(NavChangeSet, PortalDelta), TransactionError> {
        let gate = self.candidate(token)?;
        let result = gate.diff();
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
    ) -> Result<(NavChangeSet, PortalDelta), TransactionError> {
        let gate = self.root.provisional.as_ref().unwrap();
        let apply = |root: &Arc<NavSnapshot<V>>| {
            let mut branch = self.branch(root.clone());
            let mut tx = branch.begin_transaction_at(tick);
            for (&id, &edit) in &edits {
                match edit {
                    Some(o) => tx.upsert_obstacle(id, o),
                    None => tx.remove_obstacle(id),
                }
            }
            let result = branch.commit(tx)?;
            Ok::<_, TransactionError>((branch.root, result))
        };
        let (prior, result) = apply(&gate.prior)?;
        let (after, _) = apply(&gate.after)?;
        if !Arc::ptr_eq(&gate.prior, &prior) || !Arc::ptr_eq(&gate.after, &after) {
            let topology = if gate.after.topology != gate.prior.topology
                || after.topology != gate.after.topology && prior.topology == gate.prior.topology
            {
                TopologyRevision(transaction::advance(prior.topology.0)?)
            } else {
                prior.topology
            };
            let mut after = after;
            Arc::make_mut(&mut after).topology = topology;
            self.install_candidate(Candidate { prior, after });
        }
        Ok(result)
    }
}

impl<V: SurfacePoint> Candidate<V> {
    // Safety edits can have different effects on the two roots. Derive all
    // observable changes from those roots at decision time.
    fn diff(&self) -> (NavChangeSet, PortalDelta) {
        let (a, b) = (&self.prior, &self.after);
        let mut tiles = BTreeSet::new();
        for &key in a.mounted.keys().chain(b.mounted.keys()) {
            if a.mounted.get(&key) != b.mounted.get(&key)
                || a.tiles.get(&key) != b.tiles.get(&key)
                || a.masks.get(&key) != b.masks.get(&key)
                || a.graph.product(key) != b.graph.product(key)
            {
                tiles.insert(key);
            }
        }
        for (id, binding) in a.seams.iter().chain(b.seams.iter()) {
            if a.seams.get(id) != b.seams.get(id) || a.openings.get(id) != b.openings.get(id) {
                tiles.extend([(id.0, binding.tile_a), (id.0, binding.tile_b)]);
            }
        }
        for (key, r) in a.borders.iter().chain(b.borders.iter()) {
            if a.borders.get(key) != b.borders.get(key) {
                tiles.extend([key.0, r.other.0]);
            }
        }
        let moved = a
            .islands
            .keys()
            .chain(b.islands.keys())
            .copied()
            .filter(|k| a.islands.get(k) != b.islands.get(k))
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let mut policies = Vec::new();
        let mut links = Vec::new();
        for id in a
            .links
            .keys()
            .chain(b.links.keys())
            .copied()
            .collect::<BTreeSet<_>>()
        {
            let before = a.links.get(&id);
            let after = b.links.get(&id);
            let closed = &OffMeshLinkPolicy::Closed;
            if before.unwrap_or(closed) != after.unwrap_or(closed) {
                policies.push((id, *after.unwrap_or(closed)));
            }
            if before != after
                || a.resolved.get(&id) != b.resolved.get(&id)
                || a.dormant.get(&id) != b.dormant.get(&id)
            {
                links.push(id);
                for link in [
                    a.resolved.get(&id),
                    b.resolved.get(&id),
                    a.dormant.get(&id),
                    b.dormant.get(&id),
                ]
                .into_iter()
                .flatten()
                {
                    tiles.extend(link.faces.map(SurfaceKey::tile_key));
                }
            }
        }
        let portals = b.graph.diff(&a.graph);
        PortalDelta::include_endpoints(&portals, &mut tiles);
        (
            NavChangeSet {
                topology: b.topology,
                pose: b.pose,
                admission: b.admission,
                moved,
                links,
                tiles: tiles
                    .iter()
                    .filter_map(|&(id, c)| (id.0 == 0).then_some(c))
                    .collect(),
                tile_keys: tiles.into_iter().collect(),
            },
            PortalDelta(policies, portals),
        )
    }
}
