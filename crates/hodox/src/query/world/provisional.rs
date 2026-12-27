//! A streaming gate retains both complete roots. Ordinary readers stay on the
//! committed side. Safety edits advance both roots before either can be exposed.
use super::*;

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Candidate<V> {
    pub prior: Arc<NavSnapshot<V>>,
    pub after: Arc<NavSnapshot<V>>,
    pub changes: NavChangeSet,
    pub policies: Vec<(OffMeshLinkId, OffMeshLinkPolicy)>,
}

impl<V: SurfacePoint> NavWorld<V> {
    fn branch(&self, root: Arc<NavSnapshot<V>>) -> Self {
        Self {
            root,
            authority: self.authority.clone(),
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
    pub fn publish_provisional(&mut self, tx: NavTransaction<V>) -> Result<(), TransactionError> {
        if self.root.provisional.is_some() {
            return Err(TransactionError::ProvisionalConflict);
        }
        let mut branch = self.branch(self.capture());
        let (changes, delta) = branch.commit(tx)?;
        self.install_candidate(Candidate {
            prior: self.capture(),
            after: branch.root,
            changes,
            policies: delta.0,
        });
        Ok(())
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
    ) -> Result<(NavChangeSet, PortalDelta), TransactionError> {
        let gate = self
            .root
            .provisional
            .as_ref()
            .ok_or(TransactionError::ProvisionalConflict)?;
        let delta = PortalDelta(
            gate.policies.clone(),
            gate.after.graph.diff(&gate.prior.graph),
        );
        let changes = gate.changes.clone();
        self.root = gate.after.clone();
        self.authority = Arc::new(());
        Ok((changes, delta))
    }
    /// Discard only the candidate. The prior root includes any independent safety commits.
    pub fn cancel_provisional(&mut self) -> Result<(), TransactionError> {
        let gate = self
            .root
            .provisional
            .as_ref()
            .ok_or(TransactionError::ProvisionalConflict)?;
        self.root = gate.prior.clone();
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
            let mut changes = gate.changes.clone();
            changes.topology = if gate.changes.topology != gate.prior.topology {
                TopologyRevision(transaction::advance(prior.topology.0)?)
            } else {
                prior.topology
            };
            let mut after = after;
            Arc::make_mut(&mut after).topology = changes.topology;
            self.install_candidate(Candidate {
                prior,
                after,
                changes,
                policies: gate.policies.clone(),
            });
        }
        Ok(result)
    }
}
