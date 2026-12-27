use crate::{
    filter::OffMeshLinkPolicy, hash::CanonicalHasher, identity::*, math::canonicalize_f64,
};
use alloc::{collections::BTreeMap, sync::Arc, vec::Vec};

/// The physical index and its unforgeable view binding travel together.
#[derive(Debug, Clone)]
pub struct ViewPoly {
    epoch: ViewEpoch,
    handle: PolyHandle,
}

/// Immutable read of a published root. Clones share a view epoch.
#[derive(Debug, Clone)]
pub struct NavView<O> {
    epoch: ViewEpoch,
    root: Arc<NavSnapshot<O>>,
}
impl<O> NavView<O> {
    /// Bind physical indices to this view for later resolution.
    pub fn bind(&self, tile_slot: u32, poly_index: u32) -> ViewPoly {
        ViewPoly {
            epoch: self.epoch.clone(),
            handle: PolyHandle((u64::from(tile_slot) << 32) | u64::from(poly_index)),
        }
    }

    /// Recover indices only for a handle issued by this view.
    pub fn resolve(&self, bound: &ViewPoly) -> Option<(u32, u32)> {
        (self.epoch == bound.epoch)
            .then_some(((bound.handle.0 >> 32) as u32, bound.handle.0 as u32))
    }

    /// Published admission policy, or `None` for an unallocated link.
    pub fn policy(&self, id: OffMeshLinkId) -> Option<OffMeshLinkPolicy> {
        self.root.links.get(&id).copied()
    }

    /// Query bound to this immutable view.
    pub fn query(&self) -> NavQuery<'_, O> {
        NavQuery(self)
    }
}

/// Borrowed query context for a single surface view.
#[derive(Debug)]
pub struct NavQuery<'a, O>(pub &'a NavView<O>);

/// Retained logical state. Publication authority stays with the world.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct NavSnapshot<O> {
    origin: O,
    next_link: u64,
    links: BTreeMap<OffMeshLinkId, OffMeshLinkPolicy>,
    topology: TopologyRevision,
    pose: PoseRevision,
    admission: AdmissionRevision,
}

/// World-local writer with copy-on-write state.
#[derive(Debug)]
pub struct NavWorld<O> {
    root: Arc<NavSnapshot<O>>,
    authority: Arc<()>,
}
impl<O: Default> Default for NavWorld<O> {
    fn default() -> Self {
        Self {
            root: Arc::default(),
            authority: Arc::new(()),
        }
    }
}

/// Candidate policy changes bound to the root that authorized them.
#[derive(Debug)]
pub struct NavTransaction {
    token: PublicationToken,
    policies: BTreeMap<OffMeshLinkId, OffMeshLinkPolicy>,
}

impl NavTransaction {
    /// Stage a policy replacement. Repeated edits retain the final selection.
    pub fn set_link_policy(&mut self, link: OffMeshLinkId, policy: OffMeshLinkPolicy) {
        self.policies.insert(link, policy);
    }

    /// Consume the staged changes without publishing them.
    pub fn cancel(self) {}
}

/// A rejected transaction leaves the entire published root intact.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransactionError {
    /// Another root or rollback branch is now authoritative.
    Stale,
    /// A staged link is absent from this world.
    UnknownLink,
    /// Advancing a revision would wrap its counter.
    RevisionExhausted,
}

/// Localized changes for corridor validation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NavChangeSet {
    /// Admission revision after this commit.
    pub admission: AdmissionRevision,
    /// Changed link identities in canonical order.
    pub links: Vec<OffMeshLinkId>,
}

/// M0 portal admission changes, in logical link order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortalDelta(pub Vec<(OffMeshLinkId, OffMeshLinkPolicy)>);

impl<O: Clone> NavWorld<O> {
    /// Create an immutable read epoch for the current root.
    pub fn view(&self) -> NavView<O> {
        NavView {
            epoch: ViewEpoch::default(),
            root: self.root.clone(),
        }
    }

    /// Issue authority for staged work against this root.
    pub fn issue_publication_token(&self) -> PublicationToken {
        PublicationToken(self.authority.clone())
    }

    /// Validate ownership by allocation identity, including after restoration.
    pub fn validate_publication_token(&self, token: &PublicationToken) -> bool {
        Arc::ptr_eq(&self.authority, &token.0)
    }

    /// Retain the logical state by sharing the immutable root.
    pub fn capture(&self) -> Arc<NavSnapshot<O>> {
        self.root.clone()
    }

    /// Restore the retained state on a new branch.
    pub fn restore(&mut self, snapshot: &Arc<NavSnapshot<O>>) {
        self.root = snapshot.clone();
        self.authority = Arc::new(());
    }
    fn edit(&mut self) -> &mut NavSnapshot<O> {
        self.authority = Arc::new(());
        Arc::make_mut(&mut self.root)
    }

    /// Allocate an initially closed link. Exhaustion leaves state unchanged.
    pub fn allocate_link_id(&mut self) -> Option<OffMeshLinkId> {
        let id = OffMeshLinkId(self.root.next_link);
        let next = id.0.checked_add(1)?;
        let state = self.edit();
        state.next_link = next;
        state.links.insert(id, OffMeshLinkPolicy::Closed);
        Some(id)
    }

    /// Stage edits independently of the visible world.
    pub fn begin_transaction(&self) -> NavTransaction {
        NavTransaction {
            token: self.issue_publication_token(),
            policies: BTreeMap::new(),
        }
    }

    /// Validate every edit before atomically publishing the final policies.
    pub fn commit(
        &mut self,
        tx: NavTransaction,
    ) -> Result<(NavChangeSet, PortalDelta), TransactionError> {
        if !self.validate_publication_token(&tx.token) {
            return Err(TransactionError::Stale);
        }
        let mut delta = Vec::new();
        for (id, policy) in tx.policies {
            let old = self
                .root
                .links
                .get(&id)
                .ok_or(TransactionError::UnknownLink)?;
            if *old != policy {
                delta.push((id, policy));
            }
        }
        if !delta.is_empty() {
            let next = self
                .root
                .admission
                .0
                .checked_add(1)
                .ok_or(TransactionError::RevisionExhausted)?;
            let state = self.edit();
            state.admission = AdmissionRevision(next);
            for &(id, policy) in &delta {
                state.links.insert(id, policy);
            }
        }
        let changes = NavChangeSet {
            admission: self.root.admission,
            links: delta.iter().map(|p| p.0).collect(),
        };
        Ok((changes, PortalDelta(delta)))
    }

    /// Discard a transaction and retain the prior root.
    pub fn cancel(&self, tx: NavTransaction) {
        tx.cancel();
    }
    fn digest(&self, domain: &str, origin: &[f64]) -> [u8; 32] {
        let mut h = CanonicalHasher::new(domain);
        for &v in origin {
            h.field(&canonicalize_f64(v).to_le_bytes());
        }
        let r = &self.root;
        for v in [r.next_link, r.topology.0, r.pose.0, r.admission.0] {
            h.field(&v.to_le_bytes());
        }
        for (id, policy) in &r.links {
            h.field(&id.0.to_le_bytes());
            h.field(&[*policy as u8]);
        }
        h.finish()
    }
}

macro_rules! dimension {
    ($world:ident,$view:ident,$query:ident,$vec:ty,$domain:literal) => {
        /// Mutable owner of dimension-specific surface state.
        pub type $world = NavWorld<$vec>;
        /// Immutable dimension-specific read epoch.
        pub type $view = NavView<$vec>;
        /// Query bound to a dimension-specific read epoch.
        pub type $query<'a> = NavQuery<'a, $vec>;
        impl NavWorld<$vec> {
            /// Set an absolute binary64 origin. Reject invalid or exhausted updates atomically.
            pub fn shift_origin(&mut self, origin: $vec) -> bool {
                if !origin.is_finite() {
                    return false;
                }
                if self.root.origin == origin {
                    return true;
                }
                let Some(next) = self.root.pose.0.checked_add(1) else {
                    return false;
                };
                let state = self.edit();
                state.origin = origin;
                state.pose = PoseRevision(next);
                true
            }
            /// Convert absolute coordinates before any precision reduction.
            pub fn to_local(&self, world: $vec) -> $vec {
                world - self.root.origin
            }
            /// Capture and hash every future-affecting field in logical order.
            pub fn capture_with_digest(&self) -> (Arc<NavSnapshot<$vec>>, [u8; 32]) {
                (
                    self.capture(),
                    self.digest($domain, &self.root.origin.to_array()),
                )
            }
        }
    };
}

#[cfg(feature = "2d")]
dimension!(
    NavWorld2d,
    NavView2d,
    NavQuery2d,
    verim::DVec2,
    "hodox.world.2d.v1"
);
#[cfg(feature = "3d")]
dimension!(
    NavWorld3d,
    NavView3d,
    NavQuery3d,
    verim::DVec3,
    "hodox.world.3d.v1"
);
