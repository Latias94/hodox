//! Immutable variant packages and inputs to coupled obstacle rebuilds.
use crate::{NavTile, SurfacePoint, TileOwner, cow::PagedCowMap, identity::*};
use alloc::{collections::BTreeMap, sync::Arc};
use verim::DVec3;

/// Package-local selection. Zero denotes the mounted base.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct TileVariantId(pub u16);

/// Caller-assigned stable obstacle identity. No global allocation order is involved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct ObstacleId(pub u64);

/// A base product and its nonzero prebaked alternatives.
#[derive(Debug, Clone, PartialEq)]
pub struct TilePackage<V> {
    /// Immutable input for selection zero.
    pub base: Arc<NavTile<V>>,
    /// Immutable alternatives with the same profile.
    pub variants: BTreeMap<TileVariantId, Arc<NavTile<V>>>,
    /// Checked by streaming retirement.
    pub owner: Option<TileOwner>,
}
impl<V> From<Arc<NavTile<V>>> for TilePackage<V> {
    fn from(tile: Arc<NavTile<V>>) -> Self {
        Self::new(tile)
    }
}
impl<V> TilePackage<V> {
    /// An unowned base without alternatives.
    pub fn new(base: Arc<NavTile<V>>) -> Self {
        Self {
            base,
            variants: BTreeMap::new(),
            owner: None,
        }
    }
    /// Resolve a selection without applying a carve.
    pub fn select(&self, id: TileVariantId) -> Option<&Arc<NavTile<V>>> {
        if id.0 == 0 {
            Some(&self.base)
        } else {
            self.variants.get(&id)
        }
    }
}

/// Inclusive local AABB. In 3D the Y coordinates specify the vertical span.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DynamicObstacle<V> {
    /// Lower corner.
    pub min: V,
    /// Upper corner.
    pub max: V,
    /// Additional horizontal expansion beyond the profile radius.
    pub padding: f64,
    /// Inactive entries remain addressable without blocking faces.
    pub active: bool,
}
impl<V: SurfacePoint> DynamicObstacle<V> {
    /// Active box with zero additional padding. Bounds are checked at commit.
    pub fn new(min: V, max: V) -> Self {
        Self {
            min,
            max,
            padding: 0.,
            active: true,
        }
    }
    pub(crate) fn valid(self) -> bool {
        let (a, b) = (self.min.xyz(), self.max.xyz());
        a.is_finite()
            && b.is_finite()
            && a.min(b) == a
            && self.padding.is_finite()
            && self.padding >= 0.
    }
    pub(crate) fn bounds(self, profile: AgentProfile) -> (DVec3, DVec3) {
        let d = self.padding + profile.radius();
        (
            self.min.xyz() - DVec3::new(d, profile.height(), d),
            self.max.xyz() + DVec3::new(d, 0., d),
        )
    }
}

/// Planar product package.
#[cfg(feature = "2d")]
pub type TilePackage2d = TilePackage<verim::DVec2>;
/// Spatial product package.
#[cfg(feature = "3d")]
pub type TilePackage3d = TilePackage<DVec3>;
/// XY obstacle footprint.
#[cfg(feature = "2d")]
pub type DynamicObstacle2d = DynamicObstacle<verim::DVec2>;
/// XZ obstacle footprint with a Y span.
#[cfg(feature = "3d")]
pub type DynamicObstacle3d = DynamicObstacle<DVec3>;

/// Logical key for work scheduling, ordered by island then local coordinates.
pub type TileKey = (IslandId, TileCoord);
/// A coupled input revision. Every superseding edit issues a new group identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct CoupledGroupId(pub u64);

/// One work unit. Builders always receive the selected immutable input, never the previous carve.
#[derive(Debug)]
pub struct DirtyTile<'a, V> {
    /// Dependency revision shared by all participants.
    pub group: CoupledGroupId,
    /// Island and tile to replace.
    pub key: TileKey,
    /// Age retained across edits while waiting for service.
    pub first_enqueued_tick: u64,
    /// Selected immutable geometry.
    pub base: &'a Arc<NavTile<V>>,
    /// Current inputs, in stable obstacle order.
    pub obstacles: &'a PagedCowMap<ObstacleId, DynamicObstacle<V>>,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Mounted<V> {
    pub package: Arc<TilePackage<V>>,
    pub variant: TileVariantId,
    pub overlay: bool,
}
impl<V> Mounted<V> {
    pub fn selected(&self) -> &Arc<NavTile<V>> {
        self.package
            .select(self.variant)
            .expect("validated variant")
    }
}
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Pending<V> {
    pub group: CoupledGroupId,
    pub first: u64,
    pub staged: Option<Arc<NavTile<V>>>,
}
