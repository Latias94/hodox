//! Immutable variant packages and inputs to coupled obstacle rebuilds.
//!
//! Use [`TilePackage`] for authored states such as a door with two meshes.
//! Use [`DynamicObstacle`] for a changing footprint. Commit the mask first,
//! then give the [`crate::carve`] queue a fixed number of attempts per tick.
//! A [`DirtyTile`] carries the immutable source even after many cuts.
use crate::{NavTile, SurfacePoint, TileOwner, cow::PagedCowMap, identity::*};
use alloc::{collections::BTreeMap, sync::Arc, vec::Vec};
use verim::DVec3;

pub use crate::identity::{CoupledGroupId, ObstacleId, TileVariantId};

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
impl<V> From<NavTile<V>> for TilePackage<V> {
    fn from(tile: NavTile<V>) -> Self {
        Self::new(Arc::new(tile))
    }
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
    pub(crate) fn valid(&self) -> bool
    where
        V: SurfacePoint,
    {
        !self.base.triangles().is_empty()
            && self.variants.iter().all(|(id, t)| {
                id.0 != 0 && !t.triangles().is_empty() && t.profile() == self.base.profile()
            })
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

// Knuth TwoSum recovers the exact residual of a finite binary64 sum.
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let sum = a + b;
    let delta = sum - a;
    (sum, (a - (sum - delta)) + (b - delta))
}

fn add_up(a: f64, b: f64) -> f64 {
    let (sum, error) = two_sum(a, b);
    if error > 0. { sum.next_up() } else { sum }
}

fn sub_down(a: f64, b: f64) -> f64 {
    let (sum, error) = two_sum(a, -b);
    if error < 0. { sum.next_down() } else { sum }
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
        let d = add_up(self.padding, profile.radius());
        let min = self.min.xyz();
        let max = self.max.xyz();
        let lo = DVec3::new(
            sub_down(min.x, d),
            sub_down(min.y, profile.height()),
            sub_down(min.z, d),
        );
        let hi = DVec3::new(add_up(max.x, d), max.y, add_up(max.z, d));
        (lo, hi)
    }
}

/// Planar product package.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type TilePackage2d = TilePackage<verim::DVec2>;
/// Spatial product package.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type TilePackage3d = TilePackage<DVec3>;
/// XY obstacle footprint.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type DynamicObstacle2d = DynamicObstacle<verim::DVec2>;
/// XZ obstacle footprint with a Y span.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type DynamicObstacle3d = DynamicObstacle<DVec3>;

/// Logical key for work scheduling, ordered by island then local coordinates.
pub type TileKey = (IslandId, TileCoord);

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

/// Immutable package, selection and optional active carve. Epoch and owner
/// are read from the product and package respectively.
#[derive(Debug, Clone, PartialEq)]
pub struct LogicalTile<V> {
    /// Immutable base, variants and streaming owner.
    pub package: Arc<TilePackage<V>>,
    /// Selected package-local product.
    pub variant: TileVariantId,
    /// Published replacement, if any.
    pub overlay: Option<TileReplacement<V>>,
}
impl<V> LogicalTile<V> {
    pub(crate) fn selected(&self) -> &Arc<NavTile<V>> {
        self.package
            .select(self.variant)
            .expect("validated variant")
    }
}
/// Pending work, including old footprints retained until group publication.
#[derive(Debug, Clone, PartialEq)]
pub struct DirtyWork<V> {
    /// Coupled publication and dependency revision.
    pub group: CoupledGroupId,
    /// Original scheduling age of this unserved item.
    pub first_enqueued_tick: u64,
    /// Private replacement awaiting other members.
    pub staged: Option<TileReplacement<V>>,
    /// Active and superseded footprints retained until publication.
    pub footprints: Vec<DynamicObstacle<V>>,
    /// Sorted affected sheets on the immutable selection.
    pub sheets: Vec<SurfaceSheetId>,
}

/// One surviving boundary half-edge. Both sides use the original A edge's
/// increasing parameter, even though B's physical edge runs in reverse.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReplacementSeam {
    /// Source border identity, never inferred from touching walls.
    pub border: u64,
    /// Positive-width, non-overlapping span within [0, 1].
    pub interval: [f64; 2],
    /// Replacement face and side after winding normalization.
    pub edge: (u32, u8),
}

/// Complete output for one tile. The mounted package remains immutable.
#[derive(Debug, Clone, PartialEq)]
pub enum TileReplacement<V> {
    /// Explicit surviving bindings. Omitted borders are closed.
    Surface {
        /// Producer-validated carved product.
        tile: Arc<NavTile<V>>,
        /// All surviving border fragments in canonical order.
        seams: Vec<ReplacementSeam>,
    },
    /// One surviving edge per original binding, retaining its face and side.
    Inherited(Arc<NavTile<V>>),
    /// No walkable face or passable seam remains.
    FullyBlocked,
}
impl<V> From<Arc<NavTile<V>>> for TileReplacement<V> {
    fn from(tile: Arc<NavTile<V>>) -> Self {
        Self::Inherited(tile)
    }
}
/// Control deterministic servicing of the dirty queue.
#[derive(Debug, Clone, PartialEq)]
pub enum BuildStepResult<V> {
    /// Spend a work unit and stage a complete tile.
    Ready(TileReplacement<V>),
    /// Skip this group for this tick without spending a completion unit.
    Deferred,
    /// End this tick immediately.
    BudgetExhausted,
}
impl<V> From<Option<Arc<NavTile<V>>>> for BuildStepResult<V> {
    fn from(tile: Option<Arc<NavTile<V>>>) -> Self {
        tile.map_or(Self::Deferred, |t| Self::Ready(t.into()))
    }
}

impl<V: SurfacePoint> LogicalTile<V> {
    pub(crate) fn product(&self) -> Arc<NavTile<V>> {
        match &self.overlay {
            None => self.selected().clone(),
            Some(TileReplacement::FullyBlocked) => Arc::new(self.selected().blocked()),
            Some(TileReplacement::Surface { tile, .. } | TileReplacement::Inherited(tile)) => {
                tile.clone()
            }
        }
    }
}
