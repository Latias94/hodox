//! Immutable variant packages and inputs to coupled obstacle rebuilds.
//!
//! Use [`TilePackage`] for authored states such as a door with two meshes.
//! Use [`DynamicObstacle`] for a changing footprint. Commit the mask first,
//! then give the [`crate::carve`] queue a fixed number of attempts per tick.
//! A [`DirtyTile`] carries the immutable source even after many cuts.
use crate::{
    CarvePolygon2d, IslandPose, NavTile, SurfacePoint, TileOwner, cow::PagedCowMap, identity::*,
    math::canonicalize_f64, surface::canonical_point,
};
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
    /// Bind this package to a streaming owner for checked retirement.
    #[must_use]
    pub fn with_owner(mut self, owner: TileOwner) -> Self {
        self.owner = Some(owner);
        self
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

/// Convex solid in the owning island's local frame.
#[derive(Debug, Clone, PartialEq)]
pub enum ObstacleShape<V> {
    /// Axis-aligned box.
    Aabb {
        /// Lower corner.
        min: V,
        /// Upper corner.
        max: V,
    },
    /// Box rotated using the facade's island yaw convention.
    Obb {
        /// Local center.
        center: V,
        /// Nonnegative lengths along each local half-axis.
        half_extents: V,
        /// Yaw in radians.
        yaw_rad: f64,
    },
    /// Extruded convex polygon in XY or XZ.
    Convex {
        /// Physical footprint before agent expansion.
        footprint: Arc<CarvePolygon2d>,
        /// Ordered vertical limits in 3D.
        height_span: [f64; 2],
    },
}
/// A caller-keyed obstacle attached to the current island occupant.
#[derive(Debug, Clone, PartialEq)]
pub struct DynamicObstacle<V> {
    /// Owner of the local coordinate frame.
    pub island: IslandId,
    /// Physical solid.
    pub shape: ObstacleShape<V>,
    /// Extra horizontal clearance beyond the agent radius.
    pub padding: f64,
    /// Inactive entries remain addressable without blocking faces.
    pub active: bool,
}
impl<V: SurfacePoint> DynamicObstacle<V> {
    fn from_shape(shape: ObstacleShape<V>) -> Self {
        Self {
            island: IslandId(0),
            shape,
            padding: 0.,
            active: true,
        }
    }
    /// Active axis-aligned box on the static island.
    pub fn aabb(min: V, max: V) -> Self {
        Self::from_shape(ObstacleShape::Aabb { min, max })
    }
    /// Active oriented box on the static island.
    pub fn obb(center: V, half_extents: V, yaw_rad: f64) -> Self {
        Self::from_shape(ObstacleShape::Obb {
            center,
            half_extents,
            yaw_rad,
        })
    }
    /// Active convex prism on the static island. The planar facade ignores height.
    pub fn convex(footprint: impl Into<Arc<CarvePolygon2d>>, height_span: [f64; 2]) -> Self {
        Self::from_shape(ObstacleShape::Convex {
            footprint: footprint.into(),
            height_span,
        })
    }
    /// Interpret the shape in this island's local frame.
    #[must_use]
    pub fn on_island(mut self, island: IslandId) -> Self {
        self.island = island;
        self
    }
    /// Request additional horizontal expansion.
    #[must_use]
    pub fn with_padding(mut self, padding: f64) -> Self {
        self.padding = padding;
        self
    }
    /// Enable or disable this solid.
    #[must_use]
    pub fn active(mut self, active: bool) -> Self {
        self.active = active;
        self
    }
    pub(crate) fn canonicalize(&mut self) {
        self.padding = canonicalize_f64(self.padding);
        match &mut self.shape {
            ObstacleShape::Aabb { min, max } => {
                *min = canonical_point(*min);
                *max = canonical_point(*max);
            }
            ObstacleShape::Obb {
                center,
                half_extents,
                yaw_rad,
            } => {
                *center = canonical_point(*center);
                *half_extents = canonical_point(*half_extents);
                if let Some(pose) = IslandPose::new(*center, *yaw_rad) {
                    *yaw_rad = pose.yaw_rad;
                }
            }
            ObstacleShape::Convex { height_span, .. } => {
                *height_span = height_span.map(canonicalize_f64)
            }
        }
    }
    pub(crate) fn valid(&self) -> bool {
        self.padding.is_finite()
            && self.padding >= 0.
            && match &self.shape {
                ObstacleShape::Aabb { min, max } => {
                    min.xyz().is_finite()
                        && max.xyz().is_finite()
                        && min.xyz().min(max.xyz()) == min.xyz()
                }
                ObstacleShape::Obb {
                    center,
                    half_extents,
                    yaw_rad,
                } => {
                    center.xyz().is_finite()
                        && half_extents.xyz().is_finite()
                        && half_extents.xyz().min(DVec3::ZERO) == DVec3::ZERO
                        && yaw_rad.is_finite()
                }
                ObstacleShape::Convex {
                    height_span: [lo, hi],
                    ..
                } => lo.is_finite() && hi.is_finite() && lo <= hi,
            }
    }
    pub(crate) fn expansion(&self, profile: AgentProfile) -> f64 {
        add_up(self.padding, profile.radius())
    }
    pub(crate) fn bounds(&self, profile: AgentProfile) -> (DVec3, DVec3) {
        let d = self.expansion(profile);
        let (min, max) = match &self.shape {
            ObstacleShape::Aabb { min, max } => (min.xyz(), max.xyz()),
            ObstacleShape::Convex {
                footprint,
                height_span,
            } => {
                let [lo, hi] = if V::HAS_ELEVATION {
                    *height_span
                } else {
                    [0., 0.]
                };
                footprint.vertices().iter().fold(
                    (
                        DVec3::new(f64::MAX, lo, f64::MAX),
                        DVec3::new(f64::MIN, hi, f64::MIN),
                    ),
                    |(a, b), p| {
                        (
                            a.min(DVec3::new(p.x, lo, p.y)),
                            b.max(DVec3::new(p.x, hi, p.y)),
                        )
                    },
                )
            }
            ObstacleShape::Obb {
                center,
                half_extents,
                yaw_rad,
            } => {
                let h = half_extents.xyz();
                let c = center.xyz();
                let pose = IslandPose {
                    translation: *center,
                    yaw_rad: *yaw_rad,
                };
                let projected = pose.local_extents(DVec3::new(add_up(h.x, d), 0., add_up(h.z, d)));
                // Bound roundoff of both dot products and normalization of the
                // exact support planes, including subnormal projected extents.
                let upper = |r: f64| (r * (1. + 16. * f64::EPSILON)).next_up().next_up();
                let (rx, rz) = (upper(projected.x), upper(projected.z));
                return (
                    DVec3::new(
                        sub_down(c.x, rx),
                        sub_down(sub_down(c.y, h.y), profile.height()),
                        sub_down(c.z, rz),
                    ),
                    DVec3::new(add_up(c.x, rx), add_up(c.y, h.y), add_up(c.z, rz)),
                );
            }
        };
        (
            DVec3::new(
                sub_down(min.x, d),
                sub_down(min.y, profile.height()),
                sub_down(min.z, d),
            ),
            DVec3::new(add_up(max.x, d), max.y, add_up(max.z, d)),
        )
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
    /// Failed attempts for this input revision. Lower counts are served first.
    pub deferral_count: u64,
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

/// One authored parent per visible triangle, in visible face order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ReplacementFaceOrigins {
    /// Visible indices are already authored indices.
    Identity,
    /// Explicit indices into the immutable selection.
    Parents(Arc<[u32]>),
}
impl ReplacementFaceOrigins {
    /// Resolve the parent index. The product validates the index bounds.
    pub fn parent(&self, face: u32) -> Option<u32> {
        match self {
            Self::Identity => Some(face),
            Self::Parents(parents) => parents.get(face as usize).copied(),
        }
    }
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
        /// Authored triangle provenance.
        origins: ReplacementFaceOrigins,
    },
    /// One surviving edge per original binding, retaining its face and side.
    Inherited {
        /// Replacement geometry.
        tile: Arc<NavTile<V>>,
        /// Authored triangle provenance.
        origins: ReplacementFaceOrigins,
    },
    /// No walkable face or passable seam remains.
    FullyBlocked,
}
impl<V> TileReplacement<V> {
    /// Parent mapping for a nonempty product.
    pub fn origins(&self) -> Option<&ReplacementFaceOrigins> {
        match self {
            Self::FullyBlocked => None,
            Self::Surface { origins, .. } | Self::Inherited { origins, .. } => Some(origins),
        }
    }
}
impl<V> From<Arc<NavTile<V>>> for TileReplacement<V> {
    fn from(tile: Arc<NavTile<V>>) -> Self {
        Self::Inherited {
            tile,
            origins: ReplacementFaceOrigins::Identity,
        }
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
            Some(
                TileReplacement::Surface { tile, .. } | TileReplacement::Inherited { tile, .. },
            ) => tile.clone(),
        }
    }
}
