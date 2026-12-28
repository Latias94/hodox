//! Gravity-preserving transforms. Positions are absolute binary64 coordinates.
//!
//! Store deck geometry and passengers in island space. Transform a position with
//! [`IslandPose::local_to_world`] and a heading with [`IslandPose::local_dir_to_world`].
//! After [`crate::NavWorld::set_island_pose`], recheck pending external crossings
//! and refresh world corners with [`crate::NavQuery::pull_funnel`].
use crate::{SurfacePoint, identity::*, math::canonicalize_f64, surface::canonical_point};
use core::f64::consts::{FRAC_PI_2, PI, TAU};
use verim::DVec3;

/// Translation and right-handed yaw about +Z (XY) or +Y (XZ).
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct IslandPose<V> {
    /// Absolute world location of the local origin.
    pub translation: V,
    /// Radians, canonicalized to [-pi, pi) at publication.
    pub yaw_rad: f64,
}
/// Published island metadata, independent of tile storage.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct IslandRecord<V> {
    /// Identity of this occupant of the island slot.
    pub incarnation: IslandIncarnation,
    /// Current absolute transform.
    pub pose: IslandPose<V>,
    /// Number of rigid motions since mounting this occupant.
    pub pose_revision: PoseRevision,
}
/// A mounted navigation island.
pub type NavIsland<V> = IslandRecord<V>;
/// Planar island pose.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type IslandPose2d = IslandPose<verim::DVec2>;
/// Spatial island pose.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type IslandPose3d = IslandPose<DVec3>;

fn wrap(yaw: f64) -> f64 {
    let y = yaw % TAU;
    canonicalize_f64(if y >= PI {
        y - TAU
    } else if y < -PI {
        y + TAU
    } else {
        y
    })
}
// verim's binary32 pair selects the nearest signed axis. Evaluate only the
// residual in binary64 so even sub-f32 changes of heading survive rotation.
fn rotation(y: f64) -> (f64, f64) {
    if y == 0. {
        return (0., 1.);
    }
    let (s, c) = verim::sin_cos(y as f32);
    let quadrant = if s.abs() > c.abs() {
        if s < 0. { -1 } else { 1 }
    } else if c < 0. {
        if y < 0. { -2 } else { 2 }
    } else {
        0
    };
    let r = y - f64::from(quadrant) * FRAC_PI_2;
    let mut sin = 1.;
    let mut cos = 1.;
    for i in (1..=9).rev() {
        let n = f64::from(2 * i);
        sin = 1. - r * r * sin / (n * (n + 1.));
        cos = 1. - r * r * cos / (n * (n - 1.));
    }
    let sin = r * sin;
    match quadrant {
        0 => (sin, cos),
        1 => (cos, -sin),
        -1 => (-cos, sin),
        _ => (-sin, -cos),
    }
}
impl<V: SurfacePoint> IslandPose<V> {
    /// Validate and canonicalize both pose fields.
    pub fn new(translation: V, yaw_rad: f64) -> Option<Self> {
        (translation.xyz().is_finite() && yaw_rad.is_finite()).then(|| Self {
            translation: canonical_point(translation),
            yaw_rad: wrap(yaw_rad),
        })
    }
    fn rotate(self, v: DVec3, inverse: bool) -> V {
        let (mut s, c) = rotation(wrap(self.yaw_rad));
        if inverse != V::HAS_ELEVATION {
            s = -s;
        }
        canonical_point(V::from_xyz(DVec3::new(
            c * v.x - s * v.z,
            v.y,
            s * v.x + c * v.z,
        )))
    }
    /// Rotate a direction into island axes without applying translation.
    pub fn world_dir_to_local(self, v: V) -> V {
        self.rotate(v.xyz(), true)
    }
    /// Rotate a direction into world axes without applying translation.
    pub fn local_dir_to_world(self, v: V) -> V {
        self.rotate(v.xyz(), false)
    }
    /// Subtract the authoritative translation before rotation.
    pub fn world_to_local(self, p: V) -> V {
        self.rotate(p.xyz() - self.translation.xyz(), true)
    }
    /// Transform an island-local position to absolute world coordinates.
    pub fn local_to_world(self, p: V) -> V {
        canonical_point(V::from_xyz(
            self.local_dir_to_world(p).xyz() + self.translation.xyz(),
        ))
    }
    // A two-term dot product costs at most gamma(2) times the absolute
    // product sum (unit roundoff EPSILON/2). The two rotations use the
    // same coefficients: R^T R = (s²+c²)I. Include their measured norm
    // defect, two rounded translations and both dot products. The factor
    // 16 covers rounding of the norm, conversion to an infinity norm and
    // second-order terms. Scale before adding to avoid overflow.
    pub(crate) fn roundtrip_error_bound(self, world_point: V) -> (f64, f64) {
        let t = self.translation.xyz();
        let w = world_point.xyz();
        let vertical = if t.y == 0. {
            0.
        } else {
            let f = 2. * f64::EPSILON;
            f * t.y.abs() + f * w.y.abs() + f * (w.y - t.y).abs() + 2. * f64::from_bits(1)
        };
        if t.x == 0. && t.z == 0. && self.yaw_rad == 0. {
            return (0., vertical);
        }
        let (s, c) = rotation(self.yaw_rad);
        let factor = 16. * f64::EPSILON + (s * s + c * c - 1.).abs() * 2.;
        let norm = |v: DVec3| v.x.abs().max(v.z.abs());
        let horizontal =
            factor * norm(t) + factor * norm(w) + factor * norm(w - t) + 16. * f64::from_bits(1);
        (horizontal, vertical)
    }
    pub(crate) fn roundtrip_extents(self, point: V) -> DVec3 {
        let (h, v) = self.roundtrip_error_bound(point);
        DVec3::new(h, v, h)
    }
    pub(crate) fn local_extents(self, e: DVec3) -> DVec3 {
        let (s, c) = rotation(self.yaw_rad);
        DVec3::new(
            c.abs() * e.x + s.abs() * e.z,
            e.y,
            s.abs() * e.x + c.abs() * e.z,
        )
    }
}
