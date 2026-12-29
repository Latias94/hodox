use super::*;
use crate::{AuthoredLink, CookedTile, ProfileProduct};
use alloc::vec::Vec;
use hodox::{
    CarvePolygon2d, DirtyWork, DynamicObstacle, LinkAnchor, ObstacleShape, OffMeshLinkDesc,
    ReplacementFaceOrigins, ReplacementSeam, ResolvedLink, TileReplacement,
    filter::{AREA_COUNT, NavAreaId},
};

pub(super) fn xyz(value: impl SurfacePoint) -> [f64; 3] {
    value.xyz().to_array().map(hodox::math::canonicalize_f64)
}
pub(super) fn point<V: SurfacePoint>(value: [f64; 3]) -> V {
    V::from_xyz(DVec3::from_array(value))
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Winding {
    Strict,
    Normalize,
}

pub(crate) fn cooked_nav_tile<V: SurfacePoint, const D: usize>(
    tile: &CookedTile<D>,
    profiles: &[ProfileProduct],
    winding: Winding,
) -> Result<NavTile<V>> {
    let profile = profiles
        .get(tile.profile_index as usize)
        .ok_or(CookError::InvalidReference)?;
    nav_tile(
        TileInput {
            vertices: tile
                .vertices
                .iter()
                .map(|&value| point(crate::slicer::xyz(value)))
                .collect(),
            triangles: &tile.triangles,
            areas: &tile.areas,
            costs: tile.area_costs,
            sheets: &tile.sheets,
            faces: &tile.logical_faces,
            profile: profile.profile,
            clearance: profile.wall_clearance,
        },
        winding,
    )
}

struct TileInput<'a, V> {
    vertices: Vec<V>,
    triangles: &'a [[u32; 3]],
    areas: &'a [NavAreaId],
    costs: [f64; AREA_COUNT],
    sheets: &'a [SurfaceSheetId],
    faces: &'a [LogicalFaceId],
    profile: AgentProfile,
    clearance: WallClearanceConvention,
}
fn nav_tile<V: SurfacePoint>(input: TileInput<'_, V>, winding: Winding) -> Result<NavTile<V>> {
    let tile = NavTile::new_with_costs(
        input.vertices,
        input.triangles.to_vec(),
        input.areas.to_vec(),
        input.costs,
        input.profile,
        input.clearance,
    )
    .map_err(|_| CookError::InvalidGeometry)?;
    if winding == Winding::Strict && tile.triangles() != input.triangles {
        return Err(CookError::NonCanonical);
    }
    tile.with_surface_ids(Some(input.sheets.to_vec()), Some(input.faces.to_vec()))
        .map_err(|_| CookError::InvalidReference)
}
fn export_product<V: SurfacePoint>(tile: &NavTile<V>) -> PortableNavTile {
    PortableNavTile {
        vertices: tile.vertices().iter().copied().map(xyz).collect(),
        triangles: tile.triangles().to_vec(),
        areas: tile.areas().to_vec(),
        area_costs: *tile.cooked_costs(),
        logical_faces: tile.logical_faces().to_vec(),
        sheets: tile.sheets().to_vec(),
        profile: tile.profile(),
        wall_clearance: tile.wall_convention(),
        edge_clearance: tile.edge_clearance_overrides().clone(),
        epoch: tile.epoch(),
    }
}
fn import_product<V: SurfacePoint>(tile: &PortableNavTile) -> Result<Arc<NavTile<V>>> {
    let result = nav_tile(
        TileInput {
            vertices: tile.vertices.iter().copied().map(point).collect(),
            triangles: &tile.triangles,
            areas: &tile.areas,
            costs: tile.area_costs,
            sheets: &tile.sheets,
            faces: &tile.logical_faces,
            profile: tile.profile,
            clearance: tile.wall_clearance,
        },
        Winding::Strict,
    )?
    .with_epoch(tile.epoch);
    Ok(Arc::new(with_clearance(result, &tile.edge_clearance)?))
}
pub(super) fn with_clearance<V: SurfacePoint>(
    mut result: NavTile<V>,
    edges: &EdgeClearance,
) -> Result<NavTile<V>> {
    for (&(face, side), &clearance) in edges {
        result = result
            .with_edge_clearance(face, side, clearance)
            .map_err(|_| CookError::InvalidReference)?;
    }
    Ok(result)
}
fn export_origins(origins: &ReplacementFaceOrigins) -> PortableFaceOrigins {
    match origins {
        ReplacementFaceOrigins::Identity => PortableFaceOrigins::Identity,
        ReplacementFaceOrigins::Parents(p) => PortableFaceOrigins::Parents(p.to_vec()),
    }
}
fn import_origins(origins: &PortableFaceOrigins) -> ReplacementFaceOrigins {
    match origins {
        PortableFaceOrigins::Identity => ReplacementFaceOrigins::Identity,
        PortableFaceOrigins::Parents(p) => ReplacementFaceOrigins::Parents(p.as_slice().into()),
    }
}
pub(super) fn export_replacement<V: SurfacePoint>(
    replacement: &TileReplacement<V>,
) -> PortableReplacement {
    match replacement {
        TileReplacement::FullyBlocked => PortableReplacement::FullyBlocked,
        TileReplacement::Inherited { tile, origins } => PortableReplacement::Inherited {
            tile: export_product(tile),
            origins: export_origins(origins),
        },
        TileReplacement::Surface {
            tile,
            seams,
            origins,
        } => PortableReplacement::Surface {
            origins: export_origins(origins),
            tile: export_product(tile),
            seams: seams
                .iter()
                .map(|seam| PortableReplacementSeam {
                    border: seam.border,
                    interval: seam.interval.map(hodox::math::canonicalize_f64),
                    edge: seam.edge,
                })
                .collect(),
        },
    }
}
pub(super) fn import_replacement<V: SurfacePoint>(
    replacement: &PortableReplacement,
) -> Result<TileReplacement<V>> {
    Ok(match replacement {
        PortableReplacement::FullyBlocked => TileReplacement::FullyBlocked,
        PortableReplacement::Inherited { tile, origins } => TileReplacement::Inherited {
            tile: import_product(tile)?,
            origins: import_origins(origins),
        },
        PortableReplacement::Surface {
            tile,
            seams,
            origins,
        } => TileReplacement::Surface {
            origins: import_origins(origins),
            tile: import_product(tile)?,
            seams: seams
                .iter()
                .map(|seam| ReplacementSeam {
                    border: seam.border,
                    interval: seam.interval,
                    edge: seam.edge,
                })
                .collect(),
        },
    })
}
pub(super) fn link_desc<V: SurfacePoint>(desc: AuthoredLink) -> OffMeshLinkDesc<V> {
    OffMeshLinkDesc {
        start: LinkAnchor::World(point(desc.start)),
        end: LinkAnchor::World(point(desc.end)),
        bidirectional: desc.bidirectional,
        cost_multiplier: desc.cost_multiplier,
        area: desc.area,
        tag: desc.tag,
        traversal: desc.traversal,
        max_snap_distance: desc.max_snap_distance,
    }
}
fn export_anchor<V: SurfacePoint>(anchor: LinkAnchor<V>) -> PortableAnchor {
    match anchor {
        LinkAnchor::World(p) => PortableAnchor::World(xyz(p)),
        LinkAnchor::IslandLocal { island, point } => PortableAnchor::IslandLocal {
            island,
            point: xyz(point),
        },
    }
}
fn import_anchor<V: SurfacePoint>(anchor: PortableAnchor) -> LinkAnchor<V> {
    match anchor {
        PortableAnchor::World(p) => LinkAnchor::World(point(p)),
        PortableAnchor::IslandLocal { island, point: p } => LinkAnchor::IslandLocal {
            island,
            point: point(p),
        },
    }
}
pub(super) fn export_link<V: SurfacePoint>(link: ResolvedLink<V>) -> PortableLinkBinding {
    let desc = link.desc;
    PortableLinkBinding {
        desc: PortableLinkDesc {
            start: export_anchor(desc.start),
            end: export_anchor(desc.end),
            bidirectional: desc.bidirectional,
            cost_multiplier: desc.cost_multiplier,
            area: desc.area,
            tag: desc.tag,
            traversal: desc.traversal,
            max_snap_distance: desc.max_snap_distance,
        },
        state: link.state,
        incident_faces: link.incident_faces.map(|f| f.to_vec()),
        profiles: link.profiles,
        local_points: link.local_points.map(xyz),
        points: link.points.map(xyz),
    }
}
pub(super) fn import_link<V: SurfacePoint>(link: &PortableLinkBinding) -> ResolvedLink<V> {
    let desc = link.desc;
    ResolvedLink {
        desc: OffMeshLinkDesc {
            start: import_anchor(desc.start),
            end: import_anchor(desc.end),
            bidirectional: desc.bidirectional,
            cost_multiplier: desc.cost_multiplier,
            area: desc.area,
            tag: desc.tag,
            traversal: desc.traversal,
            max_snap_distance: desc.max_snap_distance,
        },
        state: link.state,
        incident_faces: link.incident_faces.each_ref().map(|f| f.as_slice().into()),
        profiles: link.profiles,
        local_points: link.local_points.map(point),
        points: link.points.map(point),
    }
}
pub(super) fn export_obstacle<V: SurfacePoint>(obstacle: DynamicObstacle<V>) -> PortableObstacle {
    PortableObstacle {
        island: obstacle.island,
        shape: match obstacle.shape {
            ObstacleShape::Aabb { min, max } => PortableObstacleShape::Aabb {
                min: xyz(min),
                max: xyz(max),
            },
            ObstacleShape::Obb {
                center,
                half_extents,
                yaw_rad,
            } => PortableObstacleShape::Obb {
                center: xyz(center),
                half_extents: xyz(half_extents),
                yaw_rad,
            },
            ObstacleShape::Convex {
                footprint,
                height_span,
            } => PortableObstacleShape::Convex {
                footprint: footprint.vertices().iter().map(|p| p.to_array()).collect(),
                height_span,
            },
        },
        padding: obstacle.padding,
        active: obstacle.active,
    }
}
pub(super) fn import_obstacle<V: SurfacePoint>(
    obstacle: &PortableObstacle,
) -> Result<DynamicObstacle<V>> {
    let shape = match &obstacle.shape {
        PortableObstacleShape::Aabb { min, max } => ObstacleShape::Aabb {
            min: point(*min),
            max: point(*max),
        },
        PortableObstacleShape::Obb {
            center,
            half_extents,
            yaw_rad,
        } => ObstacleShape::Obb {
            center: point(*center),
            half_extents: point(*half_extents),
            yaw_rad: *yaw_rad,
        },
        PortableObstacleShape::Convex {
            footprint,
            height_span,
        } => ObstacleShape::Convex {
            footprint: Arc::new(
                CarvePolygon2d::new(
                    footprint
                        .iter()
                        .copied()
                        .map(crate::DVec2::from_array)
                        .collect::<Vec<_>>(),
                )
                .map_err(|_| CookError::InvalidGeometry)?,
            ),
            height_span: *height_span,
        },
    };
    Ok(DynamicObstacle {
        island: obstacle.island,
        shape,
        padding: obstacle.padding,
        active: obstacle.active,
    })
}
pub(super) fn import_work<V: SurfacePoint>(work: &PortableDirtyWork) -> Result<DirtyWork<V>> {
    Ok(DirtyWork {
        group: work.group,
        first_enqueued_tick: work.first_enqueued_tick,
        deferral_count: work.deferral_count,
        staged: work.staged.as_ref().map(import_replacement).transpose()?,
        footprints: work
            .footprints
            .iter()
            .map(import_obstacle)
            .collect::<Result<_>>()?,
        sheets: work.sheets.clone(),
    })
}
