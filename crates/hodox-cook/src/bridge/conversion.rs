use super::*;
use crate::{AuthoredLink, CookedTile, ProfileProduct};
use alloc::vec::Vec;
use hodox::{
    DirtyWork, DynamicObstacle, LinkAnchor, OffMeshLinkDesc, ReplacementSeam, ResolvedLink,
    TileReplacement,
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
        edge_clearance: tile.overrides().clone(),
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
pub(super) fn export_replacement<V: SurfacePoint>(
    replacement: &TileReplacement<V>,
) -> PortableReplacement {
    match replacement {
        TileReplacement::FullyBlocked => PortableReplacement::FullyBlocked,
        TileReplacement::Inherited(tile) => PortableReplacement::Inherited(export_product(tile)),
        TileReplacement::Surface { tile, seams } => PortableReplacement::Surface {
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
        PortableReplacement::Inherited(tile) => TileReplacement::Inherited(import_product(tile)?),
        PortableReplacement::Surface { tile, seams } => TileReplacement::Surface {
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
        start: point(desc.start),
        end: point(desc.end),
        bidirectional: desc.bidirectional,
        cost_multiplier: desc.cost_multiplier,
        area: desc.area,
        tag: desc.tag,
        traversal: desc.traversal,
        max_snap_distance: desc.max_snap_distance,
    }
}
pub(super) fn export_link<V: SurfacePoint>(link: ResolvedLink<V>) -> PortableLinkBinding {
    let desc = link.desc;
    PortableLinkBinding {
        desc: AuthoredLink {
            start: xyz(desc.start),
            end: xyz(desc.end),
            bidirectional: desc.bidirectional,
            cost_multiplier: desc.cost_multiplier,
            area: desc.area,
            tag: desc.tag,
            traversal: desc.traversal,
            max_snap_distance: desc.max_snap_distance,
        },
        anchors: link.anchors.map(|anchor| match anchor {
            LinkAnchor::World(value) => PortableAnchor::World(xyz(value)),
            LinkAnchor::IslandLocal {
                island,
                point: value,
            } => PortableAnchor::IslandLocal {
                island,
                point: xyz(value),
            },
        }),
        faces: link.faces,
        local_points: link.local_points.map(xyz),
        points: link.points.map(xyz),
    }
}
pub(super) fn import_link<V: SurfacePoint>(link: &PortableLinkBinding) -> ResolvedLink<V> {
    ResolvedLink {
        desc: link_desc(link.desc),
        faces: link.faces,
        anchors: link.anchors.map(|anchor| match anchor {
            PortableAnchor::World(value) => LinkAnchor::World(point(value)),
            PortableAnchor::IslandLocal {
                island,
                point: value,
            } => LinkAnchor::IslandLocal {
                island,
                point: point(value),
            },
        }),
        local_points: link.local_points.map(point),
        points: link.points.map(point),
    }
}
pub(super) fn export_obstacle<V: SurfacePoint>(obstacle: DynamicObstacle<V>) -> PortableObstacle {
    PortableObstacle {
        min: xyz(obstacle.min),
        max: xyz(obstacle.max),
        padding: obstacle.padding,
        active: obstacle.active,
    }
}
pub(super) fn import_obstacle<V: SurfacePoint>(obstacle: PortableObstacle) -> DynamicObstacle<V> {
    DynamicObstacle {
        min: point(obstacle.min),
        max: point(obstacle.max),
        padding: obstacle.padding,
        active: obstacle.active,
    }
}
pub(super) fn import_work<V: SurfacePoint>(work: &PortableDirtyWork) -> Result<DirtyWork<V>> {
    Ok(DirtyWork {
        group: work.group,
        first_enqueued_tick: work.first_enqueued_tick,
        staged: work.staged.as_ref().map(import_replacement).transpose()?,
        footprints: work
            .footprints
            .iter()
            .copied()
            .map(import_obstacle)
            .collect(),
        sheets: work.sheets.clone(),
    })
}
