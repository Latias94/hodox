use super::*;
use crate::CookedSeam;
use alloc::collections::BTreeSet;
use hodox::seam::{CanonicalSeam, SeamHeightProfile, SeamProvenance};

/// Canonical side order. Offsets increase along the other coordinate axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum BorderSide {
    /// Minimum X.
    West,
    /// Maximum X.
    East,
    /// Minimum Y.
    South,
    /// Maximum Y.
    North,
}

/// A single exposed walkable cell edge on a tile boundary.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TileBorderWitness2d {
    /// Stable global edge contract, including the island namespace.
    pub border_id: u64,
    /// Boundary of the owning tile.
    pub side: BorderSide,
    /// Cell offset along the side from the lower coordinate.
    pub edge_index: u32,
    /// Persistent face name in the local product.
    pub face: LogicalFaceId,
    /// Directed triangle edge, from zero through two.
    pub edge: u8,
    /// Global grid endpoints in triangle order.
    pub vertices: [[f64; 2]; 2],
    /// Vertical span occupied by the agent, in world units.
    pub interval: [f64; 2],
    /// Traversal area on this side.
    pub area: NavAreaId,
    /// Planar sheet within the layer.
    pub sheet: SurfaceSheetId,
}

fn border_id(
    result: &TileBakeResult2d,
    side: BorderSide,
    offset: usize,
    vertices: [[f64; 2]; 2],
) -> Result<u64> {
    let size = result.resolution;
    let (axis, high) = match side {
        BorderSide::West => (0, false),
        BorderSide::East => (0, true),
        BorderSide::South => (1, false),
        BorderSide::North => (1, true),
    };
    if offset >= size[1 - axis] {
        return Err(CookError::InvalidSeam);
    }
    // Bind the claimed slot to the directed product edge as well. Swapping
    // two (side, offset, ID) triples must not move a contract to a new edge.
    let along = 1 - axis;
    let indices = if matches!(side, BorderSide::West | BorderSide::North) {
        [offset + 1, offset]
    } else {
        [offset, offset + 1]
    };
    for (v, i) in vertices.into_iter().zip(indices) {
        let plane = if i == size[along] {
            result.bounds[along][1]
        } else {
            zero(result.bounds[along][0] + result.pitch[along] * i as f64)
        };
        if v[axis] != result.bounds[axis][usize::from(high)] || v[along] != plane {
            return Err(CookError::InvalidSeam);
        }
    }
    let coords = [result.coord.0, result.coord.1];
    let line = (i64::from(coords[axis]) + i64::from(high)) * size[axis] as i64;
    let edge = i64::from(coords[1 - axis]) * size[1 - axis] as i64 + offset as i64;
    let mut bytes = [0; 25];
    bytes[..8].copy_from_slice(&result.layer_id.to_le_bytes());
    bytes[8] = axis as u8;
    bytes[9..17].copy_from_slice(&line.to_le_bytes());
    bytes[17..].copy_from_slice(&edge.to_le_bytes());
    let digest = blake3::hash(&bytes);
    Ok(u64::from_le_bytes(
        digest.as_bytes()[..8].try_into().unwrap(),
    ))
}

pub(super) fn collect(
    result: &TileBakeResult2d,
    tile: &CookedTile2d,
    points: &[mesh::Point],
) -> Result<Vec<TileBorderWitness2d>> {
    let size = result.resolution;
    let mut borders = Vec::new();
    for (f, t) in tile.triangles.iter().enumerate() {
        for s in 0..3 {
            let pair = [t[s] as usize, t[(s + 1) % 3] as usize];
            let [a, b] = pair.map(|i| points[i]);
            let Some(axis) = (0..2).find(|&k| a[k] == b[k] && (a[k] == 0 || a[k] == size[k]))
            else {
                continue;
            };
            let along = 1 - axis;
            if a[along].abs_diff(b[along]) != 1 {
                return Err(CookError::InvalidSeam);
            }
            let offset = a[along].min(b[along]);
            let side = match (axis, a[axis] == 0) {
                (0, true) => BorderSide::West,
                (0, false) => BorderSide::East,
                (_, true) => BorderSide::South,
                (_, false) => BorderSide::North,
            };
            let vertices = pair.map(|i| tile.vertices[i]);
            borders.push(TileBorderWitness2d {
                border_id: border_id(result, side, offset, vertices)?,
                side,
                edge_index: offset as u32,
                face: tile.logical_faces[f],
                edge: s as u8,
                vertices,
                interval: [0., result.profile.height()],
                area: tile.areas[f],
                sheet: tile.sheets[f],
            });
        }
    }
    borders.sort_unstable_by_key(|b| (b.side, b.edge_index));
    Ok(borders)
}

struct Endpoint<'a> {
    key: TileKey,
    profile: AgentProfile,
    edge: (u32, u8),
    witness: &'a TileBorderWitness2d,
}

fn join(a: Endpoint<'_>, b: Endpoint<'_>) -> Result<CookedSeam> {
    use BorderSide::*;
    let (x, y) = (a.key.coord, b.key.coord);
    let (p, q) = (a.witness, b.witness);
    let mates = match (p.side, q.side) {
        (East, West) => x.0.checked_add(1) == Some(y.0) && x.1 == y.1,
        (North, South) => x.1.checked_add(1) == Some(y.1) && x.0 == y.0,
        _ => false,
    };
    if !mates || a.key.island != b.key.island || p.edge_index != q.edge_index {
        return Err(CookError::BorderIdentityConflict);
    }
    if a.profile != b.profile
        || p.sheet != q.sheet
        || !(0..2).all(|i| p.vertices[i].map(f64::to_bits) == q.vertices[1 - i].map(f64::to_bits))
    {
        return Err(CookError::InvalidSeam);
    }
    let heights = SeamHeightProfile::flat(0.).ok_or(CookError::InvalidSeam)?;
    Ok(CookedSeam {
        tile_a: a.key,
        edge_a: a.edge,
        tile_b: b.key,
        edge_b: b.edge,
        seam: CanonicalSeam {
            border: p.border_id,
            interval: [0., 1.],
            sheet: p.sheet,
            provenance: SeamProvenance::ExplicitBorderContract(p.border_id),
            outgoing: heights.clone(),
            incoming: heights,
        },
    })
}

/// Match reciprocal witnesses in any input order. Unpaired edges stay walls.
/// Hash collisions and duplicate claims fail closed, including across islands.
/// The result can be used directly as the bundle's seam directory.
pub fn reconcile_tilemap_seams_2d(
    results: &[TileBakeResult2d],
) -> Result<BTreeMap<u64, CookedSeam>> {
    let mut seen = BTreeSet::new();
    let mut pending = BTreeMap::<u64, Endpoint<'_>>::new();
    let mut seams = BTreeMap::new();
    for result in results {
        let key = result.key();
        if !seen.insert(key) {
            return Err(CookError::InvalidSeam);
        }
        let Some(tile) = &result.tile else {
            if !result.borders.is_empty() {
                return Err(CookError::InvalidSeam);
            }
            continue;
        };
        let mut indices = BTreeMap::new();
        for (i, &face) in tile.logical_faces.iter().enumerate() {
            if indices.insert(face, i).is_some() {
                return Err(CookError::InvalidReference);
            }
        }
        let mut edges = BTreeSet::new();
        let mut slots = BTreeSet::new();
        for w in &result.borders {
            let id = border_id(result, w.side, w.edge_index as usize, w.vertices)?;
            if id != w.border_id
                || !edges.insert((w.face, w.edge))
                || !slots.insert((w.side, w.edge_index))
            {
                return Err(CookError::InvalidSeam);
            }
            if seams.contains_key(&id) {
                return Err(CookError::BorderIdentityConflict);
            }
            let &f = indices.get(&w.face).ok_or(CookError::InvalidReference)?;
            let t = tile.triangles.get(f).ok_or(CookError::InvalidReference)?;
            if w.edge >= 3
                || tile.areas.get(f) != Some(&w.area)
                || tile.sheets.get(f) != Some(&w.sheet)
                || w.interval != [0., result.profile.height()]
                || !(0..2).all(|i| {
                    tile.vertices.get(t[(usize::from(w.edge) + i) % 3] as usize)
                        == Some(&w.vertices[i])
                })
            {
                return Err(CookError::InvalidSeam);
            }
            let endpoint = Endpoint {
                key,
                profile: result.profile,
                edge: (f as u32, w.edge),
                witness: w,
            };
            if let Some(peer) = pending.remove(&id) {
                let seam = if peer.key < key {
                    join(peer, endpoint)?
                } else {
                    join(endpoint, peer)?
                };
                seams.insert(id, seam);
            } else {
                pending.insert(id, endpoint);
            }
        }
    }
    Ok(seams)
}

/// Stage one replacement or removal and all its incident reciprocal seams.
/// Commit the transaction once. A nonzero layer must have a mounted island.
/// The runtime revokes all previous incident seams on replacement. For adjacent
/// edits, call [`apply_tilemap_tiles_2d`] once for the whole batch.
///
/// ```
/// use hodox_cook::{apply_tilemap_tile_2d, compile_tilemap_2d_tile,
///     reconcile_tilemap_seams_2d, TileGridSpec, TilemapChunk2d, TilemapMeshMode};
/// use hodox_cook::hodox::{NavWorld2d, filter::{AREA_COUNT, NavAreaId},
///     identity::{AgentProfile, TileCoord, WallClearanceConvention}};
/// let chunk = TilemapChunk2d {
///     coord: TileCoord(0, 0), width: 2, height: 2, cell_size: [1.; 2],
///     cells: vec![Some(NavAreaId::DEFAULT); 4], layer_id: 0,
///     profile: AgentProfile::humanoid_default(), area_costs: [1.; AREA_COUNT],
///     wall_clearance: WallClearanceConvention::SolidBoundary,
/// };
/// let grid = TileGridSpec::origin_zero(2.);
/// let tile = compile_tilemap_2d_tile(&chunk, grid, TilemapMeshMode::PerCell).unwrap();
/// let seams = reconcile_tilemap_seams_2d(core::slice::from_ref(&tile)).unwrap();
/// let mut world = NavWorld2d::default();
/// let mut tx = world.begin_transaction();
/// apply_tilemap_tile_2d(&mut tx, &tile, &seams).unwrap();
/// world.commit(tx).unwrap();
/// ```
#[cfg(feature = "2d")]
pub fn apply_tilemap_tile_2d(
    tx: &mut hodox::NavTransaction<verim::DVec2>,
    result: &TileBakeResult2d,
    seams: &BTreeMap<u64, CookedSeam>,
) -> Result<()> {
    let key = result.key();
    let incident: Vec<_> = seams
        .values()
        .filter(|s| s.tile_a == key || s.tile_b == key)
        .cloned()
        .collect();
    apply_tilemap_tiles_2d(tx, &[result], &incident)
}

/// Stage all dirty chunks, then register each incident reciprocal seam once.
/// Supply the reconciled seams for the new products and retained neighbors.
/// Commit once after success. Discard the transaction on error.
#[cfg(feature = "2d")]
pub fn apply_tilemap_tiles_2d(
    tx: &mut hodox::NavTransaction<verim::DVec2>,
    tiles: &[&TileBakeResult2d],
    seams: &[CookedSeam],
) -> Result<()> {
    let mut edited = BTreeSet::new();
    for result in tiles {
        let key = result.key();
        if !edited.insert(key) {
            return Err(CookError::InvalidReference);
        }
        if let Some(tile) = &result.tile {
            let profile = ProfileProduct {
                profile: result.profile,
                wall_clearance: result.wall_clearance,
            };
            let nav = crate::bridge::cooked_nav_tile::<verim::DVec2, 2>(
                tile,
                &[profile],
                crate::bridge::Winding::Strict,
            )?;
            tx.mount_tile_on_island(key.island, key.coord, nav);
        } else {
            tx.unmount_tile_on_island(key.island, key.coord);
        }
    }
    let mut incident = BTreeMap::new();
    for seam in seams {
        if edited.contains(&seam.tile_a) || edited.contains(&seam.tile_b) {
            if seam.tile_a.island != seam.tile_b.island {
                return Err(CookError::InvalidSeam);
            }
            if incident
                .insert(seam.seam.border, seam)
                .is_some_and(|old| old != seam)
            {
                return Err(CookError::BorderIdentityConflict);
            }
        }
    }
    for seam in incident.into_values() {
        tx.register_seam_on_island(seam.tile_a.island, seam.to_binding());
    }
    Ok(())
}
