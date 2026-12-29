//! Build a product directory from immutable indexed runtime inputs.
use super::*;
use crate::{CookedSeam, CookedTile, ProfileProduct, slicer::edge_id};

pub(super) fn assemble<V: SurfacePoint, const D: usize>(
    state: &NavWorldLogicalState<V>,
    grid: TileGridSpec,
) -> Result<CookedBundle<D>> {
    grid.validate().map_err(|_| CookError::GridMismatch)?;
    if state.tiles.is_empty() {
        return Err(CookError::InvalidReference);
    }
    let mut seams = BTreeMap::new();
    for (&(island, border), binding) in &state.seams {
        let product = |coord| -> Result<TileKey> {
            Ok(TileKey {
                island,
                coord,
                variant: state
                    .tiles
                    .get(&(island, coord))
                    .ok_or(CookError::InvalidReference)?
                    .variant,
            })
        };
        let seam = CookedSeam {
            tile_a: product(binding.tile_a)?,
            tile_b: product(binding.tile_b)?,
            edge_a: binding.edge_a,
            edge_b: binding.edge_b,
            seam: binding.seam.clone(),
        };
        if seams.insert(border, seam).is_some() {
            return Err(CookError::BorderIdentityConflict);
        }
    }
    // NavTile retains indexed source vertices but no cut-vertex lineage. A
    // continuous-face cut needs the installed asset. Preserve authored border
    // contracts verbatim and let HODXBN verify any shared indexed edge.
    if seams.values().any(|s| {
        matches!(
            s.seam.provenance,
            SeamProvenance::None | SeamProvenance::ContinuousSourceFace(_)
        )
    }) {
        return Err(CookError::MissingProvenance);
    }
    let mut tiles = BTreeMap::new();
    let mut profiles = Vec::new();
    for (&(island, coord), tile) in &state.tiles {
        for (variant, product) in core::iter::once((TileVariantId(0), &tile.package.base))
            .chain(tile.package.variants.iter().map(|(&id, t)| (id, t)))
        {
            let vertices: Vec<[f64; D]> = product
                .vertices()
                .iter()
                .map(|&v| {
                    let p = xyz(v);
                    core::array::from_fn(|axis| if D == 2 && axis == 1 { p[2] } else { p[axis] })
                })
                .collect();
            grid.check_cell(coord, &vertices)?;
            let profile_index =
                u32::try_from(profiles.len()).map_err(|_| CookError::InvalidReference)?;
            profiles.push(ProfileProduct {
                profile: product.profile(),
                wall_clearance: product.wall_convention(),
            });
            tiles.insert(
                TileKey {
                    island,
                    coord,
                    variant,
                },
                CookedTile {
                    profile_index,
                    vertex_sources: (0..vertices.len() as u32).map(|i| edge_id(i, i)).collect(),
                    vertices,
                    triangles: product.triangles().to_vec(),
                    areas: product.areas().to_vec(),
                    area_costs: *product.cooked_costs(),
                    logical_faces: product.logical_faces().to_vec(),
                    sheets: product.sheets().to_vec(),
                },
            );
        }
    }
    let mut canonical = profiles.clone();
    canonical.sort_unstable_by_key(|p| p.key());
    canonical.dedup();
    for product in tiles.values_mut() {
        let profile = profiles[product.profile_index as usize];
        product.profile_index = canonical
            .binary_search_by_key(&profile.key(), |p| p.key())
            .map_err(|_| CookError::InvalidReference)? as u32;
    }
    Ok(CookedBundle {
        grid,
        profiles: canonical,
        tiles,
        seams,
        links: BTreeMap::new(),
        debug_symbols: None,
    })
}
