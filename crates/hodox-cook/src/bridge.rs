//! Feature-gated translation between portable roots and runtime worlds.
//!
//! Mount once at level load. Export against the same [`CookedBundle`] after
//! publishing edits. Restore checks the bundle digest before binding logical
//! products and mints fresh authority for the receiving branch.
use crate::{CookError, CookedBundle, DVec3, TileKey, checkpoint::*, codec::Result};
use alloc::{boxed::Box, collections::BTreeMap, sync::Arc, vec::Vec};
use hodox::{
    IslandPose, IslandRecord, LogicalLink, LogicalTile, NavTile, NavWorld, NavWorldLogicalState,
    SurfacePoint, TilePackage, filter::OffMeshLinkPolicy, identity::*, seam::SeamProvenance,
};

mod conversion;
use conversion::*;

fn packages<V: SurfacePoint, const D: usize>(
    bundle: &CookedBundle<D>,
) -> Result<BTreeMap<TileAddress, TilePackage<V>>> {
    let mut packages: BTreeMap<_, TilePackage<V>> = BTreeMap::new();
    for (key, product) in &bundle.tiles {
        let profile = bundle
            .profiles
            .get(product.profile_index as usize)
            .ok_or(CookError::InvalidReference)?;
        let tile = nav_tile::<V>(TileInput {
            vertices: product
                .vertices
                .iter()
                .map(|&value| point(crate::slicer::xyz(value)))
                .collect(),
            triangles: &product.triangles,
            areas: &product.areas,
            costs: product.area_costs,
            sheets: &product.sheets,
            faces: &product.logical_faces,
            profile: profile.profile,
            clearance: profile.wall_clearance,
        })?;
        let address = (key.island, key.coord);
        if key.variant.0 == 0 {
            packages.insert(address, TilePackage::new(Arc::new(tile)));
        } else {
            packages
                .get_mut(&address)
                .ok_or(CookError::InvalidReference)?
                .variants
                .insert(key.variant, Arc::new(tile));
        }
    }
    Ok(packages)
}

fn mount<V: SurfacePoint, const D: usize>(bundle: &CookedBundle<D>) -> Result<NavWorld<V>> {
    bundle.validate()?;
    let mut world = NavWorld::default();
    let mut transaction = world.begin_transaction();
    let mut previous = IslandId(0);
    for ((island, coord), package) in packages(bundle)? {
        if island != previous {
            transaction.mount_island(island, IslandPose::default());
            previous = island;
        }
        transaction.mount_tile_on_island(island, coord, package);
    }
    for seam in bundle
        .seams
        .values()
        .filter(|seam| seam.tile_a.variant.0 == 0 && seam.tile_b.variant.0 == 0)
    {
        transaction.register_seam_on_island(seam.tile_a.island, seam.to_binding());
    }
    world.commit(transaction)?;
    if let Some((last, _)) = bundle.links.last_key_value() {
        let mut state = world.logical_state();
        state.next_link_id = last.0.checked_add(1).ok_or(CookError::InvalidReference)?;
        state.links = bundle
            .links
            .keys()
            .map(|&id| {
                (
                    id,
                    LogicalLink {
                        policy: OffMeshLinkPolicy::Closed,
                        binding: None,
                        dormant: false,
                    },
                )
            })
            .collect();
        world = NavWorld::from_logical_state(state)?;
        let mut transaction = world.begin_transaction();
        for (&id, &desc) in &bundle.links {
            transaction.upsert_link(id, link_desc(desc), OffMeshLinkPolicy::Open);
        }
        world.commit(transaction)?;
    }
    Ok(world)
}

fn export<V: SurfacePoint, const D: usize>(
    state: NavWorldLogicalState<V>,
    bundle: &CookedBundle<D>,
    bundle_digest: [u8; 32],
) -> Result<PortableCheckpoint> {
    Ok(PortableCheckpoint {
        meta: WorldMetadata {
            dimension: D as u8,
            bundle_digest,
            origin: xyz(state.origin),
            topology: state.topology,
            pose: state.pose,
            admission: state.admission,
            next_link_id: state.next_link_id,
            next_group: state.next_group,
            connectivity_complete: state.connectivity_complete,
        },
        islands: state
            .islands
            .into_iter()
            .map(|(id, island)| {
                (
                    id,
                    PortableIsland {
                        incarnation: island.incarnation,
                        translation: xyz(island.pose.translation),
                        yaw_rad: island.pose.yaw_rad,
                        pose_revision: island.pose_revision,
                    },
                )
            })
            .collect(),
        retired_islands: state.retired_islands,
        tiles: state
            .tiles
            .into_iter()
            .map(|(key, tile)| Ok((key, export_tile(key, &tile, bundle)?)))
            .collect::<Result<_>>()?,
        seams: state.seams,
        links: state
            .links
            .into_iter()
            .map(|(id, link)| {
                (
                    id,
                    PortableLink {
                        policy: link.policy,
                        dormant: link.dormant,
                        binding: link.binding.map(export_link),
                    },
                )
            })
            .collect(),
        obstacles: state
            .obstacles
            .into_iter()
            .map(|(id, obstacle)| (id, export_obstacle(obstacle)))
            .collect(),
        face_masks: state
            .face_masks
            .into_iter()
            .map(|(key, faces)| (key, faces.to_vec()))
            .collect(),
        seam_masks: state.seam_masks,
        dirty_queue: state
            .dirty_queue
            .into_iter()
            .map(|(key, work)| {
                (
                    key,
                    PortableDirtyWork {
                        group: work.group,
                        first_enqueued_tick: work.first_enqueued_tick,
                        footprints: work.footprints.into_iter().map(export_obstacle).collect(),
                        sheets: work.sheets,
                        staged: work.staged.as_ref().map(export_replacement),
                    },
                )
            })
            .collect(),
        provisional: state
            .provisional
            .map(|candidate| export(*candidate, bundle, bundle_digest).map(Box::new))
            .transpose()?,
    })
}

fn export_tile<V: SurfacePoint, const D: usize>(
    (island, coord): TileAddress,
    tile: &LogicalTile<V>,
    bundle: &CookedBundle<D>,
) -> Result<PortableTileState> {
    let mut epoch = TileEpoch(0);
    let mut package_epochs = BTreeMap::new();
    let mut variant_overrides = BTreeMap::new();
    for (id, product) in core::iter::once((TileVariantId(0), &tile.package.base)).chain(
        tile.package
            .variants
            .iter()
            .map(|(&id, product)| (id, product)),
    ) {
        let key = TileKey {
            island,
            coord,
            variant: id,
        };
        let source = bundle.tiles.get(&key).ok_or(CookError::InvalidReference)?;
        let profile = bundle.profiles[source.profile_index as usize];
        if product.profile() != profile.profile
            || product.wall_convention() != profile.wall_clearance
            || product.triangles() != source.triangles
            || product.areas() != source.areas
            || product.cooked_costs() != &source.area_costs
            || product.sheets() != source.sheets
            || product.logical_faces() != source.logical_faces
            || !product.vertices().iter().copied().map(xyz).eq(source
                .vertices
                .iter()
                .copied()
                .map(crate::slicer::xyz))
        {
            return Err(CookError::InvalidReference);
        }
        if !product.overrides().is_empty() {
            variant_overrides.insert(id, product.overrides().clone());
        }
        if id == tile.variant {
            epoch = product.epoch();
        } else if id.0 != 0 || product.epoch().0 != 0 {
            package_epochs.insert(id, product.epoch());
        }
    }
    Ok(PortableTileState {
        variant: tile.variant,
        epoch,
        owner: tile.package.owner,
        package_epochs,
        variant_overrides,
        overlay: tile.overlay.as_ref().map(export_replacement),
    })
}

fn bind_tile<V: SurfacePoint>(
    package: &TilePackage<V>,
    state: &PortableTileState,
    masks: Option<&[u32]>,
) -> Result<LogicalTile<V>> {
    let selected = package
        .select(state.variant)
        .ok_or(CookError::InvalidReference)?;
    if state.overlay.is_none()
        && masks
            .and_then(<[u32]>::last)
            .is_some_and(|face| *face as usize >= selected.triangles().len())
    {
        return Err(CookError::InvalidReference);
    }
    if state
        .overlay
        .as_ref()
        .and_then(PortableReplacement::tile)
        .is_some_and(|tile| {
            tile.profile != selected.profile() || tile.wall_clearance != selected.wall_convention()
        })
    {
        return Err(CookError::InvalidReference);
    }
    let overlay = state
        .overlay
        .as_ref()
        .map(import_replacement::<V>)
        .transpose()?;
    let bind = |id| -> Result<Arc<NavTile<V>>> {
        let source = package.select(id).ok_or(CookError::InvalidReference)?;
        let epoch = if id == state.variant {
            state.epoch
        } else {
            state.package_epochs.get(&id).copied().unwrap_or_default()
        };
        let edges = state.variant_overrides.get(&id);
        if source.epoch() == epoch && edges.is_none() {
            return Ok(source.clone());
        }
        let mut product = source.as_ref().clone().with_epoch(epoch);
        if let Some(edges) = edges {
            product = with_clearance(product, edges)?;
        }
        Ok(Arc::new(product))
    };
    let mut mounted = TilePackage::new(bind(TileVariantId(0))?);
    mounted.owner = state.owner;
    for id in core::iter::once(state.variant).chain(state.package_epochs.keys().copied()) {
        if id.0 != 0 {
            mounted.variants.insert(id, bind(id)?);
        }
    }
    Ok(LogicalTile {
        package: Arc::new(mounted),
        variant: state.variant,
        overlay,
    })
}

fn bind_root<V: SurfacePoint>(
    checkpoint: &PortableCheckpoint,
    packages: &BTreeMap<TileAddress, TilePackage<V>>,
) -> Result<NavWorldLogicalState<V>> {
    let meta = checkpoint.meta;
    let tiles = checkpoint
        .tiles
        .iter()
        .map(|(&key, state)| {
            let package = packages.get(&key).ok_or(CookError::InvalidReference)?;
            let masks = checkpoint.face_masks.get(&key).map(Vec::as_slice);
            Ok((key, bind_tile(package, state, masks)?))
        })
        .collect::<Result<_>>()?;
    Ok(NavWorldLogicalState {
        origin: point(meta.origin),
        topology: meta.topology,
        pose: meta.pose,
        admission: meta.admission,
        next_link_id: meta.next_link_id,
        next_group: meta.next_group,
        connectivity_complete: meta.connectivity_complete,
        islands: checkpoint
            .islands
            .iter()
            .map(|(&id, island)| {
                (
                    id,
                    IslandRecord {
                        incarnation: island.incarnation,
                        pose: IslandPose {
                            translation: point(island.translation),
                            yaw_rad: island.yaw_rad,
                        },
                        pose_revision: island.pose_revision,
                    },
                )
            })
            .collect(),
        retired_islands: checkpoint.retired_islands.clone(),
        tiles,
        seams: checkpoint.seams.clone(),
        links: checkpoint
            .links
            .iter()
            .map(|(&id, link)| {
                (
                    id,
                    LogicalLink {
                        policy: link.policy,
                        dormant: link.dormant,
                        binding: link.binding.as_ref().map(import_link::<V>),
                    },
                )
            })
            .collect(),
        obstacles: checkpoint
            .obstacles
            .iter()
            .map(|(&id, &obstacle)| (id, import_obstacle(obstacle)))
            .collect(),
        face_masks: checkpoint
            .face_masks
            .iter()
            .map(|(&key, faces)| (key, Arc::from(faces.as_slice())))
            .collect(),
        seam_masks: checkpoint.seam_masks.clone(),
        dirty_queue: checkpoint
            .dirty_queue
            .iter()
            .map(|(&key, work)| Ok((key, import_work(work)?)))
            .collect::<Result<_>>()?,
        provisional: checkpoint
            .provisional
            .as_ref()
            .map(|candidate| bind_root(candidate, packages).map(Box::new))
            .transpose()?,
    })
}

fn verify_seams<const D: usize>(
    checkpoint: &PortableCheckpoint,
    bundle: &CookedBundle<D>,
) -> Result<()> {
    for root in core::iter::once(checkpoint).chain(checkpoint.provisional.as_deref()) {
        for (&(island, border), binding) in &root.seams {
            match binding.seam.provenance {
                SeamProvenance::ExplicitBorderContract(_) => continue,
                SeamProvenance::None => return Err(CookError::InvalidReference),
                SeamProvenance::SharedSourceEdge(_) | SeamProvenance::ContinuousSourceFace(_) => {}
            }
            let source = bundle
                .seams
                .get(&border)
                .ok_or(CookError::InvalidReference)?;
            // Root validation already established both tile references.
            let selected = |coord| TileKey {
                island,
                coord,
                variant: root.tiles[&(island, coord)].variant,
            };
            if source.tile_a != selected(binding.tile_a)
                || source.tile_b != selected(binding.tile_b)
                || source.edge_a != binding.edge_a
                || source.edge_b != binding.edge_b
                || source.seam != binding.seam
            {
                return Err(CookError::InvalidReference);
            }
        }
    }
    Ok(())
}

fn restore<V: SurfacePoint, const D: usize>(
    checkpoint: &PortableCheckpoint,
    bundle: &CookedBundle<D>,
) -> Result<NavWorld<V>> {
    checkpoint.validate()?;
    if usize::from(checkpoint.meta.dimension) != D {
        return Err(CookError::InvalidReference);
    }
    if checkpoint.meta.bundle_digest != bundle.digest()? {
        return Err(CookError::BundleDigestMismatch);
    }
    verify_seams(checkpoint, bundle)?;
    let packages = packages(bundle)?;
    Ok(NavWorld::from_logical_state(bind_root(
        checkpoint, &packages,
    )?)?)
}

macro_rules! dimension {
    ($dim:literal, $mount:ident, $export:ident, $restore:ident, $world:ty) => {
        /// Mount base selections, alternative packages, matching seams and authored links.
        pub fn $mount(bundle: &CookedBundle<$dim>) -> Result<$world> {
            mount(bundle)
        }
        /// Verify every mounted product and source seam against the bundle before capture.
        pub fn $export(world: &$world, bundle: &CookedBundle<$dim>) -> Result<PortableCheckpoint> {
            let checkpoint = export(world.logical_state(), bundle, bundle.digest()?)?;
            checkpoint.validate()?;
            verify_seams(&checkpoint, bundle)?;
            Ok(checkpoint)
        }
        /// Restore with fresh branch-local publication and decision authority.
        pub fn $restore(
            checkpoint: &PortableCheckpoint,
            bundle: &CookedBundle<$dim>,
        ) -> Result<$world> {
            restore(checkpoint, bundle)
        }
    };
}
#[cfg(feature = "2d")]
dimension!(
    2,
    mount_bundle_2d,
    export_checkpoint_2d,
    restore_checkpoint_2d,
    hodox::NavWorld2d
);
#[cfg(feature = "3d")]
dimension!(
    3,
    mount_bundle_3d,
    export_checkpoint_3d,
    restore_checkpoint_3d,
    hodox::NavWorld3d
);
