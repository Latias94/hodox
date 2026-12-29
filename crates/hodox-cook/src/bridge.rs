//! Feature-gated translation between portable roots and runtime worlds.
//!
//! For a single installed asset, export and restore against the same [`CookedBundle`].
//! For streaming, choose a [`RootProductSource`] for each captured root. Keep the
//! returned bundles by stripped digest and pass the same [`BinaryBudget`] through
//! decoding and restoration. Each restored world receives fresh branch authority.
use crate::{
    BinaryBudget, CookError, CookedBundle, DVec3, TileGridSpec, TileKey, checkpoint::*,
    codec::Result,
};
use alloc::{boxed::Box, collections::BTreeMap, sync::Arc, vec::Vec};
use hodox::{
    IslandPose, IslandRecord, LogicalLink, LogicalTile, NavTile, NavWorld, NavWorldLogicalState,
    SurfacePoint, TilePackage, filter::OffMeshLinkPolicy, identity::*, seam::SeamProvenance,
};

mod budget;
mod conversion;
mod runtime;
use conversion::*;
pub(crate) use conversion::{Winding, cooked_nav_tile};

fn packages<V: SurfacePoint, const D: usize>(
    bundle: &CookedBundle<D>,
) -> Result<BTreeMap<TileAddress, TilePackage<V>>> {
    let mut packages: BTreeMap<_, TilePackage<V>> = BTreeMap::new();
    for (key, product) in &bundle.tiles {
        let tile = cooked_nav_tile::<V, D>(product, &bundle.profiles, Winding::Strict)?;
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

/// Explicit choice of product source for a single world root.
#[derive(Clone, Copy, Debug)]
pub enum RootProductSource<'a, const D: usize> {
    /// Capture a root with no mounted surfaces.
    Empty {
        /// Grid retained for later streaming.
        grid: TileGridSpec,
    },
    /// Verify the immutable products against an installed asset.
    Installed(&'a CookedBundle<D>),
    /// Assemble indexed runtime products with verifiable source witnesses.
    /// Original vertex indices identify runtime vertices. Sliced products requiring
    /// discarded cut-vertex lineage must use [`Self::Installed`].
    Runtime {
        /// Grid containing all mounted vertices.
        grid: TileGridSpec,
    },
}
/// Choose whether to persist a pending streaming decision.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CaptureScope {
    /// Only the cancellation root. Any candidate source is ignored.
    Committed,
    /// Include the pending candidate, requiring a matching source when present.
    Full,
}
/// Portable roots and their deduplicated immutable assets.
#[derive(Clone, Debug, PartialEq)]
pub struct PortableCapture<const D: usize> {
    /// Validated logical state.
    pub checkpoint: PortableCheckpoint,
    /// Assets indexed by stripped HODXBN digest.
    pub bundles: BTreeMap<[u8; 32], Arc<CookedBundle<D>>>,
}

fn export_root<V: SurfacePoint, const D: usize>(
    state: NavWorldLogicalState<V>,
    bundle: Option<&CookedBundle<D>>,
    binding: ProductBinding,
) -> Result<PortableCheckpoint> {
    let checkpoint = PortableCheckpoint {
        meta: WorldMetadata {
            dimension: D as u8,
            binding,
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
            .map(|(key, tile)| {
                Ok((
                    key,
                    export_tile(key, &tile, bundle.ok_or(CookError::InvalidReference)?)?,
                ))
            })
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
                        deferral_count: work.deferral_count,
                        footprints: work.footprints.into_iter().map(export_obstacle).collect(),
                        sheets: work.sheets,
                        staged: work.staged.as_ref().map(export_replacement),
                    },
                )
            })
            .collect(),
        provisional: None,
        area_overrides: state
            .area_overrides
            .into_iter()
            .map(|(key, entries)| (key, entries.to_vec()))
            .collect(),
    };
    if let Some(bundle) = bundle {
        verify_seams(&checkpoint, bundle)?;
    }
    Ok(checkpoint)
}

fn capture_root<V: SurfacePoint, const D: usize>(
    state: NavWorldLogicalState<V>,
    source: RootProductSource<'_, D>,
    bundles: &mut BTreeMap<[u8; 32], Arc<CookedBundle<D>>>,
) -> Result<PortableCheckpoint> {
    let (digest, bundle) = match source {
        RootProductSource::Empty { grid } => {
            return export_root::<V, D>(state, None, ProductBinding::Empty { grid });
        }
        RootProductSource::Installed(asset) => {
            let digest = asset.digest()?;
            (
                digest,
                bundles
                    .entry(digest)
                    .or_insert_with(|| Arc::new(asset.clone())),
            )
        }
        RootProductSource::Runtime { grid } => {
            let asset = runtime::assemble(&state, grid)?;
            let digest = asset.digest().map_err(|e| {
                if e == CookError::InvalidSeam {
                    CookError::MissingProvenance
                } else {
                    e
                }
            })?;
            (
                digest,
                bundles.entry(digest).or_insert_with(|| Arc::new(asset)),
            )
        }
    };
    export_root(state, Some(bundle), ProductBinding::Bundle { digest })
}
fn capture<V: SurfacePoint, const D: usize>(
    world: &NavWorld<V>,
    committed: RootProductSource<'_, D>,
    provisional: Option<RootProductSource<'_, D>>,
    scope: CaptureScope,
) -> Result<PortableCapture<D>> {
    let mut state = world.logical_state();
    let candidate = state.provisional.take();
    let mut bundles = BTreeMap::new();
    let mut checkpoint = capture_root(state, committed, &mut bundles)?;
    if scope == CaptureScope::Full {
        checkpoint.provisional = match (candidate, provisional) {
            (Some(after), Some(source)) => {
                Some(Box::new(capture_root(*after, source, &mut bundles)?))
            }
            (None, None) => None,
            _ => return Err(CookError::InvalidReference),
        };
    }
    checkpoint.validate()?;
    Ok(PortableCapture {
        checkpoint,
        bundles,
    })
}

fn export_tile<V: SurfacePoint, const D: usize>(
    (island, coord): TileAddress,
    tile: &LogicalTile<V>,
    bundle: &CookedBundle<D>,
) -> Result<PortableTileState> {
    let mut epoch = TileEpoch(0);
    let mut package_epochs = BTreeMap::new();
    let mut variant_edge_clearance = BTreeMap::new();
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
        if !product.edge_clearance_overrides().is_empty() {
            variant_edge_clearance.insert(id, product.edge_clearance_overrides().clone());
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
        variant_edge_clearance,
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
        let epoch = state.product_epoch(id).ok_or(CookError::InvalidReference)?;
        let edges = state.variant_edge_clearance.get(&id);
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
                        binding: link.binding.as_ref().map(import_link::<V>),
                    },
                )
            })
            .collect(),
        obstacles: checkpoint
            .obstacles
            .iter()
            .map(|(&id, obstacle)| Ok((id, import_obstacle(obstacle)?)))
            .collect::<Result<_>>()?,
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
        provisional: None,
        area_overrides: checkpoint
            .area_overrides
            .iter()
            .map(|(&key, entries)| (key, Arc::from(entries.as_slice())))
            .collect(),
    })
}

fn verify_seams<const D: usize>(root: &PortableCheckpoint, bundle: &CookedBundle<D>) -> Result<()> {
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
        let selected = |coord| -> Result<TileKey> {
            Ok(TileKey {
                island,
                coord,
                variant: root
                    .tiles
                    .get(&(island, coord))
                    .ok_or(CookError::InvalidReference)?
                    .variant,
            })
        };
        if source.tile_a != selected(binding.tile_a)?
            || source.tile_b != selected(binding.tile_b)?
            || source.edge_a != binding.edge_a
            || source.edge_b != binding.edge_b
            || source.seam != binding.seam
        {
            return Err(CookError::InvalidReference);
        }
    }
    Ok(())
}

fn restore<'a, V: SurfacePoint, const D: usize>(
    checkpoint: &PortableCheckpoint,
    resolve: impl Fn(&[u8; 32]) -> Option<&'a CookedBundle<D>>,
    mut budget: Option<&mut BinaryBudget>,
) -> Result<NavWorld<V>> {
    checkpoint.validate_budgeted(budget.as_deref_mut())?;
    if usize::from(checkpoint.meta.dimension) != D {
        return Err(CookError::InvalidReference);
    }
    let mut bind = |root: &PortableCheckpoint| {
        let asset = match root.meta.binding {
            ProductBinding::Empty { .. } => None,
            ProductBinding::Bundle { digest } => Some((
                digest,
                resolve(&digest).ok_or(CookError::BundleDigestMismatch)?,
            )),
        };
        if let Some(budget) = budget.as_deref_mut() {
            budget::charge_root::<V, D>(budget, root, asset.map(|(_, bundle)| bundle))?;
        }
        let products = if let Some((digest, bundle)) = asset {
            if digest != bundle.digest()? {
                return Err(CookError::BundleDigestMismatch);
            }
            verify_seams(root, bundle)?;
            packages(bundle)?
        } else {
            BTreeMap::new()
        };
        bind_root(root, &products)
    };
    let mut state = bind(checkpoint)?;
    state.provisional = checkpoint
        .provisional
        .as_deref()
        .map(bind)
        .transpose()?
        .map(Box::new);
    Ok(NavWorld::from_logical_state(state)?)
}

macro_rules! dimension {
    ($feat:literal, $dim:literal, $mount:ident, $export:ident, $restore:ident, $capture:ident, $portable:ident, $world:ty) => {
        /// Mount base selections, alternative packages, matching seams and authored links.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub fn $mount(bundle: &CookedBundle<$dim>) -> Result<$world> {
            mount(bundle)
        }
        /// Verify every mounted product and source seam against the bundle before capture.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub fn $export(world: &$world, bundle: &CookedBundle<$dim>) -> Result<PortableCheckpoint> {
            let binding = ProductBinding::Bundle {
                digest: bundle.digest()?,
            };
            let mut state = world.logical_state();
            let after = state.provisional.take();
            let mut checkpoint = export_root(state, Some(bundle), binding)?;
            checkpoint.provisional = after
                .map(|root| export_root(*root, Some(bundle), binding).map(Box::new))
                .transpose()?;
            checkpoint.validate()?;
            Ok(checkpoint)
        }
        /// Restore with fresh branch-local publication and decision authority.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub fn $restore(
            checkpoint: &PortableCheckpoint,
            bundle: &CookedBundle<$dim>,
        ) -> Result<$world> {
            if core::iter::once(checkpoint)
                .chain(checkpoint.provisional.as_deref())
                .any(|root| !matches!(root.meta.binding, ProductBinding::Bundle { .. }))
            {
                return Err(CookError::BundleDigestMismatch);
            }
            restore(checkpoint, |_| Some(bundle), None)
        }
        /// Capture the chosen roots and deduplicate their stripped bundle identities.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub fn $capture(
            world: &$world,
            committed: RootProductSource<'_, $dim>,
            provisional: Option<RootProductSource<'_, $dim>>,
            scope: CaptureScope,
        ) -> Result<PortableCapture<$dim>> {
            capture(world, committed, provisional, scope)
        }
        /// Verify asset identities and reconstruct each root against the shared stream budget.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub fn $portable(
            checkpoint: &PortableCheckpoint,
            bundles: &BTreeMap<[u8; 32], Arc<CookedBundle<$dim>>>,
            budget: &mut BinaryBudget,
        ) -> Result<$world> {
            restore(
                checkpoint,
                |digest| bundles.get(digest).map(Arc::as_ref),
                Some(budget),
            )
        }
    };
}
#[cfg(feature = "2d")]
dimension!(
    "2d",
    2,
    mount_bundle_2d,
    export_checkpoint_2d,
    restore_checkpoint_2d,
    capture_portable_2d,
    restore_portable_2d,
    hodox::NavWorld2d
);
#[cfg(feature = "3d")]
dimension!(
    "3d",
    3,
    mount_bundle_3d,
    export_checkpoint_3d,
    restore_checkpoint_3d,
    capture_portable_3d,
    restore_portable_3d,
    hodox::NavWorld3d
);
