//! Sparse policy is keyed by immutable selection, even while children are masked.
use super::*;
use crate::cow::DiffItem;
use alloc::collections::BTreeSet;

pub(super) type AreaOverrides = Arc<[(u32, NavAreaId)]>;

/// A logical face resolved against one immutable view, including masked faces.
#[derive(Debug, Clone, Copy)]
pub struct ResolvedSurface<'a, V> {
    /// Validated occupant, sheet and logical face.
    pub key: SurfaceKey,
    /// Visible geometry in the island frame.
    pub tile: &'a NavTile<V>,
    /// Triangle index within `tile`.
    pub face: u32,
    /// Authored source triangle.
    pub base: BaseFaceRef,
    /// Effective policy label.
    pub area: NavAreaId,
    /// Excluded pending a coupled rebuild.
    pub masked: bool,
}

impl<V: SurfacePoint> NavView<V> {
    /// Resolve the full logical identity against this occupant and visible geometry.
    pub fn resolve_surface(&self, key: SurfaceKey) -> Option<ResolvedSurface<'_, V>> {
        self.root.resolve_surface(key)
    }
    /// Effective area after resolving child provenance and runtime policy.
    pub fn effective_area(&self, key: SurfaceKey) -> Option<NavAreaId> {
        Some(self.resolve_surface(key)?.area)
    }
    /// Resolve a visible child to the immutable product that supplied it.
    pub fn base_face(&self, key: SurfaceKey) -> Option<BaseFaceRef> {
        Some(self.resolve_surface(key)?.base)
    }
    /// Effective label of an authored triangle, including inactive variants.
    pub fn base_face_area(&self, base: BaseFaceRef) -> Option<NavAreaId> {
        let tile = self
            .tile_package(base.product.tile_key())?
            .select(base.product.variant)?;
        Some(
            self.root
                .area_for_parent(base, *tile.areas().get(base.face as usize)?),
        )
    }
    /// Whether this face is covered by a pending safety mask.
    pub fn is_surface_masked(&self, key: SurfaceKey) -> bool {
        self.resolve_surface(key).is_some_and(|f| f.masked)
    }
    /// Visible triangle vertices in absolute world coordinates.
    pub fn surface_points(&self, key: SurfaceKey) -> Option<[V; 3]> {
        let f = self.resolve_surface(key)?;
        Some(
            f.tile
                .points(f.face)
                .map(|p| self.root.frame(key.island).local_to_world(p)),
        )
    }
    /// Immutable package, including every variant.
    pub fn tile_package(&self, key: TileKey) -> Option<&Arc<TilePackage<V>>> {
        Some(&self.root.mounted.get(&key)?.package)
    }
    /// Immutable selection before carving.
    pub fn selected_product(&self, key: TileKey) -> Option<&Arc<NavTile<V>>> {
        Some(self.root.mounted.get(&key)?.selected())
    }
    /// Number of tiles awaiting publication, including private staged results.
    pub fn dirty_tile_count(&self) -> usize {
        self.root.dirty.len()
    }
    /// Number of independent publication groups.
    pub fn dirty_group_count(&self) -> usize {
        self.root.dirty_group_count
    }
    /// Earliest retained enqueue tick among pending tiles.
    pub fn oldest_dirty_tick(&self) -> Option<u64> {
        self.root
            .dirty
            .values()
            .map(|w| w.first_enqueued_tick)
            .min()
    }
}

#[derive(Debug)]
pub(super) enum AreaEdit {
    Face(BaseFaceRef, Option<NavAreaId>),
    Surface(SurfaceKey, Option<NavAreaId>),
    Reset(TileProductKey),
}
#[derive(Default)]
struct PolicyEdit {
    reset: bool,
    faces: BTreeMap<u32, Option<NavAreaId>>,
}
impl<V> NavTransaction<V> {
    /// Relabel the current occupant's parent and all of its visible children.
    pub fn set_face_area(&mut self, base: BaseFaceRef, area: NavAreaId) {
        self.area_edits.push(AreaEdit::Face(base, Some(area)));
    }
    /// Restore the authored label for the current occupant's parent.
    pub fn clear_face_area(&mut self, base: BaseFaceRef) {
        self.area_edits.push(AreaEdit::Face(base, None));
    }
    /// Relabel the visible face's immutable parent. Commit checks the occupant
    /// and rejects a concurrent product replacement or selection change.
    /// Within one incarnation, a reused sheet and logical face ID identify
    /// the same surface. Assign fresh IDs to unrelated replacement geometry.
    pub fn set_surface_area(&mut self, surface: SurfaceKey, area: NavAreaId) {
        self.area_edits.push(AreaEdit::Surface(surface, Some(area)));
    }
    /// Restore the authored label with the same checks as [`Self::set_surface_area`].
    pub fn clear_surface_area(&mut self, surface: SurfaceKey) {
        self.area_edits.push(AreaEdit::Surface(surface, None));
    }
    /// Reset a variant's policy, discarding earlier edits to it in this transaction.
    pub fn clear_tile_area_overrides(&mut self, product: TileProductKey) {
        self.area_edits.push(AreaEdit::Reset(product));
    }
}
impl<V: SurfacePoint> NavSnapshot<V> {
    fn resolve_surface(&self, key: SurfaceKey) -> Option<ResolvedSurface<'_, V>> {
        if self.islands.get(&key.island)?.incarnation != key.incarnation {
            return None;
        }
        let coord = key.tile_key();
        let tile = self.tiles.get(&coord)?;
        let face = tile.resolve_face(key)?;
        let (base, area) = self.effective_face(coord, face);
        Some(ResolvedSurface {
            key,
            tile,
            face,
            base,
            area,
            masked: self.masked(coord, face),
        })
    }
    fn area_for_parent(&self, base: BaseFaceRef, authored: NavAreaId) -> NavAreaId {
        self.area_overrides
            .get(&base.product)
            .and_then(|entries| {
                entries
                    .binary_search_by_key(&base.face, |e| e.0)
                    .ok()
                    .map(|i| entries[i].1)
            })
            .unwrap_or(authored)
    }
    fn effective_face(&self, (island, coord): TileKey, face: u32) -> (BaseFaceRef, NavAreaId) {
        let m = &self.mounted[&(island, coord)];
        let face = m
            .overlay
            .as_ref()
            .and_then(TileReplacement::origins)
            .map_or(face, |o| o.parent(face).expect("validated child"));
        let base = BaseFaceRef {
            product: TileProductKey {
                island,
                coord,
                variant: m.variant,
            },
            face,
        };
        (
            base,
            self.area_for_parent(base, m.selected().areas()[face as usize]),
        )
    }
    pub(super) fn effective_area_by_index(&self, coord: TileKey, face: u32) -> NavAreaId {
        self.effective_face(coord, face).1
    }
    pub(super) fn apply_policy(
        &mut self,
        old: &Self,
        replaced: &BTreeSet<TileKey>,
        edits: Vec<AreaEdit>,
        variants: &BTreeMap<TileKey, TileVariantId>,
    ) -> Result<BTreeSet<TileKey>, TransactionError> {
        for &(island, coord) in replaced {
            let key = |variant| TileProductKey {
                island,
                coord,
                variant: TileVariantId(variant),
            };
            for (product, _) in old.area_overrides.range(key(0)..=key(u16::MAX)) {
                let prev = &old.mounted[&(island, coord)].package;
                if self
                    .islands
                    .get(&island)
                    .is_none_or(|r| r.incarnation != old.islands[&island].incarnation)
                    || self.mounted.get(&(island, coord)).is_none_or(|m| {
                        m.package.owner != prev.owner
                            || m.package.select(product.variant) != prev.select(product.variant)
                    })
                {
                    self.area_overrides.remove(product);
                }
            }
        }
        let mut policies = BTreeMap::<TileProductKey, PolicyEdit>::new();
        for edit in edits {
            let (base, area) = match edit {
                AreaEdit::Face(base, area) => (base, area),
                AreaEdit::Reset(product) => {
                    policies.insert(
                        product,
                        PolicyEdit {
                            reset: true,
                            ..Default::default()
                        },
                    );
                    continue;
                }
                AreaEdit::Surface(key, area) => {
                    let coord = key.tile_key();
                    if replaced.contains(&coord) || variants.contains_key(&coord) {
                        return Err(TransactionError::InvalidSurface);
                    }
                    let face = self
                        .resolve_surface(key)
                        .ok_or(TransactionError::InvalidSurface)?;
                    (face.base, area)
                }
            };
            policies
                .entry(base.product)
                .or_default()
                .faces
                .insert(base.face, area);
        }
        for (product, edit) in policies {
            let tile = self
                .mounted
                .get(&product.tile_key())
                .and_then(|m| m.package.select(product.variant))
                .ok_or(TransactionError::InvalidVariant)?;
            let mut entries = BTreeMap::new();
            if !edit.reset
                && let Some(prev) = self.area_overrides.get(&product)
            {
                entries.extend(prev.iter().copied());
            }
            for (face, area) in edit.faces {
                let authored = tile
                    .areas()
                    .get(face as usize)
                    .ok_or(TransactionError::InvalidBaseFace)?;
                if let Some(area) = area.filter(|a| a != authored) {
                    entries.insert(face, area);
                } else {
                    entries.remove(&face);
                }
            }
            if entries.is_empty() {
                self.area_overrides.remove(&product);
            } else {
                self.area_overrides
                    .insert(product, entries.into_iter().collect());
            }
        }
        let mut changed = BTreeSet::new();
        self.policy_diff(old, &mut changed);
        Ok(changed)
    }
    pub(super) fn policy_diff(&self, old: &Self, changed: &mut BTreeSet<TileKey>) {
        old.area_overrides.diff(&self.area_overrides, |item| {
            let (DiffItem::Added(k, _) | DiffItem::Removed(k, _) | DiffItem::Updated(k, _, _)) =
                item;
            changed.insert(k.tile_key());
        });
    }
}
