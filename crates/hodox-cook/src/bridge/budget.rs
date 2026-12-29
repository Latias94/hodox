//! Preflight reconstruction before hashing assets or building runtime indices.
//! These are conservative storage charges, independent of allocator reuse.
use super::*;
use crate::{AuthoredLink, CookedSeam, ProfileProduct, codec::tree_bytes};
use hodox::{
    NavSnapshot, PortalId, RegionalPortal, filter::NavAreaId, spatial::Aabb, wire::WireError,
};

struct Storage<'a>(&'a mut BinaryBudget);
impl Storage<'_> {
    fn array<T>(&mut self, count: usize) -> Result<()> {
        let bytes = count
            .checked_mul(size_of::<T>())
            .filter(|&n| n <= isize::MAX as usize)
            .ok_or(WireError::Overflow)?;
        Ok(self.0.charge(bytes as u64)?)
    }
    fn tree<T>(&mut self, count: usize) -> Result<()> {
        Ok(self.0.charge(tree_bytes::<T>(count)? as u64)?)
    }
    fn directory<K, V>(&mut self, map: &BTreeMap<K, V>) -> Result<()> {
        // Logical directory and reconstructed paged directory.
        self.tree::<(K, V)>(map.len())?;
        self.tree::<(K, V)>(map.len())
    }
    fn product<V>(&mut self, vertices: usize, faces: usize) -> Result<()> {
        self.array::<NavTile<V>>(1)?;
        self.array::<V>(vertices)?;
        self.array::<(
            [u32; 3],
            [Option<u32>; 3],
            SurfaceSheetId,
            LogicalFaceId,
            DVec3,
            NavAreaId,
            f64,
        )>(faces)?;
        // Face index, transient half-edges, bounds, two BVH nodes and regional labels.
        self.tree::<((SurfaceSheetId, LogicalFaceId), u32)>(faces)?;
        self.tree::<([u32; 2], u32)>(faces.checked_mul(3).ok_or(WireError::Overflow)?)?;
        self.array::<(Aabb<3>, [(Aabb<3>, [u32; 3]); 2], [usize; 4])>(faces)
    }
    fn portals(&mut self, count: usize) -> Result<()> {
        self.tree::<(PortalId, RegionalPortal)>(count.checked_mul(2).ok_or(WireError::Overflow)?)
    }
    fn seam(&mut self, seam: &hodox::seam::CanonicalSeam) -> Result<()> {
        for profile in [&seam.outgoing, &seam.incoming] {
            self.array::<[(f64, f64); 4]>(profile.knots().len())?;
        }
        Ok(())
    }
    fn footprint(&mut self, o: &PortableObstacle) -> Result<()> {
        if let PortableObstacleShape::Convex { footprint, .. } = &o.shape {
            // Imported vertices, sorted copy and convex hull scratch.
            self.array::<[[f64; 2]; 4]>(footprint.len())?;
        }
        Ok(())
    }
    fn obstacle(&mut self, o: &PortableObstacle) -> Result<()> {
        self.footprint(o)?;
        if let PortableObstacleShape::Convex { footprint, .. } = &o.shape {
            // Solid::new adds four axis supports. Each line holds three signed
            // rationals, each with two limb vectors. Charge spare Vec capacity
            // separately from live limbs at shape_intrudes' 512-word limit.
            type Rational = (bool, Vec<u64>, Vec<u64>);
            type Limbs = [[u64; 512]; 2];
            let sides = footprint.len().checked_add(4).ok_or(WireError::Overflow)?;
            self.array::<[[Rational; 3]; 2]>(sides)?;
            self.array::<[Limbs; 3]>(sides)?;
            // Clipping a triangle adds at most one point per half-space,
            // including the two height planes. Both clip buffers coexist.
            let points = sides.checked_add(5).ok_or(WireError::Overflow)?;
            self.array::<[[Rational; 2]; 4]>(points)?;
            self.array::<[[Limbs; 2]; 2]>(points)?;
        }
        Ok(())
    }
}

pub(super) fn charge_root<V: SurfacePoint, const D: usize>(
    budget: &mut BinaryBudget,
    root: &PortableCheckpoint,
    bundle: Option<&CookedBundle<D>>,
) -> Result<()> {
    let mut s = Storage(budget);
    s.array::<NavWorldLogicalState<V>>(1)?;
    s.array::<NavSnapshot<V>>(1 + usize::from(root.provisional.is_some()))?;
    if let Some(b) = bundle {
        // The stripped digest materializes the body and framed bytes. Every
        // product, even an unselected variant, goes through packages().
        s.array::<[ProfileProduct; 2]>(b.profiles.len())?;
        s.array::<[(OffMeshLinkId, AuthoredLink); 2]>(b.links.len())?;
        s.array::<[(u64, CookedSeam); 2]>(b.seams.len())?;
        s.tree::<(TileKey, TilePackage<V>)>(b.tiles.len())?;
        for seam in b.seams.values() {
            s.seam(&seam.seam)?;
        }
        for (key, t) in &b.tiles {
            s.array::<[crate::CookedTile<D>; 2]>(1)?;
            s.array::<[([f64; D], u64); 2]>(t.vertices.len())?;
            s.array::<[([u32; 3], NavAreaId, LogicalFaceId, SurfaceSheetId); 2]>(
                t.triangles.len(),
            )?;
            // Count malformed parallel arrays too, before digest validation.
            s.array::<u64>(t.vertex_sources.len())?;
            s.array::<NavAreaId>(t.areas.len())?;
            s.array::<LogicalFaceId>(t.logical_faces.len())?;
            s.array::<SurfaceSheetId>(t.sheets.len())?;
            s.product::<V>(t.vertices.len(), t.triangles.len())?;
            if let Some(tile) = root.tiles.get(&key.tile_key())
                && (tile.variant_edge_clearance.contains_key(&key.variant)
                    || tile.product_epoch(key.variant).is_some_and(|e| e.0 != 0))
            {
                s.product::<V>(t.vertices.len(), t.triangles.len())?;
            }
        }
    }
    s.directory(&root.islands)?;
    s.directory(&root.retired_islands)?;
    s.directory(&root.tiles)?;
    s.directory(&root.seams)?;
    s.directory(&root.links)?;
    s.directory(&root.obstacles)?;
    s.directory(&root.face_masks)?;
    s.tree::<((PortableSeamKey, u32), ())>(root.seam_masks.len())?;
    s.directory(&root.dirty_queue)?;
    s.directory(&root.area_overrides)?;
    for tile in root.tiles.values() {
        s.directory(&tile.package_epochs)?;
        for labels in tile.variant_edge_clearance.values() {
            s.directory(labels)?;
        }
    }
    for binding in root.seams.values() {
        s.seam(&binding.seam)?;
    }
    s.portals(root.seams.len())?;
    // Each surviving fragment rebuilds its own climb intervals from the source knots.
    for ((island, _), tile) in &root.tiles {
        if let Some(overlay) = &tile.overlay {
            for fragment in overlay.seams() {
                let source = root
                    .seams
                    .get(&(*island, fragment.border))
                    .ok_or(CookError::InvalidSeam)?;
                s.seam(&source.seam)?;
            }
        }
    }
    for link in root.links.values().filter_map(|l| l.binding.as_ref()) {
        for faces in &link.incident_faces {
            s.array::<SurfaceKey>(faces.len())?;
        }
        if link.state == LinkBindingState::Active {
            // A carved parent may contribute several visible children.
            let counts = link.incident_faces.each_ref().map(|faces| {
                if faces.iter().any(|f| {
                    root.tiles
                        .get(&f.tile_key())
                        .is_some_and(|t| t.overlay.is_some())
                }) {
                    MAX_ENDPOINT_INCIDENT_FACES
                } else {
                    faces.len()
                }
            });
            s.portals(counts[0] * counts[1])?;
        }
    }
    for o in root.obstacles.values() {
        s.obstacle(o)?;
    }
    for faces in root.face_masks.values() {
        s.array::<u32>(faces.len())?;
    }
    for entries in root.area_overrides.values() {
        s.array::<(u32, NavAreaId)>(entries.len())?;
    }
    for work in root.dirty_queue.values() {
        s.array::<hodox::DynamicObstacle<V>>(work.footprints.len())?;
        s.array::<SurfaceSheetId>(work.sheets.len())?;
        // Pending footprints reconstruct masks by bounds alone. Exact
        // intrusion checks use the registry already charged above.
        for o in &work.footprints {
            s.footprint(o)?;
        }
    }
    for r in root
        .tiles
        .values()
        .filter_map(|t| t.overlay.as_ref())
        .chain(root.dirty_queue.values().filter_map(|w| w.staged.as_ref()))
    {
        if let Some(t) = r.tile() {
            s.product::<V>(t.vertices.len(), t.triangles.len())?;
            s.directory(&t.edge_clearance)?;
            s.array::<u32>(t.triangles.len())?;
            s.array::<hodox::ReplacementSeam>(r.seams().len())?;
            s.portals(r.seams().len())?;
        }
    }
    Ok(())
}
