use super::*;
use crate::{hash::CanonicalHasher, math::canonicalize_f64, seam::SeamProvenance};

impl CanonicalHasher {
    fn number(&mut self, value: u64) {
        self.field(&value.to_le_bytes());
    }
    fn scalar(&mut self, value: f64) {
        self.number(canonicalize_f64(value).to_bits());
    }
    fn point(&mut self, value: impl SurfacePoint) {
        for v in value.xyz().to_array() {
            self.scalar(v);
        }
    }
    fn coord(&mut self, c: TileCoord) {
        self.field(&c.0.to_le_bytes());
        self.field(&c.1.to_le_bytes());
    }
    pub(super) fn key(&mut self, k: SurfaceKey) {
        self.number(k.island.0);
        self.number(k.incarnation.0);
        self.coord(k.tile);
        self.number(k.sheet.0.into());
        self.number(k.face.0);
    }
    fn profile(&mut self, p: AgentProfile) {
        for v in [p.radius(), p.height(), p.max_climb(), p.max_slope_rad()] {
            self.scalar(v);
        }
    }
    pub(super) fn tile<V: SurfacePoint>(&mut self, t: &NavTile<V>) {
        self.number(t.epoch().0);
        self.profile(t.profile());
        self.field(&[t.wall_convention() as u8]);
        self.number(t.edge_clearance_overrides().len() as u64);
        for (&(face, side), &c) in t.edge_clearance_overrides() {
            self.number(face.into());
            self.field(&[side, c as u8]);
        }
        self.number(t.vertices().len() as u64);
        for &v in t.vertices() {
            self.point(v);
        }
        self.number(t.triangles().len() as u64);
        for (i, (tri, area)) in t.triangles().iter().zip(t.areas()).enumerate() {
            self.number(t.sheets()[i].0.into());
            self.number(t.logical_faces()[i].0);
            for v in tri {
                self.field(&v.to_le_bytes());
            }
            self.field(&[area.index() as u8]);
        }
        for &c in t.cooked_costs() {
            self.scalar(c);
        }
    }
    fn replacement<V: SurfacePoint>(&mut self, r: &TileReplacement<V>) {
        match r.origins() {
            None => self.field(&[0]),
            Some(ReplacementFaceOrigins::Identity) => self.field(&[1]),
            Some(ReplacementFaceOrigins::Parents(parents)) => {
                self.field(&[2]);
                self.number(parents.len() as u64);
                for &parent in parents.iter() {
                    self.number(parent.into());
                }
            }
        }
        match r {
            TileReplacement::FullyBlocked => self.field(&[0]),
            TileReplacement::Inherited { tile, .. } => {
                self.field(&[1]);
                self.tile(tile);
            }
            TileReplacement::Surface { tile, seams, .. } => {
                self.field(&[2]);
                self.tile(tile);
                self.number(seams.len() as u64);
                for s in seams {
                    self.number(s.border);
                    for t in s.interval {
                        self.scalar(t);
                    }
                    self.number(s.edge.0.into());
                    self.field(&[s.edge.1]);
                }
            }
        }
    }
    pub(super) fn obstacle<V: SurfacePoint>(&mut self, o: &DynamicObstacle<V>) {
        self.number(o.island.0);
        match &o.shape {
            ObstacleShape::Aabb { min, max } => {
                self.field(&[0]);
                self.point(*min);
                self.point(*max);
            }
            ObstacleShape::Obb {
                center,
                half_extents,
                yaw_rad,
            } => {
                self.field(&[1]);
                self.point(*center);
                self.point(*half_extents);
                self.scalar(*yaw_rad);
            }
            ObstacleShape::Convex {
                footprint,
                height_span,
            } => {
                self.field(&[2]);
                self.number(footprint.vertices().len() as u64);
                for v in footprint.vertices() {
                    self.scalar(v.x);
                    self.scalar(v.y);
                }
                for &y in height_span {
                    self.scalar(y);
                }
            }
        }
        self.scalar(o.padding);
        self.field(&[o.active as u8]);
    }
    pub(super) fn binding(&mut self, b: &SeamBinding) {
        let s = &b.seam;
        self.number(s.border);
        for (coord, (face, side)) in [(b.tile_a, b.edge_a), (b.tile_b, b.edge_b)] {
            self.coord(coord);
            self.field(&face.to_le_bytes());
            self.field(&[side]);
        }
        self.number(s.sheet.0.into());
        for t in s.interval {
            self.scalar(t);
        }
        let (kind, id) = match s.provenance {
            SeamProvenance::None => (0, 0),
            SeamProvenance::SharedSourceEdge(id) => (1, id),
            SeamProvenance::ContinuousSourceFace(id) => (2, id),
            SeamProvenance::ExplicitBorderContract(id) => (3, id),
        };
        self.field(&[kind]);
        self.number(id);
        for profile in [&s.outgoing, &s.incoming] {
            self.number(profile.knots().len() as u64);
            for &(t, y) in profile.knots() {
                self.scalar(t);
                self.scalar(y);
            }
        }
    }
    pub(super) fn resolved_link<V: SurfacePoint>(&mut self, link: &ResolvedLink<V>) {
        let d = link.desc;
        self.field(&[link.state as u8]);
        self.field(&[d.bidirectional as u8, d.area.index() as u8]);
        self.scalar(d.cost_multiplier);
        self.scalar(d.max_snap_distance);
        self.field(&d.tag.to_le_bytes());
        self.field(&d.traversal.0.to_le_bytes());
        for anchor in [d.start, d.end] {
            self.point(anchor.parts().1);
            let island = anchor.parts().0;
            self.field(&[island.is_some() as u8]);
            if let Some(id) = island {
                self.number(id.0);
            }
        }
        for profile in link.profiles {
            self.field(&[profile.is_some() as u8]);
            if let Some(p) = profile {
                self.profile(p);
            }
        }
        for (faces, point) in link.incident_faces.iter().zip(link.local_points) {
            self.number(faces.len() as u64);
            for &key in faces.iter() {
                self.key(key);
            }
            self.point(point);
        }
    }
}
impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn digest(&self, domain: &str) -> [u8; 32] {
        let mut h = CanonicalHasher::new(domain);
        h.point(self.origin);
        h.field(&[self.incomplete as u8]);
        for v in [
            self.next_link,
            self.topology.0,
            self.pose.0,
            self.admission.0,
        ] {
            h.number(v);
        }
        h.number(self.islands.len() as u64);
        for (&id, r) in self.islands.iter() {
            h.number(id.0);
            h.number(r.incarnation.0);
            h.number(r.pose_revision.0);
            h.point(r.pose.translation);
            h.scalar(r.pose.yaw_rad);
        }
        h.number(self.retired.len() as u64);
        for (id, inc) in self.retired.iter() {
            h.number(id.0);
            h.number(inc.0);
        }
        h.number(self.tiles.len() as u64);
        for (&coord, mounted) in self.mounted.iter() {
            h.number(coord.0.0);
            h.coord(coord.1);

            h.number(mounted.variant.0.into());
            h.field(&[mounted.overlay.is_some() as u8]);
            if let Some(r) = &mounted.overlay {
                h.replacement(r);
            }
            let package = &mounted.package;
            h.tile(&package.base);
            h.number(package.variants.len() as u64);
            for (&variant, product) in &package.variants {
                h.number(variant.0.into());
                h.tile(product);
            }
            if let Some(owner) = package.owner {
                h.field(&[1]);
                h.number(owner.region);
                h.number(owner.instance);
                h.number(owner.generation);
            } else {
                h.field(&[0]);
            }
        }
        h.number(self.area_overrides.len() as u64);
        for (key, entries) in self.area_overrides.iter() {
            h.number(key.island.0);
            h.coord(key.coord);
            h.number(key.variant.0.into());
            h.number(entries.len() as u64);
            for &(face, area) in entries.iter() {
                h.number(face.into());
                h.field(&[area.index() as u8]);
            }
        }
        h.number(self.seams.len() as u64);
        for (&(island, _), b) in self.seams.iter() {
            h.number(island.0);
            h.binding(b);
        }
        h.number(self.links.len() as u64);
        for (&id, &policy) in self.links.iter() {
            h.number(id.0);
            h.field(&[policy as u8]);
            let link = self.resolved.get(&id);
            h.field(&[link.is_some() as u8]);
            if let Some(l) = link {
                h.resolved_link(l);
                for point in l.points {
                    h.point(point);
                }
            }
        }
        h.number(self.obstacles.len() as u64);
        for (&id, o) in self.obstacles.iter() {
            h.number(id.0);
            h.obstacle(o);
        }
        h.number(self.masks.len() as u64);
        for (&coord, faces) in self.masks.iter() {
            h.number(coord.0.0);
            h.coord(coord.1);
            h.number(faces.len() as u64);
            for &face in faces.iter() {
                h.number(face.into());
            }
        }
        // The mask derives from face exclusions and coupled sheet coverage.
        // Include its effective fragment identities for checkpoint comparison.
        h.number(self.seam_masks.len() as u64);
        for &((island, border), part) in self.seam_masks.keys() {
            h.number(island.0);
            h.number(border);
            h.number(part.into());
        }
        h.number(self.next_group);
        h.number(self.dirty.len() as u64);
        for (&(island, coord), p) in self.dirty.iter() {
            h.number(island.0);
            h.coord(coord);
            h.number(p.group.0);
            h.number(p.first_enqueued_tick);
            h.number(p.deferral_count);
            h.number(p.footprints.len() as u64);
            for o in &p.footprints {
                h.obstacle(o);
            }
            h.number(p.sheets.len() as u64);
            for sheet in &p.sheets {
                h.number(sheet.0.into());
            }
            h.field(&[p.staged.is_some() as u8]);
            if let Some(tile) = &p.staged {
                h.replacement(tile);
            }
        }
        h.field(&[self.provisional.is_some() as u8]);
        if let Some(gate) = &self.provisional {
            // The visible fields above are the exact cancellation root.
            h.field(&gate.after.digest(domain));
        }
        h.finish()
    }
}
