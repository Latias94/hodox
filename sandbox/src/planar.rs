use super::*;
use hodox::seam::SeamBinding;
use hodox_cook::{RawMesh2d, TileGridSpec};

pub struct Yard {
    pub world: NavWorld2d,
    seam: SeamBinding,
}

#[derive(Clone, Default)]
pub struct Edits {
    boxes: Vec<(ObstacleId, P)>,
    next: u64,
    due: u64,
    phase: &'static str,
    delta: Vec<String>,
}

impl Edits {
    fn record(&mut self, publication: NavPublication) {
        self.delta = publication
            .delta
            .portals
            .iter()
            .map(|change| {
                let (kind, edge) = match change {
                    PortalChange::Added(p) => ("Added", p),
                    PortalChange::Removed(p) => ("Removed", p),
                    PortalChange::Updated(_, p) => ("Updated", p),
                };
                format!("{kind}  T{} → T{}", edge.from.tile.0, edge.to.tile.0)
            })
            .collect();
    }
}

impl Yard {
    pub fn new(siege: bool) -> Self {
        // Two authored quads share a source edge. Reuse its cooked binding only
        // when the selected product actually reaches that edge.
        let b = RawMesh2d {
            vertices: vec![[0., 0.], [8., 0.], [8., 8.], [0., 8.], [16., 0.], [16., 8.]],
            triangles: vec![[0, 1, 2], [0, 2, 3], [1, 4, 5], [1, 5, 2]],
            areas: vec![area(); 4],
            profile: profile(),
            area_costs: [1.; AREA_COUNT],
            wall_clearance: WallClearanceConvention::SolidBoundary,
        }
        .compile(TileGridSpec {
            origin: [0.; 2],
            tile_size: 8.,
        })
        .unwrap();
        assert_eq!(b.seams.len(), 1);
        let seam = b.seams.values().next().unwrap().to_binding();
        let mut world = NavWorld2d::new();
        let mut tx = world.begin_transaction();
        for (key, product) in b.tiles {
            let tile = Arc::new(product.to_nav_tile(&b.profiles).unwrap());
            if siege && key.coord == A {
                let mut pkg = TilePackage::new(rect(0., 7.5, 0., 8.));
                pkg.variants.insert(TileVariantId(1), tile);
                tx.mount_tile(A, pkg);
            } else {
                tx.mount_tile(key.coord, tile);
            }
        }
        if !siege {
            tx.register_seam(seam.clone());
        }
        world.commit(tx).unwrap();
        Self { world, seam }
    }

    pub fn breach(&mut self, e: &mut Edits) {
        let mut tx = self.world.begin_transaction();
        let open = self.world.view().tile_variant(A) == Some(TileVariantId(0));
        tx.set_tile_variant(A, TileVariantId(u16::from(open)));
        if open {
            tx.register_seam(self.seam.clone());
        }
        e.record(self.world.commit(tx).unwrap());
    }

    pub fn edit(&mut self, e: &mut Edits, tick: u64, p: P) {
        if !(0.0..=16.).contains(&p.x) || !(0.0..=8.).contains(&p.y) {
            return;
        }
        let mut tx = self.world.begin_transaction_at(tick);
        if let Some(i) = e
            .boxes
            .iter()
            .position(|(_, b)| (p.x - b.x).abs() <= 0.6 && (p.y - b.y).abs() <= 0.6)
        {
            tx.remove_obstacle(e.boxes.remove(i).0);
        } else {
            if e.boxes.len() == 12 {
                return;
            }
            let id = ObstacleId(e.next);
            e.next += 1;
            let half = P::splat(0.5);
            tx.upsert_obstacle(id, DynamicObstacle::aabb(p - half, p + half));
            e.boxes.push((id, p));
        }
        e.record(self.world.commit(tx).unwrap());
        e.phase = "Masked";
        e.due = tick + 15;
    }

    pub fn step(&mut self, e: &mut Edits, tick: u64) {
        if e.due == 0 || tick < e.due {
            return;
        }
        let report = self
            .world
            .step_tier1_carving_at(tick, 1, CarveBudget::default())
            .unwrap();
        if let Some(p) = report.publications.into_iter().next() {
            e.record(p);
        }
        if self.world.next_dirty_tile().is_some() {
            e.phase = if report.deferred.is_empty() {
                "Staged"
            } else {
                "Deferred"
            };
            e.due = tick + 12;
        } else {
            e.phase = "Published";
            e.due = 0;
        }
    }

    pub fn render(&self, e: &Edits) -> String {
        let view = self.world.view();
        let boxes: Vec<_> = e.boxes.iter().map(|(_, p)| p.to_array()).collect();
        let mut mesh = Vec::new();
        let mut masks = Vec::new();
        for coord in [A, TileCoord(1, 0)] {
            if let Some(tile) = view.tile(coord) {
                for (i, face) in tile.triangles().iter().enumerate() {
                    let tri = face.map(|j| tile.vertices()[j as usize].to_array());
                    if view.masked_faces(coord).contains(&(i as u32)) {
                        masks.push(tri);
                    } else {
                        mesh.push(tri);
                    }
                }
            }
        }
        let mut path = PathOutput::with_capacity(512);
        let mut route = Vec::new();
        let start = P::new(1.5, 4.);
        let end = P::new(14.5, 4.);
        if view.query().find_path(
            start,
            end,
            filter(),
            QueryBudget(100_000),
            &mut QueryScratch::with_capacity(2048, 512),
            &mut path,
        ) == SearchOutcome::Complete
        {
            route.push(start.to_array());
            for step in path.steps {
                if let NavPathStep::Surface(p) = step {
                    route.push(p.to_array());
                }
            }
        }
        let spans: Vec<_> = view
            .seam_intervals(self.seam.seam.border)
            .unwrap_or_default()
            .iter()
            .map(|span| span.map(|t| 8. * if self.seam.tile_a == A { t } else { 1. - t }))
            .collect();
        let phase = if e.phase.is_empty() { "Ready" } else { e.phase };
        let delta = &e.delta;
        let variant = view.tile_variant(A).unwrap().0;
        format!(
            r#""boxes":{boxes:?},"mesh":{mesh:?},"masks":{masks:?},"route":{route:?},"spans":{spans:?},"phase":"{phase}","delta":{delta:?},"variant":{variant}"#
        )
    }
}

#[test]
fn deferred_seam_does_not_stall_an_independent_tile() {
    let _guard = DeterministicFpGuard::enter();
    let mut yard = Yard::new(false);
    let mut edits = Edits::default();
    yard.edit(&mut edits, 0, P::new(8., 4.));
    let other = TileCoord(3, 0);
    let mut tx = yard.world.begin_transaction();
    tx.upsert_obstacle(
        ObstacleId(0),
        DynamicObstacle::obb(P::new(8., 4.), P::splat(0.5), std::f64::consts::FRAC_PI_4),
    );
    tx.mount_tile(other, rect(24., 32., 0., 8.));
    tx.upsert_obstacle(
        ObstacleId(1),
        DynamicObstacle::aabb(P::new(27., 3.), P::new(29., 5.)),
    );
    yard.world.commit(tx).unwrap();
    assert_eq!(yard.world.view().dirty_group_count(), 2);
    let mut deferred = false;
    for tick in 1..=39 {
        yard.step(&mut edits, tick);
        if edits.phase == "Deferred" && !yard.world.view().has_overlay(other) {
            deferred = true;
            assert!(edits.due > tick);
        }
    }
    assert!(deferred);
    assert!(yard.world.view().has_overlay(other));
    assert_eq!(yard.world.view().dirty_group_count(), 1);
    assert!(!yard.world.view().masked_faces(A).is_empty());
}
