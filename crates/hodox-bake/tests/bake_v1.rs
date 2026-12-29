//! Offline qualification through the wire codec and runtime query APIs.
#![forbid(unsafe_code)]
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
use hodox_bake::*;
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
use hodox_cook::hodox::{filter::*, *};
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
const PERMUTATIONS: [[usize; 3]; 6] = [
    [0, 1, 2],
    [1, 2, 0],
    [2, 0, 1],
    [0, 2, 1],
    [2, 1, 0],
    [1, 0, 2],
];
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
fn area(i: u8) -> NavAreaId {
    NavAreaId::new(i).unwrap()
}
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
fn grid(tile_size: f64) -> TileGridSpec {
    TileGridSpec {
        origin: [0.; 2],
        tile_size,
    }
}
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
fn filter(profile: AgentProfile) -> NavQueryFilter {
    NavQueryFilter::new(profile, NavAreaMask::ALL)
}
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
const WORK: QueryBudget = QueryBudget(2_000_000);
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
macro_rules! mount {
    ($world:ty,$bundle:expr) => {{
        let bundle = &$bundle;
        let mut world = <$world>::default();
        let mut tx = world.begin_transaction();
        for (key, t) in &bundle.tiles {
            tx.mount_tile(
                key.coord,
                std::sync::Arc::new(t.to_nav_tile(&bundle.profiles).unwrap()),
            );
        }
        for s in bundle.seams.values() {
            tx.register_seam(s.to_binding());
        }
        world.commit(tx).unwrap();
        world
    }};
}
// Clip the whole segment against the open interior, allowing boundary contact.
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
#[track_caller]
fn assert_avoids(p: [f64; 2], end: [f64; 2], bounds: [f64; 4]) {
    let [x, y, x1, y1] = bounds;
    let mut span = [0.0_f64, 1.0_f64];
    for (a, b, lo, hi) in [(p[0], end[0], x, x1), (p[1], end[1], y, y1)] {
        if a == b {
            if a <= lo || a >= hi {
                span = [1., 0.];
                break;
            }
        } else {
            let u = (lo - a) / (b - a);
            let v = (hi - a) / (b - a);
            span[0] = span[0].max(u.min(v));
            span[1] = span[1].min(u.max(v));
        }
    }
    assert!(span[0] >= span[1], "{p:?} -> {end:?} crosses {bounds:?}");
}

#[cfg(feature = "2d")]
mod planar {
    mod arrangement;
    mod oracle;
    mod stress;
    use super::*;
    use hodox_cook::{CookedBundle2d, DVec2 as P, orient_2d};
    use oracle::{checked_bundle, checked_grid, checked_surface};
    fn flood(mask: u16, start: usize) -> u16 {
        let mut seen = 1 << start;
        let mut queue = std::collections::VecDeque::from([start]);
        while let Some(i) = queue.pop_front() {
            for j in 0usize..9 {
                if (i % 3).abs_diff(j % 3) + (i / 3).abs_diff(j / 3) == 1
                    && mask & (1 << j) != 0
                    && seen & (1 << j) == 0
                {
                    seen |= 1 << j;
                    queue.push_back(j);
                }
            }
        }
        seen
    }
    #[test]
    fn every_three_by_three_mask_matches_orthogonal_bfs() {
        let profile = RawSurface2d::default().profile;
        let mut scratch = QueryScratch::with_capacity(512, 256);
        let mut out = PathOutput2d::with_capacity(128);
        for mask in 0u16..512 {
            let map = Tilemap2d {
                width: 3,
                height: 3,
                origin: [0.; 2],
                cell_size: [0.5; 2],
                cells: (0..9)
                    .map(|i| (mask & (1 << i) != 0).then_some(area(i)))
                    .collect(),
                profile,
                area_costs: [1.; AREA_COUNT],
                wall_clearance: WallClearanceConvention::SolidBoundary,
            };
            let raw = checked_grid(&map);
            if mask == 0 {
                assert_eq!(raw, Err(BakeError::EmptySurface));
                continue;
            }
            let raw = raw.unwrap();
            let expected = f64::from(mask.count_ones()) * 0.25;
            assert_eq!(
                raw.triangles
                    .iter()
                    .map(|t| orient_2d(t.map(|i| raw.vertices[i as usize])) * 0.5)
                    .sum::<f64>(),
                expected
            );
            let bundle = raw.compile(grid(0.75)).unwrap();
            let world = mount!(NavWorld2d, bundle);
            let view = world.view();
            assert_eq!(
                view.tiles()
                    .values()
                    .flat_map(|t| t.triangle_areas())
                    .sum::<f64>(),
                expected
            );
            let center =
                |i: usize| P::new((i % 3) as f64 * 0.5 + 0.25, (i / 3) as f64 * 0.5 + 0.25);
            for i in 0..9 {
                if mask & (1 << i) == 0 {
                    continue;
                }
                let connected = flood(mask, i);
                for j in 0..9 {
                    if mask & (1 << j) == 0 {
                        continue;
                    }
                    let outcome = view.query().find_path(
                        center(i),
                        center(j),
                        filter(profile),
                        WORK,
                        &mut scratch,
                        &mut out,
                    );
                    let expected = if connected & (1 << j) != 0 {
                        SearchOutcome::Complete
                    } else {
                        SearchOutcome::Unreachable
                    };
                    assert_eq!(outcome, expected, "mask {mask:09b}, {i} -> {j}");
                    if mask == 0b101_010_101 && i != j {
                        assert_eq!(outcome, SearchOutcome::Unreachable)
                    }
                }
            }
        }
    }
    fn rect(x: f64, y: f64, w: f64, h: f64) -> Contour2d {
        vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
    }
    fn room() -> RawSurface2d {
        let mut room = RawSurface2d {
            domains: vec![
                WalkableDomain2d::new(rect(-0., 0., 12., 8.))
                    .with_holes(vec![rect(2., 3., 2., 2.), rect(8., 3., 2., 2.)]),
            ],
            regions: vec![
                AreaRegion2d {
                    contour: rect(5., 1., 2., 6.),
                    area: area(3),
                    priority: 10,
                },
                AreaRegion2d {
                    contour: rect(4.5, 0.5, 3., 7.),
                    area: area(2),
                    priority: 1,
                },
            ],
            ..Default::default()
        };
        room.area_costs[3] = 100.;
        room
    }
    #[test]
    fn holes_priority_costs_and_repeatable_routes() {
        let mut r = room();
        let bytes = checked_bundle(&r, grid(3.)).encode().unwrap();
        r.domains[0].outer.rotate_left(2);
        r.domains[0].outer.reverse();
        r.domains[0].holes.reverse();
        let p = r.domains[0].holes[0][0];
        r.domains[0].holes[0].push(p);
        assert_eq!(bytes, checked_bundle(&r, grid(3.)).encode().unwrap());
        let b = CookedBundle2d::decode(&bytes).unwrap();
        assert!(!b.seams.is_empty());
        let world = mount!(NavWorld2d, b);
        let view = world.view();
        let q = view.query();
        let f = filter(r.profile);
        assert!(
            (view
                .tiles()
                .values()
                .flat_map(|t| t.triangle_areas())
                .sum::<f64>()
                - 88.)
                .abs()
                < 1e-12
        );
        let at = |x, y| q.nearest_surface(P::new(x, y), P::ZERO, f).map(|p| p.area);
        assert_eq!(at(3., 4.), None);
        assert_eq!(at(9., 4.), None);
        assert_eq!(at(6., 4.), Some(area(3)));
        assert_eq!(at(4.75, 4.), Some(area(2)));
        let mut scratch = QueryScratch::with_capacity(4096, 2048);
        let mut out = PathOutput2d::with_capacity(1024);
        for (policy, through) in [(f, false), (f.with_area_cost(area(3), 0.01).unwrap(), true)] {
            assert_eq!(
                q.find_path(
                    P::new(1., 4.),
                    P::new(11., 4.),
                    policy,
                    WORK,
                    &mut scratch,
                    &mut out
                ),
                SearchOutcome::Complete
            );
            assert!(out.corridor.tile_keys().count() > 1);
            assert_eq!(
                out.corridor.surfaces().any(|k| {
                    let tile = view.tile(k.tile).unwrap();
                    let i = tile
                        .logical_faces()
                        .iter()
                        .position(|&id| id == k.face)
                        .unwrap();
                    tile.areas()[i] == area(3)
                }),
                through
            );
            let mut p = P::new(1., 4.);
            for step in &out.steps {
                let NavPathStep::Surface(end) = *step else {
                    panic!()
                };
                // Intersect each whole segment with the two open hole interiors.
                for x in [2., 8.] {
                    assert_avoids([p.x, p.y], [end.x, end.y], [x, 3., x + 2., 5.]);
                }
                p = end;
            }
        }
    }
    #[test]
    fn validation_and_separate_domains() {
        let mut r = room();
        let original = checked_surface(&r);
        r.domains[0].holes.push(rect(20., 4., 1., 1.));
        assert_eq!(checked_surface(&r), original);
        let mut r = room();
        r.domains[0].outer.swap(1, 2);
        assert!(bake_surface_2d(&r).is_err());
        let mut r = room();
        r.domains[0].holes[0][1][0] = f64::NAN;
        assert!(bake_surface_2d(&r).is_err());
        let mut r = room();
        r.regions[0].contour = rect(1., 2., 2., 3.);
        assert!(checked_surface(&r).areas.contains(&area(3)));
        let mut r = room();
        r.domains.push(WalkableDomain2d::new(rect(16., 0., 2., 2.)));
        let b = checked_bundle(&r, grid(3.));
        let world = mount!(NavWorld2d, b);
        assert_eq!(
            world.view().query().find_path(
                P::new(1., 1.),
                P::new(17., 1.),
                filter(r.profile),
                WORK,
                &mut QueryScratch::default(),
                &mut PathOutput2d::default()
            ),
            SearchOutcome::Unreachable
        );
    }
}

#[cfg(feature = "3d-rerecast")]
mod spatial {
    mod precision;
    mod stress;
    mod volumes;
    use super::*;
    use hodox_cook::{CookedBundle3d, DVec3 as P};

    // Keep the v1 spatial fixtures on the same corridor dependency iterator.
    trait SpatialCorridor {
        fn tiles(&self) -> impl Iterator<Item = (TileKey, identity::TileEpoch)> + '_;
    }
    impl SpatialCorridor for PathCorridor {
        fn tiles(&self) -> impl Iterator<Item = (TileKey, identity::TileEpoch)> + '_ {
            self.tile_keys()
        }
    }
    fn settings() -> Bake3dSettings {
        let mut s = Bake3dSettings {
            profile: AgentProfile::new(0.25, 1.75, 0.5, core::f64::consts::FRAC_PI_4).unwrap(),
            ..Default::default()
        };
        s.cell_size = 0.125;
        s.cell_height = 0.0625;
        s.min_region_area = 4;
        s.merge_region_area = 64;
        s
    }
    fn scene() -> RawSurface3d {
        let mut triangles = Vec::new();
        let mut areas = Vec::new();
        let mut quad = |x, x1, z, z1, y, y1, id| {
            let [a, b, c, d] = [[x, y, z], [x1, y1, z], [x1, y1, z1], [x, y, z1]];
            triangles.extend([[a, c, b], [a, d, c]]);
            areas.extend([area(id); 2]);
        };
        quad(0., 12., 0., 12., 0., 0., 0);
        quad(12., 20., 0., 4., 0., 3., 7);
        quad(20., 24., 0., 10., 3., 3., 63);
        quad(4., 20., 6., 10., 3., 3., 63);
        RawSurface3d {
            triangles,
            areas: Some(areas),
        }
    }
    fn route(world: &NavWorld3d, p: AgentProfile, a: P, b: P) -> PathOutput3d {
        let view = world.view();
        let q = view.query();
        let mut scratch = QueryScratch::with_capacity(32768, 8192);
        let mut out = PathOutput3d::with_capacity(8192);
        assert_eq!(
            q.find_path(a, b, filter(p), WORK, &mut scratch, &mut out),
            SearchOutcome::Complete
        );
        let mut steps = Vec::with_capacity(8192);
        assert_eq!(
            q.pull_funnel(&out.corridor, WORK, &mut scratch, &mut steps),
            SearchOutcome::Complete
        );
        assert_eq!(steps, out.steps);
        out
    }
    fn qualify(
        bake: fn(&RawSurface3d, &Bake3dSettings, TileGridSpec) -> Result<CookedBundle3d, BakeError>,
    ) {
        let input = scene();
        let s = settings();
        let bytes = bake(&input, &s, grid(6.)).unwrap().encode().unwrap();
        assert_eq!(bytes, bake(&input, &s, grid(6.)).unwrap().encode().unwrap());
        let b = CookedBundle3d::decode(&bytes).unwrap();
        assert!(b.tiles.len() > 4 && !b.seams.is_empty());
        let world = mount!(NavWorld3d, b);
        let view = world.view();
        let q = view.query();
        let low = P::new(7., 0., 8.);
        let high = P::new(7., 3., 8.);
        for (at, id) in [(low, 0), (P::new(16., 1.5, 2.), 7), (high, 63)] {
            let hit = q
                .nearest_surface(at, P::new(0., 0.2, 0.), filter(s.profile))
                .unwrap();
            assert_eq!(hit.area, area(id));
            assert!((hit.point.y - at.y).abs() <= 0.13);
        }
        assert!(
            q.nearest_surface(P::new(7., 1.5, 8.), P::splat(0.4), filter(s.profile))
                .is_none()
        );
        let out = route(&world, s.profile, low, high);
        assert!(out.corridor.tiles().count() > 3);
        let points: Vec<_> = out
            .steps
            .iter()
            .map(|step| {
                let NavPathStep::Surface(p) = step else {
                    panic!()
                };
                *p
            })
            .collect();
        assert!(points.iter().any(|p| p.x > 20. && p.y > 2.6), "{points:?}");
        assert!(
            points.windows(2).any(|pair| {
                let (a, b) = (pair[0], pair[1]);
                if !(a.x <= 16. && b.x >= 16. && a.x < b.x) {
                    return false;
                }
                let mid = a + (b - a) * ((16. - a.x) / (b.x - a.x));
                mid.z < 4. && (mid.y - 1.5).abs() < 0.15
            }),
            "{points:?}"
        );
        let blocked = NavQueryFilter::new(s.profile, NavAreaMask(!(1 << 7)));
        assert_eq!(
            q.find_path(
                low,
                high,
                blocked,
                WORK,
                &mut QueryScratch::with_capacity(32768, 8192),
                &mut PathOutput3d::with_capacity(8192)
            ),
            SearchOutcome::Unreachable
        );
    }
    #[test]
    fn standalone_overhanging_bridge() {
        qualify(bake_trimesh_3d_to_bundle)
    }
    #[test]
    fn tiled_overhanging_bridge() {
        qualify(bake_tiled_3d_to_bundle)
    }
    #[test]
    fn hillside_routes_around_a_cliff() {
        // A three-unit rise in one column widens to a six-column pass at the back.
        let profile = settings().profile;
        let mut heights = Vec::new();
        for z in 0..=10 {
            for x in 0..=12 {
                let cliff = if x < 6 { 0. } else { 3. };
                let pass = ((f64::from(x) - 3.) * 0.5).clamp(0., 3.);
                let blend = ((f64::from(z) - 4.) / 5.).clamp(0., 1.);
                heights.push(cliff + (pass - cliff) * blend);
            }
        }
        let h = Heightfield3d {
            cols: 12,
            rows: 10,
            origin: [0.; 3],
            cell_size: 1.,
            heights,
            areas: Some(vec![area(4); 120]),
            profile,
            area_costs: [1.; AREA_COUNT],
            wall_clearance: WallClearanceConvention::SolidBoundary,
        };
        let raw = bake_heightfield_3d(&h).unwrap();
        assert!(raw.triangles.len() < 240);
        assert!(raw.areas.iter().all(|a| *a == area(4)));
        let b = bake_heightfield_3d_to_bundle(&h, grid(4.)).unwrap();
        let world = mount!(NavWorld3d, b);
        let out = route(&world, profile, P::new(2., 0., 1.), P::new(10., 3., 1.));
        assert!(
            out.steps
                .iter()
                .any(|s| matches!(s,NavPathStep::Surface(p) if p.z>=8.))
        );
    }
    #[test]
    fn malformed_soup_and_settings() {
        let mut s = settings();
        assert_eq!(
            bake_trimesh_3d(&RawSurface3d::default(), &s),
            Err(BakeError::EmptySurface)
        );
        let mut bad = scene();
        bad.triangles[0][1][2] = f32::NAN;
        assert_eq!(bake_trimesh_3d(&bad, &s), Err(BakeError::InvalidSurface));
        s.max_edge_len = u16::MAX;
        assert_eq!(
            bake_trimesh_3d(&scene(), &s),
            Err(BakeError::InvalidSettings)
        );
    }

    #[test]
    fn offset_tiles_and_fractional_voxel_sizes() {
        let input = scene();
        for tile_size in [3.25, 4.7, 5.0, 7.3, 8., 12.] {
            let g = TileGridSpec {
                origin: [-1.75, -2.5],
                tile_size,
            };
            let s = Bake3dSettings::default();
            let b = bake_tiled_3d_to_bundle(&input, &s, g)
                .unwrap_or_else(|e| panic!("{tile_size}: {e:?}"));
            let world = mount!(NavWorld3d, b);
            let view = world.view();
            assert_eq!(
                view.query().find_path(
                    P::new(7., 0., 8.),
                    P::new(7., 3., 8.),
                    filter(s.profile),
                    WORK,
                    &mut QueryScratch::with_capacity(32768, 8192),
                    &mut PathOutput3d::with_capacity(8192)
                ),
                SearchOutcome::Complete,
                "tile size {tile_size}"
            );
        }
    }

    #[test]
    fn stairs_preserve_rise_and_a_missing_flight_stays_blocked() {
        let mut stairs = RawSurface3d::default();
        for i in 0..8 {
            let x = i as f32 * 2.;
            let y = i as f32 * 0.25;
            let [a, b, c, d] = [[x, y, 0.], [x + 2., y, 0.], [x + 2., y, 4.], [x, y, 4.]];
            stairs.triangles.extend([[a, b, c], [c, d, a]]);
        }
        let mut s = settings();
        s.detail_sample_dist = 0.;
        for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
            let b = bake(&stairs, &s, grid(4.)).unwrap();
            let world = mount!(NavWorld3d, b);
            let start = P::new(1., 0., 2.);
            let end = P::new(15., 1.75, 2.);
            let out = route(&world, s.profile, start, end);
            assert!(
                matches!(out.steps.last(),Some(NavPathStep::Surface(p)) if (p.y-end.y).abs()<0.15)
            );
            let mut missing = stairs.clone();
            missing.triangles.drain(6..10);
            let b = bake(&missing, &s, grid(4.)).unwrap();
            let world = mount!(NavWorld3d, b);
            assert_eq!(
                world.view().query().find_path(
                    start,
                    end,
                    filter(s.profile),
                    WORK,
                    &mut QueryScratch::with_capacity(2048, 1024),
                    &mut PathOutput3d::with_capacity(512)
                ),
                SearchOutcome::Unreachable
            );
        }
    }
}
