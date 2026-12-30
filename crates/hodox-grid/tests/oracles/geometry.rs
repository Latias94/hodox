use super::*;
#[test]
fn staggered_bijections_and_dirty_extrema() {
    for axis in [StaggerAxis::X, StaggerAxis::Y] {
        for parity in [StaggerParity::Odd, StaggerParity::Even] {
            let iso = StaggeredIsoAdapter { axis, parity };
            let hex = HexOffsetAdapter { axis, parity };
            for x in -9..=9 {
                for y in -9..=9 {
                    for (width, height) in [(0, 0), (1, 3), (3, 2), (4, 4)] {
                        for is_hex in [true, false] {
                            let mut lo = c(i32::MAX, i32::MAX);
                            let mut hi = c(i32::MIN, i32::MIN);
                            for i in x..=x + width {
                                for j in y..=y + height {
                                    let p = if is_hex {
                                        hex.offset_to_logical(i, j)
                                    } else {
                                        iso.offset_to_logical(i, j)
                                    }
                                    .unwrap();
                                    assert_eq!(
                                        if is_hex {
                                            hex.logical_to_offset(p)
                                        } else {
                                            iso.logical_to_offset(p)
                                        },
                                        Some((i, j))
                                    );
                                    lo.x = lo.x.min(p.x);
                                    lo.y = lo.y.min(p.y);
                                    hi.x = hi.x.max(p.x);
                                    hi.y = hi.y.max(p.y);
                                }
                            }
                            assert_eq!(
                                if is_hex {
                                    hex.dirty_rect_to_logical_bounds(x, y, x + width, y + height)
                                } else {
                                    iso.dirty_rect_to_logical_bounds(x, y, x + width, y + height)
                                },
                                Some((lo, hi))
                            );
                        }
                    }
                }
            }
            assert!(
                iso.logical_to_offset(c(
                    i32::MIN,
                    if axis == StaggerAxis::X {
                        i32::MAX
                    } else {
                        i32::MIN
                    }
                ))
                .is_none()
            );
        }
    }
}

fn projections() -> [(GridTopology, GridProjection); 4] {
    let origin = DVec2::new(-5., 3.);
    [
        (STRICT, orth()),
        (
            STRICT,
            GridProjection::IsoDiamond {
                origin,
                tile_size: DVec2::new(3., 1.),
            },
        ),
        (
            GridTopology::Hex,
            GridProjection::HexPointy {
                origin,
                radius: 0.75,
            },
        ),
        (
            GridTopology::Hex,
            GridProjection::HexFlat {
                origin,
                radius: 1.5,
            },
        ),
    ]
}

#[test]
fn projection_roundtrips_and_half_open_boundaries() {
    for (t, p) in projections() {
        p.validate(t).unwrap();
        assert_eq!(
            p.validate(if t == STRICT {
                GridTopology::Hex
            } else {
                STRICT
            }),
            Err(GridError::IncompatibleProjection)
        );
        for x in [i32::MIN, -100, -1, 0, 1, 12, i32::MAX] {
            for y in [i32::MIN, -1, 0, i32::MAX] {
                assert_eq!(p.world_to_cell(p.cell_center(c(x, y))), Some(c(x, y)))
            }
        }
        assert!(p.world_to_cell(DVec2::new(f64::NAN, 0.)).is_none());
    }
    for radius in [0., -1., f64::NAN, f64::INFINITY] {
        assert_eq!(
            GridProjection::HexFlat {
                origin: DVec2::ZERO,
                radius
            }
            .validate(GridTopology::Hex),
            Err(GridError::InvalidProjection)
        )
    }
    assert_eq!(
        orth().world_to_cell(DVec2::new(-0.01, -1.)),
        Some(c(-1, -1))
    );
    assert_eq!(
        projections()[1].1.world_to_cell(DVec2::new(-5., 3.)),
        Some(ZERO)
    );
}

fn walls(g: &ChunkedGrid, p: GridProjection) -> Vec<GridWallSegment> {
    let mut out = Vec::with_capacity(256);
    let mut s = GridScratch::with_capacity(256);
    extract_wall_segments_into(
        g,
        p,
        DVec2::ZERO,
        50.,
        1,
        GridWallClearance::SolidBoundary,
        &mut s,
        &mut out,
    )
    .unwrap();
    out
}

#[test]
fn boundaries_are_walkable_on_left_and_canonical() {
    for (t, p) in projections() {
        let mut g = square(t, 6);
        g.set_rect_blocked(c(2, 1), c(2, 4), true).unwrap();
        let segments = walls(&g, p);
        if t == STRICT {
            assert_eq!(segments.len(), 8);
            assert_eq!(
                segments
                    .iter()
                    .filter(|w| (w.end - w.start).dot(w.end - w.start) == 16.)
                    .count(),
                if p == orth() { 2 } else { 0 }
            )
        }
        for w in &segments {
            let v = w.end - w.start;
            let left = DVec2::new(-v.y, v.x).normalize_or_zero() * 0.01;
            let interior = w.start + v * 0.37;
            let open = |q| {
                g.get_cell(p.world_to_cell(q).unwrap())
                    .is_some_and(|v| v.is_passable(1))
            };
            assert!(open(interior + left));
            assert!(!open(interior - left));
        }
        let mut copy = ChunkedGrid::new(t, 3).unwrap();
        for (&k, page) in g.resident_chunks().iter().rev() {
            copy.mount_chunk(k, page.clone()).unwrap()
        }
        assert_eq!(walls(&copy, p), segments);
    }
}

#[test]
fn saddle_and_rebase() {
    let mut g = square(STRICT, 2);
    g.set_rect_blocked(c(1, 0), c(1, 0), true).unwrap();
    g.set_rect_blocked(c(0, 1), c(0, 1), true).unwrap();
    let w = walls(&g, orth());
    assert_eq!(w.len(), 8);
    assert_eq!(
        w.iter()
            .filter(|e| [e.start, e.end].contains(&DVec2::new(1., 1.)))
            .count(),
        4
    );
    let origin = DVec2::new(16777216., 16777216.);
    let e = GridWallSegment {
        start: origin,
        end: origin + DVec2::new(1., 0.),
        clearance: GridWallClearance::ErodedAgentCenter,
    };
    assert_eq!(e.try_rebase_f32(DVec2::ZERO), None);
    assert_eq!(
        e.try_rebase_f32(origin),
        Some([verim::Vec2::ZERO, verim::Vec2::X])
    );
}

#[test]
fn rounded_inverse_respects_projected_half_open_planes() {
    for (base, point, owner) in [
        (-2147483648., -2_f64.powi(-24), i32::MAX),
        (-1., -2_f64.powi(-55), 0),
    ] {
        let p = GridProjection::Orthogonal {
            origin: DVec2::new(base, 0.),
            cell_size: DVec2::ONE,
        };
        assert_eq!(p.world_to_cell(DVec2::new(point, 0.5)), Some(c(owner, 0)));
        assert_eq!(
            p.world_to_cell(DVec2::new(0., 0.5)),
            owner.checked_add(1).map(|x| c(x, 0))
        );
        let p = GridProjection::IsoDiamond {
            origin: DVec2::new(base, base),
            tile_size: DVec2::splat(2.),
        };
        assert_eq!(p.world_to_cell(DVec2::new(point, 0.)), Some(c(owner, 0)));
        assert_eq!(p.world_to_cell(DVec2::new(0., point)), Some(c(owner, -1)));
    }
}

#[test]
fn collapsed_diamonds_and_partially_collapsed_walls_are_rejected() {
    let origin = DVec2::new(2_f64.powi(54), 0.);
    let mut out = Vec::with_capacity(4);
    let clearance = GridWallClearance::SolidBoundary;
    assert_eq!(
        extract_wall_segments_into(
            &square(STRICT, 1),
            GridProjection::IsoDiamond {
                origin,
                tile_size: DVec2::splat(2.),
            },
            origin,
            2.,
            1,
            clearance,
            &mut GridScratch::with_capacity(8),
            &mut out
        ),
        Err(GridError::InvalidProjection)
    );
    assert!(out.is_empty());
    for start in [DVec2::X, DVec2::Y].map(|v| v * 2_f64.powi(25)) {
        let wall = GridWallSegment {
            start,
            end: start + DVec2::ONE,
            clearance,
        };
        assert_eq!(wall.try_rebase_f32(DVec2::ZERO), None);
        assert!(wall.try_rebase_f32(start).is_some());
    }
    let tiny = GridWallSegment {
        start: DVec2::ZERO,
        end: DVec2::splat(1e-30),
        clearance,
    };
    assert!(tiny.try_rebase_f32(DVec2::ZERO).is_none());
}
