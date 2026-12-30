//! Independent graph, vision and geometry checks for the public grid API.
use hodox_grid::{verim::DVec2, *};
mod geometry;
mod paths;
mod terrain;
mod visibility;
const STRICT: GridTopology = GridTopology::Square8 {
    corner_cutting: CornerCutting::Never,
};
const ZERO: GridCell = GridCell::new(0, 0);
fn c(x: i32, y: i32) -> GridCell {
    GridCell::new(x, y)
}

fn rng(s: &mut u32) -> u32 {
    *s = s.wrapping_mul(1664525).wrapping_add(1013904223);
    *s
}

fn square(topology: GridTopology, n: i32) -> ChunkedGrid {
    ChunkedGrid::from_dimensions(topology, n, n, 3).unwrap()
}

fn orth() -> GridProjection {
    GridProjection::Orthogonal {
        origin: DVec2::ZERO,
        cell_size: DVec2::new(1., 1.),
    }
}
