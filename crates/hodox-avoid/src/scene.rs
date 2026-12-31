//! Immutable scene data shared by the two solve paths.
use crate::{
    AvoidAgentInput, AvoidError, AvoidNeighbor, AvoidOutcome, AvoidScratch, PassiveObstacle,
    WallClearanceConvention, WallSegment, geometry::Offset, orca, overlaps, positive, reserve,
    valid_span,
};
use alloc::vec::Vec;
use verim::DVec2;

#[derive(Debug)]
pub(super) struct PreparedWall {
    pub ends: [DVec2; 2],
    pub edge: Offset,
    pub length: f64,
    pub left: DVec2,
    pub clearance: WallClearanceConvention,
    height_span: [f32; 2],
    min: DVec2,
    max: DVec2,
}

impl PreparedWall {
    fn new(w: &WallSegment) -> Self {
        let [a, b] = w.ends.map(DVec2::from);
        let length = (b - a).length();
        let dir = (b - a) / length;
        Self {
            ends: [a, b],
            edge: Offset::between(b, a),
            length,
            left: DVec2::new(-dir.y, dir.x),
            clearance: w.clearance,
            height_span: w.height_span,
            min: DVec2::new(a.x.min(b.x), a.y.min(b.y)),
            max: DVec2::new(a.x.max(b.x), a.y.max(b.y)),
        }
    }

    // Every verified candidate has |v| <= speed_limit. Its entire sweep is
    // inside this box. Travel is an exact binary32 product in binary64. One
    // outward ulp covers the rounded radius sum, and the strict comparison
    // of rounded gaps preserves contact by monotonicity. Never cull LP lines.
    pub fn may_hit(&self, p: DVec2, travel: f64, radius: f64) -> bool {
        let limit = (travel + radius).next_up();
        self.min.x - p.x <= limit
            && p.x - self.max.x <= limit
            && self.min.y - p.y <= limit
            && p.y - self.max.y <= limit
    }
}

// Center and radius are an exact bounding disc at t=0. Its swept bounds
// cannot certify that the velocity-space half-plane is redundant.
#[derive(Debug)]
pub(super) struct PreparedObstacle {
    pub position: DVec2,
    pub velocity: DVec2,
    pub radius: f64,
    height_span: [f32; 2],
}

#[derive(Debug, Default)]
struct HeightIndex {
    by_bottom: Vec<usize>,
}

impl HeightIndex {
    fn build(&mut self, span: impl Fn(usize) -> [f32; 2]) {
        for (i, index) in self.by_bottom.iter_mut().enumerate() {
            *index = i;
        }
        self.by_bottom
            .sort_unstable_by(|&i, &j| span(i)[0].total_cmp(&span(j)[0]));
    }

    // A dense query can scan directly. For a sparse prefix mark canonical
    // indices and enumerate set bits, avoiding a per-owner sort.
    fn visit(
        &self,
        height: [f32; 2],
        mask: &mut Vec<u64>,
        span: impl Fn(usize) -> [f32; 2],
        mut visit: impl FnMut(usize),
    ) {
        let n = self.by_bottom.len();
        let end = self.by_bottom.partition_point(|&i| span(i)[0] <= height[1]);
        if end == 0 {
            return;
        }
        if end > n / 2 {
            for i in 0..n {
                if overlaps(height, span(i)) {
                    visit(i);
                }
            }
        } else {
            mask.clear();
            mask.resize(n.div_ceil(64), 0);
            for &i in &self.by_bottom[..end] {
                if span(i)[1] >= height[0] {
                    mask[i / 64] |= 1 << (i % 64);
                }
            }
            for (chunk, &word) in mask.iter().enumerate() {
                let mut bits = word;
                while bits != 0 {
                    visit(chunk * 64 + bits.trailing_zeros() as usize);
                    bits &= bits - 1;
                }
            }
        }
    }
}

/// Owned, validated walls and prescribed discs in canonical constraint order.
///
/// Build once for a common frame and share across workers. Rebuild when any
/// input changes, including the positions of moving discs. Each worker needs
/// its own [`AvoidScratch`] sized for all neighbors, obstacles and walls.
#[derive(Debug, Default)]
pub struct PreparedAvoidScene {
    obstacles: Vec<PreparedObstacle>,
    obstacle_heights: HeightIndex,
    pub(super) walls: Vec<PreparedWall>,
    wall_heights: HeightIndex,
}

impl PreparedAvoidScene {
    /// Copy and index a scene. Returns [`AvoidError::InvalidInput`] for invalid
    /// spans, nonfinite geometry, nonpositive radii or degenerate walls.
    pub fn new(obstacles: &[PassiveObstacle], walls: &[WallSegment]) -> Result<Self, AvoidError> {
        let mut scene = Self::default();
        scene.rebuild(obstacles, walls)?;
        Ok(scene)
    }

    /// Replace the scene, reusing storage. Invalid input leaves the scene unchanged.
    pub fn rebuild(
        &mut self,
        obstacles: &[PassiveObstacle],
        walls: &[WallSegment],
    ) -> Result<(), AvoidError> {
        self.reserve_for(obstacles.len(), walls.len());
        self.prepare(obstacles, walls)
    }

    /// Grow a worker's solve buffers for this scene and up to `max_neighbors` peers.
    pub fn reserve_scratch(&self, scratch: &mut AvoidScratch, max_neighbors: usize) {
        scratch
            .work
            .reserve_for(max_neighbors, self.obstacles.len(), self.walls.len());
    }

    /// Check worker capacity for the current scene without allocating.
    pub fn can_fit_scratch(&self, scratch: &AvoidScratch, max_neighbors: usize) -> bool {
        scratch
            .work
            .can_fit(max_neighbors, self.obstacles.len(), self.walls.len())
    }

    /// Allocate worker buffers for this scene and at most `neighbors` peers.
    /// This omits storage for rebuilding the scene. To also use the raw
    /// slice API, call [`AvoidScratch::reserve_for`] with the full counts.
    pub fn scratch_with_capacity(&self, neighbors: usize) -> AvoidScratch {
        let mut scratch = AvoidScratch::default();
        self.reserve_scratch(&mut scratch, neighbors);
        scratch
    }

    /// Solve as in [`crate::solve_orca_agent`] with this scene's frozen inputs.
    /// The solve performs no allocation, validation or sorting of scene entries.
    pub fn solve_orca_agent(
        &self,
        agent: &AvoidAgentInput,
        neighbors: &[AvoidNeighbor],
        time_step: f32,
        scratch: &mut AvoidScratch,
    ) -> Result<AvoidOutcome, AvoidError> {
        if !self.can_fit_scratch(scratch, neighbors.len()) {
            return Err(AvoidError::ScratchTooSmall);
        }
        scratch
            .work
            .prepare_neighbors(agent, neighbors, time_step)?;
        Ok(orca::solve_prepared(
            agent,
            |i| &neighbors[i],
            self,
            time_step,
            &mut scratch.work,
        ))
    }

    pub(super) fn reserve_for(&mut self, obstacles: usize, walls: usize) {
        reserve(&mut self.obstacles, obstacles);
        reserve(&mut self.obstacle_heights.by_bottom, obstacles);
        reserve(&mut self.walls, walls);
        reserve(&mut self.wall_heights.by_bottom, walls);
    }

    pub(super) fn can_fit(&self, obstacles: usize, walls: usize) -> bool {
        self.obstacles.capacity() >= obstacles
            && self.obstacle_heights.by_bottom.capacity() >= obstacles
            && self.walls.capacity() >= walls
            && self.wall_heights.by_bottom.capacity() >= walls
    }

    pub(super) fn prepare(
        &mut self,
        obstacles: &[PassiveObstacle],
        walls: &[WallSegment],
    ) -> Result<(), AvoidError> {
        if !obstacles.iter().all(|o| {
            o.position.is_finite()
                && o.velocity.is_finite()
                && positive(o.radius)
                && valid_span(o.height_span)
        }) || !walls.iter().all(|w| {
            valid_span(w.height_span)
                && w.ends[0] != w.ends[1]
                && w.ends.iter().all(|p| p.is_finite())
        }) {
            return Err(AvoidError::InvalidInput);
        }

        // Sort the same indices as the raw API before materializing metadata.
        let order = &mut self.obstacle_heights.by_bottom;
        order.clear();
        order.extend(0..obstacles.len());
        order.sort_unstable_by_key(|&i| obstacle_order(&obstacles[i]));
        self.obstacles.clear();
        self.obstacles.extend(order.iter().map(|&i| {
            let o = obstacles[i];
            PreparedObstacle {
                position: o.position.into(),
                velocity: o.velocity.into(),
                radius: o.radius.into(),
                height_span: o.height_span,
            }
        }));
        self.obstacle_heights
            .build(|i| self.obstacles[i].height_span);

        let order = &mut self.wall_heights.by_bottom;
        order.clear();
        order.extend(0..walls.len());
        order.sort_unstable_by_key(|&i| wall_order(&walls[i]));
        self.walls.clear();
        self.walls
            .extend(order.iter().map(|&i| PreparedWall::new(&walls[i])));
        self.wall_heights.build(|i| self.walls[i].height_span);
        Ok(())
    }

    #[inline]
    pub(super) fn visit_walls(
        &self,
        height: [f32; 2],
        mask: &mut Vec<u64>,
        visit: impl FnMut(usize),
    ) {
        if self.walls.is_empty() {
            return;
        }
        self.wall_heights
            .visit(height, mask, |i| self.walls[i].height_span, visit);
    }

    #[inline]
    pub(super) fn visit_obstacles(
        &self,
        height: [f32; 2],
        mask: &mut Vec<u64>,
        mut visit: impl FnMut(&PreparedObstacle),
    ) {
        if self.obstacles.is_empty() {
            return;
        }
        self.obstacle_heights.visit(
            height,
            mask,
            |i| self.obstacles[i].height_span,
            |i| visit(&self.obstacles[i]),
        );
    }
}

fn float_key(x: f32) -> u32 {
    let x = verim::canonicalize_zero_f32(x);
    let bits = x.to_bits();
    if bits & 0x8000_0000 != 0 {
        !bits
    } else {
        bits ^ 0x8000_0000
    }
}

fn obstacle_order(o: &PassiveObstacle) -> (u32, u32, u32, u32, u32, u32, u32, u32) {
    (
        float_key(o.position.x),
        float_key(o.position.y),
        float_key(o.velocity.x),
        float_key(o.velocity.y),
        float_key(o.radius),
        float_key(o.height_span[0]),
        float_key(o.height_span[1]),
        0,
    )
}
fn wall_order(w: &WallSegment) -> (u32, u32, u32, u32, u32, u32, u32, u32) {
    // Reversal changes the fallback normal for a center on the wall.
    let [a, b] = w.ends;
    (
        float_key(a.x),
        float_key(a.y),
        float_key(b.x),
        float_key(b.y),
        float_key(w.height_span[0]),
        float_key(w.height_span[1]),
        match w.clearance {
            WallClearanceConvention::SolidBoundary => 0,
            WallClearanceConvention::ErodedAgentCenter => 1,
        },
        0,
    )
}
