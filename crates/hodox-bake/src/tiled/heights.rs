//! Compact span heights belong to the two sides of a portal independently
//! of the shared geometry used for adjacency.
use super::*;
use hodox_cook::hodox::seam::SeamHeightProfile;

pub(super) struct BorderSamples {
    axis: usize,
    // Increasing along the grid axis. The pair is always lower tile first.
    knots: Vec<(f64, [f64; 2])>,
}
impl BorderSamples {
    pub(super) fn capture(
        samples: &[Option<BorderWitness>],
        planes: &[f64],
        [lo, hi]: [f64; 2],
        axis: usize,
        c: &Config,
    ) -> Self {
        let knots = samples
            .iter()
            .zip(planes.windows(2))
            .filter_map(|(sample, cell)| {
                // A detail edge can end inside a voxel. Use the midpoint of
                // its covered portion, in local coordinates to avoid rebasing loss.
                let left = cell[0].max(lo) - lo;
                let right = cell[1].min(hi) - lo;
                let t = left.midpoint(right) / (hi - lo);
                let w = (*sample)?;
                let heights = [w.lower_cell, w.upper_cell]
                    .map(|y| (y as f64 - 1.) * f64::from(c.cell_height));
                Some((t, heights))
            })
            .collect();
        Self { axis, knots }
    }

    fn directed(mut self, [a, b]: [Point; 2]) -> Result<[SeamHeightProfile; 2], BakeError> {
        // The smaller tile key owns the record. Its CCW edge may run
        // backwards along the sampling axis. Both functions use A's t.
        if a[self.axis] > b[self.axis] {
            self.knots.reverse();
            for (t, _) in &mut self.knots {
                *t = 1. - *t;
            }
        }
        let mut knots = vec![(0., [a[1]; 2])];
        for sample in self.knots.into_iter().chain([(1., [b[1]; 2])]) {
            // Keep the union of bends in both height functions. Only drop
            // a middle sample exactly on both chords, never a one-cell step.
            while knots.len() >= 2 {
                let (l, x) = knots[knots.len() - 2];
                let (m, y) = knots[knots.len() - 1];
                let (r, z) = sample;
                if (0..2).any(|i| (y[i] - x[i]) * (r - l) != (z[i] - x[i]) * (m - l)) {
                    break;
                }
                knots.pop();
            }
            knots.push(sample);
        }
        let profile = |side: usize| {
            SeamHeightProfile::new(knots.iter().map(|&(t, h)| (t, h[side])).collect())
                .ok_or(BakeError::InvalidSurface)
        };
        Ok([profile(0)?, profile(1)?])
    }
}

pub(super) fn apply(
    bundle: &mut CookedBundle3d,
    profiles: Vec<([usize; 2], BorderSamples)>,
    parent: &[usize],
) -> Result<(), BakeError> {
    // Key by the final indexed source edge, never by geometric proximity.
    let mut indexed = BTreeMap::new();
    for (ids, samples) in profiles {
        let mut key = ids.map(|i| parent[i]);
        key.sort_unstable();
        if indexed.insert(key, samples).is_some() {
            return Err(BakeError::InvalidSurface);
        }
    }
    for s in bundle.seams.values_mut() {
        let tile = &bundle.tiles[&s.tile_a];
        let t = tile.triangles[s.edge_a.0 as usize];
        let ids = [0, 1].map(|i| t[(s.edge_a.1 as usize + i) % 3] as usize);
        let mut key = ids.map(|i| tile.vertex_sources[i] as u32 as usize);
        key.sort_unstable();
        let samples = indexed.remove(&key).ok_or(BakeError::InvalidSurface)?;
        [s.seam.outgoing, s.seam.incoming] = samples.directed(ids.map(|i| tile.vertices[i]))?;
    }
    bundle.validate()?;
    Ok(())
}
