use super::scratch::Queue;
use super::*;
use crate::math::{area_weight, scaled, sqrt_f64};
use SearchOutcome::*;

struct SplitMix64(u64);
impl SplitMix64 {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    fn reachable(
        &self,
        start: V,
        f: &NavQueryFilter,
        mut budget: QueryBudget,
        queue: &mut Queue<SurfaceKey>,
    ) -> Result<(), SearchOutcome> {
        queue.clear();
        let root = &self.0.root;
        let key = root.anchor(start, f).ok_or(Unknown)?.key;
        queue.add(key, None)?;
        let mut i = 0;
        while let Some(&(key, _)) = queue.items.get(i) {
            budget.charge()?;
            for edge in root.transitions(key, f) {
                queue.add(edge.key.0, None)?;
            }
            i += 1;
        }
        Ok(())
    }
    /// Sample a reachable triangle by projected area, then sample uniformly in it.
    pub fn sample_reachable(
        &self,
        start: V,
        filter: impl Borrow<NavQueryFilter>,
        seed: u64,
        budget: QueryBudget,
        scratch: &mut QueryScratch,
    ) -> Result<Option<SurfaceProjection<V>>, SearchOutcome> {
        let queue = &mut scratch.samples;
        self.reachable(start, filter.borrow(), budget, queue)?;
        let mut rng = SplitMix64(seed);
        let mut chosen = None;
        let mut total = 0.;
        let mut exponent = i32::MIN;
        for &(key, _) in &queue.items {
            let tile = &self.0.root.tiles[&key.tile_key()];
            let face = tile.index(key);
            let (weight, e) = area_weight(
                tile.points(face).map(V::plane),
                tile.triangle_areas()[face as usize],
            );
            if e > exponent {
                if chosen.is_some() {
                    total = scaled(total, exponent - e);
                }
                exponent = e;
            }
            let area = scaled(weight, e - exponent);
            total += area;
            // Consume one draw per face even for the initial selection.
            let draw = rng.unit();
            if chosen.is_none() || draw * total < area {
                chosen = Some(key);
            }
        }
        let Some(key) = chosen else {
            return Ok(None);
        };
        let tile = &self.0.root.tiles[&key.tile_key()];
        let face = tile.index(key);
        let [a, b, c] = tile.points(face).map(V::plane);
        let s = sqrt_f64(rng.unit());
        let t = rng.unit();
        let p = a * (1. - s) + b * (s * (1. - t)) + c * (s * t);
        let point = V::from_xyz(projection::lift(tile, face, p));
        let slot = self.0.root.tiles.rank(&key.tile_key()).unwrap();
        Ok(Some(SurfaceProjection {
            key,
            poly: self.0.bind(slot as u32, face),
            point: self.0.root.frame(key.island).local_to_world(point),
            distance_squared: 0.,
            area: tile.areas()[face as usize],
        }))
    }
    /// Smallest eligible logical face outside the directed reachability set.
    pub fn find_first_unreachable_face(
        &self,
        start: V,
        filter: impl Borrow<NavQueryFilter>,
        scratch: &mut QueryScratch,
    ) -> Result<Option<SurfaceKey>, SearchOutcome> {
        let f = filter.borrow();
        let q = &mut scratch.samples;
        self.reachable(start, f, QueryBudget(u32::MAX), q)?;
        let root = &self.0.root;
        for (&coord, tile) in root.tiles.iter() {
            let missing = (0..tile.triangles().len() as u32)
                .map(|face| root.key(coord, face))
                .filter(|&key| root.allowed(key, f) && q.index(key).is_none())
                .min();
            if missing.is_some() {
                return if root.incomplete {
                    Err(Unknown)
                } else {
                    Ok(missing)
                };
            }
        }
        Ok(None)
    }
}
