//! Shared seeds for deterministic smoke tests and coverage-guided drivers.
use super::*;
use hodox_cook::{RawMesh, TileGridSpec, compute_delta};

// A short input can reach a deep wire field or a late rollback instruction
// without first synthesizing the envelope or the entire program prefix.
pub fn exercise(data: &[u8], driver: fn(&[u8]), seeds: fn() -> Vec<Vec<u8>>) {
    driver(data);
    if let &[index, lo, hi, mask] = data {
        let mut seeds = seeds();
        let index = usize::from(index) % seeds.len();
        let sample = &mut seeds[index];
        let offset = usize::from(u16::from_le_bytes([lo, hi])) % sample.len();
        sample[offset] ^= mask;
        driver(sample);
    }
}

fn bundle<const D: usize>() -> Vec<u8> {
    RawMesh::<D> {
        vertices: vec![
            [0.; D],
            std::array::from_fn(|i| if i == 0 { 1. } else { 0. }),
            std::array::from_fn(|i| if i == D - 1 { 1. } else { 0. }),
        ],
        triangles: vec![[0, 1, 2]],
        areas: vec![area()],
        profile: profile(),
        wall_clearance: WallClearanceConvention::SolidBoundary,
        area_costs: [1.; AREA_COUNT],
    }
    .compile(TileGridSpec {
        origin: [0.; 2],
        tile_size: 1.,
    })
    .unwrap()
    .encode()
    .unwrap()
}

pub fn hodxbn() -> Vec<Vec<u8>> {
    let mut frames = portable::bundle_frames();
    frames.extend([bundle::<2>(), bundle::<3>()]);
    frames
}

pub fn hodxcp() -> Vec<Vec<u8>> {
    portable::seeds()
        .iter()
        .map(|cp| cp.encode().unwrap())
        .collect()
}

pub fn hodxdl() -> Vec<Vec<u8>> {
    let mut patches: Vec<_> = portable::seeds()
        .windows(2)
        .filter(|p| p[0].meta.dimension == p[1].meta.dimension)
        .flat_map(|p| [compute_delta(&p[0], &p[1]), compute_delta(&p[1], &p[0])])
        .collect();
    // These candidates are locally valid. Only applying the patch against
    // the committed retirement history exposes the invalid transition.
    for base in portable::seeds() {
        if let Some(&prior) = base.retired_islands.get(&SHIP)
            && let Some(after) = &base.provisional
            && after.islands.contains_key(&SHIP)
        {
            let mut target = base.clone();
            let next = target.provisional.as_mut().unwrap();
            next.islands.get_mut(&SHIP).unwrap().incarnation = prior;
            patches.push(compute_delta(base, &target));
            target.provisional.as_mut().unwrap().islands.remove(&SHIP);
            patches.push(compute_delta(base, &target));
        }
    }
    patches
        .into_iter()
        .map(|patch| patch.encode().unwrap())
        .collect()
}

pub fn tier1() -> Vec<Vec<u8>> {
    vec![
        vec![0, 1, 120, 64, 112, 152, 192, 160],
        vec![3; 32],
        vec![128, 1, 32, 63],
        vec![133, 120, 191, 120],
        vec![142, 69, 255, 12],
        vec![139, 40, 77, 23],
    ]
}

pub fn rollback() -> Vec<Vec<u8>> {
    vec![
        vec![64, 2, 9, 2, 10, 2, 3, 4, 21, 37, 5, 6, 9, 7, 10, 8, 65, 2],
        vec![14, 30, 46, 62, 78, 142, 11, 128, 2, 15, 12, 14, 144, 2, 15],
        vec![51, 43, 160, 2, 44, 176, 2, 15, 29, 9, 15, 8, 13, 10, 7, 15],
        (0..32).collect(),
    ]
}
