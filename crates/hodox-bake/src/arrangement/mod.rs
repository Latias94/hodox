//! Exact ring splitting, constrained triangulation and dual face labeling.
mod rings;
pub(crate) use rings::canonical_ring;

use crate::{BakeError, NavAreaId, RawSurface2d};
use hodox_cook::{RawMesh2d, hodox::geometry::IntersectionLimits, orient_2d};
use rings::Arrangement;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::collections::BTreeSet;

type Point = [f64; 2];
type Cdt = ConstrainedDelaunayTriangulation<Point2<f64>>;

#[derive(Clone, Copy)]
enum Role {
    Outer(usize),
    Hole(usize),
    Obstacle,
    Region(usize),
}

// One reversible state along the DFS path, independent of the number of faces.
// Each domain starts with one unmet condition (outside its outer ring). Each
// containing hole adds another, so overlapping exclusions never cancel out.
struct Coverage {
    inside: Vec<bool>,
    unmet: Vec<usize>,
    walkable_domains: usize,
    obstacles: usize,
    regions: BTreeSet<(i32, usize)>,
}

impl Coverage {
    fn update_domain(&mut self, i: usize, excluded: bool) {
        self.walkable_domains -= usize::from(self.unmet[i] == 0);
        if excluded {
            self.unmet[i] += 1;
        } else {
            self.unmet[i] -= 1;
        }
        self.walkable_domains += usize::from(self.unmet[i] == 0);
    }

    fn cross(&mut self, ring: usize, role: Role, input: &RawSurface2d) {
        self.inside[ring] ^= true;
        let entering = self.inside[ring];
        match role {
            Role::Outer(i) => self.update_domain(i, !entering),
            Role::Hole(i) => self.update_domain(i, entering),
            Role::Obstacle => {
                if entering {
                    self.obstacles += 1;
                } else {
                    self.obstacles -= 1;
                }
            }
            Role::Region(i) => {
                let key = (input.regions[i].priority, i);
                if entering {
                    self.regions.insert(key);
                } else {
                    self.regions.remove(&key);
                }
            }
        }
    }

    fn area(&self, input: &RawSurface2d) -> Option<NavAreaId> {
        if self.walkable_domains == 0 || self.obstacles != 0 {
            return None;
        }
        Some(
            self.regions
                .last()
                .map_or(input.default_area, |&(_, i)| input.regions[i].area),
        )
    }
}

fn classify(cdt: &Cdt, arrangement: &Arrangement, input: &RawSurface2d) -> Vec<Option<NavAreaId>> {
    let mut coverage = Coverage {
        inside: vec![false; arrangement.roles.len()],
        unmet: vec![1; input.domains.len()],
        walkable_domains: 0,
        obstacles: 0,
        regions: BTreeSet::new(),
    };
    let mut areas = vec![None; cdt.num_all_faces()];
    let mut visited = vec![false; areas.len()];
    visited[cdt.outer_face().index()] = true;
    // Hull edges have the exterior on the left. Reverse each to enter the
    // finite dual graph. A return event undoes all crossings before a sibling.
    let mut stack: Vec<_> = cdt.convex_hull().map(|edge| (edge.rev(), false)).collect();
    while let Some((edge, returning)) = stack.pop() {
        let face = edge.face();
        if !returning && visited[face.index()] {
            continue;
        }
        if edge.is_constraint_edge() {
            let mut key = edge.vertices().map(|v| v.index() as u32);
            key.sort_unstable();
            for &ring in &arrangement.edges[&key] {
                coverage.cross(ring, arrangement.roles[ring], input);
            }
            if !returning {
                stack.push((edge, true));
            }
        }
        if !returning {
            visited[face.index()] = true;
            areas[face.index()] = coverage.area(input);
            stack.push((edge.next().rev(), false));
            stack.push((edge.prev().rev(), false));
        }
    }
    debug_assert!(visited.into_iter().all(|v| v));
    areas
}

// A directed edge identifies the corner at its origin in its left face.
// Break each circular star at a discarded face, then give consecutive runs
// of retained faces one index each. A fully retained star is a single fan.
fn vertex_fans(cdt: &Cdt, areas: &[Option<NavAreaId>]) -> (Vec<Point>, Vec<u32>) {
    let mut vertices = Vec::new();
    let mut corners = vec![u32::MAX; cdt.num_directed_edges()];
    let mut star = Vec::new();
    for vertex in cdt.vertices() {
        star.clear();
        star.extend(vertex.out_edges());
        if let Some((start, _)) = star
            .iter()
            .enumerate()
            .filter(|(_, e)| areas[e.face().index()].is_none())
            .min_by_key(|(_, e)| e.to().index())
        {
            star.rotate_left(start);
        }
        let mut fan = None;
        for edge in &star {
            if areas[edge.face().index()].is_none() {
                fan = None;
            } else {
                corners[edge.index()] = *fan.get_or_insert_with(|| {
                    let p = vertex.position();
                    let index = vertices.len() as u32;
                    vertices.push([p.x, p.y]);
                    index
                });
            }
        }
    }
    (vertices, corners)
}

fn constrain(arrangement: &Arrangement) -> Result<Cdt, BakeError> {
    let mut cdt = Cdt::new();
    let mut handles = Vec::with_capacity(arrangement.vertices.len());
    for &[x, y] in &arrangement.vertices {
        let v = cdt
            .insert(Point2::new(x, y))
            .map_err(|_| BakeError::PrecisionLoss)?;
        if v.index() != handles.len() {
            return Err(BakeError::PrecisionLoss);
        }
        handles.push(v);
    }
    for &[a, b] in arrangement.edges.keys() {
        // All intermediate vertices must already be explicit in the split.
        if cdt
            .try_add_constraint(handles[a as usize], handles[b as usize])
            .len()
            != 1
        {
            return Err(BakeError::PrecisionLoss);
        }
    }
    Ok(cdt)
}

// Overlapping disks and strips introduce constraints completely inside the
// union. Keeping them forces long, arbitrarily thin triangles along the stroke
// that may not survive a rounded tile cut. For a single label the exact dual
// classification reduces to parity across the retained boundary, holes included.
fn union_boundary(cdt: &Cdt, labels: &[Option<NavAreaId>]) -> Arrangement {
    let mut edges = BTreeSet::new();
    let mut used = vec![false; cdt.num_vertices()];
    for edge in cdt.undirected_edges() {
        let e = edge.as_directed();
        if labels[e.face().index()] != labels[e.rev().face().index()] {
            let mut pair = e.vertices().map(|v| v.index());
            pair.sort_unstable();
            for i in pair {
                used[i] = true;
            }
            edges.insert(pair);
        }
    }
    let mut vertices = Vec::new();
    let mut indices = vec![0; used.len()];
    for v in cdt.vertices().filter(|v| used[v.index()]) {
        indices[v.index()] = vertices.len() as u32;
        vertices.push([v.position().x, v.position().y]);
    }
    Arrangement {
        vertices,
        roles: vec![Role::Outer(0)],
        edges: edges
            .into_iter()
            .map(|pair| (pair.map(|i| indices[i]), vec![0]))
            .collect(),
    }
}

pub(super) fn triangulate(
    input: &RawSurface2d,
    grid: Option<crate::TileGridSpec>,
) -> Result<RawMesh2d, BakeError> {
    let arrangement = rings::split(input, IntersectionLimits::default())?;
    if input.domains.is_empty() {
        return Err(BakeError::EmptySurface);
    }
    let mut cdt = constrain(&arrangement)?;
    let mut labels = classify(&cdt, &arrangement, input);
    if input.domains.len() > 1 && input.regions.is_empty() {
        let boundary = union_boundary(&cdt, &labels);
        if boundary.edges.is_empty() {
            return Err(BakeError::EmptySurface);
        }
        if grid.is_some() || boundary.edges.len() < arrangement.edges.len() {
            let boundary = if let Some(grid) = grid {
                rings::cut_union(&boundary, grid)?
            } else {
                boundary
            };
            cdt = constrain(&boundary)?;
            labels = classify(&cdt, &boundary, input);
        }
    }
    let (vertices, corners) = vertex_fans(&cdt, &labels);
    let mut faces = Vec::new();
    for face in cdt.inner_faces() {
        let Some(area) = labels[face.index()] else {
            continue;
        };
        let mut t = face.adjacent_edges().map(|e| corners[e.index()]);
        let det = orient_2d(t.map(|i| vertices[i as usize]));
        if !det.is_finite() || det <= 0. {
            return Err(BakeError::PrecisionLoss);
        }
        if t[1] < t[0] && t[1] < t[2] {
            t.rotate_left(1);
        } else if t[2] < t[0] {
            t.rotate_left(2);
        }
        faces.push((t, area));
    }
    if faces.is_empty() {
        return Err(BakeError::EmptySurface);
    }
    faces.sort_unstable_by_key(|p| p.0);
    let (triangles, areas) = faces.into_iter().unzip();
    Ok(RawMesh2d {
        vertices,
        triangles,
        areas,
        area_costs: input.area_costs,
        profile: input.profile,
        wall_clearance: input.wall_clearance,
    })
}
