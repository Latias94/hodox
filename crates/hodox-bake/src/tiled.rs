//! Offline tiled voxelization. The cached product contains only detail geometry
//! and compact-span evidence, so compiling never invokes the voxelizer.
use crate::{
    bake3d::{RasterFrame, SurfaceBuilder, TileVerticalFrame, pipeline, prepare},
    *,
};
pub use hodox_cook::hodox::identity::TileCoord;
use hodox_cook::{
    CookedBundle3d,
    hodox::spatial::{Aabb, Bvh},
};
use rerecast::{Config, TriMesh};
use std::{collections::BTreeMap, sync::Arc};

mod heights;
mod raster;
mod source;
mod stitch;
use stitch::{BorderEvidence, BorderWitness, Stitch};

type Point = [f64; 3];
type Limits = [[f64; 2]; 2];

/// Shared world XYZ vertices and indexed triangle faces.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct IndexedSurface3d {
    /// World-space positions.
    pub vertices: Vec<[f32; 3]>,
    /// Three zero-based vertex indices per face.
    pub triangles: Vec<[u32; 3]>,
    /// Optional navigation area per face, defaulting to zero.
    pub areas: Option<Vec<NavAreaId>>,
}
impl IndexedSurface3d {
    pub(crate) fn from_soup(source: &RawSurface3d) -> Result<Self, BakeError> {
        if source.triangles.len() > u32::MAX as usize / 3 {
            return Err(BakeError::InvalidSurface);
        }
        Ok(Self {
            vertices: source.triangles.iter().flatten().copied().collect(),
            triangles: (0..source.triangles.len() as u32)
                .map(|i| [3 * i, 3 * i + 1, 3 * i + 2])
                .collect(),
            areas: source.areas.clone(),
        })
    }
}

/// Host-supplied obstacle in world XYZ. Implementations must use the same
/// geometry for the broad phase and clearance tests throughout one request.
pub trait VoxelObstacle3d {
    /// A finite conservative enclosing box.
    fn bounds(&self) -> Aabb<3>;
    /// Test a whole voxel footprint from one cell below the floor to head height.
    fn intersects_box(&self, bounds: Aabb<3>) -> bool;
}

/// Persistent offline source for editor or asset-pipeline jobs. Never run the
/// voxelizer in a deterministic lockstep or rollback simulation tick.
///
/// ```
/// use hodox_bake::{Bake3dSettings, RawSurface3d, TileGridSpec, TiledBaker3d, TiledBuild3d};
/// # fn build(source: &RawSurface3d) -> Result<(), hodox_bake::BakeError> {
/// let baker = TiledBaker3d::from_soup(source, Bake3dSettings::default(),
///     TileGridSpec::origin_zero(8.))?;
/// let mut build = TiledBuild3d::new(&baker);
/// for coord in baker.occupied_tiles()? {
///     build.replace(baker.bake_tile(coord, 1, &[])?)?;
/// }
/// let bundle = build.compile()?;
/// # Ok(())
/// # }
/// ```
#[derive(Debug)]
pub struct TiledBaker3d {
    mesh: TriMesh,
    index: Bvh<2>,
    settings: Arc<Bake3dSettings>,
    grid: TileGridSpec,
    config: Config,
    fingerprint: [u8; 32],
}

#[derive(Debug, Clone)]
struct LocalSurface {
    vertices: Vec<Point>,
    triangles: Vec<[u32; 3]>,
    areas: Vec<NavAreaId>,
}

/// Opaque tile-local geometry with reciprocal border evidence.
#[derive(Debug, Clone)]
pub struct BakedTile3d {
    surface: LocalSurface,
    evidence: BorderEvidence,
}

/// One completed job. An empty product still advances the tile revision.
#[derive(Debug, Clone)]
pub struct TileBakeResult {
    /// Requested tile.
    pub coord: TileCoord,
    /// Fingerprint of the immutable bake source.
    pub source_fingerprint: [u8; 32],
    /// Caller-provided revision, ordered independently per coordinate.
    pub request_revision: u64,
    /// Absent when no walkable detail faces survive.
    pub product: Option<BakedTile3d>,
}

impl TiledBaker3d {
    /// Validate and index a source once for repeated tile jobs.
    pub fn new(
        source: IndexedSurface3d,
        settings: Bake3dSettings,
        grid: TileGridSpec,
    ) -> Result<Self, BakeError> {
        let config = settings.config(Some(grid))?;
        let (mesh, tags) = prepare(source, &settings, &config)?;
        let boxes = mesh
            .indices
            .iter()
            .map(|tri| {
                let mut bounds = Aabb::empty();
                for i in tri.to_array() {
                    let p = mesh.vertices[i as usize];
                    let xz = [f64::from(p.x), f64::from(p.z)];
                    bounds.include(Aabb { min: xz, max: xz });
                }
                bounds
            })
            .collect::<Vec<_>>();
        let index = Bvh::try_build(&boxes).map_err(|_| BakeError::InvalidSurface)?;
        let fingerprint = source::fingerprint(&mesh, &tags, &settings, grid, &config);
        Ok(Self {
            mesh,
            index,
            settings: Arc::new(settings),
            grid,
            config,
            fingerprint,
        })
    }
    /// Index a triangle soup with the same canonical ordering as [`Self::new`].
    pub fn from_soup(
        source: &RawSurface3d,
        settings: Bake3dSettings,
        grid: TileGridSpec,
    ) -> Result<Self, BakeError> {
        Self::new(IndexedSurface3d::from_soup(source)?, settings, grid)
    }
    /// Immutable source identity, independent of job order and request obstacles.
    pub fn fingerprint(&self) -> [u8; 32] {
        self.fingerprint
    }
    /// World grid for all products.
    pub fn grid(&self) -> TileGridSpec {
        self.grid
    }
    /// Padding in world units, including the three-cell contour margin.
    pub fn required_border(&self) -> f64 {
        f64::from(self.config.border_size) * self.cell_size()
    }
    /// Actual horizontal spacing after fitting an integral number of cells.
    pub fn cell_size(&self) -> f64 {
        self.grid.tile_size / f64::from(self.config.tile_size)
    }
    /// Shared vertical voxel spacing in world units.
    pub fn cell_height(&self) -> f64 {
        self.config.cell_height.into()
    }

    /// Rasterize one padded tile. Empty jobs retain their provenance.
    /// Supply every obstacle touching the padded footprint. When moving an
    /// obstacle, update the union of [`Self::affected_tiles`] for both boxes.
    pub fn bake_tile(
        &self,
        coord: TileCoord,
        request_revision: u64,
        obstacles: &[&dyn VoxelObstacle3d],
    ) -> Result<TileBakeResult, BakeError> {
        for obstacle in obstacles {
            source::validate_box(obstacle.bounds())?;
        }
        let limits = source::bounds(self.grid, coord)?;
        let mut result = TileBakeResult {
            coord,
            request_revision,
            source_fingerprint: self.fingerprint,
            product: None,
        };
        let Some((input, c, frame)) = self.tile_input(coord, limits)? else {
            return Ok(result);
        };
        let (compact, faces) = pipeline(
            |field| input.rasterize(field, &c, &frame),
            &c,
            &frame,
            &self.settings,
            obstacles,
        )?;
        if faces.is_empty() {
            return Ok(result);
        }
        if compact.width != c.width
            || compact.height != c.height
            || compact.border_size != c.border_size
        {
            return Err(BakeError::InvalidSettings);
        }
        let mut tile = SurfaceBuilder::default();
        let side = f64::from(c.cell_size * f32::from(c.tile_size));
        for mut face in faces {
            for p in &mut face.points {
                for (axis, limit) in limits.iter().enumerate() {
                    let value = p[axis * 2];
                    p[axis * 2] = if value <= 0. {
                        limit[0]
                    } else if value >= side {
                        limit[1]
                    } else {
                        // Recover exact contour knots without snapping detail samples.
                        let index = (value / f64::from(c.cell_size)).round();
                        let offset = if f64::from(index as f32 * c.cell_size) == value {
                            index * self.cell_size()
                        } else {
                            self.grid.tile_size * (value / side)
                        };
                        (limit[0] + offset).min(limit[1])
                    };
                }
            }
            tile.add(face, self.settings.profile)?;
        }
        if !tile.triangles.is_empty() {
            let surface = LocalSurface {
                vertices: tile.vertices,
                triangles: tile.triangles,
                areas: tile.areas,
            };
            let evidence = BorderEvidence::capture(
                &surface,
                limits,
                self.cell_size(),
                &compact,
                frame.vertical,
            );
            result.product = Some(BakedTile3d { surface, evidence });
        }
        Ok(result)
    }
    /// Bake the unmodified source at revision zero.
    pub fn bake_all(&self) -> Result<TiledBuild3d, BakeError> {
        self.bake_all_with_obstacles(&[])
    }
    /// Bake all occupied coordinates with one obstacle snapshot at revision zero.
    pub fn bake_all_with_obstacles(
        &self,
        obstacles: &[&dyn VoxelObstacle3d],
    ) -> Result<TiledBuild3d, BakeError> {
        let mut build = TiledBuild3d::new(self);
        for coord in self.occupied_tiles()? {
            build.replace(self.bake_tile(coord, 0, obstacles)?)?;
        }
        Ok(build)
    }
}

/// Cache of completed jobs and empty-tile revisions, ordered by tile key.
#[derive(Debug)]
pub struct TiledBuild3d {
    grid: TileGridSpec,
    config: Config,
    settings: Arc<Bake3dSettings>,
    fingerprint: [u8; 32],
    tiles: BTreeMap<TileCoord, TileBakeResult>,
}
impl TiledBuild3d {
    /// Start with no tiles, accepting only products of this source.
    pub fn new(baker: &TiledBaker3d) -> Self {
        Self {
            grid: baker.grid,
            config: baker.config.clone(),
            settings: baker.settings.clone(),
            fingerprint: baker.fingerprint,
            tiles: BTreeMap::new(),
        }
    }
    /// Replace one coordinate, rejecting foreign or older jobs before mutation.
    pub fn replace(&mut self, result: TileBakeResult) -> Result<(), BakeError> {
        if result.source_fingerprint != self.fingerprint {
            return Err(BakeError::SourceMismatch);
        }
        if self
            .tiles
            .get(&result.coord)
            .is_some_and(|old| old.request_revision > result.request_revision)
        {
            return Err(BakeError::StaleRevision);
        }
        self.tiles.insert(result.coord, result);
        Ok(())
    }
    /// Reconcile cached borders and cook all sheets in canonical order.
    /// Returns `None` when every product is empty.
    pub fn compile(&self) -> Result<Option<CookedBundle3d>, BakeError> {
        let mut stitch = Stitch::default();
        for (&coord, result) in &self.tiles {
            if let Some(tile) = &result.product {
                stitch.append(coord, tile);
            }
        }
        stitch.finish(self.grid, &self.config, &self.settings)
    }
}

/// Bake and compile all occupied tiles. Use [`TiledBuild3d::compile`] directly
/// when an empty scene is a valid result.
pub fn bake_tiled_3d_to_bundle(
    input: &RawSurface3d,
    settings: &Bake3dSettings,
    grid: TileGridSpec,
) -> Result<CookedBundle3d, BakeError> {
    TiledBaker3d::from_soup(input, settings.clone(), grid)?
        .bake_all()?
        .compile()?
        .ok_or(BakeError::EmptySurface)
}
