//! Deterministic navigation for square and axial hex grids.
//!
//! [Website](https://frankorz.com/hodox/) · [Interactive sandbox](https://frankorz.com/hodox/sandbox/) ·
//! [Source](https://github.com/Latias94/hodox) · [Host integration](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md)
//!
//! Standalone `#![no_std]` + `alloc` crate depending only on [`verim`] and pure
//! `blake3`. Keep map storage indices, logical graph cells and world positions
//! separate: convert staggered indices with [`StaggeredIsoAdapter`] or
//! [`HexOffsetAdapter`], run integer search/flood/visibility on [`GridCell`],
//! and project centers or directed walls with [`GridProjection`]. Enter a
//! [`DeterministicFpGuard`](verim::fp_guard::DeterministicFpGuard) on each
//! simulation worker tick.
//!
//! # Capabilities
//!
//! | Workload | Entry points | Notes |
//! | --- | --- | --- |
//! | Shortest paths | [`ChunkedGrid::find_path_astar_into`], [`ChunkedGrid::find_path_jps_into`] | Integer tie-breaks; JPS accelerates uniform `Square8` with `CornerCutting::Never`. |
//! | Movement ranges | [`compute_reachable_into`] | Bounded Dijkstra with `CellAccess::StopOnEnter` zones of control and path reconstruction. |
//! | Multi-goal flow | [`compute_flow_field_into`], [`sample_flow_direction`] | One reverse flood drives an entire squad; pair with [`extract_wall_segments_into`] -> `hodox-avoid`. |
//! | Visibility & LOS | [`compute_fov_into`], [`has_line_of_sight_square`], [`has_line_of_sight_hex`] | Symmetric shadowcasting on squares, exact rational sight on hexes; separate `opaque` flag. |
//! | Edits & rollback | [`ChunkedGrid::set_cell`], [`ChunkedGrid::edit_batch`], [`ChunkedGrid::capture_snapshot`] | Use `edit_batch` for sparse multi-cell updates (rebuilds each touched chunk once) and `mount_chunk` for dense patches. |
//!
//! # Plan a route, batch-edit terrain and roll back
//!
//! ```
//! use hodox_grid::{AreaMaskRule, CellData, ChunkedGrid, CornerCutting, GridCell, GridError,
//!     GridScratch, GridTopology, SearchOptions, verim::fp_guard::DeterministicFpGuard};
//!
//! let _guard = DeterministicFpGuard::enter();
//! let topology = GridTopology::Square8 { corner_cutting: CornerCutting::Never };
//! let mut grid = ChunkedGrid::from_dimensions(topology, 8, 8, 4)?;
//! let start = GridCell::new(0, 0);
//! let goal = GridCell::new(5, 3);
//! let mut scratch = GridScratch::with_capacity(64);
//! let mut cells = Vec::with_capacity(64);
//! let rule = AreaMaskRule::default();
//! let stats = grid.find_path_jps_into(start, goal, &rule, SearchOptions::default(),
//!     &mut scratch, &mut cells)?.unwrap();
//! assert_eq!(stats.total_cost, 3 * 14 + 2 * 10);
//! assert_eq!(cells.len(), 6);
//!
//! let saved = grid.capture_snapshot();
//! let blocked = CellData { blocked: true, ..Default::default() };
//! grid.edit_batch([(goal, blocked), (GridCell::new(4, 3), blocked)])?;
//! assert!(grid.find_path_astar(start, goal, &rule, SearchOptions::default(),
//!     &mut scratch)?.is_none());
//! grid.restore_snapshot(&saved);
//! assert!(grid.get_cell(goal).unwrap().is_passable(1));
//! # Ok::<(), GridError>(())
//! ```
//!
//! # Query a movement range and a shared goal
//!
//! ```
//! use hodox_grid::{AreaMaskRule, ChunkedGrid, GridCell, GridError, GridScratch,
//!     GridTopology, SearchOptions, compute_flow_field, compute_reachable};
//!
//! let grid = ChunkedGrid::from_dimensions(GridTopology::Hex, 6, 6, 3)?;
//! let mut scratch = GridScratch::with_capacity(36);
//! let a = GridCell::axial(1, 2);
//! let b = GridCell::axial(3, 0);
//! let rule = AreaMaskRule::default();
//! let opts = SearchOptions::default();
//! let range = compute_reachable(&grid, a, 20, &rule, opts, &mut scratch)?;
//! let field = compute_flow_field(&grid, &[b], None, 20, &rule, opts, &mut scratch)?;
//! assert_eq!(range.cost(b), Some(20));
//! assert_eq!(range.cost(b), field.integration_cost(a));
//! assert_eq!(field.best_neighbor(a), Some(GridCell::axial(2, 1)));
//! # Ok::<(), GridError>(())
//! ```
//!
//! Reuse [`GridScratch`] and the output buffers for `_into` queries. These calls
//! never grow their buffers. On [`GridError::ScratchTooSmall`] discard partial
//! output and retry with larger buffers. Host [`GridRule`] hooks must also avoid
//! allocations for an allocation-free tick. Rectangle arguments are inclusive.

#![forbid(unsafe_code)]
#![no_std]
#![warn(missing_docs, missing_debug_implementations)]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png",
    html_favicon_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark.svg"
)]

extern crate alloc;

pub use verim;

mod coords;
mod dijkstra;
mod projection;
mod scratch;
mod search;
mod storage;
mod vision;
mod walls;

pub use coords::*;
pub use dijkstra::*;
pub use projection::*;
pub use scratch::GridScratch;
pub use search::*;
pub use storage::*;
pub use vision::*;
pub use walls::*;
