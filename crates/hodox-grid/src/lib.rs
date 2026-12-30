//! Deterministic navigation for square and axial hex grids.
//!
//! Keep map storage indices, graph cells and world positions separate. Convert
//! staggered indices with [`StaggeredIsoAdapter`] or [`HexOffsetAdapter`].
//! Search, floods and visibility use integer [`GridCell`] coordinates throughout.
//! Use [`GridProjection`] for steering and wall geometry. As with other `verim`
//! users, enter a deterministic floating-point guard per simulation worker tick.
//!
//! # Plan a route and roll back a terrain change
//!
//! ```
//! use hodox_grid::{AreaMaskRule, ChunkedGrid, CornerCutting, GridCell, GridError,
//!     GridScratch, GridTopology, SearchOptions};
//!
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
//! grid.set_rect_blocked(goal, goal, true)?;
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
