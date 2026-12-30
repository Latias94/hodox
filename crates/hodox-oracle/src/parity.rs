//! Gate A replay fixtures. Only fixed-width, little-endian observations enter
//! the BLAKE3 streams. Target metadata belongs to the runner, outside the hash.

use hodox::{filter::*, hash::CanonicalHasher, identity::*, seam::*, *};
use verim::{DVec2 as P, DVec3 as Q, fp_guard::DeterministicFpGuard, simd::SimdMode};

mod carve;
mod crowd;
mod grid;
mod ship;
mod siege;
mod trace;
use trace::Trace;

/// Domain-separated BLAKE3 observations for the five Gate A fixtures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GateAParityReport {
    /// Siege, admission and portable state.
    pub scenario_1: [u8; 32],
    /// Coupled carving and rollback.
    pub scenario_2: [u8; 32],
    /// Docking, boarding and rebasing.
    pub scenario_3: [u8; 32],
    /// Opposing crowds in a narrow doorway.
    pub scenario_4: [u8; 32],
    /// Grid tactics, flow-driven avoidance and runtime tilemap compilation.
    pub scenario_5: [u8; 32],
    /// The five digests in scenario order.
    pub gate_a_digest: [u8; 32],
}

const MODES: &[SimdMode] = &[
    SimdMode::Wide4,
    #[cfg(target_arch = "x86_64")]
    SimdMode::Avx2,
    SimdMode::Auto,
];

/// Run all fixtures and check available SIMD modes against Scalar4.
/// A violated fixture invariant or backend disagreement aborts qualification.
#[must_use]
pub fn run_gate_a_parity() -> GateAParityReport {
    run_gate_a_parity_with_probe(|_, query| query())
}

/// Replay the same fixtures with a caller-supplied hot query measurement.
/// The probe receives the scenario number and must invoke the query once.
/// Scratch provisioning, world edits and checkpoint codecs stay outside it.
#[must_use]
pub fn run_gate_a_parity_with_probe(
    mut probe: impl FnMut(u8, &mut dyn FnMut()),
) -> GateAParityReport {
    let _guard = DeterministicFpGuard::enter();
    let corpus = |mode| (verim::parity_digest(mode), verim::parity_digest_f64(mode));
    let reference = corpus(SimdMode::Scalar4);
    for &mode in MODES {
        assert_eq!(corpus(mode), reference, "verim {mode:?}");
    }
    let mut combined = CanonicalHasher::new("hodox.gate-a.v3");
    let mut run = |id, scenario: fn(&mut Trace<'_>)| {
        let mut trace = Trace::new(id, &mut probe);
        scenario(&mut trace);
        let digest = trace.hash.finish();
        combined.field(&digest);
        digest
    };
    GateAParityReport {
        scenario_1: run(1, siege::run),
        scenario_2: run(2, carve::run),
        scenario_3: run(3, ship::run),
        scenario_4: run(4, crowd::run),
        scenario_5: run(5, grid::run),
        gate_a_digest: combined.finish(),
    }
}

const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const TRIANGLES: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];
const BORDER: u64 = 4;
const SOLID: WallClearanceConvention = WallClearanceConvention::SolidBoundary;
const WORK: QueryBudget = QueryBudget(20_000);

fn profile() -> AgentProfile {
    AgentProfile::new(0.125, 0.5, 0.5, 1.).unwrap()
}
fn filter() -> NavQueryFilter {
    NavQueryFilter::new(profile(), NavAreaMask::ALL)
}
fn area() -> NavAreaId {
    NavAreaId::new(0).unwrap()
}
fn seam() -> SeamBinding {
    let flat = SeamHeightProfile::new(vec![(0., 0.), (1., 0.)]).unwrap();
    SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: BORDER,
            sheet: SurfaceSheetId(0),
            interval: [0., 1.],
            provenance: SeamProvenance::SharedSourceEdge(11),
            outgoing: flat.clone(),
            incoming: flat,
        },
    }
}
