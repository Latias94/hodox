#![forbid(unsafe_code)]

mod crowd;
mod planar;
mod ship;

use hodox::{filter::*, identity::*, *};
use std::sync::Arc;
use verim::{DVec2 as P, DVec3 as Q, fp_guard::DeterministicFpGuard};
use wasm_bindgen::prelude::*;

const A: TileCoord = TileCoord(0, 0);
fn area() -> NavAreaId {
    NavAreaId::new(0).unwrap()
}

fn profile() -> AgentProfile {
    AgentProfile::new(0.25, 1., 0.5, 1.).unwrap()
}

fn filter() -> NavQueryFilter {
    NavQueryFilter::new(profile(), NavAreaMask::ALL)
}

fn rect<V: SurfacePoint>(left: f64, right: f64, top: f64, bottom: f64) -> Arc<NavTile<V>> {
    let vertices = [(left, top), (right, top), (right, bottom), (left, bottom)]
        .map(|(x, z)| V::from_xyz(Q::new(x, 0., z)));
    Arc::new(
        NavTile::new(
            vertices,
            [[0, 1, 2], [0, 2, 3]],
            [area(); 2],
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap(),
    )
}

#[derive(Clone)]
struct Host {
    tick: u64,
    progress: [u32; 6],
    edits: planar::Edits,
    crowd: crowd::Crowd,
}

struct Saved {
    host: Host,
    yard: Arc<NavSnapshot<P>>,
    harbor: Arc<NavSnapshot<Q>>,
    digest: String,
}

#[wasm_bindgen]
pub struct SandboxSim {
    scenario: u8,
    yard: planar::Yard,
    harbor: ship::Harbor,
    host: Host,
    scratch: hodox_avoid::AvoidBatchScratch,
    saved: Saved,
}

impl Default for SandboxSim {
    fn default() -> Self {
        Self::new()
    }
}

impl SandboxSim {
    fn scene(scenario: u8) -> Self {
        let _fp = DeterministicFpGuard::enter();
        let yard = planar::Yard::new(scenario == 2);
        let harbor = ship::Harbor::new();
        let host = Host {
            tick: 0,
            progress: [0; 6],
            edits: planar::Edits::default(),
            crowd: crowd::Crowd::new(),
        };
        let saved = Saved {
            yard: yard.world.capture(),
            harbor: harbor.world.capture(),
            host: host.clone(),
            digest: String::new(),
        };
        let mut sim = Self {
            scenario,
            yard,
            harbor,
            host,
            scratch: hodox_avoid::AvoidBatchScratch::with_capacity(30, 0, 6),
            saved,
        };
        sim.saved.digest = sim.digest();
        sim
    }

    fn digest(&self) -> String {
        let bytes = match self.scenario {
            0 => self.harbor.world.digest(),
            3 => return String::new(),
            _ => self.yard.world.digest(),
        };
        bytes.iter().map(|b| format!("{b:02x}")).collect()
    }
}
#[wasm_bindgen]
impl SandboxSim {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self::scene(0)
    }

    pub fn set_scenario(&mut self, id: u8) {
        if id < 4 {
            *self = Self::scene(id);
        }
    }

    pub fn step(&mut self) {
        let _fp = DeterministicFpGuard::enter();
        let h = &mut self.host;
        h.tick += 1;
        match self.scenario {
            0 => self.harbor.step(h.tick, &mut h.progress),
            1 => self.yard.step(&mut h.edits, h.tick),
            3 => h.crowd.step(&mut self.scratch),
            _ => {}
        }
    }

    pub fn toggle_obstacle(&mut self, x: f64, y: f64) {
        let _fp = DeterministicFpGuard::enter();
        if self.scenario == 1 {
            self.yard
                .edit(&mut self.host.edits, self.host.tick, P::new(x, y));
        }
    }

    pub fn toggle_breach(&mut self) {
        let _fp = DeterministicFpGuard::enter();
        if self.scenario == 2 {
            self.yard.breach(&mut self.host.edits);
        }
    }

    pub fn toggle_gate(&mut self) {
        let _fp = DeterministicFpGuard::enter();
        if self.scenario == 0 {
            self.harbor.cycle();
        }
    }

    pub fn toggle_clearance(&mut self) {
        if self.scenario == 3 {
            self.host.crowd.eroded = !self.host.crowd.eroded;
        }
    }

    pub fn capture_snapshot(&mut self) {
        self.saved = Saved {
            host: self.host.clone(),
            yard: self.yard.world.capture(),
            harbor: self.harbor.world.capture(),
            digest: self.digest(),
        };
    }

    pub fn restore_snapshot(&mut self) {
        self.host = self.saved.host.clone();
        self.yard.world.restore(&self.saved.yard);
        self.harbor.world.restore(&self.saved.harbor);
    }

    pub fn render_state_json(&self) -> String {
        let _fp = DeterministicFpGuard::enter();
        let scene = match self.scenario {
            0 => self.harbor.render(&self.host.progress),
            3 => self.host.crowd.render(),
            _ => self.yard.render(&self.host.edits),
        };
        format!(
            r#"{{"scenario":{},"tick":{},"savedTick":{},"digest":"{}","savedDigest":"{}",{scene}}}"#,
            self.scenario,
            self.host.tick,
            self.saved.host.tick,
            self.digest(),
            self.saved.digest
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::Value;
    fn state(sim: &SandboxSim) -> Value {
        serde_json::from_str(&sim.render_state_json()).unwrap()
    }

    fn advance(sim: &mut SandboxSim, n: usize) {
        for _ in 0..n {
            sim.step();
        }
    }

    #[test]
    fn boarding_respects_committed_traversals() {
        let mut sim = SandboxSim::new();
        let initial = state(&sim);
        advance(&mut sim, 95);
        sim.toggle_gate();
        assert_eq!(state(&sim)["gate"], "DrainOnly");
        advance(&mut sim, 80);
        let drained = state(&sim);
        assert_ne!(initial["deck"], drained["deck"]);
        assert_eq!(drained["boarded"], 1);
        sim.toggle_gate();
        assert_eq!(state(&sim)["gate"], "Closed");
        advance(&mut sim, 100);
        assert_eq!(state(&sim)["boarded"], 1);
        sim.toggle_gate();
        advance(&mut sim, 220);
        assert_eq!(state(&sim)["boarded"], 6);
    }

    #[test]
    fn carve_stage_rollback_publish_remove() {
        let mut sim = SandboxSim::scene(1);
        sim.toggle_obstacle(8., 4.);
        let masked = state(&sim);
        assert_eq!(masked["phase"], "Masked");
        assert_eq!(masked["spans"], serde_json::json!([]));
        assert!(!masked["masks"].as_array().unwrap().is_empty());
        advance(&mut sim, 15);
        assert_eq!(state(&sim)["phase"], "Staged");
        sim.capture_snapshot();
        advance(&mut sim, 12);
        let carved = state(&sim);
        assert_eq!(carved["phase"], "Published");
        assert_eq!(carved["spans"], serde_json::json!([[0., 3.25], [4.75, 8.]]));
        assert!(carved["route"].as_array().unwrap().len() > 2);
        sim.restore_snapshot();
        advance(&mut sim, 12);
        assert_eq!(state(&sim), carved);
        sim.toggle_obstacle(8., 4.);
        advance(&mut sim, 30);
        assert_eq!(state(&sim)["spans"], serde_json::json!([[0., 8.]]));
        sim.toggle_obstacle(3.2, 2.45);
        advance(&mut sim, 30);
        assert_eq!(state(&sim)["phase"], "Published");
    }

    fn rotated_box_on_seam(yaw: f64) -> SandboxSim {
        let _fp = DeterministicFpGuard::enter();
        let mut sim = SandboxSim::scene(1);
        sim.toggle_obstacle(8., 4.);
        // The frontend draws axis-aligned boxes. Rotate the same footprint
        // through a native transaction to exercise the OBB publication path.
        let world = &mut sim.yard.world;
        let mut tx = world.begin_transaction();
        tx.upsert_obstacle(
            ObstacleId(0),
            DynamicObstacle::obb(P::new(8., 4.), P::splat(0.5), yaw),
        );
        world.commit(tx).unwrap();
        advance(&mut sim, 27);
        sim
    }

    #[test]
    fn rotated_box_narrows_both_seam_openings() {
        let frame = state(&rotated_box_on_seam(0.5));
        assert_eq!(frame["phase"], "Published");
        let spans = frame["spans"].as_array().unwrap();
        assert_eq!(spans.len(), 2);
        assert!(spans[0][1].as_f64().unwrap() < 3.25);
        assert!(spans[1][0].as_f64().unwrap() > 4.75);
    }

    #[test]
    fn corner_on_seam_stays_masked_on_precision_loss() {
        let mut sim = rotated_box_on_seam(std::f64::consts::FRAC_PI_4);
        let frame = state(&sim);
        assert_eq!(frame["phase"], "Deferred");
        assert_eq!(frame["spans"], serde_json::json!([]));
        assert!(!frame["masks"].as_array().unwrap().is_empty());
        sim.toggle_obstacle(8., 4.);
        advance(&mut sim, 27);
        assert_eq!(state(&sim)["spans"], serde_json::json!([[0., 8.]]));
    }

    #[test]
    fn breach_changes_directed_portals_and_restores_digest() {
        let mut sim = SandboxSim::scene(2);
        let closed = state(&sim);
        assert_eq!(closed["route"], serde_json::json!([]));
        assert_eq!(closed["digest"].as_str().unwrap().len(), 64);
        sim.toggle_breach();
        let open = state(&sim);
        assert_ne!(closed["digest"], open["digest"]);
        assert_eq!(open["variant"], 1);
        assert_eq!(open["delta"].as_array().unwrap().len(), 2);
        assert!(!open["route"].as_array().unwrap().is_empty());
        sim.restore_snapshot();
        assert_eq!(state(&sim), closed);
        sim.toggle_breach();
        sim.capture_snapshot();
        sim.toggle_breach();
        assert_eq!(state(&sim)["variant"], 0);
        sim.restore_snapshot();
        assert_eq!(state(&sim)["digest"], open["digest"]);
    }

    #[test]
    fn opposing_agents_cross_with_either_clearance() {
        for eroded in [false, true] {
            let mut sim = SandboxSim::scene(3);
            if eroded {
                sim.toggle_clearance();
            }
            let initial = state(&sim);
            assert_eq!(initial["agents"].as_array().unwrap().len(), 30);
            advance(&mut sim, 240);
            let end = state(&sim);
            assert_eq!(end["eroded"], eroded);
            assert_eq!(end["crossed"], 30, "{end}");
            sim.restore_snapshot();
            assert_eq!(state(&sim)["agents"], initial["agents"]);
        }
    }
}
