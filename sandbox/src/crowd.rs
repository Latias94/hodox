use hodox_avoid::*;
use verim::Vec2;
const R: f32 = 0.2;
const SPAN: [f32; 2] = [0., 1.];
#[derive(Clone)]
pub struct Crowd {
    pub agents: [AvoidAgentInput; 30],
    pub eroded: bool,
    fallback: usize,
}

fn direction(i: usize) -> f32 {
    if i % 2 == 0 { 1. } else { -1. }
}

impl Crowd {
    pub fn new() -> Self {
        Self {
            agents: std::array::from_fn(|i| {
                let side = direction(i);
                AvoidAgentInput {
                    id: AvoidAgentId(i as u64),
                    position: Vec2::new(
                        8. - side * (2. + (i / 6) as f32 * 1.1 + ((i / 2) % 3) as f32 * 0.37),
                        4. + side * (0.25 + ((i / 2) % 3) as f32 * 0.74),
                    ),
                    velocity: Vec2::ZERO,
                    preferred_velocity: Vec2::ZERO,
                    max_speed: 1.4,
                    radius: R,
                    height_span: SPAN,
                }
            }),
            eroded: false,
            fallback: 0,
        }
    }

    fn walls(&self) -> Vec<WallSegment> {
        use WallClearanceConvention::*;
        let mut walls = Vec::new();
        for (start, end) in [(0.0_f32, 3.), (8., 5.)] {
            let mut wall = |a, b, clearance| {
                walls.push(WallSegment {
                    ends: [a, b],
                    clearance,
                    height_span: SPAN,
                })
            };
            if self.eroded {
                // Center-space walls enclose an already expanded jamb.
                let tip = end + (end - start).signum() * R;
                let left = Vec2::new(8. - R, tip);
                let right = Vec2::new(8. + R, tip);
                wall(Vec2::new(left.x, start), left, ErodedAgentCenter);
                wall(left, right, ErodedAgentCenter);
                wall(right, Vec2::new(right.x, start), ErodedAgentCenter);
            } else {
                wall(Vec2::new(8., start), Vec2::new(8., end), SolidBoundary);
            }
        }
        walls
    }

    pub fn step(&mut self, scratch: &mut AvoidScratch) {
        let walls = self.walls();
        for (i, a) in self.agents.iter_mut().enumerate() {
            let d = direction(i);
            // Approach on the right before committing to the narrow throat.
            let distance = (a.position.x - 8.) * d;
            let lane = 4. + d * 0.4;
            let goal = if distance < -1.2 || (distance < 0. && (a.position.y - 4.).abs() > 0.7) {
                Vec2::new(8. - d * 0.85, lane)
            } else if distance < 0.85 {
                Vec2::new(8. + d * 1.3, lane)
            } else {
                Vec2::new(
                    8. + d * (6.9 - (i / 6) as f32 * 0.74),
                    4. + d * (0.35 + ((i / 2) % 3) as f32 * 0.86),
                )
            };
            let v = goal - a.position;
            a.preferred_velocity = v * (a.max_speed / v.length().max(0.5));
        }
        let mut out = [AvoidOutcome::Feasible(Vec2::ZERO); 30];
        solve_orca_batch(
            &self.agents,
            &[],
            &walls,
            AvoidParams { horizon: 0.42 },
            scratch,
            &mut out,
        )
        .unwrap();
        self.fallback = 0;
        for (a, result) in self.agents.iter_mut().zip(out) {
            a.velocity = match result {
                AvoidOutcome::Feasible(v) => v,
                AvoidOutcome::Infeasible { fallback, .. } => {
                    self.fallback += 1;
                    fallback
                }
            };
            a.position += a.velocity * (1. / 30.);
        }
    }

    pub fn render(&self) -> String {
        let agents = self.agents.map(|a| [a.position.x, a.position.y]);
        let walls: Vec<_> = self
            .walls()
            .into_iter()
            .map(|w| w.ends.map(|p| [p.x, p.y]))
            .collect();
        let crossed = agents
            .iter()
            .enumerate()
            .filter(|(i, p)| (p[0] - 8.) * direction(*i) > 0.)
            .count();
        format!(
            r#""agents":{agents:?},"walls":{walls:?},"crossed":{crossed},"eroded":{},"fallback":{}"#,
            self.eroded, self.fallback
        )
    }
}
