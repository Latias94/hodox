use super::*;
const SHIP: IslandId = IslandId(1);
const DOCK: Q = Q::new(6., 0., 4.);
const BOARD: Q = Q::new(0.4, 0., 0.);
const WAIT: u32 = 90;
const LANDED: u32 = 150;

pub struct Harbor {
    pub world: NavWorld3d,
    link: OffMeshLinkId,
}

fn pose(t: u64) -> IslandPose3d {
    let phase = (t % 720) as f32 * std::f32::consts::TAU / 720.;
    let (s, c) = verim::math::sin_cos(phase);
    IslandPose3d::new(
        Q::new(9. + 0.45 * f64::from(c), 0., 4. + 0.45 * f64::from(s)),
        0.24 * f64::from(s),
    )
    .unwrap()
}

fn target(i: usize) -> Q {
    Q::new(
        2.5 + (i % 3) as f64 * 0.85,
        0.,
        if i < 3 { -0.65 } else { 0.65 },
    )
}

fn xy(p: Q) -> [f64; 2] {
    [p.x, p.z]
}

impl Harbor {
    pub fn new() -> Self {
        let mut world = NavWorld3d::new();
        let link = world.allocate_link_id().unwrap();
        let mut tx = world.begin_transaction();
        tx.mount_tile(A, rect(0., 6.5, 1.5, 6.5));
        tx.mount_island(SHIP, pose(0));
        tx.mount_tile_on_island(SHIP, A, rect(0., 5.5, -1.85, 1.85));
        tx.upsert_anchored_link(
            link,
            OffMeshLinkDesc {
                start: LinkAnchor::IslandLocal {
                    island: IslandId(0),
                    point: DOCK,
                },
                end: LinkAnchor::IslandLocal {
                    island: SHIP,
                    point: BOARD,
                },
                bidirectional: true,
                area: area(),
                tag: 4,
                traversal: NavTraversalKind::OffMesh(7),
                cost_multiplier: 1.,
                max_snap_distance: 0.05,
            },
            OffMeshLinkPolicy::Open,
        );
        world.commit(tx).unwrap();
        Self { world, link }
    }

    pub fn cycle(&mut self) {
        use OffMeshLinkPolicy::*;
        let next = match self.world.view().policy(self.link).unwrap() {
            Open => DrainOnly,
            DrainOnly => Closed,
            Closed => Open,
        };
        let mut tx = self.world.begin_transaction();
        tx.set_link_policy(self.link, next);
        self.world.commit(tx).unwrap();
    }

    pub fn step(&mut self, t: u64, progress: &mut [u32; 6]) {
        self.world.set_island_pose(SHIP, pose(t)).unwrap();
        let v = self.world.view();
        let policy = v.policy(self.link).unwrap();
        let previous = *progress;
        for (i, p) in progress.iter_mut().enumerate() {
            if i > 0 && *p < WAIT && previous[i - 1] < *p + 18 {
                continue;
            }
            if *p == WAIT {
                // Only commit the crossing if a complete route uses this link.
                if !policy.permits(false) {
                    continue;
                }
                let mut path = PathOutput::with_capacity(32);
                let goal = v.island(SHIP).unwrap().pose.local_to_world(target(i));
                let result = v.query().find_path(
                    DOCK,
                    goal,
                    filter(),
                    QueryBudget(500),
                    &mut QueryScratch::with_capacity(64, 32),
                    &mut path,
                );
                if result != SearchOutcome::Complete
                    || !path
                        .steps
                        .iter()
                        .any(|s| matches!(s,NavPathStep::OffMeshLink{id,..} if *id==self.link))
                {
                    continue;
                }
            } else if *p > WAIT && *p < LANDED && !policy.permits(true) {
                *p = WAIT;
                continue;
            }
            if *p < LANDED + 60 {
                *p += 1;
            }
        }
    }

    pub fn render(&self, progress: &[u32; 6]) -> String {
        let v = self.world.view();
        let pose = v.island(SHIP).unwrap().pose;
        let deck: Vec<_> = v
            .tile_on_island(SHIP, A)
            .unwrap()
            .vertices()
            .iter()
            .map(|&p| xy(pose.local_to_world(p)))
            .collect();
        let plank = v.link(self.link).unwrap().points.map(xy);
        let gate = v.policy(self.link).unwrap();
        let mut agents = Vec::new();
        for (i, &p) in progress.iter().enumerate() {
            let start = Q::new(
                0.85 + (i % 3) as f64 * 0.8,
                0.,
                if i < 3 { 3.15 } else { 4.85 },
            );
            let at = if p <= WAIT {
                start.lerp(DOCK, f64::from(p) / f64::from(WAIT))
            } else if p < LANDED {
                DOCK.lerp(pose.local_to_world(BOARD), f64::from(p - WAIT) / 60.)
            } else {
                pose.local_to_world(BOARD.lerp(target(i), f64::from(p - LANDED) / 60.))
            };
            agents.push(xy(at));
        }
        let boarded = progress.iter().filter(|&&p| p >= LANDED).count();
        format!(
            r#""deck":{deck:?},"plank":{plank:?},"agents":{agents:?},"gate":"{gate:?}","boarded":{boarded}"#
        )
    }
}
