use super::*;

type Probe<'a> = dyn FnMut(u8, &mut dyn FnMut()) + 'a;

pub(super) struct Trace<'a> {
    pub hash: CanonicalHasher,
    id: u8,
    probe: &'a mut Probe<'a>,
}

impl<'a> Trace<'a> {
    pub fn new(id: u8, probe: &'a mut Probe<'a>) -> Self {
        let mut hash = CanonicalHasher::new("hodox.gate-a.scenario.v2");
        hash.field(&[id]);
        Self { hash, id, probe }
    }

    pub fn hot<T>(&mut self, query: impl FnOnce() -> T) -> T {
        let mut query = Some(query);
        let mut result = None;
        (self.probe)(self.id, &mut || {
            result = Some(query.take().expect("probe repeated query")());
        });
        result.expect("probe skipped query")
    }

    fn count(&mut self, len: usize) {
        self.hash.field(&(len as u64).to_le_bytes());
    }

    pub fn point(&mut self, p: impl SurfacePoint) {
        for v in p.xyz().to_array() {
            self.hash.field(&v.to_bits().to_le_bytes());
        }
    }

    pub fn path<V: SurfacePoint>(&mut self, view: &NavView<V>, start: V, end: V) -> PathOutput<V> {
        let mut scratch = QueryScratch::with_capacity(256, 128);
        let mut out = PathOutput::with_capacity(128);
        let mut pulled = Vec::with_capacity(128);
        let q = view.query();
        self.hot(|| {
            assert_eq!(
                q.find_path(start, end, filter(), WORK, &mut scratch, &mut out),
                SearchOutcome::Complete
            );
            assert_eq!(
                q.pull_funnel(&out.corridor, WORK, &mut scratch, &mut pulled),
                SearchOutcome::Complete
            );
        });
        assert_eq!(out.steps, pulled);
        self.hash.field(&out.cost.to_bits().to_le_bytes());
        self.steps(&out.steps);
        self.steps(&pulled);
        out
    }

    pub fn steps<V: SurfacePoint>(&mut self, steps: &[NavPathStep<V>]) {
        self.count(steps.len());
        for &step in steps {
            match step {
                NavPathStep::Surface(p) => {
                    self.hash.field(&[0]);
                    self.point(p);
                }
                NavPathStep::OffMeshLink {
                    id,
                    start,
                    end,
                    crossing,
                    traversal,
                    tag,
                } => {
                    self.hash.field(&[1]);
                    self.hash.field(&id.0.to_le_bytes());
                    assert_eq!(crossing.link, id);
                    self.hash.field(&[crossing.reverse as u8]);
                    self.surface(crossing.from);
                    self.surface(crossing.to);
                    self.point(start);
                    self.point(end);
                    let OffMeshKind(kind) = traversal;
                    self.hash.field(&kind.to_le_bytes());
                    self.hash.field(&tag.to_le_bytes());
                }
            }
        }
    }

    pub fn delta(&mut self, delta: &PortalDelta) {
        self.count(delta.link_policies.len());
        for &(id, policy) in &delta.link_policies {
            self.hash.field(&id.0.to_le_bytes());
            self.hash.field(&[policy as u8]);
        }
        self.count(delta.portals.len());
        for event in &delta.portals {
            match event {
                PortalChange::Added(p) => {
                    self.hash.field(&[0]);
                    self.portal(*p);
                }
                PortalChange::Updated(old, new) => {
                    self.hash.field(&[1]);
                    self.portal(**old);
                    self.portal(*new);
                }
                PortalChange::Removed(p) => {
                    self.hash.field(&[2]);
                    self.portal(*p);
                }
            }
        }
    }

    fn portal(&mut self, p: RegionalPortal) {
        let (kind, island, id, part, reverse) = match p.id {
            PortalId::Seam(id, r) => (0, 0, id, 0, r),
            PortalId::IslandSeam(i, id, r) => (1, i.0, id, 0, r),
            PortalId::Segment((i, id), part, r) => (2, i.0, id, part, r),
            PortalId::Link(key) => {
                assert_eq!((key.from, key.to), (p.from, p.to));
                (3, 0, key.link.0, 0, key.reverse)
            }
        };
        self.hash.field(&[kind, u8::from(reverse)]);
        self.hash.field(&island.to_le_bytes());
        self.hash.field(&id.to_le_bytes());
        self.hash.field(&part.to_le_bytes());
        for k in [p.from, p.to] {
            self.surface(k);
        }
        self.hash.field(&p.stamp);
    }
    pub fn surface(&mut self, k: SurfaceKey) {
        self.hash.field(&k.island.0.to_le_bytes());
        self.hash.field(&k.incarnation.0.to_le_bytes());
        self.hash.field(&k.tile.0.to_le_bytes());
        self.hash.field(&k.tile.1.to_le_bytes());
        self.hash.field(&k.sheet.0.to_le_bytes());
        self.hash.field(&k.face.0.to_le_bytes());
    }
}
