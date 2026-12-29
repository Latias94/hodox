//! Independent, allocation-permitted Dijkstra reference for small route fixtures.
//!
//! The oracle deliberately has no dependency on `hodox`'s frontier or tie-breaking
//! implementation. Callers provide the finite directed state graph produced by a
//! fixture, including the terminal goal-arrival edge.

use core::cmp::Ordering;
use std::collections::BTreeMap;

/// A state kind used by the M1 reference model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ReferenceState {
    /// Query origin anchor.
    Start,
    /// Directed continuous portal entry.
    Portal {
        /// Logical surface identity.
        surface: u64,
        /// Direction of travel.
        direction: u8,
        /// Canonical portal interval identity.
        interval: u64,
    },
    /// Directed off-mesh exit.
    Link {
        /// Link identity.
        link: u64,
        /// Whether this traverses from end to start.
        reverse: bool,
        /// Fixture-wide logical departure surface.
        from: u64,
        /// Fixture-wide logical landing surface.
        to: u64,
    },
    /// Arrival at one member of a multi-goal request, in input order.
    GoalAt(usize),
    /// Terminal destination arrival.
    Goal,
}

/// One directed reference transition.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReferenceEdge {
    /// Destination state.
    pub to: ReferenceState,
    /// Non-negative transition cost.
    pub cost: f64,
}

/// A route returned by the independent solver.
#[derive(Debug, Clone, PartialEq)]
pub struct ReferenceRoute {
    /// Exact state sequence represented by the fixture's binary64 costs.
    pub states: Vec<ReferenceState>,
    /// Accumulated cost, including the final segment to the destination.
    pub cost: f64,
}

// Keep the signed rounding residual in both the heap and the distance map.
// A rounded tie in the high word need not be an equal-cost arrival.
#[derive(Debug, Clone, Copy, Default, PartialEq, PartialOrd)]
struct Distance(f64, f64);

impl Distance {
    fn extend(self, edge: f64) -> Option<Self> {
        // Knuth TwoSum, with no magnitude ordering assumption.
        fn two_sum(a: f64, b: f64) -> (f64, f64) {
            let sum = a + b;
            let b_part = sum - a;
            (sum, (a - (sum - b_part)) + (b - b_part))
        }
        let (leading, error) = two_sum(self.0, edge);
        let (tail, remainder) = two_sum(self.1, error);
        let (hi, lo) = two_sum(leading, tail);
        let (hi, lo) = two_sum(hi, lo + remainder);
        (hi.is_finite() && lo.is_finite()).then_some(Self(hi, lo))
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct QueueEntry {
    cost: Distance,
    state: ReferenceState,
}

impl Eq for QueueEntry {}

impl Ord for QueueEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .partial_cmp(&self.cost)
            .expect("only finite distances enter the frontier")
            .then_with(|| other.state.cmp(&self.state))
    }
}

impl PartialOrd for QueueEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Solve a finite directed state graph by brute-force Dijkstra.
pub fn solve_dijkstra(
    graph: &BTreeMap<ReferenceState, Vec<ReferenceEdge>>,
    start: ReferenceState,
) -> Option<ReferenceRoute> {
    let mut frontier = std::collections::BinaryHeap::new();
    let mut distance = BTreeMap::new();
    let mut parent = BTreeMap::new();
    distance.insert(start, Distance::default());
    frontier.push(QueueEntry {
        cost: Distance::default(),
        state: start,
    });
    while let Some(QueueEntry { cost, state }) = frontier.pop() {
        if distance.get(&state).copied() != Some(cost) {
            continue;
        }
        if state == ReferenceState::Goal {
            let mut states = Vec::new();
            let mut current = state;
            states.push(current);
            while let Some(previous) = parent.get(&current).copied() {
                current = previous;
                states.push(current);
            }
            states.reverse();
            return Some(ReferenceRoute {
                states,
                cost: cost.0 + cost.1,
            });
        }
        for edge in graph.get(&state).into_iter().flatten() {
            if !edge.cost.is_finite() || edge.cost < 0.0 {
                continue;
            }
            let Some(next_cost) = cost.extend(edge.cost) else {
                continue;
            };
            let old = distance.get(&edge.to).copied();
            if old.is_none_or(|value| next_cost < value) {
                distance.insert(edge.to, next_cost);
                parent.insert(edge.to, state);
                frontier.push(QueueEntry {
                    cost: next_cost,
                    state: edge.to,
                });
            }
        }
    }
    None
}

/// Settle all directed arrivals once. Each `GoalAt(i)` must include the
/// last in-face walk. A zero-cost edge joins those arrivals to a common sink.
/// Heap order settles equal-cost goal indices in input order before the sink.
pub fn solve_dijkstra_to_any(
    mut graph: BTreeMap<ReferenceState, Vec<ReferenceEdge>>,
    start: ReferenceState,
    goal_count: usize,
) -> Option<(usize, ReferenceRoute)> {
    for index in 0..goal_count {
        graph.insert(
            ReferenceState::GoalAt(index),
            vec![ReferenceEdge {
                to: ReferenceState::Goal,
                cost: 0.,
            }],
        );
    }
    let route = solve_dijkstra(&graph, start)?;
    let [.., ReferenceState::GoalAt(index), ReferenceState::Goal] = route.states.as_slice() else {
        return None;
    };
    Some((*index, route))
}
