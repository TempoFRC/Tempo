// pathfinding: shortest-path search over the visibility graph.
//
// Given a visibility graph and two endpoint nodes, return the shortest
// collision-free path. Every edge in the graph already has line-of-sight
// (visibility_graph guarantees that), so any sequence of edges is valid;
// the search only has to pick the shortest one.
//
// Algorithm: Dijkstra. Non-negative edge weights, no heuristic, exact
// shortest path.

use crate::visibility_graph::{Retry, VisibilityGraph};
use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

// public types

/// result of a successful pathfinding search.
///
/// `path` is a list of node indices in the input graph, starting with the
/// start node and ending with the end node. `total_distance_m` is the sum
/// of edge weights along the path, the shortest distance from start to end
/// that respects obstacle avoidance.
#[derive(Debug, Clone, PartialEq)]
pub struct SearchResult {
    pub path: Vec<usize>,
    pub total_distance_m: f64,
}

/// a fully-resolved plan, ready for the trajectory generator to consume.
///
/// unlike `SearchResult`, which deals in graph node indices, `PlannedPath`
/// is in world coordinates. Callers of `find_path` always get this back.
#[derive(Debug, Clone, PartialEq)]
pub struct PlannedPath {
    pub waypoints: Vec<crate::field::Point2d>,
    pub total_distance_m: f64,
}

// the algorithm

/// Dijkstra's shortest-path algorithm on a visibility graph.
///
/// returns `Some(SearchResult)` if a path exists from `start` to `end`,
/// `None` if the graph is disconnected between them.
///
/// `start == end` yields a one-node path of zero distance; an out-of-range
/// index panics.
pub fn dijkstra(graph: &VisibilityGraph, start: usize, end: usize) -> Option<SearchResult> {
    dijkstra_skipping(graph, start, end, |_, _| false)
}

/// a plan's route over its built graph: [`dijkstra`] without the edges a
/// direct one makes redundant. An edge into a node the start reaches
/// directly, or out of a node that reaches the goal directly, is never
/// shorter than that direct edge but by rounding (the triangle
/// inequality). A chain of nodes along the direct edge's line can sum an
/// ulp shorter than it, and which of the two a lazy build happened to
/// sweep would decide the route: the cached and the uncached plan would
/// part.
fn plan_route(graph: &VisibilityGraph) -> Option<SearchResult> {
    plan_probe::add(plan_probe::SEARCHES, 1);
    plan_probe::raise(plan_probe::NODES, graph.len() as u64);
    plan_probe::raise(plan_probe::STAGE, 1);
    plan_route_skipping(graph, |_, _| false)
}

/// [`plan_route`] over the edges `skip` does not name as well.
pub(crate) fn plan_route_skipping(
    graph: &VisibilityGraph,
    skip: impl Fn(usize, usize) -> bool,
) -> Option<SearchResult> {
    let (start, end) = (graph.start_index(), graph.end_index());
    let n = graph.len();
    let mut from_start = vec![false; n];
    for &(v, _) in graph.neighbors(start) {
        from_start[v] = true;
    }
    let to_end: Vec<bool> = (0..n).map(|u| graph.has_edge(u, end)).collect();
    dijkstra_skipping(graph, start, end, |u, v| {
        skip(u, v) || (u != start && from_start[v]) || (v != end && to_end[u])
    })
}

/// [`dijkstra`] over the edges `skip` does not name, each by its two
/// nodes in the order driven.
pub(crate) fn dijkstra_skipping(
    graph: &VisibilityGraph,
    start: usize,
    end: usize,
    skip: impl Fn(usize, usize) -> bool,
) -> Option<SearchResult> {
    assert!(start < graph.len(), "start index out of bounds");
    assert!(end < graph.len(), "end index out of bounds");

    // Trivial case: already at the destination.
    if start == end {
        return Some(SearchResult {
            path: vec![start],
            total_distance_m: 0.0,
        });
    }

    let n = graph.len();
    let mut scratch = SEARCH_SCRATCH.with(|kept| kept.take());

    // `dist[i]` is the current best-known distance from start to node i.
    // Infinity means "not yet reached."
    let dist = &mut scratch.dist;
    dist.clear();
    dist.resize(n, f64::INFINITY);
    dist[start] = 0.0;

    // `prev[i]` is the predecessor of node i on the shortest path known so
    // far. Walking these backwards from end reconstructs the path.
    // `usize::MAX` is the "no predecessor" sentinel.
    let prev = &mut scratch.prev;
    prev.clear();
    prev.resize(n, usize::MAX);

    // min-heap on (distance, node) via Reverse; OrdF64 supplies Ord.
    let mut queue: BinaryHeap<Reverse<(OrdF64, usize)>> =
        BinaryHeap::from(std::mem::take(&mut scratch.queue));
    queue.clear();
    queue.push(Reverse((OrdF64(0.0), start)));
    plan_probe::count(plan_probe::SEARCH_RUNS, 1);

    while let Some(Reverse((OrdF64(d), u))) = queue.pop() {
        // a plan nothing will read stops here ([`crate::worker_pool`])
        crate::worker_pool::stop_if_cancelled();
        plan_probe::count(plan_probe::HEAP_POPS, 1);
        // the same node can appear in the queue multiple times (once per
        // relaxation). An entry whose distance exceeds the finalized one is
        // stale and gets skipped.
        if d > dist[u] {
            plan_probe::count(plan_probe::STALE_POPS, 1);
            continue;
        }

        // Early exit: popping the end node finalizes its distance, and no
        // further work can improve anything on the path to it.
        if u == end {
            break;
        }

        // Relax each neighbor: if going through u is shorter than the best
        // distance recorded for v, update v's distance and predecessor, and
        // push the new distance into the queue.
        for &(v, edge_weight) in graph.neighbors(u) {
            if skip(u, v) {
                continue;
            }
            let new_dist = d + edge_weight;
            if new_dist < dist[v] {
                dist[v] = new_dist;
                prev[v] = u;
                queue.push(Reverse((OrdF64(new_dist), v)));
            }
        }
    }

    scratch.queue = queue.into_vec();
    let found = dist[end];
    // if end's distance is still infinite, there's no path.
    if found.is_infinite() {
        scratch.keep();
        return None;
    }

    // walk the predecessor chain backwards from end to start, then reverse.
    let mut path = Vec::new();
    let mut cur = end;
    loop {
        path.push(cur);
        if cur == start {
            break;
        }
        // Safety: if dist[end] is finite, the predecessor chain from end
        // must terminate at start. A missing predecessor (usize::MAX) here
        // would indicate a bug in the relaxation logic.
        debug_assert_ne!(prev[cur], usize::MAX, "broken predecessor chain");
        cur = prev[cur];
    }
    path.reverse();
    scratch.keep();

    Some(SearchResult {
        path,
        total_distance_m: found,
    })
}

/// a search's distances, predecessors and queue, which a thread keeps for
/// its next search ([`dijkstra_skipping`]) while they hold no more than
/// [`SearchScratch::KEPT_NODES`] nodes
#[derive(Default)]
struct SearchScratch {
    dist: Vec<f64>,
    prev: Vec<usize>,
    queue: Vec<Reverse<(OrdF64, usize)>>,
}

impl SearchScratch {
    const KEPT_NODES: usize = 1 << 14;

    /// keep these for the thread's next search, when they are small enough
    fn keep(self) {
        if self.dist.capacity() <= Self::KEPT_NODES && self.queue.capacity() <= 4 * Self::KEPT_NODES
        {
            SEARCH_SCRATCH.with(|kept| kept.set(self));
        }
    }
}

thread_local! {
    static SEARCH_SCRATCH: std::cell::Cell<SearchScratch> = std::cell::Cell::new(SearchScratch::default());
}

// path smoothing
//
// after Dijkstra produces a path through a visibility graph, intermediate
// nodes can sometimes be dropped: if the path goes A -> B -> C and A->C has clear
// LOS, B is present only because the graph's node set routed through it. The
// visibility graphs built in this crate include every clear edge between their
// nodes, tested against the real obstacle geometry (a circle's ring nodes
// sample only where a path may bend), so a shortest path rarely keeps such a
// node: mostly one collinear with its neighbors, where both routes tie. The
// smoothing pass tests shortcuts under the same clearance model as the edges.

/// drop unnecessary intermediate waypoints from a path.
///
/// takes a `path` of node indices and produces a shorter sequence with the
/// same endpoints, removing any waypoint whose neighbors have clear line-
/// of-sight between them.
///
/// `obstacles` is the hard set the graph was built from
/// (`GamePack::planning_sets`).
///
/// `robot_radius_m` is the clearance a shortcut must keep from every obstacle,
/// the same radius the graph's corner nodes were inflated by.
///
/// Complexity: O(path.len() * obstacles.len()) worst case. Cheap compared
/// to graph construction.
pub fn smooth_path(
    path: &[usize],
    graph: &VisibilityGraph,
    obstacles: &[&crate::field::Obstacle],
    robot_radius_m: f64,
) -> Vec<usize> {
    smooth_path_with_footprint(
        path,
        graph,
        obstacles,
        robot_radius_m,
        None,
        &crate::visibility_graph::SweepHeading::Travel,
    )
}

/// [`smooth_path`], but shortcut legality honors the swept robot footprint when
/// one is configured. A shortcut is admitted under exactly the clearance model
/// the graph's edges were: the swept footprint, or without one the swept
/// circle of `robot_radius_m`. A shortcut chord tested any looser could pass
/// centimeters from an obstacle corner that the corner-hug route cleared,
/// close enough for the real robot to clip it.
pub fn smooth_path_with_footprint(
    path: &[usize],
    graph: &VisibilityGraph,
    obstacles: &[&crate::field::Obstacle],
    robot_radius_m: f64,
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
) -> Vec<usize> {
    if path.len() <= 2 {
        return path.to_vec();
    }
    let sweep = crate::visibility_graph::SweepCtx::new(robot_radius_m, footprint, sweep, obstacles);
    smooth_path_with_ctx(path, graph, obstacles, &sweep, (&[], robot_radius_m))
}

/// [`smooth_path_with_footprint`] against the [`SweepCtx`] the graph's edges
/// were tested with, so a plan derives its clearance context once. A
/// shortcut from or into an end outside the field bounds (`node_bounds`)
/// comes into them as the graph's edges from that end do
/// ([`crate::visibility_graph::comes_into_bounds`], at `robot_radius_m`).
///
/// [`SweepCtx`]: crate::visibility_graph::SweepCtx
pub(crate) fn smooth_path_with_ctx(
    path: &[usize],
    graph: &VisibilityGraph,
    obstacles: &[&crate::field::Obstacle],
    sweep: &crate::visibility_graph::SweepCtx,
    (node_bounds, robot_radius_m): (&[crate::field::KeepIn], f64),
) -> Vec<usize> {
    // paths of 2 or fewer nodes have nothing to smooth.
    if path.len() <= 2 {
        return path.to_vec();
    }

    let mut result = Vec::with_capacity(path.len());
    result.push(path[0]);

    // `anchor` is the last node committed to the result; the loop looks for
    // the farthest node reachable from it with clear LOS.
    let mut anchor = 0usize;

    // walk through the intermediate nodes. If `anchor` has LOS to the node
    // after the current one, the current node is unnecessary; skip it.
    // Otherwise, commit the current node as the new anchor.
    //
    // Shortcuts use no escape exemptions: a Dijkstra edge admitted via an
    // endpoint escape stays in the path as-is (the shortcut test fails and the
    // intermediate node is kept).
    for i in 1..path.len() - 1 {
        crate::worker_pool::stop_if_cancelled();
        let anchor_point = graph.node(path[anchor]);
        let next_point = graph.node(path[i + 1]);
        // for corner<->corner pairs the graph's edge set is this predicate:
        // corners pass keep_in_gate unconditionally and carry no escape
        // exemptions, so build-time admission <=> exemption-free LOS. Only
        // pairs touching the start/end nodes (indices 0/1, which do carry
        // exemptions in the graph but must not here) need a fresh sweep.
        let clear = if path[anchor] >= 2 && path[i + 1] >= 2 {
            graph.has_edge(path[anchor], path[i + 1])
        } else {
            // an end outside the field takes its own way in, as its graph
            // edges do; the chord between the two ends is left as the
            // direct plan takes it
            let direct = path[anchor] < 2 && path[i + 1] < 2;
            let comes_in = |end: usize, at: crate::field::Point2d, other: crate::field::Point2d| {
                end >= 2
                    || crate::visibility_graph::comes_into_bounds(
                        at,
                        other,
                        node_bounds,
                        sweep,
                        robot_radius_m,
                    )
            };
            (direct
                || (comes_in(path[anchor], anchor_point, next_point)
                    && comes_in(path[i + 1], next_point, anchor_point)))
                && crate::visibility_graph::line_of_sight_with_ctx(
                    anchor_point,
                    next_point,
                    obstacles,
                    sweep,
                )
        };
        if !clear {
            result.push(path[i]);
            anchor = i;
        }
        // Otherwise: skip path[i], keep looking farther ahead
    }

    // the end node is always in the result.
    result.push(path[path.len() - 1]);
    result
}

// high-level find_path
//
// the one-call API. Takes a game pack, a start and end point (heading plays
// no part), alliance, and robot radius; returns a sequence of waypoints the
// robot should drive through.

/// plan a path through the field, returning a sequence of waypoints in world
/// coordinates (meters), or `None` if no route exists (e.g. the start or end is
/// boxed inside an obstacle).
///
/// the returned path starts at `start`, ends at `end`, is collision-checked
/// against real obstacle geometry, and is as short as any piecewise-linear
/// obstacle-avoiding path can be. It must also stay inside every `keep_in`
/// region (each eroded by the robot radius; see [`crate::field::KeepIn`]).
///
/// Terrain a segment opts into via `.cross(id)` is passed in `cross_mask` (bit
/// `i` = `pack.terrain[i]` is crossable this segment): crossed terrain is treated
/// as **free space** (omitted from the obstacle set), and any terrain *not*
/// crossed is a hard obstacle (routed around), so crossings follow the mask and
/// nothing else. There is no incline pricing, heading gate, or stall gate;
/// physical bump realism is modelled in the simulator. This is the single
/// pathfinding entry point the replanner and FFI planning calls consume.
#[allow(clippy::too_many_arguments)]
pub fn find_path(
    pack: &crate::field::GamePack,
    start: crate::field::Point2d,
    end: crate::field::Point2d,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    cross_mask: u64,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
) -> Option<PlannedPath> {
    find_path_with_footprint(
        pack,
        start,
        end,
        alliance,
        robot_radius_m,
        avoid_mask,
        cross_mask,
        extra_obstacles,
        keep_in,
        None,
        &crate::visibility_graph::SweepHeading::Travel,
    )
}

/// bakes and serves [`CornerSubgraph`]s so repeated plans over the same
/// static world skip the O(n^2) corner sweep, the dominant cost of a plan.
/// what is cached is a field index: nothing in it depends on where the robot
/// is or where it's going, so every plan stays fully live.
///
/// Keyed by everything that shapes the corner set: the pack's source text
/// ([`crate::field::PackSource`]), masks, radius, footprint, keep-in, the
/// alliance-filtered custom obstacles, and the containment drop-mask (which
/// terrain shapes were released because the start/goal sits on them).
/// Alliance itself is not a key component; see [`GraphKey`]. Packs parsed
/// from different text keep separate entries in one cache; a pack edited
/// through its public fields after parsing needs a cache of its own.
/// [`plan_cache_for_pack`] gives each live pack one. Entries are compared
/// structurally, and a bounded ring evicts the oldest.
pub struct PlanGraphCache {
    entries: std::sync::Mutex<CacheEntries>,
    /// the routes of the latest plans, by their inputs ([`PathMemo`])
    paths: std::sync::Mutex<PathMemo>,
    /// whether a key's first plan builds over corners swept as its route
    /// needs them and the key bakes on its next plan
    /// ([`PlanGraphCache::deferring`])
    defers: bool,
    /// the spline certificates of the latest fits ([`CertificateMemo`])
    certificates: std::sync::Mutex<CertificateMemo>,
    /// the turning certificates of the latest trajectories
    /// ([`TurnCertificates`])
    turns: std::sync::Mutex<TurnCertificates>,
    /// the speed bounds the latest velocity profiles bisected
    /// ([`PlanGraphCache::interval_bounds`])
    intervals: crate::trajectory::IntervalBounds,
    /// the convex pieces of the polygons its plans have split, shared by
    /// every key ([`crate::visibility_graph::PieceStore`])
    pieces: std::sync::Arc<crate::visibility_graph::PieceStore>,
    /// the wall time of each leg plan made over this cache while timing is
    /// on ([`PlanGraphCache::time_plans`])
    plan_times: PlanTimes,
    /// the autos over this cache's pack that have started and not finished
    /// ([`PlanGraphCache::auto_running`]), during which no retry bake
    /// starts a slot
    autos_running: std::sync::Arc<std::sync::atomic::AtomicUsize>,
    /// the background bakes of retry corners plans over this cache asked
    /// for ([`bake_wanted_retries`]), which an auto's start cancels
    retry_jobs: std::sync::Mutex<Vec<crate::worker_pool::Ticket<()>>>,
    /// Bounded fitting and profiling records for preview and margin planning.
    reuse: std::sync::OnceLock<crate::plan_reuse::PlanReuse>,
    /// Whether margin planning has enabled interval-speed reuse.
    clearance: std::sync::atomic::AtomicBool,
}

/// A started auto over a cache's pack, counted while it lives
/// ([`PlanGraphCache::auto_running`]).
pub(crate) struct RunningAuto(std::sync::Arc<std::sync::atomic::AtomicUsize>);

impl Drop for RunningAuto {
    fn drop(&mut self) {
        self.0.fetch_sub(1, std::sync::atomic::Ordering::Relaxed);
    }
}

/// whether a cache times the leg plans made over it, and a record of each
/// ([`PlanRecord`]). Off, a plan reads one relaxed flag.
#[derive(Default)]
struct PlanTimes {
    on: std::sync::atomic::AtomicBool,
    records: std::sync::Mutex<Vec<PlanRecord>>,
}

/// One leg plan a probe timed ([`PlanGraphCache::time_plans`]), recorded
/// whole by the thread that made it, so plans that finish together on two
/// workers keep their own times and phases.
#[doc(hidden)]
#[derive(Debug, Clone)]
pub struct PlanRecord {
    /// the plan's wall time in nanoseconds
    pub ns: u64,
    /// every bit of the trajectory it found, `None` when it found no route
    pub digest: Option<u64>,
    /// what each phase took and counted ([`plan_probe`])
    pub phases: plan_probe::Phases,
}

/// What each phase of the leg plan running on this thread took and counted,
/// kept while a probe times the plans ([`PlanGraphCache::time_plans`]).
/// Every count is behind one thread-local flag, read once per phase or
/// graph search.
#[doc(hidden)]
pub mod plan_probe {
    use std::cell::Cell;

    /// nanoseconds in the routes' graph searches, smoothing included
    pub const PATH_NS: usize = 0;
    /// nanoseconds in the retries after a key's first build found no route
    pub const RETRY_NS: usize = 1;
    /// nanoseconds smoothing the routes found
    pub const SMOOTH_NS: usize = 2;
    /// nanoseconds fitting the spline
    pub const SPLINE_NS: usize = 3;
    /// nanoseconds profiling the velocity
    pub const PROFILE_NS: usize = 4;
    /// nanoseconds checking a face-travel body along its actual headings
    pub const HEADING_NS: usize = 5;
    /// the latest stage a graph search reached: 1 the first build, 2 its
    /// own nodes, 3 contact runs
    pub const STAGE: usize = 6;
    /// plans refused before any search: by the barriers, or for an end
    /// deep inside an obstacle
    pub const WALLED: usize = 7;
    /// routes served from the cache's kept routes
    pub const KEPT: usize = 8;
    /// nodes of the largest graph searched
    pub const NODES: usize = 9;
    /// graph searches made
    pub const SEARCHES: usize = 10;
    /// keys the cache held no entry for
    pub const MISSES: usize = 11;
    /// the duration of the trajectory found, in microseconds
    pub const DRIVE_US: usize = 12;

    // The words below are counted only in a build compiled with
    // `TEMPO_PLAN_COUNTERS` set ([`COUNTING`]) and read zero in any other.

    /// in the last graph a plan built, the nodes with an edge, by family:
    /// corner and arc nodes, wall-band candidates, outline corners, the
    /// plan's own nodes other than contact nodes, and contact nodes
    pub const ACTIVE_CORNER: usize = 13;
    pub const ACTIVE_WALL: usize = 14;
    pub const ACTIVE_OUTLINE: usize = 15;
    pub const ACTIVE_OWN: usize = 16;
    pub const ACTIVE_CONTACT: usize = 17;
    /// contact nodes off their end's run, whose edges a build drops
    pub const CONTACT_LOST: usize = 18;
    /// pairs a build judged before their sweep ([`crate::visibility_graph`]
    /// `EdgeRules::candidate`), and of those the pairs an earlier build of
    /// the plan judged, by the nodes' places and roles
    pub const CANDIDATES: usize = 19;
    pub const CANDIDATES_SEEN: usize = 20;
    /// edges swept, those an earlier build of the plan swept between the
    /// same places and roles, and endpoint rows served from the plan's
    /// earlier builds
    pub const SWEEPS: usize = 21;
    pub const SWEEPS_SEEN: usize = 22;
    pub const SWEEPS_KEPT: usize = 23;
    /// graph searches run inside the builds and plan searches (shortest
    /// ways, distance fields, A*), their queue pops and the stale pops
    pub const SEARCH_RUNS: usize = 24;
    pub const HEAP_POPS: usize = 25;
    pub const STALE_POPS: usize = 26;
    /// spline segments certified, those refused, the sum of the intervals
    /// at which the refusals fell (0 the first of 50), the refusals in the
    /// last interval, the refusals by an interpolation chord, and the
    /// interval tests the refused certifications made
    pub const CERTS: usize = 27;
    pub const CERT_REJECTS: usize = 28;
    pub const CERT_REJECT_AT: usize = 29;
    pub const CERT_REJECT_LAST: usize = 30;
    pub const CERT_REJECT_CHORD: usize = 31;
    pub const CERT_REJECT_TESTS: usize = 32;
    /// interval tests every certification made
    pub const CERT_TESTS: usize = 33;
    /// contact proofs of a segment against an endpoint or authored knot,
    /// and those the plan made before for the same segment and anchor
    pub const CONTACT_PROOFS: usize = 34;
    pub const CONTACT_PROOFS_SEEN: usize = 35;
    /// correctly rounded arctangents and sines or cosines, the arctangents
    /// that took the accurate path for a magnitude gap and for an uncertain
    /// rounding, the sines and cosines that took theirs, and the fused
    /// multiply-adds made in software and of those from integers
    pub const TRIG_CALLS: usize = 36;
    pub const ATAN2_GAP: usize = 37;
    pub const ATAN2_ROUNDING: usize = 38;
    pub const SIN_COS_ACCURATE: usize = 39;
    pub const FMA_SOFT: usize = 40;
    pub const FMA_INTEGER: usize = 41;
    /// nanoseconds in the graph builds' pair admission, their node
    /// outlines and their settling
    pub const ADMIT_NS: usize = 42;
    pub const OUTLINES_NS: usize = 43;
    pub const SETTLE_NS: usize = 44;
    /// nanoseconds certifying spline segments
    pub const CERT_NS: usize = 45;
    /// how many words a plan's phases take
    pub const WORDS: usize = 46;

    /// one plan's phase words, indexed by the constants above
    pub type Phases = [u64; WORDS];

    /// a word of a plan's phases, before the plan has made it
    #[allow(clippy::declare_interior_mutable_const)]
    const ZERO: Cell<u64> = Cell::new(0);

    thread_local! {
        static ON: Cell<bool> = const { Cell::new(false) };
        static COUNTS: [Cell<u64>; WORDS] = const { [ZERO; WORDS] };
    }

    thread_local! {
        /// the keys [`seen`] has met in this plan, in a counting build
        static SEEN: std::cell::RefCell<std::collections::HashSet<[u64; 5]>> =
            std::cell::RefCell::new(std::collections::HashSet::new());
    }

    /// whether this build counts ([`count`]): one compiled with
    /// `TEMPO_PLAN_COUNTERS` set, which only the leg-plan-time probe is, as
    /// the counting costs time and plan times come from a build without it
    pub(crate) const COUNTING: bool = option_env!("TEMPO_PLAN_COUNTERS").is_some();

    /// Start keeping this thread's phases, from zero.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub(crate) fn begin() {
        COUNTS.with(|words| words.iter().for_each(|w| w.set(0)));
        if COUNTING {
            SEEN.with(|seen| seen.borrow_mut().clear());
        }
        ON.with(|on| on.set(true));
    }

    /// Add `n` to the counter `word` in a counting build ([`COUNTING`]),
    /// while this thread keeps its phases.
    #[inline(always)]
    pub(crate) fn count(word: usize, n: u64) {
        if COUNTING {
            add(word, n);
        }
    }

    /// Set the counter `word` to `n`, as [`count`] counts.
    #[inline(always)]
    pub(crate) fn count_set(word: usize, n: u64) {
        if COUNTING && on() {
            COUNTS.with(|words| words[word].set(n));
        }
    }

    /// whether this plan met `key` before, counting builds only; the key is
    /// kept for the plan's later questions
    #[inline(always)]
    pub(crate) fn seen(key: [u64; 5]) -> bool {
        if COUNTING && on() {
            return !SEEN.with(|seen| seen.borrow_mut().insert(key));
        }
        false
    }

    /// The moment a counted phase starts, as [`count`] counts.
    #[inline(always)]
    pub(crate) fn count_start() -> Option<std::time::Instant> {
        if COUNTING {
            start()
        } else {
            None
        }
    }

    /// Stop keeping this thread's phases, and what they came to.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub(crate) fn end() -> Phases {
        ON.with(|on| on.set(false));
        COUNTS.with(|words| std::array::from_fn(|i| words[i].get()))
    }

    /// whether this thread keeps its phases
    #[inline]
    pub(crate) fn on() -> bool {
        ON.with(Cell::get)
    }

    /// Add `n` to `word`.
    #[inline]
    pub(crate) fn add(word: usize, n: u64) {
        if on() {
            COUNTS.with(|words| words[word].set(words[word].get() + n));
        }
    }

    /// Raise `word` to `n` when it is below.
    #[inline]
    pub(crate) fn raise(word: usize, n: u64) {
        if on() {
            COUNTS.with(|words| words[word].set(words[word].get().max(n)));
        }
    }

    /// The moment a timed phase starts, while this thread keeps its phases.
    #[inline]
    pub(crate) fn start() -> Option<std::time::Instant> {
        on().then(std::time::Instant::now)
    }

    /// Add the time since `began` to `word`.
    #[inline]
    pub(crate) fn stop(word: usize, began: Option<std::time::Instant>) {
        if let Some(began) = began {
            add(word, began.elapsed().as_nanos() as u64);
        }
    }
}

/// one certificate context's results ([`PlanGraphCache::certificates`]): by
/// segment, its ends and tangents as bits, whether the segment was
/// certified clear.
pub(crate) type Certificates = std::sync::Arc<std::sync::Mutex<WordMap<[u64; 9], bool>>>;

/// a map keyed by words, hashed as [`words_hash`] folds them: a segment's
/// certificate is looked up once per certification, and keys of a few
/// words need no keyed hash
pub(crate) type WordMap<K, V> =
    std::collections::HashMap<K, V, std::hash::BuildHasherDefault<WordHasher>>;

/// [`words_hash`]'s fold as a [`std::hash::Hasher`], its high half folded
/// into the low on finishing, since a map picks a key's bucket by the low
/// bits and a multiply carries no high bit down
#[derive(Default)]
pub(crate) struct WordHasher(u64);

impl std::hash::Hasher for WordHasher {
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }

    // a slice of words arrives as its bytes, eight to a word
    fn write(&mut self, bytes: &[u8]) {
        let mut chunks = bytes.chunks_exact(8);
        for chunk in &mut chunks {
            let mut word = [0; 8];
            word.copy_from_slice(chunk);
            self.write_u64(u64::from_le_bytes(word));
        }
        for &byte in chunks.remainder() {
            self.write_u64(u64::from(byte));
        }
    }

    fn write_u64(&mut self, word: u64) {
        self.0 = (self.0.rotate_left(5) ^ word).wrapping_mul(0x517c_c1b7_2722_0a95);
    }

    fn write_usize(&mut self, word: usize) {
        self.write_u64(word as u64);
    }
}

/// the spline certificates of the latest contexts. A segment's certificate
/// is a function of the segment and of what the certificate reads alone:
/// the obstacles, the swept outline and the regions it keeps to. A routed
/// preview fits a route again for every junction speed and boundary tangent
/// it settles, most of its segments unchanged: the rotation-target request
/// certifies 256 segments, 61 of them distinct.
#[derive(Default)]
struct CertificateMemo {
    /// each context's words with their hash ([`words_hash`]), results and
    /// latest use
    contexts: Vec<((u64, Vec<u64>), Certificates, u64)>,
    clock: u64,
}

/// how many contexts [`CertificateMemo`] keeps; past it the least recently
/// used goes first.
const CERTIFICATE_CONTEXTS: usize = 8;

/// how many segments one context keeps; past it the context starts over.
pub(crate) const CERTIFICATES_PER_CONTEXT: usize = 2048;

/// The results of the latest turning certificates
/// ([`crate::replanner::Replanner`]'s `turning_poses_clear`), each by every
/// bit of what the certificate reads: the trajectory, its samples, grid and
/// angular profile whole, and of the plan the pack, alliance, masks,
/// footprint, keep-ins and custom obstacles. A plan whose route the cache
/// kept builds the trajectory it built before to the bit, and asks the
/// same certificate again: a ten-leg auto run again over its pack's cache.
#[derive(Default)]
struct TurnCertificates {
    /// each certificate's key, result and latest use
    kept: Vec<(PathKey, bool, u64)>,
    /// the bytes the keys hold in all ([`PathKey::held_bytes`])
    bytes: usize,
    clock: u64,
}

/// how many certificates [`TurnCertificates`] keeps, and how many bytes
/// their keys may hold in all (2 MiB); past either the least recently used
/// goes first, and a key holding more than an eighth of the bytes is not
/// kept.
const TURN_CERTIFICATES: usize = 32;
const TURN_CERTIFICATE_BYTES: usize = 2 << 20;

/// the latest plans' inputs and routes. A plan is a function of its inputs
/// and of the cache entry whose corners it reads: an entry's corners are
/// made once, from the key it was entered for, and a plan of any key within
/// that key's heading tolerance routes over them. So a plan whose inputs
/// match an earlier one's to the bit, while the entry that plan read is
/// still in the cache, returns that plan's route. A routed
/// preview plans each leg again for every junction speed and boundary
/// tangent it settles: Depot Run plans 16 legs, 2 of them distinct.
#[derive(Default)]
struct PathMemo {
    entries: Vec<PathMemoEntry>,
    /// bumped on every recall and insertion, as [`CacheEntries::clock`] is
    clock: u64,
}

struct PathMemoEntry {
    key: PathKey,
    route: Option<PlannedPath>,
    /// the id of the cache entry the plan read its corners from or entered,
    /// if it got that far ([`PlanGraphCache::touch_graph`])
    entry: Option<u64>,
    last_used: u64,
}

/// how many plans [`PathMemo`] keeps; past it the least recently used goes
/// first. One routed preview plans a few distinct legs.
const PATH_MEMO_CAP: usize = 64;

/// every input of one [`find_path_with_footprint_cached`] call: each number
/// as its bits, so a match is exact (no tolerance, `-0.0` apart from `0.0`),
/// and the custom obstacles whole, which also carry names. The words' hash
/// ([`words_hash`]) tells two keys apart before their words are compared.
#[derive(Clone)]
pub(crate) struct PathKey {
    words: Vec<u64>,
    hash: u64,
    extra_obstacles: Vec<crate::field::Obstacle>,
}

impl PartialEq for PathKey {
    fn eq(&self, other: &Self) -> bool {
        self.hash == other.hash
            && words_equal(&self.words, &other.words)
            && self.extra_obstacles == other.extra_obstacles
    }
}

/// `mutex`'s guard when no other thread holds it (a poisoned one included),
/// else none. A plan that finds a memo taken plans without it, to the same
/// bits, so no plan waits on another thread's use of a memo: a robot's
/// loop thread shares its plan cache with background planners.
pub(crate) fn lock_if_free<T>(mutex: &std::sync::Mutex<T>) -> Option<std::sync::MutexGuard<'_, T>> {
    match mutex.try_lock() {
        Ok(guard) => Some(guard),
        Err(std::sync::TryLockError::Poisoned(poisoned)) => Some(poisoned.into_inner()),
        Err(std::sync::TryLockError::WouldBlock) => None,
    }
}

/// whether two runs of words are equal: an exclusive or folded over the
/// pairs, which a build compiles without a call to `memcmp`, a byte loop on
/// some targets.
pub(crate) fn words_equal(a: &[u64], b: &[u64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).fold(0, |differ, (x, y)| differ | (x ^ y)) == 0
}

/// a run of words folded into one: a rotate, an exclusive or and a multiply
/// by an odd constant per word, which tells two runs apart before they are
/// compared whole.
pub(crate) fn words_hash(words: &[u64]) -> u64 {
    words.iter().fold(words.len() as u64, |h, &w| {
        (h.rotate_left(5) ^ w).wrapping_mul(0x517c_c1b7_2722_0a95)
    })
}

/// How many words at each end of a run [`sampled_words_hash`] folds, and
/// the step between the words it folds of the rest.
const SAMPLED_HASH_ENDS: usize = 16;
const SAMPLED_HASH_STEP: usize = 8;

/// [`words_hash`]'s fold over a run's count, its first and last
/// [`SAMPLED_HASH_ENDS`] words and every [`SAMPLED_HASH_STEP`]th word
/// between, for runs of thousands of words that are compared whole wherever
/// their folds agree ([`PathKey`]'s equality): a trajectory's every bit is
/// nine words a sample, and two trajectories that differ at all differ in
/// most samples' times. A short run folds every word.
pub(crate) fn sampled_words_hash(words: &[u64]) -> u64 {
    if words.len() <= 2 * SAMPLED_HASH_ENDS + SAMPLED_HASH_STEP {
        return words_hash(words);
    }
    let fold = |h: u64, &w: &u64| (h.rotate_left(5) ^ w).wrapping_mul(0x517c_c1b7_2722_0a95);
    let (head, rest) = words.split_at(SAMPLED_HASH_ENDS);
    let (middle, tail) = rest.split_at(rest.len() - SAMPLED_HASH_ENDS);
    let h = head.iter().fold(words.len() as u64, fold);
    let h = middle.iter().step_by(SAMPLED_HASH_STEP).fold(h, fold);
    tail.iter().fold(h, fold)
}

impl PathKey {
    /// the bytes the key holds: itself, its words and its custom obstacles,
    /// each by the capacity it was allocated
    pub(crate) fn held_bytes(&self) -> usize {
        use crate::field::Shape;
        let obstacle = |o: &crate::field::Obstacle| {
            o.id.capacity()
                + o.note.as_ref().map_or(0, String::capacity)
                + match &o.shape {
                    Shape::Polygon { vertices } => {
                        vertices.capacity() * std::mem::size_of::<crate::field::Point2d>()
                    }
                    Shape::Rectangle { .. } | Shape::Circle { .. } => 0,
                }
        };
        std::mem::size_of::<Self>()
            + self.words.capacity() * std::mem::size_of::<u64>()
            + self.extra_obstacles.capacity() * std::mem::size_of::<crate::field::Obstacle>()
            + self.extra_obstacles.iter().map(obstacle).sum::<usize>()
    }

    /// the key of the answer that every route of these inputs is longer
    /// than `within_m` ([`find_path_within`])
    fn past(&self, within_m: f64) -> Self {
        let mut words = Vec::with_capacity(self.words.len() + 2);
        words.extend_from_slice(&self.words);
        words.extend([u64::MAX, within_m.to_bits()]);
        PathKey {
            hash: words_hash(&words),
            words,
            extra_obstacles: self.extra_obstacles.clone(),
        }
    }

    /// a key of `words` and the custom obstacles `extra_obstacles`, whole,
    /// for a run as long as a trajectory's bits: its hash folds a sample of
    /// the words ([`sampled_words_hash`])
    pub(crate) fn of_words(words: Vec<u64>, extra_obstacles: &[crate::field::Obstacle]) -> Self {
        PathKey {
            hash: sampled_words_hash(&words),
            words,
            extra_obstacles: extra_obstacles.to_vec(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn of(
        pack: &crate::field::GamePack,
        (start, end): (crate::field::Point2d, crate::field::Point2d),
        alliance: crate::field::Alliance,
        robot_radius_m: f64,
        (avoid_mask, cross_mask): (u64, u64),
        extra_obstacles: &[crate::field::Obstacle],
        keep_in: &[crate::field::KeepIn],
        footprint: Option<&crate::field::RobotFootprint>,
        sweep: &crate::visibility_graph::SweepHeading,
    ) -> Self {
        use crate::field::Alliance;
        let mut words = Vec::with_capacity(32);
        words.push(pack.source_id());
        push_point(&mut words, start);
        push_point(&mut words, end);
        words.push(match alliance {
            Alliance::Blue => 0,
            Alliance::Red => 1,
            Alliance::Neutral => 2,
        });
        words.extend([robot_radius_m.to_bits(), avoid_mask, cross_mask]);
        push_obstacles(&mut words, extra_obstacles.iter());
        push_keep_in(&mut words, keep_in);
        push_footprint(&mut words, footprint);
        push_sweep(&mut words, Some(sweep));
        PathKey {
            hash: words_hash(&words),
            words,
            extra_obstacles: extra_obstacles.to_vec(),
        }
    }
}

/// a graph key's parts that compare by tolerance or by `==`, as bits
fn key_words<'a>(
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: Option<&crate::visibility_graph::SweepHeading>,
    extra_obstacles: impl ExactSizeIterator<Item = &'a crate::field::Obstacle>,
    keep_in: &[crate::field::KeepIn],
) -> Vec<u64> {
    let mut words = Vec::with_capacity(32);
    push_footprint(&mut words, footprint);
    push_sweep(&mut words, sweep);
    push_obstacles(&mut words, extra_obstacles);
    push_keep_in(&mut words, keep_in);
    words
}

/// a point's coordinates as bits, onto a key's words
pub(crate) fn push_point(words: &mut Vec<u64>, p: crate::field::Point2d) {
    words.push(p.x_m.to_bits());
    words.push(p.y_m.to_bits());
}

/// obstacles' shapes as bits, onto a key's words
pub(crate) fn push_obstacles<'a>(
    words: &mut Vec<u64>,
    obstacles: impl ExactSizeIterator<Item = &'a crate::field::Obstacle>,
) {
    words.push(obstacles.len() as u64);
    for obstacle in obstacles {
        push_shape(words, &obstacle.shape);
    }
}

/// a shape as bits, onto a key's words
pub(crate) fn push_shape(words: &mut Vec<u64>, shape: &crate::field::Shape) {
    use crate::field::Shape;
    match shape {
        Shape::Rectangle { min, max } => {
            words.push(0);
            push_point(words, *min);
            push_point(words, *max);
        }
        Shape::Polygon { vertices } => {
            words.extend([1, vertices.len() as u64]);
            for &v in vertices {
                push_point(words, v);
            }
        }
        Shape::Circle { center, radius_m } => {
            words.push(2);
            push_point(words, *center);
            words.push(radius_m.to_bits());
        }
    }
}

/// keep-in regions as bits, onto a key's words
pub(crate) fn push_keep_in(words: &mut Vec<u64>, keep_in: &[crate::field::KeepIn]) {
    use crate::field::KeepIn;
    words.push(keep_in.len() as u64);
    for region in keep_in {
        match *region {
            KeepIn::Rect { min, max } => {
                words.push(0);
                push_point(words, min);
                push_point(words, max);
            }
            KeepIn::Circle { center, radius_m } => {
                words.push(1);
                push_point(words, center);
                words.push(radius_m.to_bits());
            }
        }
    }
}

/// a footprint, or none, as bits, onto a key's words
pub(crate) fn push_footprint(
    words: &mut Vec<u64>,
    footprint: Option<&crate::field::RobotFootprint>,
) {
    match footprint {
        None => words.push(0),
        Some(body) => {
            words.extend([1, body.vertices.len() as u64]);
            for &v in &body.vertices {
                push_point(words, v);
            }
            let e = body.extension;
            words.extend([e.front_m, e.back_m, e.left_m, e.right_m].map(f64::to_bits));
        }
    }
}

/// a sweep heading, or none, as bits, onto a key's words
pub(crate) fn push_sweep(
    words: &mut Vec<u64>,
    sweep: Option<&crate::visibility_graph::SweepHeading>,
) {
    use crate::visibility_graph::SweepHeading;
    match sweep {
        None => words.push(u64::MAX),
        Some(SweepHeading::Travel) => words.push(0),
        Some(SweepHeading::Hold(heading_rad)) => words.extend([1, heading_rad.to_bits()]),
        Some(SweepHeading::Rotating {
            start_rad,
            targets_rad,
        }) => {
            words.extend([2, start_rad.to_bits(), targets_rad.len() as u64]);
            words.extend(targets_rad.iter().map(|t| t.to_bits()));
        }
    }
}

/// a question a plan asks of a cache that other plans change, which the
/// runs of one planning job share ([`crate::worker_pool::shared_answer`]):
/// the cache, by its address, which the job keeps alive, and every input of
/// the question to the bit. Which entry a key finds steers a route: a key
/// matches an entry entered within its heading tolerance, whose corners were
/// swept at the heading of the plan that entered it, and two headings an ulp
/// apart can route apart over them ([`PathMemo`]). The kept route stands for
/// a plan over one such entry. The retry corners kept on an entry were made
/// at the heading of the plan or bake that first made them, and the corner
/// subgraph shares those reads the same way
/// ([`crate::visibility_graph::CornerSubgraph`]'s `kept`). Every other memo a
/// plan reads (certificates, interval bounds, convex pieces) returns the bits
/// its own work would make.
#[derive(PartialEq)]
enum CacheQuestion {
    /// the route kept for a plan's inputs ([`PlanGraphCache::kept_route`])
    KeptRoute(usize, PathKey),
    /// the entry a key finds ([`PlanGraphCache::lookup`])
    Entry(usize, Vec<u64>, Vec<crate::field::Obstacle>),
    /// the entry a key enters or finds entered ([`PlanGraphCache::put`])
    Enter(usize, Vec<u64>, Vec<crate::field::Obstacle>),
}

/// The state of a plan cache one plan read, recorded while [`record_reads`]
/// runs the plan on the calling thread: each entry a key found or entered,
/// each kept route, and each kept slot of a subgraph
/// ([`crate::visibility_graph::CornerSubgraph::kept`]). These are the reads
/// whose answer depends on what other plans did to the cache, the ones a
/// planning job's runs share ([`CacheQuestion`]); every other memo answers to
/// the bit what the plan would compute. [`PlanGraphCache::reads_stand`] says
/// whether a plan with the same inputs would read the same now, so a plan made
/// ahead is the plan made later. The record holds the subgraphs it read, so
/// the cache never evicts their entries while it lives.
#[derive(Default)]
pub(crate) struct CacheReads {
    /// the cache read, by address
    cache: Option<usize>,
    reads: Vec<CacheRead>,
    /// the baked subgraphs the plan read or entered, each with the plan's
    /// inputs for its key ([`crate::visibility_graph::RetryInputs`])
    held: Vec<(
        std::sync::Arc<crate::visibility_graph::CornerSubgraph>,
        crate::visibility_graph::RetryInputs,
    )>,
    /// set when the plan read state no check covers: an entry a deferring
    /// cache has not baked, or a second cache
    unchecked: bool,
    /// what the retry bakes the plan asked for kept ([`bake_witness`])
    own_bakes: Vec<BakeWitness>,
}

/// the slot values a retry bake kept that are the corners its asking plan's
/// inputs make, by subgraph serial, slot and address
/// ([`crate::visibility_graph::VisibilityGraph::bake_retry_slots`])
pub(crate) type BakeWitness = std::sync::Arc<crate::visibility_graph::BakeKept>;

/// a witness for a retry bake the plan running on this thread asks for, if
/// [`record_reads`] records it
fn bake_witness() -> Option<BakeWitness> {
    RECORDING.with(|recording| {
        let mut recording = recording.borrow_mut();
        let reads = recording.as_mut()?;
        let witness = BakeWitness::default();
        reads.own_bakes.push(std::sync::Arc::clone(&witness));
        Some(witness)
    })
}

/// One read [`CacheReads`] records.
enum CacheRead {
    /// the entry `key` found, by id, none for no entry
    Entry { key: GraphKey, found: Option<u64> },
    /// the entry a plan entered for its key, or found entered with a
    /// subgraph the same to the bit as the one it built
    Entered { id: u64 },
    /// the route kept for a plan's inputs, as [`PlanGraphCache::kept_route`]
    /// answered, and for a route kept, the entry its plan read
    Route {
        key: PathKey,
        found: Option<Option<PlannedPath>>,
        entry: Option<u64>,
    },
    /// the route a plan kept for its inputs
    Remembered {
        key: PathKey,
        route: Option<PlannedPath>,
    },
    /// slot `slot` of the subgraph with serial `corners`: the value read, by
    /// address, or the value kept after the plan offered its own
    Slot {
        corners: u64,
        slot: u8,
        value: Option<usize>,
        offered: bool,
    },
}

thread_local! {
    /// the reads of the plan [`record_reads`] runs on this thread
    static RECORDING: std::cell::RefCell<Option<CacheReads>> =
        const { std::cell::RefCell::new(None) };
}

/// `work` run on the calling thread with every read it makes of a plan
/// cache's state recorded ([`CacheReads`]). A run that unwinds, as a
/// cancelled job does, leaves no record behind.
pub(crate) fn record_reads<T>(work: impl FnOnce() -> T) -> (T, CacheReads) {
    struct Restore(Option<Option<CacheReads>>);
    impl Drop for Restore {
        fn drop(&mut self) {
            if let Some(outer) = self.0.take() {
                RECORDING.with(|recording| *recording.borrow_mut() = outer);
            }
        }
    }
    let outer = RECORDING.with(|recording| recording.replace(Some(CacheReads::default())));
    let restore = Restore(Some(outer));
    let value = work();
    let reads = RECORDING
        .with(|recording| recording.borrow_mut().take())
        .unwrap_or_default();
    drop(restore);
    (value, reads)
}

/// add to the reads [`record_reads`] records on this thread, if it does
fn note_read(add: impl FnOnce(&mut CacheReads)) {
    RECORDING.with(|recording| {
        if let Some(reads) = recording.borrow_mut().as_mut() {
            add(reads);
        }
    });
}

/// record that the plan running on this thread read slot `slot` of the
/// subgraph with serial `corners` as `value`, by address: the value it found,
/// or with `offered`, the value kept once it offered its own
pub(crate) fn note_slot(corners: u64, slot: u8, value: Option<usize>, offered: bool) {
    note_read(|reads| {
        reads.reads.push(CacheRead::Slot {
            corners,
            slot,
            value,
            offered,
        });
    });
}

impl CacheReads {
    /// note a read of cache `address`; a second cache leaves the record
    /// unchecked
    fn of(&mut self, address: usize) {
        if self.cache.is_some_and(|cache| cache != address) {
            self.unchecked = true;
        }
        self.cache = Some(address);
    }
}

/// whether two routes are the same to the bit
fn same_route(a: &Option<PlannedPath>, b: &Option<PlannedPath>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => {
            a.total_distance_m.to_bits() == b.total_distance_m.to_bits()
                && a.waypoints.len() == b.waypoints.len()
                && a.waypoints.iter().zip(&b.waypoints).all(|(p, q)| {
                    p.x_m.to_bits() == q.x_m.to_bits() && p.y_m.to_bits() == q.y_m.to_bits()
                })
        }
        _ => false,
    }
}

/// the cache's entries and the use counter that orders them.
#[derive(Default)]
struct CacheEntries {
    entries: Vec<CacheEntry>,
    /// bumped on every lookup hit and insertion; an entry's `last_used` is
    /// the value at its latest one.
    clock: u64,
}

impl CacheEntries {
    /// remove the entry baked ahead for `key`'s inputs within tolerance, if
    /// any ([`CacheEntry::ahead`]), for a plan that enters its own
    fn drop_ahead(&mut self, key: &GraphKey) {
        self.entries
            .retain(|entry| !(entry.ahead && entry.key == *key));
    }

    /// add an entry for `key` at the current clock, past the cap in place of
    /// the least recently used entry that is neither pinned nor held, and
    /// return its id.
    fn insert(
        &mut self,
        key: GraphKey,
        graph: Option<std::sync::Arc<crate::visibility_graph::CornerSubgraph>>,
        (pinned, ahead): (bool, bool),
    ) -> u64 {
        // a cache grown past its cap while its entries were held shrinks back
        // as their holds go.
        while self.entries.len() >= PLAN_GRAPH_CACHE_CAP {
            // a held graph's Arc has another owner besides this entry.
            let evictable = self
                .entries
                .iter()
                .enumerate()
                .filter(|(_, entry)| {
                    !entry.pinned
                        && entry
                            .graph
                            .as_ref()
                            .map_or(true, |graph| std::sync::Arc::strong_count(graph) == 1)
                })
                .min_by_key(|(_, entry)| entry.last_used)
                .map(|(index, _)| index);
            match evictable {
                Some(index) => {
                    self.entries.remove(index);
                }
                None => break,
            }
        }
        self.entries.push(CacheEntry {
            key,
            graph,
            id: self.clock,
            last_used: self.clock,
            pinned,
            ahead,
        });
        self.clock
    }
}

struct CacheEntry {
    key: GraphKey,
    /// the baked subgraph; none yet in a deferring cache's entry whose plans
    /// have so far swept only what their routes needed
    /// ([`PlanGraphCache::deferring`]), until a plan needs its corners
    graph: Option<std::sync::Arc<crate::visibility_graph::CornerSubgraph>>,
    /// the clock at the entry's insertion, which names it
    id: u64,
    last_used: u64,
    /// a boot prebake's entry, which is never evicted.
    pinned: bool,
    /// an entry baked ahead of the first plan of a key
    /// ([`bake_key_dropping`]), which only a plan of its key to the bit
    /// reads. A key matches an entry within its heading
    /// tolerance, and corners swept 5e-10 rad apart can route a plan apart,
    /// so any other plan of the key plans as the first plan of a cache with
    /// no such entry would, and its own entry replaces this one. The first
    /// plan that reads it makes it an ordinary entry, as the entry that plan
    /// would have entered.
    ahead: bool,
}

/// what a lookup of a key finds in the cache
#[derive(Clone)]
enum Lookup {
    /// the entry's id and baked subgraph
    Baked(u64, std::sync::Arc<crate::visibility_graph::CornerSubgraph>),
    /// an entry of a deferring cache with no subgraph yet: its id and the
    /// key it was made for, its first plan's
    Unbaked(u64, GraphKey),
    Missing,
}

/// a hold on one baked plan graph. While any hold on an entry lives, the
/// cache never evicts it: a runtime keeps the holds of the graphs its build
/// baked, so a warmed route's graphs outlast bakes for other routes.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
#[derive(Clone)]
pub struct GraphHold(std::sync::Arc<crate::visibility_graph::CornerSubgraph>);

impl GraphHold {
    /// whether `other` holds the same entry
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub(crate) fn same_entry(&self, other: &GraphHold) -> bool {
        std::sync::Arc::ptr_eq(&self.0, &other.0)
    }
}

#[cfg(test)]
impl GraphHold {
    /// Whether the entry holds the first retry, from a plan or construction.
    pub(crate) fn first_retry_baked(&self) -> bool {
        self.0.arcs.get().is_some() || self.0.warm.any_arcs()
    }

    /// whether the entry holds every retry slot baked: the outline corners,
    /// which extend the others
    pub(crate) fn retries_baked(&self) -> bool {
        self.0.outline.get().is_some() || self.0.warm.any_outline()
    }
}

/// a footprint bake is keyed by the heading it is swept at, so a route whose
/// legs hold several headings, planned over a pack with crossing variants,
/// holds several dozen entries at once; a corner subgraph is a few kilobytes.
/// the cap holds a complete boot prebake: every sweep in
/// [`BOOT_BAKE_SWEEPS`] for every crossing mask [`bake_field_variants`]
/// enumerates. Past the cap, the least recently used entry that is neither
/// pinned by the boot prebake nor held (see [`GraphHold`]) is evicted; with
/// none evictable the cache grows past the cap until holds are released.
const PLAN_GRAPH_CACHE_CAP: usize = 128;

/// Unique terrain ids up to which [`bake_field_variants`] enumerates every
/// subset union of crossing masks; beyond it, singles only.
const FULL_CROSS_MASK_ENUMERATION_ID_CAP: usize = 4;

/// the sweep headings a boot prebake bakes for a footprinted robot: the four
/// cardinal held headings a robot squared to the field starts at (each the
/// alliance mirror of another under both symmetries, and compared modulo 2 pi
/// so -pi/2 and 3 pi/2 hit the same entry), plus the travel-aligned sweep a tank
/// drivetrain plans against.
const BOOT_BAKE_SWEEPS: [crate::visibility_graph::SweepHeading; 5] = [
    crate::visibility_graph::SweepHeading::Hold(0.0),
    crate::visibility_graph::SweepHeading::Hold(std::f64::consts::FRAC_PI_2),
    crate::visibility_graph::SweepHeading::Hold(std::f64::consts::PI),
    crate::visibility_graph::SweepHeading::Hold(-std::f64::consts::FRAC_PI_2),
    crate::visibility_graph::SweepHeading::Travel,
];

const _: () = assert!(
    PLAN_GRAPH_CACHE_CAP >= BOOT_BAKE_SWEEPS.len() << FULL_CROSS_MASK_ENUMERATION_ID_CAP,
    "the plan-graph cache must hold a complete boot prebake"
);

/// the key carries no `alliance` field: `planning_sets` ignores
/// alliance (§5.1, physical structures are active for both alliances), and
/// `extra_obstacles` enters the key already alliance-filtered, so the key is
/// exactly the graph's input. Blue and red bakes of the same field therefore
/// share one entry instead of duplicating half the ring.
#[derive(Clone, PartialEq)]
struct GraphKey {
    /// the pack's [`crate::field::PackSource`], so a cache shared by two packs
    /// keeps their bakes apart.
    pack_source: u64,
    robot_radius_bits: u64,
    avoid_mask: u64,
    cross_mask: u64,
    drop_mask: u64,
    footprint: Option<crate::field::RobotFootprint>,
    /// the heading the footprint is swept at; `None` without a footprint,
    /// where the sweep is the heading-free circle and must not split the key.
    sweep: Option<crate::visibility_graph::SweepHeading>,
    /// the extras that actually joined the hard set (post alliance filter).
    extra_obstacles: Vec<crate::field::Obstacle>,
    keep_in: Vec<crate::field::KeepIn>,
}

impl GraphKey {
    /// as [`GraphKeyRef::exact`]
    fn exact(&self) -> (Vec<u64>, Vec<crate::field::Obstacle>) {
        let mut words = vec![
            self.pack_source,
            self.robot_radius_bits,
            self.avoid_mask,
            self.cross_mask,
            self.drop_mask,
        ];
        words.extend(key_words(
            self.footprint.as_ref(),
            self.sweep.as_ref(),
            self.extra_obstacles.iter(),
            &self.keep_in,
        ));
        (words, self.extra_obstacles.clone())
    }
}

/// A [`GraphKey`] borrowed from a plan's inputs, for lookups. A hit (the
/// common case on the live path) compares structurally against the stored
/// keys and copies nothing; only a miss materializes the owned key to store.
struct GraphKeyRef<'a> {
    pack_source: u64,
    robot_radius_bits: u64,
    avoid_mask: u64,
    cross_mask: u64,
    drop_mask: u64,
    footprint: Option<&'a crate::field::RobotFootprint>,
    sweep: Option<&'a crate::visibility_graph::SweepHeading>,
    extra_obstacles: &'a [&'a crate::field::Obstacle],
    keep_in: &'a [crate::field::KeepIn],
}

impl GraphKeyRef<'_> {
    fn matches(&self, key: &GraphKey) -> bool {
        self.pack_source == key.pack_source
            && self.robot_radius_bits == key.robot_radius_bits
            && self.avoid_mask == key.avoid_mask
            && self.cross_mask == key.cross_mask
            && self.drop_mask == key.drop_mask
            && self.footprint == key.footprint.as_ref()
            && self.sweep == key.sweep.as_ref()
            && self.extra_obstacles.len() == key.extra_obstacles.len()
            && self
                .extra_obstacles
                .iter()
                .zip(key.extra_obstacles.iter())
                .all(|(a, b)| *a == b)
            && self.keep_in == key.keep_in.as_slice()
    }

    /// whether `key` was made for these inputs to the bit: every number the
    /// same bits (a heading within [`crate::visibility_graph::SweepHeading`]'s
    /// tolerance, or `-0.0` for `0.0`, does not count).
    fn same_bits(&self, key: &GraphKey) -> bool {
        self.matches(key)
            && key_words(
                self.footprint,
                self.sweep,
                self.extra_obstacles.iter().copied(),
                self.keep_in,
            ) == key_words(
                key.footprint.as_ref(),
                key.sweep.as_ref(),
                key.extra_obstacles.iter(),
                &key.keep_in,
            )
    }

    /// the key's every input to the bit, as one job's runs ask it of a
    /// cache ([`CacheQuestion`])
    fn exact(&self) -> (Vec<u64>, Vec<crate::field::Obstacle>) {
        let mut words = vec![
            self.pack_source,
            self.robot_radius_bits,
            self.avoid_mask,
            self.cross_mask,
            self.drop_mask,
        ];
        words.extend(key_words(
            self.footprint,
            self.sweep,
            self.extra_obstacles.iter().copied(),
            self.keep_in,
        ));
        let extras = self.extra_obstacles.iter().map(|o| (*o).clone()).collect();
        (words, extras)
    }

    /// the inputs a warm-up's retry corners for this key were baked for
    /// ([`crate::visibility_graph::RetryInputs`])
    fn retry_inputs(&self) -> crate::visibility_graph::RetryInputs {
        let (words, extras) = self.exact();
        crate::visibility_graph::RetryInputs { words, extras }
    }

    fn to_owned(&self) -> GraphKey {
        GraphKey {
            pack_source: self.pack_source,
            robot_radius_bits: self.robot_radius_bits,
            avoid_mask: self.avoid_mask,
            cross_mask: self.cross_mask,
            drop_mask: self.drop_mask,
            footprint: self.footprint.cloned(),
            sweep: self.sweep.cloned(),
            extra_obstacles: self.extra_obstacles.iter().map(|o| (*o).clone()).collect(),
            keep_in: self.keep_in.to_vec(),
        }
    }
}

impl PlanGraphCache {
    /// Run `work` while the entry lock is held, so a test can check a
    /// control thread's response to a worker using the cache.
    #[cfg(all(test, not(target_arch = "wasm32")))]
    pub(crate) fn with_entries_held<T>(&self, work: impl FnOnce() -> T) -> T {
        let _entries = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        work()
    }

    /// Hold the optional route memo through a test's validation and planning.
    #[cfg(all(test, not(target_arch = "wasm32")))]
    pub(crate) fn with_paths_held<T>(&self, work: impl FnOnce() -> T) -> T {
        let _paths = self.paths.lock().unwrap_or_else(|e| e.into_inner());
        work()
    }

    pub fn new() -> Self {
        PlanGraphCache {
            entries: std::sync::Mutex::new(CacheEntries::default()),
            paths: std::sync::Mutex::new(PathMemo::default()),
            defers: false,
            certificates: std::sync::Mutex::new(CertificateMemo::default()),
            turns: std::sync::Mutex::new(TurnCertificates::default()),
            intervals: Default::default(),
            pieces: Default::default(),
            plan_times: PlanTimes::default(),
            autos_running: Default::default(),
            retry_jobs: Default::default(),
            reuse: Default::default(),
            clearance: Default::default(),
        }
    }

    /// Count an auto over this cache's pack as running until the token
    /// drops. No retry bake starts a slot from here
    /// ([`bake_wanted_retries`]); [`Self::cancel_retry_jobs`] stops those
    /// running. Neither waits on a lock, so a control loop calls both.
    pub(crate) fn auto_running(&self) -> RunningAuto {
        self.autos_running
            .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        RunningAuto(std::sync::Arc::clone(&self.autos_running))
    }

    /// Cancel the retry bakes plans over this cache asked for, whose
    /// workers stop at their next check
    /// ([`crate::worker_pool::stop_if_cancelled`]), unless a plan's thread
    /// holds their list at the moment: false then, and the caller asks
    /// again on a later loop. A bake whose plan registers it after an auto
    /// has started is cancelled by that plan ([`bake_wanted_retries`]).
    pub(crate) fn cancel_retry_jobs(&self) -> bool {
        let Some(mut jobs) = lock_if_free(&self.retry_jobs) else {
            return false;
        };
        let jobs = std::mem::take(&mut *jobs);
        drop(jobs);
        true
    }

    /// the list of retry bakes held, as a plan's thread holds it while it
    /// registers one
    #[cfg(test)]
    pub(crate) fn hold_retry_jobs(
        &self,
    ) -> std::sync::MutexGuard<'_, Vec<crate::worker_pool::Ticket<()>>> {
        self.retry_jobs.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// whether an auto over this cache's pack is running
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub(crate) fn autos_running(&self) -> bool {
        self.autos_running.load(std::sync::atomic::Ordering::SeqCst) > 0
    }

    /// the polygon splits this cache's plans share
    /// ([`crate::visibility_graph::PieceStore`])
    pub(crate) fn piece_store(&self) -> std::sync::Arc<crate::visibility_graph::PieceStore> {
        std::sync::Arc::clone(&self.pieces)
    }

    /// Start or stop recording the wall time of each leg plan made over this
    /// cache, on the thread that makes it. A measurement hook for the
    /// planning probes; wasm32 has no clock and records nothing.
    #[doc(hidden)]
    pub fn time_plans(&self, on: bool) {
        self.plan_times
            .on
            .store(on, std::sync::atomic::Ordering::Relaxed);
    }

    /// The plans recorded since the last take, in the order they finished
    /// ([`PlanGraphCache::time_plans`]).
    #[doc(hidden)]
    pub fn take_plan_records(&self) -> Vec<PlanRecord> {
        std::mem::take(
            &mut *self
                .plan_times
                .records
                .lock()
                .unwrap_or_else(|e| e.into_inner()),
        )
    }

    /// The moment a leg plan starts, while timing is on.
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn plan_timer(&self) -> Option<std::time::Instant> {
        self.plan_times
            .on
            .load(std::sync::atomic::Ordering::Relaxed)
            .then(std::time::Instant::now)
    }

    /// Record a leg plan that took `ns` nanoseconds, its phases, and the
    /// digest of the trajectory it found, `None` when it found no route.
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn note_plan_time(&self, ns: u64, phases: plan_probe::Phases, digest: Option<u64>) {
        self.plan_times
            .records
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(PlanRecord { ns, digest, phases });
    }

    /// the speed bounds the latest velocity profiles over this cache's plans
    /// bisected ([`crate::trajectory::IntervalBounds`]), for a deferring
    /// cache ([`Self::deferring`]) or full preferred-gap comparisons. The editor's preview profiles a route
    /// again for every junction speed it settles and each move of a drag
    /// profiles the stretches it left alone, where a robot-side plan seldom
    /// bisects an interval at speeds another did: over the leg-start corpus,
    /// replanning from shoves or joining legs at smooth junctions, the table
    /// cost 1 to 2% more tick time than none in physical-only planning
    /// (x86, 2026-10-05). On a
    /// SystemCore the leg-plan corpus took 12 to 28% longer at p99 on its
    /// shipped point and Field travel cells with it (2026-10-05).
    pub(crate) fn interval_bounds(&self) -> Option<&crate::trajectory::IntervalBounds> {
        (self.defers || self.clearance.load(std::sync::atomic::Ordering::Relaxed))
            .then_some(&self.intervals)
    }

    /// the kept certificates of `context`, every number a certificate reads
    /// as bits, which counts as a use; a context not kept starts empty. None
    /// while another thread holds the memo ([`lock_if_free`]).
    pub(crate) fn certificates(&self, context: Vec<u64>) -> Option<Certificates> {
        let mut guard = lock_if_free(&self.certificates)?;
        let memo = &mut *guard;
        memo.clock += 1;
        let clock = memo.clock;
        let hash = words_hash(&context);
        if let Some((_, kept, last_used)) = memo
            .contexts
            .iter_mut()
            .find(|((h, words), ..)| *h == hash && words_equal(words, &context))
        {
            *last_used = clock;
            return Some(std::sync::Arc::clone(kept));
        }
        let kept = Certificates::default();
        let entry = ((hash, context), std::sync::Arc::clone(&kept), clock);
        if memo.contexts.len() < CERTIFICATE_CONTEXTS {
            memo.contexts.push(entry);
        } else if let Some(oldest) = memo
            .contexts
            .iter_mut()
            .min_by_key(|(.., last_used)| *last_used)
        {
            *oldest = entry;
        }
        Some(kept)
    }

    /// the kept result of the turning certificate `key` names
    /// ([`TurnCertificates`]), which counts as a use; none where none is
    /// kept or another thread holds the memo ([`lock_if_free`]).
    pub(crate) fn turn_certificate(&self, key: &PathKey) -> Option<bool> {
        let mut guard = lock_if_free(&self.turns)?;
        let memo = &mut *guard;
        memo.clock += 1;
        let clock = memo.clock;
        let (_, clear, last_used) = memo.kept.iter_mut().find(|(kept, ..)| kept == key)?;
        *last_used = clock;
        Some(*clear)
    }

    /// keep the result of the turning certificate `key` names
    /// ([`TurnCertificates`]), unless another thread holds the memo.
    pub(crate) fn keep_turn_certificate(&self, mut key: PathKey, clear: bool) {
        key.words.shrink_to_fit();
        let bytes = key.held_bytes();
        if bytes > TURN_CERTIFICATE_BYTES / 8 {
            return;
        }
        let Some(mut guard) = lock_if_free(&self.turns) else {
            return;
        };
        let memo = &mut *guard;
        if memo.kept.iter().any(|(kept, ..)| *kept == key) {
            return;
        }
        while memo.kept.len() >= TURN_CERTIFICATES || memo.bytes + bytes > TURN_CERTIFICATE_BYTES {
            let Some(oldest) = (0..memo.kept.len()).min_by_key(|&i| memo.kept[i].2) else {
                break;
            };
            let (gone, ..) = memo.kept.swap_remove(oldest);
            memo.bytes -= gone.held_bytes();
        }
        memo.clock += 1;
        memo.bytes += bytes;
        let clock = memo.clock;
        memo.kept.push((key, clear, clock));
    }

    /// a cache that bakes a key on its second plan, not its first: the first
    /// plan of a key with no entry builds over its corners with only the
    /// pairs its route could take swept ([`VisibilityGraph::build_unbaked`])
    /// and routes as one over a full build does, and its entry waits
    /// unbaked; the next plan of the key bakes it, as the first would have.
    /// A first plan that finds no route there, and one whose start or goal
    /// is parked, bakes as in any cache. For a planner whose bake state
    /// nothing reads, such as the editor's preview: a heading that faces a
    /// point is a new key at every move of a drag, as is a footprint's first
    /// plan at each heading on a fresh handle, and a bake sweeps every
    /// corner pair for that one plan.
    pub fn deferring() -> Self {
        PlanGraphCache {
            defers: true,
            reuse: std::sync::OnceLock::from(crate::plan_reuse::PlanReuse::default()),
            ..Self::new()
        }
    }

    /// [`Self::deferring`] with no record of its plans' fits, grids and
    /// profiles ([`Self::plan_reuse`]): each plan computes them in full. For
    /// a comparison of plans made with the records against plans made
    /// without.
    #[doc(hidden)]
    pub fn deferring_in_full() -> Self {
        PlanGraphCache {
            defers: true,
            ..Self::new()
        }
    }

    /// the fits, sample grids and profiles of the latest plans over this
    /// cache ([`crate::plan_reuse::PlanReuse`]). The
    /// editor's preview plans each group of an auto again on every move of
    /// a drag and for every junction speed, tangent and aim bearing it
    /// settles, and those plans repeat earlier ones past their routes.
    pub(crate) fn plan_reuse(&self) -> Option<&crate::plan_reuse::PlanReuse> {
        self.reuse.get()
    }

    /// Keep the plans made over this cache from now on
    /// ([`Self::plan_reuse`]), as every route's runtime asks: a leg planned
    /// again with the same inputs, by a second run of its auto or a plan
    /// made ahead and then from the same pose, is served the plan it made.
    /// The records are the cache's one set whichever route switches them
    /// on, within the bytes [`crate::plan_reuse`] gives each store. A
    /// cache that computes every plan in full ([`Self::deferring_in_full`])
    /// keeps none.
    pub(crate) fn enable_plan_records(&self) {
        if !self.defers {
            self.reuse.get_or_init(Default::default);
        }
    }

    /// Preferred-gap comparisons and junction negotiation reuse exact fits and profiles.
    /// Explicit full-computation preview caches keep that comparison contract.
    pub(crate) fn enable_clearance_reuse(&self, merged: bool) {
        self.clearance
            .store(true, std::sync::atomic::Ordering::Relaxed);
        if merged && !self.defers {
            self.reuse.get_or_init(Default::default);
        }
    }

    /// how much fitting and profiling plans over this cache have done that
    /// no kept record served, in units of a spline segment fitted or a
    /// sample profiled; zero for a cache that keeps none. A caller splitting
    /// a preview into bounded runs reads it between plans.
    #[doc(hidden)]
    pub fn fresh_work(&self) -> u64 {
        self.reuse
            .get()
            .map_or(0, crate::plan_reuse::PlanReuse::work)
    }

    /// the route kept for a plan with inputs `key`, if one is and the entry
    /// its plan read is still in the cache, which counts as a use of both.
    /// Every run of one planning job gets what its first run got
    /// ([`CacheQuestion`]).
    fn kept_route(&self, key: &PathKey) -> Option<Option<PlannedPath>> {
        let found = crate::worker_pool::shared_answer(
            || CacheQuestion::KeptRoute(self.address(), key.clone()),
            || {
                let (route, entry) = self.recall_path(key)?;
                let graph = match entry {
                    None => None,
                    Some(id) => Some(self.touch_graph(id)?),
                };
                Some((route, entry, graph))
            },
        );
        note_read(|reads| {
            reads.of(self.address());
            // a route kept stands for the entry its plan read, which the
            // record holds
            let entry = found.as_ref().and_then(|(_, entry, graph)| {
                if let Some(Some(graph)) = graph {
                    reads.held.push((
                        std::sync::Arc::clone(graph),
                        crate::visibility_graph::RetryInputs {
                            words: Vec::new(),
                            extras: Vec::new(),
                        },
                    ));
                }
                *entry
            });
            reads.reads.push(CacheRead::Route {
                key: key.clone(),
                found: found.as_ref().map(|(route, ..)| route.clone()),
                entry,
            });
        });
        found.map(|(route, ..)| route)
    }

    /// count a use of entry `id`, as [`Self::lookup`] does on a find, and
    /// return its subgraph; none when it has gone, and an entry with no
    /// subgraph yet answers none inside. An entry that was evicted and
    /// entered again is another entry, possibly baked at another heading
    /// within its key's tolerance.
    #[allow(clippy::type_complexity)]
    fn touch_graph(
        &self,
        id: u64,
    ) -> Option<Option<std::sync::Arc<crate::visibility_graph::CornerSubgraph>>> {
        let mut guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        let cache = &mut *guard;
        let entry = cache.entries.iter_mut().find(|entry| entry.id == id)?;
        cache.clock += 1;
        entry.last_used = cache.clock;
        Some(entry.graph.clone())
    }

    /// the route of an earlier plan with inputs `key`, if one is kept, which
    /// counts as a use, and the id of the cache entry that plan read. None
    /// while another thread holds the memo ([`lock_if_free`]).
    fn recall_path(&self, key: &PathKey) -> Option<(Option<PlannedPath>, Option<u64>)> {
        let mut guard = lock_if_free(&self.paths)?;
        let memo = &mut *guard;
        let entry = memo.entries.iter_mut().find(|entry| entry.key == *key)?;
        memo.clock += 1;
        entry.last_used = memo.clock;
        Some((entry.route.clone(), entry.entry))
    }

    /// keep `route` as the plan of inputs `key`, which read cache entry
    /// `entry`: in place of the route kept for `key`, else past the cap in
    /// place of the least recently used. Nothing is kept while another
    /// thread holds the memo ([`lock_if_free`]).
    fn remember_path(&self, key: PathKey, route: &Option<PlannedPath>, entry: Option<u64>) {
        let Some(mut guard) = lock_if_free(&self.paths) else {
            return;
        };
        let memo = &mut *guard;
        memo.clock += 1;
        let kept = PathMemoEntry {
            key,
            route: route.clone(),
            entry,
            last_used: memo.clock,
        };
        note_read(|reads| {
            reads.of(self.address());
            reads.reads.push(CacheRead::Remembered {
                key: kept.key.clone(),
                route: route.clone(),
            });
        });
        if let Some(same) = memo.entries.iter_mut().find(|e| e.key == kept.key) {
            *same = kept;
        } else if memo.entries.len() < PATH_MEMO_CAP {
            memo.entries.push(kept);
        } else if let Some(oldest) = memo.entries.iter_mut().min_by_key(|e| e.last_used) {
            *oldest = kept;
        }
    }

    /// Whether a plan with the inputs of the plan `reads` recorded would read
    /// this cache as that plan did, were it made now, and so make the same
    /// plan: every entry a key found is the entry the key finds now, or one
    /// the plan entered itself where it found none; every kept route stands,
    /// or is gone with its entry still held, or is the route the plan kept
    /// itself; and every kept slot of a subgraph the record holds keeps what
    /// the plan read, or the value it kept itself. The plan's own entries,
    /// routes and slot values are what it would make again from the same
    /// inputs. An unchecked record returns `Ok(false)`. `Err(())` means a
    /// cache lock is busy; the caller can retain the plan and retry without
    /// waiting on the thread holding it.
    pub(crate) fn reads_stand(&self, reads: &CacheReads) -> Result<bool, ()> {
        if reads.unchecked || reads.cache.is_some_and(|cache| cache != self.address()) {
            return Ok(false);
        }
        let own: Vec<u64> = reads
            .reads
            .iter()
            .filter_map(|read| match read {
                CacheRead::Entered { id } => Some(*id),
                _ => None,
            })
            .collect();
        let entries = lock_if_free(&self.entries).ok_or(())?;
        let entries_stand = reads.reads.iter().all(|read| {
            let CacheRead::Entry { key, found } = read else {
                return true;
            };
            match key.with_ref(|key| entries.peek(key)) {
                Err(()) => false,
                Ok(live) => match found {
                    Some(id) => live == Some(*id),
                    None => live.map_or(true, |id| own.contains(&id)),
                },
            }
        });
        if !entries_stand {
            return Ok(false);
        }
        let memo = lock_if_free(&self.paths).ok_or(())?;
        let routes_stand = reads.reads.iter().all(|read| {
            let CacheRead::Route { key, found, entry } = read else {
                return true;
            };
            let live = memo
                .entries
                .iter()
                .find(|kept| kept.key == *key)
                .filter(|kept| {
                    kept.entry.map_or(true, |id| {
                        entries.entries.iter().any(|entry| entry.id == id)
                    })
                });
            match (found, live) {
                // the route stands over the entry its plan read
                (Some(found), Some(live)) => live.entry == *entry && same_route(found, &live.route),
                // a plan made now plans in full, over entries the record
                // holds nothing of
                (Some(_), None) => false,
                (None, None) => true,
                (None, Some(live)) => reads.reads.iter().any(|read| {
                    matches!(read, CacheRead::Remembered { key: kept, route }
                        if kept == key && same_route(route, &live.route))
                }),
            }
        });
        drop(memo);
        drop(entries);
        if !routes_stand {
            return Ok(false);
        }
        let mut own_bakes: Vec<(u64, u8, usize)> = Vec::new();
        for witness in &reads.own_bakes {
            // a bake writing its record now holds it: no plan's thread is
            // waited on
            let kept = lock_if_free(witness).ok_or(())?;
            own_bakes.extend(kept.iter().copied());
        }
        crate::visibility_graph::slots_stand(&reads.held, &reads.reads_of_slots(), &own_bakes)
    }
}

impl CacheReads {
    /// each kept slot the plan used, in the order it first read each: the
    /// subgraph's serial, the slot, and the value the plan used, by address,
    /// none where it made its own value and kept none
    fn reads_of_slots(&self) -> Vec<(u64, u8, Option<usize>)> {
        let mut used: Vec<(u64, u8, Option<usize>, bool)> = Vec::new();
        for read in &self.reads {
            let CacheRead::Slot {
                corners,
                slot,
                value,
                offered,
            } = read
            else {
                continue;
            };
            match used.iter_mut().find(|(c, s, ..)| c == corners && s == slot) {
                // a slot read empty and then offered uses the value kept
                Some((_, _, used, settled)) => {
                    if !*settled && *offered {
                        *used = *value;
                        *settled = true;
                    }
                }
                None => used.push((*corners, *slot, *value, value.is_some() || *offered)),
            }
        }
        used.into_iter()
            .map(|(corners, slot, value, _)| (corners, slot, value))
            .collect()
    }
}

impl GraphKey {
    /// `look` given this key borrowed as a lookup's key
    fn with_ref<T>(&self, look: impl FnOnce(&GraphKeyRef<'_>) -> T) -> T {
        let extras: Vec<&crate::field::Obstacle> = self.extra_obstacles.iter().collect();
        look(&GraphKeyRef {
            pack_source: self.pack_source,
            robot_radius_bits: self.robot_radius_bits,
            avoid_mask: self.avoid_mask,
            cross_mask: self.cross_mask,
            drop_mask: self.drop_mask,
            footprint: self.footprint.as_ref(),
            sweep: self.sweep.as_ref(),
            extra_obstacles: &extras,
            keep_in: &self.keep_in,
        })
    }
}

impl CacheEntries {
    /// the id of the entry a plan's lookup of `key` finds now, as
    /// [`PlanGraphCache::lookup_now`] finds it but counting no use; an entry
    /// not yet baked is an error
    fn peek(&self, key: &GraphKeyRef<'_>) -> Result<Option<u64>, ()> {
        let Some(entry) = self.entries.iter().find(|entry| key.matches(&entry.key)) else {
            return Ok(None);
        };
        if entry.ahead && !key.same_bits(&entry.key) {
            return Ok(None);
        }
        if entry.graph.is_none() {
            return Err(());
        }
        Ok(Some(entry.id))
    }
}

impl PlanGraphCache {
    /// this cache's address, which names it in a [`CacheQuestion`]
    fn address(&self) -> usize {
        self as *const Self as usize
    }

    /// `key`'s entry: its baked subgraph, shared rather than copied (the
    /// graph assembled from it borrows the corner lists for the duration of
    /// one plan), or the entry a deferring cache has not baked. Finding one
    /// counts as a use. Every run of one planning job finds what its first
    /// run found ([`CacheQuestion`]).
    fn lookup(&self, key: &GraphKeyRef<'_>) -> Lookup {
        let found = crate::worker_pool::shared_answer(
            || {
                let (words, extras) = key.exact();
                CacheQuestion::Entry(self.address(), words, extras)
            },
            || self.lookup_now(key, true),
        );
        note_read(|reads| {
            reads.of(self.address());
            let found = match &found {
                Lookup::Baked(id, graph) => {
                    reads
                        .held
                        .push((std::sync::Arc::clone(graph), key.retry_inputs()));
                    Some(*id)
                }
                Lookup::Unbaked(..) => {
                    reads.unchecked = true;
                    return;
                }
                Lookup::Missing => None,
            };
            reads.reads.push(CacheRead::Entry {
                key: key.to_owned(),
                found,
            });
        });
        found
    }

    /// [`Self::lookup`] in the cache as it is now, for a plan, or for a
    /// bake, which reads an entry baked ahead ([`CacheEntry::ahead`]) as it
    /// stands.
    fn lookup_now(&self, key: &GraphKeyRef<'_>, plan: bool) -> Lookup {
        let mut guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        let cache = &mut *guard;
        let Some(entry) = cache
            .entries
            .iter_mut()
            .find(|entry| key.matches(&entry.key))
        else {
            return Lookup::Missing;
        };
        if plan && entry.ahead {
            if !key.same_bits(&entry.key) {
                return Lookup::Missing;
            }
            entry.ahead = false;
        }
        cache.clock += 1;
        entry.last_used = cache.clock;
        match &entry.graph {
            Some(graph) => Lookup::Baked(entry.id, std::sync::Arc::clone(graph)),
            None => Lookup::Unbaked(entry.id, entry.key.clone()),
        }
    }

    /// The corners of a baked entry whose key is `key` to the bit but for
    /// terrain the plan crosses under an end. Crossed terrain is out of the
    /// hard set whether or not an end stands on it, so a bake of `key` would
    /// make these corners. Each key keeps its own entry: an entry serves
    /// plans at headings within the key's tolerance, and two keys' plans at
    /// such headings do not route alike.
    fn corners_of_twin(
        &self,
        key: &GraphKeyRef<'_>,
    ) -> Option<crate::visibility_graph::CornerSubgraph> {
        let guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        guard.entries.iter().find_map(|entry| {
            let graph = entry.graph.as_ref().filter(|graph| !graph.lazy)?;
            let beside = |mask: u64| mask & !key.cross_mask;
            let twin = GraphKeyRef {
                pack_source: key.pack_source,
                robot_radius_bits: key.robot_radius_bits,
                avoid_mask: key.avoid_mask,
                cross_mask: key.cross_mask,
                drop_mask: entry.key.drop_mask,
                footprint: key.footprint,
                sweep: key.sweep,
                extra_obstacles: key.extra_obstacles,
                keep_in: key.keep_in,
            };
            (beside(entry.key.drop_mask) == beside(key.drop_mask) && twin.same_bits(&entry.key))
                .then(|| graph.same_corners())
        })
    }

    /// Enter a twin's `corners` under `key`, with the entry's id. `None`
    /// where another plan entered the key first, perhaps at a heading within
    /// the tolerance whose corners route apart: this plan then plans as any
    /// plan that finds the key missing and loses that race does.
    fn enter_twin(
        &self,
        key: &GraphKeyRef<'_>,
        corners: crate::visibility_graph::CornerSubgraph,
    ) -> Option<(u64, std::sync::Arc<crate::visibility_graph::CornerSubgraph>)> {
        // asked without counting a use of the entry found
        let entered_first = {
            let guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
            guard.entries.iter().any(|entry| key.matches(&entry.key))
        };
        if entered_first {
            return None;
        }
        let edges = std::sync::Arc::clone(&corners.adjacency);
        let (id, entered) = self.put(key.to_owned(), corners, (false, false));
        std::sync::Arc::ptr_eq(&entered.adjacency, &edges).then_some((id, entered))
    }

    /// the baked subgraph for `key`, which counts as a use when found.
    #[cfg(test)]
    fn get(
        &self,
        key: &GraphKeyRef<'_>,
    ) -> Option<std::sync::Arc<crate::visibility_graph::CornerSubgraph>> {
        match self.lookup(key) {
            Lookup::Baked(_, graph) => Some(graph),
            Lookup::Unbaked(..) | Lookup::Missing => None,
        }
    }

    /// whether `key` has an entry, without counting a use.
    #[cfg(test)]
    fn contains(&self, key: &GraphKeyRef<'_>) -> bool {
        let guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        guard.entries.iter().any(|entry| key.matches(&entry.key))
    }

    /// store `value` under `key` and return the entry's id and stored graph.
    /// A key already stored keeps its graph, and one not yet baked takes
    /// `value`; `pinned` pins it either way. A plan's `value` replaces an
    /// entry baked ahead ([`CacheEntry::ahead`]), as the plan would have
    /// entered it in a cache without that entry; with `ahead` the value is
    /// such a bake's. Every run of one planning job
    /// gets what its first run got, which stored the graph for them all
    /// ([`CacheQuestion`]).
    fn put(
        &self,
        key: GraphKey,
        value: crate::visibility_graph::CornerSubgraph,
        (pinned, ahead): (bool, bool),
    ) -> (u64, std::sync::Arc<crate::visibility_graph::CornerSubgraph>) {
        let question = || {
            let (words, extras) = key.exact();
            CacheQuestion::Enter(self.address(), words, extras)
        };
        let inputs = key.exact();
        let (id, graph, own) = crate::worker_pool::shared_answer(question, || {
            self.put_now(key.clone(), value, (pinned, ahead))
        });
        note_read(|reads| {
            reads.of(self.address());
            let (words, extras) = inputs;
            reads.held.push((
                std::sync::Arc::clone(&graph),
                crate::visibility_graph::RetryInputs { words, extras },
            ));
            if own {
                reads.reads.push(CacheRead::Entered { id });
            } else {
                // another plan's entry won the race with other corners: the
                // plan read an entry a plan made now need not find
                reads.unchecked = true;
            }
        });
        (id, graph)
    }

    /// [`Self::put`] in the cache as it is now, and whether the entry holds
    /// `value` or a subgraph the same to the bit: false where another plan
    /// entered the key first with other corners.
    fn put_now(
        &self,
        key: GraphKey,
        value: crate::visibility_graph::CornerSubgraph,
        (pinned, ahead): (bool, bool),
    ) -> (
        u64,
        std::sync::Arc<crate::visibility_graph::CornerSubgraph>,
        bool,
    ) {
        let mut guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        let cache = &mut *guard;
        cache.clock += 1;
        let clock = cache.clock;
        if !ahead {
            cache.drop_ahead(&key);
        }
        if let Some(entry) = cache.entries.iter_mut().find(|entry| entry.key == key) {
            entry.pinned |= pinned;
            entry.last_used = clock;
            let own = entry
                .graph
                .as_ref()
                .map_or(true, |graph| graph.same_bits(&value));
            let graph = entry
                .graph
                .get_or_insert_with(|| std::sync::Arc::new(value));
            return (entry.id, std::sync::Arc::clone(graph), own);
        }
        let graph = std::sync::Arc::new(value);
        let id = cache.insert(key, Some(std::sync::Arc::clone(&graph)), (pinned, ahead));
        (id, graph, true)
    }

    /// enter `key` with no subgraph, as [`Self::put`] would enter a baked
    /// one, and return the entry's id: a deferring cache's record of a plan
    /// that swept only what its route needed.
    fn reserve(&self, key: GraphKey) -> u64 {
        note_read(|reads| reads.unchecked = true);
        let mut guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        let cache = &mut *guard;
        cache.clock += 1;
        cache.drop_ahead(&key);
        cache.insert(key, None, (false, false))
    }

    /// bake entry `id` with `value` unless a plan baked it already, and
    /// return its subgraph; `value` alone when the entry is gone.
    fn fill(
        &self,
        id: u64,
        value: crate::visibility_graph::CornerSubgraph,
    ) -> std::sync::Arc<crate::visibility_graph::CornerSubgraph> {
        let mut guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        match guard.entries.iter_mut().find(|entry| entry.id == id) {
            Some(entry) => std::sync::Arc::clone(
                entry
                    .graph
                    .get_or_insert_with(|| std::sync::Arc::new(value)),
            ),
            None => std::sync::Arc::new(value),
        }
    }

    /// a hold on `key`'s entry, if it has one, which counts as a use; an
    /// entry not yet baked is baked by `bake` from the key it was made for.
    fn hold(
        &self,
        key: &GraphKeyRef<'_>,
        bake: impl FnOnce(&GraphKey) -> crate::visibility_graph::CornerSubgraph,
    ) -> Option<GraphHold> {
        match self.lookup_now(key, false) {
            Lookup::Baked(_, graph) => Some(GraphHold(graph)),
            Lookup::Unbaked(id, first) => Some(GraphHold(self.fill(id, bake(&first)))),
            Lookup::Missing => None,
        }
    }

    /// pin `key`'s entry, if it has one.
    fn pin(&self, key: &GraphKeyRef<'_>) {
        let mut guard = self.entries.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(entry) = guard
            .entries
            .iter_mut()
            .find(|entry| key.matches(&entry.key))
        {
            entry.pinned = true;
        }
    }
}

impl Default for PlanGraphCache {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
impl PlanGraphCache {
    pub(crate) fn entry_count(&self) -> usize {
        self.entries
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .entries
            .len()
    }

    /// evict every entry, as a full cache would in time
    pub(crate) fn evict_all(&self) {
        self.entries
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .entries
            .clear();
    }
}

/// bake a planning group's static corner subgraph into `cache` ahead of any
/// plan. Indexes the field: no pose or target participates, and every later
/// plan stays fully live, skipping only the derivation that the obstacles hold
/// fixed between plans.
///
/// bakes the `drop_mask = 0` variant (no endpoint sitting on un-crossed
/// terrain), the overwhelmingly common case; anything else falls back to a
/// full build and self-caches on first contact.
pub fn bake_plan_graph(
    config: &crate::replanner::ReplannerConfig,
    cache: &PlanGraphCache,
) -> Option<GraphHold> {
    bake_plan_graph_dropping(config, cache, 0)
}

/// [`bake_plan_graph`] for the plans whose start or goal stands on the
/// terrain `drop_mask` names ([`endpoint_terrain`]), which plan against a
/// hard set without that terrain and so read a key of their own.
pub(crate) fn bake_plan_graph_dropping(
    config: &crate::replanner::ReplannerConfig,
    cache: &PlanGraphCache,
    drop_mask: u64,
) -> Option<GraphHold> {
    let cross_mask = crate::replanner::segment_cross_mask(&config.pack, &config.cross_order);
    let sweep =
        crate::visibility_graph::SweepHeading::for_leg(config.follower_kind, &config.heading);
    bake_key_dropping(
        &config.pack,
        config.alliance,
        config.robot_radius_m,
        config.avoid_zone_mask,
        (cross_mask, drop_mask),
        config.robot_footprint.as_ref(),
        &sweep,
        &config.custom_obstacles,
        &config.keep_in,
        false,
        cache,
    )
}

/// The terrain a plan from `start` to `end` drops from its hard set, by
/// pack index: every piece standing under either end, so a robot on a bump
/// can drive off it. A plan's cache key carries it.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn endpoint_terrain(
    pack: &crate::field::GamePack,
    start: crate::field::Point2d,
    end: crate::field::Point2d,
) -> u64 {
    let mut drop_mask = 0;
    for (ti, t) in pack.terrain.iter().enumerate().take(64) {
        if crate::geometry::point_in_shape(start, &t.obstacle.shape)
            || crate::geometry::point_in_shape(end, &t.obstacle.shape)
        {
            drop_mask |= 1u64 << ti;
        }
    }
    drop_mask
}

/// What a background bake of an entry's retry corners reads: the hard set
/// of the plan that asked for them, owned so a worker thread can bake them
/// ([`bake_wanted_retries`]).
struct RetryBake {
    /// the entry and the slots this bake claimed of it
    claim: RetryClaim,
    hard: Vec<crate::field::Obstacle>,
    authored: Option<Vec<crate::field::Obstacle>>,
    escapable: Vec<usize>,
    robot_radius_m: f64,
    footprint: Option<crate::field::RobotFootprint>,
    sweep: crate::visibility_graph::SweepHeading,
    keep_in: Vec<crate::field::KeepIn>,
    field_bounds: Vec<crate::field::KeepIn>,
    /// the polygon splits of the cache whose plan asked for the bake
    store: Option<std::sync::Arc<crate::visibility_graph::PieceStore>>,
    /// the entry's set for the asking plan's inputs
    /// ([`crate::visibility_graph::WarmRetries`])
    warm: Option<std::sync::Arc<crate::visibility_graph::WarmSlots>>,
    /// the cache's count of running autos ([`PlanGraphCache::auto_running`])
    autos_running: std::sync::Arc<std::sync::atomic::AtomicUsize>,
    /// what the bake keeps for the asking plan's record of its reads
    /// ([`bake_witness`])
    witness: Option<BakeWitness>,
}

/// The slots of an entry a retry bake claimed ([`RetryBakes::claim`]),
/// handed back to the entry unless the bake ran to its end: a bake stopped
/// at an auto's start or cancelled, run or not, leaves them for the first
/// plan that asks again.
///
/// [`RetryBakes::claim`]: crate::visibility_graph::RetryBakes::claim
struct RetryClaim(std::sync::Arc<crate::visibility_graph::CornerSubgraph>, u8);

impl Drop for RetryClaim {
    fn drop(&mut self) {
        if self.1 != 0 {
            self.0.retry_bakes.release(self.1);
        }
    }
}

impl RetryBake {
    /// bake the slots onto the entry, with endpoints nothing reaches, a slot
    /// at a time, as a route's warm-up bakes them: none starts while an auto
    /// over the pack runs
    fn run(mut self) {
        use crate::visibility_graph::RetryBakes;
        let slots = self.claim.1;
        let hard: Vec<&crate::field::Obstacle> = self.hard.iter().collect();
        let authored: Option<Vec<&crate::field::Obstacle>> =
            self.authored.as_ref().map(|a| a.iter().collect());
        let far = crate::field::Point2d::new(-1.0e3, -1.0e3);
        let mut plan = crate::visibility_graph::PlanSweep::new(
            far,
            far,
            &hard,
            self.robot_radius_m,
            self.footprint.as_ref(),
            &self.sweep,
            &self.escapable,
            authored.as_deref(),
        );
        if let Some(store) = &self.store {
            plan.ctx.share_pieces(std::sync::Arc::clone(store));
        }
        // each slot extends the one before; a step keeps what the steps
        // before it made and makes only the slot it adds, up to the last
        // slot claimed
        let steps = if slots & RetryBakes::OUTLINE != 0 {
            3
        } else if slots & RetryBakes::WALLS != 0 {
            2
        } else {
            1
        };
        for step in [
            RetryBakes::ARCS,
            RetryBakes::ARCS | RetryBakes::WALLS,
            RetryBakes::ARCS | RetryBakes::WALLS | RetryBakes::OUTLINE,
        ]
        .into_iter()
        .take(steps)
        {
            if self.autos_running.load(std::sync::atomic::Ordering::SeqCst) > 0 {
                return;
            }
            #[cfg(test)]
            after_retry_gate(&self.autos_running);
            VisibilityGraph::bake_retry_slots(
                (&self.claim.0, self.warm.as_deref()),
                step,
                &hard,
                self.robot_radius_m,
                &self.keep_in,
                &self.field_bounds,
                &plan,
                self.witness.as_deref(),
            );
        }
        self.claim.1 = 0;
    }
}

#[cfg(test)]
thread_local! {
    /// whether a retry bake runs on the thread of the plan that asks for
    /// it, so a test reads its counters
    static RETRY_BAKES_INLINE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// run on a plan's thread between handing its retry bake to the pool
    /// and listing it, for a test that starts an auto there
    static BEFORE_RETRY_JOB_LISTED: std::cell::RefCell<Option<Box<dyn FnMut()>>> =
        const { std::cell::RefCell::new(None) };
}

/// a test's hold on the next retry bake over one cache, by the address of
/// its count of running autos: the bake, past its gate, meets the first
/// barrier, then waits at the second
#[cfg(test)]
#[allow(clippy::type_complexity)]
static RETRY_GATE_HOLD: std::sync::Mutex<
    Option<(
        usize,
        std::sync::Arc<std::sync::Barrier>,
        std::sync::Arc<std::sync::Barrier>,
    )>,
> = std::sync::Mutex::new(None);

/// a retry bake past its gate, held when a test holds the next bake over
/// its cache
#[cfg(test)]
fn after_retry_gate(autos_running: &std::sync::Arc<std::sync::atomic::AtomicUsize>) {
    let mut hold = RETRY_GATE_HOLD.lock().unwrap_or_else(|e| e.into_inner());
    let ours = hold
        .as_ref()
        .is_some_and(|(at, ..)| *at == std::sync::Arc::as_ptr(autos_running) as usize);
    let hold = if ours { hold.take() } else { None };
    if let Some((_, passed, go)) = hold {
        passed.wait();
        go.wait();
    }
}

/// start a bake of the retry corners plans over `entry` made for
/// themselves and no bake was started for, on a background thread. The
/// corners are the ones those plans made, swept whole and kept for the plans
/// after them, so only a key whose retries some plan needed is baked. No
/// bake starts while an auto over `cache`'s pack runs, and an auto's start
/// cancels those running ([`PlanGraphCache::auto_running`]): the plans then
/// make their retry corners for themselves, and the first plan after the
/// auto that needs them asks again. `warm` gives the entry's set for the
/// asking plan's inputs ([`crate::visibility_graph::WarmRetries`]), asked
/// only when a bake starts.
#[allow(clippy::too_many_arguments)]
fn bake_wanted_retries(
    (cache, entry, warm): (
        &PlanGraphCache,
        &std::sync::Arc<crate::visibility_graph::CornerSubgraph>,
        impl FnOnce() -> Option<std::sync::Arc<crate::visibility_graph::WarmSlots>>,
    ),
    hard: &[&crate::field::Obstacle],
    authored: Option<&[&crate::field::Obstacle]>,
    escapable: &[usize],
    robot_radius_m: f64,
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    (keep_in, field_bounds): (&[crate::field::KeepIn], &[crate::field::KeepIn]),
) {
    if cfg!(target_arch = "wasm32") || cache.autos_running() {
        return;
    }
    let slots = entry.retry_bakes.claim();
    if slots == 0 {
        return;
    }
    let bake = RetryBake {
        claim: RetryClaim(std::sync::Arc::clone(entry), slots),
        hard: hard.iter().map(|o| (*o).clone()).collect(),
        authored: authored.map(|a| a.iter().map(|o| (*o).clone()).collect()),
        escapable: escapable.to_vec(),
        robot_radius_m,
        footprint: footprint.cloned(),
        sweep: sweep.clone(),
        keep_in: keep_in.to_vec(),
        field_bounds: field_bounds.to_vec(),
        store: Some(cache.piece_store()),
        warm: warm(),
        autos_running: std::sync::Arc::clone(&cache.autos_running),
        witness: bake_witness(),
    };
    #[cfg(test)]
    if RETRY_BAKES_INLINE.with(|inline| inline.get()) {
        bake.run();
        return;
    }
    // a planning worker bakes them after the plans a tick waits for; a pool
    // that takes no job leaves the slots to the plans that need them, which
    // make them for themselves as before
    match crate::worker_pool::submit(
        crate::worker_pool::Lane::Background,
        move |_: &crate::worker_pool::Cancel| bake.run(),
    ) {
        Ok(job) => {
            #[cfg(test)]
            BEFORE_RETRY_JOB_LISTED.with(|hook| {
                if let Some(hook) = hook.borrow_mut().as_mut() {
                    hook();
                }
            });
            let mut jobs = cache.retry_jobs.lock().unwrap_or_else(|e| e.into_inner());
            // the jobs that have landed
            jobs.retain(|job| job.poll().is_none());
            // an auto that started after this bake's gate was read and
            // before it was listed found no job of it to cancel: every
            // auto's start counts before it cancels the list
            // ([`PlanGraphCache::auto_running`]), so the bake is cancelled
            // here, or listed in time for the cancellation
            if cache.autos_running() {
                drop(job);
            } else {
                jobs.push(job);
            }
        }
        // the refused bake handed its claim back; the slots stay claimed,
        // so no later plan asks a pool that takes no job
        Err(_) => {
            let _ = entry.retry_bakes.claim();
        }
    }
}

/// The exact geometry inputs shared by construction retry requests.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn retry_bake_inputs(
    config: &crate::replanner::ReplannerConfig,
    drop_mask: u64,
) -> crate::visibility_graph::RetryInputs {
    let extras: Vec<_> = config
        .custom_obstacles
        .iter()
        .filter(|o| o.alliance == config.alliance || o.alliance == crate::field::Alliance::Neutral)
        .collect();
    let sweep =
        crate::visibility_graph::SweepHeading::for_leg(config.follower_kind, &config.heading);
    GraphKeyRef {
        pack_source: config.pack.source_id(),
        robot_radius_bits: config.robot_radius_m.to_bits(),
        avoid_mask: config.avoid_zone_mask,
        cross_mask: crate::replanner::segment_cross_mask(&config.pack, &config.cross_order),
        drop_mask,
        footprint: config.robot_footprint.as_ref(),
        sweep: config.robot_footprint.as_ref().map(|_| &sweep),
        extra_obstacles: &extras,
        keep_in: &config.keep_in,
    }
    .retry_inputs()
}

/// Bake the stages authored endpoint pairs reach: the first retry after a
/// failed corner build or for parked ends, then contact corners when that
/// retry fails. Exact inputs select the warm set. Other endpoint pairs and missing
/// stages use the ordinary lazy path.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn bake_plan_retries(
    config: &crate::replanner::ReplannerConfig,
    (hold, drop_mask): (&GraphHold, u64),
    cache: &PlanGraphCache,
    ends: &[(crate::field::Point2d, crate::field::Point2d)],
) {
    let pack = &config.pack;
    let cross_mask = crate::replanner::segment_cross_mask(pack, &config.cross_order);
    let sweep =
        crate::visibility_graph::SweepHeading::for_leg(config.follower_kind, &config.heading);
    bake_key_retries(
        pack,
        config.alliance,
        config.robot_radius_m,
        (config.avoid_zone_mask, cross_mask, drop_mask),
        (config.robot_footprint.as_ref(), &sweep),
        (&config.custom_obstacles, &config.keep_in),
        (hold, cache),
        crate::visibility_graph::RetryBakes::ARCS | crate::visibility_graph::RetryBakes::WALLS,
        Some(ends),
    );
}

/// Bake every plan graph a plan of `config` from `from` can read, ahead of
/// the plan: each key of the configurations it plans with
/// ([`crate::replanner::Replanner::graph_configs`]: its own and its turn
/// retries'), for each set of terrain its legs' ends stand on, the key's
/// barriers and convex pieces, and every retry stage of each key, swept
/// whole, in the warm set of the plan's inputs to the bit
/// ([`crate::visibility_graph::WarmRetries`]). A plan with those inputs
/// takes each stage from the set where its entry's slot is empty, and so
/// builds over the corners it would make for itself, swept, with nothing
/// left to make; any other plan plans as it would with no bake. Returns a
/// hold on each entry, so a runtime keeps them while it lives, and stops
/// between keys and stages once `running` turns false.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn bake_plan_ahead(
    config: &crate::replanner::ReplannerConfig,
    from: crate::field::Point2d,
    cache: &PlanGraphCache,
    running: &dyn Fn() -> bool,
) -> Vec<GraphHold> {
    use crate::visibility_graph::RetryBakes;
    let pack = &config.pack;
    let mut masks: Vec<u64> = Vec::new();
    let mut at = from;
    for &to in config
        .via_points
        .iter()
        .chain(std::iter::once(&config.end_position))
    {
        // a leg's own key drops the terrain under both its ends; a turn
        // retry's leg to or from a point in the open drops one end's
        for mask in [
            endpoint_terrain(pack, at, to),
            endpoint_terrain(pack, at, at),
            endpoint_terrain(pack, to, to),
        ] {
            if !masks.contains(&mask) {
                masks.push(mask);
            }
        }
        at = to;
    }
    let mut baked: Vec<crate::visibility_graph::RetryInputs> = Vec::new();
    let mut holds = Vec::new();
    let fallback = crate::replanner::Replanner::contact_fallback_graph(config, from);
    for cfg in crate::replanner::Replanner::graph_configs(config)
        .into_iter()
        .chain(fallback)
    {
        let cross_mask = crate::replanner::segment_cross_mask(pack, &cfg.cross_order);
        let sweep = crate::visibility_graph::SweepHeading::for_leg(cfg.follower_kind, &cfg.heading);
        for &drop_mask in &masks {
            let inputs = retry_bake_inputs(&cfg, drop_mask);
            if baked.contains(&inputs) {
                continue;
            }
            baked.push(inputs);
            if !running() || cache.autos_running() {
                return holds;
            }
            let Some(hold) = bake_plan_graph_dropping(&cfg, cache, drop_mask) else {
                continue;
            };
            bake_key_retries(
                pack,
                cfg.alliance,
                cfg.robot_radius_m,
                (cfg.avoid_zone_mask, cross_mask, drop_mask),
                (cfg.robot_footprint.as_ref(), &sweep),
                (&cfg.custom_obstacles, &cfg.keep_in),
                (&hold, cache),
                RetryBakes::ARCS | RetryBakes::WALLS | RetryBakes::OUTLINE,
                None,
            );
            holds.push(hold);
        }
    }
    holds
}

/// [`bake_plan_retries`] at the key level
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
#[allow(clippy::too_many_arguments)]
fn bake_key_retries(
    pack: &crate::field::GamePack,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    (avoid_mask, cross_mask, drop_mask): (u64, u64, u64),
    (footprint, sweep): (
        Option<&crate::field::RobotFootprint>,
        &crate::visibility_graph::SweepHeading,
    ),
    (custom_obstacles, keep_in): (&[crate::field::Obstacle], &[crate::field::KeepIn]),
    (hold, cache): (&GraphHold, &PlanGraphCache),
    mut slots: u8,
    ends: Option<&[(crate::field::Point2d, crate::field::Point2d)]>,
) {
    if pack.terrain.len() > 64 {
        return;
    }
    // the hard set a plan of the key plans against, in the plan's order:
    // the planning sets less the terrain under its ends (`drop_mask`), then
    // the custom obstacles of the plan's alliance, then the stand-in
    // outlines
    let (mut hard, _crossable) = pack.planning_sets(alliance, avoid_mask, cross_mask);
    for (ti, t) in pack.terrain.iter().enumerate() {
        if drop_mask & (1u64 << ti) != 0 {
            hard.retain(|h| !std::ptr::eq(*h, &t.obstacle));
        }
    }
    let extra_from = hard.len();
    let keyed_extras: Vec<&crate::field::Obstacle> = custom_obstacles
        .iter()
        .filter(|o| o.alliance == alliance || o.alliance == crate::field::Alliance::Neutral)
        .collect();
    hard.extend(keyed_extras.iter().copied());
    let inputs = GraphKeyRef {
        pack_source: pack.source_id(),
        robot_radius_bits: robot_radius_m.to_bits(),
        avoid_mask,
        cross_mask,
        drop_mask,
        footprint,
        sweep: footprint.map(|_| sweep),
        extra_obstacles: &keyed_extras,
        keep_in,
    }
    .retry_inputs();
    let escapable: Vec<usize> = (extra_from..hard.len()).collect();
    let coarse = crate::visibility_graph::planning_obstacles(&hard, robot_radius_m);
    let (hard, authored): (Vec<&crate::field::Obstacle>, _) = match &coarse {
        Some(o) => (o.iter().collect(), Some(hard)),
        None => (hard, None),
    };
    let field_bounds: Vec<crate::field::KeepIn> = if pack.length_m > 0.0 && pack.width_m > 0.0 {
        let (lo, hi) = pack.coordinate_bounds();
        vec![crate::field::KeepIn::Rect { min: lo, max: hi }]
    } else {
        Vec::new()
    };
    let mut candidates = None;
    let mut check_contact = Vec::new();
    if let Some(ends) = ends {
        use crate::visibility_graph::RetryBakes;
        slots = 0;
        for &(start, end) in ends {
            crate::worker_pool::stop_if_cancelled();
            if cache.autos_running() {
                return;
            }
            // a pair whose start stands in a pack avoid zone may leave it, as
            // a plan of that pair does
            let mut escapable =
                leavable_avoid_zones(pack, authored.as_deref().unwrap_or(&hard), start, end);
            escapable.extend(extra_from..hard.len());
            let mut plan = crate::visibility_graph::PlanSweep::new(
                start,
                end,
                &hard,
                robot_radius_m,
                footprint,
                sweep,
                &escapable,
                authored.as_deref(),
            );
            plan.ctx.share_pieces(cache.piece_store());
            if pack.length_m > 0.0 && pack.width_m > 0.0 {
                let (field_min, field_max) = pack.coordinate_bounds();
                plan.ctx.set_field_bounds(field_min, field_max);
            }
            if VisibilityGraph::direct_edge_visible(start, end, &hard, keep_in, &plan) {
                continue;
            }
            if hold.0.barriers.get().is_some_and(|barriers| {
                barriers
                    .as_ref()
                    .as_ref()
                    .is_some_and(|barriers| barriers.separate(start, end, |k| plan.lets_end_in(k)))
            }) || authored
                .as_deref()
                .unwrap_or(&hard)
                .iter()
                .enumerate()
                .any(|(k, obstacle)| {
                    !escapable.contains(&k)
                        && (deep_inside(start, &obstacle.shape)
                            || deep_inside(end, &obstacle.shape))
                })
            {
                continue;
            }
            let own_first = plan.needs_own_nodes(&field_bounds, robot_radius_m);
            if !own_first {
                let graph = VisibilityGraph::build_from_obstacles_prefab_with_sweep(
                    start,
                    end,
                    &hard,
                    robot_radius_m,
                    keep_in,
                    &field_bounds,
                    Some(&hold.0),
                    &plan,
                );
                if dijkstra(&graph, 0, 1).is_some() {
                    continue;
                }
            }
            slots |= RetryBakes::ARCS;
            let candidates = candidates.get_or_insert_with(|| {
                crate::visibility_graph::wall_band_candidates(
                    &hard,
                    robot_radius_m,
                    keep_in,
                    &field_bounds,
                    &plan.ctx,
                )
            });
            if candidates
                .iter()
                .any(|&node| plan.enables_wall_node(node, &hard, &field_bounds, robot_radius_m))
            {
                slots |= RetryBakes::WALLS;
            }
            check_contact.push((start, end, plan, own_first));
        }
        if slots == 0 {
            return;
        }
    }
    let far = crate::field::Point2d::new(-1.0e3, -1.0e3);
    let mut plan = crate::visibility_graph::PlanSweep::new(
        far,
        far,
        &hard,
        robot_radius_m,
        footprint,
        sweep,
        &escapable,
        authored.as_deref(),
    );
    plan.ctx.share_pieces(cache.piece_store());
    VisibilityGraph::bake_warm_retries(
        (&hold.0, inputs.clone(), candidates),
        slots,
        &hard,
        robot_radius_m,
        keep_in,
        &field_bounds,
        &plan,
        &|| !cache.autos_running(),
    );
    // A scratch entry keeps classification from filling any plan-visible
    // slot. Its first retry uses the exact warm set's immutable rows.
    let warm = hold.0.warm.find(|| inputs.clone());
    let scratch = hold.0.as_ref().clone();
    for (start, end, probe, own_first) in check_contact {
        if cache.autos_running() {
            return;
        }
        let routes = VisibilityGraph::build_retry(
            start,
            end,
            &hard,
            robot_radius_m,
            keep_in,
            &field_bounds,
            (&scratch, warm.as_deref()),
            &probe,
            crate::visibility_graph::Retry::Slides,
            own_first,
            &mut crate::visibility_graph::Within::every_pair(),
        )
        .is_some_and(|graph| dijkstra(&graph, 0, 1).is_some());
        if !routes {
            VisibilityGraph::bake_warm_retries(
                (&hold.0, inputs, None),
                crate::visibility_graph::RetryBakes::OUTLINE,
                &hard,
                robot_radius_m,
                keep_in,
                &field_bounds,
                &plan,
                &|| !cache.autos_running(),
            );
            break;
        }
    }
}

/// [`bake_plan_graph`] at the key level, for callers that don't have a full
/// `ReplannerConfig` yet, the boot-time prebake knows pack + robot geometry
/// + default masks long before any route exists.
///
/// a footprint bake is specific to the heading the leg sweeps at, which no
/// route has declared yet at boot. Every sweep in [`BOOT_BAKE_SWEEPS`] is
/// baked: the four cardinal held headings a robot squared to the field
/// starts at, and the travel-aligned sweep a tank drivetrain plans against.
/// a leg at any other heading self-bakes at construction. Without a
/// footprint the sweep is the heading-free circle and one entry serves
/// every leg.
#[allow(clippy::too_many_arguments)]
pub fn bake_field_key(
    pack: &crate::field::GamePack,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    cross_mask: u64,
    footprint: Option<&crate::field::RobotFootprint>,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    cache: &PlanGraphCache,
) {
    use crate::visibility_graph::SweepHeading;
    let sweeps: &[SweepHeading] = if footprint.is_some() {
        &BOOT_BAKE_SWEEPS
    } else {
        &[SweepHeading::Travel]
    };
    // a boot prebake serves every route built afterward, so it is pinned.
    for sweep in sweeps {
        bake_key(
            pack,
            alliance,
            robot_radius_m,
            avoid_mask,
            cross_mask,
            footprint,
            sweep,
            extra_obstacles,
            keep_in,
            true,
            cache,
        );
    }
}

/// [`bake_field_key`] for one sweep heading: the entry a leg with this
/// footprint and rotation spec plans against.
#[allow(clippy::too_many_arguments)]
pub fn bake_field_key_with_heading(
    pack: &crate::field::GamePack,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    cross_mask: u64,
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    cache: &PlanGraphCache,
) {
    bake_key(
        pack,
        alliance,
        robot_radius_m,
        avoid_mask,
        cross_mask,
        footprint,
        sweep,
        extra_obstacles,
        keep_in,
        false,
        cache,
    );
}

/// [`bake_field_key_with_heading`], pinning the entry when `pinned`, and
/// returning a hold on it; `None` for a pack whose terrain cannot be keyed.
#[allow(clippy::too_many_arguments)]
fn bake_key(
    pack: &crate::field::GamePack,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    cross_mask: u64,
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    pinned: bool,
    cache: &PlanGraphCache,
) -> Option<GraphHold> {
    bake_key_dropping(
        pack,
        alliance,
        robot_radius_m,
        avoid_mask,
        (cross_mask, 0),
        footprint,
        sweep,
        extra_obstacles,
        keep_in,
        pinned,
        cache,
    )
}

/// [`bake_key`] for the plans that drop the terrain `drop_mask` names
/// ([`endpoint_terrain`]).
#[allow(clippy::too_many_arguments)]
fn bake_key_dropping(
    pack: &crate::field::GamePack,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    (cross_mask, drop_mask): (u64, u64),
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    pinned: bool,
    cache: &PlanGraphCache,
) -> Option<GraphHold> {
    if pack.terrain.len() > 64 {
        return None; // unkeyable, mirrors the runtime bypass
    }
    let keyed_extras: Vec<&crate::field::Obstacle> = extra_obstacles
        .iter()
        .filter(|o| o.alliance == alliance || o.alliance == crate::field::Alliance::Neutral)
        .collect();
    let key = GraphKeyRef {
        pack_source: pack.source_id(),
        robot_radius_bits: robot_radius_m.to_bits(),
        avoid_mask,
        cross_mask,
        drop_mask,
        footprint,
        sweep: footprint.map(|_| sweep),
        extra_obstacles: &keyed_extras,
        keep_in,
    };
    if let Some(held) = cache.hold(&key, |first| bake_corners(pack, first)) {
        if pinned {
            cache.pin(&key);
        }
        return Some(held);
    }
    let key = key.to_owned();
    let corners = bake_corners(pack, &key);
    split_key_polygons(pack, &key, &cache.pieces);
    // A bake precedes the first plan of this key, so only a plan with its
    // exact inputs may adopt its graph as the entry that plan would build.
    Some(GraphHold(cache.put(key, corners, (pinned, true)).1))
}

/// split every polygon a plan of `key` can read into its convex pieces and
/// keep them in `store`, so no plan over the pack splits one on its own: the
/// hard set [`bake_corners`] plans against, stand-in outlines and the
/// authored outlines behind them alike. A polygon split for an earlier key
/// is only looked up.
fn split_key_polygons(
    pack: &crate::field::GamePack,
    key: &GraphKey,
    store: &crate::visibility_graph::PieceStore,
) {
    let robot_radius_m = f64::from_bits(key.robot_radius_bits);
    let (mut hard, _crossable) =
        pack.planning_sets(crate::field::Alliance::Blue, key.avoid_mask, key.cross_mask);
    for (ti, t) in pack.terrain.iter().enumerate().take(64) {
        if key.drop_mask & (1u64 << ti) != 0 {
            hard.retain(|h| !std::ptr::eq(*h, &t.obstacle));
        }
    }
    hard.extend(key.extra_obstacles.iter());
    let coarse =
        crate::visibility_graph::planning_obstacles_kept(&hard, robot_radius_m, Some(store));
    let stand_ins = coarse.iter().flatten();
    for obstacle in hard.iter().copied().chain(stand_ins) {
        if matches!(obstacle.shape, crate::field::Shape::Polygon { .. }) {
            store.split(&obstacle.shape);
        }
    }
}

/// the corner subgraph of `key` over `pack`, as the first build of a plan
/// of that key harvests it: the hard set it plans against, the terrain its
/// ends stand on left out, with its custom obstacles, and the stand-in
/// outlines the plan uses (other outlines would harvest corners the live
/// build does not produce). The corner subgraph is endpoint-independent by
/// construction, so the bake sweeps no endpoint row.
fn bake_corners(
    pack: &crate::field::GamePack,
    key: &GraphKey,
) -> crate::visibility_graph::CornerSubgraph {
    let robot_radius_m = f64::from_bits(key.robot_radius_bits);
    // the planning sets do not depend on the alliance
    let (mut hard, _crossable) =
        pack.planning_sets(crate::field::Alliance::Blue, key.avoid_mask, key.cross_mask);
    for (ti, t) in pack.terrain.iter().enumerate().take(64) {
        if key.drop_mask & (1u64 << ti) != 0 {
            hard.retain(|h| !std::ptr::eq(*h, &t.obstacle));
        }
    }
    hard.extend(key.extra_obstacles.iter());
    let coarse = crate::visibility_graph::planning_obstacles(&hard, robot_radius_m);
    let authored = hard;
    let hard: Vec<&crate::field::Obstacle> = match &coarse {
        Some(o) => o.iter().collect(),
        None => authored.clone(),
    };
    let field_bounds: Vec<crate::field::KeepIn> = if pack.length_m > 0.0 && pack.width_m > 0.0 {
        // from the pack's origin, not from zero: a fieldCenter pack keeps half
        // its coordinates below zero, and fencing at zero would put half the
        // field out of bounds.
        let (lo, hi) = pack.coordinate_bounds();
        vec![crate::field::KeepIn::Rect { min: lo, max: hi }]
    } else {
        Vec::new()
    };
    let sweep = key
        .sweep
        .as_ref()
        .unwrap_or(&crate::visibility_graph::SweepHeading::Travel);
    let corners = VisibilityGraph::build_corner_subgraph(
        &hard,
        robot_radius_m,
        &key.keep_in,
        &field_bounds,
        key.footprint.as_ref(),
        sweep,
    );
    // the key's barriers, read by the authored outlines as a plan reads
    // them, so no plan of the key makes them
    if let Some(crate::field::KeepIn::Rect { min, max }) = field_bounds.first() {
        let ctx = crate::visibility_graph::SweepCtx::new(
            robot_radius_m,
            key.footprint.as_ref(),
            sweep,
            &hard,
        );
        corners.barriers_or_make(|| {
            crate::visibility_graph::Barriers::new(&authored, &ctx, (*min, *max))
        });
    }
    corners
}

/// bake the field for every crossing-mask a route could realistically ask
/// for: the no-crossing default plus the subset unions of the pack's unique
/// terrain ids (each id's mask spans all its copies, exactly as
/// `segment_cross_mask` prices a `.cross(id)`). Reactive routes are built at
/// button-press time and are invisible to any warmup; enumerating the masks
/// lets them hit the cache undeclared. Subsets are enumerated fully up to 4
/// unique ids (15 masks); beyond that, singles only, multi-cross routes on
/// such packs self-bake on first contact.
#[allow(clippy::too_many_arguments)]
pub fn bake_field_variants(
    pack: &crate::field::GamePack,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    footprint: Option<&crate::field::RobotFootprint>,
    cache: &PlanGraphCache,
) {
    let mut id_masks: Vec<u64> = Vec::new();
    let mut seen: Vec<&str> = Vec::new();
    for t in &pack.terrain {
        if seen.contains(&t.obstacle.id.as_str()) {
            continue;
        }
        seen.push(&t.obstacle.id);
        let mask = pack
            .terrain_indices_by_id(&t.obstacle.id)
            .into_iter()
            .filter(|&i| i < 64)
            .fold(0u64, |m, i| m | (1u64 << i));
        if mask != 0 {
            id_masks.push(mask);
        }
    }
    let mut cross_masks: Vec<u64> = vec![0];
    if id_masks.len() <= FULL_CROSS_MASK_ENUMERATION_ID_CAP {
        for bits in 1..(1u32 << id_masks.len()) {
            let union = id_masks
                .iter()
                .enumerate()
                .filter(|(i, _)| bits & (1 << i) != 0)
                .fold(0u64, |m, (_, id)| m | id);
            cross_masks.push(union);
        }
    } else {
        cross_masks.extend(id_masks.iter().copied());
    }
    for cross_mask in cross_masks {
        bake_field_key(
            pack,
            alliance,
            robot_radius_m,
            avoid_mask,
            cross_mask,
            footprint,
            &[],
            &[],
            cache,
        );
    }
}

/// Process-wide bake registry: one shared [`PlanGraphCache`] per live
/// `GamePack`, so a boot-time prebake serves every runtime built afterward
/// and repeated constructions do not re-index the field.
///
/// Entries are keyed by allocation address but validated by upgrading the
/// stored `Weak` and pointer-comparing against the caller's `Arc`, so a freed
/// pack whose address got reused cannot serve its successor a stale bake
/// (the upgrade fails or the ptr_eq mismatches, and the slot is replaced).
static PACK_PLAN_CACHES: std::sync::Mutex<
    Vec<(
        std::sync::Weak<crate::field::GamePack>,
        std::sync::Arc<PlanGraphCache>,
    )>,
> = std::sync::Mutex::new(Vec::new());

pub fn plan_cache_for_pack(
    pack: &std::sync::Arc<crate::field::GamePack>,
) -> std::sync::Arc<PlanGraphCache> {
    let mut entries = PACK_PLAN_CACHES.lock().unwrap_or_else(|e| e.into_inner());
    // the caches of packs gone since are dropped on the chore thread, after
    // the registry is let go: a cache holds every graph its pack's plans
    // baked, which takes a while to free
    let (live, gone): (Vec<_>, Vec<_>) = entries.drain(..).partition(|(w, _)| w.strong_count() > 0);
    *entries = live;
    let mut found = None;
    for (weak, cache) in entries.iter() {
        if let Some(live) = weak.upgrade() {
            if std::sync::Arc::ptr_eq(&live, pack) {
                found = Some(std::sync::Arc::clone(cache));
                break;
            }
        }
    }
    let cache = found.unwrap_or_else(|| {
        let cache = std::sync::Arc::new(PlanGraphCache::new());
        entries.push((
            std::sync::Arc::downgrade(pack),
            std::sync::Arc::clone(&cache),
        ));
        cache
    });
    drop(entries);
    for (_, cache) in gone {
        crate::worker_pool::retire(Box::new(cache));
    }
    cache
}

#[allow(clippy::too_many_arguments)]
pub fn find_path_with_footprint(
    pack: &crate::field::GamePack,
    start: crate::field::Point2d,
    end: crate::field::Point2d,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    cross_mask: u64,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
) -> Option<PlannedPath> {
    find_path_with_footprint_cached(
        pack,
        start,
        end,
        alliance,
        robot_radius_m,
        avoid_mask,
        cross_mask,
        extra_obstacles,
        keep_in,
        footprint,
        sweep,
        None,
    )
}

/// [`find_path_with_footprint`] with an optional [`PlanGraphCache`]. A
/// visible start/end chord needs no graph. Otherwise, a cache hit reassembles
/// the graph from the baked corner subgraph and sweeps only the start/end
/// rows. The plan is byte-identical to the uncached build.
#[allow(clippy::too_many_arguments)]
pub fn find_path_with_footprint_cached(
    pack: &crate::field::GamePack,
    start: crate::field::Point2d,
    end: crate::field::Point2d,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    cross_mask: u64,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    cache: Option<&PlanGraphCache>,
) -> Option<PlannedPath> {
    let plan = |used: &mut Option<u64>| {
        find_path_with_footprint_impl::<true>(
            pack,
            start,
            end,
            alliance,
            robot_radius_m,
            avoid_mask,
            cross_mask,
            extra_obstacles,
            keep_in,
            footprint,
            sweep,
            cache,
            used,
        )
    };
    let began = plan_probe::start();
    let route = find_path_with_footprint_kept(
        plan,
        pack,
        (start, end),
        alliance,
        robot_radius_m,
        (avoid_mask, cross_mask),
        extra_obstacles,
        keep_in,
        footprint,
        sweep,
        cache,
    );
    plan_probe::stop(plan_probe::PATH_NS, began);
    route
}

thread_local! {
    /// the length past which this thread's route is of no use
    /// ([`find_path_within`]), and whether the search gave up on it
    static ROUTE_BOUND: std::cell::Cell<(f64, bool)> =
        const { std::cell::Cell::new((f64::INFINITY, false)) };
}

/// [`find_path_with_footprint_cached`] for a caller with no use for a route
/// longer than `within_m`: `None` when the search found every route to be
/// longer. That answer is kept and recorded under these inputs and this
/// length, apart from their route, so a replay of the plan uses the graph
/// entry the search read. A search that does not give up returns what the
/// plain call returns.
#[allow(clippy::too_many_arguments)]
pub(crate) fn find_path_within(
    pack: &crate::field::GamePack,
    (start, end): (crate::field::Point2d, crate::field::Point2d),
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    (avoid_mask, cross_mask): (u64, u64),
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    memo: &PlanGraphCache,
    within_m: f64,
) -> Option<Option<PlannedPath>> {
    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            ROUTE_BOUND.with(|bound| bound.set((f64::INFINITY, false)));
        }
    }
    let began = plan_probe::start();
    let key = PathKey::of(
        pack,
        (start, end),
        alliance,
        robot_radius_m,
        (avoid_mask, cross_mask),
        extra_obstacles,
        keep_in,
        footprint,
        sweep,
    );
    if let Some(route) = memo.kept_route(&key) {
        plan_probe::add(plan_probe::KEPT, 1);
        note_route(memo, &key, &route);
        plan_probe::stop(plan_probe::PATH_NS, began);
        return Some(route);
    }
    let longer = key.past(within_m);
    if memo.kept_route(&longer).is_some() {
        plan_probe::add(plan_probe::KEPT, 1);
        note_route(memo, &longer, &None);
        plan_probe::stop(plan_probe::PATH_NS, began);
        return None;
    }
    let mut used = None;
    // wide enough that a pruned build's check of its route against the bound
    // passes every route within `within_m`
    let bound_m = within_m + 2.0 * crate::visibility_graph::WITHIN_SLACK * (1.0 + within_m.abs());
    ROUTE_BOUND.with(|bound| bound.set((bound_m, false)));
    let reset = Reset;
    let route = find_path_with_footprint_impl::<true>(
        pack,
        start,
        end,
        alliance,
        robot_radius_m,
        avoid_mask,
        cross_mask,
        extra_obstacles,
        keep_in,
        footprint,
        sweep,
        Some(memo),
        &mut used,
    );
    let gave_up = ROUTE_BOUND.with(|bound| bound.get().1);
    drop(reset);
    plan_probe::stop(plan_probe::PATH_NS, began);
    if gave_up {
        note_route(memo, &longer, &None);
        memo.remember_path(longer, &None, used);
        return None;
    }
    note_route(memo, &key, &route);
    memo.remember_path(key, &route, used);
    Some(route)
}

/// [`find_path_with_footprint_cached`] over `plan`, the plan in full, or
/// the route the cache kept for it.
#[allow(clippy::too_many_arguments)]
fn find_path_with_footprint_kept(
    plan: impl Fn(&mut Option<u64>) -> Option<PlannedPath>,
    pack: &crate::field::GamePack,
    (start, end): (crate::field::Point2d, crate::field::Point2d),
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    (avoid_mask, cross_mask): (u64, u64),
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    cache: Option<&PlanGraphCache>,
) -> Option<PlannedPath> {
    let Some(memo) = cache else {
        return plan(&mut None);
    };
    let key = PathKey::of(
        pack,
        (start, end),
        alliance,
        robot_radius_m,
        (avoid_mask, cross_mask),
        extra_obstacles,
        keep_in,
        footprint,
        sweep,
    );
    // a kept route stands for the plan only over the entry that plan read,
    // and with its cache use: the lookup of that entry, counted as a use. A
    // plan whose entry has gone since is planned again, which reads or
    // enters the entry its key now finds, as the plan would.
    if let Some(route) = memo.kept_route(&key) {
        plan_probe::add(plan_probe::KEPT, 1);
        note_route(memo, &key, &route);
        return route;
    }
    let mut used = None;
    let route = plan(&mut used);
    note_route(memo, &key, &route);
    memo.remember_path(key, &route, used);
    route
}

/// The routes a plan asked of a cache, in order, each by its inputs
/// ([`record_routes`]).
pub(crate) type RouteReads = Vec<(PathKey, Option<PlannedPath>)>;

/// the bytes `reads` holds: each route's inputs, custom obstacles and points
pub(crate) fn route_reads_bytes(reads: &RouteReads) -> usize {
    reads
        .iter()
        .map(|(key, route)| {
            std::mem::size_of::<(PathKey, Option<PlannedPath>)>()
                + 8 * key.words.capacity()
                + key
                    .extra_obstacles
                    .iter()
                    .map(obstacle_bytes)
                    .sum::<usize>()
                + route.as_ref().map_or(0, |route| {
                    route.waypoints.capacity() * std::mem::size_of::<crate::field::Point2d>()
                })
        })
        .sum::<usize>()
        + reads.capacity().saturating_sub(reads.len())
            * std::mem::size_of::<(PathKey, Option<PlannedPath>)>()
}

/// the bytes an obstacle holds, its own and its outline's and names'
pub(crate) fn obstacle_bytes(obstacle: &crate::field::Obstacle) -> usize {
    std::mem::size_of::<crate::field::Obstacle>()
        + obstacle.id.capacity()
        + obstacle.note.as_ref().map_or(0, String::capacity)
        + match &obstacle.shape {
            crate::field::Shape::Polygon { vertices } => {
                vertices.capacity() * std::mem::size_of::<crate::field::Point2d>()
            }
            _ => 0,
        }
}

thread_local! {
    /// the routes asked of each cache by each plan [`record_routes`] runs
    /// on this thread, innermost last, with the cache's address
    static ROUTES: std::cell::RefCell<Vec<(usize, RouteReads)>> =
        const { std::cell::RefCell::new(Vec::new()) };
}

/// `work` run on the calling thread with each route it asks of `cache`
/// recorded, with its inputs, in order: the route search a later plan with
/// the same inputs makes ([`replay_routes`]). A route asked inside a
/// recorded run is recorded for every run over the same cache that encloses
/// it; a route asked of another cache, such as one a plan makes for a
/// search of its own, is not. A run that unwinds leaves no record behind.
pub(crate) fn record_routes<T>(
    cache: &PlanGraphCache,
    work: impl FnOnce() -> T,
) -> (T, RouteReads) {
    struct Pop;
    impl Drop for Pop {
        fn drop(&mut self) {
            ROUTES.with(|routes| routes.borrow_mut().pop());
        }
    }
    ROUTES.with(|routes| routes.borrow_mut().push((cache.address(), Vec::new())));
    let pop = Pop;
    let value = work();
    let reads = ROUTES
        .with(|routes| {
            routes
                .borrow_mut()
                .last_mut()
                .map(|(_, reads)| std::mem::take(reads))
        })
        .unwrap_or_default();
    drop(pop);
    (value, reads)
}

/// note a route a plan asked of `cache`, for every [`record_routes`] run
/// over it on this thread
fn note_route(cache: &PlanGraphCache, key: &PathKey, route: &Option<PlannedPath>) {
    ROUTES.with(|routes| {
        for (address, reads) in routes.borrow_mut().iter_mut() {
            if *address == cache.address() {
                reads.push((key.clone(), route.clone()));
            }
        }
    });
}

/// Ask `cache` for each route `reads` recorded, in order, as the plan that
/// recorded them asked ([`find_path_with_footprint_cached`]'s lookup of a kept
/// route, which counts its uses), and say whether each is still the route
/// recorded. Where every one is, a plan with the recorded plan's inputs made
/// now asks the same routes in the same order and gets the same answers,
/// with the same uses counted, since each route's inputs follow from the
/// plan's inputs and the routes before it. A lookup that answers otherwise
/// stops the replay; the plan made in full then asks every route again, and
/// the uses the replay counted come before its own, in the same order.
pub(crate) fn replay_routes(cache: &PlanGraphCache, reads: &RouteReads) -> bool {
    for (key, route) in reads {
        match cache.kept_route(key) {
            Some(kept) if same_route(&kept, route) => note_route(cache, key, &kept),
            _ => return false,
        }
    }
    true
}

/// The route from `start` to `end`. A start inside an avoid region leaves
/// it toward the region's way out ([`crate::visibility_graph`]'s
/// `escapes_region`); where no route does, as from a region spanning the
/// field, the plan is made again holding the escape only to leave the region
/// once and stay out.
#[allow(clippy::too_many_arguments)]
fn find_path_with_footprint_impl<const DIRECT: bool>(
    pack: &crate::field::GamePack,
    start: crate::field::Point2d,
    end: crate::field::Point2d,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    cross_mask: u64,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    cache: Option<&PlanGraphCache>,
    used: &mut Option<u64>,
) -> Option<PlannedPath> {
    let plan = |used: &mut Option<u64>| {
        find_path_with_footprint_once::<DIRECT>(
            pack,
            start,
            end,
            alliance,
            robot_radius_m,
            avoid_mask,
            cross_mask,
            extra_obstacles,
            keep_in,
            footprint,
            sweep,
            cache,
            used,
        )
    };
    plan(used).or_else(|| {
        if ROUTE_BOUND.with(|bound| bound.get().1) {
            return None;
        }
        start_inside_an_avoid_region(pack, start, alliance, avoid_mask, extra_obstacles)
            .then(|| crate::visibility_graph::with_leave_once_escapes(|| plan(used)))
            .flatten()
    })
}

/// [`find_path_with_footprint_impl`] under the escape rule in force
#[allow(clippy::too_many_arguments)]
fn find_path_with_footprint_once<const DIRECT: bool>(
    pack: &crate::field::GamePack,
    start: crate::field::Point2d,
    end: crate::field::Point2d,
    alliance: crate::field::Alliance,
    robot_radius_m: f64,
    avoid_mask: u64,
    cross_mask: u64,
    extra_obstacles: &[crate::field::Obstacle],
    keep_in: &[crate::field::KeepIn],
    footprint: Option<&crate::field::RobotFootprint>,
    sweep: &crate::visibility_graph::SweepHeading,
    cache: Option<&PlanGraphCache>,
    used: &mut Option<u64>,
) -> Option<PlannedPath> {
    if target_in_avoid_region(end, alliance, extra_obstacles) {
        return None;
    }
    // planning_sets returns (hard obstacles, crossable terrain). Crossed terrain
    // is free space here and is dropped entirely; only the hard set gates routing.
    let (mut hard, _crossable) = pack.planning_sets(alliance, avoid_mask, cross_mask);
    // Terrain containing either endpoint is crossable for this plan, allowing
    // departure from or arrival on a bump. Centers inside physical obstacles
    // remain localization errors; visibility_graph handles footprint contact
    // separately through endpoint escape.
    let mut drop_mask: u64 = 0;
    for (ti, t) in pack.terrain.iter().enumerate() {
        if crate::geometry::point_in_shape(start, &t.obstacle.shape)
            || crate::geometry::point_in_shape(end, &t.obstacle.shape)
        {
            hard.retain(|h| !std::ptr::eq(*h, &t.obstacle));
            if ti < 64 {
                drop_mask |= 1u64 << ti;
            }
        }
    }
    // More than 64 terrain shapes exceed the exact drop-set cache key.
    let cache = if pack.terrain.len() > 64 { None } else { cache };
    // a start inside a custom avoid region may exit it (e.g. 1 m from a hub
    // with an authored 1.5 m keep-out), and so may a start inside a pack
    // avoid zone on for the plan. `escapable` permits that departure and
    // restores the constraint at the region's edge. Physical pack obstacles
    // cannot receive this exemption.
    let mut escapable = leavable_avoid_zones(pack, &hard, start, end);
    let extra_from = hard.len();
    let keyed_extras: Vec<&crate::field::Obstacle> = extra_obstacles
        .iter()
        .filter(|o| o.alliance == alliance || o.alliance == crate::field::Alliance::Neutral)
        .collect();
    hard.extend(keyed_extras.iter().copied());
    escapable.extend(extra_from..hard.len());

    // Swap in coarser stand-in outlines where an obstacle carries more detail
    // than the bumper radius can resolve (see `planning_obstacles`). One
    // substitution for the whole plan, positions preserved, so the graph and
    // the smoothing pass sweep the same geometry; an edge leaving an endpoint
    // within reach of a stand-in judges that obstacle by its authored outline
    // (see `visibility_graph::judged_shape`). Every pack this repo ships is
    // untouched here.
    let coarse = crate::visibility_graph::planning_obstacles_kept(
        &hard,
        robot_radius_m,
        cache.map(|c| &*c.pieces),
    );
    let (hard, authored): (Vec<&crate::field::Obstacle>, _) = match &coarse {
        Some(o) => (o.iter().collect(), Some(hard)),
        None => (hard, None),
    };

    // one clearance context for the whole plan: the direct-chord test, the
    // graph build and the smoothing pass all sweep the same hard set.
    let mut plan_sweep = crate::visibility_graph::PlanSweep::new(
        start,
        end,
        &hard,
        robot_radius_m,
        footprint,
        sweep,
        &escapable,
        authored.as_deref(),
    );
    if let Some(c) = cache {
        plan_sweep.ctx.share_pieces(c.piece_store());
    }
    if pack.length_m > 0.0 && pack.width_m > 0.0 {
        let (field_min, field_max) = pack.coordinate_bounds();
        plan_sweep.ctx.set_field_bounds(field_min, field_max);
    }

    // a visible chord is already a shortest path. Implicit field bounds gate
    // corner nodes only; endpoint admission belongs to the explicit keep-ins.
    // infinite distances cannot be relaxed by Dijkstra and remain on that path.
    let direct_distance = crate::geometry::distance(start, end);
    if DIRECT
        && direct_distance.is_finite()
        && VisibilityGraph::direct_edge_visible(start, end, &hard, keep_in, &plan_sweep)
    {
        return Some(PlannedPath {
            waypoints: vec![start, end],
            total_distance_m: direct_distance,
        });
    }

    // the field walls are not obstacles in any pack; without a bound, plans hug
    // (or cross) the boundary and the physical robot wedges against the wall.
    // every plan therefore gets an implicit field-bounds keep-in. It gates the
    // route's corner nodes only (pulling waypoints toward the interior by the
    // robot radius) and leaves the start/goal connected, so a robot parked
    // against a wall can still plan away.
    let field_bounds: Vec<crate::field::KeepIn> = if pack.length_m > 0.0 && pack.width_m > 0.0 {
        // from the pack's origin, not from zero: a fieldCenter pack keeps half
        // its coordinates below zero, and fencing at zero would put half the
        // field out of bounds.
        let (lo, hi) = pack.coordinate_bounds();
        vec![crate::field::KeepIn::Rect { min: lo, max: hi }]
    } else {
        Vec::new()
    };

    let key = GraphKeyRef {
        pack_source: pack.source_id(),
        robot_radius_bits: robot_radius_m.to_bits(),
        avoid_mask,
        cross_mask,
        drop_mask,
        footprint,
        sweep: footprint.map(|_| sweep),
        extra_obstacles: &keyed_extras,
        keep_in,
    };
    // the id of the entry this plan reads or enters, once known; until then
    // an id no entry has, so the kept route of a plan that looked its key up
    // and read no entry is planned again
    if cache.is_some() {
        *used = Some(u64::MAX);
    }
    // an entry a deferring cache has not baked was made by a plan that swept
    // only what its route needed. When that plan's key is this plan's to the
    // bit, this plan bakes it, as the first would have. When the lookup
    // matched it by a heading within the key's tolerance, the entry is baked
    // as that first plan would have baked it, the graph a cache that bakes
    // every first plan serves this plan.
    let (prefab, own_unbaked) = match cache.map(|c| (c, c.lookup(&key))) {
        None => (None, None),
        Some((c, Lookup::Missing)) => {
            plan_probe::add(plan_probe::MISSES, 1);
            match c
                .corners_of_twin(&key)
                .and_then(|corners| c.enter_twin(&key, corners))
            {
                Some((id, entry)) => {
                    *used = Some(id);
                    (Some(entry), None)
                }
                None => (None, None),
            }
        }
        Some((_, Lookup::Baked(id, entry))) => {
            *used = Some(id);
            (Some(entry), None)
        }
        Some((c, Lookup::Unbaked(id, first))) => {
            *used = Some(id);
            if key.same_bits(&first) {
                (None, Some(id))
            } else {
                (Some(c.fill(id, bake_corners(pack, &first))), None)
            }
        }
    };
    // a key's barriers wall some starts from their goals
    // ([`crate::visibility_graph::Barriers`]): such a plan finds no route,
    // which its search would sweep every retry's pairs to prove. A plan
    // over a baked key asks before it builds; the plan that bakes the key,
    // and a plan with no cache, which makes the barriers for itself, asks
    // once its first build is made, before its retries or,
    // building with its own nodes first, before the retry after that build.
    // The barriers read the box every node of the plan stands in
    // ([`crate::visibility_graph::Barriers::separate_within`]); with
    // `parked`, also how deep its edges may reach into an obstacle an end is
    // parked against, which makes regions for the plan alone. A plan over a
    // baked key reads those only at its retries, where it asks again when
    // an end is parked against such an obstacle.
    let parked = std::cell::OnceCell::new();
    let parked = || -> &[(usize, f64)] {
        parked.get_or_init(|| plan_sweep.parked_depths(authored.as_deref().unwrap_or(&hard)))
    };
    let walled = |entry: &crate::visibility_graph::CornerSubgraph, with_parked: bool| {
        let Some(crate::field::KeepIn::Rect { min, max }) = field_bounds.first() else {
            return false;
        };
        if full_search() {
            return false;
        }
        let inner = plan_sweep
            .ctx
            .node_box((*min, *max), [start, end], robot_radius_m);
        let obstacles = authored.as_deref().unwrap_or(&hard);
        // a plan with no cache makes its barriers for itself: not when boxes
        // round their regions already leave its ends joined
        if cache.is_none()
            && !plan_sweep.may_be_walled(
                obstacles,
                (*min, *max),
                if with_parked { parked() } else { &[] },
                inner,
            )
        {
            #[cfg(test)]
            BARRIERS_SPARED.with(|n| n.set(n.get() + 1));
            return false;
        }
        let make = || {
            crate::visibility_graph::Barriers::new(
                authored.as_deref().unwrap_or(&hard),
                &plan_sweep.ctx,
                (*min, *max),
            )
        };
        let barriers = match cache {
            Some(_) => entry.barriers_or_make(make),
            None => std::sync::Arc::new(make()),
        };
        let walled = match barriers.as_ref() {
            Some(barriers) => barriers.separate_within(
                start,
                end,
                |k| plan_sweep.lets_end_in(k),
                if with_parked { parked() } else { &[] },
                inner,
            ),
            None => false,
        };
        #[cfg(test)]
        if walled {
            BARRIER_REFUSALS.with(|n| n.set(n.get() + 1));
        }
        if walled {
            plan_probe::add(plan_probe::WALLED, 1);
        }
        walled
    };
    let asked = prefab.is_some();
    // a start or goal deep inside a physical obstacle finds no route: every
    // edge from it carries the robot center across the obstacle, which every
    // edge test refuses. A plan over a key it read answers so before any
    // search, and so does a plan with no cache, which bakes no entry; one
    // that enters its key plans in full, as the entry it bakes is the key's
    // for every later plan.
    if (asked || cache.is_none())
        && authored
            .as_deref()
            .unwrap_or(&hard)
            .iter()
            .enumerate()
            .any(|(k, o)| {
                !escapable.contains(&k)
                    && (deep_inside(start, &o.shape) || deep_inside(end, &o.shape))
            })
        && !search_inside()
    {
        #[cfg(test)]
        INSIDE_REFUSALS.with(|n| n.set(n.get() + 1));
        plan_probe::add(plan_probe::WALLED, 1);
        return None;
    }
    if prefab.as_deref().is_some_and(|entry| walled(entry, false)) {
        return None;
    }
    // whether the plan asks the barriers at its retries: a plan that read
    // them before it built asks again only for the regions of an obstacle
    // an end is parked against, which that ask left out
    let asks_at_retries = || !asked || !parked().is_empty();
    // the obstacles' convex pieces an earlier plan of the key read
    if let Some(entry) = &prefab {
        plan_sweep.ctx.seed_pieces(entry);
    }
    // the cache's entry for this key, with `corners` its subgraph when the
    // key has none: a deferring cache's entry of this key is baked, and a
    // missing one entered
    let bake = |c: &PlanGraphCache, corners| match own_unbaked {
        Some(id) => (id, c.fill(id, corners)),
        None => c.put(key.to_owned(), corners, (false, false)),
    };

    // a plan whose start or goal is parked against an obstacle, or stands
    // nearer a wall than corner nodes may, builds with its own nodes from
    // the first: the arc nodes, the wall-band nodes its ends enable and
    // its slide-out nodes. A first build of corners alone may route it the
    // long way round where those nodes give a shorter route, and a graph
    // with every node finds the shortest. Only when that finds nothing do
    // contact runs and outline corners join. Every other plan builds its
    // corners first, and retries with its own nodes, then contact runs,
    // only when the build before finds nothing. A cached key bakes each
    // retry's corners once; a plan without a cache sweeps their pairs only
    // as its search comes to need them.
    let own_first = plan_sweep.needs_own_nodes(&field_bounds, robot_radius_m);
    let (first, entry, local) = if own_first {
        match (cache, prefab) {
            (_, Some(entry)) => (None, Some(entry), None),
            (Some(c), None) => {
                let corners = VisibilityGraph::corner_subgraph_for(
                    &hard,
                    robot_radius_m,
                    keep_in,
                    &field_bounds,
                    &plan_sweep,
                );
                let (id, entry) = bake(c, corners);
                *used = Some(id);
                (None, Some(entry), None)
            }
            (None, None) => {
                let mut corners = VisibilityGraph::corner_subgraph_for(
                    &hard,
                    robot_radius_m,
                    keep_in,
                    &field_bounds,
                    &plan_sweep,
                );
                corners.lazy = true;
                (None, None, Some(corners))
            }
        }
    } else if let Some(found) = cache
        .filter(|c| c.defers && prefab.is_none() && own_unbaked.is_none())
        .and_then(|c| {
            let graph = VisibilityGraph::build_unbaked(
                start,
                end,
                &hard,
                robot_radius_m,
                keep_in,
                &field_bounds,
                &plan_sweep,
            );
            let found = plan_route(&graph)?;
            // entered as the plan that bakes it would enter it
            *used = Some(c.reserve(key.to_owned()));
            Some((graph, found))
        })
    {
        (Some(found), None, None)
    } else {
        let build = || {
            VisibilityGraph::build_from_obstacles_prefab_with_sweep(
                start,
                end,
                &hard,
                robot_radius_m,
                keep_in,
                &field_bounds,
                prefab.as_deref(),
                &plan_sweep,
            )
        };
        // only a build over baked corners has its edges settled as a route
        // needs them
        let bound_m = ROUTE_BOUND.with(|bound| bound.get().0);
        // (a keep-in can refuse the chord between the ends that the
        // smoothing pass then takes, shorter than any route over the graph)
        let graph = if prefab.is_some() && bound_m.is_finite() && keep_in.is_empty() {
            use crate::visibility_graph::{with_settle_bound, Settled};
            match with_settle_bound(bound_m, build) {
                Settled::Built(graph) => graph,
                Settled::Longer => {
                    ROUTE_BOUND.with(|bound| bound.set((bound_m, true)));
                    return None;
                }
                Settled::Again => build(),
            }
        } else {
            build()
        };
        // the cache's entry for this key, harvested from the build on a miss.
        let entry = match (cache, prefab) {
            (_, Some(entry)) => Some(entry),
            (Some(c), None) => {
                let (id, entry) = bake(c, graph.harvest_corners());
                *used = Some(id);
                Some(entry)
            }
            (None, None) => None,
        };
        match plan_route(&graph) {
            Some(found) => (Some((graph, found)), entry, None),
            None => {
                let local = entry.is_none().then(|| {
                    let mut corners = graph.harvest_corners();
                    corners.lazy = true;
                    corners
                });
                (None, entry, local)
            }
        }
    };

    let (graph, search_result) = match first {
        Some(found) => found,
        None => {
            // the plan that enters a key, or has no cache, asks its barriers
            // before its retries; one that builds with its own nodes first,
            // which most often routes over them, asks once that build finds
            // no route. A plan that asked before it built asks again for an
            // obstacle an end is parked against.
            let base: &crate::visibility_graph::CornerSubgraph = match (&entry, &local) {
                (Some(entry), _) => entry,
                (None, Some(local)) => local,
                (None, None) => unreachable!("a plan without a cache bakes its own corners"),
            };
            if !own_first && asks_at_retries() && walled(base, true) {
                return None;
            }
            #[cfg(test)]
            SECOND_BUILDS.with(|n| n.set(n.get() + 1));
            let retrying = plan_probe::start();
            // a warm-up's retry corners for this plan's inputs
            let warm = entry
                .as_deref()
                .and_then(|entry| entry.warm.find(|| key.retry_inputs()));
            let mut found = None;
            for retry in [Retry::Slides, Retry::Contact] {
                if retry == Retry::Contact && own_first && asks_at_retries() && walled(base, true) {
                    return None;
                }
                // the stage's build judges first only the pairs a route
                // little longer than the straight way can take
                // ([`crate::visibility_graph::Within`]). A route found within
                // that is the full build's, ties included; one found longer
                // bounds the full build's route, which a build within its
                // length then finds; finding none, the stage judges every
                // pair.
                let mut within = crate::visibility_graph::Within::bounded(
                    WITHIN_STRAIGHT * crate::geometry::distance(start, end) + WITHIN_M,
                );
                #[cfg(test)]
                if !BOUND_FIRST.with(std::cell::Cell::get) {
                    within = crate::visibility_graph::Within::every_pair();
                }
                let mut widened = false;
                let built = loop {
                    let Some(graph) = VisibilityGraph::build_retry(
                        start,
                        end,
                        &hard,
                        robot_radius_m,
                        keep_in,
                        &field_bounds,
                        (base, warm.as_deref()),
                        &plan_sweep,
                        retry,
                        own_first,
                        &mut within,
                    ) else {
                        break None;
                    };
                    let route = plan_route(&graph);
                    let bound = within.bound;
                    if within.every_pair || within.no_route {
                        #[cfg(test)]
                        if bound.is_infinite() && (widened || within.no_route) {
                            bound_end(2);
                        }
                        break Some((graph, route));
                    }
                    match route {
                        Some(found) => {
                            let length = found.total_distance_m;
                            if length + crate::visibility_graph::WITHIN_SLACK * (1.0 + length)
                                <= bound
                            {
                                #[cfg(test)]
                                bound_end(usize::from(widened));
                                break Some((graph, Some(found)));
                            }
                            within = crate::visibility_graph::Within::bounded(if widened {
                                f64::INFINITY
                            } else {
                                length * (1.0 + WITHIN_WIDEN) + WITHIN_WIDEN
                            });
                            widened = true;
                        }
                        None => {
                            within = crate::visibility_graph::Within::every_pair();
                            widened = true;
                        }
                    }
                };
                let Some((graph, route)) = built else {
                    continue;
                };
                #[cfg(test)]
                RETRIES.with(|n| n.borrow_mut().push(retry));
                plan_probe::raise(
                    plan_probe::STAGE,
                    if retry == Retry::Slides { 2 } else { 3 },
                );
                if let Some(result) = route {
                    found = Some((graph, result));
                    break;
                }
            }
            plan_probe::stop(plan_probe::RETRY_NS, retrying);
            found?
        }
    };

    if let (Some(entry), Some(cache)) = (&entry, cache) {
        plan_sweep.ctx.keep_pieces(entry);
        bake_wanted_retries(
            (cache, entry, || entry.warm.set_for(key.retry_inputs())),
            &hard,
            authored.as_deref(),
            &escapable,
            robot_radius_m,
            footprint,
            sweep,
            (keep_in, &field_bounds),
        );
    }
    let smoothing = plan_probe::start();
    let smoothed_indices = smooth_path_with_ctx(
        &search_result.path,
        &graph,
        &hard,
        &plan_sweep.ctx,
        (&field_bounds, robot_radius_m),
    );
    plan_probe::stop(plan_probe::SMOOTH_NS, smoothing);

    let waypoints: Vec<_> = smoothed_indices.iter().map(|&i| graph.node(i)).collect();
    let mut total = 0.0;
    for window in waypoints.windows(2) {
        total += crate::geometry::distance(window[0], window[1]);
    }

    Some(PlannedPath {
        waypoints,
        total_distance_m: total,
    })
}

/// count a bounded retry stage's end ([`BOUND_ENDS`])
#[cfg(test)]
fn bound_end(end: usize) {
    BOUND_ENDS.with(|ends| {
        let mut counts = ends.get();
        counts[end] += 1;
        ends.set(counts);
    });
}

/// a retry stage's first bound on the length of its route
/// ([`crate::visibility_graph::Within`]): this many times the straight way
/// from the start to the goal, and this much more
const WITHIN_STRAIGHT: f64 = 1.1;
const WITHIN_M: f64 = 0.5;

/// the relative margin over a route found longer than its stage's first
/// bound that the stage's next build is bounded by: more than
/// [`crate::visibility_graph::WITHIN_SLACK`], so the full build's route,
/// no longer than that one, is found within it
const WITHIN_WIDEN: f64 = 1e-8;

// Helpers

/// how far inside a shape's outline (m) a point stands deep inside it
/// ([`deep_inside`]): beyond the 1 nm the boundary tests read as on the
/// outline and at which `geometry::segments_intersect` reads two edges as
/// touching, so every segment from it to a point outside reads as crossing
/// the outline
const DEEP_INSIDE_M: f64 = 1e-3;

/// whether `p` stands inside `shape` and at least [`DEEP_INSIDE_M`] from
/// each of its sides
fn deep_inside(p: crate::field::Point2d, shape: &crate::field::Shape) -> bool {
    use crate::field::Shape;
    match shape {
        Shape::Rectangle { min, max } => {
            (p.x_m - min.x_m)
                .min(max.x_m - p.x_m)
                .min(p.y_m - min.y_m)
                .min(max.y_m - p.y_m)
                >= DEEP_INSIDE_M
        }
        Shape::Circle { center, radius_m } => {
            crate::geometry::distance(p, *center) <= radius_m - DEEP_INSIDE_M
        }
        Shape::Polygon { vertices } => {
            let n = vertices.len();
            crate::geometry::point_in_shape(p, shape)
                && (0..n).all(|i| {
                    crate::geometry::distance_point_to_segment(
                        p,
                        vertices[i],
                        vertices[(i + 1) % n],
                    ) >= DEEP_INSIDE_M
                })
        }
    }
}

/// whether this thread's plans search past an end deep inside an
/// obstacle, as a test that checks they find no route asks
fn search_inside() -> bool {
    #[cfg(test)]
    return SEARCH_INSIDE.with(std::cell::Cell::get) || FULL_SEARCH.with(std::cell::Cell::get);
    #[cfg(not(test))]
    false
}

/// whether this thread's plans leave every no-route proof unasked, the
/// barriers and an end deep inside an obstacle, and search in full, as a
/// test that checks the proofs against the search asks
fn full_search() -> bool {
    #[cfg(test)]
    return FULL_SEARCH.with(std::cell::Cell::get);
    #[cfg(not(test))]
    false
}

/// `work` with this thread's plans searching in full ([`full_search`])
#[cfg(test)]
pub(crate) fn searching_in_full<T>(work: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            FULL_SEARCH.with(|full| full.set(self.0));
        }
    }
    let _restore = Restore(FULL_SEARCH.with(|full| full.replace(true)));
    work()
}

/// whether `start` stands inside a custom avoid region of `alliance` or a
/// pack avoid zone `avoid_mask` turns on: a region the plan may leave
/// ([`leavable_avoid_zones`])
fn start_inside_an_avoid_region(
    pack: &crate::field::GamePack,
    start: crate::field::Point2d,
    alliance: crate::field::Alliance,
    avoid_mask: u64,
    extra_obstacles: &[crate::field::Obstacle],
) -> bool {
    target_in_avoid_region(start, alliance, extra_obstacles)
        || pack.avoid_zones.iter().enumerate().any(|(i, zone)| {
            i < 64
                && avoid_mask & (1u64 << i) != 0
                && crate::geometry::point_in_shape(start, &zone.obstacle.shape)
        })
}

/// indices into `hard` of the pack avoid zones a plan's start may leave:
/// each zone in `hard` whose shape holds `start` and not `end`. A pack avoid
/// zone is a keep-out the route chose, not a solid, so a robot standing in
/// one drives out as from a custom avoid region. A zone holding the goal
/// stays solid, which refuses the target. The indices ascend, ahead of any
/// custom region appended after the planning sets.
pub(crate) fn leavable_avoid_zones(
    pack: &crate::field::GamePack,
    hard: &[&crate::field::Obstacle],
    start: crate::field::Point2d,
    end: crate::field::Point2d,
) -> Vec<usize> {
    if pack.avoid_zones.is_empty() {
        return Vec::new();
    }
    hard.iter()
        .enumerate()
        .filter(|(_, o)| {
            pack.avoid_zones
                .iter()
                .any(|z| std::ptr::eq(**o, &z.obstacle))
                && crate::geometry::point_in_shape(start, &o.shape)
                && !crate::geometry::point_in_shape(end, &o.shape)
        })
        .map(|(k, _)| k)
        .collect()
}

pub(crate) fn target_in_avoid_region(
    target: crate::field::Point2d,
    alliance: crate::field::Alliance,
    obstacles: &[crate::field::Obstacle],
) -> bool {
    obstacles.iter().any(|o| {
        (o.alliance == alliance || o.alliance == crate::field::Alliance::Neutral)
            && crate::geometry::point_in_shape(target, &o.shape)
    })
}

/// total-ordering wrapper for f64: BinaryHeap needs Ord and `total_cmp`
/// supplies it. A NaN weight never enters the queue, since `new_dist <
/// dist[v]` is false for NaN.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct OrdF64(pub(crate) f64);

impl Eq for OrdF64 {}

impl PartialOrd for OrdF64 {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OrdF64 {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.total_cmp(&other.0)
    }
}

// Tests

#[cfg(test)]
thread_local! {
    /// how many of this thread's plans have made a retry after the first
    /// build ([`Retry`]), so a test can tell which routes came from one.
    pub(crate) static SECOND_BUILDS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };

    /// how many of this thread's plans a key's barriers refused before any
    /// search ([`crate::visibility_graph::Barriers`])
    pub(crate) static BARRIER_REFUSALS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };

    /// the retries this thread's plans have built, in order, so a test can
    /// tell which one found a route
    pub(crate) static RETRIES: std::cell::RefCell<Vec<crate::visibility_graph::Retry>> =
        const { std::cell::RefCell::new(Vec::new()) };

    /// cleared, this thread's retry stages judge every pair at once; and
    /// how the bounded stages ended: within the first bound, within a
    /// widened one, or judging every pair after finding none
    pub(crate) static BOUND_FIRST: std::cell::Cell<bool> = const { std::cell::Cell::new(true) };
    pub(crate) static BOUND_ENDS: std::cell::Cell<[usize; 3]> = const { std::cell::Cell::new([0; 3]) };

    /// whether this thread's plans search past an end deep inside an
    /// obstacle ([`search_inside`])
    pub(crate) static SEARCH_INSIDE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };

    /// how many of this thread's plans an end deep inside an obstacle
    /// refused before any search ([`deep_inside`])
    pub(crate) static INSIDE_REFUSALS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };

    /// how many of this thread's plans without a cache made no barriers,
    /// the boxes round their regions leaving the ends joined
    /// ([`crate::visibility_graph::PlanSweep::may_be_walled`])
    pub(crate) static BARRIERS_SPARED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };

    /// whether this thread's plans ask no no-route proof ([`full_search`])
    pub(crate) static FULL_SEARCH: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

#[cfg(test)]
#[path = "pathfinding_direct_tests.rs"]
mod direct_tests;

/// a field whose only edge over a wall, between the wall's top
/// corners, passes a tooth's tip by the clearance a 0.88 m square held
/// square to the field keeps, to within 1e-10 m: turned 5e-10 rad, the
/// square's corner dips 2.2e-10 m and the edge is refused. A start on
/// the bump plans without it, a key no plan before it entered.
#[cfg(test)]
pub(crate) const TOOTHED_LEDGE: &str = r#"[meta]
name = "ToothedLedge"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [2.0, 0.0]
maxM = [9.0, 3.0]

[[obstacles]]
id = "roof"
shape = "rectangle"
minM = [1.0, 4.3]
maxM = [10.5, 8.0]

[[obstacles]]
id = "tooth"
shape = "polygon"
verticesM = [[5.3, 3.05], [5.7, 3.05], [5.5, 3.18225403805484]]

[[terrain]]
id = "bump"
shape = "rectangle"
minM = [0.2, 0.5]
maxM = [1.0, 1.5]
alliance = "neutral"
"#;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::field::{parse_game_pack, Alliance, Point2d};

    /// plan with no terrain crossed (cross_mask = 0): every terrain zone is a
    /// hard obstacle.
    fn plan(
        pack: &crate::field::GamePack,
        start: Point2d,
        end: Point2d,
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
    ) -> Option<PlannedPath> {
        find_path(
            pack,
            start,
            end,
            Alliance::Neutral,
            robot_radius_m,
            0,
            0,
            &[],
            keep_in,
        )
    }

    // Hand-crafted graph tests
    //
    // from_nodes_and_edges isolates search from geometry and graph construction.

    /// minimal graph: two nodes with one edge between them.
    fn two_node_graph(distance_m: f64) -> VisibilityGraph {
        VisibilityGraph::from_nodes_and_edges(
            vec![Point2d::new(0.0, 0.0), Point2d::new(1.0, 0.0)],
            vec![vec![(1, distance_m)], vec![(0, distance_m)]],
        )
    }

    /// Diamond: 4 nodes (0=start, 3=end) with two alternate routes.
    ///   0 --- 1 --- 3
    ///     \   |   /
    ///       \ | /
    ///   0 --- 2 --- 3
    /// top route: 0-1-3, distance via weights.
    /// bottom route: 0-2-3, distance via weights.
    fn diamond_graph(
        w01: f64,
        w13: f64, // top route weights
        w02: f64,
        w23: f64, // bottom route weights
    ) -> VisibilityGraph {
        VisibilityGraph::from_nodes_and_edges(
            vec![
                Point2d::new(0.0, 0.0),  // 0: start
                Point2d::new(1.0, 1.0),  // 1: top-middle
                Point2d::new(1.0, -1.0), // 2: bottom-middle
                Point2d::new(2.0, 0.0),  // 3: end
            ],
            vec![
                /* 0 */ vec![(1, w01), (2, w02)],
                /* 1 */ vec![(0, w01), (3, w13)],
                /* 2 */ vec![(0, w02), (3, w23)],
                /* 3 */ vec![(1, w13), (2, w23)],
            ],
        )
    }

    #[test]
    fn direct_path_in_two_node_graph() {
        let g = two_node_graph(5.0);
        let result = dijkstra(&g, 0, 1).unwrap();
        assert_eq!(result.path, vec![0, 1]);
        assert_eq!(result.total_distance_m, 5.0);
    }

    #[test]
    fn start_equals_end_returns_trivial_path() {
        let g = two_node_graph(5.0);
        let result = dijkstra(&g, 0, 0).unwrap();
        assert_eq!(result.path, vec![0]);
        assert_eq!(result.total_distance_m, 0.0);
    }

    #[test]
    fn disconnected_graph_returns_none() {
        // two isolated nodes, no edges.
        let g = VisibilityGraph::from_nodes_and_edges(
            vec![Point2d::new(0.0, 0.0), Point2d::new(1.0, 0.0)],
            vec![vec![], vec![]],
        );
        assert!(dijkstra(&g, 0, 1).is_none());
    }

    #[test]
    fn diamond_picks_shorter_top_route() {
        // top route: 0-1-3 = 1 + 1 = 2
        // bottom route: 0-2-3 = 10 + 10 = 20
        let g = diamond_graph(1.0, 1.0, 10.0, 10.0);
        let result = dijkstra(&g, 0, 3).unwrap();
        assert_eq!(result.path, vec![0, 1, 3]);
        assert_eq!(result.total_distance_m, 2.0);
    }

    #[test]
    fn diamond_picks_shorter_bottom_route() {
        // top route: 0-1-3 = 100 + 100 = 200
        // bottom route: 0-2-3 = 3 + 4 = 7
        let g = diamond_graph(100.0, 100.0, 3.0, 4.0);
        let result = dijkstra(&g, 0, 3).unwrap();
        assert_eq!(result.path, vec![0, 2, 3]);
        assert_eq!(result.total_distance_m, 7.0);
    }

    #[test]
    fn five_node_chain_finds_full_path() {
        // Linear graph: 0 - 1 - 2 - 3 - 4, each edge weight 1.
        let g = VisibilityGraph::from_nodes_and_edges(
            (0..5).map(|i| Point2d::new(i as f64, 0.0)).collect(),
            vec![
                vec![(1, 1.0)],
                vec![(0, 1.0), (2, 1.0)],
                vec![(1, 1.0), (3, 1.0)],
                vec![(2, 1.0), (4, 1.0)],
                vec![(3, 1.0)],
            ],
        );
        let result = dijkstra(&g, 0, 4).unwrap();
        assert_eq!(result.path, vec![0, 1, 2, 3, 4]);
        assert_eq!(result.total_distance_m, 4.0);
    }

    #[test]
    fn prefers_shortcut_over_longer_hop_sequence() {
        // 5 nodes: 0-1-2-3-4 chain with a shortcut 0-4 of higher weight
        // that's still cheaper than the 4-hop route.
        //
        //     0-(1)-1-(1)-2-(1)-3-(1)-4    = 4 via chain
        //     0--------(3)--------4         = 3 via shortcut
        let g = VisibilityGraph::from_nodes_and_edges(
            (0..5).map(|i| Point2d::new(i as f64, 0.0)).collect(),
            vec![
                /* 0 */ vec![(1, 1.0), (4, 3.0)],
                /* 1 */ vec![(0, 1.0), (2, 1.0)],
                /* 2 */ vec![(1, 1.0), (3, 1.0)],
                /* 3 */ vec![(2, 1.0), (4, 1.0)],
                /* 4 */ vec![(3, 1.0), (0, 3.0)],
            ],
        );
        let result = dijkstra(&g, 0, 4).unwrap();
        assert_eq!(result.path, vec![0, 4]);
        assert_eq!(result.total_distance_m, 3.0);
    }

    // tests against real visibility graphs
    //
    // these build a VisibilityGraph from obstacles and run Dijkstra on it,
    // exercising the whole pipeline.

    fn tiny_pack_with_one_obstacle() -> crate::field::GamePack {
        let toml = r#"
[meta]
name = "Test"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"

[[field.obstacles]]
id = "wall"
type = "rectangle"
minM = [4.0, 4.0]
maxM = [6.0, 6.0]
alliance = "neutral"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [5.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        parse_game_pack(toml).unwrap()
    }

    #[test]
    fn straight_line_path_when_no_obstacles_in_way() {
        let toml = r#"
[meta]
name = "Empty"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [5.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        let graph = VisibilityGraph::build(
            &pack,
            Point2d::new(1.0, 1.0),
            Point2d::new(9.0, 9.0),
            Alliance::Neutral,
            0.0,
            0,
            &[],
        );
        let result = dijkstra(&graph, 0, 1).unwrap();

        // direct path: 2 nodes, Euclidean distance of sqrt(128), about 11.314.
        assert_eq!(result.path.len(), 2);
        assert!((result.total_distance_m - 128f64.sqrt()).abs() < 1e-9);
    }

    #[test]
    fn routes_around_obstacle() {
        // same geometry as visibility_graph's two-hop test: rect at [4,4]-[6,6],
        // start at (2, 5), end at (8, 5). Direct path blocked.
        let pack = tiny_pack_with_one_obstacle();
        let start = Point2d::new(2.0, 5.0);
        let end = Point2d::new(8.0, 5.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.1, 0, &[]);

        let result = dijkstra(&graph, 0, 1).unwrap();

        // path should have at least 3 nodes (start + at least one corner + end)
        // and more likely 4 (going around via two corners).
        assert!(
            result.path.len() >= 3,
            "expected at least a 3-node path, got {} nodes",
            result.path.len()
        );

        // total distance must be greater than the direct Euclidean distance
        // (otherwise the path somehow cheated through the obstacle).
        let direct = 6.0; // (8-2) = 6 horizontal, same Y
        assert!(
            result.total_distance_m > direct,
            "path distance {} should exceed direct distance {}",
            result.total_distance_m,
            direct
        );

        // but not wildly longer: a rough check that the route is efficient
        // rather than a 100m detour.
        assert!(
            result.total_distance_m < direct * 2.0,
            "path distance {} is implausibly long",
            result.total_distance_m
        );
    }

    #[test]
    fn path_starts_with_start_and_ends_with_end() {
        let pack = tiny_pack_with_one_obstacle();
        let graph = VisibilityGraph::build(
            &pack,
            Point2d::new(2.0, 5.0),
            Point2d::new(8.0, 5.0),
            Alliance::Neutral,
            0.1,
            0,
            &[],
        );
        let result = dijkstra(&graph, 0, 1).unwrap();
        assert_eq!(result.path.first(), Some(&0));
        assert_eq!(result.path.last(), Some(&1));
    }

    #[test]
    fn zero_radius_rectangle_can_be_hugged() {
        // a point robot slides along a face between two corners of the wall
        // at [4,4]-[6,6], the route the same square authored as a polygon
        // already yields.
        let pack = tiny_pack_with_one_obstacle();
        let route = plan(
            &pack,
            Point2d::new(2.0, 5.0),
            Point2d::new(8.0, 5.0),
            0.0,
            &[],
        )
        .expect("a route around the wall at zero radius");
        assert_eq!(route.waypoints.len(), 4, "{:?}", route.waypoints);
        assert!((route.total_distance_m - (2.0 * 5.0f64.sqrt() + 2.0)).abs() < 1e-9);
    }

    // Smoothing tests

    #[test]
    fn smoothing_removes_all_intermediates_when_direct_clear() {
        // 5-node chain with no obstacles. The direct line from first to
        // last has clear LOS, so smoothing should collapse to [0, 4].
        let g = VisibilityGraph::from_nodes_and_edges(
            (0..5).map(|i| Point2d::new(i as f64, 0.0)).collect(),
            vec![vec![]; 5], // edges don't matter for smoothing
        );
        let path = vec![0, 1, 2, 3, 4];
        let smoothed = smooth_path(&path, &g, &[], 0.0);
        assert_eq!(smoothed, vec![0, 4]);
    }

    #[test]
    fn smoothing_preserves_short_paths() {
        // paths of 2 or fewer nodes should pass through unchanged.
        let g = VisibilityGraph::from_nodes_and_edges(
            vec![Point2d::new(0.0, 0.0), Point2d::new(1.0, 0.0)],
            vec![vec![], vec![]],
        );
        assert_eq!(smooth_path(&[], &g, &[], 0.0), Vec::<usize>::new());
        assert_eq!(smooth_path(&[0], &g, &[], 0.0), vec![0]);
        assert_eq!(smooth_path(&[0, 1], &g, &[], 0.0), vec![0, 1]);
    }

    #[test]
    fn smoothing_keeps_waypoints_when_obstacle_blocks_shortcut() {
        // 3-node path: 0 -> 1 -> 2, where 0->2 would cross an obstacle but
        // the path around via 1 is clear. Smoothing must keep 1.
        use crate::field::{Obstacle, Shape};
        let nodes = vec![
            Point2d::new(0.0, 0.0),  // 0
            Point2d::new(5.0, 5.0),  // 1 (above the obstacle)
            Point2d::new(10.0, 0.0), // 2
        ];
        let g = VisibilityGraph::from_nodes_and_edges(nodes, vec![vec![]; 3]);

        // Obstacle blocks the direct line 0 -> 2 (a rect straddling y=0).
        let wall = Obstacle {
            id: "wall".into(),
            shape: Shape::Rectangle {
                min: Point2d::new(3.0, -1.0),
                max: Point2d::new(7.0, 1.0),
            },
            alliance: crate::field::Alliance::Neutral,
            note: None,
        };
        let obstacles: Vec<&Obstacle> = vec![&wall];

        let smoothed = smooth_path(&[0, 1, 2], &g, &obstacles, 0.0);
        assert_eq!(smoothed, vec![0, 1, 2], "waypoint 1 must be preserved");
    }

    #[test]
    fn smoothing_drops_waypoint_when_shortcut_clear() {
        // same geometry but no obstacle, smoothing should drop node 1.
        let nodes = vec![
            Point2d::new(0.0, 0.0),
            Point2d::new(5.0, 5.0),
            Point2d::new(10.0, 0.0),
        ];
        let g = VisibilityGraph::from_nodes_and_edges(nodes, vec![vec![]; 3]);
        let smoothed = smooth_path(&[0, 1, 2], &g, &[], 0.0);
        assert_eq!(smoothed, vec![0, 2]);
    }

    // find_path integration tests

    #[test]
    fn find_path_empty_field_is_straight_line() {
        let toml = r#"
[meta]
name = "Empty"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [5.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        let plan = plan(
            &pack,
            Point2d::new(1.0, 1.0),
            Point2d::new(9.0, 9.0),
            0.0,
            &[],
        )
        .unwrap();

        assert_eq!(plan.waypoints.len(), 2);
        assert_eq!(plan.waypoints[0], Point2d::new(1.0, 1.0));
        assert_eq!(plan.waypoints[1], Point2d::new(9.0, 9.0));
        assert!((plan.total_distance_m - 128f64.sqrt()).abs() < 1e-9);
    }

    #[test]
    fn keep_in_allows_center_respects_erosion() {
        use crate::field::KeepIn;
        let rect = KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(4.0, 4.0),
        };
        assert!(rect.allows_center(Point2d::new(2.0, 2.0), 0.0));
        assert!(rect.allows_center(Point2d::new(0.5, 0.5), 0.4));
        assert!(!rect.allows_center(Point2d::new(0.5, 0.5), 0.6)); // eroded past it
        let circ = KeepIn::Circle {
            center: Point2d::new(0.0, 0.0),
            radius_m: 2.0,
        };
        assert!(circ.allows_center(Point2d::new(1.0, 0.0), 0.5));
        assert!(!circ.allows_center(Point2d::new(1.8, 0.0), 0.5));
    }

    #[test]
    fn find_path_keep_in_keeps_waypoints_inside_region() {
        use crate::field::KeepIn;
        let pack = tiny_pack_with_one_obstacle(); // obstacle at [4,4]-[6,6]
        let region = [KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(3.5, 3.5),
        }];
        let plan = plan(
            &pack,
            Point2d::new(0.5, 0.5),
            Point2d::new(3.0, 3.0),
            0.0,
            &region,
        )
        .unwrap();
        for w in &plan.waypoints {
            assert!(
                w.x_m >= -1e-9 && w.x_m <= 3.5 + 1e-9 && w.y_m >= -1e-9 && w.y_m <= 3.5 + 1e-9,
                "waypoint {:?} left the keep-in region",
                w
            );
        }
    }

    #[test]
    fn find_path_routes_around_obstacle() {
        let pack = tiny_pack_with_one_obstacle();
        let plan = plan(
            &pack,
            Point2d::new(2.0, 5.0),
            Point2d::new(8.0, 5.0),
            0.1,
            &[],
        )
        .unwrap();

        // path starts and ends at the right places
        assert_eq!(plan.waypoints.first(), Some(&Point2d::new(2.0, 5.0)));
        assert_eq!(plan.waypoints.last(), Some(&Point2d::new(8.0, 5.0)));

        // Has at least one intermediate waypoint (can't be straight line)
        assert!(
            plan.waypoints.len() >= 3,
            "expected path of at least 3 points going around obstacle, got {}",
            plan.waypoints.len()
        );

        // distance is greater than direct but not absurd
        assert!(plan.total_distance_m > 6.0);
        assert!(plan.total_distance_m < 12.0);
    }

    #[test]
    fn find_path_smoothing_reduces_waypoints_for_circle_obstacle() {
        // a circle obstacle produces 8 approximated corners in the graph.
        // Dijkstra's path will go through some of them; smoothing against
        // the real circle should drop waypoints that aren't strictly
        // necessary.
        let toml = r#"
[meta]
name = "CircleField"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"

[[field.obstacles]]
id = "pole"
type = "circle"
centerM = [5.0, 5.0]
radiusM = 0.5
alliance = "neutral"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [5.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        let plan = plan(
            &pack,
            Point2d::new(2.0, 5.0),
            Point2d::new(8.0, 5.0),
            0.1,
            &[],
        )
        .unwrap();

        // a circle in the way forces at least one intermediate waypoint, but
        // not all 8 octagon corners; smoothing collapses to the minimum set.
        assert!(plan.waypoints.len() >= 3);
        assert!(
            plan.waypoints.len() <= 5,
            "smoothing should drop unnecessary octagon corners, got {} waypoints",
            plan.waypoints.len()
        );
    }

    #[test]
    fn find_path_returns_none_for_unreachable_start() {
        // Box the start inside an obstacle. Can't see anything.
        let toml = r#"
[meta]
name = "Test"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"

[[field.obstacles]]
id = "boxtrap"
type = "rectangle"
minM = [2.0, 2.0]
maxM = [4.0, 4.0]
alliance = "neutral"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [5.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        // start is inside the box; end is outside
        let plan = plan(
            &pack,
            Point2d::new(3.0, 3.0),
            Point2d::new(8.0, 8.0),
            0.0,
            &[],
        );
        assert!(plan.is_none());
    }

    /// keys that differ by robot radius alone, each baked with
    /// `bake_key(.., pinned)` on the one-obstacle pack.
    struct RadiusKeys {
        pack: crate::field::GamePack,
    }

    impl RadiusKeys {
        fn radius(i: usize) -> f64 {
            0.1 + 0.001 * i as f64
        }

        fn bake(&self, cache: &PlanGraphCache, i: usize, pinned: bool) -> Option<GraphHold> {
            bake_key(
                &self.pack,
                Alliance::Neutral,
                Self::radius(i),
                0,
                0,
                None,
                &crate::visibility_graph::SweepHeading::Travel,
                &[],
                &[],
                pinned,
                cache,
            )
        }

        fn cached(&self, cache: &PlanGraphCache, i: usize) -> bool {
            cache.contains(&GraphKeyRef {
                pack_source: self.pack.source_id(),
                robot_radius_bits: Self::radius(i).to_bits(),
                avoid_mask: 0,
                cross_mask: 0,
                drop_mask: 0,
                footprint: None,
                sweep: None,
                extra_obstacles: &[],
                keep_in: &[],
            })
        }
    }

    fn radius_keys() -> RadiusKeys {
        RadiusKeys {
            pack: tiny_pack_with_one_obstacle(),
        }
    }

    fn arc_graphs() -> usize {
        crate::visibility_graph::ARC_GRAPHS.with(|n| n.get())
    }

    /// a key's arc corners are swept once, by the bake the first plan that
    /// needs them starts ([`bake_wanted_retries`]), and kept: that plan adds
    /// them for itself, unswept, and plans after the bake take them as they
    /// are. Every route is the uncached plan's, which adds the arc corners
    /// for each retry it makes. On the 2026 pack, a goal against the wall
    /// behind the red tower (no route) at 0.622 m and a start beside the
    /// tower's top-left corner at 0.51 m; a start a nanometre over plans
    /// again past the kept route.
    #[test]
    fn a_cached_key_sweeps_its_arc_corners_once() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/fields/rebuilt-2026.toml"
        ))
        .expect("shipped pack");
        let pack = parse_game_pack(&text).expect("shipped pack parses");
        let cases = [
            (
                0.622,
                Point2d::new(8.8075, 3.4316),
                Point2d::new(16.1786, 3.4932),
            ),
            (0.51, Point2d::new(0.57, 4.75), Point2d::new(3.47, 0.67)),
        ];
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        let travel = crate::visibility_graph::SweepHeading::Travel;
        for (r, start, end) in cases {
            let cached = |cache: &PlanGraphCache, start: Point2d| {
                find_path_with_footprint_cached(
                    &pack,
                    start,
                    end,
                    Alliance::Blue,
                    r,
                    0,
                    0,
                    &[],
                    &[],
                    None,
                    &travel,
                    Some(cache),
                )
            };
            let uncached =
                |start: Point2d| find_path(&pack, start, end, Alliance::Blue, r, 0, 0, &[], &[]);
            let before = arc_graphs();
            let first = uncached(start);
            assert!(arc_graphs() > before, "r {r}: no retry");
            let cache = PlanGraphCache::new();
            assert_eq!(cached(&cache, start), first, "r {r}");
            let hold = bake_key(
                &pack,
                Alliance::Blue,
                r,
                0,
                0,
                None,
                &travel,
                &[],
                &[],
                false,
                &cache,
            )
            .expect("the key's entry");
            assert!(
                hold.0.arcs.get().is_some(),
                "r {r}: the plan's bake kept them"
            );
            assert_eq!(hold.0.retry_bakes.claim(), 0, "r {r}: nothing left to bake");
            for step in 1..=3 {
                let moved = Point2d::new(start.x_m + step as f64 * 1e-9, start.y_m);
                let expected = uncached(moved);
                let before = arc_graphs();
                assert_eq!(cached(&cache, moved), expected, "r {r}");
                assert_eq!(arc_graphs(), before, "r {r}: plans take the baked ones");
            }
        }
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
    }

    /// a 0.88 m square turning from -0.7672 to -0.2016 rad, parked against
    /// a U traced with 200 points, bound for (4.17, 0.25). The start's own
    /// nodes lie on the line to a node it reaches directly, and summed the
    /// chain comes out an ulp shorter than that edge: the uncached plan,
    /// whose lazy build swept the chain, kept a waypoint 4e-16 m off the
    /// chord where the cached plan went straight. Each plan's route leaves
    /// out the edges a direct one makes redundant, and the cold cache, the
    /// warm cache and no cache agree to the bit.
    #[test]
    fn a_chain_on_a_direct_edge_routes_alike_cached_or_not() {
        let pack = parse_game_pack(TRACED_U_200).expect("pack parses");
        let half = 0.44;
        let square = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(-half, -half),
                Point2d::new(half, -half),
                Point2d::new(half, half),
                Point2d::new(-half, half),
            ],
            crate::field::RobotExtension::none(),
        )
        .expect("valid footprint");
        let sweep = crate::visibility_graph::SweepHeading::Rotating {
            start_rad: -0.7672177327086407,
            targets_rad: vec![-0.20156288001386607],
        };
        let plan = |cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                &pack,
                Point2d::new(9.125808829694444, 5.066062090138067),
                Point2d::new(4.168434657175211, 0.25361834445939496),
                Alliance::Blue,
                square.circumradius_m(),
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                &sweep,
                cache,
            )
            .expect("a route")
            .waypoints
        };
        let bits = |route: &[Point2d]| {
            route
                .iter()
                .map(|p| (p.x_m.to_bits(), p.y_m.to_bits()))
                .collect::<Vec<_>>()
        };
        let uncached = plan(None);
        let cache = PlanGraphCache::new();
        let (cold, warm) = (plan(Some(&cache)), plan(Some(&cache)));
        assert_eq!(
            bits(&cold),
            bits(&uncached),
            "{cold:?} against {uncached:?}"
        );
        assert_eq!(
            bits(&warm),
            bits(&uncached),
            "{warm:?} against {uncached:?}"
        );
    }

    /// a U from (6.19, 3.40) to (9.28, 5.66) traced with 200 points
    const TRACED_U_200: &str = r#"[meta]
name = "TracedU"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "tracedU"
shape = "polygon"
verticesM = [
    [6.186811077534409, 3.397191172271989], [6.240982344355968, 3.3969982201402975],
    [6.294516067353927, 3.397537188997766], [6.34791395182684, 3.396749769000837],
    [6.400784279677264, 3.3969249552546765], [6.453524590049059, 3.39722030995113],
    [6.508122394665848, 3.3965823827509456], [6.560472325550897, 3.397605910684903],
    [6.614175204197865, 3.397004093880398], [6.668044327969015, 3.3965425267068063],
    [6.720349284597065, 3.396875769369451], [6.774816676167061, 3.3967892886596904],
    [6.826631098933925, 3.397187071797944], [6.880962708008338, 3.397670109780718],
    [6.933855403209413, 3.396516649785292], [6.986926700268214, 3.3969325621933417],
    [7.041337202197041, 3.3964218170714697], [7.0937104408687, 3.397669236190073],
    [7.147405644984351, 3.397063815259679], [7.2014924924665635, 3.3973195919619212],
    [7.253674813007498, 3.3970912553586032], [7.3075766818449255, 3.39668979698743],
    [7.36009678270191, 3.3966118399660163], [7.413467029237261, 3.3974693040918185],
    [7.467790176744063, 3.397047732434602], [7.5205548808760945, 3.3970529582759754],
    [7.573716860332064, 3.3974001940851113], [7.626906080886864, 3.397852440113547],
    [7.680488776125564, 3.3970585270389444], [7.734165938899137, 3.396816978636398],
    [7.786442274201275, 3.396745989864163], [7.84080762951327, 3.397567941542108],
    [7.893944468203811, 3.3972811797577935], [7.947713734276661, 3.3969803185115293],
    [8.000329416349699, 3.3968053302714583], [8.053509889360408, 3.396730422482837],
    [8.107540758588918, 3.396865266145657], [8.160412443831449, 3.397395195507346],
    [8.214448585061334, 3.3965237867297575], [8.26675745111207, 3.3962910679854486],
    [8.320758650569863, 3.3967273727535496], [8.374179948737812, 3.3966875205533307],
    [8.426535685729375, 3.397305819328827], [8.480173076356543, 3.3967620323605012],
    [8.534246438074446, 3.397532343397369], [8.587071109366143, 3.396962513308007],
    [8.6401758293662, 3.3970877975743505], [8.693008286764465, 3.3970106464391856],
    [8.745846349336345, 3.3972581373033734], [8.799769790843124, 3.3965232452167546],
    [8.853655109120881, 3.396908180051336], [8.90696534832315, 3.3965644543871734],
    [8.960169115623957, 3.3965798893592214], [9.013388563708485, 3.3970632534151655],
    [9.066356642932258, 3.3964761881640544], [9.120207705384358, 3.39722226573137],
    [9.173009707508468, 3.39684604267603], [9.227117687544935, 3.3972344553894898],
    [9.280418206265958, 3.3967563529106855], [9.280001536204022, 3.4504832840976527],
    [9.279303294293376, 3.5054402821080886], [9.279417785575593, 3.558474359426982],
    [9.28068970489362, 3.6126467396749793], [9.279720112959751, 3.667251251952933],
    [9.27961694616219, 3.720081757360544], [9.279977636124041, 3.7739461837950152],
    [9.280104516466698, 3.828429362187121], [9.279382973598462, 3.8822522243857533],
    [9.280622433147931, 3.9356940956745357], [9.280098128581503, 3.9890013826398976],
    [9.279550686966298, 4.043823774913219], [9.280438567884412, 4.097114119683625],
    [9.280565514263133, 4.150614505565396], [9.27987829716744, 4.204343970562086],
    [9.280317187141288, 4.258173959107529], [9.280313039451528, 4.311995251892392],
    [9.280063811364448, 4.366676632534634], [9.280165971403235, 4.42105294072762],
    [9.279768515011217, 4.474696389134563], [9.28084107957317, 4.5281331987440065],
    [9.279325034089773, 4.582247469946048], [9.280659929118741, 4.635923299800926],
    [9.280533502940255, 4.689538350345031], [9.279295378132469, 4.742897627466114],
    [9.28046170121487, 4.796912747918919], [9.280344532847213, 4.850970497053882],
    [9.280393281845043, 4.905459123911597], [9.279456910483207, 4.958927511030425],
    [9.279884632958817, 5.012606509107002], [9.279816392387481, 5.066598159808243],
    [9.227059622040969, 5.067477694279354], [9.173541763282401, 5.066459640070979],
    [9.120380579740846, 5.066016880253766], [9.067539102916374, 5.066536145498287],
    [9.014865263205335, 5.06622373777324], [8.960763099242882, 5.065667392857544],
    [8.908882858110644, 5.066884140163575], [8.855625394938182, 5.067034141978285],
    [8.802102240591005, 5.065979676404356], [8.74879228186196, 5.065750260376131],
    [8.695429043651426, 5.066414699327344], [8.64265739111147, 5.066876146781348],
    [8.589615769871026, 5.066618945259169], [8.535135888265634, 5.06609906527525],
    [8.482915889658198, 5.0667189458698445], [8.429835365536695, 5.067196308774812],
    [8.375912713826235, 5.065957880615261], [8.323279458815398, 5.066550209063214],
    [8.270225515475218, 5.066331044908518], [8.21810457576579, 5.06668805408048],
    [8.164137927379334, 5.066653116183515], [8.111445944329008, 5.065927449076141],
    [8.057875638490758, 5.067568382769815], [8.004801391423408, 5.066046992585956],
    [7.9512415127396165, 5.065707894827318], [7.898749941881036, 5.0667307213901545],
    [7.8449710536685, 5.066477141541891], [7.791940801946702, 5.0666501537035185],
    [7.738971394215262, 5.066593478245768], [7.68501953595126, 5.067174870831813],
    [7.631849753110732, 5.06647338483427], [7.579574549463479, 5.066388211191677],
    [7.52647580154501, 5.066339284406655], [7.47318778284565, 5.066399255589971],
    [7.419956194364617, 5.066514396763222], [7.3669488033607875, 5.067127682511054],
    [7.313109801239783, 5.066149878402046], [7.260721548098155, 5.067455266445157],
    [7.20724618414442, 5.066920771180627], [7.154030164217362, 5.065723608780582],
    [7.101107051875824, 5.066142942400641], [7.047369124946147, 5.066790833392962],
    [6.994960934416245, 5.066858834990118], [6.941775547508393, 5.067048093180349],
    [6.888625292863851, 5.0666945386511975], [6.835032669591522, 5.066685969354595],
    [6.782944437557987, 5.065972617296264], [6.729299028324008, 5.067240956432418],
    [6.729257388574775, 5.120262169030104], [6.728928665197843, 5.173533720470045],
    [6.728987600967894, 5.227824974905509], [6.729182097639866, 5.280961597458961],
    [6.729233228582779, 5.334334631704475], [6.728997575294984, 5.3878815182636055],
    [6.729440784401645, 5.442017320988496], [6.729305518839269, 5.494426473449359],
    [6.7294622455229645, 5.548784421705326], [6.729737802567312, 5.601697470389941],
    [6.729566195023372, 5.656680912267467], [6.680508463689902, 5.656485245718074],
    [6.630755531015271, 5.656185472837205], [6.5814204238948895, 5.655983811262812],
    [6.532490587814165, 5.6562337606116015], [6.483259468747934, 5.656907442376112],
    [6.434027448709617, 5.656687902052354], [6.385030932410228, 5.6564471618693615],
    [6.33478149598364, 5.65622374073605], [6.2860378791462015, 5.65702756402821],
    [6.236635231449989, 5.655883101283123], [6.187230218150162, 5.656789195495391],
    [6.187688191938852, 5.602294441149542], [6.187535776527812, 5.5477268682249745],
    [6.187657970695077, 5.494656052093587], [6.187109063809145, 5.440960417888598],
    [6.1873950837265435, 5.387084702627937], [6.187583611701022, 5.332972240405948],
    [6.187798481478729, 5.279012528510106], [6.1871195180560825, 5.225993907631343],
    [6.1875902417860065, 5.171481784956066], [6.1869109332771455, 5.117634467031372],
    [6.187216368510197, 5.065066588877521], [6.187355842119981, 5.010893677820283],
    [6.188390869777506, 4.956930739365266], [6.187265972362164, 4.90358371774819],
    [6.187638555622537, 4.849305450253066], [6.187864095026665, 4.795680797361661],
    [6.188045305106642, 4.741271101684443], [6.186861536453862, 4.688016602565449],
    [6.186992285349921, 4.634501140860334], [6.187652304571334, 4.58035942249593],
    [6.187585272908153, 4.526432866167512], [6.187681922886589, 4.472874767210494],
    [6.187582802815382, 4.418919171750673], [6.187359066589867, 4.365408266309613],
    [6.18737710894166, 4.310611325550168], [6.186685833701921, 4.2574188113764535],
    [6.187758973702978, 4.204190937594271], [6.18771399933191, 4.150054781167193],
    [6.187277287279621, 4.096160029411236], [6.187004024726681, 4.043169261674975],
    [6.187916847843764, 3.9879451143482774], [6.188191157133171, 3.934154868302985],
    [6.1876487184149545, 3.8811360311565264], [6.187542154208885, 3.8265928207348616],
    [6.187690957007482, 3.7735075175326136], [6.188078272177175, 3.7202304369673342],
    [6.187652180074396, 3.6659974278650274], [6.188153625812871, 3.6125091823246027],
    [6.188331238794354, 3.559100356971083], [6.187567906271073, 3.503806020714524],
    [6.1876247566788045, 3.451688935967564]
]
"#;

    /// a plan with no route whose corners all keep their nodes makes no
    /// arc retry: it would add no node and only narrow the endpoint rows.
    /// Here the start stands inside the block.
    #[test]
    fn a_failed_plan_with_no_lost_corner_skips_the_second_build() {
        let pack = parse_game_pack(
            "[meta]\nname = \"Box\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.0\n\
             widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n[[obstacles]]\n\
             id = \"box\"\nshape = \"rectangle\"\nminM = [6.0, 3.0]\nmaxM = [8.0, 5.0]\n",
        )
        .unwrap();
        let before = arc_graphs();
        let route = find_path(
            &pack,
            Point2d::new(7.0, 4.0),
            Point2d::new(2.0, 2.0),
            Alliance::Blue,
            0.45,
            0,
            0,
            &[],
            &[],
        );
        assert_eq!(route, None);
        assert_eq!(arc_graphs(), before);
    }

    /// a plan that finds another plan's entry entered first for its key, with
    /// other corners than the ones it built, records reads that do not stand:
    /// it did not enter the entry it read. One that finds corners the same to
    /// the bit as its own counts the entry as its own
    #[test]
    fn a_plan_that_loses_the_race_to_enter_its_key_records_reads_that_do_not_stand() {
        let keys = radius_keys();
        let cache = PlanGraphCache::new();
        let key = GraphKeyRef {
            pack_source: keys.pack.source_id(),
            robot_radius_bits: RadiusKeys::radius(0).to_bits(),
            avoid_mask: 0,
            cross_mask: 0,
            drop_mask: 0,
            footprint: None,
            sweep: None,
            extra_obstacles: &[],
            keep_in: &[],
        };
        let corners = VisibilityGraph::build(
            &keys.pack,
            Point2d::new(1.0, 1.0),
            Point2d::new(9.0, 9.0),
            Alliance::Neutral,
            RadiusKeys::radius(0),
            0,
            &[],
        )
        .harvest_corners();
        let mut other = corners.clone();
        other.corners[0].x_m = f64::from_bits(other.corners[0].x_m.to_bits() + 1);
        // another worker enters the key first
        drop(cache.put(key.to_owned(), other, (false, false)));
        let (_, reads) =
            record_reads(|| cache.put(key.to_owned(), corners.clone(), (false, false)));
        assert!(
            cache.reads_stand(&reads) == Ok(false),
            "the entry is another plan's corners"
        );
        let fresh = PlanGraphCache::new();
        drop(fresh.put(key.to_owned(), corners.clone(), (false, false)));
        let (_, mine) = record_reads(|| fresh.put(key.to_owned(), corners, (false, false)));
        assert!(
            fresh.reads_stand(&mine) == Ok(true),
            "corners the same to the bit as its own"
        );
    }

    /// Entry and route memo contention can be retried with the same record.
    #[test]
    fn cache_read_validation_retries_busy_entries_and_routes() {
        let cache = PlanGraphCache::new();
        let reads = CacheReads::default();
        {
            let _held = cache.entries.lock().unwrap();
            assert_eq!(cache.reads_stand(&reads), Err(()));
        }
        {
            let _held = cache.paths.lock().unwrap();
            assert_eq!(cache.reads_stand(&reads), Err(()));
        }
        assert_eq!(cache.reads_stand(&reads), Ok(true));
    }

    /// reads that wait on a retry bake's record while another thread holds it
    /// decline at once, as no plan's thread is waited on
    #[test]
    fn reads_decline_at_once_while_a_bake_holds_its_record() {
        let cache = std::sync::Arc::new(PlanGraphCache::new());
        let witness = BakeWitness::default();
        let mut reads = CacheReads::default();
        reads.own_bakes.push(std::sync::Arc::clone(&witness));
        let (held_tx, held) = std::sync::mpsc::channel();
        let (release, released) = std::sync::mpsc::channel::<()>();
        let holder = {
            let witness = std::sync::Arc::clone(&witness);
            std::thread::spawn(move || {
                let _kept = witness.lock().unwrap();
                held_tx.send(()).unwrap();
                let _ = released.recv();
            })
        };
        held.recv().unwrap();
        let (answer_tx, answer) = std::sync::mpsc::channel();
        let checker = {
            let cache = std::sync::Arc::clone(&cache);
            std::thread::spawn(move || answer_tx.send(cache.reads_stand(&reads)).unwrap())
        };
        let stood = answer.recv_timeout(std::time::Duration::from_secs(5));
        release.send(()).unwrap();
        holder.join().unwrap();
        checker.join().unwrap();
        assert_eq!(
            stood,
            Ok(Err(())),
            "the check reports contention without waiting"
        );
    }

    #[test]
    fn cache_evicts_the_least_recently_used_entry_and_ignores_a_repeated_put() {
        let keys = radius_keys();
        let cache = PlanGraphCache::new();
        let key0 = GraphKeyRef {
            pack_source: keys.pack.source_id(),
            robot_radius_bits: RadiusKeys::radius(0).to_bits(),
            avoid_mask: 0,
            cross_mask: 0,
            drop_mask: 0,
            footprint: None,
            sweep: None,
            extra_obstacles: &[],
            keep_in: &[],
        };
        drop(keys.bake(&cache, 0, false));
        let corners = VisibilityGraph::build(
            &keys.pack,
            Point2d::new(1.0, 1.0),
            Point2d::new(9.0, 9.0),
            Alliance::Neutral,
            RadiusKeys::radius(0),
            0,
            &[],
        )
        .harvest_corners();
        drop(cache.put(key0.to_owned(), corners.clone(), (false, false)));
        drop(cache.put(key0.to_owned(), corners, (false, false)));
        assert_eq!(cache.entry_count(), 1);
        for i in 1..PLAN_GRAPH_CACHE_CAP {
            drop(keys.bake(&cache, i, false));
        }
        assert_eq!(cache.entry_count(), PLAN_GRAPH_CACHE_CAP);
        // a lookup of the oldest entry makes entry 1 the least recently used.
        assert!(cache.get(&key0).is_some());
        drop(keys.bake(&cache, PLAN_GRAPH_CACHE_CAP, false));
        assert_eq!(cache.entry_count(), PLAN_GRAPH_CACHE_CAP);
        assert!(keys.cached(&cache, 0), "a used entry stays");
        assert!(!keys.cached(&cache, 1), "the least recently used goes");
        assert!(keys.cached(&cache, 2));
        assert!(keys.cached(&cache, PLAN_GRAPH_CACHE_CAP));
    }

    /// a route the cache keeps stands for its plan's use of the cache: a
    /// repeat of the plan counts a use of its graph's entry, as the plan
    /// does, and once that entry is evicted the repeat plans again and bakes
    /// it, so no later plan finds the cache in another state than it would
    /// with every plan made in full.
    #[test]
    fn a_kept_route_uses_its_graph_entry_as_its_plan_did() {
        let keys = radius_keys();
        let cache = PlanGraphCache::new();
        let plan = |cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                &keys.pack,
                Point2d::new(1.0, 5.0),
                Point2d::new(9.0, 5.0),
                Alliance::Neutral,
                RadiusKeys::radius(0),
                0,
                0,
                &[],
                &[],
                None,
                &crate::visibility_graph::SweepHeading::Travel,
                cache,
            )
        };
        let reference = plan(None);
        assert!(
            reference.as_ref().is_some_and(|r| r.waypoints.len() > 2),
            "the route rounds the wall through its graph"
        );
        assert_eq!(plan(Some(&cache)), reference);
        assert!(keys.cached(&cache, 0));
        for i in 1..PLAN_GRAPH_CACHE_CAP {
            drop(keys.bake(&cache, i, false));
        }
        // the repeat counts a use of entry 0, so entry 1 is the least
        // recently used when the next bake evicts one
        assert_eq!(plan(Some(&cache)), reference);
        drop(keys.bake(&cache, PLAN_GRAPH_CACHE_CAP, false));
        assert!(keys.cached(&cache, 0), "the repeat counted a use");
        assert!(!keys.cached(&cache, 1));
        for i in PLAN_GRAPH_CACHE_CAP + 1..=2 * PLAN_GRAPH_CACHE_CAP {
            drop(keys.bake(&cache, i, false));
        }
        assert!(!keys.cached(&cache, 0));
        assert_eq!(plan(Some(&cache)), reference);
        assert!(keys.cached(&cache, 0), "the repeat baked the evicted entry");
    }

    /// a boot prebake's entries and the entries a runtime holds outlast any
    /// number of later bakes; with nothing evictable the cache grows, and a
    /// released hold lets its entry go.
    #[test]
    fn pinned_and_held_entries_are_never_evicted() {
        let keys = radius_keys();
        let cache = PlanGraphCache::new();
        drop(keys.bake(&cache, 0, true));
        let held = keys.bake(&cache, 1, false).expect("keyable");
        for round in 0..3 {
            for i in 0..PLAN_GRAPH_CACHE_CAP {
                drop(keys.bake(&cache, 2 + round * PLAN_GRAPH_CACHE_CAP + i, false));
            }
        }
        assert_eq!(cache.entry_count(), PLAN_GRAPH_CACHE_CAP);
        assert!(keys.cached(&cache, 0), "the pinned entry stays");
        assert!(keys.cached(&cache, 1), "the held entry stays");

        // everything held: the cache grows past its cap.
        let holds: Vec<GraphHold> = (0..PLAN_GRAPH_CACHE_CAP + 4)
            .filter_map(|i| keys.bake(&cache, 10_000 + i, false))
            .collect();
        assert!(cache.entry_count() > PLAN_GRAPH_CACHE_CAP);
        drop(holds);
        drop(held);
        drop(keys.bake(&cache, 20_000, false));
        assert_eq!(
            cache.entry_count(),
            PLAN_GRAPH_CACHE_CAP,
            "released, the cache shrinks back to its cap"
        );
        assert!(keys.cached(&cache, 20_000));
        assert!(keys.cached(&cache, 0), "still pinned");
        assert!(
            !keys.cached(&cache, 1),
            "a released hold lets its entry go first"
        );

        // pinning an entry already stored pins it.
        let late = keys.bake(&cache, 30_000, false);
        drop(late);
        drop(keys.bake(&cache, 30_000, true));
        for i in 0..2 * PLAN_GRAPH_CACHE_CAP {
            drop(keys.bake(&cache, 40_000 + i, false));
        }
        assert!(keys.cached(&cache, 30_000));
    }

    /// a 16 x 8 field with `n` terrain blocks under distinct ids.
    fn pack_with_terrain_ids(n: usize) -> crate::field::GamePack {
        let mut toml = String::from(
            r#"
[meta]
name = "Terrain ids"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
"#,
        );
        for i in 0..n {
            let x = 1.0 + 2.0 * i as f64;
            toml.push_str(&format!(
                "\n[[terrain]]\nid = \"block{i}\"\nshape = \"rectangle\"\nminM = [{x}, 3.0]\nmaxM = [{}, 5.0]\nalliance = \"neutral\"\n",
                x + 1.0
            ));
        }
        parse_game_pack(&toml).unwrap()
    }

    #[test]
    fn variant_bake_enumerates_id_subsets_up_to_four_and_singles_beyond() {
        for (ids, entries) in [(3usize, 8usize), (4, 16), (5, 6)] {
            let pack = pack_with_terrain_ids(ids);
            let cache = PlanGraphCache::new();
            bake_field_variants(&pack, Alliance::Blue, 0.3, 0, None, &cache);
            assert_eq!(cache.entry_count(), entries, "{ids} terrain ids");
        }
    }

    // Terrain crossing

    /// a field with one terrain block straddling the direct path. Start (1,4) ->
    /// end (15,4); the block is [7,9] x [2,6], so y=4 goes straight through it.
    fn pack_with_terrain_block() -> crate::field::GamePack {
        let toml = r#"
[meta]
name = "Terrain"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[terrain]]
id = "block"
shape = "rectangle"
minM = [7.0, 2.0]
maxM = [9.0, 6.0]
alliance = "neutral"
"#;
        parse_game_pack(toml).unwrap()
    }

    fn crosses_block(path: &PlannedPath) -> bool {
        use crate::field::Shape;
        let block = Shape::Rectangle {
            min: Point2d::new(7.0, 2.0),
            max: Point2d::new(9.0, 6.0),
        };
        path.waypoints
            .windows(2)
            .any(|w| crate::geometry::segment_crosses_shape(w[0], w[1], &block))
    }

    #[test]
    fn start_on_uncrossed_terrain_can_drive_off() {
        // the robot is standing on the terrain block (mid-crossing, shoved, or
        // the driver parked there). Un-crossed terrain is a hard obstacle, but
        // a drivable surface can't imprison its occupant: the plan must exist,
        // exiting the block.
        let pack = pack_with_terrain_block();
        let plan = find_path(
            &pack,
            Point2d::new(8.0, 4.0), // inside the block
            Point2d::new(1.0, 4.0),
            Alliance::Blue,
            0.1,
            0,
            0, // cross nothing
            &[],
            &[],
        );
        assert!(
            plan.is_some(),
            "a start on drivable terrain must be able to plan off it"
        );

        // a goal on the terrain is symmetric: reached by driving onto it.
        let onto = find_path(
            &pack,
            Point2d::new(1.0, 4.0),
            Point2d::new(8.0, 4.0),
            Alliance::Blue,
            0.1,
            0,
            0,
            &[],
            &[],
        );
        assert!(
            onto.is_some(),
            "a goal on drivable terrain must be reachable"
        );
    }

    #[test]
    fn no_cross_mask_routes_around_terrain() {
        // Default: terrain is a hard obstacle, so the plan detours around it.
        let pack = pack_with_terrain_block();
        let around = find_path(
            &pack,
            Point2d::new(1.0, 4.0),
            Point2d::new(15.0, 4.0),
            Alliance::Blue,
            0.1,
            0,
            0, // cross nothing
            &[],
            &[],
        )
        .unwrap();
        assert!(!crosses_block(&around), "default must route around terrain");
        assert!(
            around.total_distance_m > 14.0,
            "a detour is longer than the 14 m straight line"
        );
    }

    #[test]
    fn cross_mask_routes_straight_through_terrain() {
        // Setting the terrain's cross bit makes it free space: the plan drives
        // straight across (the shortest ~14 m route).
        let pack = pack_with_terrain_block();
        let over = find_path(
            &pack,
            Point2d::new(1.0, 4.0),
            Point2d::new(15.0, 4.0),
            Alliance::Blue,
            0.1,
            0,
            1 << 0, // cross terrain[0] = "block"
            &[],
            &[],
        )
        .unwrap();
        assert!(crosses_block(&over), "cross_mask should drive over terrain");
        assert!(
            (over.total_distance_m - 14.0).abs() < 1e-6,
            "the crossing is the straight 14 m line, no penalty ({})",
            over.total_distance_m
        );
    }

    #[test]
    fn variant_bake_covers_crossing_plans_without_declaration() {
        // bake_field_variants enumerates the pack's terrain-id cross masks;
        // a crossing plan afterwards must be a cache hit (entry count does
        // not grow), so reactive routes need no declaration to be instant.
        let pack = pack_with_terrain_block();
        let cache = PlanGraphCache::new();
        bake_field_variants(&pack, Alliance::Blue, 0.3, 0, None, &cache);
        let baked = cache.entry_count();
        assert!(
            baked >= 2,
            "expected default + crossing variants, got {baked}"
        );
        let crossing = find_path_with_footprint_cached(
            &pack,
            Point2d::new(1.0, 4.0),
            Point2d::new(15.0, 4.0),
            Alliance::Blue,
            0.3,
            0,
            1 << 0, // cross terrain[0], exactly as .cross(id) resolves
            &[],
            &[],
            None,
            &crate::visibility_graph::SweepHeading::Travel,
            Some(&cache),
        );
        assert!(crossing.is_some());
        assert_eq!(
            cache.entry_count(),
            baked,
            "crossing plan missed the variant bake and self-baked a new entry"
        );
    }

    #[test]
    fn alliances_share_baked_entries_unless_extras_differ() {
        // planning_sets ignores alliance, so blue and red bake the same
        // corner subgraph; the key must collapse them onto one ring slot
        // instead of duplicating half the cache. An alliance-tagged custom
        // obstacle re-splits the key, because it changes the graph.
        let pack = pack_with_terrain_block();
        let cache = PlanGraphCache::new();
        bake_field_variants(&pack, Alliance::Blue, 0.3, 0, None, &cache);
        let blue_only = cache.entry_count();
        bake_field_variants(&pack, Alliance::Red, 0.3, 0, None, &cache);
        assert_eq!(
            cache.entry_count(),
            blue_only,
            "red bake duplicated alliance-invariant entries"
        );
        // a red live plan against the blue-baked cache is a hit.
        let red_plan = find_path_with_footprint_cached(
            &pack,
            Point2d::new(1.0, 4.0),
            Point2d::new(15.0, 4.0),
            Alliance::Red,
            0.3,
            0,
            0,
            &[],
            &[],
            None,
            &crate::visibility_graph::SweepHeading::Travel,
            Some(&cache),
        );
        assert!(red_plan.is_some());
        assert_eq!(cache.entry_count(), blue_only, "red plan self-baked");

        // Alliance-specific extras produce different graphs, so they key apart.
        use crate::field::{Obstacle, Shape};
        let red_wall = Obstacle {
            id: "redWall".into(),
            shape: Shape::Rectangle {
                min: Point2d::new(3.0, 3.0),
                max: Point2d::new(4.0, 5.0),
            },
            alliance: Alliance::Red,
            note: None,
        };
        let extras = vec![red_wall];
        bake_field_key(&pack, Alliance::Blue, 0.3, 0, 0, None, &extras, &[], &cache);
        let after_blue_extra = cache.entry_count();
        bake_field_key(&pack, Alliance::Red, 0.3, 0, 0, None, &extras, &[], &cache);
        assert_eq!(
            cache.entry_count(),
            after_blue_extra + 1,
            "a red-tagged extra must key red apart from blue"
        );
    }

    /// The kept turning certificates hold at most 2 MiB, counted by what
    /// each key holds: its words and its custom obstacles, each by capacity.
    /// Keys whose polygons hold 160 KiB each fill the memo after a dozen.
    #[test]
    fn kept_turning_certificates_hold_their_bytes_cap() {
        let cache = PlanGraphCache::new();
        let polygon = |k: usize| crate::field::Obstacle {
            id: format!("o{k}"),
            shape: crate::field::Shape::Polygon {
                vertices: (0..10_000)
                    .map(|i| crate::field::Point2d::new(k as f64, i as f64))
                    .collect(),
            },
            alliance: crate::field::Alliance::Neutral,
            note: None,
        };
        let keys: Vec<PathKey> = (0..40)
            .map(|k| PathKey::of_words(vec![k as u64; 64], &[polygon(k)]))
            .collect();
        // the words and vertices alone, which every count must cover
        let least = 64 * 8 + 10_000 * std::mem::size_of::<crate::field::Point2d>();
        for key in &keys {
            assert!(key.held_bytes() >= least);
            cache.keep_turn_certificate(key.clone(), true);
            let memo = cache.turns.lock().unwrap();
            let held: usize = memo.kept.iter().map(|(key, ..)| key.held_bytes()).sum();
            assert_eq!(memo.bytes, held);
            assert!(held <= TURN_CERTIFICATE_BYTES, "{held} bytes kept");
            assert!(memo.kept.len() * least <= TURN_CERTIFICATE_BYTES);
        }
        assert_eq!(cache.turn_certificate(&keys[39]), Some(true));
        assert_eq!(cache.turn_certificate(&keys[0]), None);
    }

    /// Keys of long runs that differ in one word a sampled hash does not
    /// fold are still told apart, and equal runs still match.
    #[test]
    fn a_sampled_hash_leaves_long_keys_compared_whole() {
        let words: Vec<u64> = (0..5000).collect();
        let key = PathKey::of_words(words.clone(), &[]);
        assert_eq!(sampled_words_hash(&words[..40]), words_hash(&words[..40]));
        let mut differing = 0;
        for at in 0..words.len() {
            let mut other = words.clone();
            other[at] ^= 1;
            let other = PathKey::of_words(other, &[]);
            assert!(key != other, "word {at}");
            differing += usize::from(key.hash != other.hash);
        }
        // the ends and one word in eight of the rest move the hash
        assert_eq!(
            differing,
            2 * SAMPLED_HASH_ENDS + (5000 - 2 * SAMPLED_HASH_ENDS).div_ceil(SAMPLED_HASH_STEP)
        );
        assert!(key == PathKey::of_words(words, &[]));
        let cache = PlanGraphCache::new();
        cache.keep_turn_certificate(key.clone(), true);
        let mut other: Vec<u64> = (0..5000).collect();
        other[17] ^= 1;
        assert_eq!(cache.turn_certificate(&PathKey::of_words(other, &[])), None);
        assert_eq!(cache.turn_certificate(&key), Some(true));
    }

    #[test]
    fn baked_field_plans_are_byte_identical_to_uncached() {
        // the PlanGraphCache must be invisible in outputs: for a spread of
        // endpoints, open field, wall-adjacent, on-terrain (drop-mask path),
        // and with a footprint, the cached plan must equal the uncached plan
        // exactly (bit-level waypoints), first call (miss+harvest) and second
        // call (hit) alike.
        let pack = pack_with_terrain_block();
        let fp = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(-0.44, -0.44),
                Point2d::new(0.44, -0.44),
                Point2d::new(0.44, 0.44),
                Point2d::new(-0.44, 0.44),
            ],
            crate::field::RobotExtension::none(),
        );
        let cache = PlanGraphCache::new();
        let cases = [
            (Point2d::new(1.0, 4.0), Point2d::new(15.0, 4.0)),
            (Point2d::new(0.2, 0.2), Point2d::new(15.5, 7.5)),
            (Point2d::new(8.0, 4.0), Point2d::new(1.0, 1.0)), // start on terrain
            (Point2d::new(1.0, 7.0), Point2d::new(15.0, 1.0)),
        ];
        for footprint in [None, fp.as_ref()] {
            for (s, e) in cases {
                let uncached = find_path_with_footprint(
                    &pack,
                    s,
                    e,
                    Alliance::Blue,
                    0.3,
                    0,
                    0,
                    &[],
                    &[],
                    footprint,
                    &crate::visibility_graph::SweepHeading::Travel,
                );
                for pass in 0..2 {
                    let cached = find_path_with_footprint_cached(
                        &pack,
                        s,
                        e,
                        Alliance::Blue,
                        0.3,
                        0,
                        0,
                        &[],
                        &[],
                        footprint,
                        &crate::visibility_graph::SweepHeading::Travel,
                        Some(&cache),
                    );
                    assert_eq!(
                        uncached,
                        cached,
                        "cached plan diverged (footprint={} pass={pass} s={s:?} e={e:?})",
                        footprint.is_some()
                    );
                }
            }
        }
    }

    /// a robot squared to the field starts at one of the four cardinal
    /// headings; its first plan at any of them, in either sign convention,
    /// is served by the boot bake and adds no entry.
    #[test]
    fn boot_bake_serves_a_first_plan_at_every_cardinal_held_heading() {
        use crate::visibility_graph::SweepHeading;
        use std::f64::consts::{FRAC_PI_2, PI};
        let pack = tiny_pack_with_one_obstacle();
        let fp = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(-0.45, -0.25),
                Point2d::new(0.45, -0.25),
                Point2d::new(0.45, 0.25),
                Point2d::new(-0.45, 0.25),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        let cache = PlanGraphCache::new();
        bake_field_key(
            &pack,
            Alliance::Blue,
            fp.circumradius_m(),
            0,
            0,
            Some(&fp),
            &[],
            &[],
            &cache,
        );
        let baked = cache.entry_count();
        assert_eq!(baked, BOOT_BAKE_SWEEPS.len());
        for heading in [0.0, FRAC_PI_2, PI, -FRAC_PI_2, -PI, 3.0 * FRAC_PI_2] {
            let plan = find_path_with_footprint_cached(
                &pack,
                Point2d::new(2.0, 3.6),
                Point2d::new(8.0, 3.6),
                Alliance::Blue,
                fp.circumradius_m(),
                0,
                0,
                &[],
                &[],
                Some(&fp),
                &SweepHeading::Hold(heading),
                Some(&cache),
            );
            assert!(plan.is_some(), "heading {heading}");
            assert_eq!(
                cache.entry_count(),
                baked,
                "a first plan held at {heading} rad must hit the boot bake, not add an entry"
            );
        }
    }

    /// a held heading of -pi is the heading pi: a leg authored at -pi (the
    /// alliance mirror of 0 wraps to either sign) hits the boot bake at pi.
    #[test]
    fn baked_entries_treat_headings_modulo_two_pi() {
        use crate::visibility_graph::SweepHeading;
        use std::f64::consts::PI;
        let pack = tiny_pack_with_one_obstacle();
        let fp = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(-0.45, -0.25),
                Point2d::new(0.45, -0.25),
                Point2d::new(0.45, 0.25),
                Point2d::new(-0.45, 0.25),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        let cache = PlanGraphCache::new();
        bake_field_key(
            &pack,
            Alliance::Blue,
            fp.circumradius_m(),
            0,
            0,
            Some(&fp),
            &[],
            &[],
            &cache,
        );
        let baked = cache.entry_count();
        let plan = find_path_with_footprint_cached(
            &pack,
            Point2d::new(2.0, 3.6),
            Point2d::new(8.0, 3.6),
            Alliance::Blue,
            fp.circumradius_m(),
            0,
            0,
            &[],
            &[],
            Some(&fp),
            &SweepHeading::Hold(-PI),
            Some(&cache),
        );
        assert!(plan.is_some());
        assert_eq!(
            cache.entry_count(),
            baked,
            "a leg held at -pi must be served by the bake at pi, not add an entry"
        );
    }

    /// the sweep heading is part of what shapes the corner subgraph, so it is
    /// part of the cache key: two legs over the same field with the same
    /// footprint at different held headings get different plans, and each
    /// cached plan equals its own uncached plan rather than the other's.
    #[test]
    fn baked_entries_are_keyed_by_sweep_heading() {
        use crate::visibility_graph::SweepHeading;
        let pack = tiny_pack_with_one_obstacle(); // wall at [4,6] x [4,6]
        let fp = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(-0.45, -0.25),
                Point2d::new(0.45, -0.25),
                Point2d::new(0.45, 0.25),
                Point2d::new(-0.45, 0.25),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        // y = 3.6: the 0.25 m half-width held at heading 0 clears the wall's
        // south face at y = 4; the 0.45 m half-length held at pi/2 does not.
        let (s, e) = (Point2d::new(2.0, 3.6), Point2d::new(8.0, 3.6));
        let cache = PlanGraphCache::new();
        let plan = |sweep: &SweepHeading, cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                &pack,
                s,
                e,
                Alliance::Blue,
                fp.circumradius_m(),
                0,
                0,
                &[],
                &[],
                Some(&fp),
                sweep,
                cache,
            )
            .expect("a route exists")
        };
        let sweeps = [
            SweepHeading::Hold(0.0),
            SweepHeading::Hold(std::f64::consts::FRAC_PI_2),
        ];
        // both headings require corners across the wall's centerline, so
        // these routes populate both keys before the south-face checks.
        for sw in &sweeps {
            let detour = find_path_with_footprint_cached(
                &pack,
                Point2d::new(2.0, 5.0),
                Point2d::new(8.0, 5.0),
                Alliance::Blue,
                fp.circumradius_m(),
                0,
                0,
                &[],
                &[],
                Some(&fp),
                sw,
                Some(&cache),
            )
            .expect("the wall has a detour");
            assert!(detour.waypoints.len() > 2);
        }
        let uncached: Vec<_> = sweeps.iter().map(|sw| plan(sw, None)).collect();
        assert_eq!(uncached[0].waypoints, vec![s, e]);
        assert!(
            uncached[1].waypoints.len() > 2,
            "{:?}",
            uncached[1].waypoints
        );
        for pass in 0..2 {
            for (sw, expect) in sweeps.iter().zip(uncached.iter()) {
                assert_eq!(&plan(sw, Some(&cache)), expect, "{sw:?} pass {pass}");
            }
        }
        assert_eq!(cache.entry_count(), 2);
    }

    /// the exact closest approach of the segment `a`-`b` to `shape` (0 once
    /// it enters): at one of the shape's vertices, one of the segment's own
    /// ends, or a circle's center.
    fn segment_clearance(a: Point2d, b: Point2d, shape: &crate::field::Shape) -> f64 {
        use crate::field::Shape;
        use crate::geometry::{distance_point_to_segment, segments_intersect};
        let ring = match shape {
            Shape::Circle { center, radius_m } => {
                return (distance_point_to_segment(*center, a, b) - radius_m).max(0.0);
            }
            Shape::Rectangle { min, max } => vec![
                *min,
                Point2d::new(max.x_m, min.y_m),
                *max,
                Point2d::new(min.x_m, max.y_m),
            ],
            Shape::Polygon { vertices } => vertices.clone(),
        };
        let n = ring.len();
        if (0..n).any(|i| segments_intersect(a, b, ring[i], ring[(i + 1) % n])) {
            return 0.0;
        }
        let ends = crate::visibility_graph::point_shape_distance(a, shape)
            .min(crate::visibility_graph::point_shape_distance(b, shape));
        ring.iter()
            .map(|&v| distance_point_to_segment(v, a, b))
            .fold(ends, f64::min)
    }

    /// a square footprint of half-width `half_m`
    fn square_footprint(half_m: f64) -> crate::field::RobotFootprint {
        crate::field::RobotFootprint::new(
            vec![
                Point2d::new(-half_m, -half_m),
                Point2d::new(half_m, -half_m),
                Point2d::new(half_m, half_m),
                Point2d::new(-half_m, half_m),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap()
    }

    /// one cache planning over two packs keeps each pack's bake apart. The
    /// first pack's bar at y 3.9-4.1 bakes corner nodes left and right of
    /// the second pack's wall, joined by an edge along the bar; served to
    /// the second pack, that edge would carry its route through the wall.
    /// The second pack's route equals its uncached route, and the cache
    /// holds an entry per pack.
    #[test]
    fn a_cache_shared_by_two_packs_keeps_their_bakes_apart() {
        use crate::visibility_graph::SweepHeading;
        let rectangle = |min: [f64; 2], max: [f64; 2]| {
            synthetic_pack(&format!(
                "[[obstacles]]\nid = \"block\"\nshape = \"rectangle\"\n\
                 minM = {min:?}\nmaxM = {max:?}\n"
            ))
        };
        let bar = rectangle([6.0, 3.9], [9.0, 4.1]);
        let wall = rectangle([7.0, 0.0], [8.0, 6.5]);
        assert_ne!(bar.source_id(), wall.source_id());
        let (start, goal) = (Point2d::new(1.0, 4.0), Point2d::new(14.0, 4.0));
        let plan = |pack: &crate::field::GamePack, cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                pack,
                start,
                goal,
                Alliance::Blue,
                0.4,
                0,
                0,
                &[],
                &[],
                None,
                &SweepHeading::Travel,
                cache,
            )
            .expect("a route around the block")
            .waypoints
        };
        let cache = PlanGraphCache::new();
        assert_eq!(plan(&bar, Some(&cache)), plan(&bar, None));
        assert_eq!(cache.entry_count(), 1, "the bar's plan bakes");
        let uncached = plan(&wall, None);
        assert!(
            uncached.iter().any(|point| point.y_m > 6.5),
            "the wall's route passes over its top: {uncached:?}"
        );
        assert_eq!(plan(&wall, Some(&cache)), uncached);
        assert_eq!(cache.entry_count(), 2, "each pack has its own entry");
        let reparsed = rectangle([7.0, 0.0], [8.0, 6.5]);
        assert_eq!(reparsed.source_id(), wall.source_id());
        assert_eq!(plan(&reparsed, Some(&cache)), uncached);
        assert_eq!(
            cache.entry_count(),
            2,
            "a pack parsed from the same text shares its entry"
        );
    }

    /// the shipped 2026 pack
    /// a start or goal deep inside a physical obstacle finds no route, and a
    /// plan over a key its cache holds says so before any search: the plan
    /// that searches finds none either, on the shipped pack's rectangles, a
    /// traced U of 160 points and a pack of polygons and circles, for a point
    /// robot and a held, turning and travel-facing square, the other end
    /// clear, parked or inside too
    /// a build that settles whether any route clears answers as the edges
    /// that clear do: where it says one does, the search for the shortest
    /// reaches the goal. The goal's side grows across the edges into its
    /// nodes, and an edge a failed sweep drops is gone from those as from
    /// the graph. Held squares on the Field pack, starts by the trench.
    /// a retry stage that judges first only the pairs a route a little
    /// longer than the straight way can take routes as the stage that
    /// judges every pair, bit for bit: within that bound, within one
    /// widened to the length of a longer route it found, and judging every
    /// pair after finding none. Seeded shipped-pack routes for held and
    /// turning squares and for a point robot, some ends parked against an
    /// obstacle; each of the three ends occurs.
    #[test]
    fn a_bounded_retry_stage_routes_as_one_that_judges_every_pair() {
        let pack = shipped_pack();
        let mut seed = 0x1234_5678_9abc_def1_u64;
        let mut random = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1_u64 << 53) as f64
        };
        BOUND_ENDS.with(|ends| ends.set([0; 3]));
        for case in 0..480 {
            let start = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
            let end = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
            let heading = (2.0 * random() - 1.0) * std::f64::consts::PI;
            let half = 0.2 + 0.3 * random();
            let square = square_footprint(half);
            let (radius, footprint, sweep) = match case % 3 {
                0 => (
                    square.circumradius_m(),
                    Some(&square),
                    crate::visibility_graph::SweepHeading::Hold(heading),
                ),
                1 => (
                    square.circumradius_m(),
                    Some(&square),
                    crate::visibility_graph::SweepHeading::Rotating {
                        start_rad: heading,
                        targets_rad: vec![heading + 2.0],
                    },
                ),
                _ => (half, None, crate::visibility_graph::SweepHeading::Travel),
            };
            let route = |bounded: bool| {
                BOUND_FIRST.with(|on| on.set(bounded));
                let route = find_path_with_footprint(
                    &pack,
                    start,
                    end,
                    crate::field::Alliance::Blue,
                    radius,
                    0,
                    0,
                    &[],
                    &[],
                    footprint,
                    &sweep,
                );
                BOUND_FIRST.with(|on| on.set(true));
                route.map(|route| {
                    (route.waypoints.iter())
                        .flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
                        .chain([route.total_distance_m.to_bits()])
                        .collect::<Vec<_>>()
                })
            };
            assert_eq!(route(true), route(false), "case {case}");
        }
        let ends = BOUND_ENDS.with(std::cell::Cell::get);
        assert!(
            ends.iter().all(|&n| n > 0),
            "within, widened, every pair: {ends:?}"
        );
    }

    #[test]
    fn a_route_settled_as_clearing_is_found() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/planning/fields/rebuilt2026Field.toml"
        ))
        .expect("field pack");
        let pack = parse_game_pack(&text).expect("field pack parses");
        let square = square_footprint(0.44);
        let reach = 0.44 * std::f64::consts::SQRT_2;
        use crate::field::Alliance::{Blue, Red};
        let cases = [
            (
                (3.9568659425709845, 2.373596344074982),
                (5.640461751713412, 5.1349949147463745),
                Blue,
                2.2237175079697145,
            ),
            (
                (4.065629962012855, 2.3259471568760492),
                (12.812586031365381, 3.373628320439874),
                Red,
                0.827426880503797,
            ),
            (
                (4.085353635639022, 2.344897156443155),
                (12.812586031365381, 3.373628320439874),
                Red,
                0.827426880503797,
            ),
            (
                (4.085353635639022, 2.344897156443155),
                (6.680177590857754, 4.4464299789287764),
                Red,
                0.827426880503797,
            ),
            (
                (5.742243499403355, 1.8282129334584818),
                (3.2858985176476483, 7.460362136175287),
                Blue,
                0.7337596792677639,
            ),
        ];
        crate::visibility_graph::CONNECTS.with(|c| c.set((0, 0)));
        for ((sx, sy), (gx, gy), alliance, heading) in cases {
            let cache = PlanGraphCache::new();
            find_path_with_footprint_cached(
                &pack,
                Point2d::new(sx, sy),
                Point2d::new(gx, gy),
                alliance,
                reach,
                0,
                0,
                &[],
                &[],
                Some(&square),
                &crate::visibility_graph::SweepHeading::Hold(heading),
                Some(&cache),
            );
        }
        let (asked, unreached) = crate::visibility_graph::CONNECTS.with(std::cell::Cell::get);
        assert!(asked > 0, "no settle asked whether a route clears");
        assert_eq!(unreached, 0, "of {asked} settles");
    }

    #[test]
    fn an_end_deep_inside_an_obstacle_finds_no_route_without_a_search() {
        struct Lcg(u64);
        impl Lcg {
            fn next(&mut self) -> f64 {
                self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
                (self.0 >> 11) as f64 / (1u64 << 53) as f64
            }
        }
        let traced: Vec<String> = {
            let corners = [
                (3.0, 2.0),
                (5.2, 2.0),
                (5.2, 4.5),
                (4.7, 4.5),
                (4.7, 2.5),
                (3.5, 2.5),
                (3.5, 4.5),
                (3.0, 4.5),
            ];
            let mut rng = Lcg(7);
            (0..corners.len())
                .flat_map(|i| {
                    let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
                    (0..20)
                        .map(|j| {
                            let t = j as f64 / 20.0;
                            let off = if j == 0 {
                                0.0
                            } else {
                                (rng.next() - 0.5) * 2e-4
                            };
                            format!(
                                "[{:?}, {:?}]",
                                a.0 + (b.0 - a.0) * t + off,
                                a.1 + (b.1 - a.1) * t - off
                            )
                        })
                        .collect::<Vec<_>>()
                })
                .collect()
        };
        let pack = |obstacles: &str| {
            parse_game_pack(&format!(
                "[meta]\nname = \"Inside\"\nyear = 2026\nversion = 1\n\n[field]\n\
                 lengthM = 12.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\
                 {obstacles}"
            ))
            .expect("pack parses")
        };
        let packs = [
            shipped_pack(),
            pack(&format!(
                "\n[[obstacles]]\nid = \"traced\"\nshape = \"polygon\"\nverticesM = [{}]\n",
                traced.join(", ")
            )),
            pack(
                "\n[[obstacles]]\nid = \"hex\"\nshape = \"polygon\"\n\
                 verticesM = [[6.0, 3.0], [7.0, 3.0], [7.5, 4.0], [7.0, 5.0], [6.0, 5.0], [5.5, 4.0]]\n\
                 \n[[obstacles]]\nid = \"post\"\nshape = \"circle\"\ncenterM = [3.0, 5.5]\n\
                 radiusM = 0.5\n\n[[obstacles]]\nid = \"ell\"\nshape = \"polygon\"\n\
                 verticesM = [[8.5, 1.5], [10.0, 1.5], [10.0, 2.0], [9.0, 2.0], [9.0, 3.5], [8.5, 3.5]]\n",
            ),
        ];
        let square = square_footprint(0.44);
        let reach = 0.44 * std::f64::consts::SQRT_2;
        use crate::visibility_graph::SweepHeading;
        let modes: [(Option<&crate::field::RobotFootprint>, f64, SweepHeading); 4] = [
            (None, 0.622, SweepHeading::Hold(0.0)),
            (Some(&square), reach, SweepHeading::Hold(0.4)),
            (
                Some(&square),
                reach,
                SweepHeading::Rotating {
                    start_rad: -1.0,
                    targets_rad: vec![1.9],
                },
            ),
            (Some(&square), reach, SweepHeading::Travel),
        ];
        let mut rng = Lcg(0x1d5e_a11e);
        let mut refused = 0;
        let cases = 12;
        for pack in &packs {
            let (lo, hi) = pack.coordinate_bounds();
            let shapes: Vec<&crate::field::Shape> =
                pack.obstacles.iter().map(|o| &o.shape).collect();
            // anywhere deep inside, or within a few millimetres of that
            // depth: a side's point moved in along its normal
            let inside = |rng: &mut Lcg| loop {
                let p = if rng.next() < 0.5 {
                    Point2d::new(
                        lo.x_m + rng.next() * (hi.x_m - lo.x_m),
                        lo.y_m + rng.next() * (hi.y_m - lo.y_m),
                    )
                } else {
                    let ring = match shapes[(rng.next() * shapes.len() as f64) as usize] {
                        crate::field::Shape::Polygon { vertices } => vertices.clone(),
                        crate::field::Shape::Rectangle { min, max } => vec![
                            *min,
                            Point2d::new(max.x_m, min.y_m),
                            *max,
                            Point2d::new(min.x_m, max.y_m),
                        ],
                        crate::field::Shape::Circle { center, radius_m } => vec![
                            Point2d::new(center.x_m + radius_m, center.y_m),
                            Point2d::new(center.x_m, center.y_m + radius_m),
                            Point2d::new(center.x_m - radius_m, center.y_m),
                        ],
                    };
                    let i = (rng.next() * ring.len() as f64) as usize;
                    let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                    let t = rng.next();
                    let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
                    let length = (dx * dx + dy * dy).sqrt();
                    let depth = (1.0 + 2.0 * rng.next()) * DEEP_INSIDE_M;
                    let side = if rng.next() < 0.5 { 1.0 } else { -1.0 };
                    Point2d::new(
                        a.x_m + t * dx - side * dy / length * depth,
                        a.y_m + t * dy + side * dx / length * depth,
                    )
                };
                if shapes.iter().any(|shape| deep_inside(p, shape)) {
                    return p;
                }
            };
            for (footprint, radius, sweep) in &modes {
                let cache = PlanGraphCache::new();
                for case in 0..cases {
                    let deep = inside(&mut rng);
                    let other = if case % 3 == 0 {
                        inside(&mut rng)
                    } else {
                        Point2d::new(
                            lo.x_m + 0.5 + rng.next() * (hi.x_m - lo.x_m - 1.0),
                            lo.y_m + 0.5 + rng.next() * (hi.y_m - lo.y_m - 1.0),
                        )
                    };
                    let (start, goal) = if case % 2 == 0 {
                        (deep, other)
                    } else {
                        (other, deep)
                    };
                    let plan = |cache: &PlanGraphCache| {
                        find_path_with_footprint_cached(
                            pack,
                            start,
                            goal,
                            crate::field::Alliance::Blue,
                            *radius,
                            0,
                            0,
                            &[],
                            &[],
                            *footprint,
                            sweep,
                            Some(cache),
                        )
                    };
                    SEARCH_INSIDE.with(|s| s.set(true));
                    let searched = plan(&PlanGraphCache::new());
                    SEARCH_INSIDE.with(|s| s.set(false));
                    assert!(
                        searched.is_none(),
                        "{start:?} -> {goal:?} with {sweep:?} found {searched:?}"
                    );
                    // the second plan over the cache reads the key the first baked
                    assert!(plan(&cache).is_none());
                    assert!(plan(&cache).is_none());
                    refused += 1;
                }
            }
        }
        assert_eq!(refused, 3 * 4 * cases);
    }

    fn shipped_pack() -> crate::field::GamePack {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/fields/rebuilt-2026.toml"
        ))
        .expect("shipped pack");
        parse_game_pack(&text).expect("shipped pack parses")
    }

    /// a deferring cache's first plan of a key sweeps only the corner pairs
    /// its route could take, and its route is the one a cache that bakes
    /// the key on that plan returns, to the bit: on the shipped pack for a
    /// held, turned, rotating and travel-facing square and in point mode,
    /// each plan on a fresh cache so that every one is a first plan.
    #[test]
    fn a_deferring_cache_routes_as_a_baking_one() {
        use crate::visibility_graph::SweepHeading;
        let pack = shipped_pack();
        let (lo, hi) = pack.coordinate_bounds();
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let models: Vec<(f64, Option<&crate::field::RobotFootprint>, SweepHeading)> = vec![
            (0.51, None, SweepHeading::Travel),
            (radius, Some(&square), SweepHeading::Hold(0.0)),
            (radius, Some(&square), SweepHeading::Hold(0.7)),
            (
                radius,
                Some(&square),
                SweepHeading::Rotating {
                    start_rad: 0.3,
                    targets_rad: vec![2.5],
                },
            ),
            (radius, Some(&square), SweepHeading::Travel),
        ];
        let mut seed = 0x9e37_79b9_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut graph_routes = 0;
        for (radius, footprint, sweep) in &models {
            for _ in 0..40 {
                let mut point = || {
                    Point2d::new(
                        lo.x_m + next() * (hi.x_m - lo.x_m),
                        lo.y_m + next() * (hi.y_m - lo.y_m),
                    )
                };
                let (start, goal) = (point(), point());
                let plan = |cache: &PlanGraphCache| {
                    find_path_with_footprint_cached(
                        &pack,
                        start,
                        goal,
                        Alliance::Blue,
                        *radius,
                        pack.default_avoid_mask(),
                        0,
                        &[],
                        &[],
                        *footprint,
                        sweep,
                        Some(cache),
                    )
                };
                let baked = plan(&PlanGraphCache::new());
                assert_eq!(
                    plan(&PlanGraphCache::deferring()),
                    baked,
                    "{start:?} -> {goal:?}, {sweep:?}"
                );
                graph_routes += usize::from(baked.is_some_and(|r| r.waypoints.len() > 2));
            }
        }
        assert!(graph_routes > 60, "{graph_routes} routes round an obstacle");
    }

    /// where ways round obstacles tie to the bit, the plan's search takes one
    /// by the order it settles nodes in, over every edge that clears; a
    /// deferring cache's first plan sweeps every pair a way that long could
    /// take and takes the same one. Rectangles on a quarter-metre grid,
    /// mirrored about the line y = 4 the ends stand on: in point mode, and
    /// for a square held at 0 and 90 degrees and facing its travel. Without
    /// that sweep a plan takes the other way round each.
    #[test]
    fn a_deferring_cache_takes_the_baked_way_round_a_tie() {
        use crate::visibility_graph::SweepHeading;
        let square = square_footprint(0.25);
        let held = |heading: f64| {
            (
                square.circumradius_m(),
                Some(&square),
                SweepHeading::Hold(heading),
            )
        };
        let cases: [(_, f64, f64, &[[f64; 4]]); 4] = [
            (
                (0.5, None, SweepHeading::Travel),
                0.5,
                15.0,
                &[
                    [2.75, 4.25, 3.75, 5.0],
                    [2.75, 3.0, 3.75, 3.75],
                    [9.5, 3.5, 11.0, 3.75],
                    [9.5, 4.25, 11.0, 4.5],
                    [11.0, 6.0, 12.0, 7.5],
                    [11.0, 0.5, 12.0, 2.0],
                ],
            ),
            (
                held(0.0),
                0.75,
                15.5,
                &[
                    [3.25, 3.5, 4.25, 5.0],
                    [3.25, 3.0, 4.25, 4.5],
                    [7.75, 2.25, 8.0, 3.75],
                    [7.75, 4.25, 8.0, 5.75],
                ],
            ),
            (
                held(std::f64::consts::FRAC_PI_2),
                0.75,
                14.75,
                &[
                    [9.75, 3.5, 11.75, 4.5],
                    [2.5, 3.75, 3.5, 5.25],
                    [2.5, 2.75, 3.5, 4.25],
                ],
            ),
            (
                (square.circumradius_m(), Some(&square), SweepHeading::Travel),
                1.5,
                14.75,
                &[
                    [5.0, 2.5, 7.0, 3.5],
                    [5.0, 4.5, 7.0, 5.5],
                    [6.25, 4.0, 6.75, 5.75],
                    [6.25, 2.25, 6.75, 4.0],
                    [10.0, 5.0, 11.25, 5.75],
                    [10.0, 2.25, 11.25, 3.0],
                    [9.75, 1.25, 10.75, 1.75],
                    [9.75, 6.25, 10.75, 6.75],
                ],
            ),
        ];
        for ((radius, footprint, sweep), from, to, rects) in cases {
            let pack = synthetic_pack(
                &rects
                    .iter()
                    .enumerate()
                    .map(|(k, [x0, y0, x1, y1])| {
                        format!(
                            "[[obstacles]]\nid = \"b{k}\"\nshape = \"rectangle\"\n\
                             minM = [{x0:?}, {y0:?}]\nmaxM = [{x1:?}, {y1:?}]\n\n"
                        )
                    })
                    .collect::<String>(),
            );
            let plan = |cache: Option<&PlanGraphCache>| {
                find_path_with_footprint_cached(
                    &pack,
                    Point2d::new(from, 4.0),
                    Point2d::new(to, 4.0),
                    Alliance::Blue,
                    radius,
                    0,
                    0,
                    &[],
                    &[],
                    footprint,
                    &sweep,
                    cache,
                )
            };
            let baked = plan(Some(&PlanGraphCache::new()));
            assert!(
                baked.as_ref().is_some_and(|r| r.waypoints.len() > 2),
                "{sweep:?}"
            );
            assert_eq!(plan(None), baked, "{sweep:?}");
            assert_eq!(plan(Some(&PlanGraphCache::deferring())), baked, "{sweep:?}");
        }
    }

    /// a deferring cache's entry that its first plan left unbaked serves a
    /// later plan of a key it matches only within the heading tolerance as
    /// a baking cache does: over the corners baked at the first plan's
    /// heading. A routed preview planned this leg at a keyframe's heading,
    /// then at the trajectory's final heading, an ulp away; the uncached plan
    /// at the second heading parts from the cached one there.
    #[test]
    fn a_deferring_cache_serves_a_heading_within_the_tolerance_the_first_plans_corners() {
        use crate::visibility_graph::SweepHeading;
        let pack = shipped_pack();
        let square = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(0.41275, 0.41275),
                Point2d::new(-0.41275, 0.41275),
                Point2d::new(-0.41275, -0.41275),
                Point2d::new(0.41275, -0.41275),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        let radius = square.circumradius_m().max(0.5837166478694951);
        let turn = |start_rad: f64| SweepHeading::Rotating {
            start_rad,
            targets_rad: vec![2.327107482212048],
        };
        let (first, second) = (turn(-2.8150822224201915), turn(-2.815082222420192));
        assert_eq!(first, second, "one key within the tolerance");
        let plan = |sweep: &SweepHeading, cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                &pack,
                Point2d::new(10.425711300716342, 3.733156760555084),
                Point2d::new(11.701860434902049, 0.6342626036725694),
                Alliance::Blue,
                radius,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                sweep,
                cache,
            )
        };
        let (baking, deferring) = (PlanGraphCache::new(), PlanGraphCache::deferring());
        assert_eq!(plan(&first, Some(&deferring)), plan(&first, Some(&baking)));
        let baked = plan(&second, Some(&baking));
        assert_ne!(
            baked,
            plan(&second, None),
            "the first plan's corners route the second plan apart from its own"
        );
        assert_eq!(plan(&second, Some(&deferring)), baked);
    }

    /// a look-ahead plan made again on the urgent worker reads the cache as
    /// its background run read it. The background run plans at a heading
    /// whose key has no entry, and builds its own corners; then its entry is
    /// evicted and a plan at a heading an ulp away enters the key again with
    /// its corners, which route a plan at the first heading apart
    /// ([`a_deferring_cache_serves_a_heading_within_the_tolerance_the_first_plans_corners`]).
    /// The run made again from the same inputs lands the background run's
    /// route to the bit, where a fresh plan reads the new corners.
    #[test]
    fn a_plan_made_again_reads_the_cache_its_first_run_read() {
        use crate::visibility_graph::SweepHeading;
        use crate::worker_pool::{Landed, Lane};
        // its first run waits on its worker on purpose
        crate::worker_pool::isolate();
        let pack = std::sync::Arc::new(shipped_pack());
        let square = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(0.41275, 0.41275),
                Point2d::new(-0.41275, 0.41275),
                Point2d::new(-0.41275, -0.41275),
                Point2d::new(0.41275, -0.41275),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        let radius = square.circumradius_m().max(0.5837166478694951);
        let turn = |start_rad: f64| SweepHeading::Rotating {
            start_rad,
            targets_rad: vec![2.327107482212048],
        };
        let plan = {
            let pack = std::sync::Arc::clone(&pack);
            move |start_rad: f64, cache: Option<&PlanGraphCache>| {
                find_path_with_footprint_cached(
                    &pack,
                    Point2d::new(10.425711300716342, 3.733156760555084),
                    Point2d::new(11.701860434902049, 0.6342626036725694),
                    Alliance::Blue,
                    radius,
                    pack.default_avoid_mask(),
                    0,
                    &[],
                    &[],
                    Some(&square),
                    &turn(start_rad),
                    cache,
                )
            }
        };
        let (job_heading, other_heading) = (-2.815082222420192, -2.8150822224201915);
        let cache = std::sync::Arc::new(PlanGraphCache::new());
        let (first_run, first_route) = std::sync::mpsc::channel();
        let ticket = {
            let (plan, cache) = (plan.clone(), std::sync::Arc::clone(&cache));
            crate::worker_pool::submit_again(Lane::Ahead, move |_| {
                let route = plan(job_heading, Some(&cache));
                if std::thread::current().name() == Some("tempo-planner") {
                    // the background run waits here until the urgent
                    // worker takes the job over
                    let _ = first_run.send(route.clone());
                    loop {
                        crate::worker_pool::stop_if_cancelled();
                        std::thread::sleep(std::time::Duration::from_millis(1));
                    }
                }
                route
            })
            .expect("the pool takes the plan")
        };
        let first = first_route
            .recv_timeout(std::time::Duration::from_secs(60))
            .expect("the background run plans");
        assert_eq!(first, plan(job_heading, None), "it read no entry");
        cache.evict_all();
        let _ = plan(other_heading, Some(&cache));
        assert_ne!(
            plan(job_heading, Some(&cache)),
            first,
            "the new entry routes a fresh plan apart"
        );
        ticket.urgent();
        match ticket.wait(std::time::Duration::from_secs(60)) {
            Some(Landed::Done(route)) => assert_eq!(route, first, "made again"),
            other => panic!("the plan did not land: {other:?}"),
        }
    }

    /// a look-ahead plan made again reads the retry corners of the cache
    /// entry its background run read as that run read them. A held square
    /// turned 45 degrees and parked in the pocket beside the blue depot
    /// reaches its last retry, whose outline corners turn with the heading
    /// (the visibility graph's
    /// `a_turned_square_in_the_pocket_passes_the_depot_by_an_outline_corner`).
    /// The background run is its key's first plan and makes its retry
    /// corners for itself; the bake it asks for is refused, so the entry's
    /// retry slots stay empty. Then a plan 5e-10 rad away, which shares the
    /// entry, bakes the slots at its own heading. A fresh plan at the first
    /// heading takes none of those corners and routes as the background run
    /// did, and the run made again lands that route to the bit.
    #[test]
    fn a_plan_made_again_reads_the_retry_corners_its_first_run_read() {
        use crate::visibility_graph::SweepHeading;
        use crate::worker_pool::{Landed, Lane};
        // its first run waits on its worker on purpose
        crate::worker_pool::isolate();
        let pack = std::sync::Arc::new(shipped_pack());
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let (start, goal) = (
            Point2d::new(0.3828942091025544, 4.635347955482562),
            Point2d::new(4.123427538614157, 7.9456455101471635),
        );
        let job_heading = std::f64::consts::FRAC_PI_4;
        let other_heading = job_heading + 5e-10;
        assert_eq!(
            SweepHeading::Hold(job_heading),
            SweepHeading::Hold(other_heading),
            "one key"
        );
        let plan = {
            let pack = std::sync::Arc::clone(&pack);
            let square = square.clone();
            move |heading: f64, cache: Option<&PlanGraphCache>| {
                find_path_with_footprint_cached(
                    &pack,
                    start,
                    goal,
                    Alliance::Red,
                    radius,
                    pack.default_avoid_mask(),
                    0,
                    &[],
                    &[],
                    Some(&square),
                    &SweepHeading::Hold(heading),
                    cache,
                )
            }
        };
        let cache = std::sync::Arc::new(PlanGraphCache::new());
        let (first_run, first_route) = std::sync::mpsc::channel();
        let ticket = {
            let (plan, cache) = (plan.clone(), std::sync::Arc::clone(&cache));
            crate::worker_pool::submit_again(Lane::Ahead, move |_| {
                crate::worker_pool::REFUSE.with(|refuse| refuse.set(true));
                let route = plan(job_heading, Some(&cache));
                crate::worker_pool::REFUSE.with(|refuse| refuse.set(false));
                if std::thread::current().name() == Some("tempo-planner") {
                    // the background run waits here until the urgent
                    // worker takes the job over
                    let _ = first_run.send(route.clone());
                    loop {
                        crate::worker_pool::stop_if_cancelled();
                        std::thread::sleep(std::time::Duration::from_millis(1));
                    }
                }
                route
            })
            .expect("the pool takes the plan")
        };
        let first = first_route
            .recv_timeout(std::time::Duration::from_secs(60))
            .expect("the background run plans");
        assert!(first.is_some(), "a route past the depot's corner");
        assert_eq!(first, plan(job_heading, None), "it made its own corners");
        let entry = {
            let entries = cache.entries.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(entries.entries.len(), 1, "the key's one entry");
            std::sync::Arc::clone(entries.entries[0].graph.as_ref().expect("baked"))
        };
        assert!(entry.outline.get().is_none(), "no retry slot baked yet");
        entry.retry_bakes.unclaim();
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        let _ = plan(other_heading, Some(&cache));
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
        assert!(entry.outline.get().is_some(), "baked at the other heading");
        // a plan at the job's heading over the entry now, past the kept
        // route, makes its own retry corners
        let fresh = find_path_with_footprint_impl::<true>(
            &pack,
            start,
            goal,
            Alliance::Red,
            radius,
            pack.default_avoid_mask(),
            0,
            &[],
            &[],
            Some(&square),
            &SweepHeading::Hold(job_heading),
            Some(&cache),
            &mut None,
        );
        assert_eq!(fresh, first, "the other heading's slots move no route");
        ticket.urgent();
        match ticket.wait(std::time::Duration::from_secs(60)) {
            Some(Landed::Done(route)) => assert_eq!(route, first, "made again"),
            other => panic!("the plan did not land: {other:?}"),
        }
    }

    /// a plan's reads of the cache stand while a plan with its inputs made
    /// now would read the same, and stop standing once its entry is evicted
    /// and a plan an ulp away enters the key again, whose corners route a
    /// fresh plan at the first heading apart
    /// ([`a_plan_made_again_reads_the_cache_its_first_run_read`])
    #[test]
    fn a_plan_s_reads_stop_standing_once_its_entry_is_entered_again() {
        use crate::visibility_graph::SweepHeading;
        let pack = std::sync::Arc::new(shipped_pack());
        let square = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(0.41275, 0.41275),
                Point2d::new(-0.41275, 0.41275),
                Point2d::new(-0.41275, -0.41275),
                Point2d::new(0.41275, -0.41275),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        let radius = square.circumradius_m().max(0.5837166478694951);
        let turn = |start_rad: f64| SweepHeading::Rotating {
            start_rad,
            targets_rad: vec![2.327107482212048],
        };
        let plan = |start_rad: f64, cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                &pack,
                Point2d::new(10.425711300716342, 3.733156760555084),
                Point2d::new(11.701860434902049, 0.6342626036725694),
                Alliance::Blue,
                radius,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                &turn(start_rad),
                cache,
            )
        };
        let (job_heading, other_heading) = (-2.815082222420192, -2.8150822224201915);
        let cache = PlanGraphCache::new();
        let (route, reads) = record_reads(|| plan(job_heading, Some(&cache)));
        assert_eq!(route, plan(job_heading, None), "it read no entry");
        assert!(cache.reads_stand(&reads) == Ok(true), "nothing moved");
        assert_eq!(
            plan(job_heading, Some(&cache)),
            route,
            "a plan now reads the same"
        );
        cache.evict_all();
        let _ = plan(other_heading, Some(&cache));
        assert!(
            cache.reads_stand(&reads) == Ok(false),
            "the key's entry is another plan's"
        );
        assert_ne!(
            plan(job_heading, Some(&cache)),
            route,
            "the new entry routes a fresh plan apart"
        );
    }

    /// a plan served a kept route holds the entry that route was planned over,
    /// and its reads stop standing once that entry is evicted and a plan an
    /// ulp away enters the key again, where a plan made now plans in full over
    /// the new corners and routes apart
    #[test]
    fn a_kept_route_s_reads_stop_standing_once_its_entry_is_entered_again() {
        use crate::visibility_graph::SweepHeading;
        let pack = std::sync::Arc::new(shipped_pack());
        let square = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(0.41275, 0.41275),
                Point2d::new(-0.41275, 0.41275),
                Point2d::new(-0.41275, -0.41275),
                Point2d::new(0.41275, -0.41275),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        let radius = square.circumradius_m().max(0.5837166478694951);
        let turn = |start_rad: f64| SweepHeading::Rotating {
            start_rad,
            targets_rad: vec![2.327107482212048],
        };
        let plan = |start_rad: f64, cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                &pack,
                Point2d::new(10.425711300716342, 3.733156760555084),
                Point2d::new(11.701860434902049, 0.6342626036725694),
                Alliance::Blue,
                radius,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                &turn(start_rad),
                cache,
            )
        };
        let (job_heading, other_heading) = (-2.815082222420192, -2.8150822224201915);
        let cache = PlanGraphCache::new();
        let first = plan(job_heading, Some(&cache));
        let (route, reads) = record_reads(|| plan(job_heading, Some(&cache)));
        assert_eq!(route, first, "the kept route");
        assert!(
            reads
                .reads
                .iter()
                .all(|read| matches!(read, CacheRead::Route { found: Some(_), .. })),
            "a kept route served the plan"
        );
        assert!(cache.reads_stand(&reads) == Ok(true), "nothing moved");
        cache.evict_all();
        let _ = plan(other_heading, Some(&cache));
        assert!(
            cache.reads_stand(&reads) == Ok(false),
            "the route's entry is gone"
        );
        assert_ne!(
            plan(job_heading, Some(&cache)),
            route,
            "a plan now routes apart"
        );
    }

    /// a plan's reads of the cache stop standing once a plan 5e-10 rad away,
    /// which shares the entry, bakes the retry slots the plan found empty at
    /// its own heading
    /// ([`a_plan_made_again_reads_the_retry_corners_its_first_run_read`]).
    /// The check reads what the slots hold; a fresh plan at the first
    /// heading makes its own corners and routes as the plan did.
    #[test]
    fn a_plan_s_reads_stop_standing_once_its_retry_slots_are_baked_elsewhere() {
        use crate::visibility_graph::SweepHeading;
        let pack = shipped_pack();
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let (start, goal) = (
            Point2d::new(0.3828942091025544, 4.635347955482562),
            Point2d::new(4.123427538614157, 7.9456455101471635),
        );
        let job_heading = std::f64::consts::FRAC_PI_4;
        let other_heading = job_heading + 5e-10;
        let plan = |heading: f64, cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                &pack,
                start,
                goal,
                Alliance::Red,
                radius,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(heading),
                cache,
            )
        };
        let cache = PlanGraphCache::new();
        // the bake the plan asks for is refused, so the entry's slots stay
        // empty
        crate::worker_pool::REFUSE.with(|refuse| refuse.set(true));
        let (route, reads) = record_reads(|| plan(job_heading, Some(&cache)));
        crate::worker_pool::REFUSE.with(|refuse| refuse.set(false));
        assert!(route.is_some(), "a route past the depot's corner");
        assert!(cache.reads_stand(&reads) == Ok(true), "nothing moved");
        let entry = {
            let entries = cache.entries.lock().unwrap_or_else(|e| e.into_inner());
            std::sync::Arc::clone(entries.entries[0].graph.as_ref().expect("baked"))
        };
        entry.retry_bakes.unclaim();
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        let _ = plan(other_heading, Some(&cache));
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
        assert!(entry.outline.get().is_some(), "baked at the other heading");
        assert!(
            cache.reads_stand(&reads) == Ok(false),
            "the slots it read empty hold others' corners"
        );
        let fresh = find_path_with_footprint_impl::<true>(
            &pack,
            start,
            goal,
            Alliance::Red,
            radius,
            pack.default_avoid_mask(),
            0,
            &[],
            &[],
            Some(&square),
            &SweepHeading::Hold(job_heading),
            Some(&cache),
            &mut None,
        );
        assert_eq!(fresh, route, "the other heading's slots move no route");
    }

    /// a plan's reads of the cache still stand once a bake for its inputs to
    /// the bit fills the retry slots it found empty: those are the corners it
    /// made for itself, swept, and a fresh plan at its heading routes as it did
    #[test]
    fn a_plan_s_reads_stand_once_a_bake_for_its_inputs_fills_its_retry_slots() {
        use crate::visibility_graph::SweepHeading;
        let pack = shipped_pack();
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let (start, goal) = (
            Point2d::new(0.3828942091025544, 4.635347955482562),
            Point2d::new(4.123427538614157, 7.9456455101471635),
        );
        let heading = std::f64::consts::FRAC_PI_4;
        let plan = |cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_impl::<true>(
                &pack,
                start,
                goal,
                Alliance::Red,
                radius,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(heading),
                cache,
                &mut None,
            )
        };
        let cache = PlanGraphCache::new();
        crate::worker_pool::REFUSE.with(|refuse| refuse.set(true));
        let (route, reads) = record_reads(|| plan(Some(&cache)));
        crate::worker_pool::REFUSE.with(|refuse| refuse.set(false));
        assert!(route.is_some(), "a route past the depot's corner");
        let entry = {
            let entries = cache.entries.lock().unwrap_or_else(|e| e.into_inner());
            std::sync::Arc::clone(entries.entries[0].graph.as_ref().expect("baked"))
        };
        assert!(entry.arcs.get().is_none(), "the slots it read are empty");
        entry.retry_bakes.unclaim();
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        let _ = plan(Some(&cache));
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
        assert!(entry.outline.get().is_some(), "baked for the same inputs");
        assert!(
            cache.reads_stand(&reads) == Ok(true),
            "the slots hold its own corners"
        );
        assert_eq!(plan(Some(&cache)), route, "a fresh plan routes as it did");
    }

    /// a warm-up's retry corners serve only the plans whose inputs match
    /// its to the bit. The square of
    /// `a_plan_made_again_reads_the_retry_corners_its_first_run_read`, held
    /// at pi/4 in the pocket beside the blue depot, reaches its last retry,
    /// whose outline corners turn with the heading. Over an entry baked at
    /// pi/4 and warmed there, a plan at pi/4 takes the warm-up's corners
    /// and makes none, and a plan 5e-10 rad away, which shares the entry,
    /// makes its own; each routes as it does over the same entry with no
    /// warm-up, to the bit. Corners a plan's bake keeps on the entry's own
    /// slots at pi/4 leave the plan 5e-10 rad away its own too.
    #[test]
    fn a_warm_up_s_retry_corners_serve_only_the_plans_of_its_inputs() {
        use crate::visibility_graph::{RetryBakes, SweepHeading};
        let pack = shipped_pack();
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let avoid = pack.default_avoid_mask();
        let (start, goal) = (
            Point2d::new(0.3828942091025544, 4.635347955482562),
            Point2d::new(4.123427538614157, 7.9456455101471635),
        );
        let warmed_at = std::f64::consts::FRAC_PI_4;
        let near = warmed_at + 5e-10;
        assert_eq!(
            SweepHeading::Hold(warmed_at),
            SweepHeading::Hold(near),
            "one key"
        );
        let plan = |heading: f64, cache: &PlanGraphCache| {
            find_path_with_footprint_cached(
                &pack,
                start,
                goal,
                Alliance::Red,
                radius,
                avoid,
                0,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(heading),
                Some(cache),
            )
            .map(|route| {
                (route.waypoints.iter())
                    .map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
                    .collect::<Vec<_>>()
            })
        };
        // a cache whose key's entry is baked at the warm-up's heading,
        // warmed there or not
        let entry = |warm: bool, selective: bool| {
            let cache = PlanGraphCache::new();
            let hold = bake_key(
                &pack,
                Alliance::Red,
                radius,
                avoid,
                0,
                Some(&square),
                &SweepHeading::Hold(warmed_at),
                &[],
                &[],
                false,
                &cache,
            )
            .expect("the key's entry");
            if warm {
                let ends = [(start, goal)];
                bake_key_retries(
                    &pack,
                    Alliance::Red,
                    radius,
                    (avoid, 0, 0),
                    (Some(&square), &SweepHeading::Hold(warmed_at)),
                    (&[], &[]),
                    (&hold, &cache),
                    RetryBakes::ARCS | RetryBakes::WALLS | RetryBakes::OUTLINE,
                    selective.then_some(ends.as_slice()),
                );
                assert!(hold.retries_baked(), "warmed");
            }
            (cache, hold)
        };
        // no bake a plan asks for fills a slot between the plans
        crate::worker_pool::REFUSE.with(|refuse| refuse.set(true));
        for (heading, selective) in [warmed_at, near]
            .into_iter()
            .flat_map(|heading| [false, true].map(|selective| (heading, selective)))
        {
            let (cold, _cold_hold) = entry(false, selective);
            let made = arc_graphs();
            let expected = plan(heading, &cold);
            let made = arc_graphs() - made;
            assert!(expected.is_some() && made > 0, "{heading}: a retry");
            let (warmed, hold) = entry(true, selective);
            let before = arc_graphs();
            assert_eq!(plan(heading, &warmed), expected, "{heading}");
            assert_eq!(
                arc_graphs() - before,
                if heading == warmed_at { 0 } else { made },
                "{heading}: the corners made"
            );
            assert!(
                hold.0.outline.get().is_none(),
                "the entry's slots stay empty"
            );
        }
        crate::worker_pool::REFUSE.with(|refuse| refuse.set(false));
        // the slots of the entry itself, baked at the warm-up's heading by
        // the bake a plan there asks for, move no plan 5e-10 rad away
        let (cold, _cold_hold) = entry(false, false);
        let expected = plan(near, &cold);
        let (shared, hold) = entry(false, false);
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        let _ = plan(warmed_at, &shared);
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
        assert!(hold.0.outline.get().is_some(), "baked at pi/4");
        assert_eq!(plan(near, &shared), expected);
    }

    /// the retry corners a plan's bake keeps on its key's entry serve only
    /// the plans of that plan's inputs to the bit. The square of
    /// `a_plan_made_again_reads_the_retry_corners_its_first_run_read`, held
    /// at pi/4 in the pocket beside the blue depot, reaches its last retry,
    /// whose outline corners turn with the heading. A plan 5e-10 rad away
    /// shares the entry, and whether the bake has landed when that plan is
    /// made is a matter of thread timing: it makes its own corners and
    /// routes, to the bit, as it does over the entry with its slots empty.
    /// A plan at the baked heading takes the baked corners and makes none.
    #[test]
    fn a_plan_s_retry_bake_serves_only_the_plans_of_its_inputs() {
        use crate::visibility_graph::{SweepHeading, RETRY_CORNERS_MADE};
        let pack = shipped_pack();
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let (start, goal) = (
            Point2d::new(0.3828942091025544, 4.635347955482562),
            Point2d::new(4.123427538614157, 7.9456455101471635),
        );
        let baked_at = std::f64::consts::FRAC_PI_4;
        let near = baked_at + 5e-10;
        assert_eq!(
            SweepHeading::Hold(baked_at),
            SweepHeading::Hold(near),
            "one key"
        );
        // past the kept routes, and how many retry stages the plan made
        let plan = |heading: f64, cache: &PlanGraphCache| {
            RETRY_CORNERS_MADE.with(|made| made.set(0));
            let route = find_path_with_footprint_impl::<true>(
                &pack,
                start,
                goal,
                Alliance::Red,
                radius,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(heading),
                Some(cache),
                &mut None,
            )
            .map(|route| {
                (route.waypoints.iter())
                    .map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
                    .collect::<Vec<_>>()
            });
            (route, RETRY_CORNERS_MADE.with(std::cell::Cell::get))
        };
        let outline = |cache: &PlanGraphCache| {
            let entries = cache.entries.lock().unwrap_or_else(|e| e.into_inner());
            let entry = entries.entries[0].graph.as_ref().expect("baked");
            entry.outline.get()
        };
        // the key entered at pi/4, and the bake its plan asks for refused
        let empty = PlanGraphCache::new();
        crate::worker_pool::REFUSE.with(|refuse| refuse.set(true));
        let (at, made_at) = plan(baked_at, &empty);
        let (apart, made_apart) = plan(near, &empty);
        assert!(at.is_some() && apart.is_some(), "a route past the depot");
        assert!(made_at > 0 && made_apart > 0, "each made its retries");
        assert!(outline(&empty).is_none(), "no retry slot baked");
        // the same plans with that bake landed before the second
        let baked = PlanGraphCache::new();
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        assert_eq!(plan(baked_at, &baked).0, at);
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
        assert!(outline(&baked).is_some(), "baked at pi/4");
        assert_eq!(plan(near, &baked), (apart, made_apart), "its own corners");
        assert_eq!(plan(baked_at, &baked), (at, 0), "the baked corners");
        crate::worker_pool::REFUSE.with(|refuse| refuse.set(false));
    }

    /// a wall across the middle of the field, with a bump to the left of it
    const WALL_AND_BUMP: &str = r#"[meta]
name = "WallAndBump"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [5.0, 2.0]
maxM = [6.0, 6.0]

[[terrain]]
id = "bump"
shape = "rectangle"
minM = [2.0, 3.0]
maxM = [3.0, 5.0]
alliance = "neutral"
"#;

    fn route_bits(route: &PlannedPath) -> Vec<[u64; 2]> {
        (route.waypoints.iter())
            .map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
            .collect()
    }

    /// A plan with an end on terrain it crosses takes the corners of the
    /// plan with neither end there, which it would bake the same, and keeps
    /// its own entry. Terrain it does not cross stays in one plan's hard set
    /// and leaves the other's, and each bakes its own corners.
    #[test]
    fn a_plan_with_an_end_on_crossed_terrain_takes_the_same_corners() {
        use crate::visibility_graph::SweepHeading;
        let pack = parse_game_pack(WALL_AND_BUMP).expect("pack parses");
        let square = square_footprint(0.3);
        let radius = square.circumradius_m();
        let sweep = SweepHeading::Hold(0.0);
        let (off, on, far) = (
            Point2d::new(1.0, 4.0),
            Point2d::new(2.5, 4.0),
            Point2d::new(9.0, 4.0),
        );
        let shares = |cross_mask: u64| {
            let cache = PlanGraphCache::new();
            for start in [off, on] {
                find_path_with_footprint_cached(
                    &pack,
                    start,
                    far,
                    Alliance::Blue,
                    radius,
                    0,
                    cross_mask,
                    &[],
                    &[],
                    Some(&square),
                    &sweep,
                    Some(&cache),
                )
                .expect("a route around the wall");
            }
            assert_eq!(cache.entry_count(), 2, "each key keeps its entry");
            let entries = cache.entries.lock().unwrap_or_else(|e| e.into_inner());
            let graph = |k: usize| entries.entries[k].graph.as_ref().expect("baked");
            std::sync::Arc::ptr_eq(&graph(0).adjacency, &graph(1).adjacency)
        };
        assert!(shares(1));
        assert!(!shares(0));
    }

    /// Keys one heading tolerance apart do not borrow each other's corners:
    /// with the corners of a plan at 0 rad in the cache, a plan on the bump
    /// at 5e-10 rad routes as it does in a cache of its own.
    #[test]
    fn a_near_heading_takes_no_corners_from_a_plan_beside_it() {
        use crate::visibility_graph::SweepHeading;
        let pack = parse_game_pack(TOOTHED_LEDGE).expect("pack parses");
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let goal = Point2d::new(11.2, 1.0);
        let plan = |start: Point2d, heading: f64, cache: &PlanGraphCache| {
            find_path_with_footprint_cached(
                &pack,
                start,
                goal,
                Alliance::Blue,
                radius,
                0,
                1,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(heading),
                Some(cache),
            )
            .map(|route| route_bits(&route))
        };
        let on_bump = Point2d::new(0.6, 1.0);
        let alone = plan(on_bump, 5e-10, &PlanGraphCache::new());
        let cache = PlanGraphCache::new();
        plan(Point2d::new(0.6, 2.0), 0.0, &cache);
        assert_eq!(plan(on_bump, 5e-10, &cache), alone);
    }

    /// A twin's corners are not taken up when another plan entered the key
    /// first, at a heading within the key's tolerance.
    #[test]
    fn a_twin_s_corners_give_way_when_another_plan_enters_the_key_first() {
        use crate::visibility_graph::SweepHeading;
        let pack = parse_game_pack(TOOTHED_LEDGE).expect("pack parses");
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let (near, zero) = (SweepHeading::Hold(5e-10), SweepHeading::Hold(0.0));
        let key = |sweep, drop_mask| GraphKeyRef {
            pack_source: pack.source_id(),
            robot_radius_bits: radius.to_bits(),
            avoid_mask: 0,
            cross_mask: 1,
            drop_mask,
            footprint: Some(&square),
            sweep: Some(sweep),
            extra_obstacles: &[],
            keep_in: &[],
        };
        let own = bake_corners(&pack, &key(&near, 0).to_owned());
        let competing = bake_corners(&pack, &key(&zero, 1).to_owned());
        let cache = PlanGraphCache::new();
        cache.put(key(&zero, 1).to_owned(), competing, (false, false));
        assert!(cache.enter_twin(&key(&near, 1), own).is_none());

        let fresh = PlanGraphCache::new();
        let own = bake_corners(&pack, &key(&near, 0).to_owned());
        assert!(fresh.enter_twin(&key(&near, 1), own).is_some());
    }

    /// A search bounded by a length returns the route the plain search
    /// returns, or gives up when every route is longer, and a search that
    /// gave up leaves no answer for the plain one to read.
    #[test]
    fn a_search_within_a_length_returns_the_full_route_or_gives_up() {
        use crate::visibility_graph::SweepHeading;
        let pack = parse_game_pack(WALL_AND_BUMP).expect("pack parses");
        let square = square_footprint(0.3);
        let radius = square.circumradius_m();
        let sweep = SweepHeading::Hold(0.0);
        let (start, goal) = (Point2d::new(1.0, 4.0), Point2d::new(9.0, 4.0));
        let plain = |a: Point2d, b: Point2d, cache: Option<&PlanGraphCache>| {
            find_path_with_footprint_cached(
                &pack,
                a,
                b,
                Alliance::Blue,
                radius,
                0,
                1,
                &[],
                &[],
                Some(&square),
                &sweep,
                cache,
            )
            .expect("a route around the wall")
        };
        let full = plain(start, goal, None);
        // a cache whose graph another plan has baked
        let baked = || {
            let cache = PlanGraphCache::new();
            plain(Point2d::new(1.0, 3.0), Point2d::new(9.0, 3.0), Some(&cache));
            cache
        };
        let within = |within_m: f64, cache: &PlanGraphCache| {
            find_path_within(
                &pack,
                (start, goal),
                Alliance::Blue,
                radius,
                (0, 1),
                &[],
                &[],
                Some(&square),
                &sweep,
                cache,
                within_m,
            )
        };
        let cache = baked();
        let found = within(full.total_distance_m + 1e-6, &cache)
            .expect("a route within the length")
            .expect("a route");
        assert_eq!(route_bits(&found), route_bits(&full));

        let cache = baked();
        assert!(within(full.total_distance_m - 0.01, &cache).is_none());
        let after = plain(start, goal, Some(&cache));
        assert_eq!(route_bits(&after), route_bits(&full));
    }

    /// A give-up is recorded with the plan's routes, so a replay of the
    /// plan uses the graph entry the search read.
    #[test]
    fn a_search_that_gave_up_is_replayed() {
        use crate::visibility_graph::SweepHeading;
        let pack = parse_game_pack(WALL_AND_BUMP).expect("pack parses");
        let square = square_footprint(0.3);
        let radius = square.circumradius_m();
        let sweep = SweepHeading::Hold(0.0);
        let (start, goal) = (Point2d::new(1.0, 4.0), Point2d::new(9.0, 4.0));
        let cache = PlanGraphCache::new();
        find_path_with_footprint_cached(
            &pack,
            Point2d::new(1.0, 3.0),
            Point2d::new(9.0, 3.0),
            Alliance::Blue,
            radius,
            0,
            1,
            &[],
            &[],
            Some(&square),
            &sweep,
            Some(&cache),
        )
        .expect("a route around the wall");
        let (answer, reads) = record_routes(&cache, || {
            find_path_within(
                &pack,
                (start, goal),
                Alliance::Blue,
                radius,
                (0, 1),
                &[],
                &[],
                Some(&square),
                &sweep,
                &cache,
                8.0,
            )
        });
        assert!(answer.is_none(), "every route is longer than the chord");
        assert_eq!(reads.len(), 1);
        assert!(replay_routes(&cache, &reads));
    }

    /// An end's row read under the strict escape rule is not read under the
    /// rule a plan falls back to: from inside a region spanning the field,
    /// with an obstacle on the way out, a plan that shares answers routes
    /// as one that does not.
    #[test]
    fn the_leave_once_fallback_reads_no_row_of_the_strict_pass() {
        use crate::field::{Obstacle, Shape};
        use crate::visibility_graph::{with_shared_pairs, SweepHeading, SHARE_ANSWERS};
        let pack = parse_game_pack(
            r#"[meta]
name = "PostPastRegion"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "post"
shape = "rectangle"
minM = [9.0, 3.0]
maxM = [10.0, 5.0]
"#,
        )
        .expect("pack parses");
        let square = square_footprint(0.1);
        let radius = square.circumradius_m();
        let sweep = SweepHeading::Hold(0.0);
        let region = Obstacle {
            id: "region".into(),
            shape: Shape::Rectangle {
                min: Point2d::new(4.0, 0.0),
                max: Point2d::new(8.0, 8.0),
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let extras = [region];
        let (start, goal) = (Point2d::new(4.1, 4.0), Point2d::new(11.0, 4.0));
        let plan = |a: Point2d, cache: &PlanGraphCache| {
            find_path_with_footprint_cached(
                &pack,
                a,
                goal,
                Alliance::Blue,
                radius,
                0,
                0,
                &extras,
                &[],
                Some(&square),
                &sweep,
                Some(cache),
            )
            .map(|route| route_bits(&route))
        };
        let run = |share: bool| {
            SHARE_ANSWERS.with(|on| on.set(share));
            let cache = PlanGraphCache::new();
            plan(Point2d::new(8.5, 1.0), &cache);
            let route = with_shared_pairs(|| plan(start, &cache));
            SHARE_ANSWERS.with(|on| on.set(true));
            route
        };
        let apart = run(false);
        assert!(apart.is_some(), "the fallback leaves the region");
        assert_eq!(run(true), apart);
    }

    /// Plans with an end in common read that end's row from the first of
    /// them, and route as they do with nothing shared.
    #[test]
    fn plans_with_an_end_in_common_share_its_row() {
        use crate::visibility_graph::{
            with_shared_pairs, SweepHeading, ANSWERS_READ, SHARE_ANSWERS,
        };
        let pack = parse_game_pack(WALL_AND_BUMP).expect("pack parses");
        let square = square_footprint(0.3);
        let radius = square.circumradius_m();
        let sweep = SweepHeading::Hold(0.0);
        let goal = Point2d::new(9.0, 4.0);
        let run = |share: bool| {
            SHARE_ANSWERS.with(|on| on.set(share));
            ANSWERS_READ.with(|n| n.set(0));
            let cache = PlanGraphCache::new();
            let routes: Vec<_> = with_shared_pairs(|| {
                [1.0, 3.0, 5.0]
                    .map(|y| {
                        let route = find_path_with_footprint_cached(
                            &pack,
                            Point2d::new(1.0, y),
                            goal,
                            Alliance::Blue,
                            radius,
                            0,
                            1,
                            &[],
                            &[],
                            Some(&square),
                            &sweep,
                            Some(&cache),
                        )
                        .expect("a route around the wall");
                        route_bits(&route)
                    })
                    .to_vec()
            });
            SHARE_ANSWERS.with(|on| on.set(true));
            (routes, ANSWERS_READ.with(std::cell::Cell::get))
        };
        let (apart, _) = run(false);
        let (shared, read) = run(true);
        assert_eq!(shared, apart);
        assert!(read > 0, "the goal's row is read from the first plan");
    }

    /// an entry a warm-up bakes for a key that stands on terrain serves
    /// only the plans of its inputs to the bit. On [`TOOTHED_LEDGE`], from
    /// the bump to the far side of the wall, a square held at 0 rad routes
    /// over the wall's top corners and one 5e-10 rad away, which shares the
    /// key, routes apart. Over the warm-up's entry, baked at 0 rad, a plan
    /// at 0 rad reads it, and a plan 5e-10 rad away plans and enters its
    /// own in its place; each routes as in a cache with no warm-up, to the
    /// bit.
    #[test]
    fn a_warm_up_s_terrain_key_serves_only_the_plans_of_its_inputs() {
        use crate::visibility_graph::SweepHeading;
        let pack = parse_game_pack(TOOTHED_LEDGE).expect("pack parses");
        let square = square_footprint(0.44);
        let radius = square.circumradius_m();
        let (start, goal) = (Point2d::new(0.6, 1.0), Point2d::new(11.2, 1.0));
        let drop = endpoint_terrain(&pack, start, goal);
        assert_ne!(drop, 0, "the start stands on the bump");
        let (warmed_at, near) = (0.0, 5e-10);
        let plan = |heading: f64, cache: &PlanGraphCache| {
            find_path_with_footprint_cached(
                &pack,
                start,
                goal,
                Alliance::Blue,
                radius,
                0,
                0,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(heading),
                Some(cache),
            )
            .map(|route| {
                (route.waypoints.iter())
                    .map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
                    .collect::<Vec<_>>()
            })
        };
        let cold = |heading: f64| plan(heading, &PlanGraphCache::new());
        assert!(cold(warmed_at).is_some());
        assert_ne!(cold(warmed_at), cold(near), "the headings route apart");
        // the one entry of `cache` and whether it is still baked ahead
        let entry = |cache: &PlanGraphCache| {
            let entries = cache.entries.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(entries.entries.len(), 1, "the key's one entry");
            let entry = &entries.entries[0];
            (
                std::sync::Arc::clone(entry.graph.as_ref().expect("baked")),
                entry.ahead,
            )
        };
        for heading in [warmed_at, near] {
            let warmed = PlanGraphCache::new();
            let hold = bake_key_dropping(
                &pack,
                Alliance::Blue,
                radius,
                0,
                (0, drop),
                Some(&square),
                &SweepHeading::Hold(warmed_at),
                &[],
                &[],
                false,
                &warmed,
            )
            .expect("the key's entry");
            assert!(entry(&warmed).1, "baked ahead");
            assert_eq!(plan(heading, &warmed), cold(heading), "{heading}");
            let (graph, ahead) = entry(&warmed);
            assert!(
                !ahead,
                "{heading}: an ordinary entry once a plan has read it"
            );
            assert_eq!(
                std::sync::Arc::ptr_eq(&graph, &hold.0),
                heading == warmed_at,
                "{heading}: the warm-up's entry read, or the plan's own entered"
            );
        }
    }

    /// no bake of the retry corners a plan asks for starts while an auto
    /// over the cache's pack runs, and an auto's start cancels a bake asked
    /// for before it, as it cancels a warm-up's
    /// (`auto_runtime`'s `the_first_tick_cancels_the_retry_bakes`). The
    /// slots claimed by a bake that baked nothing go back to the entry, so
    /// the first plan after the auto that needs them asks again. The start
    /// beside the red tower's top-left corner of
    /// `a_cached_key_sweeps_its_arc_corners_once`, at 0.51 m, needs the arc
    /// corners; a start a nanometre over plans again past the kept route.
    #[test]
    fn a_plan_s_retry_bake_waits_out_a_running_auto() {
        let pack = shipped_pack();
        let (r, start, end) = (0.51, Point2d::new(0.57, 4.75), Point2d::new(3.47, 0.67));
        let travel = crate::visibility_graph::SweepHeading::Travel;
        let plan = |cache: &PlanGraphCache, nudge: f64| {
            find_path_with_footprint_cached(
                &pack,
                Point2d::new(start.x_m + nudge, start.y_m),
                end,
                Alliance::Blue,
                r,
                0,
                0,
                &[],
                &[],
                None,
                &travel,
                Some(cache),
            )
        };
        let arcs_baked = |cache: &PlanGraphCache| {
            bake_key(
                &pack,
                Alliance::Blue,
                r,
                0,
                0,
                None,
                &travel,
                &[],
                &[],
                false,
                cache,
            )
            .expect("the key's entry")
            .0
            .arcs
            .get()
            .is_some()
        };
        // asked for while an auto runs
        let cache = PlanGraphCache::new();
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        let running = cache.auto_running();
        assert!(plan(&cache, 0.0).is_some());
        assert!(!arcs_baked(&cache), "a bake started beside a running auto");
        drop(running);
        assert!(plan(&cache, 1e-9).is_some());
        assert!(arcs_baked(&cache), "the bake once the auto has ended");
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
        // asked for before an auto starts, and held until after
        let cache = PlanGraphCache::new();
        crate::worker_pool::hold_plans();
        assert!(plan(&cache, 0.0).is_some());
        assert_eq!(
            crate::worker_pool::plans_held(),
            1,
            "the plan asked for a bake"
        );
        let running = cache.auto_running();
        assert!(cache.cancel_retry_jobs(), "the list is free");
        assert_eq!(
            crate::worker_pool::release_plans(std::time::Duration::from_secs(60)),
            0,
            "the held bake lands"
        );
        crate::worker_pool::drop_plan_gate();
        assert!(!arcs_baked(&cache), "the cancelled bake baked a slot");
        drop(running);
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        assert!(plan(&cache, 1e-9).is_some());
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
        assert!(arcs_baked(&cache), "the claim went back to the entry");
    }

    /// an auto that starts after a plan's retry bake has read its gate and
    /// before the plan lists the bake, so the auto's start finds no job of
    /// it to cancel, still cancels it: the plan finds the auto running as
    /// it lists the bake. Here the bake waits past its gate while the auto
    /// starts and its list is cancelled, then goes on, and bakes nothing.
    /// The case of `a_plan_s_retry_bake_waits_out_a_running_auto`.
    #[test]
    fn an_auto_started_while_a_plan_lists_its_bake_cancels_it() {
        let pack = shipped_pack();
        let (r, start, end) = (0.51, Point2d::new(0.57, 4.75), Point2d::new(3.47, 0.67));
        let travel = crate::visibility_graph::SweepHeading::Travel;
        let plan = |cache: &PlanGraphCache, nudge: f64| {
            find_path_with_footprint_cached(
                &pack,
                Point2d::new(start.x_m + nudge, start.y_m),
                end,
                Alliance::Blue,
                r,
                0,
                0,
                &[],
                &[],
                None,
                &travel,
                Some(cache),
            )
        };
        let arcs_baked = |cache: &PlanGraphCache| {
            bake_key(
                &pack,
                Alliance::Blue,
                r,
                0,
                0,
                None,
                &travel,
                &[],
                &[],
                false,
                cache,
            )
            .expect("the key's entry")
            .0
            .arcs
            .get()
            .is_some()
        };
        let cache = std::sync::Arc::new(PlanGraphCache::new());
        let passed = std::sync::Arc::new(std::sync::Barrier::new(2));
        let go = std::sync::Arc::new(std::sync::Barrier::new(2));
        *RETRY_GATE_HOLD.lock().unwrap_or_else(|e| e.into_inner()) = Some((
            std::sync::Arc::as_ptr(&cache.autos_running) as usize,
            std::sync::Arc::clone(&passed),
            std::sync::Arc::clone(&go),
        ));
        let running = std::rc::Rc::new(std::cell::RefCell::new(None));
        {
            let (cache, running) = (std::sync::Arc::clone(&cache), std::rc::Rc::clone(&running));
            BEFORE_RETRY_JOB_LISTED.with(|hook| {
                *hook.borrow_mut() = Some(Box::new(move || {
                    // the bake has read its gate; the auto starts
                    passed.wait();
                    *running.borrow_mut() = Some(cache.auto_running());
                    assert!(cache.cancel_retry_jobs(), "the list is free");
                }))
            });
        }
        assert!(plan(&cache, 0.0).is_some());
        BEFORE_RETRY_JOB_LISTED.with(|hook| hook.borrow_mut().take());
        assert!(running.borrow().is_some(), "the plan asked for a bake");
        go.wait();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
        while crate::worker_pool::outstanding() > 0 {
            assert!(std::time::Instant::now() < deadline, "the pool goes idle");
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(
            !arcs_baked(&cache),
            "the bake listed after the auto's start baked a slot"
        );
        drop(running.borrow_mut().take());
        RETRY_BAKES_INLINE.with(|inline| inline.set(true));
        assert!(plan(&cache, 1e-9).is_some());
        RETRY_BAKES_INLINE.with(|inline| inline.set(false));
        assert!(arcs_baked(&cache), "the claim went back to the entry");
    }

    /// a cache that keeps routes and one that does not, given the same
    /// plans and evictions in turn: each plan's route from the first, and
    /// from the second planned through the graph cache alone.
    enum KeptOrPlain {
        Plan(usize),
        EvictAll,
    }

    fn kept_and_plain_routes(
        steps: &[KeptOrPlain],
        kept: &PlanGraphCache,
        plain: &PlanGraphCache,
        plan: impl Fn(usize, Option<&PlanGraphCache>, bool) -> Option<PlannedPath>,
    ) -> Vec<(Option<PlannedPath>, Option<PlannedPath>)> {
        let evict_all = |cache: &PlanGraphCache| cache.evict_all();
        let mut routes = Vec::new();
        for step in steps {
            match *step {
                KeptOrPlain::Plan(k) => {
                    routes.push((plan(k, Some(kept), true), plan(k, Some(plain), false)));
                }
                KeptOrPlain::EvictAll => {
                    evict_all(kept);
                    evict_all(plain);
                }
            }
        }
        routes
    }

    /// a kept route stands for its plan only while the cache entry that plan
    /// read is still there. Two headings an ulp apart share one entry,
    /// whose corners are baked at the heading of the plan that entered it.
    /// Once that entry is evicted and a plan at the other heading enters it
    /// again, a plan at the first heading routes over the new corners, as a
    /// cache that keeps no routes plans it; a plan made again keeps one
    /// route for its inputs.
    #[test]
    fn a_kept_route_stands_only_for_the_entry_its_plan_read() {
        use crate::visibility_graph::SweepHeading;
        let pack = shipped_pack();
        let square = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(0.41275, 0.41275),
                Point2d::new(-0.41275, 0.41275),
                Point2d::new(-0.41275, -0.41275),
                Point2d::new(0.41275, -0.41275),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        let radius = square.circumradius_m().max(0.5837166478694951);
        let turn = |start_rad: f64| SweepHeading::Rotating {
            start_rad,
            targets_rad: vec![2.327107482212048],
        };
        let sweeps = [turn(-2.8150822224201915), turn(-2.815082222420192)];
        assert_eq!(sweeps[0], sweeps[1], "one key within the tolerance");
        let plan = |k: usize, cache: Option<&PlanGraphCache>, kept: bool| {
            let (start, end) = (
                Point2d::new(10.425711300716342, 3.733156760555084),
                Point2d::new(11.701860434902049, 0.6342626036725694),
            );
            let (avoid, sweep) = (pack.default_avoid_mask(), &sweeps[k]);
            if kept {
                find_path_with_footprint_cached(
                    &pack,
                    start,
                    end,
                    Alliance::Blue,
                    radius,
                    avoid,
                    0,
                    &[],
                    &[],
                    Some(&square),
                    sweep,
                    cache,
                )
            } else {
                find_path_with_footprint_impl::<true>(
                    &pack,
                    start,
                    end,
                    Alliance::Blue,
                    radius,
                    avoid,
                    0,
                    &[],
                    &[],
                    Some(&square),
                    sweep,
                    cache,
                    &mut None,
                )
            }
        };
        // evicted by bakes of other keys, as a cache evicts its least
        // recently used entry
        let keys = radius_keys();
        for kept in [PlanGraphCache::new(), PlanGraphCache::deferring()] {
            let plain = PlanGraphCache::new();
            let mut routes = Vec::new();
            routes.push((plan(1, Some(&kept), true), plan(1, Some(&plain), false)));
            for i in 0..2 * PLAN_GRAPH_CACHE_CAP {
                drop(keys.bake(&kept, i, false));
                drop(keys.bake(&plain, i, false));
            }
            for k in [0, 1] {
                routes.push((plan(k, Some(&kept), true), plan(k, Some(&plain), false)));
            }
            for (step, (kept, plain)) in routes.iter().enumerate() {
                assert_eq!(kept, plain, "step {step}");
            }
            assert_ne!(
                routes[0].1, routes[2].1,
                "the entry entered at the other heading moves the route"
            );
            let kept_routes = kept.paths.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(kept_routes.entries.len(), 2, "one kept route per inputs");
        }
    }

    /// over random plans on the shipped pack for a square held at, or
    /// turning from, a heading paired with one a few ulps away (one key
    /// within the tolerance), a cache that keeps routes routes every plan
    /// of a run of plans and evictions as a cache that keeps none.
    #[test]
    fn kept_routes_follow_their_entries_across_evictions_and_near_headings() {
        use crate::visibility_graph::SweepHeading;
        use KeptOrPlain::{EvictAll, Plan};
        let pack = shipped_pack();
        let square = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(0.41275, 0.41275),
                Point2d::new(-0.41275, 0.41275),
                Point2d::new(-0.41275, -0.41275),
                Point2d::new(0.41275, -0.41275),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        let radius = square.circumradius_m();
        let mut state = 0x6a09_e667_f3bc_c909u64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let steps = [
            Plan(0),
            EvictAll,
            Plan(1),
            Plan(0),
            EvictAll,
            Plan(0),
            Plan(1),
            Plan(1),
        ];
        let (mut planned, mut moved) = (0, 0);
        for case in 0..48 {
            let heading = (next() * 2.0 - 1.0) * std::f64::consts::PI;
            let near = f64::from_bits(heading.to_bits() + 1 + (next() * 8.0) as u64);
            let sweeps = if case % 2 == 0 {
                [SweepHeading::Hold(heading), SweepHeading::Hold(near)]
            } else {
                let target = (next() * 2.0 - 1.0) * std::f64::consts::PI;
                [heading, near].map(|start_rad| SweepHeading::Rotating {
                    start_rad,
                    targets_rad: vec![target],
                })
            };
            assert_eq!(sweeps[0], sweeps[1], "case {case}: one key");
            let (start, end) = (
                Point2d::new(next() * pack.length_m, next() * pack.width_m),
                Point2d::new(next() * pack.length_m, next() * pack.width_m),
            );
            let plan = |k: usize, cache: Option<&PlanGraphCache>, kept: bool| {
                let avoid = pack.default_avoid_mask();
                if kept {
                    find_path_with_footprint_cached(
                        &pack,
                        start,
                        end,
                        Alliance::Blue,
                        radius,
                        avoid,
                        0,
                        &[],
                        &[],
                        Some(&square),
                        &sweeps[k],
                        cache,
                    )
                } else {
                    find_path_with_footprint_impl::<true>(
                        &pack,
                        start,
                        end,
                        Alliance::Blue,
                        radius,
                        avoid,
                        0,
                        &[],
                        &[],
                        Some(&square),
                        &sweeps[k],
                        cache,
                        &mut None,
                    )
                }
            };
            for kept in [PlanGraphCache::new(), PlanGraphCache::deferring()] {
                let routes = kept_and_plain_routes(&steps, &kept, &PlanGraphCache::new(), plan);
                for (step, (kept, plain)) in routes.iter().enumerate() {
                    assert_eq!(kept, plain, "case {case}, plan {step}");
                }
                planned += 1;
                // the first heading's plan before and after its entry was
                // entered again at the second heading
                if routes[0].1 != routes[2].1 {
                    moved += 1;
                }
            }
        }
        assert!(moved >= 4, "{moved} of {planned} runs move a route");
    }

    /// every input of a plan is in its kept route's key: after one plan, a
    /// plan that differs from it in one input alone, by as little as an
    /// ulp, is planned and kept on its own.
    #[test]
    fn a_route_is_kept_apart_for_each_input_of_its_plan() {
        use crate::visibility_graph::SweepHeading;
        let (pack, tiny) = (shipped_pack(), tiny_pack_with_one_obstacle());
        let square = |half: f64| {
            crate::field::RobotFootprint::new(
                vec![
                    Point2d::new(half, half),
                    Point2d::new(-half, half),
                    Point2d::new(-half, -half),
                    Point2d::new(half, -half),
                ],
                crate::field::RobotExtension::none(),
            )
            .unwrap()
        };
        let next = |v: f64| f64::from_bits(v.to_bits() + 1);
        struct Inputs<'a> {
            pack: &'a crate::field::GamePack,
            start: Point2d,
            end: Point2d,
            alliance: Alliance,
            radius: f64,
            avoid: u64,
            cross: u64,
            extras: Vec<crate::field::Obstacle>,
            keep_in: Vec<crate::field::KeepIn>,
            footprint: Option<crate::field::RobotFootprint>,
            sweep: SweepHeading,
        }
        let base = || Inputs {
            pack: &pack,
            start: Point2d::new(2.0, 2.0),
            end: Point2d::new(14.0, 6.0),
            alliance: Alliance::Blue,
            radius: 0.622,
            avoid: pack.default_avoid_mask(),
            cross: 0,
            extras: Vec::new(),
            keep_in: Vec::new(),
            footprint: Some(square(0.44)),
            sweep: SweepHeading::Hold(0.3),
        };
        let plan = |inputs: &Inputs, cache: &PlanGraphCache| {
            find_path_with_footprint_cached(
                inputs.pack,
                inputs.start,
                inputs.end,
                inputs.alliance,
                inputs.radius,
                inputs.avoid,
                inputs.cross,
                &inputs.extras,
                &inputs.keep_in,
                inputs.footprint.as_ref(),
                &inputs.sweep,
                Some(cache),
            )
        };
        let one_apart: Vec<(&str, Inputs)> = vec![
            (
                "pack",
                Inputs {
                    pack: &tiny,
                    ..base()
                },
            ),
            (
                "start",
                Inputs {
                    start: Point2d::new(next(2.0), 2.0),
                    ..base()
                },
            ),
            (
                "end",
                Inputs {
                    end: Point2d::new(14.0, next(6.0)),
                    ..base()
                },
            ),
            (
                "alliance",
                Inputs {
                    alliance: Alliance::Red,
                    ..base()
                },
            ),
            (
                "radius",
                Inputs {
                    radius: next(0.622),
                    ..base()
                },
            ),
            (
                "avoid mask",
                Inputs {
                    avoid: base().avoid ^ 1,
                    ..base()
                },
            ),
            ("cross mask", Inputs { cross: 1, ..base() }),
            (
                "custom obstacles",
                Inputs {
                    extras: vec![crate::field::Obstacle {
                        id: "post".into(),
                        shape: crate::field::Shape::Circle {
                            center: Point2d::new(8.0, 0.4),
                            radius_m: 0.1,
                        },
                        alliance: Alliance::Neutral,
                        note: None,
                    }],
                    ..base()
                },
            ),
            (
                "keep-ins",
                Inputs {
                    keep_in: vec![crate::field::KeepIn::Rect {
                        min: Point2d::new(0.0, 0.0),
                        max: Point2d::new(16.5, 8.1),
                    }],
                    ..base()
                },
            ),
            (
                "footprint",
                Inputs {
                    footprint: Some(square(next(0.44))),
                    ..base()
                },
            ),
            (
                "no footprint",
                Inputs {
                    footprint: None,
                    ..base()
                },
            ),
            (
                "sweep",
                Inputs {
                    sweep: SweepHeading::Hold(next(0.3)),
                    ..base()
                },
            ),
        ];
        for (input, apart) in &one_apart {
            let cache = PlanGraphCache::new();
            drop(plan(&base(), &cache));
            drop(plan(&base(), &cache));
            let kept = |cache: &PlanGraphCache| {
                cache
                    .paths
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .entries
                    .len()
            };
            assert_eq!(kept(&cache), 1, "a repeat is kept once");
            drop(plan(apart, &cache));
            assert_eq!(kept(&cache), 2, "{input} apart is planned on its own");
        }
    }

    /// a plan never waits on a memo another thread holds. Another thread
    /// holds the route memo, the certificate memo, every certificate
    /// context's answers and the speed-bound table for as long as the plans
    /// take, as a background planner's long profile holds the table; a
    /// replan through the shared cache, of a kept route and of a new one,
    /// routes, fits and profiles without them, to the bits of the plan made
    /// without a cache. Held first with the certificate memo, then with its
    /// contexts' answers alone.
    #[test]
    fn a_plan_never_waits_on_a_memo_another_thread_holds() {
        use crate::replanner::{ReplanSettings, Replanner, ReplannerConfig};
        let pack = std::sync::Arc::new(shipped_pack());
        let config = ReplannerConfig {
            avoid_zone_mask: pack.default_avoid_mask(),
            terrain_cross_speed_mps: vec![1.0; pack.terrain.len()],
            pack,
            alliance: Alliance::Blue,
            robot_radius_m: 0.622,
            obstacle_margin_m: 0.0,
            robot_footprint: crate::field::RobotFootprint::new(
                vec![
                    Point2d::new(0.44, 0.44),
                    Point2d::new(-0.44, 0.44),
                    Point2d::new(-0.44, -0.44),
                    Point2d::new(0.44, -0.44),
                ],
                crate::field::RobotExtension::none(),
            ),
            constraints: crate::trajectory::TrajectoryConstraints {
                max_velocity_mps: 4.0,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 3.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            },
            gains: crate::follower::FollowerGains::defaults(),
            heading: crate::rotation::HeadingSpec::face_travel(0.0).with_max_angular_velocity(3.0),
            end_position: Point2d::new(14.5, 6.0),
            settings: ReplanSettings::default(),
            custom_obstacles: Vec::new(),
            keep_in: Vec::new(),
            cross_order: Vec::new(),
            follower_kind: crate::follower::FollowerKind::Trajectory,
            track_m: 0.6,
            curve_mode: crate::spline::SegmentMode::Smooth,
            via_points: vec![Point2d::new(6.5, 0.6), Point2d::new(10.0, 4.0)],
            via_speed_caps: Vec::new(),
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        };
        let bits = |trajectory: Option<crate::trajectory::Trajectory>| {
            trajectory.map(|t| {
                let mut out = vec![t.duration_s().to_bits(), t.arc_length_m().to_bits()];
                for i in 0..=200 {
                    let s = t.sample(t.duration_s() * i as f64 / 200.0);
                    out.extend(
                        [
                            s.position.x_m,
                            s.position.y_m,
                            s.velocity.dx_m,
                            s.velocity.dy_m,
                            s.target_heading_rad,
                        ]
                        .map(f64::to_bits),
                    );
                }
                out
            })
        };
        let starts = [Point2d::new(1.8, 2.0), Point2d::new(1.83, 2.02)];
        let reference: Vec<_> = starts
            .iter()
            .map(|&from| bits(Replanner::plan_route_cached(&config, from, None)))
            .collect();
        assert!(reference.iter().all(Option::is_some), "both starts route");
        let cache = PlanGraphCache::new();
        let shared = &cache;
        // every memo filled, the first start's route kept
        assert_eq!(
            bits(Replanner::plan_route_cached(
                &config,
                starts[0],
                Some(&cache)
            )),
            reference[0]
        );
        for with_memo in [true, false] {
            let (held_tx, held_rx) = std::sync::mpsc::channel();
            let (done_tx, done_rx) = std::sync::mpsc::channel::<()>();
            let waited = std::thread::scope(|scope| {
                let holder = scope.spawn(move || {
                    let paths = shared.paths.lock().unwrap_or_else(|e| e.into_inner());
                    let memo = shared
                        .certificates
                        .lock()
                        .unwrap_or_else(|e| e.into_inner());
                    let contexts: Vec<Certificates> = memo
                        .contexts
                        .iter()
                        .map(|(_, kept, _)| std::sync::Arc::clone(kept))
                        .collect();
                    let memo = with_memo.then_some(memo);
                    let answers: Vec<_> = contexts
                        .iter()
                        .map(|kept| kept.lock().unwrap_or_else(|e| e.into_inner()))
                        .collect();
                    let bounds = shared.intervals.hold();
                    held_tx.send(contexts.len()).unwrap();
                    // held until the plans have finished; a plan that waited
                    // on one would not finish first
                    let waited = done_rx
                        .recv_timeout(std::time::Duration::from_secs(30))
                        .is_err();
                    drop((paths, memo, answers, bounds));
                    waited
                });
                let contexts = held_rx.recv().unwrap();
                assert!(contexts > 0, "the first plan kept certificate contexts");
                let routes: Vec<_> = starts
                    .iter()
                    .map(|&from| bits(Replanner::plan_route_cached(&config, from, Some(&cache))))
                    .collect();
                let _ = done_tx.send(());
                assert_eq!(routes, reference, "with the memo held: {with_memo}");
                holder.join().unwrap()
            });
            assert!(
                !waited,
                "a plan waited on a held memo (memo held: {with_memo})"
            );
        }
    }

    /// a pack on a 16 x 8 m field with the given obstacles, TOML-authored
    fn synthetic_pack(obstacles: &str) -> crate::field::GamePack {
        parse_game_pack(&format!(
            "[meta]\nname = \"S\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.0\n\
             widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n{obstacles}"
        ))
        .unwrap()
    }

    /// an endpoint clear of a dense outline by the radius, but inside the
    /// band of the coarser stand-in the plan sweeps (see
    /// `visibility_graph::planning_obstacles`), is not parked against it: its
    /// legs keep the radius off the authored outline. Exempted by the
    /// stand-in's band, its first leg would cut to 7 cm of a traced pac-man.
    #[test]
    fn an_endpoint_near_a_stand_in_keeps_the_radius_off_the_authored_outline() {
        use crate::visibility_graph::SweepHeading;
        let p = Point2d::new;
        // 99 points 5 cm apart on a unit arc, mouth +-40 degrees, and the apex
        let (a0, a1) = (40f64.to_radians(), 320f64.to_radians());
        let n = ((a1 - a0) / 0.05).round() as usize;
        let mut ring: Vec<Point2d> = (0..=n)
            .map(|i| {
                let a = a0 + (a1 - a0) * i as f64 / n as f64;
                p(8.0 + a.cos(), 4.0 + a.sin())
            })
            .collect();
        ring.push(p(8.0, 4.0));
        let vertices = ring
            .iter()
            .map(|q| format!("[{:?}, {:?}]", q.x_m, q.y_m))
            .collect::<Vec<_>>()
            .join(", ");
        let pack = synthetic_pack(&format!(
            "[[obstacles]]\nid = \"pacman\"\nshape = \"polygon\"\nverticesM = [{vertices}]\n"
        ));
        let shape = &pack.obstacles[0].shape;
        let Some(cover) = crate::visibility_graph::planning_outline(shape, 0.45) else {
            panic!("the traced pac-man should simplify");
        };
        let (start, goal) = (p(6.545, 4.0), p(8.3, 2.1));
        assert!(crate::visibility_graph::point_shape_distance(start, shape) >= 0.45);
        assert!(crate::visibility_graph::point_shape_distance(start, &cover) < 0.45);
        for (from, to) in [(start, goal), (goal, start)] {
            let route = plan(&pack, from, to, 0.45, &[]).expect("a route");
            for leg in route.waypoints.windows(2) {
                let min = segment_clearance(leg[0], leg[1], shape);
                assert!(
                    min >= 0.45 - 1e-6,
                    "leg {leg:?} comes {min} from the outline"
                );
            }
        }
        // a square held square, its outline 1.2 cm clear of the authored
        // outline and inside the stand-in: the outline stays off the pac-man
        let half = 0.32;
        let square = square_footprint(half);
        let from = p(7.0 - half - 0.012, 4.0);
        for sweep in [SweepHeading::Hold(0.0)] {
            let route = find_path_with_footprint(
                &pack,
                from,
                goal,
                Alliance::Blue,
                square.circumradius_m(),
                0,
                0,
                &[],
                &[],
                Some(&square),
                &sweep,
            )
            .expect("a route");
            for leg in route.waypoints.windows(2) {
                let heading = match sweep {
                    SweepHeading::Hold(h) => h,
                    _ => (leg[1].y_m - leg[0].y_m).atan2(leg[1].x_m - leg[0].x_m),
                };
                let (c, s) = (heading.cos(), heading.sin());
                let steps = (crate::geometry::distance(leg[0], leg[1]) / 0.005).ceil() as usize;
                for i in 0..=steps {
                    let t = i as f64 / steps as f64;
                    let q = p(
                        leg[0].x_m + (leg[1].x_m - leg[0].x_m) * t,
                        leg[0].y_m + (leg[1].y_m - leg[0].y_m) * t,
                    );
                    let placed: Vec<Point2d> = square
                        .vertices
                        .iter()
                        .map(|v| p(q.x_m + v.x_m * c - v.y_m * s, q.y_m + v.x_m * s + v.y_m * c))
                        .collect();
                    assert!(
                        !crate::visibility_graph::polygon_intersects_shape(&placed, shape),
                        "{sweep:?}: the outline at {q:?} on leg {leg:?} overlaps the pac-man"
                    );
                }
            }
        }
    }
}

/// The proofs that settle a plan with no route before its search (a key's
/// barriers, an end deep inside an obstacle) answer as the search does.
#[cfg(test)]
mod no_route_tests {
    use super::*;
    use crate::field::{
        parse_game_pack, Alliance, GamePack, Obstacle, Point2d, RobotExtension, RobotFootprint,
        Shape,
    };
    use crate::visibility_graph::SweepHeading;

    /// a pack the tests read from the repository at run time
    fn repo_pack(path: &str) -> GamePack {
        let full = format!("{}/../../{path}", env!("CARGO_MANIFEST_DIR"));
        let text = std::fs::read_to_string(&full).unwrap_or_else(|e| panic!("{full}: {e}"));
        parse_game_pack(&text).unwrap_or_else(|e| panic!("{full}: {e:?}"))
    }

    fn rectangle(half_x: f64, half_y: f64) -> RobotFootprint {
        RobotFootprint::new(
            vec![
                Point2d::new(-half_x, -half_y),
                Point2d::new(half_x, -half_y),
                Point2d::new(half_x, half_y),
                Point2d::new(-half_x, half_y),
            ],
            RobotExtension::none(),
        )
        .expect("a rectangle footprint")
    }

    /// a route's waypoints to the bit
    fn bits(route: &Option<PlannedPath>) -> Option<Vec<(u64, u64)>> {
        route.as_ref().map(|route| {
            route
                .waypoints
                .iter()
                .map(|p| (p.x_m.to_bits(), p.y_m.to_bits()))
                .collect()
        })
    }

    /// how many plans on this thread the proofs have answered with no route
    fn refusals() -> usize {
        BARRIER_REFUSALS.with(std::cell::Cell::get) + INSIDE_REFUSALS.with(std::cell::Cell::get)
    }

    /// a seeded generator of uniform numbers in [0, 1)
    struct Seeded(u64);

    impl Seeded {
        fn next(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }

        fn within(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.next()
        }
    }

    /// one plan's inputs
    struct Case {
        start: Point2d,
        goal: Point2d,
        radius_m: f64,
        footprint: Option<RobotFootprint>,
        sweep: SweepHeading,
        extra: Vec<Obstacle>,
        cached: bool,
    }

    /// the corners of a rectangle or polygon obstacle, counter-clockwise or not
    fn corners_of(shape: &Shape) -> Vec<Point2d> {
        match shape {
            Shape::Rectangle { min, max } => vec![
                *min,
                Point2d::new(max.x_m, min.y_m),
                *max,
                Point2d::new(min.x_m, max.y_m),
            ],
            Shape::Polygon { vertices } => vertices.clone(),
            Shape::Circle { center, radius_m } => (0..8)
                .map(|i| {
                    let a = i as f64 * std::f64::consts::FRAC_PI_4;
                    Point2d::new(
                        center.x_m + radius_m * a.cos(),
                        center.y_m + radius_m * a.sin(),
                    )
                })
                .collect(),
        }
    }

    /// how far the outline at `heading`, or a disc of `radius_m`, reaches from
    /// the robot center along the unit direction `(nx, ny)`
    fn reach_along(case: &Case, heading: f64, (nx, ny): (f64, f64)) -> f64 {
        match &case.footprint {
            None => case.radius_m,
            Some(footprint) => {
                let (s, c) = heading.sin_cos();
                footprint
                    .effective_vertices()
                    .iter()
                    .map(|v| (v.x_m * c - v.y_m * s) * nx + (v.x_m * s + v.y_m * c) * ny)
                    .fold(f64::NEG_INFINITY, f64::max)
            }
        }
    }

    /// an end for a seeded plan: anywhere in the field, pressed into or
    /// parked short of an obstacle's side by up to 10 cm, near a wall, or
    /// inside an obstacle
    fn seeded_end(
        random: &mut Seeded,
        case: &Case,
        heading: f64,
        obstacles: &[&Obstacle],
        (lo, hi): (Point2d, Point2d),
    ) -> Point2d {
        let pick = random.next();
        if pick < 0.35 || obstacles.is_empty() {
            return Point2d::new(random.within(lo.x_m, hi.x_m), random.within(lo.y_m, hi.y_m));
        }
        let o = obstacles[(random.next() * obstacles.len() as f64) as usize % obstacles.len()];
        let ring = corners_of(&o.shape);
        if pick < 0.85 {
            // a side's foot, its outward normal, and a center as deep into the
            // obstacle as the draw gives, or as far short of it
            let n = ring.len();
            let i = (random.next() * n as f64) as usize % n;
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            let u = random.within(0.05, 0.95);
            let foot = Point2d::new(a.x_m + (b.x_m - a.x_m) * u, a.y_m + (b.y_m - a.y_m) * u);
            let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
            let length = dx.hypot(dy);
            let mean = ring
                .iter()
                .fold((0.0, 0.0), |(x, y), p| (x + p.x_m, y + p.y_m));
            let mean = Point2d::new(mean.0 / n as f64, mean.1 / n as f64);
            let mut normal = (dy / length, -dx / length);
            if (foot.x_m - mean.x_m) * normal.0 + (foot.y_m - mean.y_m) * normal.1 < 0.0 {
                normal = (-normal.0, -normal.1);
            }
            let reach = reach_along(case, heading, (-normal.0, -normal.1));
            let depth = random.within(-0.1, 0.1);
            return Point2d::new(
                foot.x_m + normal.0 * (reach - depth),
                foot.y_m + normal.1 * (reach - depth),
            );
        }
        if pick < 0.93 {
            // near a wall
            let along = random.next();
            let off = random.within(0.0, 0.8);
            return match (random.next() * 4.0) as usize {
                0 => Point2d::new(lo.x_m + off, lo.y_m + (hi.y_m - lo.y_m) * along),
                1 => Point2d::new(hi.x_m - off, lo.y_m + (hi.y_m - lo.y_m) * along),
                2 => Point2d::new(lo.x_m + (hi.x_m - lo.x_m) * along, lo.y_m + off),
                _ => Point2d::new(lo.x_m + (hi.x_m - lo.x_m) * along, hi.y_m - off),
            };
        }
        // inside, at a random blend of its corners
        let weights: Vec<f64> = ring.iter().map(|_| random.next() + 0.01).collect();
        let total: f64 = weights.iter().sum();
        let (x, y) = ring
            .iter()
            .zip(&weights)
            .fold((0.0, 0.0), |(x, y), (p, w)| (x + p.x_m * w, y + p.y_m * w));
        Point2d::new(x / total, y / total)
    }

    /// a seeded plan over `pack`: a point robot or a rectangle held, turning
    /// or facing its travel, with ends drawn by [`seeded_end`], at times
    /// across the field's middle, a custom keep-out round the start, and a
    /// cache
    fn seeded_case(random: &mut Seeded, pack: &GamePack) -> Case {
        let pi = std::f64::consts::PI;
        let (lo, hi) = pack.coordinate_bounds();
        let model = (random.next() * 4.0) as usize;
        let (footprint, radius_m, sweep, headings) = if model == 0 {
            (
                None,
                random.within(0.3, 0.75),
                SweepHeading::Travel,
                (0.0, 0.0),
            )
        } else {
            let footprint = rectangle(random.within(0.25, 0.5), random.within(0.25, 0.5));
            let radius = footprint.circumradius_m();
            let (a, b) = (random.within(-pi, pi), random.within(-pi, pi));
            let sweep = match model {
                1 => SweepHeading::Hold(a),
                2 => SweepHeading::Rotating {
                    start_rad: a,
                    targets_rad: vec![b],
                },
                _ => SweepHeading::Travel,
            };
            (
                Some(footprint),
                radius,
                sweep,
                (a, if model == 2 { b } else { a }),
            )
        };
        let mut case = Case {
            start: Point2d::new(0.0, 0.0),
            goal: Point2d::new(0.0, 0.0),
            radius_m,
            footprint,
            sweep,
            extra: Vec::new(),
            cached: random.next() < 0.25,
        };
        let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
        case.start = seeded_end(random, &case, headings.0, &hard, (lo, hi));
        case.goal = seeded_end(random, &case, headings.1, &hard, (lo, hi));
        // across the middle of the field, where the hub and its neighbours
        // wall one side from the other for a large robot
        if random.next() < 0.3 {
            let middle = 0.5 * (lo.x_m + hi.x_m);
            if (case.start.x_m - middle) * (case.goal.x_m - middle) > 0.0 {
                case.goal.x_m = 2.0 * middle - case.goal.x_m;
            }
        }
        if random.next() < 0.08 {
            let r = random.within(0.3, 1.2);
            case.extra.push(Obstacle {
                id: "keepout".into(),
                shape: Shape::Rectangle {
                    min: Point2d::new(case.start.x_m - r, case.start.y_m - r),
                    max: Point2d::new(case.start.x_m + r, case.start.y_m + r),
                },
                alliance: Alliance::Neutral,
                note: None,
            });
        }
        case
    }

    fn plan(pack: &GamePack, case: &Case, cache: Option<&PlanGraphCache>) -> Option<PlannedPath> {
        find_path_with_footprint_cached(
            pack,
            case.start,
            case.goal,
            Alliance::Blue,
            case.radius_m,
            0,
            0,
            &case.extra,
            &[],
            case.footprint.as_ref(),
            &case.sweep,
            cache,
        )
    }

    /// `count` seeded plans on each of the shipped and the Field pack, planned
    /// with the proofs and again in full ([`searching_in_full`]): every route,
    /// and every answer of no route, is the same to the bit, uncached and
    /// through a cache (the plan that enters a key and one that reads it).
    /// Returns how many plans the proofs answered and how many found no route.
    fn proofs_answer_as_the_search(count: usize, seed: u64) -> (usize, usize) {
        let packs = [
            repo_pack("assets/fields/rebuilt-2026.toml"),
            repo_pack("tests/fixtures/planning/fields/rebuilt2026Field.toml"),
        ];
        let mut random = Seeded(seed);
        let (mut proved, mut none) = (0, 0);
        for i in 0..count {
            let pack = &packs[i % packs.len()];
            let case = seeded_case(&mut random, pack);
            let full = searching_in_full(|| plan(pack, &case, None));
            let before = refusals();
            let fast = plan(pack, &case, None);
            let mut answered = refusals() > before;
            assert_eq!(
                bits(&fast),
                bits(&full),
                "case {i}: {:?} -> {:?}, radius {}, {:?}, extra {}",
                case.start,
                case.goal,
                case.radius_m,
                case.sweep,
                case.extra.len()
            );
            if case.cached {
                // the plan that enters the key, then one 1 nm away that reads it
                let cache = PlanGraphCache::new();
                let near = nudged(&case);
                for (run, case, full) in [
                    (0, &case, full.clone()),
                    (1, &near, searching_in_full(|| plan(pack, &near, None))),
                ] {
                    let before = refusals();
                    let cached = plan(pack, case, Some(&cache));
                    answered |= run == 0 && refusals() > before;
                    assert_eq!(
                        bits(&cached),
                        bits(&full),
                        "case {i}, cached run {run}: {:?} -> {:?}, {:?}",
                        case.start,
                        case.goal,
                        case.sweep
                    );
                    if run == 1 {
                        assert!(
                            refusals() == before || full.is_none(),
                            "case {i}: refused near"
                        );
                    }
                }
            }
            assert!(
                !answered || full.is_none(),
                "case {i}: a proof refused a route"
            );
            proved += usize::from(answered);
            none += usize::from(full.is_none());
        }
        (proved, none)
    }

    #[test]
    fn no_route_proofs_answer_as_the_full_search() {
        let (proved, none) = proofs_answer_as_the_search(2_000, 0x006e_6f72_6f75_7465);
        assert!(
            proved >= 300 && none >= proved,
            "{proved} plans proved, {none} with no route"
        );
    }

    /// [`no_route_proofs_answer_as_the_full_search`] over 20,000 plans:
    /// `cargo test --release -p tempo-core --lib no_route_proofs_at_scale --
    /// --ignored --nocapture`
    #[test]
    #[ignore]
    fn no_route_proofs_at_scale() {
        let (proved, none) = proofs_answer_as_the_search(20_000, 0x0073_6361_6c65);
        println!("{proved} plans proved to have no route, {none} with no route in full");
        assert!(proved >= 3_000);
    }

    /// the convex hulls the barriers' regions are made of are the hull of
    /// every sum of a part's corner and a body's, to the bit, whichever order
    /// rounding leaves the sums in
    #[test]
    fn a_region_s_hull_is_the_hull_of_every_sum() {
        let mut random = Seeded(0x6875_6c6c);
        for _ in 0..2_000 {
            let n = 3 + (random.next() * 6.0) as usize;
            let scale = [1.0, 1e-6, 1e3][(random.next() * 3.0) as usize % 3];
            let ring = |random: &mut Seeded, n: usize, scale: f64| -> Vec<Point2d> {
                let points = (0..n)
                    .map(|_| {
                        Point2d::new(
                            random.within(-1.0, 1.0) * scale,
                            random.within(-1.0, 1.0) * scale,
                        )
                    })
                    .collect();
                crate::field::convex_hull(points)
            };
            let part = ring(&mut random, n, 1.0);
            let body = ring(&mut random, 4 + n, scale);
            let shift = Point2d::new(random.within(-10.0, 10.0), random.within(-10.0, 10.0));
            let part: Vec<Point2d> = part
                .iter()
                .map(|p| Point2d::new(p.x_m + shift.x_m, p.y_m + shift.y_m))
                .collect();
            let all: Vec<Point2d> = part
                .iter()
                .flat_map(|p| {
                    body.iter()
                        .map(move |h| Point2d::new(p.x_m + h.x_m, p.y_m + h.y_m))
                })
                .collect();
            let mut sorted = body.clone();
            sorted.sort_unstable_by_key(|&p| crate::field::hull_sort_key(p));
            let expected = crate::field::convex_hull(all);
            let got = crate::visibility_graph::sum_hull(&part, &sorted);
            let key = |ring: &[Point2d]| -> Vec<(u64, u64)> {
                ring.iter()
                    .map(|p| (p.x_m.to_bits(), p.y_m.to_bits()))
                    .collect()
            };
            assert_eq!(key(&got), key(&expected));
        }
    }

    /// `case` with its start moved 1 nm, a plan the cache keeps no route for,
    /// which reads the key the first entered
    fn nudged(case: &Case) -> Case {
        Case {
            start: Point2d::new(case.start.x_m + 1e-9, case.start.y_m),
            goal: case.goal,
            radius_m: case.radius_m,
            footprint: case.footprint.clone(),
            sweep: case.sweep.clone(),
            extra: case.extra.clone(),
            cached: case.cached,
        }
    }

    /// `case` plans as in full uncached and through a cache, by the plan that
    /// enters its key and, from 1 nm away, by one that reads the key's barriers
    /// before it builds; returns the route
    fn plans_as_in_full(pack: &GamePack, case: &Case) -> Option<PlannedPath> {
        let full = searching_in_full(|| plan(pack, case, None));
        assert_eq!(bits(&plan(pack, case, None)), bits(&full), "uncached");
        let cache = PlanGraphCache::new();
        assert_eq!(
            bits(&plan(pack, case, Some(&cache))),
            bits(&full),
            "entering"
        );
        let near = nudged(case);
        assert_eq!(
            bits(&plan(pack, &near, Some(&cache))),
            bits(&searching_in_full(|| plan(pack, &near, None))),
            "reading"
        );
        full
    }

    /// a rectangle's lowest and highest corner
    type Bar = ((f64, f64), (f64, f64));

    /// a pack of the given obstacles in a 10 m by 8 m field
    fn bars_pack(obstacles: &[Bar]) -> GamePack {
        let mut text = String::from(
            "[meta]\nname = \"Bars\"\nyear = 2026\nversion = 1\n[field]\nlengthM = 10.0\n\
             widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n",
        );
        for (i, ((x0, y0), (x1, y1))) in obstacles.iter().enumerate() {
            text.push_str(&format!(
                "[[obstacles]]\nid = \"bar{i}\"\nshape = \"rectangle\"\nminM = [{x0}, {y0}]\nmaxM = [{x1}, {y1}]\n"
            ));
        }
        parse_game_pack(&text).expect("bars pack parses")
    }

    /// a bar from the top wall stops 0.5 m short of the bottom one, near
    /// enough that the corner nodes under it of a 0.3 m point robot, which keep
    /// the radius off the wall, stand too near the bar to pass it. A start
    /// 0.1 m off the bottom wall enables the wall-band nodes that stand as
    /// near the wall, and the robot passes under the bar: the box every node
    /// stands in reaches down to the start, and the bar's barrier region,
    /// which reaches past the corner nodes' bound but not past the start's,
    /// walls nothing. A start higher up has no route, which the barriers
    /// prove.
    #[test]
    fn a_gap_only_wall_band_nodes_pass_is_not_walled() {
        let pack = bars_pack(&[((4.9, 0.5), (5.1, 8.0))]);
        let point = |start: Point2d, goal: Point2d| Case {
            start,
            goal,
            radius_m: 0.3,
            footprint: None,
            sweep: SweepHeading::Travel,
            extra: Vec::new(),
            cached: false,
        };
        let low = point(Point2d::new(2.0, 0.1), Point2d::new(8.0, 3.0));
        assert!(
            plans_as_in_full(&pack, &low).is_some(),
            "the robot passes under the bar"
        );
        let high = point(Point2d::new(2.0, 4.0), Point2d::new(8.0, 3.0));
        let before = refusals();
        assert!(plan(&pack, &high, None).is_none());
        assert!(refusals() > before, "the barriers prove it");
        assert!(searching_in_full(|| plan(&pack, &high, None)).is_none());
    }

    /// two blocks span the field from wall to wall but for a gap 0.775 m high
    /// between them, which a 0.8 m square held square passes only pressed 2.5
    /// cm or more into the lower one, as its start stands, 3 cm deep: it slides
    /// along the lower block's top through the gap, its contact run as deep as
    /// the start.
    /// The lower block's region for this plan is the centers at which the
    /// square reaches deeper than that run may, which the gap's centers do not,
    /// so the barriers wall nothing and the plan routes as in full. A start
    /// that is not parked has no route, which they prove.
    #[test]
    fn a_contact_run_through_a_gap_is_not_walled() {
        let pack = bars_pack(&[((4.0, 0.0), (6.0, 4.0)), ((4.0, 4.775), (6.0, 8.0))]);
        let square = rectangle(0.4, 0.4);
        let held = |start: Point2d, goal: Point2d| Case {
            start,
            goal,
            radius_m: square.circumradius_m(),
            footprint: Some(square.clone()),
            sweep: SweepHeading::Hold(0.0),
            extra: Vec::new(),
            cached: false,
        };
        let pressed = held(Point2d::new(4.5, 4.37), Point2d::new(8.0, 6.0));
        assert!(
            plans_as_in_full(&pack, &pressed).is_some(),
            "the square slides out through the gap"
        );
        let free = held(Point2d::new(2.0, 6.0), Point2d::new(8.0, 6.0));
        let before = refusals();
        assert!(plan(&pack, &free, None).is_none());
        assert!(refusals() > before, "the barriers prove it");
        assert!(searching_in_full(|| plan(&pack, &free, None)).is_none());
    }

    /// the sets a plan with no cache reads before it makes its barriers
    /// hold the barriers' regions: on 4,000 seeded plans, whatever the
    /// barriers wall apart, with or without the regions of obstacles an
    /// end is parked against, the sets may wall too
    /// ([`crate::visibility_graph::PlanSweep::may_be_walled`]), and they
    /// leave joined a share of the plans the barriers do not wall
    #[test]
    fn the_sets_read_before_the_barriers_hold_every_wall() {
        let packs = [
            repo_pack("assets/fields/rebuilt-2026.toml"),
            repo_pack("tests/fixtures/planning/fields/rebuilt2026Field.toml"),
        ];
        let mut random = Seeded(0x0073_6574_7320);
        let (mut walled, mut joined, mut spared) = (0, 0, 0);
        for i in 0..4_000 {
            let pack = &packs[i % packs.len()];
            let case = seeded_case(&mut random, pack);
            let (mut hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
            let extra_from = hard.len();
            hard.extend(case.extra.iter());
            let escapable: Vec<usize> = (extra_from..hard.len()).collect();
            let plan = crate::visibility_graph::PlanSweep::new(
                case.start,
                case.goal,
                &hard,
                case.radius_m,
                case.footprint.as_ref(),
                &case.sweep,
                &escapable,
                None,
            );
            let bounds = pack.coordinate_bounds();
            let Some(barriers) = crate::visibility_graph::Barriers::new(&hard, &plan.ctx, bounds)
            else {
                continue;
            };
            let inner = plan
                .ctx
                .node_box(bounds, [case.start, case.goal], case.radius_m);
            let parked = plan.parked_depths(&hard);
            for parked in [&parked[..], &[]] {
                let by_barriers = barriers.separate_within(
                    case.start,
                    case.goal,
                    |k| plan.lets_end_in(k),
                    parked,
                    inner,
                );
                let may = plan.may_be_walled(&hard, bounds, parked, inner);
                assert!(
                    may || !by_barriers,
                    "case {i}: {:?} -> {:?}, {:?}, parked {parked:?}",
                    case.start,
                    case.goal,
                    case.sweep
                );
                walled += usize::from(by_barriers);
                joined += usize::from(!by_barriers);
                spared += usize::from(!may);
            }
        }
        assert!(
            walled >= 200 && spared * 2 >= joined,
            "{walled} walled, {spared} of {joined} spared"
        );
    }

    /// the plan of [`a_contact_run_through_a_gap_is_not_walled`] asked of
    /// its barriers directly: with each block its start is parked against,
    /// the lower pressed 3 cm into, kept as a region of the centers deeper
    /// than its edges may go, the gap stays open; the blocks kept whole wall
    /// it shut, and left out they wall nothing
    #[test]
    fn a_parked_block_s_region_leaves_its_contact_run_open() {
        let pack = bars_pack(&[((4.0, 0.0), (6.0, 4.0)), ((4.0, 4.775), (6.0, 8.0))]);
        let square = rectangle(0.4, 0.4);
        let sweep = SweepHeading::Hold(0.0);
        let (start, goal) = (Point2d::new(4.5, 4.37), Point2d::new(8.0, 6.0));
        let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
        let plan = crate::visibility_graph::PlanSweep::new(
            start,
            goal,
            &hard,
            square.circumradius_m(),
            Some(&square),
            &sweep,
            &[],
            None,
        );
        let bounds = pack.coordinate_bounds();
        let barriers = crate::visibility_graph::Barriers::new(&hard, &plan.ctx, bounds)
            .expect("a square's barriers");
        let inner = plan
            .ctx
            .node_box(bounds, [start, goal], square.circumradius_m());
        let parked = plan.parked_depths(&hard);
        // the upper block, 5 mm clear of the start, is parked against too,
        // at no depth
        assert_eq!(parked.iter().map(|&(k, _)| k).collect::<Vec<_>>(), [0, 1]);
        assert!((parked[0].1 - 0.033).abs() < 1e-6, "{parked:?}");
        assert!((parked[1].1 - 0.003).abs() < 1e-6, "{parked:?}");
        let parked_in = |k: usize| plan.lets_end_in(k);
        assert!(!barriers.separate_within(start, goal, parked_in, &parked, inner));
        assert!(barriers.separate_within(start, goal, |_| false, &[], inner));
        assert!(!barriers.separate_within(start, goal, parked_in, &[], inner));
    }

    /// a start deep inside a block finds no route, uncached, before any build;
    /// one inside a custom keep-out, which it may leave, routes as in full
    #[test]
    fn an_uncached_start_deep_inside_finds_no_route_before_its_build() {
        let pack = bars_pack(&[((4.0, 3.0), (6.0, 5.0))]);
        let case = |start: Point2d, extra: Vec<Obstacle>| Case {
            start,
            goal: Point2d::new(8.0, 4.0),
            radius_m: 0.3,
            footprint: None,
            sweep: SweepHeading::Travel,
            extra,
            cached: false,
        };
        let inside = case(Point2d::new(5.0, 4.0), Vec::new());
        let before = refusals();
        assert!(plan(&pack, &inside, None).is_none());
        assert_eq!(refusals(), before + 1);
        assert!(searching_in_full(|| plan(&pack, &inside, None)).is_none());
        let keepout = Obstacle {
            id: "keepout".into(),
            shape: Shape::Rectangle {
                min: Point2d::new(1.0, 3.0),
                max: Point2d::new(3.0, 5.0),
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let leaving = case(Point2d::new(2.0, 4.0), vec![keepout]);
        assert!(
            plans_as_in_full(&pack, &leaving).is_some(),
            "a start may leave a keep-out it stands in"
        );
    }
}
