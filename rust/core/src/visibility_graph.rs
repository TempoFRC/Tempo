// visibility_graph: build a graph of "which points can see each other."
//
// in a world of polygonal obstacles, the shortest path from A to B either
// goes directly or passes through a sequence of obstacle corners. Nodes are
// the start, the end and the nodes around each obstacle corner (the inflated
// corner, and two bevel nodes at a corner sharper than 60 degrees); an edge
// joins two nodes with clear line of sight; the shortest path through that
// graph is the shortest obstacle-avoiding path through the field. A start
// or goal parked in an obstacle's clearance band leaves it by edges that
// come no closer to the obstacle than it stands. A plan that finds no route
// tries once more with arc nodes around corners whose own node is unusable
// and with slide-out nodes for a parked start or goal.
//
// this module is O(n^2) in the number of nodes. An FRC field yields a few
// dozen obstacle corners and a dense graph (degree in the high teens), fast
// enough to rebuild every plan; the baked corner subgraph (PlanGraphCache)
// removes the corner-sweep cost, leaving the two endpoint rows per plan.
// Searching the graph is `pathfinding`'s job. A circle is approximated by
// sampled ring points (see `expand_circle`). Nothing here accounts for
// velocity or timing.

use crate::field::{Alliance, GamePack, Obstacle, Point2d, RobotFootprint, Shape};
use crate::geometry::{
    corner_arc_nodes, corner_arc_pieces, corner_nodes, corner_turn, distance,
    distance_point_to_segment, inflate_corner, lower, point_in_polygon, point_in_shape,
    point_strictly_inside, segment_crosses_shape, segment_crosses_shape_leaving_boundary,
    segments_intersect, upper,
};
use crate::pathfinding::plan_probe;
use crate::portable_math::PortableMath;

// public types

/// the static portion of a visibility graph: obstacle-corner nodes and the
/// corner<->corner edge lists (final-graph indices, 2 and up). A pure function
/// of the world, obstacles, robot radius/footprint, keep-in, and reusable
/// across every plan over that world; see
/// [`VisibilityGraph::build_from_obstacles_prefab`].
#[derive(Debug, Clone, Default)]
pub(crate) struct CornerSubgraph {
    pub(crate) corners: Vec<Point2d>,
    /// each corner's edges to the corners after it, shared by the unbaked
    /// extensions made over these corners ([`Self::extend`])
    pub(crate) adjacency: std::sync::Arc<Vec<Vec<(usize, f64)>>>,
    /// each corner's [`band_masks`] entry, or empty when the build had none.
    pub(crate) bands: Vec<u64>,
    /// the corners of each retry over these ([`VisibilityGraph::retry_corners`]),
    /// made by the first plan over this subgraph that gets that far, and
    /// kept by a background bake that plan starts ([`RetryBakes`]): with the
    /// arc nodes, then also the wall-band candidates, then also the outline
    /// corners. A plan reads each slot through [`Self::kept`], and takes
    /// its corners only where a bake for the plan's inputs to the bit kept
    /// them ([`VisibilityGraph::retry_corners`]).
    pub(crate) arcs: Kept<CornerSubgraph>,
    pub(crate) walls: Kept<CornerSubgraph>,
    pub(crate) outline: Kept<CornerSubgraph>,
    /// the wall-band candidates ([`wall_band_candidates`]), found once
    pub(crate) wall_candidates: Kept<Vec<Point2d>>,
    /// where in `corners` the wall-band candidates stand
    /// ([`wall_band_candidates`]), which a plan's ends enable or leave out
    pub(crate) walls_at: std::ops::Range<usize>,
    /// how many of `corners`, from the first, the corners these extend
    /// ([`Self::extend`]) hold; zero for corners that extend none
    pub(crate) extends: usize,
    /// how many of `corners`, from the first, carry every row: the pairs of
    /// the corners after them are swept as a plan comes to need them, as
    /// the pairs of a plan's own nodes are ([`EdgeRules::settle`])
    pub(crate) baked: usize,
    /// whether the retries' corners over these are added unswept
    /// ([`Self::baked`]): for corners baked for one plan alone, whose
    /// retries no later plan reuses
    pub(crate) lazy: bool,
    /// the retry corners plans over these made for themselves, which a
    /// background bake keeps here ([`RetryBakes`])
    pub(crate) retry_bakes: RetryBakes,
    /// the retry corners a route's warm-up baked ahead of any plan, for the
    /// plans whose inputs match its to the bit ([`WarmRetries`])
    pub(crate) warm: WarmRetries,
    /// by obstacle index, the convex pieces of each polygon a plan over
    /// these corners read ([`SweepCtx::convex_pieces_of`]): the shapes
    /// swept, then the authored outlines behind stand-ins. They depend on
    /// the obstacles alone, and a later plan of the key takes them from
    /// here ([`SweepCtx::seed_pieces`]).
    pub(crate) pieces: std::sync::Arc<std::sync::Mutex<[Vec<Option<PolygonPieces>>; 2]>>,
    /// what walls this key's plans apart ([`Barriers`]), made by its bake or
    /// the first plan that reads it; `None` inside for a body too thin to
    /// read
    pub(crate) barriers: Kept<Option<Barriers>>,
    /// [`Self::joined_corners`], made the first time a plan asks
    joined: std::sync::OnceLock<Vec<u32>>,
    /// names these corners in the questions a planning job's runs share
    /// about their kept slots ([`Self::kept`])
    serial: Serial,
}

/// A number unique to one [`CornerSubgraph`] in the process: a clone takes
/// a new one, so no two subgraphs ever share it, live or freed.
pub(crate) struct Serial(u64);

impl Default for Serial {
    fn default() -> Self {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        Serial(NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed))
    }
}

impl Clone for Serial {
    fn clone(&self) -> Self {
        Serial::default()
    }
}

impl std::fmt::Debug for Serial {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Serial")
    }
}

/// A read of one kept slot of a [`CornerSubgraph`], as the runs of one
/// planning job share it ([`crate::worker_pool::shared_answer`]): the
/// subgraph's serial, the slot ([`RetryBakes`]' bit,
/// [`KeptSlot::WALL_CANDIDATES`] or [`KeptSlot::BARRIERS`]), and whether it
/// is the read that offers a value made for the empty slot.
#[derive(PartialEq)]
struct KeptSlot {
    corners: u64,
    slot: u8,
    offer: bool,
}

impl KeptSlot {
    const WALL_CANDIDATES: u8 = 8;
    const BARRIERS: u8 = 16;
    /// added to a slot's bit for the slot of the same name in a warm-up's
    /// set ([`WarmSlots`])
    const WARM: u8 = 32;
}

/// whether a plan that gets to a retry bakes its corners onto its key's
/// entry ([`VisibilityGraph::retry_corners`]). Elsewhere a plan adds the
/// corners it needs for itself, sweeps only what its search needs, and asks
/// a background thread to bake them for the plans after it
/// ([`RetryBakes`]): a key a single plan reaches the retries of, such as a
/// replan's at the heading the robot stands at, is never swept whole.
/// wasm32 has no background thread, and a plan there keeps what it bakes
/// for the plans after it.
const PLANS_BAKE_RETRIES: bool = cfg!(target_arch = "wasm32");

#[cfg(test)]
thread_local! {
    /// the retry stages plans on this thread made for themselves, finding
    /// neither a slot nor a warm set that held them
    /// ([`VisibilityGraph::retry_corners`])
    pub(crate) static RETRY_CORNERS_MADE: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// The retry corners of an entry ([`CornerSubgraph::arcs`],
/// [`CornerSubgraph::walls`], [`CornerSubgraph::outline`]) that plans made
/// for themselves, by bit ([`RetryBakes::ARCS`], [`RetryBakes::WALLS`],
/// [`RetryBakes::OUTLINE`]), and those a bake was started for. Only a key
/// some plan needed the retries of is baked, and each slot once.
#[derive(Debug, Default)]
pub(crate) struct RetryBakes {
    wanted: std::sync::atomic::AtomicU8,
    claimed: std::sync::atomic::AtomicU8,
}

impl Clone for RetryBakes {
    fn clone(&self) -> Self {
        use std::sync::atomic::{AtomicU8, Ordering};
        RetryBakes {
            wanted: AtomicU8::new(self.wanted.load(Ordering::Relaxed)),
            claimed: AtomicU8::new(self.claimed.load(Ordering::Relaxed)),
        }
    }
}

impl RetryBakes {
    pub(crate) const ARCS: u8 = 1;
    pub(crate) const WALLS: u8 = 2;
    pub(crate) const OUTLINE: u8 = 4;

    /// record that a plan made slot `bit` for itself
    fn want(&self, bit: u8) {
        self.wanted
            .fetch_or(bit, std::sync::atomic::Ordering::Relaxed);
    }

    /// forget the bakes started, so the next plan that wants a slot bakes
    /// it, for a test that bakes an entry's slots at a heading of its choice
    #[cfg(test)]
    pub(crate) fn unclaim(&self) {
        self.claimed.store(0, std::sync::atomic::Ordering::Relaxed);
    }

    /// the slots plans wanted that no bake was started for, now claimed by
    /// the caller's bake
    pub(crate) fn claim(&self) -> u8 {
        use std::sync::atomic::Ordering;
        let wanted = self.wanted.load(Ordering::Relaxed);
        wanted & !self.claimed.fetch_or(wanted, Ordering::Relaxed)
    }

    /// hand back the claim on `slots` of a bake that stopped before it
    /// kept them, so the next plan that wants them starts a bake
    pub(crate) fn release(&self, slots: u8) {
        self.claimed
            .fetch_and(!slots, std::sync::atomic::Ordering::Relaxed);
    }
}

/// The plan inputs retry corners were baked for, every number to the bit:
/// a plan's cache key's words and its custom obstacles
/// ([`crate::pathfinding`]'s `GraphKeyRef::exact`). A key matches an entry
/// within its heading tolerance, and two headings a fraction of a
/// microradian apart can make different retry corners, so only a plan with
/// these inputs reads the corners a warm-up baked for them ([`WarmRetries`]).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct RetryInputs {
    pub(crate) words: Vec<u64>,
    pub(crate) extras: Vec<Obstacle>,
}

/// One set of retry corners over a [`CornerSubgraph`]: the corners a plan
/// with `inputs` that found every retry slot empty would make
/// ([`VisibilityGraph::retry_corners`]), each swept whole
/// ([`VisibilityGraph::bake_warm_retries`]). Each extends the one before,
/// the walls also the candidates, as the entry's own slots do.
#[derive(Debug)]
pub(crate) struct WarmSlots {
    inputs: RetryInputs,
    arcs: Kept<CornerSubgraph>,
    candidates: Kept<Vec<Point2d>>,
    walls: Kept<CornerSubgraph>,
    outline: Kept<CornerSubgraph>,
    /// A single construction worker fills this exact set at a time.
    baking: std::sync::Mutex<()>,
}

/// The retry corners baked onto a [`CornerSubgraph`] for one plan's inputs
/// to the bit, a set for each ([`WarmSlots`]): a route's warm-up's, ahead
/// of any plan, and those a plan's bake made over corners of the set
/// ([`VisibilityGraph::bake_retry_slots`]), which are the same. The entry's
/// own slots fill only as a plan without a warm-up fills them, so a plan
/// reads what it would read had no warm-up run: a plan whose inputs match a
/// set's to the bit and finds an entry slot empty takes the set's corners
/// for that slot, which are the corners it would make for itself, where the
/// slots that slot extends are the set's too. Every other plan makes its
/// own. A clone starts with no set, and a subgraph holds at most
/// [`WarmRetries::SETS`].
#[derive(Default)]
pub(crate) struct WarmRetries(std::sync::Mutex<Vec<std::sync::Arc<WarmSlots>>>);

impl Clone for WarmRetries {
    fn clone(&self) -> Self {
        WarmRetries::default()
    }
}

impl std::fmt::Debug for WarmRetries {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let sets = crate::pathfinding::lock_if_free(&self.0).map(|sets| sets.len());
        write!(f, "WarmRetries({sets:?})")
    }
}

impl WarmRetries {
    /// the sets one subgraph holds: a route's legs over one key share its
    /// heading, so a warm-up's set is a route's, and a plan's bake bakes
    /// each slot of the subgraph once ([`RetryBakes`]), so it enters at
    /// most one set of its own
    const SETS: usize = 8;

    /// the set baked for `inputs`, if one is and no other thread holds the
    /// sets; `inputs` is made only when some set is
    pub(crate) fn find(
        &self,
        inputs: impl FnOnce() -> RetryInputs,
    ) -> Option<std::sync::Arc<WarmSlots>> {
        let sets = crate::pathfinding::lock_if_free(&self.0)?;
        if sets.is_empty() {
            return None;
        }
        let inputs = inputs();
        sets.iter()
            .find(|set| set.inputs == inputs)
            .map(std::sync::Arc::clone)
    }

    /// the set for `inputs`, entered empty if there is none; none once the
    /// subgraph holds [`Self::SETS`]
    pub(crate) fn set_for(&self, inputs: RetryInputs) -> Option<std::sync::Arc<WarmSlots>> {
        let mut sets = self.0.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(set) = sets.iter().find(|set| set.inputs == inputs) {
            return Some(std::sync::Arc::clone(set));
        }
        if sets.len() >= Self::SETS {
            return None;
        }
        let set = std::sync::Arc::new(WarmSlots {
            inputs,
            arcs: Kept::default(),
            candidates: Kept::default(),
            walls: Kept::default(),
            outline: Kept::default(),
            baking: std::sync::Mutex::new(()),
        });
        sets.push(std::sync::Arc::clone(&set));
        Some(set)
    }

    /// Whether a construction bake has kept the first retry.
    #[cfg(test)]
    pub(crate) fn any_arcs(&self) -> bool {
        let sets = self.0.lock().unwrap_or_else(|e| e.into_inner());
        sets.iter().any(|set| set.arcs.get().is_some())
    }

    /// whether some set holds its outline corners, the last slot baked
    #[cfg(test)]
    pub(crate) fn any_outline(&self) -> bool {
        let sets = self.0.lock().unwrap_or_else(|e| e.into_inner());
        sets.iter().any(|set| set.outline.get().is_some())
    }
}

/// whether two point lists are the same to the bit
fn same_points(a: &[Point2d], b: &[Point2d]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(p, q)| p.x_m.to_bits() == q.x_m.to_bits() && p.y_m.to_bits() == q.y_m.to_bits())
}

/// what a plan's retry after a failed first build adds to its corners, in
/// the order the retries are made: each only when the one before finds no
/// route.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Retry {
    /// the arc nodes of corners that lost their own node
    /// ([`append_corner_arcs`])
    Arcs,
    /// those and the plan's wall-band nodes ([`wall_band_nodes`]) and
    /// slide-out nodes ([`slide_out_nodes`])
    Slides,
    /// those, the parked ends' contact nodes ([`contact_nodes`]) and a held
    /// or rotating outline's corners ([`outline_corners`])
    Contact,
}

/// a value made once, and kept for every plan over the same corners, on any
/// thread. Nothing waits on it: a reader that finds the slot empty, or held
/// for the moment it takes another thread to store its copy, makes the value
/// itself. The corners are a cache entry's, which every plan of a key within
/// its heading tolerance reads, and a maker sweeps at its own heading, so two
/// makers a fraction of a microradian apart can keep different bits: the
/// outline corners of a held outline turn with it. A planning job's runs
/// therefore read a slot as the job's first run read it
/// ([`CornerSubgraph::kept`]).
pub(crate) struct Kept<T>(std::sync::Mutex<Option<std::sync::Arc<T>>>);

impl<T> Default for Kept<T> {
    fn default() -> Self {
        Kept(std::sync::Mutex::new(None))
    }
}

impl<T> Clone for Kept<T> {
    fn clone(&self) -> Self {
        Kept(std::sync::Mutex::new(self.get()))
    }
}

impl<T> std::fmt::Debug for Kept<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.get().is_some() {
            "Kept(made)"
        } else {
            "Kept(empty)"
        })
    }
}

impl<T> Kept<T> {
    /// the value kept, if one is and the slot is free
    pub(crate) fn get(&self) -> Option<std::sync::Arc<T>> {
        crate::pathfinding::lock_if_free(&self.0).and_then(|kept| kept.clone())
    }

    /// the value kept, if one is; an error while another thread holds the
    /// slot
    fn peek(&self) -> Result<Option<std::sync::Arc<T>>, ()> {
        match self.0.try_lock() {
            Ok(kept) => Ok(kept.clone()),
            Err(std::sync::TryLockError::Poisoned(kept)) => Ok(kept.into_inner().clone()),
            Err(std::sync::TryLockError::WouldBlock) => Err(()),
        }
    }

    /// the value kept, else `make`'s, kept for later readers unless the
    /// slot is held at the moment it is made
    pub(crate) fn get_or_make(&self, make: impl FnOnce() -> T) -> std::sync::Arc<T> {
        self.get().unwrap_or_else(|| self.offer(make()))
    }

    /// keep `made` unless the slot holds a value or is held at the moment,
    /// and return the value kept, else `made`
    fn offer(&self, made: T) -> std::sync::Arc<T> {
        self.keep(std::sync::Arc::new(made))
    }

    /// [`Self::keep`] that waits for the slot: a holder only clones the
    /// value kept, so the wait is short, and a bake that lost its place to
    /// one would leave its asking plan's inputs with no corners of their
    /// own to take for as long as the entry lives
    fn keep_waiting(&self, made: std::sync::Arc<T>) -> std::sync::Arc<T> {
        let mut slot = self.0.lock().unwrap_or_else(|held| held.into_inner());
        std::sync::Arc::clone(slot.get_or_insert(made))
    }

    /// [`Self::offer`] for a value already shared
    fn keep(&self, made: std::sync::Arc<T>) -> std::sync::Arc<T> {
        match crate::pathfinding::lock_if_free(&self.0) {
            Some(mut slot) => std::sync::Arc::clone(slot.get_or_insert(made)),
            None => made,
        }
    }
}

/// The retry corners a bake kept that are the corners its asking plan's
/// inputs make, by subgraph serial, slot and address
/// ([`VisibilityGraph::bake_retry_slots`]).
pub(crate) type BakeKept = std::sync::Mutex<Vec<(u64, u8, usize)>>;

/// Whether each kept slot a plan used still keeps what it used
/// ([`crate::pathfinding::PlanGraphCache::reads_stand`]): `used` gives each
/// slot's subgraph serial, the slot, and the value used by address, none
/// where the plan made its own and kept none. Only the subgraphs `held`
/// reaches are shared: those and the subgraphs their retry slots keep. A
/// slot of any other subgraph was the plan's own, which no other plan
/// writes. A slot that keeps nothing stands for a plan that read it empty,
/// and one that keeps a value stands only for the plan that used that value,
/// or for one whose own retry bake kept it (`own_bakes`), or one a bake for
/// the plan's inputs to the bit kept, which the key's set for those inputs
/// keeps too ([`WarmRetries`]): those are the corners the plan made for
/// itself, swept, over which it routes as it did.
/// Returns `Err(())` while another thread holds a slot or a warm set.
pub(crate) fn slots_stand(
    held: &[(std::sync::Arc<CornerSubgraph>, RetryInputs)],
    used: &[(u64, u8, Option<usize>)],
    own_bakes: &[(u64, u8, usize)],
) -> Result<bool, ()> {
    if used.is_empty() {
        return Ok(true);
    }
    let mut shared: Vec<std::sync::Arc<CornerSubgraph>> = held
        .iter()
        .map(|(graph, _)| std::sync::Arc::clone(graph))
        .collect();
    let mut i = 0;
    while i < shared.len() {
        let subgraph = std::sync::Arc::clone(&shared[i]);
        for slot in [&subgraph.arcs, &subgraph.walls, &subgraph.outline] {
            match slot.peek() {
                Ok(Some(kept)) => {
                    if !shared
                        .iter()
                        .any(|known| std::sync::Arc::ptr_eq(known, &kept))
                    {
                        shared.push(kept);
                    }
                }
                Ok(None) => {}
                Err(()) => return Err(()),
            }
        }
        i += 1;
    }
    for &(corners, slot, value) in used {
        let Some(subgraph) = shared.iter().find(|known| known.serial.0 == corners) else {
            continue;
        };
        let Some(live) = subgraph.peek_slot(slot)? else {
            continue;
        };
        if value == Some(live) || own_bakes.contains(&(corners, slot, live)) {
            continue;
        }
        let mut own = false;
        for (graph, inputs) in held {
            if graph.serial.0 == corners && graph.baked_for(inputs, slot, live)? {
                own = true;
                break;
            }
        }
        if !own {
            return Ok(false);
        }
    }
    Ok(true)
}

/// a corner in no group of [`CornerSubgraph::joined_corners`]
const NO_GROUP: u32 = u32::MAX;

impl CornerSubgraph {
    /// By corner, the group of baked corners it is joined to by edges driven
    /// both ways, [`NO_GROUP`] for a corner past the baked ones or a
    /// wall-band candidate, which a plan's ends may leave out.
    fn joined_corners(&self) -> &[u32] {
        self.joined.get_or_init(|| {
            fn root(parent: &mut [u32], mut k: u32) -> u32 {
                while parent[k as usize] != k {
                    parent[k as usize] = parent[parent[k as usize] as usize];
                    k = parent[k as usize];
                }
                k
            }
            let n = self.corners.len();
            let usable = |k: usize| k < self.baked && !self.walls_at.contains(&k);
            let mut parent: Vec<u32> = (0..n as u32).collect();
            for (k, row) in self.adjacency.iter().enumerate().take(n) {
                if !usable(k) {
                    continue;
                }
                for &(node, _) in row {
                    let Some(other) = node.checked_sub(2).filter(|&j| j > k && j < n) else {
                        continue;
                    };
                    // rows ascend by node
                    if usable(other)
                        && self.adjacency[other]
                            .binary_search_by_key(&(k + 2), |&(j, _)| j)
                            .is_ok()
                    {
                        let (a, b) = (root(&mut parent, k as u32), root(&mut parent, other as u32));
                        parent[a as usize] = b;
                    }
                }
            }
            (0..n)
                .map(|k| {
                    if usable(k) {
                        root(&mut parent, k as u32)
                    } else {
                        NO_GROUP
                    }
                })
                .collect()
        })
    }

    /// a subgraph of these corners and their edges, with none of what plans
    /// over these have kept for their own inputs
    pub(crate) fn same_corners(&self) -> CornerSubgraph {
        CornerSubgraph {
            corners: self.corners.clone(),
            adjacency: std::sync::Arc::clone(&self.adjacency),
            bands: self.bands.clone(),
            walls_at: self.walls_at.clone(),
            extends: self.extends,
            baked: self.baked,
            lazy: self.lazy,
            joined: self.joined.clone(),
            ..CornerSubgraph::default()
        }
    }

    /// the value kept in `slot`, one of these corners' own, which `which`
    /// names ([`KeptSlot`]). Every run of one planning job reads what its
    /// first run read ([`crate::worker_pool::shared_answer`]), so a run made
    /// again builds over the same retry corners though a plan at another
    /// heading within the key's tolerance has filled the slot since.
    fn kept<T: Send + Sync + 'static>(
        &self,
        slot: &Kept<T>,
        which: u8,
    ) -> Option<std::sync::Arc<T>> {
        let kept = crate::worker_pool::shared_answer(
            || KeptSlot {
                corners: self.serial.0,
                slot: which,
                offer: false,
            },
            || slot.get(),
        );
        self.note_slot(which, kept.as_ref(), false);
        kept
    }

    /// record a read of slot `which` as `value` for [`crate::pathfinding::CacheReads`]:
    /// a warm-up's set's slot is left out, as only a plan of the set's inputs to
    /// the bit reads it, and its values are the ones that plan would make
    fn note_slot<T>(&self, which: u8, value: Option<&std::sync::Arc<T>>, offered: bool) {
        if which & KeptSlot::WARM == 0 {
            crate::pathfinding::note_slot(
                self.serial.0,
                which,
                value.map(|value| std::sync::Arc::as_ptr(value) as *const () as usize),
                offered,
            );
        }
    }

    /// whether these corners and `other` are the same graph to the bit: the
    /// corners, every edge and its length, the band masks and the extents;
    /// what each keeps for later plans plays no part
    pub(crate) fn same_bits(&self, other: &CornerSubgraph) -> bool {
        same_points(&self.corners, &other.corners)
            && self.adjacency.len() == other.adjacency.len()
            && self
                .adjacency
                .iter()
                .zip(other.adjacency.iter())
                .all(|(a, b)| {
                    a.len() == b.len()
                        && a.iter()
                            .zip(b)
                            .all(|((i, d), (j, e))| i == j && d.to_bits() == e.to_bits())
                })
            && self.bands == other.bands
            && self.walls_at == other.walls_at
            && self.extends == other.extends
            && self.baked == other.baked
            && self.lazy == other.lazy
    }

    /// whether the retry corners at `address` in slot `which` of these
    /// corners are the ones a bake for `inputs` kept, which these corners'
    /// set for `inputs` keeps too ([`WarmRetries`])
    fn baked_for(&self, inputs: &RetryInputs, which: u8, address: usize) -> Result<bool, ()> {
        let sets = crate::pathfinding::lock_if_free(&self.warm.0).ok_or(())?;
        let set = sets.iter().find(|set| set.inputs == *inputs).cloned();
        drop(sets);
        let Some(set) = set else {
            return Ok(false);
        };
        let slot = match which {
            RetryBakes::ARCS => &set.arcs,
            RetryBakes::WALLS => &set.walls,
            RetryBakes::OUTLINE => &set.outline,
            _ => return Ok(false),
        };
        Ok(slot
            .peek()?
            .is_some_and(|kept| std::sync::Arc::as_ptr(&kept) as usize == address))
    }

    /// what slot `which` of these corners keeps now, by address; an error
    /// for a slot another thread holds at the moment, or no slot of these
    /// corners' own
    fn peek_slot(&self, which: u8) -> Result<Option<usize>, ()> {
        fn address<T>(slot: &Kept<T>) -> Result<Option<usize>, ()> {
            slot.peek()
                .map(|kept| kept.map(|kept| std::sync::Arc::as_ptr(&kept) as *const () as usize))
        }
        match which {
            RetryBakes::ARCS => address(&self.arcs),
            RetryBakes::WALLS => address(&self.walls),
            RetryBakes::OUTLINE => address(&self.outline),
            KeptSlot::WALL_CANDIDATES => address(&self.wall_candidates),
            KeptSlot::BARRIERS => address(&self.barriers),
            _ => Err(()),
        }
    }

    /// the key's barriers ([`Barriers`]), else `make`'s, read as
    /// [`Self::kept_or_make`] reads a slot: a barrier's region depends on the
    /// body at the heading of the plan that made it, so a run made again
    /// reads the barriers its first run read
    pub(crate) fn barriers_or_make(
        &self,
        make: impl FnOnce() -> Option<Barriers>,
    ) -> std::sync::Arc<Option<Barriers>> {
        self.kept_or_make(&self.barriers, KeptSlot::BARRIERS, make)
    }

    /// [`Kept::get_or_make`] for `slot`, one of these corners' own, read as
    /// [`Self::kept`] reads it, the value it keeps or returns included.
    fn kept_or_make<T: Send + Sync + 'static>(
        &self,
        slot: &Kept<T>,
        which: u8,
        make: impl FnOnce() -> T,
    ) -> std::sync::Arc<T> {
        if let Some(kept) = self.kept(slot, which) {
            return kept;
        }
        let made = make();
        let kept = crate::worker_pool::shared_answer(
            || KeptSlot {
                corners: self.serial.0,
                slot: which,
                offer: true,
            },
            || slot.offer(made),
        );
        self.note_slot(which, Some(&kept), true);
        kept
    }

    /// A counting build reports each retry graph's geometry and allocated rows.
    fn report_bake(&self, base: &Self, slot: &str, start: Option<std::time::Instant>) {
        if option_env!("TEMPO_BAKE_COUNTERS").is_some() {
            let edges: usize = self.adjacency.iter().map(Vec::len).sum();
            let rows = if std::sync::Arc::strong_count(&self.adjacency) == 1 {
                self.adjacency.capacity() * std::mem::size_of::<Vec<(usize, f64)>>()
                    + self
                        .adjacency
                        .iter()
                        .map(|row| row.capacity() * std::mem::size_of::<(usize, f64)>())
                        .sum::<usize>()
            } else {
                0
            };
            let bytes = std::mem::size_of::<Self>()
                + self.corners.capacity() * std::mem::size_of::<Point2d>()
                + self.bands.capacity() * 8
                + rows;
            eprintln!(
                "BAKE_MADE {} {slot} {} {} {} {edges} {bytes} {}",
                base.serial.0,
                self.serial.0,
                self.corners.len(),
                self.extends,
                start.map_or(0, |start| start.elapsed().as_nanos())
            );
        }
    }

    /// these corners with the arc nodes of corners that lost their own
    /// node ([`usable_corner_arcs`]), swept now when `bake`
    fn with_corner_arcs(
        &self,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
        bake: bool,
    ) -> CornerSubgraph {
        crate::worker_pool::stop_if_cancelled();
        let arcs = usable_corner_arcs(
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            &plan.ctx,
        );
        #[cfg(test)]
        if !arcs.is_empty() {
            ARC_GRAPHS.with(|n| n.set(n.get() + 1));
        }
        self.extend(&arcs, false, hard_obstacles, keep_in, plan, bake)
    }

    /// the wall-band candidates over these corners ([`wall_band_candidates`]),
    /// found once, and whether they are `warm`'s, which a plan with
    /// `warm`'s inputs takes in place of finding them when none are kept
    fn wall_band_candidates(
        &self,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
        warm: Option<&WarmSlots>,
    ) -> (std::sync::Arc<Vec<Point2d>>, bool) {
        crate::worker_pool::stop_if_cancelled();
        let baked = warm.and_then(|warm| {
            self.kept(&warm.candidates, KeptSlot::WALL_CANDIDATES | KeptSlot::WARM)
        });
        let candidates = self.kept_or_make(
            &self.wall_candidates,
            KeptSlot::WALL_CANDIDATES,
            || match &baked {
                Some(baked) => baked.as_ref().clone(),
                None => wall_band_candidates(
                    hard_obstacles,
                    robot_radius_m,
                    keep_in,
                    node_bounds,
                    &plan.ctx,
                ),
            },
        );
        let warm = baked.is_some_and(|baked| same_points(&baked, &candidates));
        (candidates, warm)
    }

    /// these corners with a held or rotating outline's corners
    /// ([`outline_corners`]), swept now when `bake`
    fn with_outline_corners(
        &self,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
        bake: bool,
    ) -> CornerSubgraph {
        crate::worker_pool::stop_if_cancelled();
        let corners = outline_corners(
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            &plan.ctx,
        );
        self.extend(&corners, false, hard_obstacles, keep_in, plan, bake)
    }

    /// these corners with `added` after them, swept now when `bake`
    /// ([`Self::extended`]), or as the plan needs: unbaked, and always over
    /// corners baked for one plan alone ([`Self::lazy`]).
    fn extend(
        &self,
        added: &[Point2d],
        walls: bool,
        hard_obstacles: &[&Obstacle],
        keep_in: &[crate::field::KeepIn],
        plan: &PlanSweep,
        bake: bool,
    ) -> CornerSubgraph {
        crate::worker_pool::stop_if_cancelled();
        if bake && !self.lazy && !added.is_empty() {
            return self.extended(added, walls, hard_obstacles, keep_in, plan);
        }
        let old = self.corners.len();
        let sweep = &plan.ctx;
        let mut corners = Vec::with_capacity(old + added.len());
        corners.extend_from_slice(&self.corners);
        corners.extend_from_slice(added);
        CornerSubgraph {
            corners,
            adjacency: std::sync::Arc::clone(&self.adjacency),
            bands: if sweep.is_point() && self.bands.len() == old {
                (self.bands.iter().copied())
                    .chain(band_masks(added, hard_obstacles, sweep))
                    .collect()
            } else {
                Vec::new()
            },
            arcs: Kept::default(),
            walls: Kept::default(),
            outline: Kept::default(),
            wall_candidates: Kept::default(),
            joined: Default::default(),
            serial: Serial::default(),
            walls_at: if walls {
                old..old + added.len()
            } else {
                self.walls_at.clone()
            },
            extends: old,
            baked: self.baked,
            lazy: self.lazy || !bake,
            pieces: Default::default(),
            retry_bakes: RetryBakes::default(),
            warm: WarmRetries::default(),
            barriers: Kept::default(),
        }
    }

    /// these corners with `added` after them, the rows of every pair an
    /// added node makes swept and appended in the order a full build lists
    /// them, so a graph over the result matches one built from scratch.
    /// With `walls` the added nodes are wall-band candidates
    /// ([`Self::walls_at`]).
    fn extended(
        &self,
        added: &[Point2d],
        walls: bool,
        hard_obstacles: &[&Obstacle],
        keep_in: &[crate::field::KeepIn],
        plan: &PlanSweep,
    ) -> CornerSubgraph {
        let old = self.corners.len();
        let far = Point2d::new(-1.0e3, -1.0e3);
        let mut nodes = Vec::with_capacity(2 + old + added.len());
        nodes.push(far);
        nodes.push(far);
        nodes.extend_from_slice(&self.corners);
        nodes.extend_from_slice(added);
        let n = nodes.len();
        let sweep = &plan.ctx;
        let bands: Vec<u64> = if sweep.is_point() && self.bands.len() == old {
            (self.bands.iter().copied())
                .chain(band_masks(added, hard_obstacles, sweep))
                .collect()
        } else {
            Vec::new()
        };
        let rules = EdgeRules::new(
            &nodes,
            hard_obstacles,
            keep_in,
            &bands,
            plan,
            (&NO_EXTRAS, n),
        );
        let mut adjacency = self.adjacency.as_ref().clone();
        adjacency.resize(n - 2, Vec::new());
        for i in 2..n {
            crate::worker_pool::stop_if_cancelled();
            for j in (i + 1).max(2 + old)..n {
                if rules.admits(i, j).is_some() {
                    let d = distance(nodes[i], nodes[j]);
                    adjacency[i - 2].push((j, d));
                    adjacency[j - 2].push((i, d));
                }
            }
        }
        CornerSubgraph {
            corners: nodes.split_off(2),
            adjacency: std::sync::Arc::new(adjacency),
            bands,
            arcs: Kept::default(),
            walls: Kept::default(),
            outline: Kept::default(),
            wall_candidates: Kept::default(),
            joined: Default::default(),
            serial: Serial::default(),
            walls_at: if walls {
                old..n - 2
            } else {
                self.walls_at.clone()
            },
            extends: old,
            baked: n - 2,
            lazy: false,
            pieces: Default::default(),
            retry_bakes: RetryBakes::default(),
            warm: WarmRetries::default(),
            barriers: Kept::default(),
        }
    }
}

/// a graph of points connected by straight-line edges that don't cross
/// obstacles. Built once per plan; searched by Dijkstra.
///
/// the graph is represented as a flat list of nodes plus an adjacency list,
/// with nodes indexed by plain `usize`.
#[derive(Debug, Clone)]
pub struct VisibilityGraph {
    /// all nodes. Index 0 is always the start; index 1 is always the end.
    /// Remaining indices are corner nodes (inflated corners and bevel nodes,
    /// then any arc nodes), in no guaranteed order.
    nodes: Vec<Point2d>,

    /// for each node, a list of (neighbor_index, edge_weight) pairs.
    /// `edges[i]` contains every node reachable from node `i` with a clear
    /// straight line. Weight is Euclidean distance.
    edges: Vec<Vec<(usize, f64)>>,

    /// the corner nodes' [`band_masks`], kept for [`Self::harvest_corners`];
    /// empty when the build computed none.
    bands: Vec<u64>,

    /// one past the last corner or retry corner: the plan's own nodes
    /// ([`PlanSweep::extras`]) follow it, and a harvest leaves them out.
    corner_end: usize,
}

impl VisibilityGraph {
    /// Build a visibility graph from a start point, an end point, and a
    /// game pack's obstacles for the given alliance.
    ///
    /// `robot_radius_m` is the robot's bumper radius. Obstacle corners are
    /// inflated by this amount so a point robot's path leaves real-robot-
    /// size clearance around obstacles.
    ///
    /// Physical obstacles and terrain are active for both alliances;
    /// `alliance` filters only `extra_obstacles`. `avoid_mask` selects which
    /// of the pack's avoid zones are active (bit i = include avoid zone i).
    /// `extra_obstacles` are user-defined zones appended to the pack obstacles.
    pub fn build(
        pack: &GamePack,
        start: Point2d,
        end: Point2d,
        alliance: Alliance,
        robot_radius_m: f64,
        avoid_mask: u64,
        extra_obstacles: &[crate::field::Obstacle],
    ) -> Self {
        Self::build_keep_in(
            pack,
            start,
            end,
            alliance,
            robot_radius_m,
            avoid_mask,
            extra_obstacles,
            &[],
        )
    }

    /// like [`VisibilityGraph::build`], but also restricts the graph to
    /// nodes inside every keep-in region (each eroded inward by
    /// `robot_radius_m`, so the footprint stays inside). The start and end nodes
    /// are always retained; convex keep-in regions guarantee any edge between
    /// two retained interior nodes also stays inside.
    #[allow(clippy::too_many_arguments)]
    pub fn build_keep_in(
        pack: &GamePack,
        start: Point2d,
        end: Point2d,
        alliance: Alliance,
        robot_radius_m: f64,
        avoid_mask: u64,
        extra_obstacles: &[crate::field::Obstacle],
        keep_in: &[crate::field::KeepIn],
    ) -> Self {
        Self::build_keep_in_with_footprint(
            pack,
            start,
            end,
            alliance,
            robot_radius_m,
            avoid_mask,
            extra_obstacles,
            keep_in,
            None,
            &SweepHeading::Travel,
        )
    }

    /// `footprint` and `sweep` select the clearance model: the exact outline
    /// swept at the heading `sweep` describes, or without a footprint the
    /// swept circle of `robot_radius_m` (for which `sweep` is irrelevant).
    #[allow(clippy::too_many_arguments)]
    pub fn build_keep_in_with_footprint(
        pack: &GamePack,
        start: Point2d,
        end: Point2d,
        alliance: Alliance,
        robot_radius_m: f64,
        avoid_mask: u64,
        extra_obstacles: &[crate::field::Obstacle],
        keep_in: &[crate::field::KeepIn],
        footprint: Option<&RobotFootprint>,
        sweep: &SweepHeading,
    ) -> Self {
        let relevant_obstacles: Vec<_> = pack
            .obstacles_for_planning(alliance, avoid_mask)
            .chain(
                extra_obstacles
                    .iter()
                    .filter(move |o| o.alliance == alliance || o.alliance == Alliance::Neutral),
            )
            .collect();
        Self::build_from_obstacles_prefab(
            start,
            end,
            &relevant_obstacles,
            robot_radius_m,
            keep_in,
            &[],
            footprint,
            sweep,
            &[],
            None,
        )
    }

    /// Build a plain visibility graph from an explicit list of hard obstacles.
    ///
    /// unlike [`Self::build_keep_in_with_footprint`] (which pulls obstacles from a
    /// `GamePack` and always treats terrain as hard), this takes a caller-computed
    /// `hard_obstacles` slice, the split produced by [`GamePack::planning_sets`].
    /// Terrain a segment crosses (via `.cross(id)`) is **omitted** from
    /// that slice, so it's free space: no nodes, no edge blocking, no pricing.
    /// this is the single builder the replanner / FFI planning path uses.
    pub fn build_from_obstacles(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
    ) -> Self {
        Self::build_from_obstacles_with_footprint(
            start,
            end,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            &[],
            None,
            &SweepHeading::Travel,
        )
    }

    /// `keep_in` (Composer `stayWithin`) gates corner nodes and edges, so an
    /// out-of-region endpoint is isolated. `node_bounds` (the
    /// implicit field-wall bound) gates corner nodes only: routes get pulled
    /// toward the interior instead of hugging the walls, but a start or goal
    /// flush against a wall keeps its edges, a parked-against-the-wall robot
    /// must still be able to plan away (mirror of the obstacle endpoint
    /// escape).
    #[allow(clippy::too_many_arguments)]
    pub fn build_from_obstacles_with_footprint(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        footprint: Option<&RobotFootprint>,
        sweep: &SweepHeading,
    ) -> Self {
        Self::build_from_obstacles_prefab(
            start,
            end,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            footprint,
            sweep,
            &[],
            None,
        )
    }

    /// [`Self::build_from_obstacles_with_footprint`] with an optional prebaked
    /// corner subgraph. Corners and their edges depend only on obstacles,
    /// radius, keep-in and footprint. Reusing them requires sweeping only
    /// the 2n edges involving the moving start/end nodes.
    ///
    /// Exactness: prefab corner lists are the full build's `edges[k]`
    /// filtered to indices 2 and up, which the full build pushes in ascending
    /// order after the start/end entries, so `[start?, end?] + prefab[k]`
    /// reproduces the full build's adjacency byte-for-byte, and Dijkstra's
    /// tie-breaking (which follows adjacency order) cannot diverge.
    ///
    /// `escapable` names, by index into `hard_obstacles`, the shapes an
    /// endpoint may occupy and drive out of; see
    /// [`endpoint_containment_set`]. The planner passes the Composer's
    /// `.avoid(Region)` shapes and the pack avoid zones holding the start.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn build_from_obstacles_prefab(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        footprint: Option<&RobotFootprint>,
        sweep: &SweepHeading,
        escapable: &[usize],
        prefab: Option<&CornerSubgraph>,
    ) -> Self {
        let plan = PlanSweep::new(
            start,
            end,
            hard_obstacles,
            robot_radius_m,
            footprint,
            sweep,
            escapable,
            None,
        );
        Self::build_from_obstacles_prefab_with_sweep(
            start,
            end,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            prefab,
            &plan,
        )
    }

    /// [`Self::build_from_obstacles_prefab`] against a [`PlanSweep`] the
    /// caller already holds, so one plan's direct-chord test, graph build and
    /// smoothing pass share a single clearance context.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn build_from_obstacles_prefab_with_sweep(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        prefab: Option<&CornerSubgraph>,
        plan: &PlanSweep,
    ) -> Self {
        crate::worker_pool::stop_if_cancelled();
        match prefab {
            Some(pre) => Self::with_endpoint_rows(
                start,
                end,
                hard_obstacles,
                robot_radius_m,
                keep_in,
                node_bounds,
                pre,
                plan,
                None,
                false,
                &mut Within::every_pair(),
            ),
            None => Self::build_full(
                start,
                end,
                hard_obstacles,
                robot_radius_m,
                keep_in,
                node_bounds,
                plan,
                true,
                None,
                None,
            ),
        }
    }

    /// a graph over the baked corners `pre`: only the start and end rows are
    /// swept, and with a `retry` the plan's own nodes for it
    /// ([`PlanSweep::extras`]) and their rows. A retry's build judges only
    /// the pairs a route `within` its bound can take ([`Within`]).
    #[allow(clippy::too_many_arguments)]
    fn with_endpoint_rows(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        pre: &CornerSubgraph,
        plan: &PlanSweep,
        retry: Option<Retry>,
        complete: bool,
        within: &mut Within,
    ) -> Self {
        let sweep = &plan.ctx;
        let own = match retry {
            Some(retry) => plan.extras(retry, hard_obstacles, robot_radius_m, keep_in, node_bounds),
            None => &NO_EXTRAS,
        };
        let extras = &own.nodes[..];
        let corner_end = 2 + pre.corners.len();
        let mut nodes = Vec::with_capacity(corner_end + extras.len());
        nodes.push(start);
        nodes.push(end);
        nodes.extend_from_slice(&pre.corners);
        nodes.extend_from_slice(extras);
        let n = nodes.len();
        // the bake's band masks hold for this plan: the key fixes the
        // obstacles, the radius and the clearance model.
        let extra_bands: Vec<u64>;
        let bands: &[u64] = if sweep.is_point() && pre.bands.len() == pre.corners.len() {
            if extras.is_empty() {
                &pre.bands
            } else {
                extra_bands = pre
                    .bands
                    .iter()
                    .copied()
                    .chain(band_masks(extras, hard_obstacles, sweep))
                    .collect();
                &extra_bands
            }
        } else {
            &[]
        };
        let rules = EdgeRules::new(
            &nodes,
            hard_obstacles,
            keep_in,
            bands,
            plan,
            (own, corner_end),
        )
        .come_in(node_bounds)
        .share_corners();
        let admitting = plan_probe::count_start();
        // a route no longer than the bound passes only through nodes whose
        // distances from the start and to the goal sum to no more, and
        // takes only pairs whose two ends' distances and their own do: a
        // retry's build judges no other pair. One whose bound holds most of
        // the nodes prunes too little to pay for a build that may find no
        // route within it, and judges every pair.
        let lazy_rows = !sweep.is_point() && !complete;
        // A first build under a bound (`with_settle_bound`) settles only
        // rows swept as they are needed.
        let bound = if retry.is_some() {
            within.bound
        } else if lazy_rows && !eager_sweeps() {
            SETTLE_BOUND.with(std::cell::Cell::get)
        } else {
            SETTLE_BOUND.with(|bound| bound.set(f64::INFINITY));
            f64::INFINITY
        };
        let first_bounded = retry.is_none() && bound.is_finite();
        let (from_start, to_goal): (Vec<f64>, Vec<f64>) = if bound.is_finite() {
            nodes
                .iter()
                .map(|&p| (distance(start, p), distance(p, end)))
                .unzip()
        } else {
            (Vec::new(), Vec::new())
        };
        let pruning = bound.is_finite()
            && (0..n)
                .filter(|&k| from_start[k] + to_goal[k] <= bound)
                .count() as f64
                <= WITHIN_SHARE * n as f64;
        within.every_pair = !pruning;
        let node_in = |k: usize| !pruning || from_start[k] + to_goal[k] <= bound;
        let pair_in = |i: usize, j: usize| {
            !pruning || {
                let d = distance(nodes[i], nodes[j]);
                (from_start[i] + d + to_goal[j]).min(from_start[j] + d + to_goal[i]) <= bound
            }
        };
        // the wall-band candidates this plan's ends leave out stand in the
        // graph with no edge
        let walls = pre.walls_at.clone();
        let off: Vec<bool> = pre.corners[walls.clone()]
            .iter()
            .map(|&node| !plan.enables_wall_node(node, hard_obstacles, node_bounds, robot_radius_m))
            .collect();
        let left_out = |k: usize| k >= 2 && walls.contains(&(k - 2)) && off[k - 2 - walls.start];
        // every pair but the baked corner pairs, in the full build's (i, j)
        // visit order; the pairs from the start and goal rows first.
        let baked_end = 2 + pre.baked;
        let is_corner = |k: usize| (2..baked_end).contains(&k);
        let mut admitted: Vec<(usize, usize, f64, [bool; 2])> = Vec::new();
        let mut pending: Vec<(usize, usize)> = Vec::new();
        // with a footprint, whose sweeps cost enough to pay for the searches
        // a swept row would have pruned, the start's and goal's rows are
        // swept only as a route comes to need them too, save in a build that
        // `complete`s its route, which reads them whole; a pair a build of
        // this plan has swept before keeps its answer
        // ([`EdgeRules::sweeps_known`])
        // which ways the build joins a pair, and whether its sweep waits for
        // a route to need it: a pair of a plan's own node or an unbaked
        // corner ([`CornerSubgraph::baked`]) and a node other than an
        // endpoint is swept only if a shortest route comes to need it
        let judge = |i: usize, j: usize| {
            let lazy = (i >= 2 || (j >= 2 && lazy_rows)) && !eager_sweeps();
            let ways = if lazy {
                rules.candidate(i, j)
            } else {
                rules.admits(i, j)
            };
            ways.map(|ways| (ways, lazy))
        };
        // with contact nodes, the start's and goal's rows and the pairs
        // within each end's contact run are judged first, and the runs swept
        // as [`EdgeRules::run_reach`] sweeps them over the whole graph: it
        // crosses only those pairs, in the order their rows hold them. A
        // contact node no run reaches is on no route, and no other pair of
        // it is judged.
        let reaching = !own.contact.is_empty() && !eager_sweeps();
        let run_pair = |i: usize, j: usize| {
            i >= 2
                && rules.contact_of(i).is_some()
                && rules.contact_of(j).is_some()
                && rules.owner(i) == rules.owner(j)
        };
        let mut first: Vec<(usize, usize, f64, [bool; 2], bool)> = Vec::new();
        let mut lost = vec![false; n];
        let mut open_first = Vec::new();
        let mut first_graph = None;
        if reaching {
            for i in 0..n {
                if left_out(i) {
                    continue;
                }
                for j in (i + 1)..n {
                    if left_out(j) || !(i < 2 || run_pair(i, j)) {
                        continue;
                    }
                    if let Some((ways, lazy)) = judge(i, j) {
                        first.push((i, j, distance(nodes[i], nodes[j]), ways, lazy));
                    }
                }
            }
            let mut rows: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
            for &(i, j, d, [on, back], _) in &first {
                if on {
                    rows[i].push((j, d));
                }
                if back {
                    rows[j].push((i, d));
                }
            }
            let mut runs = VisibilityGraph {
                nodes: nodes.clone(),
                edges: rows,
                bands: Vec::new(),
                corner_end,
            };
            open_first = pair_flags(n * n);
            for &(i, j, _, _, lazy) in &first {
                open_first[i * n + j] = lazy;
            }
            let joined = rules.run_reach(&mut runs, &mut open_first);
            for (k, lost) in lost.iter_mut().enumerate() {
                *lost = rules.contact_of(k).is_some() && !joined[k];
            }
            plan_probe::count(
                plan_probe::CONTACT_LOST,
                lost.iter().filter(|&&lost| lost).count() as u64,
            );
            first_graph = Some(runs);
        }
        // a retry's build with lazy rows first asks whether its start and
        // goal can meet at all, judging only the rows its search reaches
        // ([`Self::reach`]). Once the start-goal pair is judged, which every
        // build judges first, a lazy pair's ways depend on the pair alone,
        // and a pair's sweep on the pair alone: the build below reads the
        // answers kept by pair ([`EdgeRules::pairs`]) and settles the same
        // graph as one that judges every pair afresh.
        let demand = lazy_rows && retry.is_some() && !eager_sweeps() && reach_first() && !pruning;
        if demand {
            rules.keep_pairs();
        }
        let judge = |i: usize, j: usize| {
            let Some(kept) = rules.pair_bits(i, j) else {
                return judge(i, j);
            };
            let lazy = (i >= 2 || (j >= 2 && lazy_rows)) && !eager_sweeps();
            let mut state = kept & PAIR_JUDGED;
            if state == 0 {
                state = match judge(i, j) {
                    Some(([on, back], _)) => 4 | u8::from(on) | u8::from(back) << 1,
                    None => 1,
                };
                rules.mark_pair(i, j, state);
            }
            (state >= 4).then_some(([state & 1 != 0, state & 2 != 0], lazy))
        };
        if demand {
            if !reaching {
                judge(0, 1);
            }
            // by pair from its lower node, the ways the baked corner rows
            // join it, as the graph below takes them in
            for (k, row) in pre.adjacency.iter().enumerate().take(corner_end - 2) {
                if left_out(k + 2) {
                    continue;
                }
                for &(j, _) in row.iter().filter(|&&(j, _)| !left_out(j)) {
                    let (a, b) = ((k + 2).min(j), (k + 2).max(j));
                    rules.mark_pair(
                        a,
                        b,
                        if a == k + 2 {
                            PAIR_BAKED_ON
                        } else {
                            PAIR_BAKED_BACK
                        },
                    );
                }
            }
            // whether the graph below holds an edge `from` -> `to`, and
            // whether that edge waits for its sweep
            let mut edge = |from: usize, to: usize| -> Option<bool> {
                let (a, b) = (from.min(to), from.max(to));
                let way = usize::from(from != a);
                if left_out(a) || left_out(b) {
                    return None;
                }
                if is_corner(a) && is_corner(b) {
                    let baked = rules.pair_bits(a, b).unwrap_or(0) / PAIR_BAKED_ON;
                    return (baked >> way & 1 != 0).then_some(false);
                }
                if reaching && (a < 2 || run_pair(a, b)) {
                    let at = first
                        .binary_search_by_key(&(a, b), |&(i, j, _, _, _)| (i, j))
                        .ok()?;
                    let (_, _, _, ways, lazy) = first[at];
                    let runs = first_graph.as_ref().expect("the runs' graph");
                    let standing =
                        (ways[0] && runs.has_edge(a, b)) || (ways[1] && runs.has_edge(b, a));
                    if lost[a] || lost[b] || !standing || !ways[way] {
                        return None;
                    }
                    return Some(lazy && open_first[a * n + b]);
                }
                if lost[a] || lost[b] {
                    return None;
                }
                let (ways, lazy) = judge(a, b)?;
                ways[way].then_some(lazy)
            };
            if !Self::reach(n, &rules, &mut edge) {
                within.no_route = true;
                rules.done_with_pairs();
                plan_probe::stop(plan_probe::ADMIT_NS, admitting);
                return VisibilityGraph {
                    nodes,
                    edges: vec![Vec::new(); n],
                    bands: Vec::new(),
                    corner_end,
                };
            }
        }
        // the pairs judged first, met again in the order they were judged
        let mut judged_first = first.iter().peekable();
        for i in 0..n {
            // a plan nothing will read stops between rows
            crate::worker_pool::stop_if_cancelled();
            if left_out(i) {
                continue;
            }
            let row_first = if is_corner(i) { baked_end } else { i + 1 };
            for j in row_first.max(i + 1)..n {
                if left_out(j) {
                    continue;
                }
                if reaching && (i < 2 || run_pair(i, j)) {
                    // judged and run-swept before: kept unless it failed its
                    // sweep or has a lost node
                    let Some(&(_, _, d, ways, lazy)) =
                        judged_first.next_if(|&&(a, b, _, _, _)| (a, b) == (i, j))
                    else {
                        continue;
                    };
                    let runs = first_graph.as_ref().expect("the runs' graph");
                    let standing =
                        (ways[0] && runs.has_edge(i, j)) || (ways[1] && runs.has_edge(j, i));
                    if lost[i] || lost[j] || !standing {
                        continue;
                    }
                    admitted.push((i, j, d, ways));
                    if lazy && open_first[i * n + j] {
                        pending.push((i, j));
                    }
                    continue;
                }
                if lost[i] || lost[j] || !(node_in(i) && node_in(j) && pair_in(i, j)) {
                    continue;
                }
                if let Some((ways, lazy)) = judge(i, j) {
                    admitted.push((i, j, distance(nodes[i], nodes[j]), ways));
                    if lazy {
                        pending.push((i, j));
                    }
                }
            }
        }
        // every row ascends: a corner's lists its start and goal entries,
        // then its baked corner neighbors, then the plan's own nodes, the
        // order the full build pushes them in.
        // each row's entries counted first, so it is made once at its size
        let mut degree = vec![0usize; n];
        for &(i, j, _, [on, back]) in &admitted {
            degree[i] += usize::from(on);
            degree[j] += usize::from(back);
        }
        let mut edges: Vec<Vec<(usize, f64)>> = (0..n)
            .map(|k| {
                let baked = if is_corner(k) {
                    pre.adjacency[k - 2].len()
                } else {
                    0
                };
                Vec::with_capacity(baked + degree[k])
            })
            .collect();
        let split = admitted.partition_point(|&(i, _, _, _)| i < 2);
        let join = |edges: &mut Vec<Vec<(usize, f64)>>,
                    &(i, j, d, [on, back]): &(usize, usize, f64, [bool; 2])| {
            if on {
                edges[i].push((j, d));
            }
            if back {
                edges[j].push((i, d));
            }
        };
        for pair in &admitted[..split] {
            join(&mut edges, pair);
        }
        let any_off = off.iter().any(|&off| off);
        for (k, (row, baked)) in edges[2..corner_end]
            .iter_mut()
            .zip(pre.adjacency.iter())
            .enumerate()
        {
            if pruning {
                if node_in(k + 2) && !left_out(k + 2) {
                    row.extend(
                        baked
                            .iter()
                            .filter(|&&(j, _)| !left_out(j) && node_in(j) && pair_in(k + 2, j)),
                    );
                }
            } else if !any_off {
                row.extend_from_slice(baked);
            } else if !left_out(k + 2) {
                row.extend(baked.iter().filter(|&&(j, _)| !left_out(j)));
            }
        }
        for pair in &admitted[split..] {
            join(&mut edges, pair);
        }
        // a hit is never harvested, so it carries no masks.
        let mut graph = VisibilityGraph {
            nodes: nodes.clone(),
            edges,
            bands: Vec::new(),
            corner_end,
        };
        plan_probe::stop(plan_probe::ADMIT_NS, admitting);
        let settling = plan_probe::count_start();
        let widened = rules.settle(
            &mut graph,
            pending,
            complete,
            reaching.then_some(open_first),
        );
        rules.done_with_pairs();
        // A first build pruned to its bound holds every route within it, so
        // one that finds none there, or one past the bound or within the
        // slack of it, has nothing the full build would keep. A route within
        // it that was settled the wide way swept pairs the full build's would
        // not have, and the two may break a tie apart.
        if first_bounded && pruning && SETTLE_END.with(std::cell::Cell::get) == SETTLED_BUILT {
            let within_bound = crate::pathfinding::dijkstra(&graph, 0, 1).is_some_and(|found| {
                let length = found.total_distance_m;
                length + WITHIN_SLACK * (1.0 + length) <= bound
            });
            if !within_bound {
                SETTLE_END.with(|end| end.set(SETTLED_LONGER));
            } else if widened {
                SETTLE_END.with(|end| end.set(SETTLED_AGAIN));
            }
        }
        // Past the bound stands for the plan's answer only where the full
        // build holds a route. With none the plan's retries come next, and
        // may find a shorter one over nodes of their own.
        if first_bounded
            && SETTLE_END.with(std::cell::Cell::get) == SETTLED_LONGER
            && !rules.ends_join_over_corners(pre)
        {
            SETTLE_END.with(|end| end.set(SETTLED_AGAIN));
        }
        plan_probe::stop(plan_probe::SETTLE_NS, settling);
        if plan_probe::COUNTING {
            let mut active = [0u64; 5];
            for (k, row) in graph.edges.iter().enumerate().skip(2) {
                if row.is_empty() {
                    continue;
                }
                let family = if k >= corner_end {
                    if rules.contact_of(k).is_some() {
                        4
                    } else {
                        3
                    }
                } else if pre.walls_at.contains(&(k - 2)) {
                    1
                } else if retry == Some(Retry::Contact) && k - 2 >= pre.extends {
                    2
                } else {
                    0
                };
                active[family] += 1;
            }
            for (word, n) in (plan_probe::ACTIVE_CORNER..).zip(active) {
                plan_probe::count_set(word, n);
            }
        }
        graph
    }

    /// whether the start reaches the goal over the edges of a build's graph
    /// that clear, asked of `edge` (whether the graph holds an edge `from`
    /// -> `to`, and whether that edge waits for its sweep) only for the
    /// rows of the nodes reached: the nodes reached from the start and those
    /// reaching the goal grow in turn, as [`EdgeRules::connects`] grows them,
    /// an edge that waits swept only once no edge already swept is left to
    /// cross. When either side can grow no further without meeting the
    /// other, no route over the graph clears.
    #[allow(clippy::needless_range_loop)]
    fn reach(
        n: usize,
        rules: &EdgeRules<'_>,
        edge: &mut impl FnMut(usize, usize) -> Option<bool>,
    ) -> bool {
        let mut seen = [vec![false; n], vec![false; n]];
        let mut ready = [vec![0usize], vec![1usize]];
        let mut waiting: [Vec<(usize, usize)>; 2] = [Vec::new(), Vec::new()];
        let mut count = [1usize, 1];
        seen[0][0] = true;
        seen[1][1] = true;
        loop {
            let side = usize::from(count[1] < count[0]);
            let (k, j) = if let Some(k) = ready[side].pop() {
                crate::worker_pool::stop_if_cancelled();
                for j in 0..n {
                    if j == k || seen[side][j] {
                        continue;
                    }
                    let (from, to) = if side == 0 { (k, j) } else { (j, k) };
                    let Some(waits) = edge(from, to) else {
                        continue;
                    };
                    if waits {
                        match rules.known_sweep(k.min(j), k.max(j)) {
                            None => {
                                waiting[side].push((k, j));
                                continue;
                            }
                            Some(false) => continue,
                            Some(true) => {}
                        }
                    }
                    if seen[1 - side][j] {
                        return true;
                    }
                    seen[side][j] = true;
                    count[side] += 1;
                    ready[side].push(j);
                }
                continue;
            } else if let Some(step) = waiting[side].pop() {
                step
            } else {
                return false;
            };
            if seen[side][j] || !rules.sweeps_known(k.min(j), k.max(j)) {
                continue;
            }
            if seen[1 - side][j] {
                return true;
            }
            seen[side][j] = true;
            count[side] += 1;
            ready[side].push(j);
        }
    }

    /// a plan's first build over corners no plan has baked: its corner nodes,
    /// placed as [`Self::build_full`] places them, its start and goal rows
    /// swept, and every corner pair pending ([`EdgeRules::candidate`]),
    /// swept only when a route could take it ([`EdgeRules::complete`]). The
    /// route over it is the one over the build that sweeps every pair.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn build_unbaked(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
    ) -> Self {
        crate::worker_pool::stop_if_cancelled();
        let sweep = &plan.ctx;
        let mut corners = Vec::with_capacity(64);
        let corner_radius_m = sweep.corner_radius_m(robot_radius_m);
        for o in hard_obstacles {
            append_inflated_corners(&o.shape, corner_radius_m, &mut corners);
        }
        if !keep_in.is_empty() || !node_bounds.is_empty() {
            corners
                .retain(|&node| admits_corner(sweep, keep_in, node_bounds, node, robot_radius_m));
        }
        let pre = CornerSubgraph {
            adjacency: std::sync::Arc::new(vec![Vec::new(); corners.len()]),
            bands: band_masks(&corners, hard_obstacles, sweep),
            corners,
            baked: 0,
            lazy: true,
            ..CornerSubgraph::default()
        };
        Self::with_endpoint_rows(
            start,
            end,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            &pre,
            plan,
            None,
            true,
            &mut Within::every_pair(),
        )
    }

    /// a plan's `retry` after the first graph found no route, over `base`,
    /// the first build's corners: the build with arc nodes at every corner
    /// whose own nodes are unusable ([`append_corner_arcs`]); then also the
    /// corner and arc nodes the field bounds hold out that stand no nearer a
    /// wall than the start or goal ([`wall_band_candidates`]) and the parked
    /// start's and goal's slide-out nodes ([`slide_out_nodes`]); then also
    /// their contact nodes ([`contact_nodes`]) and a held or rotating
    /// outline's corners ([`outline_corners`]). The corners of each retry
    /// are baked on `base` once ([`Self::retry_corners`]), so a plan sweeps
    /// only its endpoint rows and its own nodes' rows.
    ///
    /// `None` when the retry adds nothing to the build before it, which
    /// would find no route either; with `first` there is no build before
    /// it. `warm` is a warm-up's set for this plan's inputs, if `base` holds
    /// one ([`WarmRetries`]).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn build_retry(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        (base, warm): (&CornerSubgraph, Option<&WarmSlots>),
        plan: &PlanSweep,
        retry: Retry,
        first: bool,
        within: &mut Within,
    ) -> Option<Self> {
        let corners = |retry: Retry| {
            Self::retry_corners(
                (base, warm),
                retry,
                hard_obstacles,
                robot_radius_m,
                keep_in,
                node_bounds,
                plan,
                PLANS_BAKE_RETRIES,
            )
        };
        let extras =
            |retry: Retry| plan.extras(retry, hard_obstacles, robot_radius_m, keep_in, node_bounds);
        let pre = corners(retry);
        let adds = match retry {
            Retry::Arcs => pre.corners.len() > base.corners.len(),
            Retry::Slides => {
                first
                    || corners(Retry::Arcs).corners.len() > base.corners.len()
                    || !extras(retry).nodes.is_empty()
                    || pre.corners[pre.walls_at.clone()].iter().any(|&node| {
                        plan.enables_wall_node(node, hard_obstacles, node_bounds, robot_radius_m)
                    })
            }
            Retry::Contact => {
                // the outline corners extend the wall-band candidates' bake,
                // which the corners of this retry were made from
                pre.corners.len() > pre.extends
                    || extras(retry).nodes.len() > extras(Retry::Slides).nodes.len()
            }
        };
        if !adds {
            return None;
        }
        Some(Self::with_endpoint_rows(
            start,
            end,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            &pre,
            plan,
            Some(retry),
            false,
            within,
        ))
    }

    /// [`Self::build_retry`] over corners baked for this plan alone.
    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn build_with_corner_arcs(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
        retry: Retry,
    ) -> Option<Self> {
        let far = Point2d::new(-1.0e3, -1.0e3);
        let base = Self::build_full(
            far,
            far,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            plan,
            false,
            None,
            None,
        )
        .into_corners();
        Self::build_retry(
            start,
            end,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            (&base, None),
            plan,
            retry,
            false,
            &mut Within::every_pair(),
        )
    }

    /// the corner subgraph of a plan's key ([`Self::harvest_corners`]),
    /// baked with the plan's clearance context and no endpoint row.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn corner_subgraph_for(
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
    ) -> CornerSubgraph {
        let far = Point2d::new(-1.0e3, -1.0e3);
        Self::build_full(
            far,
            far,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            plan,
            false,
            None,
            None,
        )
        .into_corners()
    }

    /// the corners of `retry` over `base`: `base` with the arc nodes, then
    /// also the wall-band candidates, then also the outline corners, each
    /// extending the one before ([`CornerSubgraph::extend`]). With `bake`
    /// corners baked on `base` are taken as they are, and the missing ones
    /// are swept, every pair the new nodes make, and kept on `base`, as a
    /// background bake does ([`Self::bake_retry_slots`]). Without it a plan
    /// takes the corners baked on `base` only where they are the ones
    /// `warm`, the set for this plan's inputs to the bit, holds
    /// ([`WarmRetries`]): the corners it would make, swept. Any others were
    /// made at another heading within the key's tolerance, a fraction of a
    /// microradian away, where the same corners can stand an ulp apart, and
    /// whether their bake has landed by now is a matter of thread timing,
    /// which no route may follow. The plan then adds its corners for itself
    /// alone and unswept, to be swept as its search comes to need them,
    /// which gives the route the baked corners give, and `base` records
    /// them for a bake ([`RetryBakes`]). A slot whose corners `warm` holds
    /// over the same slots this plan took is taken from `warm`. `plan`'s
    /// endpoints play no part.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn retry_corners(
        (base, warm): (&CornerSubgraph, Option<&WarmSlots>),
        retry: Retry,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
        bake: bool,
    ) -> std::sync::Arc<CornerSubgraph> {
        crate::worker_pool::stop_if_cancelled();
        let warm = warm.filter(|_| !bake);
        // whether `kept` are the corners `baked` holds, as a bake a plan of
        // `warm`'s inputs asked for keeps them
        let warm_kept = |kept: &std::sync::Arc<CornerSubgraph>,
                         baked: Option<&Kept<CornerSubgraph>>,
                         bit: u8| {
            baked
                .and_then(|baked| base.kept(baked, bit | KeptSlot::WARM))
                .is_some_and(|baked| std::sync::Arc::ptr_eq(kept, &baked))
        };
        // the corners of `slot`, and whether they are `warm`'s: kept when
        // baking; else the kept ones where they are `baked`'s, and this
        // plan's own, which a bake is asked to keep, taken from `baked`
        // when it has them
        let take = |slot: &Kept<CornerSubgraph>,
                    bit: u8,
                    baked: Option<&Kept<CornerSubgraph>>,
                    make: &dyn Fn() -> CornerSubgraph| {
            if bake {
                return (base.kept_or_make(slot, bit, make), false);
            }
            if let Some(kept) = base.kept(slot, bit) {
                if warm_kept(&kept, baked, bit) {
                    return (kept, true);
                }
            }
            base.retry_bakes.want(bit);
            match baked.and_then(|baked| base.kept(baked, bit | KeptSlot::WARM)) {
                Some(baked) => (baked, true),
                None => {
                    #[cfg(test)]
                    RETRY_CORNERS_MADE.with(|made| made.set(made.get() + 1));
                    (std::sync::Arc::new(make()), false)
                }
            }
        };
        let (arcs, arcs_warm) = take(
            &base.arcs,
            RetryBakes::ARCS,
            warm.map(|warm| &warm.arcs),
            &|| {
                base.with_corner_arcs(
                    hard_obstacles,
                    robot_radius_m,
                    keep_in,
                    node_bounds,
                    plan,
                    bake,
                )
            },
        );
        let candidates = || {
            base.wall_band_candidates(
                hard_obstacles,
                robot_radius_m,
                keep_in,
                node_bounds,
                plan,
                warm,
            )
        };
        // the candidates are found only when the walls are made, as the
        // slot of the walls stands empty
        let walls = || {
            let extend = |candidates: &[Point2d]| {
                arcs.extend(candidates, true, hard_obstacles, keep_in, plan, bake)
            };
            if bake {
                let walls =
                    base.kept_or_make(&base.walls, RetryBakes::WALLS, || extend(&candidates().0));
                return (walls, false);
            }
            if let Some(kept) = base.kept(&base.walls, RetryBakes::WALLS) {
                if warm_kept(&kept, warm.map(|warm| &warm.walls), RetryBakes::WALLS) {
                    return (kept, true);
                }
            }
            base.retry_bakes.want(RetryBakes::WALLS);
            let (candidates, candidates_warm) = candidates();
            let baked = warm
                .filter(|_| arcs_warm && candidates_warm)
                .and_then(|warm| base.kept(&warm.walls, RetryBakes::WALLS | KeptSlot::WARM));
            match baked {
                Some(baked) => (baked, true),
                None => {
                    #[cfg(test)]
                    RETRY_CORNERS_MADE.with(|made| made.set(made.get() + 1));
                    (std::sync::Arc::new(extend(&candidates)), false)
                }
            }
        };
        let result = match retry {
            Retry::Arcs => arcs,
            // a plan whose ends enable no candidate keeps to the arc nodes,
            // and the candidates' rows need not be baked for it
            Retry::Slides
                if !candidates().0.iter().any(|&node| {
                    plan.enables_wall_node(node, hard_obstacles, node_bounds, robot_radius_m)
                }) =>
            {
                arcs
            }
            Retry::Slides => walls().0,
            Retry::Contact => {
                let (walls, walls_warm) = walls();
                take(
                    &base.outline,
                    RetryBakes::OUTLINE,
                    warm.filter(|_| walls_warm).map(|warm| &warm.outline),
                    &|| {
                        walls.with_outline_corners(
                            hard_obstacles,
                            robot_radius_m,
                            keep_in,
                            node_bounds,
                            plan,
                            bake,
                        )
                    },
                )
                .0
            }
        };
        if option_env!("TEMPO_BAKE_COUNTERS").is_some() && plan_probe::on() {
            eprintln!(
                "BAKE_USE {} {:?} {} {}",
                base.serial.0,
                retry,
                result.serial.0,
                result.corners.len()
            );
        }
        result
    }

    /// Bake onto `base` the retry corners `slots` names ([`RetryBakes`]),
    /// and the slots each extends, sweeping every pair the new nodes make,
    /// as [`Self::retry_corners`] bakes them. `warm` is the set on `base`
    /// for the inputs of the plan that asked for the bake ([`WarmRetries`]):
    /// an empty slot whose slots before it hold `warm`'s corners keeps
    /// `warm`'s, the corners this bake would make, and corners this bake
    /// makes over `warm`'s are kept in `warm` too, so a warm-up for those
    /// inputs after it bakes over the same corners. `plan`'s endpoints play
    /// no part. `witness` collects, by subgraph serial, slot and address, each
    /// slot value this bake kept that is the corners the asking plan's inputs
    /// make: those it made and those it took from `warm`
    /// ([`crate::pathfinding::PlanGraphCache::reads_stand`]).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn bake_retry_slots(
        (base, warm): (&CornerSubgraph, Option<&WarmSlots>),
        slots: u8,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
        witness: Option<&BakeKept>,
    ) {
        let own = |bit: u8, kept: &std::sync::Arc<CornerSubgraph>| {
            if let Some(witness) = witness {
                witness.lock().unwrap_or_else(|e| e.into_inner()).push((
                    base.serial.0,
                    bit,
                    std::sync::Arc::as_ptr(kept) as usize,
                ));
            }
        };
        // the corners `slot` keeps: `baked`'s when `warm_before`, the
        // slots before it holding `warm`'s, and else `make`'s, kept in
        // `baked` too when `warm_before`; and whether they are `baked`'s
        let bake_slot = |slot: &Kept<CornerSubgraph>,
                         bit: u8,
                         baked: Option<&Kept<CornerSubgraph>>,
                         warm_before: bool,
                         make: &dyn Fn() -> CornerSubgraph| {
            let baked = baked.filter(|_| warm_before);
            if let Some(baked) = baked.and_then(Kept::get) {
                slot.keep(baked);
            }
            let mut made = None;
            let kept = slot.get().unwrap_or_else(|| {
                let corners = std::sync::Arc::new(make());
                made = Some(std::sync::Arc::clone(&corners));
                slot.keep(corners)
            });
            let made_kept = made
                .as_ref()
                .is_some_and(|made| std::sync::Arc::ptr_eq(made, &kept));
            let warm = baked.is_some_and(|baked| match made {
                Some(made) => {
                    std::sync::Arc::ptr_eq(&baked.keep_waiting(std::sync::Arc::clone(&made)), &kept)
                }
                None => baked
                    .get()
                    .is_some_and(|baked| std::sync::Arc::ptr_eq(&baked, &kept)),
            });
            if made_kept || warm {
                own(bit, &kept);
            }
            (kept, warm)
        };
        let (arcs, arcs_warm) = bake_slot(
            &base.arcs,
            RetryBakes::ARCS,
            warm.map(|warm| &warm.arcs),
            true,
            &|| {
                base.with_corner_arcs(
                    hard_obstacles,
                    robot_radius_m,
                    keep_in,
                    node_bounds,
                    plan,
                    true,
                )
            },
        );
        if slots & (RetryBakes::WALLS | RetryBakes::OUTLINE) == 0 {
            return;
        }
        let (walls, walls_warm) = match base.walls.get() {
            Some(walls) => {
                let warm = warm
                    .and_then(|warm| warm.walls.get())
                    .is_some_and(|baked| std::sync::Arc::ptr_eq(&baked, &walls));
                if warm {
                    own(RetryBakes::WALLS, &walls);
                }
                (walls, warm)
            }
            None => {
                // the candidates a plan of `warm`'s inputs finds, kept in
                // `warm` for the walls made over them
                if let Some(warm) = warm.filter(|_| arcs_warm) {
                    warm.candidates.get_or_make(|| {
                        wall_band_candidates(
                            hard_obstacles,
                            robot_radius_m,
                            keep_in,
                            node_bounds,
                            &plan.ctx,
                        )
                    });
                }
                let (candidates, candidates_warm) = base.wall_band_candidates(
                    hard_obstacles,
                    robot_radius_m,
                    keep_in,
                    node_bounds,
                    plan,
                    warm,
                );
                bake_slot(
                    &base.walls,
                    RetryBakes::WALLS,
                    warm.map(|warm| &warm.walls),
                    arcs_warm && candidates_warm,
                    &|| arcs.extend(&candidates, true, hard_obstacles, keep_in, plan, true),
                )
            }
        };
        if slots & RetryBakes::OUTLINE == 0 {
            return;
        }
        bake_slot(
            &base.outline,
            RetryBakes::OUTLINE,
            warm.map(|warm| &warm.outline),
            walls_warm,
            &|| {
                walls.with_outline_corners(
                    hard_obstacles,
                    robot_radius_m,
                    keep_in,
                    node_bounds,
                    plan,
                    true,
                )
            },
        );
    }

    /// Bake the retry corners `slots` names, and the slots each extends, for
    /// the plans whose inputs are `inputs` to the bit, into a warm-up's set
    /// on `base` ([`WarmRetries`]), as [`Self::bake_retry_slots`] would bake
    /// them for such a plan onto `base`'s empty slots. `base`'s own slots are
    /// left as they are. `plan`'s endpoints play no part.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn bake_warm_retries(
        (base, inputs, candidates): (&CornerSubgraph, RetryInputs, Option<Vec<Point2d>>),
        slots: u8,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
        running: &impl Fn() -> bool,
    ) {
        let Some(warm) = base.warm.set_for(inputs) else {
            return;
        };
        if let Some(candidates) = candidates {
            warm.candidates.offer(candidates);
        }
        let Some(_baking) = crate::pathfinding::lock_if_free(&warm.baking) else {
            return;
        };
        if !running() {
            return;
        }
        if option_env!("TEMPO_BAKE_COUNTERS").is_some() {
            eprintln!(
                "BAKE_KEY {} {:?} {:?}",
                base.serial.0, warm.inputs.words, warm.inputs.extras
            );
        }
        let arcs = warm.arcs.get_or_make(|| {
            let start = option_env!("TEMPO_BAKE_COUNTERS")
                .is_some()
                .then(std::time::Instant::now);
            let made = base.with_corner_arcs(
                hard_obstacles,
                robot_radius_m,
                keep_in,
                node_bounds,
                plan,
                true,
            );
            made.report_bake(base, "arcs", start);
            made
        });
        if slots & (RetryBakes::WALLS | RetryBakes::OUTLINE) == 0 {
            return;
        }
        if !running() {
            return;
        }
        let walls = warm.walls.get_or_make(|| {
            let start = option_env!("TEMPO_BAKE_COUNTERS")
                .is_some()
                .then(std::time::Instant::now);
            crate::worker_pool::stop_if_cancelled();
            let candidates = warm.candidates.get_or_make(|| {
                wall_band_candidates(
                    hard_obstacles,
                    robot_radius_m,
                    keep_in,
                    node_bounds,
                    &plan.ctx,
                )
            });
            let made = arcs.extend(&candidates, true, hard_obstacles, keep_in, plan, true);
            made.report_bake(base, "walls", start);
            made
        });
        if slots & RetryBakes::OUTLINE == 0 {
            return;
        }
        if !running() {
            return;
        }
        warm.outline.get_or_make(|| {
            let start = option_env!("TEMPO_BAKE_COUNTERS")
                .is_some()
                .then(std::time::Instant::now);
            let made = walls.with_outline_corners(
                hard_obstacles,
                robot_radius_m,
                keep_in,
                node_bounds,
                plan,
                true,
            );
            made.report_bake(base, "outline", start);
            made
        });
    }

    /// the static corner subgraph over `hard_obstacles`, as
    /// [`Self::harvest_corners`] extracts it from a full build: corner nodes
    /// and corner rows only. No endpoint row is swept, so a bake costs only
    /// the corner sweep it keeps.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn build_corner_subgraph(
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        footprint: Option<&RobotFootprint>,
        sweep: &SweepHeading,
    ) -> CornerSubgraph {
        // placeholder endpoints hold indices 0 and 1, so corner indices match
        // a plan's graph; nothing reads them once their rows are skipped.
        let far = Point2d::new(-1.0e3, -1.0e3);
        let plan = PlanSweep::new(
            far,
            far,
            hard_obstacles,
            robot_radius_m,
            footprint,
            sweep,
            &[],
            None,
        );
        Self::build_full(
            far,
            far,
            hard_obstacles,
            robot_radius_m,
            keep_in,
            node_bounds,
            &plan,
            false,
            None,
            None,
        )
        .into_corners()
    }

    /// the uncached build: corner nodes, then every admitted node pair,
    /// skipping the start and end rows unless `endpoint_rows`. `arcs` are a
    /// plan's retry's added corners (arc nodes, [`usable_corner_arcs`], and
    /// outline corners), appended after the corners, and with a `retry` the
    /// plan's own nodes for it ([`PlanSweep::extras`]) come last.
    #[allow(clippy::too_many_arguments)]
    fn build_full(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
        plan: &PlanSweep,
        endpoint_rows: bool,
        arcs: Option<&[Point2d]>,
        retry: Option<Retry>,
    ) -> Self {
        let sweep = &plan.ctx;
        let mut nodes = Vec::with_capacity(64);
        nodes.push(start);
        nodes.push(end);
        let corner_radius_m = sweep.corner_radius_m(robot_radius_m);
        for o in hard_obstacles {
            append_inflated_corners(&o.shape, corner_radius_m, &mut nodes);
        }
        if !keep_in.is_empty() || !node_bounds.is_empty() {
            let mut i = 0;
            nodes.retain(|&node| {
                i += 1;
                i <= 2 || admits_corner(sweep, keep_in, node_bounds, node, robot_radius_m)
            });
        }
        if let Some(arcs) = arcs {
            #[cfg(test)]
            ARC_GRAPHS.with(|n| n.set(n.get() + 1));
            nodes.extend_from_slice(arcs);
        }
        let corner_end = nodes.len();
        let own = match retry {
            Some(retry) if endpoint_rows => {
                plan.extras(retry, hard_obstacles, robot_radius_m, keep_in, node_bounds)
            }
            _ => &NO_EXTRAS,
        };
        nodes.extend_from_slice(&own.nodes);

        let n = nodes.len();
        // admitted pairs in visit order; the rows are filled from it below.
        let mut admitted_pairs: Vec<(usize, usize, f64, [bool; 2])> = Vec::new();
        let bands = band_masks(&nodes[2..], hard_obstacles, sweep);
        let rules = EdgeRules::new(
            &nodes,
            hard_obstacles,
            keep_in,
            &bands,
            plan,
            (own, corner_end),
        )
        .come_in(node_bounds);
        let first_row = if endpoint_rows { 0 } else { 2 };
        let mut pending: Vec<(usize, usize)> = Vec::new();
        for i in first_row..n {
            // a plan nothing will read stops between rows
            crate::worker_pool::stop_if_cancelled();
            for j in (i + 1)..n {
                // as over baked corners, a pair of a plan's own node and a
                // node other than an endpoint is swept only when needed
                let lazy = i >= 2 && j >= corner_end && !eager_sweeps();
                let ways = if lazy {
                    rules.candidate(i, j)
                } else {
                    rules.admits(i, j)
                };
                if let Some(ways) = ways {
                    admitted_pairs.push((i, j, distance(nodes[i], nodes[j]), ways));
                    if lazy {
                        pending.push((i, j));
                    }
                }
            }
        }
        // each row sized once to its degree, then filled in the pairs' visit
        // order: row k lists the smaller neighbors ascending, then the larger
        // ones ascending, as pushing both ends of each pair as it is admitted
        // would.
        let mut degree = vec![0usize; n];
        for &(i, j, _, [on, back]) in &admitted_pairs {
            degree[i] += usize::from(on);
            degree[j] += usize::from(back);
        }
        let mut edges: Vec<Vec<(usize, f64)>> =
            degree.iter().map(|&d| Vec::with_capacity(d)).collect();
        for &(i, j, d, [on, back]) in &admitted_pairs {
            if on {
                edges[i].push((j, d));
            }
            if back {
                edges[j].push((i, d));
            }
        }
        let mut graph = VisibilityGraph {
            nodes: nodes.clone(),
            edges,
            bands: bands.clone(),
            corner_end,
        };
        rules.settle(&mut graph, pending, false, None);
        graph
    }

    /// test a start/end chord that needs no endpoint escape exemptions,
    /// without generating or connecting obstacle corners.
    pub(crate) fn direct_edge_visible(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        keep_in: &[crate::field::KeepIn],
        plan: &PlanSweep,
    ) -> bool {
        let nodes = [start, end];
        let in_region = keep_in_gate(&nodes, keep_in);
        if !in_region(0) || !in_region(1) {
            return false;
        }
        // escape edges can be admitted by the graph but rejected by smoothing.
        // a collinear two-edge route may round below the chord's distance; keep
        // Dijkstra's selected waypoints in that case, including its tie order.
        if !plan.start_escape.is_empty()
            || !plan.end_escape.is_empty()
            || !plan.start_contained.is_empty()
            || !plan.end_contained.is_empty()
        {
            return false;
        }
        line_of_sight_with_escape(
            start,
            end,
            hard_obstacles,
            &plan.ctx,
            &plan.start_escape,
            &plan.end_escape,
            &plan.start_contained,
            &plan.end_contained,
        )
    }

    /// extract the static corner subgraph of a freshly built graph for reuse
    /// by [`Self::build_from_obstacles_prefab`]: the corner nodes and each
    /// corner's neighbors filtered to corner indices (order preserved).
    pub(crate) fn harvest_corners(&self) -> CornerSubgraph {
        let corners = 2.min(self.corner_end)..self.corner_end;
        CornerSubgraph {
            corners: self.nodes[corners.clone()].to_vec(),
            adjacency: std::sync::Arc::new(
                self.edges[corners.clone()]
                    .iter()
                    .map(|row| {
                        row.iter()
                            .copied()
                            .filter(|(j, _)| corners.contains(j))
                            .collect()
                    })
                    .collect(),
            ),
            bands: self.bands[..self.bands.len().min(corners.len())].to_vec(),
            arcs: Kept::default(),
            walls: Kept::default(),
            outline: Kept::default(),
            wall_candidates: Kept::default(),
            joined: Default::default(),
            serial: Serial::default(),
            walls_at: 0..0,
            extends: 0,
            baked: corners.len(),
            lazy: false,
            pieces: Default::default(),
            retry_bakes: RetryBakes::default(),
            warm: WarmRetries::default(),
            barriers: Kept::default(),
        }
    }

    /// [`Self::harvest_corners`] for a graph that is not needed afterwards:
    /// its corner rows move into the subgraph instead of being copied.
    fn into_corners(self) -> CornerSubgraph {
        let VisibilityGraph {
            mut nodes,
            mut edges,
            mut bands,
            corner_end,
        } = self;
        nodes.truncate(corner_end);
        edges.truncate(corner_end);
        nodes.drain(..2.min(nodes.len()));
        edges.drain(..2.min(edges.len()));
        for row in &mut edges {
            row.retain(|(j, _)| (2..corner_end).contains(j));
        }
        bands.truncate(nodes.len());
        CornerSubgraph {
            baked: nodes.len(),
            corners: nodes,
            adjacency: std::sync::Arc::new(edges),
            bands,
            arcs: Kept::default(),
            walls: Kept::default(),
            outline: Kept::default(),
            wall_candidates: Kept::default(),
            joined: Default::default(),
            serial: Serial::default(),
            walls_at: 0..0,
            extends: 0,
            lazy: false,
            pieces: Default::default(),
            retry_bakes: RetryBakes::default(),
            warm: WarmRetries::default(),
            barriers: Kept::default(),
        }
    }

    /// all nodes in the graph. Index 0 is the start; index 1 is the end.
    pub fn nodes(&self) -> &[Point2d] {
        &self.nodes
    }

    /// Neighbors reachable from a node, as (neighbor_index, edge_weight) pairs.
    pub fn neighbors(&self, node_index: usize) -> &[(usize, f64)] {
        &self.edges[node_index]
    }

    /// total number of nodes.
    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// index of the start node. Always 0; exposed as a method so call sites
    /// carry no literal index.
    pub fn start_index(&self) -> usize {
        0
    }

    /// index of the end node. Always 1.
    pub fn end_index(&self) -> usize {
        1
    }

    /// position of a specific node.
    pub fn node(&self, index: usize) -> Point2d {
        self.nodes[index]
    }

    /// construct a graph directly from a list of nodes and an adjacency list.
    ///
    /// takes a graph from any source, including a shape hand-crafted in a test
    /// rather than built through obstacle geometry.
    ///
    /// Panics if `nodes.len() != edges.len()`.
    ///
    /// the start/end convention (index 0 = start, index 1 = end) is not enforced
    /// here. `start_index()` and `end_index()` are meaningful only for a node
    /// list that follows it.
    pub fn from_nodes_and_edges(nodes: Vec<Point2d>, edges: Vec<Vec<(usize, f64)>>) -> Self {
        assert_eq!(
            nodes.len(),
            edges.len(),
            "nodes and edges must have the same length"
        );
        let corner_end = nodes.len();
        VisibilityGraph {
            nodes,
            edges,
            bands: Vec::new(),
            corner_end,
        }
    }

    /// remove the edge between `a` and `b`, either way it runs.
    fn drop_edge(&mut self, a: usize, b: usize) {
        self.edges[a].retain(|&(k, _)| k != b);
        self.edges[b].retain(|&(k, _)| k != a);
    }

    /// by node, the nodes with an edge into it
    fn edges_into(&self) -> IntoLists {
        let n = self.edges.len();
        let mut starts = vec![0usize; n + 1];
        for row in &self.edges {
            for &(j, _) in row {
                starts[j + 1] += 1;
            }
        }
        for k in 0..n {
            starts[k + 1] += starts[k];
        }
        let mut fill = starts.clone();
        let mut from = vec![(0usize, 0.0); starts[n]];
        for (i, row) in self.edges.iter().enumerate() {
            for &(j, d) in row {
                from[fill[j]] = (i, d);
                fill[j] += 1;
            }
        }
        IntoLists { starts, from }
    }

    /// by node, the length of the shortest way to it from node `from`.
    fn distances_from(&self, from: usize) -> Vec<f64> {
        use crate::pathfinding::OrdF64;
        use std::cmp::Reverse;
        let mut dist = vec![f64::INFINITY; self.edges.len()];
        dist[from] = 0.0;
        let mut queue = std::collections::BinaryHeap::new();
        queue.push(Reverse((OrdF64(0.0), from)));
        plan_probe::count(plan_probe::SEARCH_RUNS, 1);
        while let Some(Reverse((OrdF64(d), k))) = queue.pop() {
            crate::worker_pool::stop_if_cancelled();
            plan_probe::count(plan_probe::HEAP_POPS, 1);
            if d > dist[k] {
                plan_probe::count(plan_probe::STALE_POPS, 1);
                continue;
            }
            for &(j, w) in &self.edges[k] {
                if d + w < dist[j] {
                    dist[j] = d + w;
                    queue.push(Reverse((OrdF64(d + w), j)));
                }
            }
        }
        dist
    }

    /// by node, the length of the shortest way from it to node `to`.
    fn distances_to(&self, to: usize) -> Vec<f64> {
        use crate::pathfinding::OrdF64;
        use std::cmp::Reverse;
        let into = self.edges_into();
        let mut dist = vec![f64::INFINITY; self.edges.len()];
        dist[to] = 0.0;
        let mut queue = std::collections::BinaryHeap::new();
        queue.push(Reverse((OrdF64(0.0), to)));
        plan_probe::count(plan_probe::SEARCH_RUNS, 1);
        while let Some(Reverse((OrdF64(d), k))) = queue.pop() {
            crate::worker_pool::stop_if_cancelled();
            plan_probe::count(plan_probe::HEAP_POPS, 1);
            if d > dist[k] {
                plan_probe::count(plan_probe::STALE_POPS, 1);
                continue;
            }
            for &(j, w) in into.of(k) {
                if d + w < dist[j] {
                    dist[j] = d + w;
                    queue.push(Reverse((OrdF64(d + w), j)));
                }
            }
        }
        dist
    }

    /// whether this graph holds an edge between `a` and `b`: the build found
    /// clear line-of-sight between those two nodes. The smoothing pass reuses
    /// it without re-filtering obstacles.
    ///
    /// the obstacle list is not retained after construction, so this answers only
    /// for node pairs the build already tested. A line-of-sight check on an
    /// arbitrary segment goes through the module-level `line_of_sight` function
    /// with an explicit obstacle list.
    pub fn has_edge(&self, a: usize, b: usize) -> bool {
        self.edges[a].iter().any(|(idx, _)| *idx == b)
    }
}

/// a graph's edges by the node they lead into ([`VisibilityGraph::edges_into`])
struct IntoLists {
    starts: Vec<usize>,
    from: Vec<(usize, f64)>,
}

impl IntoLists {
    /// the nodes with an edge into `k`; an edge taken out since the lists
    /// were made ([`Self::drop_edge`]) reads `usize::MAX`
    fn of(&self, k: usize) -> &[(usize, f64)] {
        &self.from[self.starts[k]..self.starts[k + 1]]
    }

    /// take the edges between `a` and `b`, either way, out of the lists, as
    /// [`VisibilityGraph::drop_edge`] takes them out of the graph
    fn drop_edge(&mut self, a: usize, b: usize) {
        for (k, other) in [(a, b), (b, a)] {
            for entry in &mut self.from[self.starts[k]..self.starts[k + 1]] {
                if entry.0 == other {
                    entry.0 = usize::MAX;
                }
            }
        }
    }
}

// Helpers

/// a goal authored exactly on a keep-in boundary is an exact coordinate in one
/// frame and a last-ulp miss in another (alliance mirroring, the pack's own
/// TOML rounding). The endpoint admission below carries this much slack so
/// "on the line" survives the trip.
const KEEP_IN_ENDPOINT_SLACK_M: f64 = 1e-6;

/// keep-in edge admission, shared by every graph builder.
///
/// both endpoints of each edge must be inside the convex keep-in region,
/// which also contains the whole segment. Out-of-region start/end nodes stay
/// isolated, including on the direct edge that bypasses corner filtering.
///
/// corners require full-footprint clearance. Start/end nodes (indices 0/1)
/// use their centers so `stayWithin` can honor boundary endpoints, matching
/// the field-wall `node_bounds` policy. Whole-footprint admission would require
/// a 0.45 m inset for a 0.90 m robot. This endpoint allowance leaves obstacle
/// clearance intact: a parked footprint can overhang the region boundary,
/// but its route must still clear physical obstacles.
///
/// corners are already filtered; the returned node-index predicate tests the
/// region exactly twice, once for each endpoint.
fn keep_in_gate(nodes: &[Point2d], keep_in: &[crate::field::KeepIn]) -> impl Fn(usize) -> bool {
    let endpoint_inside = |p: Point2d| {
        keep_in.is_empty()
            || keep_in
                .iter()
                .all(|k| k.allows_center(p, -KEEP_IN_ENDPOINT_SLACK_M))
    };
    // start/end are always nodes 0 and 1; both builders push them first.
    let start_in = endpoint_inside(nodes[0]);
    let end_in = endpoint_inside(nodes[1]);
    move |idx: usize| match idx {
        0 => start_in,
        1 => end_in,
        _ => true, // a surviving corner is already inside the region
    }
}

// planning outlines
//
// a plan costs roughly the cube of an obstacle's vertex count: every corner
// becomes a node, every node pair is a candidate edge, and every candidate
// edge is tested against every obstacle edge. A 256-vertex outline cost 22 ms
// per plan on x86 (about 90 ms on a roboRIO), against a whole first-tick budget of
// about 6 ms.
//
// `append_inflated_corners` moves every corner outward by the bumper radius, so
// two corners a centimetre apart on a 0.45 m robot produce two nodes a
// centimetre apart on the same clearance ring: the reachable space is
// identical either way. Outline detail finer than the bumper radius cannot
// change where the robot may drive.
//
// planning therefore runs against a coarser outline, which must not be a
// smaller one. Corner inflation is only half the clearance model; the other
// half is `segment_crosses_shape` (and, with a footprint,
// `polygon_intersects_shape`) testing candidate edges against the raw outline,
// and containment tests asking whether an endpoint is inside it. Decimating to
// a subset of the original vertices shrinks a convex outline (chords cut inside
// arcs), which would route the bumpers through the shaved slivers. Every
// simplified outline here is therefore a superset of the one it
// replaces: decimate, then push the kept corners back out by the same
// tolerance, then verify the cover before using it. A superset can only refuse
// routes the original allowed; it cannot admit one the original forbade.
//
// the substitution is made once per plan in `pathfinding` rather than inside
// the builders below, because the graph is not the only consumer: the endpoint
// escapes and the smoothing pass test against the same obstacle slice, and a
// graph built on one outline while smoothing shortcut against another would
// disagree with itself. The builders below stay exact primitives, planning
// against whatever geometry they are handed.

/// outlines shorter than this are left alone. Their cost is already noise, and
/// the bound is what keeps the conformance fixtures byte-identical: the largest
/// polygon in any pack this repo ships has 6 vertices, so no shipped geometry
/// reaches the simplifier.
/// `planning_outlines_are_untouched_for_every_shipped_pack` pins that.
const SIMPLIFY_MIN_VERTICES: usize = 8;

/// Refuse to simplify when the result would still be this detailed. A cap
/// bounds the O(vertices x kept) cover check below, and an outline needing more
/// than this many corners at bumper scale is not the traced-curve case this
/// targets.
const SIMPLIFY_MAX_KEPT: usize = 64;

/// Simplification tolerance, as a fraction of the bumper radius rather than a
/// fixed distance in metres: detail below the inflation radius cannot move the
/// reachable space, so the tolerance scales with that radius. A sixteenth sits
/// well under the radius because obstacles grow by the tolerance, and growing a
/// field element by 3 cm (0.45 m robot) stays within real FRC clearances while
/// the vertex reduction is already extreme, the saving being cubic. At r/16 a
/// convex ring lands on 32 corners however finely it was traced.
const SIMPLIFY_RADIUS_FRACTION: f64 = 1.0 / 16.0;

/// a planning-only stand-in for `shape`, or `None` to keep using `shape`
/// itself. The result covers the original; see the section comment above.
pub(crate) fn planning_outline(shape: &Shape, robot_radius_m: f64) -> Option<Shape> {
    let Shape::Polygon { vertices } = shape else {
        // a rectangle has four corners and a circle has none; neither has any
        // detail to shed.
        return None;
    };
    if vertices.len() < SIMPLIFY_MIN_VERTICES {
        return None;
    }
    let eps = robot_radius_m * SIMPLIFY_RADIUS_FRACTION;
    if !eps.is_finite() || eps <= 0.0 {
        // a zero-radius (point robot) plan has no inflation to hide detail
        // under, so there is no tolerance that is provably free. Plan exact.
        return None;
    }
    let kept = decimate_ring(vertices, eps)?;
    let cover = offset_outward(&kept, eps);
    // verify the cover the construction is meant to produce. An offset error (a
    // miter clamped at a sharp corner, a thin waist folded over on itself) lands
    // here and falls back to the exact outline, which costs speed but not
    // clearance.
    if !crate::field::is_simple_polygon(&cover) || !outline_covers(&cover, vertices) {
        return None;
    }
    Some(Shape::Polygon { vertices: cover })
}

/// the planning stand-ins for a whole obstacle set, or `None` when every shape
/// is already coarse enough to plan against directly (the case for every pack
/// this repo ships, so the common path allocates nothing).
pub(crate) fn planning_obstacles(
    obstacles: &[&Obstacle],
    robot_radius_m: f64,
) -> Option<Vec<Obstacle>> {
    planning_obstacles_kept(obstacles, robot_radius_m, None)
}

/// [`planning_obstacles`], each outline from `store` when one is given
/// ([`PieceStore`])
pub(crate) fn planning_obstacles_kept(
    obstacles: &[&Obstacle],
    robot_radius_m: f64,
    store: Option<&PieceStore>,
) -> Option<Vec<Obstacle>> {
    let worth_trying = obstacles.iter().any(|o| {
        matches!(&o.shape, Shape::Polygon { vertices } if vertices.len() >= SIMPLIFY_MIN_VERTICES)
    });
    if !worth_trying {
        return None;
    }
    // Decide first, copy second: the stand-ins are computed for every
    // obstacle, and only once at least one exists is the full set (stand-ins
    // and untouched originals alike) materialized. An obstacle set whose dense
    // outlines the simplifier refuses costs nothing beyond the decision.
    let stand_ins: Vec<Option<Shape>> = obstacles
        .iter()
        .map(|o| match store {
            Some(store) => store.outline(&o.shape, robot_radius_m),
            None => planning_outline(&o.shape, robot_radius_m),
        })
        .collect();
    if stand_ins.iter().all(Option::is_none) {
        return None;
    }
    Some(
        obstacles
            .iter()
            .zip(stand_ins)
            .map(|(o, stand_in)| match stand_in {
                Some(shape) => Obstacle {
                    id: o.id.clone(),
                    shape,
                    alliance: o.alliance,
                    note: o.note.clone(),
                },
                None => (*o).clone(),
            })
            .collect(),
    )
}

/// Douglas-Peucker over the closed ring, returning the kept vertices in
/// authored order, or `None` when the result would not pay for itself.
///
/// the ring is cut at two anchors (vertex 0 and the vertex farthest from it)
/// so the recursion has two open polylines to work on; a closed ring has no
/// natural pair of endpoints and cutting at one point degenerates.
fn decimate_ring(vertices: &[Point2d], eps: f64) -> Option<Vec<Point2d>> {
    let n = vertices.len();
    let far = (0..n)
        .max_by(|&a, &b| {
            distance(vertices[0], vertices[a]).total_cmp(&distance(vertices[0], vertices[b]))
        })
        .unwrap_or(0);
    if far == 0 {
        return None; // every vertex coincides with vertex 0: degenerate
    }
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[far] = true;
    // second leg wraps through the end of the slice back to vertex 0, so it is
    // walked on a virtual index that `at` folds.
    douglas_peucker(vertices, 0, far, eps, &mut keep);
    douglas_peucker(vertices, far, n, eps, &mut keep);
    let kept: Vec<Point2d> = (0..n).filter(|&i| keep[i]).map(|i| vertices[i]).collect();
    // Cost is cubic in the vertex count, so halving it is an 8x plan. Below
    // that, the cover check and the divergence from the authored outline cost
    // more than the reduction returns.
    if kept.len() < 3 || kept.len() > SIMPLIFY_MAX_KEPT || kept.len() * 2 > n {
        return None;
    }
    Some(kept)
}

/// mark every vertex in `(lo, hi)` that has to survive for the polyline to
/// stay within `eps` of the original. `hi` may be `vertices.len()`, meaning
/// the wrap back to vertex 0. Iterative: the recursion is O(n) deep in the
/// worst case and the vertex count here is user-supplied.
fn douglas_peucker(vertices: &[Point2d], lo: usize, hi: usize, eps: f64, keep: &mut [bool]) {
    let at = |i: usize| vertices[i % vertices.len()];
    let mut stack = vec![(lo, hi)];
    while let Some((lo, hi)) = stack.pop() {
        if hi <= lo + 1 {
            continue;
        }
        let (a, b) = (at(lo), at(hi));
        let mut worst = 0.0;
        let mut worst_i = lo;
        for i in (lo + 1)..hi {
            // distance to the SEGMENT, not to its infinite line: the cover
            // requires the original run to sit inside an eps-band around the
            // chord itself, which the infinite-line distance does not bound.
            let d = distance_point_to_segment(at(i), a, b);
            if d > worst {
                worst = d;
                worst_i = i;
            }
        }
        if worst > eps {
            keep[worst_i % vertices.len()] = true;
            stack.push((lo, worst_i));
            stack.push((worst_i, hi));
        }
    }
}

/// push every corner of a closed outline outward by `eps`, undoing the
/// shrinkage decimation caused. This is the same per-corner bisector offset
/// the graph already uses to hold the bumper off an obstacle
/// ([`inflate_corner`]), just at the tolerance instead of the robot radius,
/// with the corners taken counter-clockwise ([`for_each_ccw_corner`]) so the
/// straight-edge fallback and the reflex test below hold for either winding.
/// At a reflex corner that bisector points into the outline, where the
/// graph's unused node for it goes; the cover's vertex lies as far the other
/// way, out into the notch.
fn offset_outward(kept: &[Point2d], eps: f64) -> Vec<Point2d> {
    let mut cover = Vec::with_capacity(kept.len());
    for_each_ccw_corner(kept, |prev, corner, next| {
        let q = inflate_corner(prev, corner, next, eps);
        cover.push(if corner_turn(prev, corner, next) < 0.0 {
            Point2d::new(2.0 * corner.x_m - q.x_m, 2.0 * corner.y_m - q.y_m)
        } else {
            q
        });
    });
    cover
}

/// every corner of a closed ring as `(prev, corner, next)`, in the ring's
/// order, with the neighbors swapped on a clockwise ring so the interior is
/// always on the left. The bisector offset of [`inflate_corner`] is the same
/// either way round; its fallback at a straight-edge vertex, a perpendicular
/// to the right of the incoming edge, points outward only this way round.
fn for_each_ccw_corner(ring: &[Point2d], mut f: impl FnMut(Point2d, Point2d, Point2d)) {
    let n = ring.len();
    let area2: f64 = (0..n)
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            a.x_m * b.y_m - b.x_m * a.y_m
        })
        .sum();
    for i in 0..n {
        let (prev, corner, next) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        if area2 < 0.0 {
            f(next, corner, prev);
        } else {
            f(prev, corner, next);
        }
    }
}

/// True when the closed outline `cover` contains the closed outline `inner`
/// whole: every corner of `inner` is inside `cover`, and no edge of `inner`
/// reaches `cover`'s boundary. Together those say `inner`'s boundary never
/// leaves `cover`, hence neither does its interior.
fn outline_covers(cover: &[Point2d], inner: &[Point2d]) -> bool {
    if inner.iter().any(|&v| !point_in_polygon(v, cover)) {
        return false;
    }
    let (n, m) = (inner.len(), cover.len());
    for i in 0..n {
        let (a, b) = (inner[i], inner[(i + 1) % n]);
        for j in 0..m {
            if segments_intersect(a, b, cover[j], cover[(j + 1) % m]) {
                return false;
            }
        }
    }
    true
}

/// append a shape's corner nodes: each corner inflated by `radius_m` (a
/// polygon's through [`corner_nodes`], which adds two bevel nodes at a convex
/// corner sharper than 60 degrees), or a circle's padded ring.
fn append_inflated_corners(shape: &Shape, radius_m: f64, out: &mut Vec<Point2d>) {
    match shape {
        Shape::Rectangle { min, max } => {
            // four corners. Inflate each using its two adjacent edges.
            // Corner order, CCW: bottom-left, bottom-right, top-right, top-left.
            let corners = [
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ];
            for i in 0..4 {
                let prev = corners[(i + 3) % 4];
                let corner = corners[i];
                let next = corners[(i + 1) % 4];
                out.push(inflate_corner(prev, corner, next, radius_m));
            }
        }
        Shape::Polygon { vertices } => {
            for_each_ccw_corner(vertices, |prev, corner, next| {
                corner_nodes(prev, corner, next, radius_m, out);
            });
        }
        Shape::Circle {
            center,
            radius_m: obs_r,
        } => {
            // Circles have no corners. Approximate by sampling points on a ring.
            // the path actually travels the chords between adjacent nodes, and a
            // ring placed exactly at the clearance radius (robot_radius +
            // obstacle_radius) lets every chord cut inside it by a factor of
            // cos(pi/count), the robot would clip the obstacle. Size the ring by
            // the secant of the half-angle so the chords as well as the nodes stay
            // outside the clearance radius. More nodes shrink the residual error
            // on chords that span more than one gap.
            const CIRCLE_NODES: usize = 12;
            let clearance = obs_r + radius_m;
            let ring = clearance / (std::f64::consts::PI / CIRCLE_NODES as f64).cos_p();
            expand_circle(*center, ring, CIRCLE_NODES, out);
        }
    }
}

/// whether a corner node at `node` stands inside every keep-in and the
/// field bounds, as a plan's corner nodes must.
fn admits_corner(
    sweep: &SweepCtx,
    keep_in: &[crate::field::KeepIn],
    node_bounds: &[crate::field::KeepIn],
    node: Point2d,
    robot_radius_m: f64,
) -> bool {
    keep_in
        .iter()
        .chain(node_bounds)
        .all(|k| sweep.allows_center(k, node, robot_radius_m))
}

/// every obstacle's arc nodes ([`append_corner_arcs`]) that a plan's second
/// build can use: admitted by the keep-ins and field bounds, and clear of
/// every obstacle ([`SweepCtx::clears_node`]).
fn usable_corner_arcs(
    hard_obstacles: &[&Obstacle],
    robot_radius_m: f64,
    keep_in: &[crate::field::KeepIn],
    node_bounds: &[crate::field::KeepIn],
    sweep: &SweepCtx,
) -> Vec<Point2d> {
    let corner_radius_m = sweep.corner_radius_m(robot_radius_m);
    let usable = |node: Point2d| {
        admits_corner(sweep, keep_in, node_bounds, node, robot_radius_m)
            && sweep.clears_node(node, hard_obstacles, corner_radius_m)
    };
    let mut arcs = Vec::new();
    for o in hard_obstacles {
        append_corner_arcs(&o.shape, corner_radius_m, usable, usable, &mut arcs);
    }
    arcs
}

/// arc nodes for each convex corner of `shape` any of whose own nodes
/// ([`corner_nodes`]) `usable` refuses: filtered out by a keep-in or the
/// field bounds, or standing where the robot would already overlap another
/// obstacle ([`SweepCtx::clears_node`]). A corner whose one node is refused
/// otherwise has no node, and a route that has to round it finds none. Its
/// exterior arc is circumscribed at circle-ring spacing
/// ([`corner_arc_nodes`]), closer in than the miter, and the arc nodes
/// `keep` admits are kept. Only a plan's retries carry them
/// ([`VisibilityGraph::build_retry`]).
fn append_corner_arcs(
    shape: &Shape,
    radius_m: f64,
    usable: impl Fn(Point2d) -> bool,
    keep: impl Fn(Point2d) -> bool,
    out: &mut Vec<Point2d>,
) {
    let rectangle;
    let ring: &[Point2d] = match shape {
        Shape::Rectangle { min, max } => {
            rectangle = [
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ];
            &rectangle
        }
        Shape::Polygon { vertices } => vertices,
        Shape::Circle { .. } => return,
    };
    let mut nodes = Vec::new();
    for_each_ccw_corner(ring, |prev, corner, next| {
        if corner_turn(prev, corner, next) <= 0.0 {
            return;
        }
        nodes.clear();
        corner_nodes(prev, corner, next, radius_m, &mut nodes);
        if nodes.iter().all(|&node| usable(node)) {
            return;
        }
        let pieces = corner_arc_pieces(prev, corner, next);
        nodes.clear();
        corner_arc_nodes(prev, corner, next, radius_m, pieces, &mut nodes);
        out.extend(nodes.iter().copied().filter(|&node| keep(node)));
    });
}

/// the circumscribed nodes round every convex corner of `shape` at
/// `floor_m`, where an end parked against it stands. A contact node needs
/// no closer spacing than half a corner arc's ([`corner_arc_pieces`]):
/// at most 60 degrees apart, out by at most 1.16 times the floor. A corner
/// keeps the arc's spacing where a node that far out would lose contact,
/// standing `robot_radius_m` or more from the corner, or where `admitted`
/// refuses one: the nodes between then keep nearer the obstacle.
fn append_contact_arcs(
    shape: &Shape,
    floor_m: f64,
    robot_radius_m: f64,
    admitted: impl Fn(Point2d) -> bool,
    out: &mut Vec<Point2d>,
) {
    let rectangle;
    let ring: &[Point2d] = match shape {
        Shape::Rectangle { min, max } => {
            rectangle = [
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ];
            &rectangle
        }
        Shape::Polygon { vertices } => vertices,
        Shape::Circle { .. } => return,
    };
    for_each_ccw_corner(ring, |prev, corner, next| {
        if corner_turn(prev, corner, next) <= 0.0 {
            return;
        }
        let pieces = corner_arc_pieces(prev, corner, next);
        let from = out.len();
        corner_arc_nodes(prev, corner, next, floor_m, (pieces / 2).max(1), out);
        if out[from..]
            .iter()
            .any(|&node| distance(node, corner) >= robot_radius_m || !admitted(node))
        {
            out.truncate(from);
            corner_arc_nodes(prev, corner, next, floor_m, pieces, out);
        }
    });
}

/// the corner and arc nodes the field bounds (`node_bounds`) refuse whose
/// centers still stand inside them, each admitted by the keep-ins and
/// clear of every obstacle ([`SweepCtx::clears_node`]). The bounds hold
/// every corner node the robot's reach off the walls, so a robot nearer a
/// wall than that, between an obstacle and the wall, finds no node to
/// round the obstacle by; these are the nodes a plan's retry enables as
/// near the wall as its start or goal stands
/// ([`PlanSweep::enables_wall_node`]).
pub(crate) fn wall_band_candidates(
    hard_obstacles: &[&Obstacle],
    robot_radius_m: f64,
    keep_in: &[crate::field::KeepIn],
    node_bounds: &[crate::field::KeepIn],
    sweep: &SweepCtx,
) -> Vec<Point2d> {
    let mut out = Vec::new();
    if node_bounds.is_empty() {
        return out;
    }
    let corner_radius_m = sweep.corner_radius_m(robot_radius_m);
    let usable = |node: Point2d| {
        admits_corner(sweep, keep_in, node_bounds, node, robot_radius_m)
            && sweep.clears_node(node, hard_obstacles, corner_radius_m)
    };
    let keep = |node: Point2d| {
        !admits_corner(sweep, &[], node_bounds, node, robot_radius_m)
            && node_bounds.iter().all(|k| k.allows_center(node, 0.0))
            && admits_corner(sweep, keep_in, &[], node, robot_radius_m)
            && sweep.clears_node(node, hard_obstacles, corner_radius_m)
    };
    let mut corners = Vec::new();
    for o in hard_obstacles {
        corners.clear();
        append_inflated_corners(&o.shape, corner_radius_m, &mut corners);
        out.extend(corners.iter().copied().filter(|&node| keep(node)));
        append_corner_arcs(&o.shape, corner_radius_m, usable, keep, &mut out);
    }
    out
}

/// Generate `count` points evenly spaced around a circle. Used to
/// approximate a circle's "corners" as graph nodes.
fn expand_circle(center: Point2d, r: f64, count: usize, out: &mut Vec<Point2d>) {
    use std::f64::consts::PI;
    for i in 0..count {
        let angle = 2.0 * PI * (i as f64) / (count as f64);
        out.push(Point2d::new(
            center.x_m + r * angle.cos_p(),
            center.y_m + r * angle.sin_p(),
        ));
    }
}

// slide-out nodes
//
// a start or goal parked inside an obstacle's clearance band leaves it by
// edges that come no closer to the obstacle than the endpoint stands. Moving
// straight away from the face is one way out; sliding along the face at the
// endpoint's own offset is the other, and in a gap it is the only one: a
// tower 1 m off the field wall leaves a point robot of 0.51 m no node behind
// it, since the field bounds drop every corner node within the radius of
// the wall. A slide-out node is where such a slide ends: on the line through
// the endpoint parallel to a face the endpoint is parked against (a circle's
// tangent), at the point where the line leaves the clearance region of every
// obstacle it runs through. It stands clear of every obstacle, as a corner
// node does, and joins the graph by the same edge test. Only a plan's
// retries carry them.

/// the region a robot center must stay outside of to clear one obstacle, as
/// a slide line meets it. Convex, so a line leaves it once.
enum ClearanceRegion {
    /// the half-planes `nx * x + ny * y <= h`, each normal a unit vector.
    Planes(Vec<(f64, f64, f64)>),
    Disc {
        center: Point2d,
        radius_m: f64,
    },
}

/// how far inside a region (m) a point must stand to count as inside it,
/// so a point a slide has just carried onto its boundary reads as out.
const REGION_INSIDE_M: f64 = 1e-9;

impl ClearanceRegion {
    fn holds(&self, p: Point2d) -> bool {
        match self {
            ClearanceRegion::Planes(planes) => planes
                .iter()
                .all(|&(nx, ny, h)| h - (nx * p.x_m + ny * p.y_m) > REGION_INSIDE_M),
            ClearanceRegion::Disc { center, radius_m } => {
                distance(p, *center) < radius_m - REGION_INSIDE_M
            }
        }
    }

    /// how far from `p`, which it holds, the line along the unit direction
    /// `dir` leaves the region; `None` when it never does.
    fn exit(&self, p: Point2d, dir: (f64, f64)) -> Option<f64> {
        match self {
            ClearanceRegion::Planes(planes) => planes
                .iter()
                .filter_map(|&(nx, ny, h)| {
                    let rate = nx * dir.0 + ny * dir.1;
                    (rate > 0.0).then(|| (h - (nx * p.x_m + ny * p.y_m)) / rate)
                })
                .reduce(f64::min),
            ClearanceRegion::Disc { center, radius_m } => {
                let (qx, qy) = (p.x_m - center.x_m, p.y_m - center.y_m);
                let b = qx * dir.0 + qy * dir.1;
                let c = qx * qx + qy * qy - radius_m * radius_m;
                Some(-b + (b * b - c).max(0.0).sqrt())
            }
        }
    }
}

/// a rectangle's or polygon's outline, or its convex hull when it is not
/// convex, counter-clockwise; empty for a circle or a degenerate polygon.
fn ccw_hull(shape: &Shape) -> Vec<Point2d> {
    let ring = match shape {
        Shape::Rectangle { min, max } => {
            return vec![
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ]
        }
        Shape::Polygon { vertices } => crate::field::convex_hull(vertices.clone()),
        Shape::Circle { .. } => return Vec::new(),
    };
    ccw(ring)
}

/// `ring` counter-clockwise, or empty when it encloses no area.
fn ccw(mut ring: Vec<Point2d>) -> Vec<Point2d> {
    orient_ccw(&mut ring);
    ring
}

/// turn `ring` counter-clockwise in place, or empty it when it encloses no
/// area. The winding is the exact sign of the ring's area
/// ([`crate::geometry::ring_area_sign`]): a sliver whose rounded area has
/// the wrong sign would otherwise turn its sides' normals inward. Outside
/// the exact sum's domain the rounded area decides.
fn orient_ccw(ring: &mut Vec<Point2d>) {
    let n = ring.len();
    let sign = crate::geometry::ring_area_sign(ring).unwrap_or_else(|| {
        let area2: f64 = (0..n)
            .map(|i| {
                let (a, b) = (ring[i], ring[(i + 1) % n]);
                a.x_m * b.y_m - b.x_m * a.y_m
            })
            .sum();
        // a NaN area keeps the ring as it is
        if area2 < 0.0 {
            -1
        } else if area2 == 0.0 {
            0
        } else {
            1
        }
    });
    if n < 3 || sign == 0 {
        ring.clear();
    } else if sign < 0 {
        ring.reverse();
    }
}

/// [`ccw_hull`] into `ring`, `points` a buffer for a polygon's vertices.
fn ccw_hull_into(shape: &Shape, points: &mut Vec<Point2d>, ring: &mut Vec<Point2d>) {
    ring.clear();
    match shape {
        Shape::Rectangle { min, max } => ring.extend_from_slice(&[
            Point2d::new(min.x_m, min.y_m),
            Point2d::new(max.x_m, min.y_m),
            Point2d::new(max.x_m, max.y_m),
            Point2d::new(min.x_m, max.y_m),
        ]),
        Shape::Polygon { vertices } => {
            points.clear();
            points.extend_from_slice(vertices);
            crate::field::convex_hull_into(points, ring);
            orient_ccw(ring);
        }
        Shape::Circle { .. } => {}
    }
}

/// a polygon and its convex pieces as polygons, each with whether it is a
/// merged one ([`crate::geometry::merge_pieces`]); `None` when it is convex
type PolygonPieces = (Shape, Option<(Vec<Shape>, Vec<bool>)>);

/// how many polygons a [`PieceStore`] keeps; past it a polygon is split
/// for each plan that reads it
const PIECE_STORE_POLYGONS: usize = 64;

/// the convex pieces of every polygon the plans over one cache have split,
/// by the bits of the polygon's vertices. A polygon's pieces are a function
/// of its vertices alone ([`convex_piece_shapes`]), so the plans of every
/// key over a pack share one split of each obstacle, as a key's own plans
/// share theirs ([`CornerSubgraph::pieces`]): a turning leg plans over a key
/// of its own, and a traced outline of 200 points took about a third of
/// such a plan to split.
///
/// It keeps the planning outlines of dense polygons the same way
/// ([`planning_outline`]), by the bits of the vertices and the radius: a
/// plan and the spline fit after it each simplified a traced outline of 200
/// points again, about a tenth of such a plan.
#[derive(Default)]
pub(crate) struct PieceStore(
    std::sync::Mutex<Vec<(Vec<u64>, PolygonSplit)>>,
    std::sync::Mutex<Vec<(Vec<u64>, Option<Shape>)>>,
);

/// a polygon's convex pieces and which of them merge several
/// ([`convex_piece_shapes`]), or none for a convex polygon
type PolygonSplit = Option<(Vec<Shape>, Vec<bool>)>;

impl PieceStore {
    /// split `shape` into the store ahead of the plans that read it
    pub(crate) fn split(&self, shape: &Shape) {
        let _ = self.pieces(shape);
    }

    /// `shape`'s convex pieces, from the store when a plan has split it
    /// before. A store held by another thread is passed over, and the
    /// polygon split here into the same pieces.
    fn pieces(&self, shape: &Shape) -> PolygonSplit {
        let Shape::Polygon { vertices } = shape else {
            return convex_piece_shapes(shape);
        };
        let key: Vec<u64> = vertices
            .iter()
            .flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
            .collect();
        if let Some(kept) = crate::pathfinding::lock_if_free(&self.0) {
            if let Some((_, pieces)) = kept
                .iter()
                .find(|(words, _)| crate::pathfinding::words_equal(words, &key))
            {
                return pieces.clone();
            }
        }
        let pieces = convex_piece_shapes(shape);
        if let Some(mut kept) = crate::pathfinding::lock_if_free(&self.0) {
            if kept.len() < PIECE_STORE_POLYGONS {
                kept.push((key, pieces.clone()));
            }
        }
        pieces
    }

    /// [`planning_outline`] of `shape` at `robot_radius_m`, from the store
    /// when a plan has made it before. A store held by another thread is
    /// passed over, and the outline made here.
    fn outline(&self, shape: &Shape, robot_radius_m: f64) -> Option<Shape> {
        let Shape::Polygon { vertices } = shape else {
            return None;
        };
        if vertices.len() < SIMPLIFY_MIN_VERTICES {
            return None;
        }
        let key: Vec<u64> = vertices
            .iter()
            .flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
            .chain([robot_radius_m.to_bits()])
            .collect();
        if let Some(kept) = crate::pathfinding::lock_if_free(&self.1) {
            if let Some((_, outline)) = kept
                .iter()
                .find(|(words, _)| crate::pathfinding::words_equal(words, &key))
            {
                return outline.clone();
            }
        }
        let outline = planning_outline(shape, robot_radius_m);
        if let Some(mut kept) = crate::pathfinding::lock_if_free(&self.1) {
            if kept.len() < PIECE_STORE_POLYGONS {
                kept.push((key, outline.clone()));
            }
        }
        outline
    }
}

/// a shape and an outline's [`overlap_planes`] against each of its convex
/// pieces
type ShapePlanes = (Shape, Vec<Vec<(f64, f64, f64)>>);

/// [`crate::geometry::convex_pieces`] as polygons, slivers merged
/// ([`crate::geometry::merge_pieces`]), each with whether it is a merged one
fn convex_piece_shapes(shape: &Shape) -> Option<(Vec<Shape>, Vec<bool>)> {
    crate::geometry::convex_pieces(shape).map(|pieces| {
        crate::geometry::merge_pieces(pieces)
            .into_iter()
            .map(|(vertices, merged)| (Shape::Polygon { vertices }, merged))
            .unzip()
    })
}

/// the unit outward normal of the side `a -> b` of a counter-clockwise ring
/// (to the right of its direction), or `None` for a side of no length.
fn outward_normal(a: Point2d, b: Point2d) -> Option<(f64, f64)> {
    let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let len = (dx * dx + dy * dy).sqrt();
    (len > 1e-12).then(|| (dy / len, -dx / len))
}

/// the region a node must stand outside of to clear `shape` as a corner
/// node at `corner_radius_m` clears it: the shape's faces moved out by that
/// radius, cut by a chord tangent to it at every corner sharper than 60
/// degrees (the corner's bevel nodes lie on that chord), or a circle grown by
/// it. A polygon is taken by its convex hull; the caller passes a polygon
/// that is not convex piece by piece. A node on its boundary stands
/// the corner radius off the nearest face, as far past contact as a corner
/// node, so a curve rounding the route there keeps clear of the shape.
fn clearance_region(shape: &Shape, corner_radius_m: f64) -> Option<ClearanceRegion> {
    if let Shape::Circle { center, radius_m } = shape {
        return Some(ClearanceRegion::Disc {
            center: *center,
            radius_m: radius_m + corner_radius_m,
        });
    }
    let ring = ccw_hull(shape);
    let n = ring.len();
    let sides = ring_sides(&ring);
    if n == 0 || sides.len() != n {
        return None;
    }
    let mut planes: Vec<(f64, f64, f64)> = sides
        .iter()
        .map(|&(nx, ny, h)| (nx, ny, h + corner_radius_m))
        .collect();
    for i in 0..n {
        let (a, b) = (sides[(i + n - 1) % n], sides[i]);
        if a.0 * b.0 + a.1 * b.1 < -0.5 {
            let (mx, my) = (a.0 + b.0, a.1 + b.1);
            let len = (mx * mx + my * my).sqrt();
            if len > 1e-12 {
                let (mx, my) = (mx / len, my / len);
                let c = ring[i];
                planes.push((mx, my, mx * c.x_m + my * c.y_m + corner_radius_m));
            }
        }
    }
    Some(ClearanceRegion::Planes(planes))
}

impl SweepCtx {
    /// whether `region` admits a node at `node` that may stand as near its
    /// edge as `ends` do: wherever [`Self::allows_center`] admits a corner
    /// node, and otherwise no nearer any side of the region than the end
    /// nearest that side stands, and never with the center past the side.
    /// An outline that turns with its edges can reach its circumradius
    /// toward the side from a node, while the end may face along the side
    /// and reach only the outline's least half-width; the end then counts
    /// that much farther off, so the robot at the node overhangs the side no
    /// more than it does at the end, however either is turned.
    fn allows_as_near_as(
        &self,
        region: &crate::field::KeepIn,
        ends: &[Point2d],
        node: Point2d,
        robot_radius_m: f64,
    ) -> bool {
        let erosion = self.corner_radius_m(robot_radius_m);
        let turn = match &self.model {
            ClearanceModel::Swept {
                outline,
                travel_aligned: true,
                ..
            } => (erosion - least_half_width(outline)).max(0.0),
            _ => 0.0,
        };
        match region {
            crate::field::KeepIn::Rect { min, max } => {
                // the lowest and highest center a corner node may have on
                // each axis
                let (lo, hi) = match &self.model {
                    ClearanceModel::Swept {
                        bounds: (lo, hi),
                        travel_aligned: false,
                        ..
                    } => (
                        Point2d::new(min.x_m - lo.x_m, min.y_m - lo.y_m),
                        Point2d::new(max.x_m - hi.x_m, max.y_m - hi.y_m),
                    ),
                    _ => (
                        Point2d::new(min.x_m + erosion, min.y_m + erosion),
                        Point2d::new(max.x_m - erosion, max.y_m - erosion),
                    ),
                };
                let (lo, hi) = ends.iter().fold((lo, hi), |(lo, hi), end| {
                    (
                        Point2d::new(lo.x_m.min(end.x_m + turn), lo.y_m.min(end.y_m + turn)),
                        Point2d::new(hi.x_m.max(end.x_m - turn), hi.y_m.max(end.y_m - turn)),
                    )
                });
                node.x_m >= lo.x_m.max(min.x_m)
                    && node.x_m <= hi.x_m.min(max.x_m)
                    && node.y_m >= lo.y_m.max(min.y_m)
                    && node.y_m <= hi.y_m.min(max.y_m)
            }
            crate::field::KeepIn::Circle { center, radius_m } => {
                let reach = ends
                    .iter()
                    .map(|&end| distance(end, *center) - turn)
                    .fold(radius_m - erosion, f64::max)
                    .min(*radius_m);
                distance(node, *center) <= reach
            }
        }
    }
}

impl SweepCtx {
    /// the box every node of a plan between `ends` stands in, with the
    /// field bounds the rectangle `field`: the centers at which
    /// [`Self::allows_center`] admits a corner node, widened to take in both
    /// ends. Corner, arc and outline-corner nodes are admitted only there
    /// ([`admits_corner`]); wall-band, slide-out and contact nodes only
    /// where [`Self::allows_as_near_as`] admits them, no nearer a side than
    /// the corner nodes or an end, which this box holds too. The route's
    /// edges join nodes, so they run inside it as well.
    pub(crate) fn node_box(
        &self,
        (min, max): (Point2d, Point2d),
        ends: [Point2d; 2],
        robot_radius_m: f64,
    ) -> (Point2d, Point2d) {
        let (lo, hi) = match &self.model {
            ClearanceModel::Swept {
                bounds: (lo, hi),
                travel_aligned: false,
                ..
            } => (
                Point2d::new(min.x_m - lo.x_m, min.y_m - lo.y_m),
                Point2d::new(max.x_m - hi.x_m, max.y_m - hi.y_m),
            ),
            _ => {
                let erosion = self.corner_radius_m(robot_radius_m);
                (
                    Point2d::new(min.x_m + erosion, min.y_m + erosion),
                    Point2d::new(max.x_m - erosion, max.y_m - erosion),
                )
            }
        };
        ends.iter().fold((lo, hi), |(lo, hi), end| {
            (
                Point2d::new(lo.x_m.min(end.x_m), lo.y_m.min(end.y_m)),
                Point2d::new(hi.x_m.max(end.x_m), hi.y_m.max(end.y_m)),
            )
        })
    }
}

/// how near an end outside the field bounds, in corner radii, a wall-band
/// candidate may stand and be enabled by it ([`PlanSweep::enables_wall_node`])
const OUTSIDE_END_REACH: f64 = 2.0;

/// the field bounds (`node_bounds`) `end` stands outside of, when it does:
/// the first rectangle that does not allow its center
fn outside_bounds(
    end: Point2d,
    node_bounds: &[crate::field::KeepIn],
) -> Option<(Point2d, Point2d)> {
    node_bounds.iter().find_map(|region| match region {
        crate::field::KeepIn::Rect { min, max } if !region.allows_center(end, 0.0) => {
            Some((*min, *max))
        }
        _ => None,
    })
}

/// whether the move from `end`, outside the box `lo`..`hi`, to `other`
/// comes into the box no more than `beyond_m` past the end's own way
/// straight in: how far it runs before it enters, against the distance
/// from the end to the box
fn comes_in_within(
    end: Point2d,
    other: Point2d,
    (lo, hi): (Point2d, Point2d),
    beyond_m: f64,
) -> bool {
    let (a, b) = (end, other);
    let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    // where the segment enters the box, by slab
    let mut enter = 0.0f64;
    let mut leave = 1.0f64;
    for (from, rate, low, high) in [(a.x_m, dx, lo.x_m, hi.x_m), (a.y_m, dy, lo.y_m, hi.y_m)] {
        if rate == 0.0 {
            if from < low || from > high {
                return false;
            }
        } else {
            let (t0, t1) = ((low - from) / rate, (high - from) / rate);
            enter = enter.max(t0.min(t1));
            leave = leave.min(t0.max(t1));
        }
    }
    let straight_in = distance(
        a,
        Point2d::new(a.x_m.clamp(lo.x_m, hi.x_m), a.y_m.clamp(lo.y_m, hi.y_m)),
    );
    enter <= leave && enter * (dx * dx + dy * dy).sqrt() <= straight_in + beyond_m
}

/// whether a move from the end `end` to `other` comes into the field
/// bounds (`node_bounds`) as a graph edge from that end must
/// ([`EdgeRules::comes_in`]); always, when `end` stands inside them
pub(crate) fn comes_into_bounds(
    end: Point2d,
    other: Point2d,
    node_bounds: &[crate::field::KeepIn],
    ctx: &SweepCtx,
    robot_radius_m: f64,
) -> bool {
    outside_bounds(end, node_bounds).map_or(true, |bounds| {
        comes_in_within(
            end,
            other,
            bounds,
            OUTSIDE_END_REACH * ctx.corner_radius_m(robot_radius_m),
        )
    })
}

/// the least distance from the robot center to a side of the convex hull
/// of `outline`: how far the outline reaches toward a wall when turned to
/// reach least far.
fn least_half_width(outline: &[Point2d]) -> f64 {
    let mut ring = crate::field::convex_hull(outline.to_vec());
    orient_ccw(&mut ring);
    ring_sides(&ring)
        .iter()
        .map(|&(_, _, h)| h)
        .fold(f64::INFINITY, f64::min)
        .max(0.0)
}

/// the unit directions a parked `endpoint` may slide along against `shape`:
/// both ways along each face it stands on or outside of and within `reach_m`
/// of, and both ways along the line through it that supports the shape's
/// convex hull at the hull's nearest point (for a circle, the tangent). No
/// point of that line stands nearer the hull than the endpoint does; it is
/// a face's line when the endpoint faces one, and past a corner it is the
/// tangent that clears the corner.
fn slide_directions(endpoint: Point2d, shape: &Shape, reach_m: f64, out: &mut Vec<(f64, f64)>) {
    let mut along = |nearest: Point2d| {
        let (dx, dy) = (endpoint.x_m - nearest.x_m, endpoint.y_m - nearest.y_m);
        let len = (dx * dx + dy * dy).sqrt();
        if len > 1e-12 {
            out.push((-dy / len, dx / len));
            out.push((dy / len, -dx / len));
        }
    };
    if let Shape::Circle { center, .. } = shape {
        along(*center);
        return;
    }
    let ring = ccw_hull(shape);
    let n = ring.len();
    let mut nearest: Option<(f64, Point2d)> = None;
    let mut faces = Vec::new();
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        let Some((nx, ny)) = outward_normal(a, b) else {
            continue;
        };
        let (px, py) = (b.x_m - a.x_m, b.y_m - a.y_m);
        let t = (((endpoint.x_m - a.x_m) * px + (endpoint.y_m - a.y_m) * py) / (px * px + py * py))
            .clamp(0.0, 1.0);
        let foot = Point2d::new(a.x_m + t * px, a.y_m + t * py);
        let gap = distance(endpoint, foot);
        if nearest.map_or(true, |(best, _)| gap < best) {
            nearest = Some((gap, foot));
        }
        let offset = nx * (endpoint.x_m - a.x_m) + ny * (endpoint.y_m - a.y_m);
        if offset >= 0.0 && gap < reach_m + 1e-6 {
            // the face runs along (-ny, nx)
            faces.push((-ny, nx));
            faces.push((ny, -nx));
        }
    }
    if let Some((_, foot)) = nearest {
        along(foot);
    }
    for dir in faces {
        if !out.contains(&dir) {
            out.push(dir);
        }
    }
}

/// where a slide from `from` along the unit direction `dir` leaves every
/// region in `regions` it runs into; `None` when `from` stands in none of
/// them, or the slide never gets out.
fn slide_out(from: Point2d, dir: (f64, f64), regions: &[ClearanceRegion]) -> Option<Point2d> {
    let mut travelled = 0.0;
    let mut p = from;
    for _ in 0..=regions.len() {
        let Some(region) = regions.iter().find(|r| r.holds(p)) else {
            return (travelled > 0.0).then_some(p);
        };
        travelled += region.exit(p, dir)?;
        p = Point2d::new(from.x_m + dir.0 * travelled, from.y_m + dir.1 * travelled);
    }
    None
}

/// append `endpoint`'s slide-out nodes to `out`: one at the end of each
/// slide along an obstacle it is parked against (on its `escape` list and
/// not a region it stands inside), admitted like a corner node by the
/// obstacles, no nearer a keep-in's or the field's edge than the endpoint
/// stands ([`SweepCtx::allows_as_near_as`]), and joined to the endpoint by an
/// edge. Every node is placed with arithmetic and square roots alone, so
/// native and wasm32 builds put it on the same bits. An endpoint a keep-in
/// isolates gets none.
#[allow(clippy::too_many_arguments)]
fn slide_out_nodes(
    endpoint: Point2d,
    escape: &[usize],
    contained: &[usize],
    hard_obstacles: &[&Obstacle],
    robot_radius_m: f64,
    keep_in: &[crate::field::KeepIn],
    node_bounds: &[crate::field::KeepIn],
    sweep: &SweepCtx,
    regions: &[ClearanceRegion],
    out: &mut Vec<Point2d>,
) {
    if !keep_in
        .iter()
        .all(|k| k.allows_center(endpoint, -KEEP_IN_ENDPOINT_SLACK_M))
    {
        return;
    }
    let corner_radius_m = sweep.corner_radius_m(robot_radius_m);
    let hull = sweep.field_frame_hull();
    let mut scratch = PenetrationScratch::default();
    let mut dirs = Vec::new();
    // a shape that is not convex slides along its convex pieces, the
    // pieces its depth is measured by
    let pieces = escape
        .iter()
        .filter(|k| !contained.contains(k))
        .map(|&k| sweep.convex_pieces_of(k, &hard_obstacles[k].shape))
        .collect::<Vec<_>>();
    for shape in pieces.iter().flat_map(|pieces| pieces.iter()) {
        slide_directions(endpoint, shape, sweep.reach_m(), &mut dirs);
        // an outline that does not turn is as deep as the side of the
        // centers overlapping the shape that the endpoint stands nearest;
        // along that side the depth cannot rise, whichever outline the side
        // comes from
        if let Some(Penetration::Planes(planes)) =
            hull.and_then(|hull| Penetration::new(hull, shape, &mut scratch))
        {
            let depth = planes
                .iter()
                .map(|&(nx, ny, h)| h - (nx * endpoint.x_m + ny * endpoint.y_m))
                .fold(f64::INFINITY, f64::min);
            if depth > 0.0 {
                for &(nx, ny, h) in planes {
                    if h - (nx * endpoint.x_m + ny * endpoint.y_m) <= depth + CLEARANCE_EPS_M {
                        dirs.push((-ny, nx));
                        dirs.push((ny, -nx));
                    }
                }
            }
        }
    }
    for dir in dirs {
        let Some(node) = slide_out(endpoint, dir, regions) else {
            continue;
        };
        // a node its endpoint cannot reach is left out: it would cost a row
        // of edges and serve no route from that endpoint. Two slide lines
        // that are one line (a face's and the line supporting the hull at
        // the endpoint's nearest point on it) give one node, however their
        // directions round.
        if !out
            .iter()
            .any(|&other| distance(other, node) <= SAME_NODE_M)
            && keep_in
                .iter()
                .chain(node_bounds)
                .all(|k| sweep.allows_as_near_as(k, &[endpoint], node, robot_radius_m))
            && sweep.clears_node(node, hard_obstacles, corner_radius_m)
            && edge_line_of_sight(
                endpoint,
                node,
                hard_obstacles,
                sweep,
                escape,
                &[],
                contained,
                &[],
                false,
            )
        {
            out.push(node);
        }
    }
}

/// how near two nodes a plan adds stand to count as one (m)
const SAME_NODE_M: f64 = 1e-9;

// contact nodes and outline corners
//
// a start or goal parked against an obstacle may have no straight way out
// that keeps its depth: a robot parked against a hexagonal hub to score, or
// held in a gap between two elements, has to follow the obstacle round a corner
// at the depth it stands before it can leave. Contact nodes carry its
// contact run on: points around that obstacle where the robot stands as
// near it, or as deep in it, as the end does. An edge within the run keeps
// in contact the whole way, and the run is entered only from its start and
// left only toward its goal. Outline corners are a held or rotating
// outline's exact corner nodes: the corners of the centers at which it
// touches an obstacle, where the corner nodes at the outline's circumradius
// stand too far off to pass a gap the outline fits. Only a plan's last
// retry carries either.

/// how far past touching an obstacle an outline corner stands (m): ten
/// outline skins, so the tested outline reads as clear of the obstacle at
/// the node and along the sides between two of them.
const OUTLINE_CORNER_GAP_M: f64 = 10.0 * OUTLINE_SKIN_M;

/// the corners of the centers at which the outline `hull` touches the
/// convex `piece` (their Minkowski difference), counter-clockwise.
fn touching_polygon(piece: &Shape, hull: &OutlineHull) -> Vec<Point2d> {
    let ring = ccw_hull(piece);
    let mut points = Vec::with_capacity(ring.len() * hull.ring.len());
    for p in &ring {
        for h in &hull.ring {
            points.push(Point2d::new(p.x_m - h.x_m, p.y_m - h.y_m));
        }
    }
    let mut polygon = crate::field::convex_hull(points);
    orient_ccw(&mut polygon);
    polygon
}

/// append the corners of the convex counter-clockwise `ring` with every
/// side moved out by `offset_m` (in, when negative), each side keeping its
/// direction: a corner moves along its miter.
fn offset_corners(ring: &[Point2d], offset_m: f64, out: &mut Vec<Point2d>) {
    let n = ring.len();
    for i in 0..n {
        let (prev, corner, next) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        let (Some(a), Some(b)) = (outward_normal(prev, corner), outward_normal(corner, next))
        else {
            continue;
        };
        let turn = 1.0 + a.0 * b.0 + a.1 * b.1;
        if turn <= 1e-9 {
            continue;
        }
        out.push(Point2d::new(
            corner.x_m + offset_m * (a.0 + b.0) / turn,
            corner.y_m + offset_m * (a.1 + b.1) / turn,
        ));
    }
}

/// a held or rotating outline's corner nodes: the corners of the centers
/// at which it touches each obstacle's convex pieces, moved out by
/// [`OUTLINE_CORNER_GAP_M`], each admitted like a corner node by the
/// keep-ins and the field bounds and clear of every obstacle. Only an
/// obstacle one of whose own corner nodes is unusable gets them: where every
/// corner keeps its node the outline passes as that node lets it, and every
/// outline corner adds a row to each endpoint. None in point mode, for an
/// outline that turns with its edges, or against a circle.
fn outline_corners(
    hard_obstacles: &[&Obstacle],
    robot_radius_m: f64,
    keep_in: &[crate::field::KeepIn],
    node_bounds: &[crate::field::KeepIn],
    sweep: &SweepCtx,
) -> Vec<Point2d> {
    let Some(hull) = sweep.field_frame_hull() else {
        return Vec::new();
    };
    let corner_radius_m = sweep.corner_radius_m(robot_radius_m);
    let usable = |node: Point2d| {
        admits_corner(sweep, keep_in, node_bounds, node, robot_radius_m)
            && sweep.clears_node(node, hard_obstacles, corner_radius_m)
    };
    let mut out = Vec::new();
    let mut corners = Vec::new();
    for (k, o) in hard_obstacles.iter().enumerate() {
        if matches!(o.shape, Shape::Circle { .. }) {
            continue;
        }
        corners.clear();
        append_inflated_corners(&o.shape, corner_radius_m, &mut corners);
        if corners.iter().all(|&node| usable(node)) {
            continue;
        }
        for piece in sweep.convex_pieces_of(k, &o.shape).iter() {
            corners.clear();
            offset_corners(
                &touching_polygon(piece, hull),
                OUTLINE_CORNER_GAP_M,
                &mut corners,
            );
            out.extend(corners.iter().copied().filter(|&node| {
                admits_corner(sweep, keep_in, node_bounds, node, robot_radius_m)
                    && sweep.clears_node(node, hard_obstacles, corner_radius_m)
            }));
        }
    }
    out
}

/// append `endpoint`'s contact nodes to `nodes`, and to `contact` the
/// obstacles each stands in contact with: for each convex piece of an
/// obstacle it is parked against (on its `escape` list and not a region it
/// stands inside) that it stands in the band of, the corners of the centers
/// at which the robot stands as near that piece, or as deep in it, as the
/// endpoint does. In point mode they are the circumscribed arc nodes round
/// each of the piece's corners at the endpoint's own distance, so a run may
/// follow the arc an end past a corner stands on, and a circle's padded
/// ring at that distance; a held or rotating outline's are the corners of
/// its touching polygon moved in by the endpoint's depth. Each is kept only
/// when it stands no nearer, or no deeper in, any piece of those obstacles
/// than the endpoint ([`SweepCtx::keeps_to_run`]), clear of every other
/// obstacle, and no nearer a wall or a keep-in's edge
/// ([`SweepCtx::allows_as_near_as`]). An outline that turns with its edges
/// gets none. Arithmetic and square roots place every node.
#[allow(clippy::too_many_arguments)]
fn contact_nodes(
    endpoint: Point2d,
    escape: &[usize],
    contained: &[usize],
    hard_obstacles: &[&Obstacle],
    robot_radius_m: f64,
    keep_in: &[crate::field::KeepIn],
    node_bounds: &[crate::field::KeepIn],
    sweep: &SweepCtx,
    (nodes, contact, pieces, exact): ContactLists,
) {
    let hull = sweep.field_frame_hull();
    if !sweep.is_point() && hull.is_none() {
        return;
    }
    let parked: Vec<usize> = escape
        .iter()
        .copied()
        .filter(|k| !contained.contains(k))
        .collect();
    let mut scratch = PenetrationScratch::default();
    let mut candidates = Vec::new();
    let admitted = |node: Point2d| {
        sweep.keeps_to_run(
            endpoint,
            &parked,
            node,
            node,
            hard_obstacles,
            robot_radius_m,
            false,
        ) && keep_in
            .iter()
            .chain(node_bounds)
            .all(|region| sweep.allows_as_near_as(region, &[endpoint], node, robot_radius_m))
    };
    // a contact run follows the authored outline behind a stand-in, as its
    // edges are judged
    for &k in &parked {
        let shape = sweep.run_shape(k, &hard_obstacles[k].shape);
        for piece in sweep.convex_pieces_of(k, shape).iter() {
            match hull {
                None => {
                    let floor = point_shape_distance(endpoint, piece);
                    if floor > 1e-6 && floor < robot_radius_m {
                        // an end past a corner stands on the arc round it at
                        // its distance; the arc's circumscribed nodes let it
                        // follow the arc, and a circle's padded ring does
                        match piece {
                            Shape::Circle { .. } => {
                                append_inflated_corners(piece, floor, &mut candidates)
                            }
                            _ => append_contact_arcs(
                                piece,
                                floor,
                                robot_radius_m,
                                admitted,
                                &mut candidates,
                            ),
                        }
                    }
                }
                Some(hull) if !matches!(piece, Shape::Circle { .. }) => {
                    let floor = Penetration::new(hull, piece, &mut scratch)
                        .map_or(0.0, |depth| depth.depth(endpoint));
                    if floor > 1e-6 {
                        offset_corners(&touching_polygon(piece, hull), -floor, &mut candidates);
                    }
                }
                Some(_) => {}
            }
        }
    }
    for node in candidates {
        if nodes.contains(&node) || !admitted(node) {
            continue;
        }
        let touching: Vec<usize> = parked
            .iter()
            .copied()
            .filter(|&k| sweep.touches(node, k, sweep.run_shape(k, &hard_obstacles[k].shape)))
            .collect();
        pieces.push(
            (touching.iter())
                .map(|&k| {
                    sweep.touched_pieces(node, k, sweep.run_shape(k, &hard_obstacles[k].shape))
                })
                .collect(),
        );
        exact.push(sweep.keeps_to_run(
            endpoint,
            &parked,
            node,
            node,
            hard_obstacles,
            robot_radius_m,
            true,
        ));
        nodes.push(node);
        contact.push(touching);
    }
}

/// Line-of-sight against a prebuilt [`SweepCtx`], for callers doing many
/// checks over the same obstacle set (smoothing).
///
/// True when the robot, moving in a straight line from `a` to `b`, clears every
/// given obstacle: the swept footprint when the context carries one, else the
/// swept circle of the robot radius. This is the inner loop of graph
/// construction. Each obstacle check is O(edges-in-shape), so one call is O(sum
/// of obstacle edges); an FRC field runs about 50 obstacle edges in total.
pub(crate) fn line_of_sight_with_ctx(
    a: Point2d,
    b: Point2d,
    obstacles: &[&crate::field::Obstacle],
    ctx: &SweepCtx,
) -> bool {
    line_of_sight_with_escape(a, b, obstacles, ctx, &[], &[], &[], &[])
}

/// the robot's clearance model for one graph build or smoothing pass.
///
/// two models exist. With an exact footprint the outline is swept along each
/// candidate edge (`Swept`). Without one the robot is the circle of
/// `robot_radius_m` about its center (`Point`), and an edge is clear when the
/// swept circle clears every obstacle: the raw segment crosses nothing and
/// stays `robot_radius_m` from every obstacle vertex (a circle's center by its
/// own radius more). Corner nodes already sit on that clearance ring, so the
/// circle rule is what makes the space between two nodes as clear as the nodes
/// themselves.
///
/// per-build constants are hoisted here so the O(n^2) edge loop doesn't
/// recompute them per edge: the extension-applied outline (one allocation
/// instead of one per edge) and every obstacle's AABB (obstacles don't move
/// during a build). The per-edge working buffers live here too, so an edge
/// test allocates nothing once the first edge has sized them.
pub(crate) struct SweepCtx {
    model: ClearanceModel,
    aabbs: Vec<(Point2d, Point2d)>,
    /// each obstacle's bounding box, whatever the broad phase above keeps
    boxes: Vec<(Point2d, Point2d)>,
    /// a field-frame outline's broad-phase boxes, one per obstacle: where the
    /// center must be for the outline to reach that obstacle's AABB. The
    /// outline never turns, so they are the same for every edge; empty for a
    /// travel-aligned outline and in point mode. See [`center_box`].
    center_boxes: Vec<(Point2d, Point2d)>,
    scratch: std::cell::RefCell<SweepScratch>,
    /// by obstacle index, the authored outline behind a stand-in
    /// ([`planning_obstacles`]); empty when the plan sweeps authored shapes
    /// only. See [`SweepCtx::judged_shape`].
    authored: Vec<Option<Shape>>,
    /// a held or rotating outline's hull ([`Self::field_frame_hull`]), made
    /// the first time a depth is measured against it
    hull: std::cell::OnceCell<Option<OutlineHull>>,
    /// a travel-aligned outline's hull, robot-relative, and the least and
    /// greatest of its vertices' second coordinates ([`Self::turning_hull`])
    turning_hull: std::cell::OnceCell<Option<(OutlineHull, f64, f64)>>,
    /// by obstacle index, the shape swept and that hull's
    /// [`overlap_planes`] against each of its convex pieces, made the first
    /// time an endpoint's edge reads a depth there
    overlap: std::cell::RefCell<Vec<Option<ShapePlanes>>>,
    /// the same for the authored outlines behind stand-ins
    authored_overlap: std::cell::RefCell<Vec<Option<ShapePlanes>>>,
    /// by obstacle index, the polygon read and its convex pieces when it is
    /// not convex ([`crate::geometry::convex_pieces`]), made the first time
    /// a depth or a slide is read against it
    pieces: Vec<std::cell::OnceCell<PolygonPieces>>,
    /// the same for the authored outlines behind stand-ins
    authored_pieces: Vec<std::cell::OnceCell<PolygonPieces>>,
    /// the outline's vertex indices in [`crate::field::hull_sort_key`]
    /// order, the order [`Self::placed_hull`] places them in
    outline_order: std::cell::OnceCell<Vec<usize>>,
    /// by obstacle index, a held or rotating outline's [`Clearance`] from
    /// the shape swept and then from the authored outline behind a
    /// stand-in, made the first time an edge test reads it
    clearances: std::cell::RefCell<Vec<[Option<Clearance>; 2]>>,
    /// a field-frame outline's least and greatest coordinates
    /// ([`outline_extents`] at the field frame's rotation), which its
    /// placements move by their centers; unread for any other model
    outline_extents: [f64; 4],
    /// the splits the other plans over this plan's cache have made, which
    /// [`Self::convex_pieces_of`] reads before splitting a polygon itself
    store: Option<std::sync::Arc<PieceStore>>,
    /// the field's least and greatest coordinates, when the plan has a
    /// field: a region's outline along or past its edge is no way out of
    /// the region ([`escapes_region`])
    field: Option<(Point2d, Point2d)>,
    /// by obstacle index, its way out ([`exit_pieces`]) from the shape swept
    /// and from the authored outline behind a stand-in, made the first time
    /// an edge from an end inside it reads it
    exits: std::cell::RefCell<Vec<[Option<ExitPieces>; 2]>>,
}

/// a region's way out ([`exit_pieces`]), shared by the edges that read it
type ExitPieces = std::sync::Arc<[(Point2d, Point2d)]>;

/// what settles a held or rotating outline's hull test against one shape
/// as blocked without building the hull: a vertex of the shape (a circle's
/// center) that the outline placed somewhere on a segment between two of
/// the hull's centers covers with [`ENGULF_M`] to spare lies that far inside
/// the hull of the placements, and [`polygon_intersects_shape`] tests every
/// such vertex for containment by ray casting, whose crossings are exact
/// that far from the hull's sides.
#[derive(Clone, Debug)]
pub(crate) struct Clearance {
    /// the outline's sides, robot-relative ([`OutlineHull`])
    sides: Vec<(f64, f64, f64)>,
    /// the vertices of the shape the hull test checks for containment, or
    /// none for a polygon with more than [`ENGULF_VERTICES`] of them
    vertices: Vec<Point2d>,
    /// the outline's reach from its center, past its farthest vertex
    reach: f64,
    /// the radius of the disc about the outline's center that its sides
    /// hold [`ENGULF_M`] inside them with as much again to spare: a vertex
    /// of the shape nearer a center than this is covered
    inner: f64,
    /// the outline's hull, counter-clockwise and robot-relative
    ring: Vec<Point2d>,
    /// a circle's radius about its center, `vertices`' one; zero for any
    /// other shape
    radius: f64,
    /// for each side `(n, h)`, how far along `n` a center may stand before
    /// the outline placed there reaches within [`SEPARATE_M`] of the shape:
    /// the shape's least reach along `n`, less `h` and [`SEPARATE_M`]
    floors: Vec<f64>,
    /// the shape's vertices and the outline's within [`SEPARATE_DOMAIN_M`],
    /// where the certificates' margins cover their rounding, and every side
    /// bounding every vertex of the outline ([`sides_bound`])
    in_domain: bool,
}

/// how far inside the outline placed on a center's path a vertex of the
/// shape must stand for [`Clearance::engulfs`] to read the test blocked (m)
const ENGULF_M: f64 = 1e-6;

/// the most vertices of a shape [`Clearance::engulfs`] tries
const ENGULF_VERTICES: usize = 16;

/// the most vertices of an outline [`Clearance::separates`] reads its reach
/// along an edge's normal from exactly
const BESIDE_EXACT_VERTICES: usize = 8;

/// how far apart the hull of the placements and the shape must stand for
/// [`Clearance::separates`] to read the test clear (m): ten times the
/// [`crate::geometry::TOUCH_M`] at which two edges touch, and orders of
/// magnitude beyond the rounding of a placement, of a side's offset and of
/// the full test's containment arithmetic at field coordinates (about
/// 1e-14 m). On the ten-leg autos of `leg_plan_time.rs` (2026-10-09)
/// about 9% of the held and rotating swept hulls that reached an
/// obstacle's box stood 1e-6 m off it; they are read clear here.
const SEPARATE_M: f64 = 1e-8;

/// the largest coordinate magnitude (m) of a center, a shape vertex or an
/// outline vertex at which [`Clearance::separates`], the inner-disc cover
/// of [`Clearance::engulfs`] and [`SweepCtx::turned_apart`] settle a test:
/// there a placement, a projection and the full test's containment
/// arithmetic each round by less than 1e-10 m (a few units in the last
/// place of 1e4), far inside [`SEPARATE_M`] and [`ENGULF_M`]. A field is
/// under 20 m across; beyond this the full test decides.
const SEPARATE_DOMAIN_M: f64 = 1e4;

/// whether `p` lies within [`SEPARATE_DOMAIN_M`] on both axes; false for a
/// coordinate that is not finite
fn in_separate_domain(p: Point2d) -> bool {
    p.x_m.abs() <= SEPARATE_DOMAIN_M && p.y_m.abs() <= SEPARATE_DOMAIN_M
}

/// how far past a side's offset a vertex of the outline may stand, as
/// computed, for the side still to bound the outline ([`sides_bound`]):
/// the rounding of a projection at outline coordinates, far inside
/// [`SEPARATE_M`], which the separation floors carry on top of the offset
const BOUND_SLACK_M: f64 = 1e-12;

/// whether each side `(n, h)` bounds every point of `outline`: `n . p` at
/// most `h` and [`BOUND_SLACK_M`]. The certificates read a side's offset as
/// the outline's reach along its normal and its normal as pointing out of
/// the outline; a ring wound the wrong way, or a hull that left a point out,
/// fails here and leaves every test to the hull.
fn sides_bound(sides: &[(f64, f64, f64)], outline: &[Point2d]) -> bool {
    sides.iter().all(|&(nx, ny, h)| {
        outline
            .iter()
            .all(|p| nx * p.x_m + ny * p.y_m <= h + BOUND_SLACK_M)
    })
}

/// the shortest path (m) along whose normal [`Clearance::separates`]
/// reads a separation; a shorter one is tried along the outline's sides
const NORMAL_MIN_M: f64 = 1e-9;

/// whether `(nx, ny)` is a unit vector within 1e-12: every direction a
/// certificate projects onto, whose projections it compares with distances
fn unit_normal(nx: f64, ny: f64) -> bool {
    (nx * nx + ny * ny - 1.0).abs() <= 1e-12
}

/// whether every vertex of `shape` (a circle's center, and its radius)
/// lies within [`SEPARATE_DOMAIN_M`]
fn shape_in_separate_domain(shape: &Shape) -> bool {
    match shape {
        Shape::Rectangle { min, max } => in_separate_domain(*min) && in_separate_domain(*max),
        Shape::Polygon { vertices } => vertices.iter().all(|&v| in_separate_domain(v)),
        Shape::Circle { center, radius_m } => {
            in_separate_domain(*center) && *radius_m <= SEPARATE_DOMAIN_M
        }
    }
}

impl Clearance {
    /// whether the hull of the outline placed at each of `centers` stands
    /// [`SEPARATE_M`] clear of the shape along one direction, which settles
    /// [`polygon_intersects_shape`] of that hull and the shape as clear
    /// without building the hull. The directions tried are the outline's
    /// sides and, for two centers, the normal of the segment between them;
    /// with the shape's axes, which the callers' box tests cover, they are
    /// every side of the hull of a convex outline swept along a segment.
    /// Along a direction `n` the hull reaches no farther than its farthest
    /// placement, `n . c`, plus the outline's own reach along `n`, and a
    /// rectangle or polygon no nearer than its nearest vertex (a circle its
    /// center less the radius). False for a polygon of more than
    /// [`ENGULF_VERTICES`] vertices, and outside [`SEPARATE_DOMAIN_M`].
    pub(crate) fn separates(&self, centers: &[Point2d]) -> bool {
        if self.sides.len() < 3
            || self.vertices.is_empty()
            || centers.is_empty()
            || !self.in_domain
            || !centers.iter().all(|&c| in_separate_domain(c))
        {
            return false;
        }
        if let &[a, b] = centers {
            if self.beside(a, b) {
                return true;
            }
        }
        self.sides
            .iter()
            .zip(&self.floors)
            .any(|(&(nx, ny, _), &floor)| centers.iter().all(|c| nx * c.x_m + ny * c.y_m < floor))
    }

    /// [`Clearance::separates`] along the normal of the segment from `a` to
    /// `b`, either way: the outline reaches along it no farther than its
    /// farthest vertex does, read exactly for an outline of a few vertices
    /// and bounded by the outline's reach from its center for one of more
    fn beside(&self, a: Point2d, b: Point2d) -> bool {
        let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
        // a scaled norm, which no square underflows; a path shorter than
        // [`NORMAL_MIN_M`] has no normal worth reading, and the outline's
        // sides alone are tried
        let length = crate::portable_math::hypot(dx, dy);
        if length.is_nan() || length < NORMAL_MIN_M {
            return false;
        }
        let (nx, ny) = (-dy / length, dx / length);
        if !unit_normal(nx, ny) {
            return false;
        }
        let along = |p: Point2d| nx * p.x_m + ny * p.y_m;
        let (low, high) = self
            .vertices
            .iter()
            .map(|&q| along(q))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                (lower(lo, v), upper(hi, v))
            });
        let (at_a, at_b) = (along(a), along(b));
        let (left, right) = if self.ring.len() <= BESIDE_EXACT_VERTICES {
            self.ring
                .iter()
                .map(|&p| along(p))
                .fold((f64::NEG_INFINITY, f64::NEG_INFINITY), |(l, r), v| {
                    (upper(l, v), upper(r, -v))
                })
        } else {
            (self.reach, self.reach)
        };
        low - self.radius > at_a.max(at_b) + left + SEPARATE_M
            || high + self.radius < at_a.min(at_b) - right - SEPARATE_M
    }

    /// whether the outline placed at some point of a segment between two of
    /// `centers` covers a vertex of the shape [`ENGULF_M`] inside its sides:
    /// the point `a + t (b - a)` does when `n . (a + t (b - a)) >= n . q - h
    /// + ENGULF_M` for every side `(n, h)`, an interval of `t` for each
    pub(crate) fn engulfs(&self, centers: &[Point2d]) -> bool {
        if self.sides.len() < 3 {
            return false;
        }
        // a segment of the hull of `centers`, each center with a single one
        // standing for itself; a vertex farther than the outline's reach
        // from the segment is not covered anywhere on it, and one nearer
        // than its inner reach is covered where the segment comes nearest,
        // within [`SEPARATE_DOMAIN_M`]
        let near_in_domain = self.in_domain && centers.iter().all(|&c| in_separate_domain(c));
        let pairs = (0..centers.len()).flat_map(|i| {
            let first = if centers.len() == 1 { i } else { i + 1 };
            (first..centers.len()).map(move |j| (i, j))
        });
        pairs.into_iter().any(|(i, j)| {
            let (a, b) = (centers[i], centers[j]);
            self.vertices.iter().any(|q| {
                let gap = distance_point_to_segment(*q, a, b);
                near_in_domain && gap < self.inner
                    || gap < self.reach && {
                        let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
                        let (mut lo, mut hi) = (0.0f64, 1.0f64);
                        for &(nx, ny, h) in &self.sides {
                            // n . a + t n . d >= floor
                            let floor = nx * q.x_m + ny * q.y_m - h + ENGULF_M;
                            let at = nx * a.x_m + ny * a.y_m;
                            let rate = nx * dx + ny * dy;
                            if rate == 0.0 {
                                if at < floor {
                                    return false;
                                }
                            } else if rate > 0.0 {
                                lo = lo.max((floor - at) / rate);
                            } else {
                                hi = hi.min((floor - at) / rate);
                            }
                            if lo > hi {
                                return false;
                            }
                        }
                        true
                    }
            })
        })
    }
}

/// whether the outline at an edge's first end and at its second meets an
/// obstacle, each where it has been read
type EndContacts = (Option<bool>, Option<bool>);

/// Working buffers of one footprint edge test, reused across edges.
#[derive(Default)]
struct SweepScratch {
    /// the outline placed at one sample.
    poly: Vec<Point2d>,
    /// obstacles the broad phase kept: index and the center box that would
    /// put the outline in reach of them.
    active: Vec<(usize, Point2d, Point2d)>,
    /// sorted union of the two endpoints' escape lists.
    exempt_union: Vec<usize>,
    /// by obstacle of `exempt_union`, whether the outline at the edge's
    /// first end and at its second meets it, where the exemption filter
    /// read it
    exempt_ends: Vec<EndContacts>,
    /// the outline at both ends of the edge (`a` first), the hull's sortable
    /// copy of it, and the hull.
    ends: Vec<Point2d>,
    hull_pts: Vec<Point2d>,
    hull: Vec<Point2d>,
    /// contact flags of one exempted obstacle along a point-mode edge.
    contact: Vec<bool>,
    /// contact flags per exempted obstacle along a footprint edge.
    contacts: Vec<(usize, Vec<bool>)>,
    /// the obstacle that refused the last refused edge, tested first on the
    /// next one.
    last_blocker: Option<usize>,
    /// a travel-aligned outline's hull as one edge turns it, and the
    /// buffers of the depth test against an obstacle an endpoint overlaps
    edge_hull: OutlineHull,
    penetration: PenetrationScratch,
    /// [`SweepCtx::placed_hull`]'s sorted placements and the runs merged
    /// from them
    placed_runs: Vec<SortedVertex>,
    placed_merge: Vec<SortedVertex>,
    placed_points: Vec<Point2d>,
}

#[derive(Clone)]
enum ClearanceModel {
    Point {
        radius_m: f64,
    },
    Swept {
        /// the outline swept along each edge, robot-relative. Robot-frame
        /// (the extension-applied footprint) when `travel_aligned`, else
        /// already turned into the field frame.
        outline: Vec<Point2d>,
        /// Outline extrema before the collision skin is removed.
        bounds: (Point2d, Point2d),
        /// whether the outline's +X follows each edge's direction of travel
        /// or stays as given.
        travel_aligned: bool,
        circumradius_m: f64,
    },
}

/// the swept clearance model of an outline (the footprint's effective
/// vertices) at `sweep`: turned to the held heading, or the hull of every
/// heading a rotating leg takes, its skin shed. A function of the outline's
/// and the sweep's bits alone, so each thread keeps the last few it made: a
/// leg's graph, smoothing, spline fit and heading checks each build a sweep
/// context at the same heading, and the turn and hull take trigonometry
/// and a sort each time.
fn swept_model(eff: Vec<Point2d>, sweep: &SweepHeading) -> ClearanceModel {
    const KEPT: usize = 8;
    thread_local! {
        static MODELS: std::cell::RefCell<Vec<(Vec<u64>, ClearanceModel)>> =
            const { std::cell::RefCell::new(Vec::new()) };
    }
    let mut key = Vec::with_capacity(4 + 2 * eff.len());
    match sweep {
        SweepHeading::Travel => key.push(0),
        SweepHeading::Hold(heading_rad) => key.extend([1, heading_rad.to_bits()]),
        SweepHeading::Rotating {
            start_rad,
            targets_rad,
        } => {
            key.extend([2, start_rad.to_bits(), targets_rad.len() as u64]);
            key.extend(targets_rad.iter().map(|t| t.to_bits()));
        }
    }
    key.extend(eff.iter().flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()]));
    if let Some(model) = MODELS.with(|models| {
        let mut models = models.borrow_mut();
        let at = models.iter().position(|(kept, _)| kept == &key)?;
        let entry = models.remove(at);
        let model = entry.1.clone();
        models.insert(0, entry);
        Some(model)
    }) {
        return model;
    }
    let (outline, travel_aligned) = match sweep {
        SweepHeading::Travel => (eff, true),
        SweepHeading::Hold(heading_rad) => (rotate_outline(&eff, *heading_rad), false),
        SweepHeading::Rotating {
            start_rad,
            targets_rad,
        } => (rotation_hull(&eff, *start_rad, targets_rad), false),
    };
    let bounds = outline.iter().fold(
        (
            Point2d::new(f64::INFINITY, f64::INFINITY),
            Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
        ),
        |(min, max), point| {
            (
                Point2d::new(min.x_m.min(point.x_m), min.y_m.min(point.y_m)),
                Point2d::new(max.x_m.max(point.x_m), max.y_m.max(point.y_m)),
            )
        },
    );
    let outline = shed_skin(outline);
    let circumradius_m = outline
        .iter()
        .map(|p| (p.x_m * p.x_m + p.y_m * p.y_m).sqrt())
        .fold(0.0, f64::max);
    let model = ClearanceModel::Swept {
        outline,
        bounds,
        travel_aligned,
        circumradius_m,
    };
    MODELS.with(|models| {
        let mut models = models.borrow_mut();
        models.truncate(KEPT - 1);
        models.insert(0, (key, model.clone()));
    });
    model
}

/// how the robot's footprint is oriented while it drives a planned leg.
///
/// a swept outline is only as right as the heading it is swept at. A
/// differential drive faces its direction of travel, so its outline turns
/// with every edge. A holonomic drive does not: it holds the heading it
/// started with, or turns through authored keyframes, while translating in
/// any direction, so its outline is oriented in the field frame regardless of
/// where the edge points. The robot-frame extension turns with the outline in
/// both cases.
#[derive(Debug, Clone)]
pub enum SweepHeading {
    /// the footprint's +X faces the direction of travel along every edge.
    Travel,
    /// the footprint holds this field-frame heading (rad) for the whole leg.
    Hold(f64),
    /// the heading moves from `start_rad` through each target (rad, field
    /// frame) in turn, each by the shortest turn. The leg is planned against
    /// the convex hull of the outline over that whole range, since planning
    /// does not know where along the route each heading is reached, and a
    /// robot turning while it translates does occupy that hull.
    Rotating {
        start_rad: f64,
        targets_rad: Vec<f64>,
    },
}

/// two headings closer than this (rad, modulo 2 pi) sweep the same outline
/// for every purpose the planner has, and share a plan-graph cache entry.
const SAME_HEADING_RAD: f64 = 1e-9;

fn same_heading(a: f64, b: f64) -> bool {
    crate::field::wrap_pi(a - b).abs() <= SAME_HEADING_RAD
}

/// Equality modulo 2 pi: `Hold(-pi)` is `Hold(pi)`, and a heading a last-ulp off
/// another is the same heading. This is what keys the plan-graph cache, so
/// the boot bake at 0 and pi serves a leg authored at -pi.
impl PartialEq for SweepHeading {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (SweepHeading::Travel, SweepHeading::Travel) => true,
            (SweepHeading::Hold(a), SweepHeading::Hold(b)) => same_heading(*a, *b),
            (
                SweepHeading::Rotating {
                    start_rad: sa,
                    targets_rad: ta,
                },
                SweepHeading::Rotating {
                    start_rad: sb,
                    targets_rad: tb,
                },
            ) => {
                same_heading(*sa, *sb)
                    && ta.len() == tb.len()
                    && ta.iter().zip(tb.iter()).all(|(a, b)| same_heading(*a, *b))
            }
            _ => false,
        }
    }
}

impl SweepHeading {
    /// the sweep a leg is planned against, from the drivetrain first and the
    /// rotation spec second. A tank follower faces its
    /// direction of travel whatever the spec asks for (the heading profile is
    /// never read by those followers; a keyframe on a tank leg only warns), so
    /// its outline turns with every edge. A holonomic follower sweeps what
    /// [`Self::from_heading_spec`] derives from the spec.
    pub fn for_leg(
        follower_kind: crate::follower::FollowerKind,
        spec: &crate::rotation::HeadingSpec,
    ) -> Self {
        use crate::follower::FollowerKind;
        match follower_kind {
            FollowerKind::Differential => SweepHeading::Travel,
            _ => SweepHeading::from_heading_spec(spec),
        }
    }

    /// the sweep a leg's rotation spec implies: `face_travel` faces travel,
    /// no keyframes (or keyframes at the start heading) hold, anything else
    /// rotates through the keyframe targets in order.
    pub fn from_heading_spec(spec: &crate::rotation::HeadingSpec) -> Self {
        use crate::field::wrap_pi;
        if spec.face_travel {
            return SweepHeading::Travel;
        }
        let start_rad = wrap_pi(spec.start_heading_rad);
        // A narrow-span hold can face across the travel direction. Its
        // starting outline supplies geometry; the scheduled headings receive
        // their own swept-footprint certificate after profiling.
        if spec.no_narrow_turns {
            return SweepHeading::Hold(start_rad);
        }
        let mut targets_rad: Vec<f64> = Vec::new();
        let mut cur = start_rad;
        for kf in &spec.keyframes {
            let target = wrap_pi(kf.angle_rad);
            if wrap_pi(target - cur).abs() > 1e-9 {
                targets_rad.push(target);
                cur = target;
            }
        }
        if targets_rad.is_empty() {
            SweepHeading::Hold(start_rad)
        } else {
            SweepHeading::Rotating {
                start_rad,
                targets_rad,
            }
        }
    }
}

/// the hull of a rotating outline may stand this far (m) outside the outline
/// itself at any heading in the range; see [`rotation_hull`].
const ROTATION_HULL_EXCESS_M: f64 = 0.01;

/// rotate a robot-frame outline into the field frame at `heading_rad`. The
/// per-vertex expression is the one the sweep applies to a travel-aligned
/// outline, so a held heading and a travel heading that happen to coincide
/// produce the same vertices.
fn rotate_outline(eff: &[Point2d], heading_rad: f64) -> Vec<Point2d> {
    let (s, c) = heading_rad.sin_cos_p();
    eff.iter()
        .map(|p| Point2d::new(p.x_m * c - p.y_m * s, p.x_m * s + p.y_m * c))
        .collect()
}

/// a convex field-frame outline covering the robot at every heading it passes
/// through turning from `start_rad` through each of `targets_rad` by the
/// shortest way.
///
/// the range is sampled at headings no more than `delta` apart and the
/// samples are scaled about the robot center by sec(delta/2), so the chord
/// between two consecutive samples of a vertex is tangent to that vertex's
/// arc rather than cutting inside it: the hull covers the true swept region.
/// The scaling puts each sample vertex r * (sec(delta/2) - 1) outside the
/// true outline, and `delta` is chosen so that excess is at most
/// [`ROTATION_HULL_EXCESS_M`] at the circumradius.
pub(crate) fn rotation_hull(eff: &[Point2d], start_rad: f64, targets_rad: &[f64]) -> Vec<Point2d> {
    use crate::field::wrap_pi;
    let circumradius = eff
        .iter()
        .map(|p| (p.x_m * p.x_m + p.y_m * p.y_m).sqrt())
        .fold(0.0, f64::max);
    if circumradius <= 0.0 {
        return eff.to_vec();
    }
    // sec(delta/2) - 1 <= excess / R  <=>  delta <= 2 * acos(R / (R + excess)).
    let max_step = 2.0 * (circumradius / (circumradius + ROTATION_HULL_EXCESS_M)).acos_p();
    let mut headings: Vec<f64> = vec![start_rad];
    let mut widest_step: f64 = 0.0;
    let mut cur = start_rad;
    for &target in targets_rad {
        let delta = wrap_pi(target - cur);
        if delta.abs() <= 1e-12 {
            continue;
        }
        let pieces = (delta.abs() / max_step).ceil().max(1.0);
        widest_step = widest_step.max(delta.abs() / pieces);
        for j in 1..=(pieces as usize) {
            headings.push(cur + delta * (j as f64) / pieces);
        }
        cur = target;
    }
    let scale = 1.0 / (widest_step / 2.0).cos_p();
    let mut points: Vec<Point2d> = Vec::with_capacity(headings.len() * eff.len());
    for h in headings {
        let (s, c) = h.sin_cos_p();
        let (c, s) = (c * scale, s * scale);
        for p in eff {
            points.push(Point2d::new(p.x_m * c - p.y_m * s, p.x_m * s + p.y_m * c));
        }
    }
    crate::field::convex_hull(points)
}

/// the skin (m) taken off the swept outline, radially toward the robot
/// center, before it is tested. An outline vertex resting exactly on an
/// obstacle face at the inflation radius (the corner-hug edge between the
/// two nodes either side of a face, a circle outline tangent to a pillar) is
/// touching, not colliding, and point mode admits the same edge through
/// `CLEARANCE_EPS_M`. The polygon tests have no such slack of their own, and
/// `geometry::segments_intersect` reads a vertex within
/// `geometry::TOUCH_M` (1e-9 m) of an edge as touching it; a skin of 1e-7 m
/// keeps tangency readable as clear while being nothing physically.
const OUTLINE_SKIN_M: f64 = 1e-7;

fn shed_skin(outline: Vec<Point2d>) -> Vec<Point2d> {
    outline
        .into_iter()
        .map(|p| {
            let r = (p.x_m * p.x_m + p.y_m * p.y_m).sqrt();
            if r <= OUTLINE_SKIN_M {
                return p;
            }
            let k = (r - OUTLINE_SKIN_M) / r;
            Point2d::new(p.x_m * k, p.y_m * k)
        })
        .collect()
}

impl SweepCtx {
    pub(crate) fn new(
        robot_radius_m: f64,
        footprint: Option<&RobotFootprint>,
        sweep: &SweepHeading,
        obstacles: &[&crate::field::Obstacle],
    ) -> Self {
        let model = match footprint {
            Some(fp) => swept_model(fp.effective_vertices(), sweep),
            None => ClearanceModel::Point {
                radius_m: robot_radius_m,
            },
        };
        Self::with_model(model, robot_radius_m, footprint.is_none(), obstacles)
    }

    fn with_model(
        model: ClearanceModel,
        robot_radius_m: f64,
        point: bool,
        obstacles: &[&crate::field::Obstacle],
    ) -> Self {
        let boxes: Vec<_> = obstacles
            .iter()
            .map(|o| crate::field::shape_aabb(&o.shape))
            .collect();
        // radius-only bounds outside the broad phase's numeric envelope are
        // unbounded, so no edge can be rejected by their distance guard.
        // footprint bounds retain the authored extrema used by its sweep.
        let aabbs: Vec<(Point2d, Point2d)> = if point {
            let enabled = (CIRCLE_CULL_MIN_EDGE_M..=CIRCLE_CULL_COORD_M).contains(&robot_radius_m);
            obstacles
                .iter()
                .zip(&boxes)
                .map(|(o, &bounds)| {
                    if enabled && circle_cull_shape_safe(&o.shape) {
                        bounds
                    } else {
                        (
                            Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
                            Point2d::new(f64::INFINITY, f64::INFINITY),
                        )
                    }
                })
                .collect()
        } else {
            boxes.clone()
        };
        let field_extents = match &model {
            ClearanceModel::Swept {
                outline,
                travel_aligned: false,
                ..
            } => {
                let (c, s) = field_frame_rotation();
                Some(outline_extents(outline, c, s))
            }
            _ => None,
        };
        let center_boxes = match field_extents {
            Some(extents) => aabbs
                .iter()
                .map(|&aabb| center_box(aabb, extents))
                .collect(),
            None => Vec::new(),
        };
        SweepCtx {
            model,
            aabbs,
            boxes,
            center_boxes,
            scratch: std::cell::RefCell::new(SweepScratch::default()),
            authored: Vec::new(),
            hull: std::cell::OnceCell::new(),
            turning_hull: std::cell::OnceCell::new(),
            overlap: std::cell::RefCell::new(Vec::new()),
            authored_overlap: std::cell::RefCell::new(Vec::new()),
            pieces: obstacles
                .iter()
                .map(|_| std::cell::OnceCell::new())
                .collect(),
            authored_pieces: Vec::new(),
            outline_order: std::cell::OnceCell::new(),
            clearances: std::cell::RefCell::new(Vec::new()),
            outline_extents: field_extents.unwrap_or([0.0; 4]),
            store: None,
            field: None,
            exits: std::cell::RefCell::new(Vec::new()),
        }
    }

    /// read and keep polygon splits in `store`, the one the plan's cache
    /// shares across its keys ([`PieceStore`])
    pub(crate) fn share_pieces(&mut self, store: std::sync::Arc<PieceStore>) {
        self.store = Some(store);
    }

    /// bound the plan by the field from `min` to `max`, whose walls give a
    /// start inside a region no way out ([`escapes_region`])
    pub(crate) fn set_field_bounds(&mut self, min: Point2d, max: Point2d) {
        self.field = Some((min, max));
        self.exits.get_mut().clear();
    }

    /// obstacle `k`'s way out ([`exit_pieces`]) at this context's field and
    /// reach, from `shape`: its swept shape, or the authored outline behind
    /// a stand-in when `authored`
    fn exits_of(&self, k: usize, shape: &Shape, authored: bool) -> ExitPieces {
        let mut exits = self.exits.borrow_mut();
        if exits.len() <= k {
            exits.resize(k + 1, [None, None]);
        }
        exits[k][usize::from(authored)]
            .get_or_insert_with(|| exit_pieces(shape, self.field, self.reach_m()).into())
            .clone()
    }

    /// `shape`'s convex pieces ([`convex_piece_shapes`]), through the
    /// shared store when the context has one
    fn split(&self, shape: &Shape) -> PolygonSplit {
        match &self.store {
            Some(store) => store.pieces(shape),
            None => convex_piece_shapes(shape),
        }
    }

    /// whether `shape` is obstacle `k`'s authored outline behind its
    /// stand-in, the very one this context keeps
    fn is_authored(&self, k: usize, shape: &Shape) -> bool {
        self.authored
            .get(k)
            .and_then(Option::as_ref)
            .is_some_and(|original| std::ptr::eq(original, shape))
    }

    /// the outline a contact run against obstacle `k` is judged by: the
    /// authored one behind its stand-in ([`planning_obstacles`]), as an
    /// endpoint's own edges judge an obstacle it is parked against
    /// ([`judged_shape`]), else `planned`.
    fn run_shape<'s>(&'s self, k: usize, planned: &'s Shape) -> &'s Shape {
        judged_shape(&self.authored, k, true, planned)
    }

    /// the convex pieces `shape`, obstacle `k`'s planned outline or the
    /// authored one behind its stand-in, is measured by: the pieces of a
    /// polygon that is not convex, and otherwise the shape itself. A shape
    /// other than the one cached for `k` is split afresh.
    pub(crate) fn convex_pieces_of<'s>(
        &'s self,
        k: usize,
        shape: &'s Shape,
    ) -> std::borrow::Cow<'s, [Shape]> {
        use std::borrow::Cow;
        if !matches!(shape, Shape::Polygon { .. }) {
            return Cow::Borrowed(std::slice::from_ref(shape));
        }
        let cells = if self.is_authored(k, shape) {
            &self.authored_pieces
        } else {
            &self.pieces
        };
        let cached = cells
            .get(k)
            .map(|cell| cell.get_or_init(|| (shape.clone(), self.split(shape))))
            .filter(|(source, _)| source == shape);
        match cached {
            Some((_, pieces)) => Cow::Borrowed(
                pieces
                    .as_ref()
                    .map_or(std::slice::from_ref(shape), |(pieces, _)| pieces),
            ),
            None => match self.split(shape) {
                Some((pieces, _)) => Cow::Owned(pieces),
                None => Cow::Borrowed(std::slice::from_ref(shape)),
            },
        }
    }

    /// take the convex pieces a plan over `corners` already read
    /// ([`CornerSubgraph::pieces`]) for each obstacle this plan has not
    /// split yet; a piece list read for another shape is passed over by
    /// [`Self::convex_pieces_of`] as any other would be.
    pub(crate) fn seed_pieces(&self, corners: &CornerSubgraph) {
        // a store held by another thread is passed over: this plan splits
        // the polygons itself, into the same pieces
        let Some(kept) = crate::pathfinding::lock_if_free(&corners.pieces) else {
            return;
        };
        for (cells, kept) in [(&self.pieces, &kept[0]), (&self.authored_pieces, &kept[1])] {
            for (cell, kept) in cells.iter().zip(kept) {
                if let Some(pieces) = kept {
                    let _ = cell.set(pieces.clone());
                }
            }
        }
    }

    /// leave the convex pieces this plan read in `corners`
    /// ([`CornerSubgraph::pieces`]) for the obstacles they hold none for yet
    pub(crate) fn keep_pieces(&self, corners: &CornerSubgraph) {
        let Some(mut kept) = crate::pathfinding::lock_if_free(&corners.pieces) else {
            return;
        };
        let [swept, authored] = &mut *kept;
        for (cells, kept) in [(&self.pieces, swept), (&self.authored_pieces, authored)] {
            if kept.len() < cells.len() {
                kept.resize(cells.len(), None);
            }
            for (cell, kept) in cells.iter().zip(kept.iter_mut()) {
                if kept.is_none() {
                    *kept = cell.get().cloned();
                }
            }
        }
    }

    /// by piece of [`Self::convex_pieces_of`], how much deeper than an end a
    /// footprint's run into it may not go: a merged piece stands up to
    /// [`crate::geometry::PIECE_MERGE_M`] past the pieces it covers
    /// ([`crate::geometry::merge_pieces`]), so a depth read on it is held
    /// that much under the end's to keep within the tolerance on the
    /// outline itself; zero for any other piece.
    fn merge_slacks(&self, k: usize, shape: &Shape) -> Vec<f64> {
        let slack = |merged: &[bool]| {
            merged
                .iter()
                .map(|&merged| {
                    if merged {
                        crate::geometry::PIECE_MERGE_M
                    } else {
                        0.0
                    }
                })
                .collect()
        };
        if !matches!(shape, Shape::Polygon { .. }) {
            return vec![0.0];
        }
        let cells = if self.is_authored(k, shape) {
            &self.authored_pieces
        } else {
            &self.pieces
        };
        let cached = cells
            .get(k)
            .map(|cell| cell.get_or_init(|| (shape.clone(), self.split(shape))))
            .filter(|(source, _)| source == shape);
        match cached {
            Some((_, Some((_, merged)))) => slack(merged),
            Some((_, None)) => vec![0.0],
            None => self
                .split(shape)
                .map_or(vec![0.0], |(_, merged)| slack(&merged)),
        }
    }

    /// Unexpanded bounds in the same order as the context's obstacles.
    pub(crate) fn obstacle_bounds(&self) -> &[(Point2d, Point2d)] {
        &self.boxes
    }

    /// how far from an endpoint's center an obstacle may be and still count as
    /// something the robot parked there is touching: the swept outline's
    /// circumradius (contact depends on heading, which planning does not
    /// know), or the radius itself in point mode.
    pub(crate) fn reach_m(&self) -> f64 {
        match &self.model {
            ClearanceModel::Point { radius_m } => *radius_m,
            ClearanceModel::Swept { circumradius_m, .. } => *circumradius_m,
        }
    }

    /// Axis bounds of a fixed outline before numerical skin, or circular reach.
    pub(crate) fn body_bounds(&self) -> (Point2d, Point2d) {
        match &self.model {
            ClearanceModel::Swept {
                bounds,
                travel_aligned: false,
                ..
            } => *bounds,
            _ => {
                let reach = self.reach_m();
                (Point2d::new(-reach, -reach), Point2d::new(reach, reach))
            }
        }
    }

    fn corner_radius_m(&self, robot_radius_m: f64) -> f64 {
        let reach = self.reach_m();
        if reach > robot_radius_m {
            // `reach_m` describes the skinned collision outline. Restore its
            // skin when positioning corners so tangency retains the same
            // numerical clearance as an unrotated footprint at its radius.
            reach + OUTLINE_SKIN_M
        } else {
            robot_radius_m
        }
    }

    /// held and rotating outlines fit rectangular bounds by their field-frame
    /// extent. Travel-aligned outlines retain rotation-safe circular clearance
    /// because a corner node has no travel direction until an edge is chosen.
    pub(crate) fn allows_center(
        &self,
        region: &crate::field::KeepIn,
        center: Point2d,
        robot_radius_m: f64,
    ) -> bool {
        match (&self.model, region) {
            (
                ClearanceModel::Swept {
                    bounds: (lo, hi),
                    travel_aligned: false,
                    ..
                },
                crate::field::KeepIn::Rect { min, max },
            ) => {
                center.x_m + lo.x_m >= min.x_m
                    && center.x_m + hi.x_m <= max.x_m
                    && center.y_m + lo.y_m >= min.y_m
                    && center.y_m + hi.y_m <= max.y_m
            }
            _ => region.allows_center(center, self.corner_radius_m(robot_radius_m)),
        }
    }

    fn is_point(&self) -> bool {
        matches!(self.model, ClearanceModel::Point { .. })
    }

    /// the convex hull of a held or rotating outline, counter-clockwise and
    /// robot-relative; `None` in point mode and for an outline that turns
    /// with each edge.
    fn field_frame_hull(&self) -> Option<&OutlineHull> {
        self.hull
            .get_or_init(|| match &self.model {
                ClearanceModel::Swept {
                    outline,
                    travel_aligned: false,
                    ..
                } => Some(kept_outline_hull(outline)),
                _ => None,
            })
            .as_ref()
    }

    /// a travel-aligned outline's hull, robot-relative, with the least and
    /// greatest second coordinate of its vertices: its reach either way
    /// along an edge's normal once turned to face the edge. `None` in point
    /// mode, for a field-frame outline, for an outline reaching beyond
    /// [`SEPARATE_DOMAIN_M`] and for a hull whose sides do not bound the
    /// outline ([`sides_bound`]).
    fn turning_hull(&self) -> Option<&(OutlineHull, f64, f64)> {
        self.turning_hull
            .get_or_init(|| match &self.model {
                ClearanceModel::Swept {
                    outline,
                    travel_aligned: true,
                    ..
                } => {
                    let hull = kept_outline_hull(outline);
                    if !hull.ring.iter().all(|&p| in_separate_domain(p))
                        || !hull.sides.iter().all(|&(nx, ny, _)| unit_normal(nx, ny))
                        || !sides_bound(&hull.sides, outline)
                    {
                        return None;
                    }
                    let (low, high) = outline
                        .iter()
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                            (lo.min(p.y_m), hi.max(p.y_m))
                        });
                    Some((hull, low, high))
                }
                _ => None,
            })
            .as_ref()
    }

    /// whether the hull of a travel-aligned outline, turned by `(c, s)` to
    /// face the edge from `a` to `b` and placed at both ends, stands
    /// [`SEPARATE_M`] clear of `shape` along the edge's normal or one of the
    /// outline's sides turned: the test [`Clearance::separates`] makes for a
    /// field-frame outline. Turned to face the edge, the outline reaches
    /// along the edge's normal `(-s, c)` as far as its vertices' second
    /// coordinates do, and along a turned side as far as the side's offset.
    /// False for a polygon of more than [`ENGULF_VERTICES`] vertices, and
    /// outside [`SEPARATE_DOMAIN_M`].
    fn turned_apart(&self, shape: &Shape, a: Point2d, b: Point2d, c: f64, s: f64) -> bool {
        let Some((hull, low, high)) = self.turning_hull() else {
            return false;
        };
        if hull.sides.len() < 3
            || !in_separate_domain(a)
            || !in_separate_domain(b)
            || !unit_normal(c, s)
        {
            return false;
        }
        let along = |(nx, ny): (f64, f64), p: Point2d| nx * p.x_m + ny * p.y_m;
        let normal = (-s, c);
        let Some((least, most)) = shape_extent_along(shape, normal) else {
            return false;
        };
        if !shape_in_separate_domain(shape) {
            return false;
        }
        let (at_a, at_b) = (along(normal, a), along(normal, b));
        if least > at_a.max(at_b) + high + SEPARATE_M || most < at_a.min(at_b) + low - SEPARATE_M {
            return true;
        }
        hull.sides.iter().any(|&(nx, ny, h)| {
            let side = (c * nx - s * ny, s * nx + c * ny);
            shape_extent_along(shape, side).is_some_and(|(least, _)| {
                least > along(side, a).max(along(side, b)) + (h + BOUND_SLACK_M) + SEPARATE_M
            })
        })
    }

    /// a held or rotating outline's [`Clearance`] from `shape`; `None` in
    /// point mode and for an outline that turns with its edges.
    pub(crate) fn clearance(&self, shape: &Shape) -> Option<Clearance> {
        let hull = self.field_frame_hull()?;
        let vertices = match shape {
            Shape::Rectangle { min, max } => vec![
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ],
            Shape::Polygon { vertices } if vertices.len() <= ENGULF_VERTICES => vertices.clone(),
            Shape::Polygon { .. } => Vec::new(),
            Shape::Circle { center, .. } => vec![*center],
        };
        let radius = match shape {
            Shape::Circle { radius_m, .. } => *radius_m,
            _ => 0.0,
        };
        let floors = hull
            .sides
            .iter()
            .map(|&(nx, ny, h)| {
                vertices
                    .iter()
                    .map(|q| nx * q.x_m + ny * q.y_m)
                    .fold(f64::INFINITY, f64::min)
                    - radius
                    - (h + BOUND_SLACK_M)
                    - SEPARATE_M
            })
            .collect();
        let inner = hull
            .sides
            .iter()
            .map(|&(_, _, h)| h)
            .fold(f64::INFINITY, f64::min)
            - 2.0 * ENGULF_M;
        let ClearanceModel::Swept { outline, .. } = &self.model else {
            return None;
        };
        let in_domain = shape_in_separate_domain(shape)
            && hull.ring.iter().all(|&p| in_separate_domain(p))
            && hull.sides.iter().all(|&(nx, ny, _)| unit_normal(nx, ny))
            && sides_bound(&hull.sides, outline);
        Some(Clearance {
            in_domain,
            inner,
            sides: hull.sides.clone(),
            ring: hull.ring.clone(),
            radius,
            floors,
            vertices,
            reach: hull
                .ring
                .iter()
                .map(|p| (p.x_m * p.x_m + p.y_m * p.y_m).sqrt())
                .fold(0.0, f64::max)
                + 1e-6,
        })
    }

    /// whether the convex hull of the outline placed at each of `centers`
    /// meets obstacle `k`, `shape` (the shape swept or the authored outline
    /// behind its stand-in), where its [`Clearance`] settles it: `Some(false)`
    /// where the two stand apart ([`Clearance::separates`]), `Some(true)`
    /// where the outline covers a vertex of the shape
    /// ([`Clearance::engulfs`]), and `None` where neither holds, in point
    /// mode and for an outline that turns with its edges.
    fn hull_meets(&self, k: usize, shape: &Shape, centers: &[Point2d]) -> Option<bool> {
        let slot = usize::from(self.is_authored(k, shape));
        let mut clearances = self.clearances.borrow_mut();
        if clearances.len() <= k {
            clearances.resize(k + 1, [None, None]);
        }
        if clearances[k][slot].is_none() {
            clearances[k][slot] = Some(self.clearance(shape)?);
        }
        let clearance = clearances[k][slot].as_ref()?;
        if clearance.separates(centers) {
            Some(false)
        } else if clearance.engulfs(centers) {
            Some(true)
        } else {
            None
        }
    }

    /// whether [`Self::hull_meets`] reads obstacle `k`, `shape`, as covered by
    /// the outline somewhere on the segment from `a` to `b`, asked of a
    /// [`Clearance`] an earlier edge made; false where none has.
    fn covers(&self, k: usize, shape: &Shape, a: Point2d, b: Point2d) -> bool {
        let slot = usize::from(self.is_authored(k, shape));
        self.clearances
            .borrow()
            .get(k)
            .and_then(|slots| slots[slot].as_ref())
            .is_some_and(|clearance| clearance.engulfs(&[a, b]))
    }

    /// whether a corner node at `center`, `corner_radius_m` off its own
    /// corner, can have an edge at all: no obstacle may reach into the body
    /// parked there, which every edge from it sweeps. In point mode that body
    /// is the circle of the radius. A field-frame outline is placed and
    /// tested; a travel-aligned one is turned by each edge, so its
    /// circumscribing circle stands in, the conservative side of the test.
    pub(crate) fn clears_node(
        &self,
        center: Point2d,
        obstacles: &[&Obstacle],
        corner_radius_m: f64,
    ) -> bool {
        // the parked body, placed once into the sweep's outline buffer the
        // first time an obstacle comes within reach of it.
        let mut scratch = self.scratch.borrow_mut();
        let body = &mut scratch.poly;
        let mut body_placed = false;
        obstacles.iter().all(|o| {
            if point_shape_distance(center, &o.shape) >= corner_radius_m - CLEARANCE_EPS_M {
                return true;
            }
            match &self.model {
                ClearanceModel::Swept {
                    outline,
                    travel_aligned: false,
                    ..
                } => {
                    if !body_placed {
                        body.clear();
                        body.extend(outline.iter().map(|&p| placed(p, center, 1.0, 0.0)));
                        body_placed = true;
                    }
                    !polygon_intersects_shape(body, &o.shape)
                }
                _ => false,
            }
        })
    }

    /// whether `f` holds for the depth of a held or rotating outline into
    /// every convex piece of obstacle `k`, `shape` ([`Penetration`]). A
    /// polygon's planes are made once and kept ([`Self::overlap`]). True in
    /// point mode and for an outline that turns with its edges.
    fn all_piece_depths(
        &self,
        k: usize,
        shape: &Shape,
        mut f: impl FnMut(&Penetration, usize) -> bool,
    ) -> bool {
        let Some(hull) = self.field_frame_hull() else {
            return true;
        };
        if let Shape::Circle { .. } = shape {
            let mut scratch = PenetrationScratch::default();
            return Penetration::new(hull, shape, &mut scratch).map_or(true, |depth| f(&depth, 0));
        }
        let mut overlap = if self.is_authored(k, shape) {
            self.authored_overlap.borrow_mut()
        } else {
            self.overlap.borrow_mut()
        };
        if overlap.len() <= k {
            overlap.resize(k + 1, None);
        }
        if overlap[k]
            .as_ref()
            .map_or(true, |(source, _)| source != shape)
        {
            let mut buffers = ShapeHull::default();
            let planes = self
                .convex_pieces_of(k, shape)
                .iter()
                .map(|piece| {
                    let mut planes = Vec::new();
                    overlap_planes(hull, piece, &mut buffers, &mut planes);
                    planes
                })
                .collect();
            overlap[k] = Some((shape.clone(), planes));
        }
        let Some((_, pieces)) = &overlap[k] else {
            return true;
        };
        pieces
            .iter()
            .enumerate()
            .filter(|(_, planes)| !planes.is_empty())
            .all(|(i, planes)| f(&Penetration::Planes(planes), i))
    }

    /// whether the robot centered at `c` touches obstacle `k`, `shape`:
    /// within the radius in point mode, the outline reaching into it with a
    /// held or rotating footprint. An outline that turns with its edges
    /// touches nothing here, so it carries no contact run through a node.
    fn touches(&self, c: Point2d, k: usize, shape: &Shape) -> bool {
        match &self.model {
            ClearanceModel::Point { radius_m } => {
                point_shape_distance(c, shape) < radius_m - CLEARANCE_EPS_M
            }
            ClearanceModel::Swept {
                travel_aligned: false,
                ..
            } => !self.all_piece_depths(k, shape, |depth, _| depth.depth(c) <= 0.0),
            _ => false,
        }
    }

    /// the pieces of obstacle `k`, `shape` ([`Self::convex_pieces_of`]),
    /// that a held or rotating outline centered at `c` reaches into, as a
    /// bit mask by index, 64 pieces to a word. Empty in point mode and for
    /// an outline that turns with its edges, which read no contact by
    /// piece.
    fn touched_pieces(&self, c: Point2d, k: usize, shape: &Shape) -> PieceMask {
        let mut mask = PieceMask::new();
        if !self.reads_pieces() {
            return mask;
        }
        self.all_piece_depths(k, shape, |depth, i| {
            if depth.depth(c) > 0.0 {
                mask.resize(mask.len().max(i / 64 + 1), 0);
                mask[i / 64] |= 1 << (i % 64);
            }
            true
        });
        mask
    }

    /// whether contact is read piece by piece: a held or rotating outline
    fn reads_pieces(&self) -> bool {
        matches!(
            self.model,
            ClearanceModel::Swept {
                travel_aligned: false,
                ..
            }
        )
    }

    /// whether the robot carried from `a` to `b` touches obstacle `k` at
    /// every sample of the edge ([`Self::touches`]).
    fn stays_in_contact(&self, a: Point2d, b: Point2d, k: usize, shape: &Shape) -> bool {
        let steps = sweep_steps(a, b);
        (0..=steps).all(|i| {
            let t = i as f64 / steps as f64;
            self.touches(
                Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t),
                k,
                shape,
            )
        })
    }

    /// whether contact with obstacle `k` along the edge from `a`, where the
    /// robot touches it, to `b` ends at most once and does not begin again.
    fn contact_ends_once(&self, a: Point2d, b: Point2d, k: usize, shape: &Shape) -> bool {
        let steps = sweep_steps(a, b);
        let mut ended = false;
        (0..=steps).all(|i| {
            let t = i as f64 / steps as f64;
            let touching = self.touches(
                Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t),
                k,
                shape,
            );
            ended |= !touching;
            !(ended && touching)
        })
    }

    /// whether the segment `a` -> `b`, grown by `reach_m`, reaches obstacle
    /// `k`'s bounding box; when it does not, the robot on it clears the
    /// obstacle by `reach_m` and its center crosses nothing of it.
    fn near_box(&self, k: usize, a: Point2d, b: Point2d, reach_m: f64) -> bool {
        self.boxes.get(k).map_or(true, |(lo, hi)| {
            a.x_m.min(b.x_m) - reach_m <= hi.x_m
                && a.x_m.max(b.x_m) + reach_m >= lo.x_m
                && a.y_m.min(b.y_m) - reach_m <= hi.y_m
                && a.y_m.max(b.y_m) + reach_m >= lo.y_m
        })
    }

    /// whether the robot carried from `a` to `b` keeps to the contact run of
    /// `end`, parked against the obstacles `parked`: no nearer any convex
    /// piece of them than `end` stands, or no deeper in it, beyond
    /// [`DEPTH_TOLERANCE_M`], its center never across them, and clear of
    /// every other obstacle. `a` is the node nearer the run's end; with a
    /// footprint, a piece it does not reach into holds the full clearance,
    /// its contact with the run over. `a` equal to `b` tests a node. With
    /// `exact`, the node or edge stands no nearer or deeper than `end`
    /// beyond [`CLEARANCE_EPS_M`] where it reaches into the run's
    /// obstacles.
    #[allow(clippy::too_many_arguments)]
    fn keeps_to_run(
        &self,
        end: Point2d,
        parked: &[usize],
        a: Point2d,
        b: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        exact: bool,
    ) -> bool {
        let reach_m = self.reach_m() + 1e-6;
        hard_obstacles.iter().enumerate().all(|(k, o)| {
            if !self.near_box(k, a, b, reach_m) {
                return true;
            }
            let run = parked.contains(&k);
            // the run is judged against the authored outline behind a
            // stand-in, the rest of the field against the stand-in
            let shape = if run {
                self.run_shape(k, &o.shape)
            } else {
                &o.shape
            };
            // a point strictly inside a shape is inside it
            if run
                && (segment_crosses_shape_leaving_boundary(a, b, shape)
                    || point_strictly_inside(a, shape))
            {
                return false;
            }
            if !self.is_point() {
                let slacks = self.merge_slacks(k, shape);
                // along a run, a piece's floor is the end's depth only while
                // contact with it lasts: from `a`, the node nearer the end,
                // touching it
                return self.all_piece_depths(k, shape, |depth, i| {
                    let floor = if run && exact && depth.depth(a) > 0.0 {
                        depth.depth(end).max(0.0) - DEPTH_TOLERANCE_M + CLEARANCE_EPS_M
                    } else if run && depth.depth(a) > 0.0 {
                        depth.depth(end).max(0.0) - slacks.get(i).copied().unwrap_or(0.0)
                    } else if run {
                        -slacks.get(i).copied().unwrap_or(0.0)
                    } else {
                        CLEARANCE_EPS_M - DEPTH_TOLERANCE_M
                    };
                    !depth.exceeds(a, b, floor)
                });
            }
            // a run's depth is read on the true outline, a concave one
            // whole, as an endpoint's own edges read it
            if run {
                let floor = robot_radius_m.min(point_shape_distance(end, shape))
                    - if exact {
                        CLEARANCE_EPS_M
                    } else {
                        DEPTH_TOLERANCE_M
                    };
                return !shape_within_reach_of_segment(shape, a, b, floor)
                    && point_shape_distance(a, shape) >= floor
                    && point_shape_distance(b, shape) >= floor;
            }
            self.convex_pieces_of(k, shape).iter().all(|piece| {
                !segment_crosses_shape(a, b, piece)
                    && !shape_within_reach_of_segment(piece, a, b, robot_radius_m)
                    && point_shape_distance(a, piece) >= robot_radius_m - CLEARANCE_EPS_M
                    && point_shape_distance(b, piece) >= robot_radius_m - CLEARANCE_EPS_M
            })
        })
    }

    /// the clearance model as bits, onto `words`: everything
    /// [`Self::allows_center`] and the outline's placements read.
    pub(crate) fn model_words(&self, words: &mut Vec<u64>) {
        match &self.model {
            ClearanceModel::Point { radius_m } => words.extend([0, radius_m.to_bits()]),
            ClearanceModel::Swept {
                outline,
                bounds: (lo, hi),
                travel_aligned,
                circumradius_m,
            } => {
                words.extend([
                    1,
                    u64::from(*travel_aligned),
                    circumradius_m.to_bits(),
                    lo.x_m.to_bits(),
                    lo.y_m.to_bits(),
                    hi.x_m.to_bits(),
                    hi.y_m.to_bits(),
                    outline.len() as u64,
                ]);
                for p in outline {
                    words.extend([p.x_m.to_bits(), p.y_m.to_bits()]);
                }
            }
        }
    }

    /// Vertex count of the swept outline; zero in point mode.
    pub(crate) fn outline_len(&self) -> usize {
        match &self.model {
            ClearanceModel::Point { .. } => 0,
            ClearanceModel::Swept { outline, .. } => outline.len(),
        }
    }

    /// write the swept outline as it stands with the robot center at `center`
    /// while travelling toward `travel_heading_rad` into `poly` (which must
    /// hold [`Self::outline_len`] points). The travel heading only matters
    /// for a travel-aligned outline; a field-frame outline translates.
    ///
    /// this is the one place the outline is placed, so every sweep in the
    /// crate agrees on the vertices to the last bit.
    pub(crate) fn place_outline(
        &self,
        center: Point2d,
        travel_heading_rad: f64,
        poly: &mut [Point2d],
    ) {
        let ClearanceModel::Swept {
            outline,
            travel_aligned,
            ..
        } = &self.model
        else {
            return;
        };
        let (c, s) = if *travel_aligned {
            let (s, c) = travel_heading_rad.sin_cos_p();
            (c, s)
        } else {
            (1.0, 0.0)
        };
        place_outline(outline, center, c, s, poly);
    }

    /// Whether the outline placed at each of `centers`, as
    /// [`Self::placed_hull`] places it, stands wholly past one side of the
    /// rectangle `min..max` by more than [`RECT_APART_M`]; then
    /// [`polygon_intersects_shape`] reads the hull of those placements apart
    /// from the rectangle. The hull's vertices are placed points, to the
    /// bit, so they stand past that side too: none lies in the rectangle,
    /// every edge's box is apart from the rectangle's past its 1 nm touch
    /// slack, and a corner's ray crosses the hull's edges an even number of
    /// times, each crossing's place along the ray off by far less than the
    /// margin, or crosses none.
    pub(crate) fn placed_apart_from_rect(
        &self,
        centers: &[Point2d],
        min: Point2d,
        max: Point2d,
    ) -> bool {
        let ClearanceModel::Swept { outline, .. } = &self.model else {
            return false;
        };
        if !(min.x_m <= max.x_m && min.y_m <= max.y_m) {
            return false;
        }
        let (c, s) = field_frame_rotation();
        let (mut right, mut left, mut above, mut below) = (true, true, true, true);
        for &center in centers {
            for &p in outline {
                let q = placed(p, center, c, s);
                right &= q.x_m > max.x_m + RECT_APART_M;
                left &= q.x_m < min.x_m - RECT_APART_M;
                above &= q.y_m > max.y_m + RECT_APART_M;
                below &= q.y_m < min.y_m - RECT_APART_M;
            }
        }
        right || left || above || below
    }

    /// into `hull`, the convex hull ([`crate::field::convex_hull_into`]) of
    /// the outline placed at each of `centers` as [`Self::place_outline`]
    /// places it at a zero travel heading. Past [`PLACED_HULL_SORT_MAX`]
    /// outline vertices each placement is sorted by
    /// [`crate::field::hull_sort_key`] on its own and the sorted runs are
    /// merged. A placement is the outline moved, so it keeps the outline's
    /// own order except where rounding ties two coordinates, and its sort is
    /// one pass. Points with equal keys are equal to the bit, so the merged
    /// runs are the sequence the hull's own sort leaves, and the hull is the
    /// same.
    pub(crate) fn placed_hull(&self, centers: &[Point2d], hull: &mut Vec<Point2d>) {
        let ClearanceModel::Swept { outline, .. } = &self.model else {
            hull.clear();
            return;
        };
        // the zero heading's rotation, which a field-frame outline is placed
        // with as well
        let (c, s) = field_frame_rotation();
        let mut scratch = self.scratch.borrow_mut();
        let SweepScratch {
            placed_runs: runs,
            placed_merge: merge,
            placed_points: points,
            ..
        } = &mut *scratch;
        let m = outline.len();
        if centers.len() * m <= 3 || m <= PLACED_HULL_SORT_MAX {
            // the hull returns three points or fewer as given, unsorted; and
            // a few placements of a small outline sort faster whole
            points.clear();
            for &center in centers {
                points.extend(outline.iter().map(|&p| placed(p, center, c, s)));
            }
            crate::field::convex_hull_into(points, hull);
            return;
        }
        let order = self.outline_order.get_or_init(|| {
            let mut order: Vec<usize> = (0..m).collect();
            order.sort_by_key(|&i| crate::field::hull_sort_key(outline[i]));
            order
        });
        runs.clear();
        for &center in centers {
            let from = runs.len();
            runs.extend(order.iter().map(|&i| {
                let q = placed(outline[i], center, c, s);
                (crate::field::hull_sort_key(q), q)
            }));
            insertion_sort_run(&mut runs[from..]);
        }
        // merge neighbouring runs pairwise until one is left
        let mut width = m;
        while width < runs.len() {
            merge.clear();
            for start in (0..runs.len()).step_by(2 * width) {
                let mid = (start + width).min(runs.len());
                let end = (start + 2 * width).min(runs.len());
                merge_keyed_runs(&runs[start..mid], &runs[mid..end], merge);
            }
            std::mem::swap(runs, merge);
            width *= 2;
        }
        points.clear();
        points.extend(runs.iter().map(|&(_, p)| p));
        crate::field::sorted_convex_hull_into(points, hull);
    }
}

/// the most outline vertices [`SweepCtx::placed_hull`] sorts all placements
/// of at once: a held square's four placements (16 points) sort in about half
/// the instructions their runs take to sort and merge, and a rotation hull's
/// dozens of vertices merge in a fraction of a whole sort.
const PLACED_HULL_SORT_MAX: usize = 8;

/// sort a run of [`SortedVertex`]es by key in place: an insertion sort, which
/// passes over a run already in order (a placed outline, nearly always) once
fn insertion_sort_run(run: &mut [SortedVertex]) {
    for i in 1..run.len() {
        let mut j = i;
        while j > 0 && run[j - 1].0 > run[j].0 {
            run.swap(j - 1, j);
            j -= 1;
        }
    }
}

/// append the merge of two runs sorted by key to `out`. Equal keys are equal
/// points, so ties go either way.
fn merge_keyed_runs(a: &[SortedVertex], b: &[SortedVertex], out: &mut Vec<SortedVertex>) {
    let (mut i, mut j) = (0, 0);
    while i < a.len() && j < b.len() {
        if a[i].0 <= b[j].0 {
            out.push(a[i]);
            i += 1;
        } else {
            out.push(b[j]);
            j += 1;
        }
    }
    out.extend_from_slice(&a[i..]);
    out.extend_from_slice(&b[j..]);
}

/// `poly[i] = center + R(c, s) * outline[i]`, through [`placed`] so every
/// placement in the crate is the same expression term for term.
fn place_outline(outline: &[Point2d], center: Point2d, c: f64, s: f64, poly: &mut [Point2d]) {
    for (slot, p) in poly.iter_mut().zip(outline.iter()) {
        *slot = placed(*p, center, c, s);
    }
}

/// one outline vertex placed with the robot center at `center` and the
/// outline turned by the rotation `(c, s)`.
#[inline]
fn placed(p: Point2d, center: Point2d, c: f64, s: f64) -> Point2d {
    Point2d::new(
        center.x_m + p.x_m * c - p.y_m * s,
        center.y_m + p.x_m * s + p.y_m * c,
    )
}

/// the shape an edge judges obstacle `k` by: the authored outline behind a
/// stand-in when an endpoint of the edge is within reach of that obstacle
/// (`listed`: it is on the edge's escape list), the swept `planned` shape
/// otherwise. A stand-in covers its authored outline, so away from the plan's
/// endpoints sweeping it is only conservative; but an endpoint inside the
/// stand-in's band and clear of the authored outline is not parked against
/// anything, and its escape exemption and contact are read off the authored
/// outline, which also holds such an endpoint's edges to the full clearance.
/// The endpoint rows are swept per plan, so the cached corner subgraph, which
/// sweeps stand-ins only, is unaffected.
fn judged_shape<'a>(
    authored: &'a [Option<Shape>],
    k: usize,
    listed: bool,
    planned: &'a Shape,
) -> &'a Shape {
    if !listed {
        return planned;
    }
    authored.get(k).and_then(Option::as_ref).unwrap_or(planned)
}

/// the length a route of a retry's build may run to, the build judging only
/// the pairs such a route can take ([`VisibilityGraph::build_retry`]), and
/// what the build found: whether it judged every pair after all, and whether
/// it proved its graph has no route ([`VisibilityGraph::reach`]). A route it
/// finds no longer than the bound, short of the slack the sums' rounding
/// takes ([`WITHIN_SLACK`]), is the route the build of every pair finds.
pub(crate) struct Within {
    pub(crate) bound: f64,
    pub(crate) every_pair: bool,
    pub(crate) no_route: bool,
}

impl Within {
    /// a build of every pair
    pub(crate) fn every_pair() -> Self {
        Self::bounded(f64::INFINITY)
    }

    /// a build of the pairs a route no longer than `bound` can take
    pub(crate) fn bounded(bound: f64) -> Self {
        Within {
            bound,
            every_pair: true,
            no_route: false,
        }
    }
}

/// the share of a build's nodes past which a bounded build judges every
/// pair ([`Within`])
const WITHIN_SHARE: f64 = 0.5;

/// the relative slack between a route's length and the bound of a build
/// that found it ([`Within`]): far more than the rounding of the sums of a
/// route's edges and of the distances that bound its pairs
pub(crate) const WITHIN_SLACK: f64 = 4e-9;

/// one plan's clearance state: the [`SweepCtx`] and both endpoints' escape
/// and containment sets. All of it is a function of the endpoints and the
/// hard set alone, so the direct-chord test, the graph build and the
/// smoothing pass read one copy and agree to the last bit.
pub(crate) struct PlanSweep {
    pub(crate) ctx: SweepCtx,
    /// the radius the plan is made at
    robot_radius_m: f64,
    start: Point2d,
    end: Point2d,
    start_escape: Vec<usize>,
    end_escape: Vec<usize>,
    start_contained: Vec<usize>,
    end_contained: Vec<usize>,
    /// the nodes the plan's retries add ([`Retry::Slides`] and
    /// [`Retry::Contact`]), placed the first time a build of the plan
    /// carries them
    extra_nodes: std::cell::OnceCell<ExtraNodes>,
    contact_nodes: std::cell::OnceCell<ExtraNodes>,
    /// by endpoint and node index, whether an endpoint row joins the
    /// endpoint to a corner node (0 unknown, 1 no, 2 yes). A retry's corners
    /// extend the first build's, so a node keeps its index in every build of
    /// the plan, and no retry sweeps a pair a build before it has.
    endpoint_edges: std::cell::RefCell<[Vec<u8>; 2]>,
    /// by pair of an endpoint or a node of the plan's own other than a
    /// contact node, and another such node or a corner, both named as
    /// [`EdgeRules::stable_id`] names them, the answers the plan's builds
    /// found for it, as [`SharedPairs::answers`] keeps them: with a
    /// footprint, the same pair answers alike in every build of the plan
    pair_answers: std::cell::RefCell<crate::pathfinding::WordMap<[u64; 2], u8>>,
}

/// a plan's own nodes for one retry: its [`wall_band_nodes`], then the
/// start's slide-out nodes ([`slide_out_nodes`]) and contact nodes
/// ([`contact_nodes`]), then the goal's.
pub(crate) struct ExtraNodes {
    nodes: Vec<Point2d>,
    /// how many of `nodes` are wall-band nodes
    walls: usize,
    /// how many of `nodes` are the start's
    starts: usize,
    /// by node, the obstacles a contact node stands in contact with, all of
    /// them ones its end is parked against; empty for every other node, and
    /// no entries at all when the retry places no contact node
    contact: Vec<Vec<usize>>,
    /// by node, for each obstacle of its `contact`, the pieces of it the
    /// node reaches into ([`SweepCtx::touched_pieces`])
    pieces: Vec<Vec<PieceMask>>,
    /// by node, whether a contact node stands no nearer or deeper than its
    /// end ([`SweepCtx::keeps_to_run`], exact); true for every other node
    exact: Vec<bool>,
}

/// pieces of an obstacle as a bit mask by index, 64 to a word
/// ([`SweepCtx::touched_pieces`])
type PieceMask = Vec<u64>;

/// the lists [`contact_nodes`] adds each contact node to: the nodes, then
/// by node its [`ExtraNodes`] `contact`, `pieces` and `exact`
type ContactLists<'a> = (
    &'a mut Vec<Point2d>,
    &'a mut Vec<Vec<usize>>,
    &'a mut Vec<Vec<PieceMask>>,
    &'a mut Vec<bool>,
);

/// whether every piece `inner` holds `outer` holds too
fn mask_within(inner: &[u64], outer: &[u64]) -> bool {
    inner
        .iter()
        .enumerate()
        .all(|(w, &bits)| bits & !outer.get(w).copied().unwrap_or(0) == 0)
}

/// how many searches [`EdgeRules::settle`] makes before it settles
/// whether any route clears
const LAZY_SEARCHES: usize = 3;

/// the extras of a retry that adds none
static NO_EXTRAS: ExtraNodes = ExtraNodes {
    nodes: Vec::new(),
    walls: 0,
    starts: 0,
    contact: Vec::new(),
    pieces: Vec::new(),
    exact: Vec::new(),
};

impl ExtraNodes {
    /// the index of the start's first own node and of the goal's in a build
    /// whose extras begin at `extras_from`
    fn owner_from(&self, extras_from: usize) -> [usize; 2] {
        [
            extras_from + self.walls,
            extras_from + self.walls + self.starts,
        ]
    }

    /// the obstacles the extra node `i` (counted from the first extra)
    /// stands in contact with, when it is a contact node
    fn contact_of(&self, i: usize) -> Option<&[usize]> {
        self.contact
            .get(i)
            .map(Vec::as_slice)
            .filter(|set| !set.is_empty())
    }

    /// whether the extra node `i` (counted from the first extra) may anchor
    /// an edge outside its end's run: any node but a contact node standing
    /// deeper than its end, within the tolerance
    fn anchors(&self, i: usize) -> bool {
        self.exact.get(i).copied().unwrap_or(true)
    }

    /// the pieces of obstacle `k` the extra node `i` (counted from the
    /// first extra) reaches into, when it is a contact node touching `k`
    fn pieces_of(&self, i: usize, k: usize) -> &[u64] {
        let at = self
            .contact_of(i)
            .and_then(|set| set.iter().position(|&o| o == k));
        at.and_then(|at| self.pieces.get(i)?.get(at))
            .map_or(&[], Vec::as_slice)
    }
}

impl PlanSweep {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        start: Point2d,
        end: Point2d,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        footprint: Option<&RobotFootprint>,
        sweep: &SweepHeading,
        escapable: &[usize],
        authored: Option<&[&Obstacle]>,
    ) -> Self {
        let mut ctx = SweepCtx::new(robot_radius_m, footprint, sweep, hard_obstacles);
        // `authored` is the obstacle set the stand-ins replaced, index for
        // index; only the replaced shapes are kept.
        if let Some(authored) = authored {
            ctx.authored = hard_obstacles
                .iter()
                .zip(authored)
                .map(|(planned, original)| {
                    (planned.shape != original.shape).then(|| original.shape.clone())
                })
                .collect();
            ctx.authored_pieces = hard_obstacles
                .iter()
                .map(|_| std::cell::OnceCell::new())
                .collect();
        }
        let reach_m = ctx.reach_m();
        PlanSweep {
            robot_radius_m,
            start,
            end,
            start_escape: endpoint_escape_set(start, hard_obstacles, reach_m),
            end_escape: endpoint_escape_set(end, hard_obstacles, reach_m),
            start_contained: endpoint_containment_set(start, hard_obstacles, escapable),
            end_contained: endpoint_containment_set(end, hard_obstacles, escapable),
            extra_nodes: std::cell::OnceCell::new(),
            contact_nodes: std::cell::OnceCell::new(),
            endpoint_edges: std::cell::RefCell::new([Vec::new(), Vec::new()]),
            pair_answers: std::cell::RefCell::new(Default::default()),
            ctx,
        }
    }

    /// whether an edge of the plan may come into obstacle `k`: the start or
    /// the goal is parked against it or stands inside it
    pub(crate) fn lets_end_in(&self, k: usize) -> bool {
        self.start_escape.contains(&k)
            || self.end_escape.contains(&k)
            || self.start_contained.contains(&k)
            || self.end_contained.contains(&k)
    }

    /// the nodes the plan's `retry` adds to its corners ([`ExtraNodes`]).
    /// `hard_obstacles`, `keep_in` and `node_bounds` are the plan's, the
    /// same for every build of it.
    pub(crate) fn extras(
        &self,
        retry: Retry,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
    ) -> &ExtraNodes {
        match retry {
            Retry::Arcs => &NO_EXTRAS,
            Retry::Slides => self.extra_nodes.get_or_init(|| {
                self.slide_extras(hard_obstacles, robot_radius_m, keep_in, node_bounds)
            }),
            Retry::Contact => self.contact_nodes.get_or_init(|| {
                let slides = self.extras(
                    Retry::Slides,
                    hard_obstacles,
                    robot_radius_m,
                    keep_in,
                    node_bounds,
                );
                let mut nodes = slides.nodes[..slides.walls].to_vec();
                let mut contact = vec![Vec::new(); nodes.len()];
                let mut pieces = vec![Vec::new(); nodes.len()];
                let mut exact = vec![true; nodes.len()];
                let owned = [
                    &slides.nodes[slides.walls..slides.walls + slides.starts],
                    &slides.nodes[slides.walls + slides.starts..],
                ];
                let mut starts = 0;
                for (i, (endpoint, escape, contained)) in [
                    (self.start, &self.start_escape, &self.start_contained),
                    (self.end, &self.end_escape, &self.end_contained),
                ]
                .into_iter()
                .enumerate()
                {
                    let first = nodes.len();
                    nodes.extend_from_slice(owned[i]);
                    contact.resize(nodes.len(), Vec::new());
                    pieces.resize(nodes.len(), Vec::new());
                    exact.resize(nodes.len(), true);
                    contact_nodes(
                        endpoint,
                        escape,
                        contained,
                        hard_obstacles,
                        robot_radius_m,
                        keep_in,
                        node_bounds,
                        &self.ctx,
                        (&mut nodes, &mut contact, &mut pieces, &mut exact),
                    );
                    if i == 0 {
                        starts = nodes.len() - first;
                    }
                }
                if contact.iter().all(Vec::is_empty) {
                    contact.clear();
                    pieces.clear();
                    exact.clear();
                }
                ExtraNodes {
                    nodes,
                    walls: slides.walls,
                    starts,
                    contact,
                    pieces,
                    exact,
                }
            }),
        }
    }

    /// the obstacles of `obstacles` (the plan's hard set, read by the
    /// authored outlines behind any stand-ins) that an end is parked against
    /// and neither end stands inside, each a rectangle, a circle or a convex
    /// polygon of fewer than [`SIMPLIFY_MIN_VERTICES`] corners, with the
    /// deepest a held or turning outline goes into it on any edge of the
    /// plan: the deeper end's depth ([`Penetration`]) and
    /// [`PARKED_DEPTH_MARGIN_M`]. An edge comes into such an obstacle only
    /// from an end or a contact node, along a contact run held to the end's
    /// depth or to a contact node's, each beyond [`DEPTH_TOLERANCE_M`] at
    /// most, and a contact node stands no deeper than its end beyond that
    /// tolerance ([`SweepCtx::keeps_to_run`], [`deeper_than_its_ends`]); every
    /// other edge clears it. Each of these is read as one convex piece with
    /// no stand-in, so the depth along an edge is read on the obstacle
    /// itself. Empty in point mode and for an outline that turns with its
    /// edges ([`Barriers::separate_within`]).
    pub(crate) fn parked_depths(&self, obstacles: &[&Obstacle]) -> Vec<(usize, f64)> {
        let Some(hull) = self.ctx.field_frame_hull() else {
            return Vec::new();
        };
        let mut scratch = PenetrationScratch::default();
        let mut out = Vec::new();
        for (k, o) in obstacles.iter().enumerate() {
            let parked = self.start_escape.contains(&k) || self.end_escape.contains(&k);
            let inside = self.start_contained.contains(&k) || self.end_contained.contains(&k);
            // a polygon too small for a stand-in that is its own one convex
            // piece is read as a rectangle is
            let one_piece = match &o.shape {
                Shape::Rectangle { .. } | Shape::Circle { .. } => true,
                Shape::Polygon { vertices } => {
                    vertices.len() < SIMPLIFY_MIN_VERTICES
                        && *self.ctx.convex_pieces_of(k, &o.shape) == [o.shape.clone()]
                        && convex_parts(&o.shape).len() == 1
                }
            };
            if !parked || inside || !one_piece {
                continue;
            }
            let Some(depth) = Penetration::new(hull, &o.shape, &mut scratch) else {
                continue;
            };
            let deepest = depth.depth(self.start).max(depth.depth(self.end)).max(0.0);
            out.push((k, deepest + PARKED_DEPTH_MARGIN_M));
        }
        out
    }

    /// whether the barriers of this plan's key can wall its ends apart;
    /// false only when they cannot ([`Barriers::separate_within`]), so a
    /// plan that has not made them need not. Each kept blocker's region, a
    /// part of an obstacle plus the body turned half round, lies in a convex
    /// set read here in its stead: the obstacle's box grown by the body's
    /// bounds, or, for one whose box holds an end, the obstacle's hull plus
    /// the hull of the swept outline turned half round and scaled as the
    /// barriers scale it. A parked obstacle of `parked` is read so with the
    /// outline scaled for its depth; its box is grown by the bounds scaled
    /// at least as far, as the hull's inradius is no more than the bounds'
    /// least half-extent. The barriers wall the ends apart only when their
    /// regions and the outside of `inner` and the field bounds separate
    /// them, and then so do these sets and that outside: some cycle of sets
    /// that meet, each pair linked through a point of both and a set past a
    /// side linked beyond it, is crossed an odd number of times by the
    /// segment between the ends, the sets being convex and the ends inside
    /// none. True whenever an end stands in a set, the segment grazes a
    /// link, or the outline turns with its edges and an end stands in a
    /// box, which leaves the answer to the barriers.
    pub(crate) fn may_be_walled(
        &self,
        obstacles: &[&Obstacle],
        (lo, hi): (Point2d, Point2d),
        parked: &[(usize, f64)],
        inner: (Point2d, Point2d),
    ) -> bool {
        let (start, goal) = (self.start, self.end);
        let inside_field =
            |p: Point2d| p.x_m >= lo.x_m && p.x_m <= hi.x_m && p.y_m >= lo.y_m && p.y_m <= hi.y_m;
        if !inside_field(start) || !inside_field(goal) {
            return false;
        }
        let (body_lo, body_hi) = self.ctx.body_bounds();
        let reach_bound = (-body_lo.x_m)
            .min(body_hi.x_m)
            .min(-body_lo.y_m)
            .min(body_hi.y_m);
        // the swept outline's hull and its inradius, made when a box holds
        // an end
        let hull = std::cell::OnceCell::new();
        let hull = || {
            hull.get_or_init(|| match &self.ctx.model {
                ClearanceModel::Swept {
                    outline,
                    travel_aligned: false,
                    ..
                } => {
                    let ring = crate::field::convex_hull(outline.clone());
                    inradius(&ring).map(|reach| (ring, reach))
                }
                _ => None,
            })
            .as_ref()
        };
        let box_ring = |a: Point2d, b: Point2d| {
            vec![a, Point2d::new(b.x_m, a.y_m), b, Point2d::new(a.x_m, b.y_m)]
        };
        let mut sets: Vec<(Vec<Point2d>, (Point2d, Point2d))> = Vec::with_capacity(obstacles.len());
        for (k, o) in obstacles.iter().enumerate() {
            let depth = match parked.iter().find(|&&(p, _)| p == k) {
                Some(&(_, depth)) => Some(depth),
                None if self.lets_end_in(k) => continue,
                None => None,
            };
            let scale = 1.0 - (depth.unwrap_or(0.0) + BARRIER_SLACK_M) / reach_bound;
            if depth.is_some() && (scale.is_nan() || scale <= 0.0) {
                continue;
            }
            let shape_ring = match &o.shape {
                Shape::Rectangle { min, max } => box_ring(*min, *max),
                Shape::Circle { center, radius_m } => box_ring(
                    Point2d::new(center.x_m - radius_m, center.y_m - radius_m),
                    Point2d::new(center.x_m + radius_m, center.y_m + radius_m),
                ),
                Shape::Polygon { vertices } => crate::field::convex_hull(vertices.clone()),
            };
            let Some((min, max)) = ring_box(&shape_ring) else {
                continue;
            };
            // grown a part per million and a micrometre past the body's
            // scaled bounds, more than any rounding of either
            let grow = |v: f64| v * scale.max(0.0) * (1.0 + 1e-6) + 1e-6;
            let (a, b) = (
                Point2d::new(min.x_m - grow(body_hi.x_m), min.y_m - grow(body_hi.y_m)),
                Point2d::new(max.x_m + grow(-body_lo.x_m), max.y_m + grow(-body_lo.y_m)),
            );
            let holds =
                |p: Point2d| p.x_m >= a.x_m && p.x_m <= b.x_m && p.y_m >= a.y_m && p.y_m <= b.y_m;
            if !holds(start) && !holds(goal) {
                sets.push((box_ring(a, b), (a, b)));
                continue;
            }
            // the obstacle's hull plus the hull turned half round, scaled
            // as the barriers scale it for this obstacle and a part per
            // million farther
            let Some((ring, reach)) = hull() else {
                return true;
            };
            let scale = 1.0 - (depth.unwrap_or(0.0) + BARRIER_SLACK_M) / reach;
            if scale.is_nan() || scale <= 0.0 {
                continue;
            }
            let grown = scale * (1.0 + 1e-6);
            let mut flipped: Vec<Point2d> = ring
                .iter()
                .map(|h| Point2d::new(-h.x_m * grown, -h.y_m * grown))
                .collect();
            flipped.sort_unstable_by_key(|&p| crate::field::hull_sort_key(p));
            let mut region = sum_hull(&shape_ring, &flipped);
            orient_ccw(&mut region);
            if region.len() < 3 || inside_convex(start, &region) || inside_convex(goal, &region) {
                return true;
            }
            let Some(bounds) = ring_box(&region) else {
                return true;
            };
            sets.push((region, bounds));
        }
        let n = sets.len();
        let outside = n;
        let hub = |i: usize| ring_mean(&sets[i].0);
        // the box the route keeps to: the node box within the field bounds
        let keep = (
            Point2d::new(inner.0.x_m.max(lo.x_m), inner.0.y_m.max(lo.y_m)),
            Point2d::new(inner.1.x_m.min(hi.x_m), inner.1.y_m.min(hi.y_m)),
        );
        let orient = |p: Point2d, q: Point2d, r: Point2d| {
            (q.x_m - p.x_m) * (r.y_m - p.y_m) - (q.y_m - p.y_m) * (r.x_m - p.x_m)
        };
        const GRAZE: f64 = 1e-10;
        let mut adjacency: Vec<Vec<(usize, bool)>> = vec![Vec::new(); n + 1];
        let mut link = |a: usize, b: usize, path: &[Point2d]| -> bool {
            let mut odd = false;
            for w in path.windows(2) {
                let (p, q) = (w[0], w[1]);
                let (d1, d2) = (orient(start, goal, p), orient(start, goal, q));
                let (d3, d4) = (orient(p, q, start), orient(p, q, goal));
                if [d1, d2, d3, d4].iter().any(|d| d.abs() < GRAZE) {
                    return false;
                }
                if (d1 > 0.0) != (d2 > 0.0) && (d3 > 0.0) != (d4 > 0.0) {
                    odd = !odd;
                }
            }
            adjacency[a].push((b, odd));
            adjacency[b].push((a, odd));
            true
        };
        for i in 0..n {
            let (a, b) = sets[i].1;
            let h = hub(i);
            for j in i + 1..n {
                let (c, d) = sets[j].1;
                if a.x_m > d.x_m || c.x_m > b.x_m || a.y_m > d.y_m || c.y_m > b.y_m {
                    continue;
                }
                // a point of both, the mean of their common part's corners
                let common = clip_convex(&sets[i].0, &sets[j].0);
                if common.is_empty() {
                    continue;
                }
                if !link(i, j, &[h, ring_mean(&common), hub(j)]) {
                    return true;
                }
            }
            // a set that reaches a side of the kept box is linked beyond
            // it, from its hub to its corner farthest that way and on out
            let keys: [BarrierWall; 4] = [
                (|p| p.x_m, keep.0.x_m, (-1.0, 0.0)),
                (|p| -p.x_m, -keep.1.x_m, (1.0, 0.0)),
                (|p| p.y_m, keep.0.y_m, (0.0, -1.0)),
                (|p| -p.y_m, -keep.1.y_m, (0.0, 1.0)),
            ];
            for (key, side, (dx, dy)) in keys {
                let Some(corner) = sets[i]
                    .0
                    .iter()
                    .copied()
                    .min_by(|p, q| key(p).total_cmp(&key(q)))
                else {
                    continue;
                };
                if key(&corner) <= side {
                    let past = Point2d::new(corner.x_m + dx, corner.y_m + dy);
                    if !link(i, outside, &[h, corner, past]) {
                        return true;
                    }
                }
            }
        }
        let mut parity: Vec<Option<bool>> = vec![None; n + 1];
        let mut stack = Vec::new();
        for root in 0..=n {
            if parity[root].is_some() {
                continue;
            }
            parity[root] = Some(false);
            stack.push(root);
            while let Some(u) = stack.pop() {
                let pu = parity[u].unwrap_or(false);
                for &(v, odd) in &adjacency[u] {
                    match parity[v] {
                        None => {
                            parity[v] = Some(pu != odd);
                            stack.push(v);
                        }
                        Some(pv) => {
                            if (pu != odd) != pv {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    }

    /// whether this plan's ends enable the wall-band candidate `node`
    /// ([`wall_band_candidates`]): it stands no nearer a wall than the end
    /// nearer that wall ([`SweepCtx::allows_as_near_as`]). An end outside
    /// the bounds counts only for a node on its own way in: one within
    /// [`OUTSIDE_END_REACH`] corner radii of it, or a node of an obstacle
    /// it is parked against, within twice the corner radius of it. Elsewhere
    /// the bounds hold every node the corner radius off the wall.
    pub(crate) fn enables_wall_node(
        &self,
        node: Point2d,
        hard_obstacles: &[&Obstacle],
        node_bounds: &[crate::field::KeepIn],
        robot_radius_m: f64,
    ) -> bool {
        let corner_radius_m = self.ctx.corner_radius_m(robot_radius_m);
        let serves = |end: Point2d, escape: &[usize], contained: &[usize]| {
            distance(end, node) <= OUTSIDE_END_REACH * corner_radius_m
                || escape.iter().filter(|k| !contained.contains(k)).any(|&k| {
                    point_shape_distance(node, &hard_obstacles[k].shape) <= 2.0 * corner_radius_m
                })
        };
        node_bounds.iter().all(|region| {
            let ends: Vec<Point2d> = [
                (self.start, &self.start_escape, &self.start_contained),
                (self.end, &self.end_escape, &self.end_contained),
            ]
            .into_iter()
            .filter(|&(end, escape, contained)| {
                region.allows_center(end, 0.0) || serves(end, escape, contained)
            })
            .map(|(end, _, _)| end)
            .collect();
            self.ctx
                .allows_as_near_as(region, &ends, node, robot_radius_m)
        })
    }

    /// whether the plan builds with its own nodes from the first: its start
    /// or goal is parked against an obstacle it does not stand inside, or
    /// stands where the field bounds let no corner node stand.
    pub(crate) fn needs_own_nodes(
        &self,
        node_bounds: &[crate::field::KeepIn],
        robot_radius_m: f64,
    ) -> bool {
        let parked =
            |escape: &[usize], contained: &[usize]| escape.iter().any(|k| !contained.contains(k));
        parked(&self.start_escape, &self.start_contained)
            || parked(&self.end_escape, &self.end_contained)
            || [self.start, self.end].iter().any(|&end| {
                node_bounds
                    .iter()
                    .any(|region| !self.ctx.allows_center(region, end, robot_radius_m))
            })
    }

    /// both ends' slide-out nodes
    fn slide_extras(
        &self,
        hard_obstacles: &[&Obstacle],
        robot_radius_m: f64,
        keep_in: &[crate::field::KeepIn],
        node_bounds: &[crate::field::KeepIn],
    ) -> ExtraNodes {
        let mut out = Vec::new();
        let walls = 0;
        let mut starts = 0;
        let parked =
            |escape: &[usize], contained: &[usize]| escape.iter().any(|k| !contained.contains(k));
        if !parked(&self.start_escape, &self.start_contained)
            && !parked(&self.end_escape, &self.end_contained)
        {
            return ExtraNodes {
                nodes: out,
                walls,
                starts,
                contact: Vec::new(),
                pieces: Vec::new(),
                exact: Vec::new(),
            };
        }
        let corner_radius_m = self.ctx.corner_radius_m(robot_radius_m);
        let regions: Vec<ClearanceRegion> = hard_obstacles
            .iter()
            .enumerate()
            .flat_map(|(k, o)| {
                self.ctx
                    .convex_pieces_of(k, &o.shape)
                    .iter()
                    .filter_map(|piece| clearance_region(piece, corner_radius_m))
                    .collect::<Vec<_>>()
            })
            .collect();
        for (i, (endpoint, escape, contained)) in [
            (self.start, &self.start_escape, &self.start_contained),
            (self.end, &self.end_escape, &self.end_contained),
        ]
        .into_iter()
        .enumerate()
        {
            if i == 1 {
                starts = out.len() - walls;
            }
            slide_out_nodes(
                endpoint,
                escape,
                contained,
                hard_obstacles,
                robot_radius_m,
                keep_in,
                node_bounds,
                &self.ctx,
                &regions,
                &mut out,
            );
        }
        ExtraNodes {
            nodes: out,
            walls,
            starts,
            contact: Vec::new(),
            pieces: Vec::new(),
            exact: Vec::new(),
        }
    }
}

/// [`line_of_sight_with_ctx`] with endpoint escape exemptions. `exempt_a` /
/// `exempt_b` index obstacles touching each endpoint's footprint. The sweep
/// may remain in contact in one contiguous run anchored at that endpoint;
/// the center must stay outside the physical shape, contact cannot resume
/// after clearing it, and the edge reaches no deeper into the obstacle than
/// the endpoint stands. This permits departure from a wall or trench cap.
///
/// `inside_a` / `inside_b` lift the center rule only for escapable regions
/// containing the endpoint, such as Composer `.avoid(Region)` shapes. A start
/// 1 m from a hub can exit an authored 1.5 m keep-out; a start inside a physical
/// wall remains a localization error. Containment implies contact, so the
/// contiguous-contact rule restores the region constraint as soon as the
/// robot exits it.
#[allow(clippy::too_many_arguments)]
fn line_of_sight_with_escape(
    a: Point2d,
    b: Point2d,
    obstacles: &[&crate::field::Obstacle],
    ctx: &SweepCtx,
    exempt_a: &[usize],
    exempt_b: &[usize],
    inside_a: &[usize],
    inside_b: &[usize],
) -> bool {
    edge_line_of_sight(
        a, b, obstacles, ctx, exempt_a, exempt_b, inside_a, inside_b, false,
    )
}

/// [`line_of_sight_with_escape`] for a graph build's candidate edge. With
/// `ends_cleared` the build vouches that neither endpoint stands inside the
/// radius band of an obstacle it is not exempted from (see [`band_masks`]),
/// and point mode skips re-measuring the two endpoints against each obstacle.
#[allow(clippy::too_many_arguments)]
fn edge_line_of_sight(
    a: Point2d,
    b: Point2d,
    obstacles: &[&crate::field::Obstacle],
    ctx: &SweepCtx,
    exempt_a: &[usize],
    exempt_b: &[usize],
    inside_a: &[usize],
    inside_b: &[usize],
    ends_cleared: bool,
) -> bool {
    match &ctx.model {
        ClearanceModel::Swept {
            outline,
            travel_aligned,
            ..
        } => swept_footprint_clear(
            a,
            b,
            obstacles,
            outline,
            *travel_aligned,
            &ctx.aabbs,
            &ctx.center_boxes,
            &mut ctx.scratch.borrow_mut(),
            exempt_a,
            exempt_b,
            inside_a,
            inside_b,
            None,
            &ctx.authored,
            ctx,
        ),
        ClearanceModel::Point { radius_m } => swept_circle_clear(
            a,
            b,
            obstacles,
            *radius_m,
            exempt_a,
            exempt_b,
            inside_a,
            inside_b,
            ends_cleared,
            Some(ctx),
        ),
    }
}

/// one graph build's edge test, shared by the uncached build and the cached
/// one: the keep-in gate, point mode's band masks, and the plan's endpoint
/// exemptions.
struct EdgeRules<'a> {
    nodes: &'a [Point2d],
    hard_obstacles: &'a [&'a Obstacle],
    plan: &'a PlanSweep,
    /// whether the start and the goal pass the keep-in gate
    /// ([`keep_in_gate`]); every other node already has.
    ends_in: [bool; 2],
    /// the [`band_masks`] of the nodes from index 2, or empty
    bands: &'a [u64],
    /// by endpoint, the obstacles it is exempted at or contained in, as a
    /// mask
    exempt_bands: [u64; 2],
    outlines: Option<NodeOutlines<'a>>,
    /// the plan's own nodes in this build ([`ExtraNodes`]) and the index of
    /// the first
    own: &'a ExtraNodes,
    own_from: usize,
    /// the index of the start's first own node and of the goal's; the
    /// goal's run to the end of the node list
    slide_from: [usize; 2],
    /// by endpoint, the obstacles it is parked against: its escape list
    /// less the regions it stands inside
    parked: [Vec<usize>; 2],
    /// by endpoint, whether its row has joined it to each node so far,
    /// driven from the start or into the goal
    reached: std::cell::RefCell<[Vec<bool>; 2]>,
    /// by endpoint, the field bounds when it stands outside them
    /// ([`Self::come_in`])
    outside: [Option<(Point2d, Point2d)>; 2],
    /// by endpoint, for each obstacle of `parked`, the pieces of it the
    /// end reaches into ([`SweepCtx::touched_pieces`])
    end_pieces: [Vec<PieceMask>; 2],
    /// by pair from its lower node, what the build found of it, for a build
    /// that keeps it ([`Self::keep_pairs`]); empty for one that does not. In
    /// the low three bits ([`PAIR_JUDGED`]) its candidate (0 not judged, 1
    /// no edge, else 4 plus the ways as bits), in the next two its sweep (0
    /// not swept, 1 fails, 2 clears), and above those the ways the baked
    /// corner rows join it ([`PAIR_BAKED_ON`], [`PAIR_BAKED_BACK`])
    pairs: std::cell::RefCell<Vec<u8>>,
    /// the answers this build shares for its corner pairs with the other
    /// builds of its planning call ([`SharedPairs`]), when it shares them
    shared: Option<std::rc::Rc<std::cell::RefCell<SharedPairs>>>,
    /// by endpoint, the answers its row shares with the other builds of the
    /// planning call that have an end at the same place ([`SharedEnd`])
    end_rows: [Option<std::rc::Rc<std::cell::RefCell<Vec<u8>>>>; 2],
}

impl<'a> EdgeRules<'a> {
    /// `own` holds the plan's own nodes in this build, the first at index
    /// `own_from` ([`PlanSweep::extras`]).
    fn new(
        nodes: &'a [Point2d],
        hard_obstacles: &'a [&'a Obstacle],
        keep_in: &[crate::field::KeepIn],
        bands: &'a [u64],
        plan: &'a PlanSweep,
        (own, own_from): (&'a ExtraNodes, usize),
    ) -> Self {
        let in_region = keep_in_gate(nodes, keep_in);
        let parked = [
            (plan.start_escape.iter())
                .copied()
                .filter(|k| !plan.start_contained.contains(k))
                .collect::<Vec<usize>>(),
            (plan.end_escape.iter())
                .copied()
                .filter(|k| !plan.end_contained.contains(k))
                .collect(),
        ];
        let end_pieces = [0, 1].map(|end| {
            parked[end]
                .iter()
                .map(|&k| {
                    let shape = plan.ctx.run_shape(k, &hard_obstacles[k].shape);
                    plan.ctx.touched_pieces(nodes[end], k, shape)
                })
                .collect()
        });
        EdgeRules {
            nodes,
            hard_obstacles,
            plan,
            ends_in: [in_region(0), in_region(1)],
            bands,
            exempt_bands: [
                index_mask(&plan.start_escape) | index_mask(&plan.start_contained),
                index_mask(&plan.end_escape) | index_mask(&plan.end_contained),
            ],
            outlines: {
                let placing = plan_probe::count_start();
                let outlines = NodeOutlines::new(&plan.ctx, nodes);
                plan_probe::stop(plan_probe::OUTLINES_NS, placing);
                outlines
            },
            own,
            own_from,
            slide_from: own.owner_from(own_from),
            parked,
            reached: std::cell::RefCell::new([vec![false; nodes.len()], vec![false; nodes.len()]]),
            outside: [None; 2],
            end_pieces,
            pairs: std::cell::RefCell::new(Vec::new()),
            shared: None,
            end_rows: [None, None],
        }
    }

    /// share the answers of the corner pairs, nodes 2 up to the plan's own,
    /// with the other builds of this thread's planning call
    /// ([`shared_pairs`])
    fn share_corners(mut self) -> Self {
        self.shared = shared_pairs(
            self.hard_obstacles,
            &self.plan.ctx,
            &self.nodes[2.min(self.own_from)..self.own_from],
        );
        if let Some(shared) = &self.shared {
            let mut shared = shared.borrow_mut();
            let plan = self.plan;
            for (end, escape, contained) in [
                (0, &plan.start_escape, &plan.start_contained),
                (1, &plan.end_escape, &plan.end_contained),
            ] {
                // an end parked against an obstacle or inside a region has
                // edges that read the plan's escape rule
                if escape.is_empty() && contained.is_empty() {
                    self.end_rows[end] =
                        Some(shared.end_row(self.nodes[end], self.ends_in[end], self.outside[end]));
                }
            }
        }
        self
    }

    /// Whether edges that clear join the start to the goal through baked
    /// corners of one [`CornerSubgraph::joined_corners`] group, asked of the
    /// few corners nearest each end, which are the likeliest to clear. False
    /// says nothing of a route.
    fn ends_join_over_corners(&self, pre: &CornerSubgraph) -> bool {
        const TRIES: usize = 6;
        let groups = pre.joined_corners();
        // the first corner of `group` (any, with `None`) nearest `end` whose
        // edge clears
        let nearest_clear = |end: usize, group: Option<u32>| {
            // a corner this end's shared row already knows clears costs nothing
            if let Some(row) = &self.end_rows[end] {
                let known = row.borrow().iter().take(groups.len()).position(|&state| {
                    state >> 3 == 2 && state & 4 != 0 && state & (1 << end) != 0
                });
                let known = known.filter(|&k| {
                    groups[k] != NO_GROUP && group.map_or(true, |wanted| groups[k] == wanted)
                });
                if let Some(k) = known {
                    return Some(groups[k]);
                }
            }
            let mut tried = [usize::MAX; TRIES];
            for attempt in 0..TRIES {
                let next = (0..groups.len())
                    .filter(|&k| {
                        groups[k] != NO_GROUP
                            && group.map_or(true, |wanted| groups[k] == wanted)
                            && !tried[..attempt].contains(&k)
                    })
                    .min_by(|&a, &b| {
                        let from = |k: usize| {
                            crate::geometry::distance_squared(self.nodes[end], self.nodes[k + 2])
                        };
                        from(a).total_cmp(&from(b))
                    })?;
                tried[attempt] = next;
                if self.candidate(end, next + 2).is_some_and(|ways| ways[end])
                    && self.sweeps_known(end, next + 2)
                {
                    return Some(groups[next]);
                }
            }
            None
        };
        nearest_clear(0, None).is_some_and(|group| nearest_clear(1, Some(group)).is_some())
    }

    /// the shared row ([`SharedEnd`]) holding the answers of the pair of
    /// endpoint `i` and corner `j`, when this build shares them
    fn end_row(&self, i: usize, j: usize) -> Option<&std::cell::RefCell<Vec<u8>>> {
        if i >= 2 || j < 2 || j >= self.own_from {
            return None;
        }
        self.end_rows[i].as_deref()
    }

    /// where the corner pair `i < j`, both below the plan's own nodes, keeps
    /// its shared answers ([`SharedPairs::answers`]), when this build shares
    /// them
    fn shared_at(&self, i: usize, j: usize) -> Option<usize> {
        (i >= 2 && j < self.own_from && self.shared.is_some())
            .then(|| (j - 2) * (j - 3) / 2 + i - 2)
    }

    /// node `k` as every build of the plan names it: an endpoint or a
    /// corner by its index, which a retry's corners keep
    /// ([`PlanSweep::endpoint_edges`]); a node of the plan's own by its end
    /// and its place among that end's nodes, which list the same slide-out
    /// nodes first in every retry ([`PlanSweep::extras`]). `None` for a
    /// contact node, whose run sets it apart.
    fn stable_id(&self, k: usize) -> Option<u64> {
        if k < self.own_from {
            return Some(k as u64);
        }
        if self.contact_of(k).is_some() {
            return None;
        }
        Some(match self.owner(k) {
            Some(end) => 1 << 40 | (end as u64) << 32 | (k - self.slide_from[end]) as u64,
            None => 1 << 41 | (k - self.own_from) as u64,
        })
    }

    /// the key the plan keeps the answers of the pair `i < j` by
    /// ([`PlanSweep::pair_answers`]): a pair of an endpoint or a slide-out
    /// node, without a contact node, with a footprint
    fn plan_pair(&self, i: usize, j: usize) -> Option<[u64; 2]> {
        if self.plan.ctx.is_point() || (i >= 2 && j < self.own_from) || !share_answers() {
            return None;
        }
        Some([self.stable_id(i)?, self.stable_id(j)?])
    }

    /// note the field bounds (`node_bounds`) either end stands outside of,
    /// for [`Self::comes_in`]
    fn come_in(mut self, node_bounds: &[crate::field::KeepIn]) -> Self {
        for end in 0..2 {
            self.outside[end] = outside_bounds(self.nodes[end], node_bounds);
        }
        self
    }

    /// whether the edge from endpoint `end`, when it stands outside the
    /// field bounds, to node `other` comes into them within
    /// [`OUTSIDE_END_REACH`] corner radii past the end's own way straight
    /// in ([`comes_in_within`]): an end outside the field takes its own way
    /// in, and the route does not run along the outside of the wall.
    fn comes_in(&self, end: usize, other: usize) -> bool {
        self.outside[end].map_or(true, |bounds| {
            comes_in_within(
                self.nodes[end],
                self.nodes[other],
                bounds,
                OUTSIDE_END_REACH * self.plan.ctx.corner_radius_m(self.plan.robot_radius_m),
            )
        })
    }

    /// the endpoint a node `k` of the plan's own belongs to
    fn owner(&self, k: usize) -> Option<usize> {
        if k >= self.slide_from[1] {
            Some(1)
        } else if k >= self.slide_from[0] {
            Some(0)
        } else {
            None
        }
    }

    /// the obstacles node `k` stands in contact with, when it is a contact
    /// node
    fn contact_of(&self, k: usize) -> Option<&'a [usize]> {
        k.checked_sub(self.own_from)
            .and_then(|i| self.own.contact_of(i))
    }

    /// the pieces of obstacle `o` node `k` reaches into, when `o` is in the
    /// set of the run it carries ([`Self::run_of`])
    fn pieces_of(&self, k: usize, o: usize) -> &[u64] {
        match k {
            0 | 1 => (self.parked[k].iter().position(|&p| p == o))
                .and_then(|at| self.end_pieces[k].get(at))
                .map_or(&[], Vec::as_slice),
            _ => k
                .checked_sub(self.own_from)
                .map_or(&[], |i| self.own.pieces_of(i, o)),
        }
    }

    /// whether node `inner`, carrying a run with the obstacles
    /// `inner_set`, touches nothing node `outer`, with `outer_set`, does
    /// not: each obstacle and, with a footprint that reads one by its
    /// pieces, each piece of it
    fn touches_within(
        &self,
        (inner, inner_set): (usize, &[usize]),
        (outer, outer_set): (usize, &[usize]),
    ) -> bool {
        inner_set.iter().all(|&o| {
            outer_set.contains(&o)
                && mask_within(self.pieces_of(inner, o), self.pieces_of(outer, o))
        })
    }

    /// whose contact run node `k` carries, and with which obstacles: the
    /// start's or the goal's, for that end and its contact nodes
    fn run_of(&self, k: usize) -> Option<(usize, &[usize])> {
        match k {
            0 | 1 => Some((k, &self.parked[k])),
            _ => {
                let set = self.contact_of(k)?;
                Some((self.owner(k)?, set))
            }
        }
    }

    /// which ways an edge between `i` and `j` (`i < j`) may be driven, `i`
    /// to `j` and `j` to `i`. A contact node carries its end's contact run
    /// on: the start's is entered only along the start's run, and the
    /// goal's left only along the goal's. Along the start's run contact with
    /// an obstacle, or with a piece of one a footprint reads by its pieces,
    /// may end but not begin, so a node takes on only what the one before
    /// it touches; along the goal's it may begin but not end.
    fn directions(&self, i: usize, j: usize) -> [bool; 2] {
        if self.own.contact.is_empty() {
            return [true, true];
        }
        let (run_i, run_j) = (self.run_of(i), self.run_of(j));
        let contact = |k: usize| k >= 2 && self.contact_of(k).is_some();
        let drive = |from: usize,
                     run_from: Option<(usize, &[usize])>,
                     to: usize,
                     run_to: Option<(usize, &[usize])>| {
            match (run_from, run_to) {
                (Some((0, set_from)), Some((0, set_to))) => {
                    self.touches_within((to, set_to), (from, set_from))
                }
                (Some((1, set_from)), Some((1, set_to))) => {
                    self.touches_within((from, set_from), (to, set_to))
                }
                _ => {
                    !(contact(to) && run_to.is_some_and(|(end, _)| end == 0))
                        && !(contact(from) && run_from.is_some_and(|(end, _)| end == 1))
                }
            }
        };
        [drive(i, run_i, j, run_j), drive(j, run_j, i, run_i)]
    }

    /// which ways, `i` to `j` and `j` to `i`, an edge touching a node of an
    /// endpoint's own serves no route: driven into a node the start
    /// reaches directly, or out of one that reaches the goal directly, it
    /// is never shorter than that direct edge. A pair with neither way left
    /// is not swept. The endpoint rows come first in every build, so where
    /// they are swept as they are visited (a point sweep's) each such pair
    /// is decided before it is visited; a row swept only as a route needs it
    /// rules out nothing here.
    fn dominated(&self, i: usize, j: usize) -> [bool; 2] {
        let reached = self.reached.borrow();
        let owned = |k: usize, end: usize| self.owner(k) == Some(end);
        let dominated = |from: usize, to: usize| {
            (from != 0 && (owned(from, 0) || owned(to, 0)) && reached[0][to])
                || (to != 1 && (owned(from, 1) || owned(to, 1)) && reached[1][from])
        };
        [dominated(i, j), dominated(j, i)]
    }

    /// which ways the build joins nodes `i` and `j` (`i < j`) by an edge,
    /// `i` to `j` and `j` to `i`; `None` for no edge.
    #[inline(always)]
    fn admits(&self, i: usize, j: usize) -> Option<[bool; 2]> {
        let mut ways = self.directions(i, j);
        if j >= self.slide_from[0] {
            let dominated = self.dominated(i, j);
            ways = [ways[0] && !dominated[0], ways[1] && !dominated[1]];
        }
        if ways == [false, false] {
            return None;
        }
        let joined = self.sweeps_known(i, j);
        if !joined {
            return None;
        }
        if i < 2 {
            let mut reached = self.reached.borrow_mut();
            // the start's row is driven from the start, the goal's into it
            reached[i][j] = ways[i];
            if j < 2 {
                reached[j][i] = ways[1 - i];
            }
        }
        Some(ways)
    }

    /// which ways a pair touching one of the plan's own nodes or an unbaked
    /// corner ([`CornerSubgraph::baked`]), neither of them an endpoint, may
    /// be joined, before its sweep: the directions and
    /// the pruning of [`Self::admits`], the band masks, and the robot
    /// center crossing no obstacle, which every sweep refuses. `None` for a
    /// pair these rule out.
    fn candidate(&self, i: usize, j: usize) -> Option<[bool; 2]> {
        if plan_probe::COUNTING {
            plan_probe::count(plan_probe::CANDIDATES, 1);
            if plan_probe::seen(self.pair_key(1, i, j)) {
                plan_probe::count(plan_probe::CANDIDATES_SEEN, 1);
            }
        }
        let Some(at) = self.shared_at(i, j) else {
            if let Some(row) = self.end_row(i, j) {
                let state = row.borrow()[j - 2] & 7;
                if state != 0 {
                    answer_read();
                    return (state >= 4).then_some([state & 1 != 0, state & 2 != 0]);
                }
                let ways = self.judge_candidate(i, j);
                row.borrow_mut()[j - 2] |= match ways {
                    Some([on, back]) => 4 | u8::from(on) | u8::from(back) << 1,
                    None => 1,
                };
                return ways;
            }
            let Some(key) = self.plan_pair(i, j) else {
                return self.judge_candidate(i, j);
            };
            let state = self
                .plan
                .pair_answers
                .borrow()
                .get(&key)
                .map_or(0, |s| s & 7);
            if state != 0 {
                answer_read();
                return (state >= 4).then_some([state & 1 != 0, state & 2 != 0]);
            }
            let ways = self.judge_candidate(i, j);
            *self.plan.pair_answers.borrow_mut().entry(key).or_insert(0) |= match ways {
                Some([on, back]) => 4 | u8::from(on) | u8::from(back) << 1,
                None => 1,
            };
            return ways;
        };
        let shared = self.shared.as_ref().expect("shared answers");
        let state = shared.borrow().answers[at] & 7;
        if state != 0 {
            answer_read();
            return (state >= 4).then_some([state & 1 != 0, state & 2 != 0]);
        }
        let ways = self.judge_candidate(i, j);
        shared.borrow_mut().answers[at] |= match ways {
            Some([on, back]) => 4 | u8::from(on) | u8::from(back) << 1,
            None => 1,
        };
        ways
    }

    /// [`Self::candidate`] judged afresh
    fn judge_candidate(&self, i: usize, j: usize) -> Option<[bool; 2]> {
        let mut ways = self.directions(i, j);
        if j >= self.slide_from[0] {
            let dominated = self.dominated(i, j);
            ways = [ways[0] && !dominated[0], ways[1] && !dominated[1]];
        }
        if ways == [false, false] {
            return None;
        }
        if i < 2 && !self.ends_in[i] {
            return None;
        }
        if !self.bands.is_empty() {
            let band = |k: usize| if k < 2 { 0 } else { self.bands[k - 2] };
            let mask = |k: usize| match k {
                0 | 1 => self.exempt_bands[k],
                _ => self.contact_of(k).map_or(0, index_mask),
            };
            if (band(i) | band(j)) & !(mask(i) | mask(j)) != 0 {
                return None;
            }
        }
        let (a, b) = (self.nodes[i], self.nodes[j]);
        let ctx = &self.plan.ctx;
        // an endpoint's escape and the regions it stands inside are the
        // sweep's to judge
        let exempt = |k: usize| match i {
            0 => self.plan.start_escape.contains(&k) || self.plan.start_contained.contains(&k),
            1 => self.plan.end_escape.contains(&k) || self.plan.end_contained.contains(&k),
            _ => false,
        };
        // only a contact node can stand on an obstacle's boundary, one it
        // touches
        let touched = |n: usize, k: usize| self.contact_of(n).is_some_and(|set| set.contains(&k));
        if self.hard_obstacles.iter().enumerate().any(|(k, o)| {
            !exempt(k)
                && ctx.near_box(k, a, b, 0.0)
                && if touched(i, k) || touched(j, k) {
                    segment_crosses_shape_leaving_boundary(a, b, ctx.run_shape(k, &o.shape))
                } else {
                    segment_crosses_shape(a, b, &o.shape)
                }
        }) {
            return None;
        }
        Some(ways)
    }

    /// sweep the pending pairs ([`Self::candidate`]) a shortest route
    /// needs, and drop the rest. The contact runs go first
    /// ([`Self::run_reach`]). Then the graph is searched, the pending edges
    /// along the route found swept up to the first that fails, which is
    /// dropped, and searched again, until a route's every edge clears; past
    /// a few searches, whether any route clears is settled
    /// ([`Self::connects`]) and, when one does, a shortest
    /// ([`Self::shortest`]). The route found is the graph's shortest over
    /// the edges that clear. With `complete`, every pair a route that long
    /// could take is swept as well ([`Self::complete`]), and the pairs of the
    /// route the plan's own search takes ([`crate::pathfinding::plan_route`]).
    fn settle(
        &self,
        graph: &mut VisibilityGraph,
        mut pending: Vec<(usize, usize)>,
        complete: bool,
        reached: Option<Vec<bool>>,
    ) -> bool {
        if pending.is_empty() {
            return false;
        }
        let n = graph.len();
        let ran = reached.is_some();
        let mut open = reached.unwrap_or_else(|| pair_flags(n * n));
        for &(i, j) in &pending {
            open[i * n + j] = true;
        }
        // a contact node its end's run does not reach, or that does not
        // reach its end along it, is on no route: its edges are left out,
        // unless the build has run the runs and left them out already, and
        // hands over the pairs' open flags (`reached`)
        if !self.own.contact.is_empty() && !ran {
            let joined = self.run_reach(graph, &mut open);
            let lost = |k: usize| self.contact_of(k).is_some() && !joined[k];
            plan_probe::count(
                plan_probe::CONTACT_LOST,
                (0..n).filter(|&k| lost(k)).count() as u64,
            );
            if (0..n).any(lost) {
                for (k, row) in graph.edges.iter_mut().enumerate() {
                    if lost(k) {
                        row.clear();
                    } else {
                        row.retain(|&(j, _)| !lost(j));
                    }
                }
                pending.retain(|&(i, j)| !lost(i) && !lost(j));
            }
        }
        let mut searches = 0;
        let mut routed = false;
        let mut widened = false;
        while let Some(found) = crate::pathfinding::dijkstra(graph, 0, 1) {
            // an edge still to be swept can only fall out, so no route over
            // this graph is shorter than this one
            if found.total_distance_m > SETTLE_BOUND.with(std::cell::Cell::get) {
                SETTLE_END.with(|end| end.set(SETTLED_LONGER));
                done_with_flags(open);
                return false;
            }
            let failed = found.path.windows(2).find_map(|step| {
                let (i, j) = (step[0].min(step[1]), step[0].max(step[1]));
                let was = std::mem::replace(&mut open[i * n + j], false);
                (was && !self.sweeps_known(i, j)).then_some((i, j))
            });
            match failed {
                Some((i, j)) => graph.drop_edge(i, j),
                None => {
                    routed = true;
                    break;
                }
            }
            searches += 1;
            if searches == LAZY_SEARCHES {
                // past a handful of searches, settling whether a route
                // clears at all and then sweeping what a shortest needs
                // costs less than searching on
                widened = true;
                routed = self.connects(graph, &mut open);
                let reached = routed && self.shortest(graph, &mut open);
                #[cfg(test)]
                CONNECTS.with(|asked| {
                    let (count, unreached) = asked.get();
                    asked.set((count + 1, unreached + usize::from(routed && !reached)));
                });
                let _ = reached;
                break;
            }
        }
        if routed && complete {
            self.complete(graph, &mut open, &pending);
        }
        // the smoothing pass reads the graph's edges between the route's
        // nodes ([`crate::pathfinding::smooth_path_with_ctx`]), and a route
        // tied with the one found may take one of them: every pair of the
        // route's nodes is swept, until the route over the swept edges
        // stands
        let unswept = |open: &[bool], i: usize, j: usize| open[i.min(j) * n + i.max(j)];
        let search = |graph: &VisibilityGraph, open: &[bool]| {
            if complete {
                crate::pathfinding::plan_route_skipping(graph, |i, j| unswept(open, i, j))
            } else {
                crate::pathfinding::dijkstra_skipping(graph, 0, 1, |i, j| unswept(open, i, j))
            }
        };
        while let Some(found) = routed.then(|| search(graph, &open)).flatten() {
            let mut swept = false;
            for (a, &i) in found.path.iter().enumerate() {
                for &j in found.path.iter().skip(a + 2) {
                    let (i, j) = (i.min(j), i.max(j));
                    if std::mem::replace(&mut open[i * n + j], false) {
                        swept = true;
                        if !self.sweeps_known(i, j) {
                            graph.drop_edge(i, j);
                        }
                    }
                }
            }
            if !swept {
                break;
            }
        }
        // the pending pairs no route needed go, every row filtered once
        if pending.iter().any(|&(i, j)| open[i * n + j]) {
            for (i, row) in graph.edges.iter_mut().enumerate() {
                row.retain(|&(j, _)| !open[i.min(j) * n + i.max(j)]);
            }
        }
        done_with_flags(open);
        widened
    }

    /// sweep every pending pair (`open`, by pair) on a way from the start to
    /// the goal no longer than the shortest route over the swept edges,
    /// within a relative 1e-9 that covers the rounding of any route's sum:
    /// the pairs whose start-side and goal-side distances over every edge
    /// left (the pending ones too, each a lower bound) and own length come
    /// to no more. Dropping a pair that fails can only lengthen those
    /// distances, so the sweep repeats until it finds no pair left to
    /// sweep. Then every edge on a route as short as the shortest, by the
    /// plan's own search's sums, has been swept, and so has every edge into
    /// a node of such a route that ties its distance: the plan's search over
    /// these edges, which share its start and goal rows, settles every node
    /// of its route from the same node, in the same order, as over every
    /// edge that clears, and takes the same route.
    fn complete(&self, graph: &mut VisibilityGraph, open: &mut [bool], pending: &[(usize, usize)]) {
        let n = graph.len();
        let mut due = Vec::new();
        loop {
            let best = crate::pathfinding::dijkstra_skipping(graph, 0, 1, |i, j| {
                open[i.min(j) * n + i.max(j)]
            });
            let Some(best) = best.map(|found| found.total_distance_m) else {
                return;
            };
            let bound = best + 1e-9 * (1.0 + best);
            let from_start = graph.distances_from(0);
            let to_goal = graph.distances_to(1);
            due.clear();
            due.extend(pending.iter().copied().filter(|&(i, j)| {
                let d = distance(self.nodes[i], self.nodes[j]);
                open[i * n + j]
                    && (from_start[i] + d + to_goal[j] <= bound
                        || from_start[j] + d + to_goal[i] <= bound)
            }));
            if due.is_empty() {
                return;
            }
            for &(i, j) in &due {
                open[i * n + j] = false;
                if !self.sweeps_known(i, j) {
                    graph.drop_edge(i, j);
                }
            }
        }
    }

    /// sweep the pending edges (`open`, by pair) a shortest route over the
    /// edges that clear needs: an A* search from the start, guided by the
    /// shortest way to the goal over every edge left, that sweeps a pending
    /// edge only when a node is first reached across it. Whether it reached
    /// the goal.
    fn shortest(&self, graph: &mut VisibilityGraph, open: &mut [bool]) -> bool {
        use crate::pathfinding::OrdF64;
        use std::cmp::Reverse;
        let n = graph.len();
        let to_goal = graph.distances_to(1);
        let mut done = vec![false; n];
        // by the estimate of the route's length, the way's length to the
        // node, the way's to the node before it, that node, and the node:
        // of two ways alike to a node, the one a search of the whole graph
        // keeps, from the node it settles first
        let mut queue = std::collections::BinaryHeap::new();
        queue.push(Reverse((
            OrdF64(to_goal[0]),
            OrdF64(0.0),
            OrdF64(0.0),
            usize::MAX,
            0usize,
        )));
        plan_probe::count(plan_probe::SEARCH_RUNS, 1);
        while let Some(Reverse((_, OrdF64(way), _, from, k))) = queue.pop() {
            crate::worker_pool::stop_if_cancelled();
            plan_probe::count(plan_probe::HEAP_POPS, 1);
            if done[k] {
                plan_probe::count(plan_probe::STALE_POPS, 1);
                continue;
            }
            if from != usize::MAX {
                let (a, b) = (from.min(k), from.max(k));
                if std::mem::replace(&mut open[a * n + b], false) && !self.sweeps_known(a, b) {
                    graph.drop_edge(a, b);
                    continue;
                }
            }
            done[k] = true;
            if k == 1 {
                return true;
            }
            for &(j, d) in &graph.edges[k] {
                if !done[j] && to_goal[j].is_finite() {
                    let next = way + d;
                    queue.push(Reverse((
                        OrdF64(next + to_goal[j]),
                        OrdF64(next),
                        OrdF64(way),
                        k,
                        j,
                    )));
                }
            }
        }
        false
    }

    /// whether the goal is reached from the start over edges that clear:
    /// the nodes reached from the start and those reaching the goal grow in
    /// turn, each across the edges leaving it, a pending edge (`open`, by
    /// pair) swept as it is crossed and dropped when it fails, until the
    /// two meet or one can grow no further.
    fn connects(&self, graph: &mut VisibilityGraph, open: &mut [bool]) -> bool {
        let n = graph.len();
        // the goal's side grows across the edges into its nodes, which a
        // failed sweep takes out of these lists as it takes them out of the
        // graph
        let mut into = graph.edges_into();
        // by side, the nodes reached (the start's) or reaching (the goal's);
        // those whose edges are still to cross; and the pending edges met,
        // swept only once no swept edge is left to cross
        let mut seen = [vec![false; n], vec![false; n]];
        let mut ready = [vec![0usize], vec![1usize]];
        let mut waiting: [Vec<(usize, usize)>; 2] = [Vec::new(), Vec::new()];
        let mut count = [1usize, 1];
        seen[0][0] = true;
        seen[1][1] = true;
        let mut across = Vec::new();
        loop {
            // the side that has grown less goes on: a pocket closes before
            // the open field is crossed
            let side = usize::from(count[1] < count[0]);
            let step = if let Some(k) = ready[side].pop() {
                across.clear();
                if side == 0 {
                    across.extend(graph.edges[k].iter().map(|&(j, _)| j));
                } else {
                    across.extend(
                        into.of(k)
                            .iter()
                            .map(|&(j, _)| j)
                            .filter(|&j| j != usize::MAX),
                    );
                }
                for &j in &across {
                    if seen[side][j] {
                        continue;
                    }
                    if open[k.min(j) * n + k.max(j)] {
                        waiting[side].push((k, j));
                        continue;
                    }
                    if seen[1 - side][j] {
                        return true;
                    }
                    seen[side][j] = true;
                    count[side] += 1;
                    ready[side].push(j);
                }
                continue;
            } else if let Some(step) = waiting[side].pop() {
                step
            } else {
                return false;
            };
            let (k, j) = step;
            if seen[side][j] {
                continue;
            }
            let (a, b) = (k.min(j), k.max(j));
            if std::mem::replace(&mut open[a * n + b], false) && !self.sweeps_known(a, b) {
                graph.drop_edge(a, b);
                into.drop_edge(a, b);
            }
            let (from, to) = if side == 0 { (k, j) } else { (j, k) };
            if !graph.has_edge(from, to) {
                continue;
            }
            if seen[1 - side][j] {
                return true;
            }
            seen[side][j] = true;
            count[side] += 1;
            ready[side].push(j);
        }
    }

    /// by node, whether a contact node lies on its end's run: the start's
    /// reached from the start along the start's run, the goal's reaching
    /// the goal along the goal's. A pending edge (`open`, by pair) is swept
    /// as the run crosses it, and dropped when it fails; one into a node
    /// the run already holds is left pending.
    fn run_reach(&self, graph: &mut VisibilityGraph, open: &mut [bool]) -> Vec<bool> {
        let n = graph.len();
        let into = graph.edges_into();
        let mut joined = vec![false; n];
        let mut across = Vec::new();
        for end in 0..2 {
            joined[end] = true;
            let mut stack = vec![end];
            while let Some(k) = stack.pop() {
                across.clear();
                if end == 0 {
                    across.extend(graph.edges[k].iter().map(|&(j, _)| j));
                } else {
                    across.extend(into.of(k).iter().map(|&(j, _)| j));
                }
                for &j in &across {
                    if joined[j] || !matches!(self.run_of(j), Some((run, _)) if run == end) {
                        continue;
                    }
                    let (a, b) = (k.min(j), k.max(j));
                    if std::mem::replace(&mut open[a * n + b], false) && !self.sweeps_known(a, b) {
                        graph.drop_edge(a, b);
                        continue;
                    }
                    joined[j] = true;
                    stack.push(j);
                }
            }
        }
        joined
    }

    /// [`Self::admits`] without the pruning and the directions: the edge
    /// test itself, [`Self::sweeps_kept`], answered from [`Self::known`]
    /// when this build keeps its sweeps' answers and has swept the pair.
    #[inline(always)]
    fn sweeps_known(&self, i: usize, j: usize) -> bool {
        if let Some(clears) = self.known_sweep(i, j) {
            return clears;
        }
        let clears = self.sweeps_kept(i, j);
        self.mark_pair(i, j, (1 + u8::from(clears)) << 3);
        clears
    }

    /// what the sweep of the pair `i`, `j` (`i < j`) found, when this build
    /// keeps its pairs ([`Self::pairs`]) and has swept it
    fn known_sweep(&self, i: usize, j: usize) -> Option<bool> {
        match self.pair_bits(i, j)? >> 3 & 3 {
            0 => None,
            state => Some(state == 2),
        }
    }

    /// keep what this build finds of each pair ([`Self::pairs`])
    fn keep_pairs(&self) {
        let n = self.nodes.len();
        *self.pairs.borrow_mut() = pair_table(n * n);
    }

    /// hand the table of pairs this build kept ([`Self::pairs`]) to the
    /// thread's next build ([`done_with_table`])
    fn done_with_pairs(&self) {
        let pairs = self.pairs.take();
        if pairs.capacity() > 0 {
            done_with_table(pairs);
        }
    }

    /// what this build has found of the pair `i < j` ([`Self::pairs`]), when
    /// it keeps its pairs
    fn pair_bits(&self, i: usize, j: usize) -> Option<u8> {
        self.pairs.borrow().get(i * self.nodes.len() + j).copied()
    }

    /// add `bits` to what this build keeps of the pair `i < j`
    /// ([`Self::pairs`]), when it keeps its pairs
    fn mark_pair(&self, i: usize, j: usize, bits: u8) {
        if let Some(slot) = self.pairs.borrow_mut().get_mut(i * self.nodes.len() + j) {
            *slot |= bits;
        }
    }

    /// [`Self::sweeps`], an endpoint's answer for a corner node kept for
    /// the plan's later builds ([`PlanSweep::endpoint_edges`])
    fn sweeps_kept(&self, i: usize, j: usize) -> bool {
        if let Some(row) = self.end_row(i, j) {
            let state = row.borrow()[j - 2] >> 3;
            if state != 0 {
                answer_read();
                return state == 2;
            }
            let joined = self.sweeps(i, j);
            row.borrow_mut()[j - 2] |= (1 + u8::from(joined)) << 3;
            return joined;
        }
        if i < 2 && j < self.own_from {
            let known = self.plan.endpoint_edges.borrow()[i].get(j).copied();
            match known {
                Some(1) => {
                    plan_probe::count(plan_probe::SWEEPS_KEPT, 1);
                    false
                }
                Some(2) => {
                    plan_probe::count(plan_probe::SWEEPS_KEPT, 1);
                    true
                }
                _ => {
                    let joined = self.sweeps(i, j);
                    let mut memo = self.plan.endpoint_edges.borrow_mut();
                    if memo[i].len() <= j {
                        memo[i].resize(self.own_from, 0);
                    }
                    memo[i][j] = if joined { 2 } else { 1 };
                    joined
                }
            }
        } else if let Some(at) = self.shared_at(i, j) {
            let shared = self.shared.as_ref().expect("shared answers");
            let state = shared.borrow().answers[at] >> 3;
            if state != 0 {
                answer_read();
                return state == 2;
            }
            let joined = self.sweeps(i, j);
            shared.borrow_mut().answers[at] |= (1 + u8::from(joined)) << 3;
            joined
        } else if let Some(key) = self.plan_pair(i, j) {
            let state = self
                .plan
                .pair_answers
                .borrow()
                .get(&key)
                .map_or(0, |s| s >> 3);
            if state != 0 {
                answer_read();
                return state == 2;
            }
            let joined = self.sweeps(i, j);
            *self.plan.pair_answers.borrow_mut().entry(key).or_insert(0) |=
                (1 + u8::from(joined)) << 3;
            joined
        } else {
            self.sweeps(i, j)
        }
    }

    /// the key [`plan_probe::seen`] knows the pair `i`, `j` by across a
    /// plan's builds: what asks (`tag`), the nodes' roles (an endpoint, a
    /// corner, a node of the plan's own, a contact node) and places
    fn pair_key(&self, tag: u64, i: usize, j: usize) -> [u64; 5] {
        let role = |k: usize| match k {
            0 | 1 => k as u64,
            _ if k < self.own_from => 2,
            _ if self.contact_of(k).is_some() => 4,
            _ => 3,
        };
        let (a, b) = (self.nodes[i], self.nodes[j]);
        [
            tag | role(i) << 8 | role(j) << 16,
            a.x_m.to_bits(),
            a.y_m.to_bits(),
            b.x_m.to_bits(),
            b.y_m.to_bits(),
        ]
    }

    fn sweeps(&self, i: usize, j: usize) -> bool {
        // a plan nothing will read stops before each edge it sweeps
        crate::worker_pool::stop_if_cancelled();
        if plan_probe::COUNTING {
            plan_probe::count(plan_probe::SWEEPS, 1);
            if plan_probe::seen(self.pair_key(2, i, j)) {
                plan_probe::count(plan_probe::SWEEPS_SEEN, 1);
            }
        }
        let in_region = |k: usize| k >= 2 || self.ends_in[k];
        if !in_region(i) || !in_region(j) {
            return false;
        }
        // the direct chord between the ends is left as the direct plan
        // takes it
        if i < 2 && j >= 2 && !self.comes_in(i, j) {
            return false;
        }
        let (contact_i, contact_j) = (self.contact_of(i), self.contact_of(j));
        let plan = self.plan;
        // an edge within one end's run, between the end and a contact node
        // or two of them, keeps to the run. Of its two ends one touches all
        // the obstacles the other does ([`Self::directions`]): no nearer
        // those than the run's end stands, in contact with the ones both
        // touch all the way, contact with the rest ending once, and every
        // other obstacle clear.
        if let (Some((end, set_i)), Some((other, set_j))) = (self.run_of(i), self.run_of(j)) {
            if end == other && (contact_i.is_some() || contact_j.is_some()) {
                let ctx = &plan.ctx;
                // the node nearer the run's end touches everything the other
                // does ([`Self::touches_within`]): contact with an obstacle,
                // or with a piece of one, ends once along a run and never
                // begins again. Along a straight edge a held or rotating
                // outline's overlap with a convex piece is concave, so the
                // edge stays in contact with each piece both nodes touch and
                // ends contact once with each piece only the wide one does.
                let ((wide, wide_set), (narrow, narrow_set)) =
                    if self.touches_within((j, set_j), (i, set_i)) {
                        ((i, set_i), (j, set_j))
                    } else if self.touches_within((i, set_i), (j, set_j)) {
                        ((j, set_j), (i, set_i))
                    } else {
                        return false;
                    };
                let (a, b) = (self.nodes[wide], self.nodes[narrow]);
                return ctx.keeps_to_run(
                    self.nodes[end],
                    wide_set,
                    a,
                    b,
                    self.hard_obstacles,
                    plan.robot_radius_m,
                    false,
                ) && wide_set.iter().all(|&k| {
                    let shape = ctx.run_shape(k, &self.hard_obstacles[k].shape);
                    if narrow_set.contains(&k) {
                        ctx.stays_in_contact(a, b, k, shape)
                    } else {
                        ctx.contact_ends_once(a, b, k, shape)
                    }
                });
            }
        }
        // any other edge at a contact node is anchored there (its
        // exemption, [`deeper_than_its_ends`]) and may come the tolerance
        // deeper than the node: a node already the tolerance deeper than
        // its end would let it take the tolerance twice, so such a node
        // keeps to its run's edges
        let anchors = |k: usize| {
            k < 2
                || k.checked_sub(self.own_from)
                    .map_or(true, |i| self.own.anchors(i))
        };
        if !anchors(i) || !anchors(j) {
            return false;
        }
        if j >= 2 && !self.bands.is_empty() {
            let mask = |k: usize, contact: Option<&[usize]>| match k {
                0 | 1 => self.exempt_bands[k],
                _ => contact.map_or(0, index_mask),
            };
            let own = if i >= 2 { self.bands[i - 2] } else { 0 };
            if (own | self.bands[j - 2]) & !(mask(i, contact_i) | mask(j, contact_j)) != 0 {
                return false;
            }
        }
        let empty: &[usize] = &[];
        let exempt_a: &[usize] = match i {
            0 => &plan.start_escape,
            1 => &plan.end_escape,
            _ => contact_i.unwrap_or(empty),
        };
        let exempt_b: &[usize] = match j {
            1 => &plan.end_escape,
            _ => contact_j.unwrap_or(empty),
        };
        let inside_a: &[usize] = match i {
            0 => &plan.start_contained,
            1 => &plan.end_contained,
            _ => empty,
        };
        let inside_b: &[usize] = if j == 1 { &plan.end_contained } else { empty };
        match &self.outlines {
            Some(outlines) => outlines.edge_clear(
                &plan.ctx,
                (i, self.nodes[i]),
                (j, self.nodes[j]),
                self.hard_obstacles,
                exempt_a,
                exempt_b,
                inside_a,
                inside_b,
            ),
            None => edge_line_of_sight(
                self.nodes[i],
                self.nodes[j],
                self.hard_obstacles,
                &plan.ctx,
                exempt_a,
                exempt_b,
                inside_a,
                inside_b,
                !self.bands.is_empty(),
            ),
        }
    }
}

/// point mode's per-corner band masks: bit k when the corner stands closer
/// than the radius to obstacle k, by the test [`swept_circle_clear`] applies to
/// an endpoint the edge is not exempted at. An edge from such a corner is
/// refused unless its other end is exempted for every obstacle in the mask,
/// so a build skips it unswept; an edge it sweeps has both ends cleared of
/// that test. Empty in footprint mode and past 64 obstacles, which a mask
/// cannot cover.
fn band_masks(corners: &[Point2d], obstacles: &[&Obstacle], ctx: &SweepCtx) -> Vec<u64> {
    let ClearanceModel::Point { radius_m } = ctx.model else {
        return Vec::new();
    };
    if obstacles.len() > 64 {
        return Vec::new();
    }
    corners
        .iter()
        .map(|&p| {
            obstacles
                .iter()
                .enumerate()
                .filter(|(_, o)| point_shape_distance(p, &o.shape) < radius_m - CLEARANCE_EPS_M)
                .fold(0, |mask, (k, _)| mask | (1 << k))
        })
        .collect()
}

/// `indices` as a bit mask; indices of 64 and up have no bit.
fn index_mask(indices: &[usize]) -> u64 {
    indices
        .iter()
        .filter(|&&k| k < 64)
        .fold(0, |mask, &k| mask | (1 << k))
}

/// Float slack on the clearance comparisons, so a chord that is tangent to
/// the clearance ring (the two nodes either side of a face, the adjacent ring
/// nodes of a circle) is admitted rather than refused on a last-ulp miss. The
/// same slack `segment_crosses_circle` carries.
const CLEARANCE_EPS_M: f64 = 1e-9;

/// how much nearer an obstacle than its start or goal stands (m), or how
/// much deeper into it, an edge from that end may come: 1 mm, the bar the
/// depth rule is measured against. A chord leaving an endpoint parked
/// beside an obstacle's corner, turned a small angle toward the corner from
/// square to it, passes nearer the corner than the endpoint stands by half
/// that angle squared times the endpoint's distance: 2.0 micrometres on a
/// 3 m chord to a goal 1 cm off a box's corner. Held to the clearance slack
/// alone, the floor refuses such a chord and the route goes around the
/// obstacle; on the 2026 packs it refuses routes 0.017 to 0.77 mm deeper
/// than their ends, far inside an endpoint pose's own error.
const DEPTH_TOLERANCE_M: f64 = 1e-3;

// the circle broad phase operates in a bounded numeric envelope. With
// coordinates within 128 m and edges at least 1 mm long, roundoff in
// Euclidean distance calculations amounts to much less than 1e-4 m of
// separation. Shapes or edges outside this envelope use every distance
// test. Inside it the box test also settles the crossing test of a shape
// no end is listed against: segments whose boxes are apart do not cross.
const CIRCLE_CULL_COORD_M: f64 = 128.0;
const CIRCLE_CULL_MIN_EDGE_M: f64 = 1e-3;
const CIRCLE_CULL_MARGIN_M: f64 = 1e-4;

fn circle_cull_point_safe(p: Point2d) -> bool {
    p.x_m.abs() <= CIRCLE_CULL_COORD_M && p.y_m.abs() <= CIRCLE_CULL_COORD_M
}

fn circle_cull_edge_safe(a: Point2d, b: Point2d) -> bool {
    circle_cull_point_safe(a)
        && circle_cull_point_safe(b)
        && (a.x_m - b.x_m).powi(2) + (a.y_m - b.y_m).powi(2)
            >= CIRCLE_CULL_MIN_EDGE_M * CIRCLE_CULL_MIN_EDGE_M
}

/// only rectangles and circles use the circle distance broad phase.
/// polygon predicates, including malformed outlines with finite extrema,
/// retain their full distance checks without extra polygon preparation.
fn circle_cull_shape_safe(shape: &Shape) -> bool {
    match shape {
        Shape::Rectangle { min, max } => {
            circle_cull_point_safe(*min)
                && circle_cull_point_safe(*max)
                && max.x_m - min.x_m >= CIRCLE_CULL_MIN_EDGE_M
                && max.y_m - min.y_m >= CIRCLE_CULL_MIN_EDGE_M
        }
        Shape::Circle { center, radius_m } => {
            circle_cull_point_safe(*center)
                && (CIRCLE_CULL_MIN_EDGE_M..=CIRCLE_CULL_COORD_M).contains(radius_m)
        }
        Shape::Polygon { .. } => false,
    }
}

fn circle_bounds_disjoint(
    a: Point2d,
    b: Point2d,
    radius_m: f64,
    bounds: (Point2d, Point2d),
) -> bool {
    let (min, max) = bounds;
    let pad = radius_m + CIRCLE_CULL_MARGIN_M;
    a.x_m.max(b.x_m) < min.x_m - pad
        || a.x_m.min(b.x_m) > max.x_m + pad
        || a.y_m.max(b.y_m) < min.y_m - pad
        || a.y_m.min(b.y_m) > max.y_m + pad
}

#[cfg(test)]
thread_local! {
    /// how many graphs with arc nodes this thread has swept, cached or not.
    pub(crate) static ARC_GRAPHS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

#[cfg(test)]
thread_local! {
    /// how many times this thread's builds settled whether any route clears
    /// ([`EdgeRules::connects`]), and how often it answered that one does
    /// where the search for the shortest then reached no goal
    pub(crate) static CONNECTS: std::cell::Cell<(usize, usize)> = const { std::cell::Cell::new((0, 0)) };
    static CIRCLE_DISTANCE_TESTS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    /// set, this thread's builds sweep every pair at once, as a build that
    /// leaves none for a route to need
    static EAGER_SWEEPS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// cleared, this thread's retry builds judge every pair without first
    /// asking whether their ends meet ([`VisibilityGraph::reach`])
    static REACH_FIRST: std::cell::Cell<bool> = const { std::cell::Cell::new(true) };
    /// cleared, this thread's builds keep no answer for a later build
    /// ([`SharedPairs`], [`PlanSweep::pair_answers`]); and how many answers
    /// a build read from them
    pub(crate) static SHARE_ANSWERS: std::cell::Cell<bool> = const { std::cell::Cell::new(true) };
    pub(crate) static ANSWERS_READ: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// whether this thread's builds keep answers for later builds
/// ([`SHARE_ANSWERS`]); always outside tests
fn share_answers() -> bool {
    #[cfg(test)]
    return SHARE_ANSWERS.with(std::cell::Cell::get);
    #[cfg(not(test))]
    true
}

/// count an answer a build read from those kept ([`ANSWERS_READ`])
fn answer_read() {
    #[cfg(test)]
    ANSWERS_READ.with(|n| n.set(n.get() + 1));
}

/// what [`EdgeRules::pairs`] keeps of a pair: its candidate, and the ways
/// the baked corner rows join it, lower node to higher and back
const PAIR_JUDGED: u8 = 7;
const PAIR_BAKED_ON: u8 = 1 << 5;
const PAIR_BAKED_BACK: u8 = 1 << 6;

/// the largest table a thread keeps for its next build ([`pair_table`],
/// [`pair_flags`]), and how many of each it keeps
const KEPT_TABLE_BYTES: usize = 1 << 20;
const KEPT_TABLES: usize = 2;

thread_local! {
    /// the by-pair tables this thread's builds are done with, for its next
    /// builds to fill again
    static PAIR_TABLES: std::cell::RefCell<Vec<Vec<u8>>> = const { std::cell::RefCell::new(Vec::new()) };
    static PAIR_FLAGS: std::cell::RefCell<Vec<Vec<bool>>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// a table of `len` zeros, one this thread's builds were done with when one
/// is kept
fn pair_table(len: usize) -> Vec<u8> {
    let mut table = PAIR_TABLES
        .with(|kept| kept.borrow_mut().pop())
        .unwrap_or_default();
    table.clear();
    table.resize(len, 0);
    table
}

/// keep `table` for this thread's next build, while it is no larger than
/// [`KEPT_TABLE_BYTES`] and fewer than [`KEPT_TABLES`] are kept
fn done_with_table(table: Vec<u8>) {
    if table.capacity() <= KEPT_TABLE_BYTES {
        PAIR_TABLES.with(|kept| {
            let mut kept = kept.borrow_mut();
            if kept.len() < KEPT_TABLES {
                kept.push(table);
            }
        });
    }
}

/// [`pair_table`] for flags
fn pair_flags(len: usize) -> Vec<bool> {
    let mut flags = PAIR_FLAGS
        .with(|kept| kept.borrow_mut().pop())
        .unwrap_or_default();
    flags.clear();
    flags.resize(len, false);
    flags
}

/// [`done_with_table`] for flags
fn done_with_flags(flags: Vec<bool>) {
    if flags.capacity() <= KEPT_TABLE_BYTES {
        PAIR_FLAGS.with(|kept| {
            let mut kept = kept.borrow_mut();
            if kept.len() < KEPT_TABLES {
                kept.push(flags);
            }
        });
    }
}

thread_local! {
    /// the length past which this thread's build stops settling its route
    /// ([`with_settle_bound`])
    static SETTLE_BOUND: std::cell::Cell<f64> = const { std::cell::Cell::new(f64::INFINITY) };
    /// how the build under that bound ended
    static SETTLE_END: std::cell::Cell<u8> = const { std::cell::Cell::new(SETTLED_BUILT) };
}

const SETTLED_BUILT: u8 = 0;
const SETTLED_LONGER: u8 = 1;
const SETTLED_AGAIN: u8 = 2;

/// How a build under [`with_settle_bound`] ended.
pub(crate) enum Settled<T> {
    /// the graph a build with no bound makes, for every route within it
    Built(T),
    /// the graph holds a route, and every route over it is past the bound
    Longer,
    /// the bound left the route unsettled: build again without one
    Again,
}

/// Run `build`, a plan's first build, with its settling given up once it
/// knows of a route and that every route over the graph is longer than
/// `bound_m`.
pub(crate) fn with_settle_bound<T>(bound_m: f64, build: impl FnOnce() -> T) -> Settled<T> {
    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            SETTLE_BOUND.with(|bound| bound.set(f64::INFINITY));
            SETTLE_END.with(|end| end.set(SETTLED_BUILT));
        }
    }
    let reset = Reset;
    SETTLE_BOUND.with(|bound| bound.set(bound_m));
    let built = build();
    let ended = SETTLE_END.with(std::cell::Cell::get);
    drop(reset);
    match ended {
        SETTLED_LONGER => Settled::Longer,
        SETTLED_AGAIN => Settled::Again,
        _ => Settled::Built(built),
    }
}

/// the answers a planning call's builds share for pairs of corner nodes
/// ([`with_shared_pairs`]), over one obstacle set, clearance model and corner
/// list: by pair, [`EdgeRules::candidate`] in the low three bits (0 not
/// judged, 1 no edge, else 4 plus the ways as bits) and the sweep in the next
/// two (0 not swept, 1 fails, 2 clears). A corner pair's candidate reads the
/// two corners and the obstacles alone, and its sweep those and the model,
/// so every build with the same obstacles, model and corners answers alike.
struct SharedPairs {
    /// the obstacles' shapes, the authored outlines behind stand-ins and
    /// the clearance model, as bits
    key: Vec<u64>,
    corners: Vec<Point2d>,
    /// by pair `i < j` of corner indices, at `j * (j - 1) / 2 + i`
    answers: Vec<u8>,
    /// the rows of the endpoints the call's builds have had, oldest first
    ends: Vec<SharedEnd>,
}

/// One endpoint's answers for its pairs with the corners, by corner index,
/// encoded as [`SharedPairs::answers`] encodes a pair's. For an end parked
/// against nothing and inside nothing, such a pair reads the corner, the
/// obstacles, where the end stands, whether it passes the keep-in gate and
/// the field bounds it stands outside of. Neither the other end nor whether
/// this one is the start or the goal takes part.
struct SharedEnd {
    bits: [u64; 2],
    comes_in: bool,
    outside: Option<[u64; 4]>,
    answers: std::rc::Rc<std::cell::RefCell<Vec<u8>>>,
}

/// the most endpoint rows a set of shared answers keeps
const SHARED_ENDS: usize = 64;

impl SharedPairs {
    /// the row of the endpoint at `at`, made if the set holds none, as long
    /// as the set's corner list
    fn end_row(
        &mut self,
        at: Point2d,
        comes_in: bool,
        outside: Option<(Point2d, Point2d)>,
    ) -> std::rc::Rc<std::cell::RefCell<Vec<u8>>> {
        let bits = [at.x_m.to_bits(), at.y_m.to_bits()];
        let outside = outside.map(|(a, b)| [a.x_m, a.y_m, b.x_m, b.y_m].map(f64::to_bits));
        let found = self
            .ends
            .iter()
            .find(|end| end.bits == bits && end.comes_in == comes_in && end.outside == outside);
        let row = match found {
            Some(end) => std::rc::Rc::clone(&end.answers),
            None => {
                if self.ends.len() == SHARED_ENDS {
                    self.ends.remove(0);
                }
                let answers = std::rc::Rc::default();
                self.ends.push(SharedEnd {
                    bits,
                    comes_in,
                    outside,
                    answers: std::rc::Rc::clone(&answers),
                });
                answers
            }
        };
        let corners = self.corners.len();
        {
            let mut answers = row.borrow_mut();
            if answers.len() < corners {
                answers.resize(corners, 0);
            }
        }
        row
    }
}

/// the most corners a planning call shares answers for, and the most sets of
/// them it keeps: about 2 MB at most, for one call
const SHARED_CORNERS: usize = 1024;
const SHARED_SETS: usize = 4;

thread_local! {
    /// the corner pairs' answers of the planning call this thread runs, when
    /// one shares them ([`with_shared_pairs`])
    static SHARED_PAIRS: std::cell::RefCell<Option<Vec<std::rc::Rc<std::cell::RefCell<SharedPairs>>>>> =
        const { std::cell::RefCell::new(None) };
}

/// Run `work`, one planning call, with its builds sharing the answers of
/// their corner pairs ([`SharedPairs`]), all dropped when it returns. A call
/// inside another shares the outer call's.
pub(crate) fn with_shared_pairs<T>(work: impl FnOnce() -> T) -> T {
    struct Scope;
    impl Drop for Scope {
        fn drop(&mut self) {
            SHARED_PAIRS.with(|shared| shared.borrow_mut().take());
        }
    }
    if SHARED_PAIRS.with(|shared| shared.borrow().is_some()) {
        return work();
    }
    SHARED_PAIRS.with(|shared| *shared.borrow_mut() = Some(Vec::new()));
    let _scope = Scope;
    work()
}

/// the shared answers ([`SharedPairs`]) for a build over `corners`, against
/// `hard_obstacles` and the clearance context `ctx`, when this thread's
/// planning call shares them: a set made over a list that begins with these
/// corners, or whose corners these begin with, which grows to hold them
fn shared_pairs(
    hard_obstacles: &[&Obstacle],
    ctx: &SweepCtx,
    corners: &[Point2d],
) -> Option<std::rc::Rc<std::cell::RefCell<SharedPairs>>> {
    if ctx.is_point() || corners.len() > SHARED_CORNERS || !share_answers() {
        return None;
    }
    SHARED_PAIRS.with(|shared| {
        let mut shared = shared.borrow_mut();
        let sets = shared.as_mut()?;
        let mut key = Vec::new();
        crate::pathfinding::push_obstacles(&mut key, hard_obstacles.iter().copied());
        key.push(ctx.authored.len() as u64);
        for authored in &ctx.authored {
            match authored {
                None => key.push(0),
                Some(shape) => {
                    key.push(1);
                    crate::pathfinding::push_shape(&mut key, shape);
                }
            }
        }
        ctx.model_words(&mut key);
        let at = sets.iter().position(|set| {
            let set = set.borrow();
            let common = set.corners.len().min(corners.len());
            set.key == key && same_points(&set.corners[..common], &corners[..common])
        });
        let set = match at {
            Some(at) => sets.remove(at),
            None => std::rc::Rc::new(std::cell::RefCell::new(SharedPairs {
                key,
                corners: Vec::new(),
                answers: Vec::new(),
                ends: Vec::new(),
            })),
        };
        {
            let mut grown = set.borrow_mut();
            if grown.corners.len() < corners.len() {
                let had = grown.corners.len();
                grown.corners.extend_from_slice(&corners[had..]);
                let c = corners.len();
                grown.answers.resize(c * c.saturating_sub(1) / 2, 0);
            }
        }
        if sets.len() == SHARED_SETS {
            sets.remove(0);
        }
        sets.push(std::rc::Rc::clone(&set));
        Some(set)
    })
}

/// whether a build sweeps every pair at once ([`EAGER_SWEEPS`]); never
/// outside tests
fn eager_sweeps() -> bool {
    #[cfg(test)]
    return EAGER_SWEEPS.with(std::cell::Cell::get);
    #[cfg(not(test))]
    false
}

/// whether a retry build with lazy rows asks first whether its ends meet
/// ([`REACH_FIRST`]); always outside tests
fn reach_first() -> bool {
    #[cfg(test)]
    return REACH_FIRST.with(std::cell::Cell::get);
    #[cfg(not(test))]
    true
}

/// the point-mode edge test: the circle of `radius_m` about the robot center,
/// swept from `a` to `b`, clears every obstacle, with the same endpoint
/// escapes the footprint sweep grants.
///
/// the swept circle is the segment grown by `radius_m`, so it meets an
/// obstacle exactly when the raw segment crosses the shape, or the shape comes
/// within `radius_m` of the segment. The closest approach of two segments that
/// do not cross is at an endpoint of one of them, so for a polygon the second
/// clause is "some vertex within `radius_m` of the segment" once the segment's
/// own endpoints are accounted for: a corner node sits on the clearance ring
/// by construction, and a start or goal within reach of a shape is on that
/// shape's escape list and handled below. A circle is its center within
/// `obstacle_radius + radius_m`. All of this is exact, with no sampling.
///
/// an exempted obstacle (the endpoint is already within `radius_m` of it)
/// follows the footprint sweep's contact rule: the center may not cross the
/// physical shape, and contact, sampled along the edge, must form one run
/// anchored at the exempted endpoint. The edge also comes no closer to that
/// shape than the exempted endpoint stands, measured exactly the same way as
/// the clear case below. A contained escapable region (`inside_a` /
/// `inside_b`) lifts the center rule and requires only that the segment
/// leave the shape once and stay out.
#[allow(clippy::too_many_arguments)]
fn swept_circle_clear(
    a: Point2d,
    b: Point2d,
    obstacles: &[&crate::field::Obstacle],
    radius_m: f64,
    exempt_a: &[usize],
    exempt_b: &[usize],
    inside_a: &[usize],
    inside_b: &[usize],
    ends_cleared: bool,
    cull: Option<&SweepCtx>,
) -> bool {
    let mut local_contact: Vec<bool> = Vec::new();
    let mut scratch = cull.map(|ctx| ctx.scratch.borrow_mut());
    let (contact, mut last_blocker) = match scratch.as_deref_mut() {
        Some(SweepScratch {
            contact,
            last_blocker,
            ..
        }) => (contact, Some(last_blocker)),
        None => (&mut local_contact, None),
    };
    let authored: &[Option<Shape>] = cull.map_or(&[], |ctx| &ctx.authored);
    let context = cull;
    let cull = cull.filter(|ctx| !ctx.aabbs.is_empty() && circle_cull_edge_safe(a, b));
    let steps = sweep_steps(a, b);
    let mut clears = |k: usize| -> bool {
        let listed = exempt_a.contains(&k) || exempt_b.contains(&k);
        let shape = judged_shape(authored, k, listed, &obstacles[k].shape);
        let judged_authored = !std::ptr::eq(shape, &obstacles[k].shape);
        let (in_a, in_b) = (inside_a.contains(&k), inside_b.contains(&k));
        // a shape the edge's box, grown by the radius, stays apart from is
        // neither crossed ([`segments_intersect`] reads segments whose boxes
        // are apart as apart) nor within reach, which settles a shape no end
        // is listed against or inside of before any crossing test
        if !listed && !in_a && !in_b {
            if let Some(ctx) = cull {
                if circle_bounds_disjoint(a, b, radius_m, ctx.aabbs[k]) {
                    return true;
                }
            }
        }
        // only an end within reach of the shape, and so listed, can stand
        // on its boundary
        let crosses = if listed {
            segment_crosses_shape_leaving_boundary(a, b, shape)
        } else {
            segment_crosses_shape(a, b, shape)
        };
        if in_a || in_b {
            // a region the endpoint is standing inside of: contact is a given,
            // and the edge drives out of it once, the center first and then
            // the band, as the contact runs below require.
            let exits: ExitPieces = match context {
                Some(ctx) => ctx.exits_of(k, shape, judged_authored),
                None => exit_pieces(shape, None, radius_m).into(),
            };
            let escapes = (in_a && escapes_region(a, b, shape, &exits, radius_m))
                || (in_b && escapes_region(b, a, shape, &exits, radius_m));
            if !escapes {
                return false;
            }
        } else if crosses {
            return false;
        }
        // listed against a stand-in's reach, an endpoint is exempted only when
        // it is within reach of the authored outline too.
        let exempt_at = |list: &[usize], end: Point2d| {
            list.contains(&k)
                && (!judged_authored || point_shape_distance(end, shape) < radius_m + 1e-6)
        };
        let at_a = exempt_at(exempt_a, a);
        let at_b = exempt_at(exempt_b, b);
        if !at_a && !at_b {
            if let Some(ctx) = cull {
                if circle_bounds_disjoint(a, b, radius_m, ctx.aabbs[k]) {
                    return true;
                }
            }
        }
        #[cfg(test)]
        CIRCLE_DISTANCE_TESTS.with(|count| count.set(count.get() + 1));
        if !at_a && !at_b {
            // neither endpoint is parked against this shape, so the edge is
            // clear only if the shape stays the radius off the whole segment:
            // off its interior, through the shape's vertices, and off its two
            // endpoints. The endpoint test is what refuses an edge leaving a
            // corner node of one obstacle that stands inside another
            // obstacle's clearance band (two elements 0.5 m apart, a 0.9 m
            // robot); a build that cleared both endpoints (`ends_cleared`)
            // already refused those edges unswept. A node of this shape itself
            // sits exactly the radius off it and passes within the slack; a
            // circle's ring nodes sit outside the ring.
            // a build's cleared ends were cleared of the stand-in's band, not
            // measured against the authored outline, so that is measured here.
            if shape_within_reach_of_segment(shape, a, b, radius_m)
                || ((!ends_cleared || judged_authored)
                    && (point_shape_distance(a, shape) < radius_m - CLEARANCE_EPS_M
                        || point_shape_distance(b, shape) < radius_m - CLEARANCE_EPS_M))
            {
                return false;
            }
            return true;
        }
        exempt_contact_clear(
            (a, at_a, in_a),
            (b, at_b, in_b),
            shape,
            radius_m,
            steps,
            contact,
        )
    };
    // the obstacle that refused the previous edge swept with this context
    // goes first: a build's consecutive edges are often refused by the same
    // one. The answer needs every obstacle clear, so order cannot change it.
    let hint = last_blocker
        .as_deref()
        .copied()
        .flatten()
        .filter(|&k| k < obstacles.len());
    let order = hint
        .into_iter()
        .chain((0..obstacles.len()).filter(move |&k| Some(k) != hint));
    for k in order {
        if !clears(k) {
            if let Some(last) = last_blocker.as_deref_mut() {
                *last = Some(k);
            }
            return false;
        }
    }
    true
}

/// the exempted tail of [`swept_circle_clear`] for one shape: how deep the
/// edge `a` -> `b` goes against it and how contact along it is arranged,
/// when the end `a` (`at_a`) or `b` (`at_b`) is exempted at it (`in_a` /
/// `in_b`: the end stands inside it). A concave shape is read whole: the
/// distance to its true outline. Only edges from a start or goal get here,
/// and keeping it out of line keeps the common edge's closure small.
#[inline(never)]
fn exempt_contact_clear(
    (a, at_a, in_a): (Point2d, bool, bool),
    (b, at_b, in_b): (Point2d, bool, bool),
    shape: &Shape,
    radius_m: f64,
    steps: usize,
    contact: &mut Vec<bool>,
) -> bool {
    // the floor: how near the shape an exempted end stands, which the
    // run from that end may not pass. The segment's closest approach to
    // the shape is at one of its vertices (a circle's center) or at an
    // end of the segment; the exempted end stands at the floor and a
    // clear end past it. A region the end stands inside of sets none.
    let floor_a = (at_a && !in_a).then(|| point_shape_distance(a, shape));
    let floor_b = (at_b && !in_b).then(|| point_shape_distance(b, shape));
    if !in_a && !in_b {
        let floor = floor_a
            .into_iter()
            .chain(floor_b)
            .fold(f64::INFINITY, f64::min);
        if shape_within_reach_of_segment(shape, a, b, floor - DEPTH_TOLERANCE_M) {
            return false;
        }
        // with neither end inside the shape the edge does not cross it, and
        // its contact runs are the stretches within the radius of the
        // shape's sides, solved exactly: a gap narrower than a sample
        // still ends a run. A stretch no deeper into the band than the
        // depth tolerance is no run.
        let runs = contact_runs(a, b, shape, radius_m - DEPTH_TOLERANCE_M);
        let last = runs.len().saturating_sub(1);
        for (k, &(lo, hi)) in runs.iter().enumerate() {
            let lead = k == 0 && lo < 0.0;
            let trail = k == last && hi > 1.0;
            let whole = lead && trail;
            if whole && !(at_a && at_b) {
                return false;
            }
            if !((lead && at_a) || (trail && at_b)) {
                return false;
            }
        }
        // with both ends exempted, contact may form a run from each; past a
        // concave shape's notch they are two, and each is held to its own
        // end's floor, the edge split where the first run ends
        let whole = runs.len() == 1 && runs[0].0 < 0.0 && runs[0].1 > 1.0;
        if at_a && at_b && !whole {
            let split = runs
                .first()
                .filter(|run| run.0 < 0.0)
                .map_or(0.0, |run| run.1);
            let s = Point2d::new(
                a.x_m + (b.x_m - a.x_m) * split,
                a.y_m + (b.y_m - a.y_m) * split,
            );
            let deeper = |from: Point2d, to: Point2d, floor: Option<f64>| {
                floor.is_some_and(|f| {
                    shape_within_reach_of_segment(shape, from, to, f - DEPTH_TOLERANCE_M)
                })
            };
            if deeper(a, s, floor_a) || deeper(s, b, floor_b) {
                return false;
            }
        }
        return true;
    }
    // both ends are flagged, as the footprint sweep flags them: an end
    // the edge is not exempted at may close a run but not belong to it,
    // and against a concave shape the samples beside an end in contact
    // can be clear. A run in contact at every interior sample may end at
    // a clear far end; the floor bounds how deep it goes.
    contact.clear();
    contact.push(point_shape_distance(a, shape) < radius_m - CLEARANCE_EPS_M);
    for i in 1..steps {
        let t = i as f64 / steps as f64;
        let center = Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t);
        contact.push(point_shape_distance(center, shape) < radius_m - CLEARANCE_EPS_M);
    }
    contact.push(point_shape_distance(b, shape) < radius_m - CLEARANCE_EPS_M);
    if !contact_run_is_anchored(contact, at_a, at_b) {
        return false;
    }
    // an end inside the shape, a region it may leave, sets no floor along
    // its own contact run; past that run's end the other end's floor holds
    // on the whole shape, or the full radius when that end is clear of it.
    // The depth is read on the true outline, a concave one whole: its
    // pieces bound nothing a run along the outline itself would not.
    if in_a != in_b {
        let at = |i: usize| {
            let t = i as f64 / steps as f64;
            Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t)
        };
        let rest = if in_a {
            contact
                .iter()
                .position(|&c| !c)
                .map(|i| (at(i), b, floor_b))
        } else {
            contact
                .iter()
                .rposition(|&c| !c)
                .map(|i| (a, at(i), floor_a))
        };
        if let Some((from, to, floor)) = rest {
            let floor = floor.unwrap_or(radius_m).min(radius_m);
            if shape_within_reach_of_segment(shape, from, to, floor - DEPTH_TOLERANCE_M) {
                return false;
            }
        }
    }
    // with both ends exempted, contact may form a run from each; past a
    // concave shape's notch they are two, and each is held to its own
    // end's floor. A clear sample between them splits the edge; the split
    // point stands the radius off.
    if at_a && at_b {
        if let Some(split) = contact.iter().position(|&c| !c) {
            let t = split as f64 / steps as f64;
            let s = Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t);
            let deeper = |from: Point2d, to: Point2d, floor: Option<f64>| {
                floor.is_some_and(|f| {
                    shape_within_reach_of_segment(shape, from, to, f - DEPTH_TOLERANCE_M)
                })
            };
            if deeper(a, s, floor_a) || deeper(s, b, floor_b) {
                return false;
            }
        }
    }
    true
}

/// the stretches of the segment `a` -> `b`, by parameter along it (0 at
/// `a`, 1 at `b`), where it passes within `reach_m` of `shape`'s outline,
/// merged and in order: for each side of a polygon or rectangle, where it
/// crosses the capsule of `reach_m` round that side, and for a circle the
/// circle grown by `reach_m`. A stretch that runs past an end keeps its
/// parameter past 0 or 1, so a run in contact at an end reads as one. A
/// point of the segment is within reach exactly when it is inside one.
fn contact_runs(a: Point2d, b: Point2d, shape: &Shape, reach_m: f64) -> Vec<(f64, f64)> {
    let (vx, vy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let vv = vx * vx + vy * vy;
    if vv == 0.0 {
        return if point_shape_distance(a, shape) < reach_m {
            vec![(-1.0, 2.0)]
        } else {
            Vec::new()
        };
    }
    // where the segment's line passes within `radius` of point `c`
    let disk = |c: Point2d, radius: f64| {
        let (wx, wy) = (a.x_m - c.x_m, a.y_m - c.y_m);
        let half_b = vx * wx + vy * wy;
        let cc = wx * wx + wy * wy - radius * radius;
        let disc = half_b * half_b - vv * cc;
        (disc > 0.0).then(|| {
            let root = disc.sqrt();
            ((-half_b - root) / vv, (-half_b + root) / vv)
        })
    };
    let mut runs: Vec<(f64, f64)> = Vec::new();
    let mut push = |run: Option<(f64, f64)>| {
        if let Some((lo, hi)) = run {
            if lo < hi && hi > 0.0 && lo < 1.0 {
                runs.push((lo, hi));
            }
        }
    };
    let rectangle;
    let ring: &[Point2d] = match shape {
        Shape::Circle { center, radius_m } => {
            push(disk(*center, radius_m + reach_m));
            &[]
        }
        Shape::Rectangle { min, max } => {
            rectangle = [
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ];
            &rectangle
        }
        Shape::Polygon { vertices } => vertices,
    };
    let n = ring.len();
    for i in 0..n {
        let (c, d) = (ring[i], ring[(i + 1) % n]);
        let length = distance(c, d);
        let mut run: Option<(f64, f64)> = None;
        let mut join = |part: Option<(f64, f64)>| {
            if let Some((lo, hi)) = part.filter(|(lo, hi)| lo < hi) {
                run = Some(run.map_or((lo, hi), |(l, h)| (l.min(lo), h.max(hi))));
            }
        };
        join(disk(c, reach_m));
        join(disk(d, reach_m));
        if length > 0.0 {
            // the band along the side: its length one way, `reach_m` either
            // side the other, each a bound on the parameter
            let (ux, uy) = ((d.x_m - c.x_m) / length, (d.y_m - c.y_m) / length);
            let (wx, wy) = (a.x_m - c.x_m, a.y_m - c.y_m);
            let bounds = [
                (wx * ux + wy * uy, vx * ux + vy * uy, 0.0, length),
                (wx * -uy + wy * ux, vx * -uy + vy * ux, -reach_m, reach_m),
            ];
            let mut band = Some((f64::NEG_INFINITY, f64::INFINITY));
            for (at, rate, lo, hi) in bounds {
                band = band.and_then(|(from, to)| {
                    if rate == 0.0 {
                        (at > lo && at < hi).then_some((from, to))
                    } else {
                        let (t0, t1) = ((lo - at) / rate, (hi - at) / rate);
                        Some((from.max(t0.min(t1)), to.min(t0.max(t1))))
                    }
                });
            }
            join(band);
        }
        push(run);
    }
    runs.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut merged: Vec<(f64, f64)> = Vec::with_capacity(runs.len());
    for (lo, hi) in runs {
        match merged.last_mut() {
            Some(last) if lo <= last.1 => last.1 = last.1.max(hi),
            _ => merged.push((lo, hi)),
        }
    }
    merged
}

/// True when some point of `shape` lies closer than `reach_m` to the open
/// segment `a`->`b` through one of the shape's vertices (or, for a circle, its
/// center by the circle's radius more). See [`swept_circle_clear`] for why the
/// vertices suffice once crossing and the segment's own endpoints are handled.
pub(crate) fn shape_within_reach_of_segment(
    shape: &Shape,
    a: Point2d,
    b: Point2d,
    reach_m: f64,
) -> bool {
    let limit = reach_m - CLEARANCE_EPS_M;
    match shape {
        Shape::Rectangle { min, max } => [
            Point2d::new(min.x_m, min.y_m),
            Point2d::new(max.x_m, min.y_m),
            Point2d::new(max.x_m, max.y_m),
            Point2d::new(min.x_m, max.y_m),
        ]
        .iter()
        .any(|&v| distance_point_to_segment(v, a, b) < limit),
        Shape::Polygon { vertices } => vertices
            .iter()
            .any(|&v| distance_point_to_segment(v, a, b) < limit),
        Shape::Circle { center, radius_m } => {
            distance_point_to_segment(*center, a, b) < radius_m + limit
        }
    }
}

/// interior sample count for a sweep along `a`->`b`: one sample per 8 cm of
/// edge. The sampling loops run `1..steps`, so a lower clamp of 1 would leave
/// an edge of 8 cm or less with no interior sample and read a short edge
/// whose swept outline overlaps an obstacle as clear; a clamp of 2 gives every
/// edge at least its midpoint.
fn sweep_steps(a: Point2d, b: Point2d) -> usize {
    let len = distance(a, b);
    ((len / 0.08).ceil() as usize).clamp(2, 96)
}

/// validate the contact flags of one exempted obstacle across the interior
/// samples of an edge: contact may form only one contiguous run, anchored at
/// an endpoint the obstacle is exempted for. Contact re-appearing after a
/// clear sample means the edge leaves the obstacle and comes back; that is a
/// route through its clearance zone, not an escape. Contact the whole way is
/// admissible only when both endpoints sit against the obstacle (a short hop
/// alongside it); otherwise the escape does not complete.
fn contact_run_is_anchored(flags: &[bool], at_a: bool, at_b: bool) -> bool {
    let n = flags.len();
    if n == 0 {
        return true;
    }
    let lead = flags.iter().take_while(|&&c| c).count();
    let trail = flags.iter().rev().take_while(|&&c| c).count();
    if lead == n {
        return at_a && at_b;
    }
    flags.iter().enumerate().all(|(i, &c)| {
        let in_lead = i < lead && at_a;
        let in_trail = i >= n - trail && at_b;
        !c || in_lead || in_trail
    })
}

/// True when the segment from `from`, which stands inside `shape`, leaves
/// it and stays out, its center never farther from the region's way out
/// than at `from` by more than the least of `slack_m`, half that distance
/// and [`ESCAPE_RISE_M`] ([`exit_depth`]). `exits` is the way
/// out ([`exit_pieces`]): the outline where a center its reach from every
/// wall of the field can stand, so an outline along a wall, past it, or
/// nearer it than the robot fits leads nowhere. The rise lets a start
/// 0.4 m from a pocket leave by the outer edge 0.6 m away, which takes
/// 0.1 m. Held to half the start's distance and to 0.25 m, it keeps a start
/// 4 cm inside a circle within 6 cm of its outline, and one 0.6 m inside a
/// 1.45 m circle 0.6 m from its center, so a segment across the region is
/// refused. A `to`
/// inside the region (a node there) passes when the segment never draws
/// deeper. Sampled at 5 cm or finer, since a pack shape may be a concave
/// polygon. Called only for an edge touching a contained endpoint, which
/// arises only for a `.avoid(Region)` or a pack avoid zone around its own
/// start or goal.
///
/// Inside [`with_leave_once_escapes`] the segment only has to stay out once
/// it has left: the rule a plan falls back to when no route leaves the
/// region toward its way out, such as from a region spanning the field.
fn escapes_region(
    from: Point2d,
    to: Point2d,
    shape: &Shape,
    exits: &[(Point2d, Point2d)],
    slack_m: f64,
) -> bool {
    let strict = !LEAVE_ONCE.with(std::cell::Cell::get);
    let start = exit_depth(from, shape, exits);
    let rise = slack_m.min(0.5 * start).clamp(0.0, ESCAPE_RISE_M);
    let floor = start + rise + DEPTH_TOLERANCE_M;
    let steps = ((distance(from, to) / 0.05).ceil() as usize).clamp(32, 4096);
    let mut left = false;
    for i in 1..=steps {
        let t = i as f64 / steps as f64;
        let p = Point2d::new(
            from.x_m + (to.x_m - from.x_m) * t,
            from.y_m + (to.y_m - from.y_m) * t,
        );
        if point_in_shape(p, shape) {
            if left {
                return false; // out and back in: that is routing through it
            }
            if strict && exit_depth(p, shape, exits) > floor {
                return false; // farther from the way out than it started
            }
        } else {
            left = true;
        }
    }
    true
}

/// The most an escape's distance from a region's way out may rise
/// ([`escapes_region`]), in meters
const ESCAPE_RISE_M: f64 = 0.25;

thread_local! {
    /// set while a plan runs [`with_leave_once_escapes`]
    static LEAVE_ONCE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// `work` with every escape from a region a plan's end stands inside held
/// only to leave it once and stay out ([`escapes_region`]), not to head
/// for its way out
pub(crate) fn with_leave_once_escapes<T>(work: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            LEAVE_ONCE.with(|leave| leave.set(self.0));
        }
    }
    let _restore = Restore(LEAVE_ONCE.with(|leave| leave.replace(true)));
    work()
}

/// `shape`'s outline as segments, cut to `field` shrunk by `reach_m` and
/// 1 um more, so an edge drawn on a wall's line leaves nothing: the outline
/// a center inside the region can leave it by. A circle is read as a
/// 256-sided polygon, within 0.008 % of its radius.
fn exit_pieces(
    shape: &Shape,
    field: Option<(Point2d, Point2d)>,
    reach_m: f64,
) -> Vec<(Point2d, Point2d)> {
    let ring: Vec<Point2d> = match shape {
        Shape::Rectangle { min, max } => vec![
            *min,
            Point2d::new(max.x_m, min.y_m),
            *max,
            Point2d::new(min.x_m, max.y_m),
        ],
        Shape::Polygon { vertices } => vertices.clone(),
        Shape::Circle { center, radius_m } => (0..256)
            .map(|i| {
                let (s, c) = (std::f64::consts::TAU * i as f64 / 256.0).sin_cos_p();
                Point2d::new(center.x_m + radius_m * c, center.y_m + radius_m * s)
            })
            .collect(),
    };
    let n = ring.len();
    (0..n)
        .filter_map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            match field {
                None => Some((a, b)),
                Some((lo, hi)) => clip_segment(a, b, lo, hi, reach_m.max(0.0) + 1e-6),
            }
        })
        .collect()
}

/// the part of segment `a` -> `b` strictly inside the rectangle `lo`..`hi`
/// shrunk by `inset` (Liang-Barsky), `None` when nothing of it is
fn clip_segment(
    a: Point2d,
    b: Point2d,
    lo: Point2d,
    hi: Point2d,
    inset: f64,
) -> Option<(Point2d, Point2d)> {
    let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (p, q) in [
        (-dx, a.x_m - (lo.x_m + inset)),
        (dx, (hi.x_m - inset) - a.x_m),
        (-dy, a.y_m - (lo.y_m + inset)),
        (dy, (hi.y_m - inset) - a.y_m),
    ] {
        if p == 0.0 {
            if q < 0.0 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                t0 = t0.max(r);
            } else {
                t1 = t1.min(r);
            }
        }
    }
    (t0 < t1).then(|| {
        (
            Point2d::new(a.x_m + dx * t0, a.y_m + dy * t0),
            Point2d::new(a.x_m + dx * t1, a.y_m + dy * t1),
        )
    })
}

/// How far `p`, inside `shape`, stands from the region's way out: its
/// distance to the nearest of `pieces` ([`exit_pieces`]). Zero outside the
/// region, and where the region has no way out at all.
fn exit_depth(p: Point2d, shape: &Shape, pieces: &[(Point2d, Point2d)]) -> f64 {
    if pieces.is_empty() || !point_in_shape(p, shape) {
        return 0.0;
    }
    pieces
        .iter()
        .map(|&(a, b)| crate::geometry::distance_point_to_segment(p, a, b))
        .fold(f64::INFINITY, f64::min)
}

/// the footprint-mode edge test. `outline` is swept from `a` to `b`, turned
/// to face the edge when `travel_aligned` and translated as given otherwise
/// (a field-frame outline for a held heading or a rotation hull).
/// `ends_sorted` carries a build's sorted outlines at `a` and `b`
/// ([`NodeOutlines`]) when it has them.
///
/// kept out of line: with two callers ([`edge_line_of_sight`] and
/// [`NodeOutlines::edge_clear`]) inlined into both, the held square's bake
/// ran about 4% more instructions in the release harness.
#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn swept_footprint_clear(
    a: Point2d,
    b: Point2d,
    obstacles: &[&crate::field::Obstacle],
    eff: &[Point2d],
    travel_aligned: bool,
    aabbs: &[(Point2d, Point2d)],
    center_boxes: &[(Point2d, Point2d)],
    scratch: &mut SweepScratch,
    exempt_a: &[usize],
    exempt_b: &[usize],
    inside_a: &[usize],
    inside_b: &[usize],
    ends_sorted: Option<[&[SortedVertex]; 2]>,
    authored: &[Option<Shape>],
    ctx: &SweepCtx,
) -> bool {
    // hoisted per-edge: the heading (and thus the rotation) is constant along
    // the edge, so the trig runs once and only the translation varies per
    // sample. A field-frame outline gets the identity rotation, which the
    // placement expression applies exactly.
    let (c, s) = if travel_aligned {
        let dx = b.x_m - a.x_m;
        let dy = b.y_m - a.y_m;
        let len = (dx * dx + dy * dy).sqrt();
        let heading = if len > 1e-9 { dy.atan2_p(dx) } else { 0.0 };
        let (s, c) = heading.sin_cos_p();
        (c, s)
    } else {
        field_frame_rotation()
    };
    let SweepScratch {
        poly,
        active,
        exempt_union,
        exempt_ends,
        ends,
        hull_pts,
        hull,
        contacts,
        edge_hull,
        penetration,
        last_blocker,
        ..
    } = scratch;
    // the obstacle that refused the previous edge goes first: a build's
    // consecutive edges are often refused by the same one. An outline that
    // covers a vertex of it ([`Clearance::engulfs`]) lies within its center
    // box and apart from none of its sides, so the tests below would refuse
    // the edge too, there or at an obstacle before it.
    let exempted = !exempt_a.is_empty() || !exempt_b.is_empty();
    if !travel_aligned && !exempted {
        if let Some(k) = last_blocker.filter(|&k| k < obstacles.len()) {
            let shape = judged_shape(authored, k, false, &obstacles[k].shape);
            if ctx.covers(k, shape, a, b) {
                return false;
            }
        }
    }
    poly.clear();
    poly.resize(eff.len(), Point2d::new(0.0, 0.0));
    // Broad phase: an obstacle whose center box ([`center_box`]) never meets
    // the segment cannot be hit by any sample, skip it entirely.
    // Skipped-but-exempted obstacles read as all-clear, exactly what sampling
    // them would have concluded. A field-frame outline's boxes were made once
    // for the context; a travel-aligned one's turn with the edge.
    let slab = SegmentSlab::new(a, b);
    active.clear();
    if travel_aligned {
        let extents = outline_extents(eff, c, s);
        active.extend((0..obstacles.len()).filter_map(|k| {
            let (lo, hi) = center_box(aabbs[k], extents);
            slab.meets(lo, hi).then_some((k, lo, hi))
        }));
    } else {
        active.extend((0..obstacles.len()).filter_map(|k| {
            let (lo, hi) = center_boxes[k];
            slab.meets(lo, hi).then_some((k, lo, hi))
        }));
    }
    if active.is_empty() {
        // no obstacle is within the sweep's reach anywhere along the edge:
        // every sample would read all-clear, including for exempted shapes.
        return true;
    }
    // per-exempted-obstacle contact flags across the sample sequence, validated
    // as a pattern after the sweep (leading run for `exempt_a`, trailing run for
    // `exempt_b`). Tiny: exemptions exist only for start/end-adjacent edges.
    exempt_union.clear();
    exempt_union.extend(exempt_a.iter().chain(exempt_b.iter()).copied());
    exempt_union.sort_unstable();
    exempt_union.dedup();
    // every obstacle on the union is judged by its authored outline, if it has
    // one ([`judged_shape`]); the rest by the shape swept.
    let judged = |k: usize| {
        let listed = exempt_a.contains(&k) || exempt_b.contains(&k);
        judged_shape(authored, k, listed, &obstacles[k].shape)
    };
    // the outline at both ends of the edge, placed once: the exemption
    // filter, the endpoint hull and the contact flags all read it. A build
    // that hands in both ends' outlines already sorted has the hull covered,
    // so without exemptions nothing else reads them.
    let outline_len = eff.len();
    if ends_sorted.is_none() || !exempt_union.is_empty() {
        ends.clear();
        ends.extend(eff.iter().map(|&p| placed(p, a, c, s)));
        ends.extend(eff.iter().map(|&p| placed(p, b, c, s)));
        let (outline_a, outline_b) = ends.split_at(outline_len);
        // each end's contact with an obstacle kept is read here once, for
        // the contact flags too
        exempt_ends.clear();
        exempt_union.retain(|&k| {
            let shape = judged(k);
            let at_a = exempt_a
                .contains(&k)
                .then(|| polygon_intersects_shape(outline_a, shape));
            let at_b = (at_a != Some(true) && exempt_b.contains(&k))
                .then(|| polygon_intersects_shape(outline_b, shape));
            let kept = at_a == Some(true) || at_b == Some(true);
            if kept {
                exempt_ends.push((at_a, at_b));
            }
            kept
        });
    }
    // Noncontacting obstacles retain the whole swept-body certificate,
    // including the intervals beside either endpoint. A fixed outline sweeps
    // its endpoint hull along a straight edge; for a concave outline the hull
    // is conservative. Sampling alone misses slivers between placements.
    // a hexagon moving along its symmetry axis leaves wedges of depth
    // (spacing/2)*tan(30 degrees), or 2.4 cm at an 8 cm sampling stride.
    // The hull's box is the box of the placed points, of which the hull
    // keeps the extreme ones, and a field-frame outline's placements are its
    // points each moved by a center: the box of the outline's own extents
    // moved by the centers' least and greatest coordinates, the same sums
    // rounded the same way, without the hull. An obstacle standing apart
    // from the hull along one of its sides is clear without the hull, and
    // one that the outline placed somewhere on the edge covers a vertex of
    // is blocked without it ([`SweepCtx::hull_meets`]); a travel-aligned
    // outline is read apart the same way once turned to face the edge
    // ([`SweepCtx::turned_apart`]). The hull is built only for an obstacle
    // none of these settles.
    let field_bounds = (!travel_aligned).then(|| {
        let [min_x, min_y, max_x, max_y] = ctx.outline_extents;
        (
            Point2d::new(a.x_m.min(b.x_m) + min_x, a.y_m.min(b.y_m) + min_y),
            Point2d::new(a.x_m.max(b.x_m) + max_x, a.y_m.max(b.y_m) + max_y),
        )
    });
    let mut hull_bounds: Option<(Point2d, Point2d)> = None;
    for &(k, _, _) in active.iter() {
        if exempt_union.binary_search(&k).is_ok() {
            continue;
        }
        let (min, max) = aabbs[k];
        if let Some((lo, hi)) = field_bounds {
            if hi.x_m < min.x_m || lo.x_m > max.x_m || hi.y_m < min.y_m || lo.y_m > max.y_m {
                continue;
            }
            match ctx.hull_meets(k, judged(k), &[a, b]) {
                Some(true) => {
                    *last_blocker = Some(k);
                    return false;
                }
                Some(false) => continue,
                None => {}
            }
        } else if ctx.turned_apart(judged(k), a, b, c, s) {
            continue;
        }
        let (lo, hi) = match hull_bounds {
            Some(bounds) => bounds,
            None => {
                if let Some([run_a, run_b]) = ends_sorted {
                    // both ends' outlines, placed as above and each sorted by
                    // the hull's key; merged, they are the sequence the hull's
                    // own sort would leave, so the hull is the same.
                    merge_sorted_runs(run_a, run_b, hull_pts);
                    crate::field::sorted_convex_hull_into(hull_pts, hull);
                } else {
                    // the hull sorts its input in place; the placed outlines
                    // are copied first only when the exemption sweep below
                    // still needs them.
                    let hull_input: &mut Vec<Point2d> = if exempt_union.is_empty() {
                        ends
                    } else {
                        hull_pts.clear();
                        hull_pts.extend_from_slice(ends);
                        hull_pts
                    };
                    crate::field::convex_hull_into(hull_input, hull);
                }
                let (mut lo, mut hi) = (
                    Point2d::new(f64::INFINITY, f64::INFINITY),
                    Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
                );
                // the box only answers comparisons ([`lower`], [`upper`])
                for p in hull.iter() {
                    lo = Point2d::new(lower(lo.x_m, p.x_m), lower(lo.y_m, p.y_m));
                    hi = Point2d::new(upper(hi.x_m, p.x_m), upper(hi.y_m, p.y_m));
                }
                *hull_bounds.insert((lo, hi))
            }
        };
        if hi.x_m < min.x_m || lo.x_m > max.x_m || hi.y_m < min.y_m || lo.y_m > max.y_m {
            continue;
        }
        if polygon_intersects_shape(hull, judged(k)) {
            return false;
        }
    }
    if exempt_union.is_empty() {
        return true;
    }
    swept_footprint_exempt_contacts(
        &EdgeSweep {
            a,
            b,
            c,
            s,
            steps: sweep_steps(a, b),
            outline: eff,
        },
        obstacles,
        active,
        (exempt_union, exempt_ends),
        ends,
        contacts,
        poly,
        exempt_a,
        exempt_b,
        inside_a,
        inside_b,
        authored,
        (ctx, edge_hull, penetration),
    )
}

/// a placed outline vertex and its [`crate::field::hull_sort_key`].
type SortedVertex = ((i64, i64), Point2d);

/// every node's outline, placed at the node and sorted by
/// [`crate::field::hull_sort_key`], for a build whose outline is held or
/// rotating: placed in the field frame, it is the same at every edge through
/// a node, so each node's run is sorted once per build and an edge's
/// endpoint hull merges its two ends' runs ([`NodeOutlines::edge_clear`]).
struct NodeOutlines<'a> {
    /// the context's field-frame outline.
    outline: &'a [Point2d],
    /// the build's nodes
    nodes: &'a [Point2d],
    /// the outline's vertices in their sort order ([`crate::field::hull_sort_key`])
    /// placed at the origin, which a placement at a node keeps but for ties
    /// rounding makes
    order: Vec<usize>,
    /// by node, the outline placed there and sorted ([`sorted_run`]), made
    /// the first time an edge of the node is swept
    vertices: std::cell::RefCell<Vec<SortedVertex>>,
    made: std::cell::RefCell<Vec<bool>>,
}

impl<'a> NodeOutlines<'a> {
    /// `None` in point mode and for a travel-aligned outline (turned by each
    /// edge), which sweep through [`edge_line_of_sight`]; also for an outline
    /// of one vertex, whose two placements the hull returns unsorted.
    fn new(ctx: &'a SweepCtx, nodes: &'a [Point2d]) -> Option<Self> {
        let ClearanceModel::Swept {
            outline,
            travel_aligned: false,
            ..
        } = &ctx.model
        else {
            return None;
        };
        if 2 * outline.len() <= 3 {
            return None;
        }
        Some(Self::of(outline, nodes))
    }

    /// the outlines of `outline` at `nodes`, none made yet
    fn of(outline: &'a [Point2d], nodes: &'a [Point2d]) -> Self {
        let mut order: Vec<usize> = (0..outline.len()).collect();
        order.sort_by_key(|&k| crate::field::hull_sort_key(outline[k]));
        let empty = ((0, 0), Point2d::new(0.0, 0.0));
        NodeOutlines {
            outline,
            nodes,
            order,
            vertices: std::cell::RefCell::new(vec![empty; nodes.len() * outline.len()]),
            made: std::cell::RefCell::new(vec![false; nodes.len()]),
        }
    }

    /// make node `k`'s placed outline if no edge of it has been swept: the
    /// outline placed in its sort order, then sorted by insertion, which
    /// leaves the run [`sorted_run`] sorts whole, equal keys being equal
    /// points
    fn make(&self, k: usize) {
        if std::mem::replace(&mut self.made.borrow_mut()[k], true) {
            return;
        }
        let (c, s) = field_frame_rotation();
        let m = self.outline.len();
        let mut vertices = self.vertices.borrow_mut();
        let run = &mut vertices[k * m..(k + 1) * m];
        for (slot, &v) in run.iter_mut().zip(&self.order) {
            let q = placed(self.outline[v], self.nodes[k], c, s);
            *slot = (crate::field::hull_sort_key(q), q);
        }
        insertion_sort_run(run);
    }

    /// [`edge_line_of_sight`] for the build's edge from node `i` at `a` to
    /// node `j` at `b` (`ctx` is the context these outlines came from).
    #[allow(clippy::too_many_arguments)]
    fn edge_clear(
        &self,
        ctx: &SweepCtx,
        (i, a): (usize, Point2d),
        (j, b): (usize, Point2d),
        obstacles: &[&crate::field::Obstacle],
        exempt_a: &[usize],
        exempt_b: &[usize],
        inside_a: &[usize],
        inside_b: &[usize],
    ) -> bool {
        self.make(i);
        self.make(j);
        let m = self.outline.len();
        let vertices = self.vertices.borrow();
        let run = |k: usize| &vertices[k * m..(k + 1) * m];
        swept_footprint_clear(
            a,
            b,
            obstacles,
            self.outline,
            false,
            &ctx.aabbs,
            &ctx.center_boxes,
            &mut ctx.scratch.borrow_mut(),
            exempt_a,
            exempt_b,
            inside_a,
            inside_b,
            Some([run(i), run(j)]),
            &ctx.authored,
            ctx,
        )
    }
}

/// `out` = `outline` placed at `center` turned by `(c, s)`, sorted by
/// [`crate::field::hull_sort_key`].
#[cfg(test)]
fn sorted_run(outline: &[Point2d], center: Point2d, c: f64, s: f64, out: &mut Vec<SortedVertex>) {
    out.clear();
    out.extend(outline.iter().map(|&p| {
        let q = placed(p, center, c, s);
        (crate::field::hull_sort_key(q), q)
    }));
    out.sort_unstable_by_key(|&(key, _)| key);
}

/// `out` = the points of two runs sorted by [`crate::field::hull_sort_key`],
/// in that order. Equal keys are equal points, so ties go either way.
fn merge_sorted_runs(a: &[SortedVertex], b: &[SortedVertex], out: &mut Vec<Point2d>) {
    out.clear();
    let (mut i, mut j) = (0, 0);
    while i < a.len() && j < b.len() {
        if a[i].0 <= b[j].0 {
            out.push(a[i].1);
            i += 1;
        } else {
            out.push(b[j].1);
            j += 1;
        }
    }
    out.extend(a[i..].iter().map(|&(_, p)| p));
    out.extend(b[j..].iter().map(|&(_, p)| p));
}

/// one edge's placement constants: its endpoints, the outline rotation and
/// the sample count.
#[derive(Clone, Copy)]
struct EdgeSweep<'a> {
    a: Point2d,
    b: Point2d,
    c: f64,
    s: f64,
    steps: usize,
    outline: &'a [Point2d],
}

/// the exemption tail of [`swept_footprint_clear`]: an exempted obstacle is
/// judged on how contact along the edge is arranged, so the outline is
/// placed at every interior sample. Only edges touching a start or goal
/// parked against something get here, and keeping the sampling out of line
/// keeps the common edge's function small: inlined, it cost the hot path
/// about 7% in the release harness.
#[allow(clippy::too_many_arguments)]
#[inline(never)]
fn swept_footprint_exempt_contacts(
    edge: &EdgeSweep<'_>,
    obstacles: &[&crate::field::Obstacle],
    active: &[(usize, Point2d, Point2d)],
    (exempt_union, exempt_ends): (&[usize], &[EndContacts]),
    ends: &[Point2d],
    contacts: &mut Vec<(usize, Vec<bool>)>,
    poly: &mut [Point2d],
    exempt_a: &[usize],
    exempt_b: &[usize],
    inside_a: &[usize],
    inside_b: &[usize],
    authored: &[Option<Shape>],
    (ctx, edge_hull, penetration): (&SweepCtx, &mut OutlineHull, &mut PenetrationScratch),
) -> bool {
    let EdgeSweep {
        a,
        b,
        c,
        s,
        steps,
        outline: eff,
    } = *edge;
    let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let center_at = |i: usize| {
        let t = i as f64 / steps as f64;
        Point2d::new(a.x_m + dx * t, a.y_m + dy * t)
    };
    // on the union by construction, so an authored outline judges it
    let shape_of = |k: usize| judged_shape(authored, k, true, &obstacles[k].shape);
    // the samples below stand up to 8 cm apart (farther on an edge past
    // 7.68 m) and can step over a thin shape, so the center crossing a
    // solid exempted obstacle between two of them would go unseen. As in
    // point mode, the center path must not cross it; only a region the
    // endpoint stands inside is left to the contact pattern.
    if exempt_union.iter().any(|&k| {
        !inside_a.contains(&k)
            && !inside_b.contains(&k)
            && segment_crosses_shape_leaving_boundary(a, b, shape_of(k))
    }) {
        return false;
    }
    // a region an end stands inside of is left toward its way out, as in
    // point mode; its outline's contact is held to one run below
    let reach = ctx.reach_m();
    let escapes = |from: Point2d, to: Point2d, k: usize| {
        let shape = &obstacles[k].shape;
        escapes_region(from, to, shape, &ctx.exits_of(k, shape, false), reach)
    };
    if inside_a.iter().any(|&k| !escapes(a, b, k)) || inside_b.iter().any(|&k| !escapes(b, a, k)) {
        return false;
    }
    // the radius-based exemption list is a broad phase. Contact must begin
    // at the actual endpoint outline, not at the first interior sample, and
    // an end the edge is not exempted at is flagged by its own outline too,
    // so a run may end there but not include it; against a concave shape or
    // outline the samples beside that end can be clear. The flag lists keep
    // their allocations from one edge to the next.
    // each end's contact, where the exemption filter has not read it
    let (outline_a, outline_b) = ends.split_at(eff.len());
    contacts.truncate(exempt_union.len());
    for (slot, (&k, &(at_start, _))) in exempt_union.iter().zip(exempt_ends).enumerate() {
        let at_start = at_start.unwrap_or_else(|| polygon_intersects_shape(outline_a, shape_of(k)));
        match contacts.get_mut(slot) {
            Some((idx, flags)) => {
                *idx = k;
                flags.clear();
                flags.push(at_start);
            }
            None => {
                let mut flags = Vec::with_capacity(steps + 1);
                flags.push(at_start);
                contacts.push((k, flags));
            }
        }
    }
    // no deeper than the endpoint: the outline as this edge turns it, taken
    // by its hull, reaches no further into an obstacle an end overlaps than
    // the deeper such end does. An obstacle that is not convex is measured
    // piece by piece ([`SweepCtx::convex_pieces_of`]), each piece held to
    // the ends that overlap it, as pieces authored side by side would be.
    // The bound reads only the ends' contact and is exact, so it is settled
    // before the samples, which cost more against a traced outline of many
    // sides.
    let at_end: Vec<bool> = contacts
        .iter()
        .zip(exempt_ends)
        .map(|((k, _), &(_, at_end))| {
            at_end.unwrap_or_else(|| polygon_intersects_shape(outline_b, shape_of(*k)))
        })
        .collect();
    let mut turned = false;
    let mut overlap = ctx.overlap.borrow_mut();
    for ((k, flags), &end_contact) in contacts.iter().zip(&at_end) {
        let shape = shape_of(*k);
        let ends = [
            (a, exempt_a.contains(k) && flags[0], inside_a.contains(k)),
            (b, exempt_b.contains(k) && end_contact, inside_b.contains(k)),
        ];
        let pieces = ctx.convex_pieces_of(*k, shape);
        let slacks = ctx.merge_slacks(*k, shape);
        let slack = |i: usize| slacks.get(i).copied().unwrap_or(0.0);
        // an outline that does not turn meets the shape swept the same way
        // at every edge, so its planes are made once per obstacle; those of
        // the authored outline behind a stand-in are kept apart, and taken
        // only where every piece's planes would be read
        // ([`Penetration::new`]: from an outline with an area)
        let authored = matches!(shape, Shape::Polygon { .. })
            && ctx.is_authored(*k, shape)
            && ctx
                .field_frame_hull()
                .is_some_and(|hull| hull.ring.len() >= 3);
        let mut authored_overlap = authored.then(|| ctx.authored_overlap.borrow_mut());
        let overlap = match authored_overlap.as_deref_mut() {
            Some(authored_overlap) => authored_overlap,
            None => &mut *overlap,
        };
        if let (Some(hull), Shape::Rectangle { .. } | Shape::Polygon { .. }, true) = (
            ctx.field_frame_hull(),
            shape,
            authored || std::ptr::eq(shape, &obstacles[*k].shape),
        ) {
            if overlap.len() <= *k {
                overlap.resize(obstacles.len(), None);
            }
            if overlap[*k]
                .as_ref()
                .map_or(true, |(source, _)| source != shape)
            {
                let planes = pieces
                    .iter()
                    .map(|piece| {
                        let mut planes = Vec::new();
                        overlap_planes(hull, piece, &mut penetration.shape, &mut planes);
                        planes
                    })
                    .collect();
                overlap[*k] = Some((shape.clone(), planes));
            }
            let Some((_, pieces_planes)) = &overlap[*k] else {
                continue;
            };
            for (i, planes) in pieces_planes.iter().enumerate() {
                if planes.is_empty() {
                    continue;
                }
                if deeper_than_its_ends(&Penetration::Planes(planes), a, b, &ends, slack(i)) {
                    return false;
                }
            }
            continue;
        }
        let hull: &OutlineHull = match ctx.field_frame_hull() {
            Some(hull) => hull,
            None => {
                if !turned {
                    let points = &mut penetration.shape.points;
                    points.clear();
                    points.extend(eff.iter().map(|&p| placed(p, Point2d::new(0.0, 0.0), c, s)));
                    edge_hull.set(points);
                    turned = true;
                }
                edge_hull
            }
        };
        for (i, piece) in pieces.iter().enumerate() {
            let Some(depth) = Penetration::new(hull, piece, penetration) else {
                continue;
            };
            if deeper_than_its_ends(&depth, a, b, &ends, slack(i)) {
                return false;
            }
        }
    }
    drop(overlap);
    for i in 1..steps {
        let center = center_at(i);
        let mut poly_built = false;
        for &(k, lo, hi) in active.iter() {
            if exempt_union.binary_search(&k).is_err() {
                continue;
            }
            let shape = shape_of(k);
            // sample-level cull: a hit requires a shape point within `reach`
            // of the center, i.e. the center inside the reach-grown AABB. The
            // polygon is only materialized once a sample survives the cull.
            let in_box = center.x_m >= lo.x_m
                && center.x_m <= hi.x_m
                && center.y_m >= lo.y_m
                && center.y_m <= hi.y_m;
            if in_box && !poly_built {
                place_outline(eff, center, c, s, poly);
                poly_built = true;
            }
            let hit = in_box && polygon_intersects_shape(poly, shape);
            // an escape slides off the shape; the center crossing into the
            // physical interior is a route through it, and is refused. The
            // exception is a shape the endpoint STARTS inside that the caller
            // marked escapable (a policy keep-out rather than a solid), where
            // the center is inside it from the first sample. The
            // contact-pattern check below holds that to an exit rather than a
            // shortcut through.
            if hit
                && point_strictly_inside(center, shape)
                && !inside_a.contains(&k)
                && !inside_b.contains(&k)
            {
                return false;
            }
            if let Some(entry) = contacts.iter_mut().find(|(idx, _)| *idx == k) {
                entry.1.push(hit);
            }
        }
    }
    for ((_, flags), end_contact) in contacts.iter_mut().zip(at_end) {
        flags.push(end_contact);
    }
    if !contacts.iter().all(|(k, flags)| {
        contact_run_is_anchored(flags, exempt_a.contains(k), exempt_b.contains(k))
    }) {
        return false;
    }
    true
}

/// A footprint against one obstacle over a stretch of driven poses, measured
/// piece by piece as a graph edge's contact run is measured ([`Penetration`]):
/// the outline at one heading, or the hull covering it over a turn between
/// two headings.
pub(crate) struct PoseDepth {
    hull: OutlineHull,
    /// by piece, how its depth is read: what [`Penetration::new`] makes of
    /// the hull and the piece, made once
    pieces: Vec<PieceDepth>,
}

/// One piece's [`Penetration`], owned: none for a hull or piece with no
/// area, a circle, or the sides of the centers at which the hull overlaps a
/// polygon.
enum PieceDepth {
    Apart,
    Circle { center: Point2d, radius_m: f64 },
    Planes(Vec<(f64, f64, f64)>),
}

impl PoseDepth {
    /// the robot-frame outline `eff` turned from `from_rad` to `to_rad` by
    /// the shortest way ([`rotation_hull`]), against `shape`
    pub(crate) fn turning(eff: &[Point2d], from_rad: f64, to_rad: f64, shape: &Shape) -> Self {
        let mut points = rotation_hull(eff, from_rad, &[to_rad]);
        let mut hull = OutlineHull::default();
        hull.set(&mut points);
        let shapes = match convex_piece_shapes(shape) {
            Some((pieces, _)) => pieces,
            None => vec![shape.clone()],
        };
        let pieces = shapes
            .iter()
            .map(|piece| {
                if hull.ring.len() < 3 {
                    return PieceDepth::Apart;
                }
                if let Shape::Circle { center, radius_m } = piece {
                    return PieceDepth::Circle {
                        center: *center,
                        radius_m: *radius_m,
                    };
                }
                let mut buffers = ShapeHull::default();
                let mut planes = Vec::new();
                overlap_planes(&hull, piece, &mut buffers, &mut planes);
                if planes.is_empty() {
                    PieceDepth::Apart
                } else {
                    PieceDepth::Planes(planes)
                }
            })
            .collect();
        PoseDepth { hull, pieces }
    }

    /// the piece's [`Penetration`], as [`Penetration::new`] makes it
    fn penetration<'a>(&'a self, piece: &'a PieceDepth) -> Option<Penetration<'a>> {
        match piece {
            PieceDepth::Apart => None,
            PieceDepth::Circle { center, radius_m } => Some(Penetration::Circle {
                center: *center,
                radius_m: *radius_m,
                outline: &self.hull.ring,
                sides: &self.hull.sides,
            }),
            PieceDepth::Planes(planes) => Some(Penetration::Planes(planes)),
        }
    }

    /// by piece, how deep the outline stands with its center at `c`, and
    /// zero for a piece it stands clear of
    pub(crate) fn depths(&self, c: Point2d) -> Vec<f64> {
        self.pieces
            .iter()
            .map(|piece| {
                self.penetration(piece)
                    .map_or(0.0, |depth| depth.depth(c).max(0.0))
            })
            .collect()
    }

    /// whether the center carried from `a` to `b` takes the outline deeper
    /// into some piece than that piece's floor in `floors` ([`Self::depths`]
    /// of the same obstacle), beyond [`DEPTH_TOLERANCE_M`]
    pub(crate) fn exceeds(&self, a: Point2d, b: Point2d, floors: &[f64]) -> bool {
        self.pieces.iter().zip(floors).any(|(piece, &floor)| {
            self.penetration(piece)
                .is_some_and(|depth| depth.exceeds(a, b, floor))
        })
    }
}

/// The hulls of one outline turning over heading pairs, each the one
/// [`rotation_hull`] makes for the pair to the bit, with what does not
/// depend on the pair made once: the outline's circumradius and widest
/// sample step, the sines and cosines of headings already read (a function
/// of the heading's bits alone), and the buffers. The last few hulls made
/// are kept by the bits of their headings, so the checks of one trajectory
/// that read a pair again share its hull.
pub(crate) struct TurnHulls {
    outline: Vec<Point2d>,
    /// the widest turn one sample step of a hull may cover, as
    /// [`rotation_hull`] computes it; none for an outline with no reach
    max_step: Option<f64>,
    /// sines and cosines by the bits of their angle, direct-mapped; a slot
    /// holding no angle holds [`TURN_TRIG_EMPTY`], which is never read back
    trig: Vec<(u64, f64, f64)>,
    headings: Vec<f64>,
    points: Vec<Point2d>,
    /// the hulls kept, and the count of reads, which dates each hull's last
    kept: Vec<TurnHull>,
    reads: u64,
}

/// One heading pair's turning hull ([`TurnHulls::hull`]).
#[derive(Default)]
pub(crate) struct TurnHull {
    /// the bits of the headings turned between
    key: (u64, u64),
    /// when it was last read ([`TurnHulls::reads`])
    read: u64,
    /// the points [`rotation_hull`] returns, in its order
    points: Vec<Point2d>,
    /// those points' [`OutlineHull`], as [`PoseDepth::turning`] makes it,
    /// once `outlined`
    ring: Vec<Point2d>,
    sides: Vec<(f64, f64, f64)>,
    outlined: bool,
}

/// How far past a rectangle's side (m) an outline's placements stand for
/// [`SweepCtx::placed_apart_from_rect`] to read them apart from it: far
/// above the 1 nm touch slack of the edge tests and the rounding of a ray's
/// crossing within a field's coordinates.
const RECT_APART_M: f64 = 1e-6;

/// How many slots [`TurnHulls`] keeps sines and cosines in; a power of two.
const TURN_TRIG_SLOTS: usize = 64;

/// The bits a [`TurnHulls`] trigonometry slot holding no angle holds.
const TURN_TRIG_EMPTY: u64 = u64::MAX;

impl TurnHulls {
    /// how many hulls are kept
    const KEPT: usize = 16;

    pub(crate) fn new(outline: &[Point2d]) -> Self {
        let circumradius = outline
            .iter()
            .map(|p| (p.x_m * p.x_m + p.y_m * p.y_m).sqrt())
            .fold(0.0, f64::max);
        let max_step = (circumradius > 0.0)
            .then(|| 2.0 * (circumradius / (circumradius + ROTATION_HULL_EXCESS_M)).acos_p());
        TurnHulls {
            outline: outline.to_vec(),
            max_step,
            trig: vec![(TURN_TRIG_EMPTY, 0.0, 0.0); TURN_TRIG_SLOTS],
            headings: Vec::new(),
            points: Vec::new(),
            kept: Vec::new(),
            reads: 0,
        }
    }

    /// `angle.sin_cos_p()`, read from the slot its bits map to when the
    /// slot holds those bits
    fn sin_cos(&mut self, angle: f64) -> (f64, f64) {
        let bits = angle.to_bits();
        let slot = (bits ^ (bits >> 29) ^ (bits >> 43)) as usize & (TURN_TRIG_SLOTS - 1);
        let (held, s, c) = self.trig[slot];
        if held == bits && bits != TURN_TRIG_EMPTY {
            return (s, c);
        }
        let (s, c) = angle.sin_cos_p();
        self.trig[slot] = (bits, s, c);
        (s, c)
    }

    /// the outline turning from `from_rad` to `to_rad` by the shortest way:
    /// `rotation_hull(outline, from_rad, &[to_rad])`
    pub(crate) fn hull(&mut self, from_rad: f64, to_rad: f64) -> &TurnHull {
        self.reads += 1;
        let key = (from_rad.to_bits(), to_rad.to_bits());
        let at = match self.kept.iter().position(|hull| hull.key == key) {
            Some(at) => at,
            None => {
                let at = if self.kept.len() < Self::KEPT {
                    self.kept.push(TurnHull::default());
                    self.kept.len() - 1
                } else {
                    (0..self.kept.len())
                        .min_by_key(|&i| self.kept[i].read)
                        .unwrap_or(0)
                };
                let mut hull = std::mem::take(&mut self.kept[at]);
                self.make(from_rad, to_rad, &mut hull.points);
                hull.key = key;
                hull.outlined = false;
                self.kept[at] = hull;
                at
            }
        };
        let hull = &mut self.kept[at];
        hull.read = self.reads;
        hull
    }

    /// [`Self::hull`] with its [`OutlineHull`] made
    fn outlined(&mut self, from_rad: f64, to_rad: f64) -> &TurnHull {
        self.hull(from_rad, to_rad);
        let key = (from_rad.to_bits(), to_rad.to_bits());
        let at = self
            .kept
            .iter()
            .position(|hull| hull.key == key)
            .unwrap_or(0);
        let hull = &mut self.kept[at];
        if !hull.outlined {
            self.points.clear();
            self.points.extend_from_slice(&hull.points);
            crate::field::convex_hull_into(&mut self.points, &mut hull.ring);
            orient_ccw(&mut hull.ring);
            ring_sides_into(&hull.ring, &mut hull.sides);
            hull.outlined = true;
        }
        &self.kept[at]
    }

    /// [`rotation_hull`] for one target, step for step, into `out`
    fn make(&mut self, start_rad: f64, target_rad: f64, out: &mut Vec<Point2d>) {
        if self.max_step.is_none() {
            out.clear();
            out.extend_from_slice(&self.outline);
            return;
        }
        self.sample(start_rad, target_rad);
        let mut points = std::mem::take(&mut self.points);
        crate::field::convex_hull_into(&mut points, out);
        self.points = points;
    }

    /// into `self.points`, the points [`rotation_hull`] takes the hull of
    /// for one target: every vertex of the outline, scaled, at each sampled
    /// heading. The hull's vertices are some of these points, to the bit.
    fn sample(&mut self, start_rad: f64, target_rad: f64) {
        use crate::field::wrap_pi;
        let Some(max_step) = self.max_step else {
            self.points.clear();
            self.points.extend_from_slice(&self.outline);
            return;
        };
        let mut headings = std::mem::take(&mut self.headings);
        headings.clear();
        headings.push(start_rad);
        let mut widest_step: f64 = 0.0;
        let delta = wrap_pi(target_rad - start_rad);
        if delta.abs() > 1e-12 {
            let pieces = (delta.abs() / max_step).ceil().max(1.0);
            widest_step = widest_step.max(delta.abs() / pieces);
            for j in 1..=(pieces as usize) {
                headings.push(start_rad + delta * (j as f64) / pieces);
            }
        }
        let scale = 1.0 / (widest_step / 2.0).cos_p();
        let mut points = std::mem::take(&mut self.points);
        points.clear();
        for &h in &headings {
            let (s, c) = self.sin_cos(h);
            let (c, s) = (c * scale, s * scale);
            for p in &self.outline {
                points.push(Point2d::new(p.x_m * c - p.y_m * s, p.x_m * s + p.y_m * c));
            }
        }
        self.headings = headings;
        self.points = points;
    }

    /// Whether the outline turning from `from_rad` to `to_rad`, carried from
    /// `a` to `b`, is shown to press no deeper into any piece of `obstacle`
    /// than `floors` allow by one side of each piece alone, as
    /// [`TurnDepth::exceeds`] reads it. A side's plane among a piece's
    /// planes ([`TurnDepth::set`]) reaches as far as the hull's vertices do
    /// along the side's normal; the points sampled for the hull include
    /// every vertex, to the bit, so they reach at least as far, and a plane
    /// that leaves no part of the chord deeper from them leaves none from
    /// the hull's. One such plane settles its piece in
    /// [`Penetration::exceeds`], whatever the other planes read. False when
    /// some piece is not settled so, or is a circle.
    pub(crate) fn sides_hold(
        &mut self,
        (from_rad, to_rad): (f64, f64),
        a: Point2d,
        b: Point2d,
        obstacle: &ObstaclePieces,
        floors: &[f64],
    ) -> bool {
        self.sample(from_rad, to_rad);
        let points = &self.points;
        obstacle.pieces.iter().zip(floors).all(|(piece, &floor)| {
            let PreparedPiece::Polygon { ring, sides, reach } = piece else {
                return false;
            };
            if ring.is_empty() {
                return true;
            }
            let limit = floor + DEPTH_TOLERANCE_M;
            let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
            sides.iter().zip(reach).any(|(&(nx, ny, _), &own)| {
                let h = own + support_along(points, (-nx, -ny));
                let rate = nx * dx + ny * dy;
                let room = h - (nx * a.x_m + ny * a.y_m) - limit;
                if rate == 0.0 {
                    room <= 0.0
                } else if rate > 0.0 {
                    // the side alone leaves the chord's span `0 < t < hi`
                    // empty, as [`Penetration::exceeds`] reads it (a NaN
                    // ratio leaves `hi` at 1)
                    1.0f64.min(room / rate) <= 0.0
                } else {
                    0.0f64.max(room / rate) >= 1.0
                }
            })
        })
    }

    /// the sweep context [`SweepCtx::new`] makes for this outline turning
    /// over `hull`'s headings ([`SweepHeading::Rotating`] with one target),
    /// against no obstacles
    pub(crate) fn sweep(hull: &TurnHull, robot_radius_m: f64) -> SweepCtx {
        let outline = hull.points.clone();
        let bounds = outline.iter().fold(
            (
                Point2d::new(f64::INFINITY, f64::INFINITY),
                Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
            ),
            |(min, max), point| {
                (
                    Point2d::new(min.x_m.min(point.x_m), min.y_m.min(point.y_m)),
                    Point2d::new(max.x_m.max(point.x_m), max.y_m.max(point.y_m)),
                )
            },
        );
        let outline = shed_skin(outline);
        let circumradius_m = outline
            .iter()
            .map(|p| (p.x_m * p.x_m + p.y_m * p.y_m).sqrt())
            .fold(0.0, f64::max);
        let model = ClearanceModel::Swept {
            outline,
            bounds,
            travel_aligned: false,
            circumradius_m,
        };
        SweepCtx::with_model(model, robot_radius_m, false, &[])
    }
}

/// One obstacle as [`PoseDepth::turning`] measures it, made once for every
/// hull measured against it: its convex pieces, and of each rectangle or
/// polygon piece its counter-clockwise hull, that hull's sides and its
/// reach along each side's normal.
pub(crate) struct ObstaclePieces {
    pieces: Vec<PreparedPiece>,
}

enum PreparedPiece {
    Circle {
        center: Point2d,
        radius_m: f64,
    },
    Polygon {
        ring: Vec<Point2d>,
        sides: Vec<(f64, f64, f64)>,
        /// by side, the ring's support along its normal
        reach: Vec<f64>,
    },
}

/// the greatest reach of `points` along `(nx, ny)`, as [`overlap_planes`]
/// reads it
fn support_along(points: &[Point2d], (nx, ny): (f64, f64)) -> f64 {
    points
        .iter()
        .map(|p| nx * p.x_m + ny * p.y_m)
        .fold(f64::NEG_INFINITY, f64::max)
}

impl ObstaclePieces {
    pub(crate) fn new(shape: &Shape) -> Self {
        let shapes = match convex_piece_shapes(shape) {
            Some((pieces, _)) => pieces,
            None => vec![shape.clone()],
        };
        let pieces = shapes
            .iter()
            .map(|piece| match piece {
                Shape::Circle { center, radius_m } => PreparedPiece::Circle {
                    center: *center,
                    radius_m: *radius_m,
                },
                _ => {
                    let mut points = Vec::new();
                    let mut ring = Vec::new();
                    let mut sides = Vec::new();
                    ccw_hull_into(piece, &mut points, &mut ring);
                    if !ring.is_empty() {
                        ring_sides_into(&ring, &mut sides);
                    }
                    let reach = sides
                        .iter()
                        .map(|&(nx, ny, _)| support_along(&ring, (nx, ny)))
                        .collect();
                    PreparedPiece::Polygon { ring, sides, reach }
                }
            })
            .collect();
        ObstaclePieces { pieces }
    }
}

/// [`PoseDepth`] over a [`TurnHull`] and [`ObstaclePieces`]: the same
/// hull, pieces and planes to the bit, in buffers reused each time it is
/// made again.
#[derive(Default)]
pub(crate) struct TurnDepth {
    /// the hull's [`OutlineHull`], counter-clockwise and robot-relative
    ring: Vec<Point2d>,
    sides: Vec<(f64, f64, f64)>,
    pieces: Vec<TurnPiece>,
    /// by piece, the planes of a [`TurnPiece::Planes`]
    planes: Vec<Vec<(f64, f64, f64)>>,
}

/// One piece of a [`TurnDepth`], as [`PieceDepth`] holds it.
enum TurnPiece {
    Apart,
    Circle { center: Point2d, radius_m: f64 },
    Planes,
}

impl TurnDepth {
    /// this depth made for the outline turning from `from_rad` to `to_rad`
    /// against `obstacle`, as
    /// `PoseDepth::turning(outline, from_rad, to_rad, shape)` makes it
    pub(crate) fn set(
        &mut self,
        hulls: &mut TurnHulls,
        (from_rad, to_rad): (f64, f64),
        obstacle: &ObstaclePieces,
    ) {
        let hull = hulls.outlined(from_rad, to_rad);
        self.ring.clear();
        self.ring.extend_from_slice(&hull.ring);
        self.sides.clear();
        self.sides.extend_from_slice(&hull.sides);
        self.pieces.clear();
        if self.planes.len() < obstacle.pieces.len() {
            self.planes.resize_with(obstacle.pieces.len(), Vec::new);
        }
        for (piece, planes) in obstacle.pieces.iter().zip(&mut self.planes) {
            if self.ring.len() < 3 {
                self.pieces.push(TurnPiece::Apart);
                continue;
            }
            let (ring, sides, reach) = match piece {
                PreparedPiece::Circle { center, radius_m } => {
                    self.pieces.push(TurnPiece::Circle {
                        center: *center,
                        radius_m: *radius_m,
                    });
                    continue;
                }
                PreparedPiece::Polygon { ring, sides, reach } => (ring, sides, reach),
            };
            planes.clear();
            if !ring.is_empty() {
                for (&(nx, ny, _), &own) in sides.iter().zip(reach) {
                    planes.push((nx, ny, own + support_along(&self.ring, (-nx, -ny))));
                }
                for &(nx, ny, _) in &self.sides {
                    let n = (-nx, -ny);
                    planes.push((
                        n.0,
                        n.1,
                        support_along(ring, n) + support_along(&self.ring, (-n.0, -n.1)),
                    ));
                }
            }
            self.pieces.push(if planes.is_empty() {
                TurnPiece::Apart
            } else {
                TurnPiece::Planes
            });
        }
    }

    fn penetration(&self, k: usize) -> Option<Penetration<'_>> {
        match self.pieces[k] {
            TurnPiece::Apart => None,
            TurnPiece::Circle { center, radius_m } => Some(Penetration::Circle {
                center,
                radius_m,
                outline: &self.ring,
                sides: &self.sides,
            }),
            TurnPiece::Planes => Some(Penetration::Planes(&self.planes[k])),
        }
    }

    /// [`PoseDepth::depths`]
    pub(crate) fn depths(&self, c: Point2d) -> Vec<f64> {
        (0..self.pieces.len())
            .map(|k| {
                self.penetration(k)
                    .map_or(0.0, |depth| depth.depth(c).max(0.0))
            })
            .collect()
    }

    /// [`PoseDepth::exceeds`]
    pub(crate) fn exceeds(&self, a: Point2d, b: Point2d, floors: &[f64]) -> bool {
        (0..self.pieces.len()).zip(floors).any(|(k, &floor)| {
            self.penetration(k)
                .is_some_and(|depth| depth.exceeds(a, b, floor))
        })
    }
}

/// whether the center carried from `a` to `b` takes the outline deeper
/// into one convex piece of an obstacle than its ends allow. `ends` holds
/// each end's center, whether it overlaps the obstacle at an end the edge is
/// exempted at, and whether it stands inside it. The floor is the deepest
/// overlapping end's depth into this piece, and the surface itself where no
/// end reaches into it, less `slack` ([`SweepCtx::merge_slacks`]); a piece
/// that an end standing inside the obstacle reaches into is left to the
/// contact pattern and to [`escapes_region`].
fn deeper_than_its_ends(
    depth: &Penetration,
    a: Point2d,
    b: Point2d,
    ends: &[(Point2d, bool, bool); 2],
    slack: f64,
) -> bool {
    let mut floor = 0.0f64;
    for &(end, overlaps, inside) in ends {
        let at_end = depth.depth(end);
        if inside && at_end > 0.0 {
            return false;
        }
        if overlaps {
            floor = floor.max(at_end);
        }
    }
    depth.exceeds(a, b, floor - slack)
}

/// how far a convex outline, carried by its center, reaches into one
/// obstacle: the shortest move that parts the two, and zero or less once
/// they are apart. It is exact for a convex outline and a convex obstacle;
/// an obstacle that is not convex is measured by its convex pieces, one
/// `Penetration` each.
enum Penetration<'a> {
    /// a rectangle or polygon: the centers at which the outline overlaps it
    /// form a convex polygon (their Minkowski difference), given by its
    /// sides `nx * x + ny * y <= h` with unit normals, those of both
    /// outlines. The depth of a center is its distance to the nearest side.
    Planes(&'a [(f64, f64, f64)]),
    /// a circle, against the outline's own sides (`sides` of `outline`,
    /// robot-relative): the depth is the radius less the signed distance
    /// from the circle's center to the placed outline.
    Circle {
        center: Point2d,
        radius_m: f64,
        outline: &'a [Point2d],
        sides: &'a [(f64, f64, f64)],
    },
}

/// `outline`'s [`OutlineHull`], a function of its bits alone, which each
/// thread keeps for the last few outlines it hulled: the sweep contexts a
/// leg builds at one heading share one outline ([`swept_model`])
fn kept_outline_hull(outline: &[Point2d]) -> OutlineHull {
    const KEPT: usize = 4;
    thread_local! {
        static HULLS: std::cell::RefCell<Vec<(Vec<u64>, OutlineHull)>> =
            const { std::cell::RefCell::new(Vec::new()) };
    }
    let key: Vec<u64> = outline
        .iter()
        .flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
        .collect();
    if let Some(hull) = HULLS.with(|hulls| {
        let mut hulls = hulls.borrow_mut();
        let at = hulls.iter().position(|(kept, _)| kept == &key)?;
        let entry = hulls.remove(at);
        let hull = entry.1.clone();
        hulls.insert(0, entry);
        Some(hull)
    }) {
        return hull;
    }
    let mut hull = OutlineHull::default();
    hull.set(&mut outline.to_vec());
    HULLS.with(|hulls| {
        let mut hulls = hulls.borrow_mut();
        hulls.truncate(KEPT - 1);
        hulls.insert(0, (key, hull.clone()));
    });
    hull
}

/// an outline's convex hull, counter-clockwise and robot-relative, with its
/// sides ([`ring_sides_into`]).
#[derive(Default, Clone)]
struct OutlineHull {
    ring: Vec<Point2d>,
    sides: Vec<(f64, f64, f64)>,
}

impl OutlineHull {
    /// the hull of `points` (sorted in place), replacing this one.
    fn set(&mut self, points: &mut Vec<Point2d>) {
        crate::field::convex_hull_into(points, &mut self.ring);
        orient_ccw(&mut self.ring);
        ring_sides_into(&self.ring, &mut self.sides);
    }
}

/// the buffers a [`Penetration`] is built in, kept from one edge to the next
#[derive(Default)]
struct PenetrationScratch {
    shape: ShapeHull,
    planes: Vec<(f64, f64, f64)>,
}

/// working buffers for an obstacle's convex hull and its sides
#[derive(Default)]
struct ShapeHull {
    points: Vec<Point2d>,
    ring: Vec<Point2d>,
    sides: Vec<(f64, f64, f64)>,
}

/// the sides of a convex counter-clockwise ring, each a unit outward normal
/// and offset: `nx * x + ny * y <= h` inside.
fn ring_sides(ring: &[Point2d]) -> Vec<(f64, f64, f64)> {
    let mut sides = Vec::with_capacity(ring.len());
    ring_sides_into(ring, &mut sides);
    sides
}

/// [`ring_sides`] into `out`.
fn ring_sides_into(ring: &[Point2d], out: &mut Vec<(f64, f64, f64)>) {
    out.clear();
    let n = ring.len();
    out.extend((0..n).filter_map(|i| {
        let (nx, ny) = outward_normal(ring[i], ring[(i + 1) % n])?;
        Some((nx, ny, nx * ring[i].x_m + ny * ring[i].y_m))
    }));
}

impl<'a> Penetration<'a> {
    /// `hull` is the outline's convex hull, counter-clockwise and
    /// robot-relative, with its sides; the planes for a polygon are built in
    /// `scratch`. `None` when either outline encloses no area.
    fn new(
        hull: &'a OutlineHull,
        shape: &Shape,
        scratch: &'a mut PenetrationScratch,
    ) -> Option<Self> {
        if hull.ring.len() < 3 {
            return None;
        }
        if let Shape::Circle { center, radius_m } = shape {
            return Some(Penetration::Circle {
                center: *center,
                radius_m: *radius_m,
                outline: &hull.ring,
                sides: &hull.sides,
            });
        }
        let PenetrationScratch {
            shape: buffers,
            planes,
        } = scratch;
        overlap_planes(hull, shape, buffers, planes);
        if planes.is_empty() {
            return None;
        }
        let planes: &'a Vec<(f64, f64, f64)> = planes;
        Some(Penetration::Planes(planes))
    }

    /// the depth with the robot center at `c`.
    fn depth(&self, c: Point2d) -> f64 {
        match self {
            Penetration::Planes(planes) => planes
                .iter()
                .map(|&(nx, ny, h)| h - (nx * c.x_m + ny * c.y_m))
                .fold(f64::INFINITY, f64::min),
            Penetration::Circle {
                center,
                radius_m,
                outline,
                sides,
            } => {
                let u = Point2d::new(center.x_m - c.x_m, center.y_m - c.y_m);
                radius_m - signed_distance(u, outline, sides)
            }
        }
    }

    /// whether the center carried from `a` to `b` takes the outline deeper
    /// than `floor_m` anywhere on the way, beyond [`DEPTH_TOLERANCE_M`].
    fn exceeds(&self, a: Point2d, b: Point2d, floor_m: f64) -> bool {
        let limit = floor_m + DEPTH_TOLERANCE_M;
        match self {
            // deeper at t exactly when every side stands farther than the
            // limit from the center a + t (b - a), each an open interval
            // of t
            Penetration::Planes(planes) => {
                let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
                let (mut lo, mut hi) = (0.0f64, 1.0f64);
                for &(nx, ny, h) in planes.iter() {
                    let rate = nx * dx + ny * dy;
                    let room = h - (nx * a.x_m + ny * a.y_m) - limit;
                    if rate == 0.0 {
                        if room <= 0.0 {
                            return false;
                        }
                    } else if rate > 0.0 {
                        hi = hi.min(room / rate);
                    } else {
                        lo = lo.max(room / rate);
                    }
                }
                lo < hi
            }
            // the circle's center, seen from the robot, runs from
            // `center - a` to `center - b`; deeper wherever it comes within
            // `radius_m - limit` of the outline, or that far inside it
            Penetration::Circle {
                center,
                radius_m,
                outline,
                sides,
            } => {
                let reach = radius_m - limit;
                let u0 = Point2d::new(center.x_m - a.x_m, center.y_m - a.y_m);
                let u1 = Point2d::new(center.x_m - b.x_m, center.y_m - b.y_m);
                if reach <= 0.0 {
                    let (dx, dy) = (u1.x_m - u0.x_m, u1.y_m - u0.y_m);
                    let (mut lo, mut hi) = (0.0f64, 1.0f64);
                    for &(nx, ny, h) in sides.iter() {
                        let rate = nx * dx + ny * dy;
                        let room = reach - (nx * u0.x_m + ny * u0.y_m - h);
                        if rate == 0.0 {
                            if room <= 0.0 {
                                return false;
                            }
                        } else if rate > 0.0 {
                            hi = hi.min(room / rate);
                        } else {
                            lo = lo.max(room / rate);
                        }
                    }
                    return lo < hi;
                }
                let n = outline.len();
                signed_distance(u0, outline, sides) < reach
                    || signed_distance(u1, outline, sides) < reach
                    || outline
                        .iter()
                        .any(|&v| distance_point_to_segment(v, u0, u1) < reach)
                    || (0..n).any(|i| segments_intersect(u0, u1, outline[i], outline[(i + 1) % n]))
            }
        }
    }
}

/// the sides of the centers at which the outline `hull` overlaps the
/// rectangle or polygon `shape` (its hull): their Minkowski difference, from
/// the face normals of both, into `planes`, which is left empty for a shape
/// that encloses no area.
fn overlap_planes(
    hull: &OutlineHull,
    shape: &Shape,
    buffers: &mut ShapeHull,
    planes: &mut Vec<(f64, f64, f64)>,
) {
    let ShapeHull {
        points,
        ring,
        sides,
    } = buffers;
    planes.clear();
    ccw_hull_into(shape, points, ring);
    if ring.is_empty() {
        return;
    }
    ring_sides_into(ring, sides);
    let support = |points: &[Point2d], (nx, ny): (f64, f64)| {
        points
            .iter()
            .map(|p| nx * p.x_m + ny * p.y_m)
            .fold(f64::NEG_INFINITY, f64::max)
    };
    let normals = sides
        .iter()
        .map(|&(nx, ny, _)| (nx, ny))
        .chain(hull.sides.iter().map(|&(nx, ny, _)| (-nx, -ny)));
    for n in normals {
        let h = support(ring, n) + support(&hull.ring, (-n.0, -n.1));
        planes.push((n.0, n.1, h));
    }
}

/// the signed distance from `p` to the convex ring `outline` (its `sides`):
/// positive outside, the distance to the nearest side negated inside.
fn signed_distance(p: Point2d, outline: &[Point2d], sides: &[(f64, f64, f64)]) -> f64 {
    let deepest = sides
        .iter()
        .map(|&(nx, ny, h)| nx * p.x_m + ny * p.y_m - h)
        .fold(f64::NEG_INFINITY, f64::max);
    if deepest <= 0.0 {
        return deepest;
    }
    let n = outline.len();
    (0..n)
        .map(|i| distance_point_to_segment(p, outline[i], outline[(i + 1) % n]))
        .fold(f64::INFINITY, f64::min)
}

/// distance from a point to a shape's boundary (0 when inside). Used to decide
/// which obstacles an endpoint gets escape exemptions for.
pub(crate) fn point_shape_distance(p: Point2d, shape: &Shape) -> f64 {
    if point_in_shape(p, shape) {
        return 0.0;
    }
    match shape {
        Shape::Rectangle { min, max } => {
            let dx = (min.x_m - p.x_m).max(0.0).max(p.x_m - max.x_m);
            let dy = (min.y_m - p.y_m).max(0.0).max(p.y_m - max.y_m);
            (dx * dx + dy * dy).sqrt()
        }
        Shape::Polygon { vertices } => {
            let n = vertices.len();
            let mut best = f64::INFINITY;
            for i in 0..n {
                let d = crate::geometry::distance_squared_to_segment(
                    p,
                    vertices[i],
                    vertices[(i + 1) % n],
                );
                if d < best {
                    best = d;
                }
            }
            best.sqrt()
        }
        Shape::Circle { center, radius_m } => (distance(p, *center) - radius_m).max(0.0),
    }
}

/// sorted indices of escapable shapes containing the endpoint center.
/// [`endpoint_escape_set`] handles footprint overlap separately. An empty
/// `escapable` list (no `.avoid(Region)` and no pack avoid zone holding the
/// start) requires no allocation or shape tests.
fn endpoint_containment_set(
    p: Point2d,
    obstacles: &[&crate::field::Obstacle],
    escapable: &[usize],
) -> Vec<usize> {
    if escapable.is_empty() {
        return Vec::new();
    }
    escapable
        .iter()
        .copied()
        .filter(|&k| point_in_shape(p, &obstacles[k].shape))
        .collect()
}

/// Indices of obstacles an endpoint may need to escape from: anything within
/// `reach_m` of it ([`SweepCtx::reach_m`], the footprint's circumradius or the
/// point-mode radius), where the robot at that pose might already be touching
/// it (contact depends on heading, which planning does not know).
fn endpoint_escape_set(
    p: Point2d,
    obstacles: &[&crate::field::Obstacle],
    reach_m: f64,
) -> Vec<usize> {
    let reach = reach_m + 1e-6;
    obstacles
        .iter()
        .enumerate()
        .filter(|(_, o)| point_shape_distance(p, &o.shape) < reach)
        .map(|(k, _)| k)
        .collect()
}

/// the rotation a field-frame outline is placed with: the identity, the
/// cosine and sine of a zero heading, which round to exactly 1 and +0.
fn field_frame_rotation() -> (f64, f64) {
    (1.0, 0.0)
}

/// an outline's extents turned by the rotation `(c, s)`: min x, min y, max x,
/// max y of its rotated vertices.
fn outline_extents(outline: &[Point2d], c: f64, s: f64) -> [f64; 4] {
    let (mut ext_min_x, mut ext_min_y) = (f64::INFINITY, f64::INFINITY);
    let (mut ext_max_x, mut ext_max_y) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for p in outline.iter() {
        let rx = p.x_m * c - p.y_m * s;
        let ry = p.x_m * s + p.y_m * c;
        ext_min_x = ext_min_x.min(rx);
        ext_min_y = ext_min_y.min(ry);
        ext_max_x = ext_max_x.max(rx);
        ext_max_y = ext_max_y.max(ry);
    }
    [ext_min_x, ext_min_y, ext_max_x, ext_max_y]
}

/// the box the robot center must enter for an outline with rotated
/// `extents` ([`outline_extents`]) to reach the obstacle box `aabb`. Every
/// placed vertex sits at center + (rotated offset), so the sweep can only
/// touch an obstacle while the center is inside that obstacle's AABB grown by
/// these directional extents. The margin absorbs the last-ulp float slop
/// between this bound and the sampled transform.
fn center_box(aabb: (Point2d, Point2d), extents: [f64; 4]) -> (Point2d, Point2d) {
    const CULL_MARGIN: f64 = 1e-9;
    let [ext_min_x, ext_min_y, ext_max_x, ext_max_y] = extents;
    let (min, max) = aabb;
    (
        Point2d::new(
            min.x_m - ext_max_x - CULL_MARGIN,
            min.y_m - ext_max_y - CULL_MARGIN,
        ),
        Point2d::new(
            max.x_m - ext_min_x + CULL_MARGIN,
            max.y_m - ext_min_y + CULL_MARGIN,
        ),
    )
}

/// a segment prepared for overlap tests against many boxes (slab clipping):
/// the conservative broad phase of the swept-footprint check, where touching
/// counts as intersecting. The per-axis direction and its reciprocal belong
/// to the segment, so they are worked out once, not once per box.
pub(crate) struct SegmentSlab {
    /// per axis (x, then y): the start coordinate, whether the segment is
    /// flat along the axis, and the reciprocal of its extent along it.
    axes: [(f64, bool, f64); 2],
    /// the segment's box, least then greatest corner
    bounds: (Point2d, Point2d),
}

impl SegmentSlab {
    pub(crate) fn new(a: Point2d, b: Point2d) -> Self {
        let axis = |p0: f64, d: f64| {
            let flat = d.abs() < 1e-12;
            (p0, flat, if flat { 0.0 } else { 1.0 / d })
        };
        SegmentSlab {
            axes: [axis(a.x_m, b.x_m - a.x_m), axis(a.y_m, b.y_m - a.y_m)],
            bounds: (
                Point2d::new(lower(a.x_m, b.x_m), lower(a.y_m, b.y_m)),
                Point2d::new(upper(a.x_m, b.x_m), upper(a.y_m, b.y_m)),
            ),
        }
    }

    /// whether the segment meets the closed box `min`..`max`.
    #[inline]
    pub(crate) fn meets(&self, min: Point2d, max: Point2d) -> bool {
        // a box more than a nanometre apart from the segment's box along an
        // axis is one the clip below refuses: there the clip's bound lies
        // past the segment's end by that over the segment's extent, which no
        // rounding of a field-scale difference and product reaches, and a
        // flat axis's start coordinate lies within its box
        const APART_M: f64 = 1e-9;
        let (lo, hi) = self.bounds;
        if max.x_m < lo.x_m - APART_M
            || min.x_m > hi.x_m + APART_M
            || max.y_m < lo.y_m - APART_M
            || min.y_m > hi.y_m + APART_M
        {
            return false;
        }
        let mut t = (0.0f64, 1.0f64);
        Self::clip(self.axes[0], min.x_m, max.x_m, &mut t)
            && Self::clip(self.axes[1], min.y_m, max.y_m, &mut t)
    }

    /// narrow the parameter interval `t` to the slab `lo`..`hi` of one axis;
    /// false once it is empty.
    #[inline(always)]
    fn clip((p0, flat, inv): (f64, bool, f64), lo: f64, hi: f64, t: &mut (f64, f64)) -> bool {
        if flat {
            return !(p0 < lo || p0 > hi);
        }
        let (tn, tf) = {
            let tn = (lo - p0) * inv;
            let tf = (hi - p0) * inv;
            if tn <= tf {
                (tn, tf)
            } else {
                (tf, tn)
            }
        };
        // the interval only answers `t.0 <= t.1` ([`upper`], [`lower`])
        t.0 = upper(t.0, tn);
        t.1 = lower(t.1, tf);
        t.0 <= t.1
    }
}

/// the least and greatest of `n . p` over the points `p` of `shape`: over
/// a rectangle's or polygon's vertices, whose hull holds it, and a circle's
/// center less and plus its radius; `None` for a polygon of more than
/// [`ENGULF_VERTICES`] vertices
fn shape_extent_along(shape: &Shape, (nx, ny): (f64, f64)) -> Option<(f64, f64)> {
    let along = |p: &Point2d| nx * p.x_m + ny * p.y_m;
    let extent = |points: &[Point2d]| {
        points
            .iter()
            .map(along)
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                (lo.min(v), hi.max(v))
            })
    };
    match shape {
        Shape::Rectangle { min, max } => Some(extent(&[
            *min,
            Point2d::new(max.x_m, min.y_m),
            *max,
            Point2d::new(min.x_m, max.y_m),
        ])),
        Shape::Polygon { vertices } if vertices.len() <= ENGULF_VERTICES => Some(extent(vertices)),
        Shape::Polygon { .. } => None,
        Shape::Circle { center, radius_m } => {
            let v = along(center);
            Some((v - radius_m, v + radius_m))
        }
    }
}

/// whether the outline `poly` and `shape` overlap: an outline edge crosses
/// the shape ([`segment_crosses_shape`]), an outline vertex lies in it, or a
/// corner of the shape (a circle's center) lies in the outline.
///
/// the answer is the OR of those three pure tests, so the order they run in
/// is free. Against a rectangle the two containment tests are a few
/// comparisons a point and run first: a swept hull that reaches a
/// rectangle's box mostly holds one of its corners (1064 of the 1231 such
/// tests of the held square's bake on the shipped pack), which settles the
/// answer before any edge crossing is tested. A circle's crossing test is
/// one distance and a polygon's containment tests cost as much as its
/// crossings, so both keep the crossing tests first.
pub(crate) fn polygon_intersects_shape(poly: &[Point2d], shape: &Shape) -> bool {
    let edge_crosses = || {
        (0..poly.len()).any(|i| segment_crosses_shape(poly[i], poly[(i + 1) % poly.len()], shape))
    };
    let vertex_inside = || poly.iter().any(|p| point_in_shape(*p, shape));
    match shape {
        Shape::Rectangle { min, max } => {
            let corners = [
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ];
            corners.iter().any(|p| point_in_polygon(*p, poly)) || vertex_inside() || edge_crosses()
        }
        Shape::Polygon { vertices } => {
            // a point below the outline's lowest corner or at or above its
            // highest has every corner on one side of its ray's line, so the
            // ray crosses no edge ([`point_in_polygon`]); NaN corners are
            // passed over by both
            let (low, high) = poly
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                    (lower(lo, p.y_m), upper(hi, p.y_m))
                });
            // outlines whose boxes are apart share no point
            let (min, max) = crate::geometry::vertices_box(vertices);
            let (near, far) = crate::geometry::vertices_box(poly);
            if crate::geometry::boxes_apart(near, far, min, max) {
                return false;
            }
            // a dense polygon's edge index, looked up once for every edge
            // and corner of the outline
            // ([`crate::geometry::segment_crosses_shape`])
            let (edge_crosses, vertex_inside): (bool, bool) =
                match crate::geometry::polygon_index(vertices) {
                    Some(index) => {
                        let crossing = (0..poly.len())
                            .any(|i| index.crosses(poly[i], poly[(i + 1) % poly.len()]));
                        (
                            crossing,
                            !crossing && poly.iter().any(|p| index.contains(*p)),
                        )
                    }
                    None => {
                        let crossing = edge_crosses();
                        (crossing, !crossing && vertex_inside())
                    }
                };
            edge_crosses
                || vertex_inside
                || vertices
                    .iter()
                    .any(|p| !(p.y_m < low || p.y_m >= high) && point_in_polygon(*p, poly))
        }
        Shape::Circle { center, .. } => {
            edge_crosses() || vertex_inside() || point_in_polygon(*center, poly)
        }
    }
}

// No-route certificates
//
// A plan whose start and goal the obstacles wall apart finds no route, and
// a search proves that by sweeping every pair its retries add: on the Field
// pack a turning 0.88 m square fits through none of the 1.23 m gaps between
// the trench bars, bumps and hub, and such a search across that line runs
// up to 11 ms on x86 (2026-10-05). A key's barriers give the same answer
// from geometry before any search.

/// how far inside the swept body a barrier's body stands (m): more than any
/// edge test lets a body into an obstacle, through the 0.1 um outline skin
/// ([`OUTLINE_SKIN_M`]), the 10 nm separation certificate ([`SEPARATE_M`]),
/// the 1 nm point-mode clearance ([`CLEARANCE_EPS_M`]) and the 1 nm at which
/// `geometry::segments_intersect` reads two edges as touching, and more
/// than any point of a body turned by a cached key's 1e-9 rad heading
/// tolerance moves, so no edge a plan takes reaches a link; and less than
/// the 1.2346 m gap between a bump and a trench bar on the Field pack falls
/// short of a 0.622 m radius's 1.244 m, so that gap still shuts.
const BARRIER_SLACK_M: f64 = 1e-5;

/// how much deeper than its deeper end any edge of a plan may take a held
/// or turning outline into an obstacle an end is parked against, beyond
/// what [`PlanSweep::parked_depths`] reads (m): a contact node up to
/// [`DEPTH_TOLERANCE_M`] deeper than its end, and an edge at it up to that
/// tolerance deeper again, with a millimetre to spare
const PARKED_DEPTH_MARGIN_M: f64 = 3e-3;

/// how far past a side of a plan's node box ([`SweepCtx::node_box`]) a
/// barrier region must reach to be linked beyond it (m)
/// ([`Barriers::separate_within`]): far more than the box's sides round
/// by, and than a corner of a cached key, admitted at a heading up to its
/// 1e-9 rad tolerance away, stands past them
const NODE_BOX_SLACK_M: f64 = 1e-6;

/// unit vectors of a regular 64-gon's corners in the first quadrant, from
/// angle 0 in steps of 2 pi / 64, each shortened by one part in 10^12 so
/// every corner of a polygon built from them stands inside its circle;
/// constants, so every build places the same corners
const BARRIER_UNIT_QUADRANT: [(f64, f64); 16] = [
    (0.999999999999, 0.0),
    (0.9951847266712017, 0.09801714032946258),
    (0.9807852804022497, 0.19509032201593315),
    (0.9569403357312519, 0.29028467725417206),
    (0.9238795325103629, 0.3826834323647071),
    (0.8819212643474732, 0.47139673682552624),
    (0.8314696123017138, 0.5555702330190466),
    (0.773010453361964, 0.6343932841630111),
    (0.7071067811858405, 0.7071067811858404),
    (0.6343932841630111, 0.773010453361964),
    (0.5555702330190467, 0.8314696123017138),
    (0.4713967368255264, 0.8819212643474731),
    (0.38268343236470714, 0.9238795325103629),
    (0.29028467725417206, 0.956940335731252),
    (0.19509032201593324, 0.9807852804022497),
    (0.09801714032946275, 0.9951847266712016),
];

/// the corners of a regular polygon inscribed in the circle of `radius_m`
/// about `center`, counter-clockwise: 64 of them, or every `step`th
fn inscribed_polygon(center: Point2d, radius_m: f64, step: usize) -> Vec<Point2d> {
    let mut out = Vec::with_capacity(64 / step);
    for quadrant in 0..4 {
        for &(c, s) in BARRIER_UNIT_QUADRANT.iter().step_by(step) {
            let (x, y) = match quadrant {
                0 => (c, s),
                1 => (-s, c),
                2 => (-c, -s),
                _ => (s, -c),
            };
            out.push(Point2d::new(
                center.x_m + radius_m * x,
                center.y_m + radius_m * y,
            ));
        }
    }
    out
}

/// the least distance from the origin to a side of `ring`, a convex ring
/// counter-clockwise round it; `None` unless the origin stands inside it
fn inradius(ring: &[Point2d]) -> Option<f64> {
    let n = ring.len();
    if n < 3 {
        return None;
    }
    let mut least = f64::INFINITY;
    for i in 0..n {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        let length = distance(a, b);
        if length <= 0.0 {
            continue;
        }
        least = least.min((a.x_m * b.y_m - a.y_m * b.x_m) / length);
    }
    (least.is_finite() && least > 0.0).then_some(least)
}

/// a convex body inside every body the context sweeps along an edge, by
/// [`BARRIER_SLACK_M`] at least, robot-relative
#[derive(Debug, Clone)]
enum BarrierBody {
    /// the circle of this radius about the robot center, which a point
    /// robot's body and an outline that turns with its edges hold at every
    /// heading
    Disk(f64),
    /// a held or turning outline's hull shrunk toward the robot center,
    /// counter-clockwise
    Polygon(Vec<Point2d>),
}

/// the [`BarrierBody`] of the bodies `ctx` sweeps; `None` when the slack
/// leaves no room inside them. `hull` is the convex hull of a swept
/// outline, counter-clockwise.
fn barrier_body(ctx: &SweepCtx, hull: Option<&[Point2d]>) -> Option<BarrierBody> {
    let disk = |radius_m: f64| {
        (radius_m > BARRIER_SLACK_M).then_some(BarrierBody::Disk(radius_m - BARRIER_SLACK_M))
    };
    match &ctx.model {
        ClearanceModel::Point { radius_m } => disk(*radius_m),
        ClearanceModel::Swept { travel_aligned, .. } => {
            let hull = hull?;
            let reach = inradius(hull)?;
            if *travel_aligned {
                return disk(reach);
            }
            if reach <= BARRIER_SLACK_M {
                return None;
            }
            // a side at distance h from the center moves in by h times the
            // shrink, at least the slack
            let scale = 1.0 - BARRIER_SLACK_M / reach;
            Some(BarrierBody::Polygon(
                hull.iter()
                    .map(|p| Point2d::new(p.x_m * scale, p.y_m * scale))
                    .collect(),
            ))
        }
    }
}

/// whether `p` stands inside the convex ring `ring`, counter-clockwise, or
/// on its boundary
fn inside_convex(p: Point2d, ring: &[Point2d]) -> bool {
    let n = ring.len();
    (0..n).all(|i| {
        let (a, b) = (ring[i], ring[(i + 1) % n]);
        (b.x_m - a.x_m) * (p.y_m - a.y_m) - (b.y_m - a.y_m) * (p.x_m - a.x_m) >= 0.0
    })
}

/// the point of the segment `a` -> `b` nearest `p`
fn nearest_on_segment(p: Point2d, a: Point2d, b: Point2d) -> Point2d {
    let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let length2 = dx * dx + dy * dy;
    if length2 <= 0.0 {
        return a;
    }
    let t = (((p.x_m - a.x_m) * dx + (p.y_m - a.y_m) * dy) / length2).clamp(0.0, 1.0);
    Point2d::new(a.x_m + t * dx, a.y_m + t * dy)
}

/// a point of each of two convex rings, counter-clockwise, and how far
/// apart they stand: a corner of one inside the other, twice over, or else
/// the nearest corner and side, which for rings apart is their distance
fn nearest_points(a: &[Point2d], b: &[Point2d]) -> (f64, Point2d, Point2d) {
    if let Some(&p) = a.iter().find(|&&p| inside_convex(p, b)) {
        return (0.0, p, p);
    }
    if let Some(&q) = b.iter().find(|&&q| inside_convex(q, a)) {
        return (0.0, q, q);
    }
    let mut best = (f64::INFINITY, a[0], b[0]);
    for (ring, other, flip) in [(a, b, false), (b, a, true)] {
        let m = other.len();
        for &p in ring {
            for i in 0..m {
                let q = nearest_on_segment(p, other[i], other[(i + 1) % m]);
                let d = distance(p, q);
                if d < best.0 {
                    best = if flip { (d, q, p) } else { (d, p, q) };
                }
            }
        }
    }
    best
}

/// `shape`'s convex parts as counter-clockwise rings, each inside it: a
/// rectangle, a convex polygon, the pieces of one that is not
/// ([`crate::geometry::convex_pieces`]) and a regular 32-gon inscribed in a
/// circle; none for a polygon the pieces cannot cover
fn convex_parts(shape: &Shape) -> Vec<Vec<Point2d>> {
    match shape {
        Shape::Rectangle { min, max } => vec![vec![
            Point2d::new(min.x_m, min.y_m),
            Point2d::new(max.x_m, min.y_m),
            Point2d::new(max.x_m, max.y_m),
            Point2d::new(min.x_m, max.y_m),
        ]],
        Shape::Circle { center, radius_m } => vec![inscribed_polygon(*center, *radius_m, 2)],
        Shape::Polygon { vertices } => {
            if !crate::field::is_simple_polygon(vertices) {
                return Vec::new();
            }
            if let Some(pieces) = crate::geometry::convex_pieces(shape) {
                return pieces.into_iter().map(ccw).collect();
            }
            let ring = ccw(vertices.clone());
            let n = ring.len();
            let convex = n >= 3
                && (0..n).all(|i| {
                    let (a, b, c) = (ring[i], ring[(i + 1) % n], ring[(i + 2) % n]);
                    (b.x_m - a.x_m) * (c.y_m - b.y_m) - (b.y_m - a.y_m) * (c.x_m - b.x_m) >= 0.0
                });
            if convex {
                vec![ring]
            } else {
                Vec::new()
            }
        }
    }
}

/// `a` clipped to the convex ring `b`, both counter-clockwise: their
/// intersection (Sutherland-Hodgman)
fn clip_convex(a: &[Point2d], b: &[Point2d]) -> Vec<Point2d> {
    let mut out = a.to_vec();
    // each side's pass reads the ring the pass before left and writes the
    // other buffer
    let mut input = Vec::with_capacity(a.len() + b.len());
    let mut sides = Vec::with_capacity(a.len() + b.len());
    let m = b.len();
    for i in 0..m {
        if out.is_empty() {
            break;
        }
        let (p, q) = (b[i], b[(i + 1) % m]);
        let side =
            |r: Point2d| (q.x_m - p.x_m) * (r.y_m - p.y_m) - (q.y_m - p.y_m) * (r.x_m - p.x_m);
        std::mem::swap(&mut input, &mut out);
        out.clear();
        sides.clear();
        sides.extend(input.iter().map(|&r| side(r)));
        let k = input.len();
        for j in 0..k {
            let (c, d) = (input[j], input[(j + 1) % k]);
            let (sc, sd) = (sides[j], sides[(j + 1) % k]);
            if sc >= 0.0 {
                out.push(c);
            }
            if (sc >= 0.0) != (sd >= 0.0) {
                let t = sc / (sc - sd);
                out.push(Point2d::new(
                    c.x_m + t * (d.x_m - c.x_m),
                    c.y_m + t * (d.y_m - c.y_m),
                ));
            }
        }
    }
    out
}

/// the convex hull of every point of `part` plus every point of `body`, as
/// [`crate::field::convex_hull`] gives it: `body` in the order
/// [`crate::field::hull_sort_key`] sorts it, each corner of `part` adds a
/// run that rounding leaves in that order or nearly so, and runs found
/// sorted are merged rather than sorted again. Points with equal keys are
/// equal to the bit, so the merge is the sequence the hull's own sort
/// leaves, and the hull is the same to the bit.
pub(crate) fn sum_hull(part: &[Point2d], body: &[Point2d]) -> Vec<Point2d> {
    use crate::field::hull_sort_key;
    let m = body.len();
    let mut points: Vec<Point2d> = part
        .iter()
        .flat_map(|p| {
            body.iter()
                .map(move |h| Point2d::new(p.x_m + h.x_m, p.y_m + h.y_m))
        })
        .collect();
    let sorted_runs = m > 0
        && points.len() > 3
        && points.chunks(m).all(|run| {
            run.windows(2)
                .all(|w| hull_sort_key(w[0]) <= hull_sort_key(w[1]))
        });
    if !sorted_runs {
        return crate::field::convex_hull(points);
    }
    let mut heads: Vec<usize> = (0..points.len()).step_by(m).collect();
    let mut merged = Vec::with_capacity(points.len());
    loop {
        let mut best: Option<usize> = None;
        for (r, &at) in heads.iter().enumerate() {
            if at < ((r + 1) * m).min(points.len())
                && best.map_or(true, |b| {
                    hull_sort_key(points[at]) < hull_sort_key(points[heads[b]])
                })
            {
                best = Some(r);
            }
        }
        let Some(r) = best else {
            break;
        };
        merged.push(points[heads[r]]);
        heads[r] += 1;
    }
    points.clear();
    crate::field::sorted_convex_hull_into(&mut merged, &mut points);
    points
}

/// the box of a ring's corners; `None` for an empty ring or one whose
/// corners are not all numbers
fn ring_box(ring: &[Point2d]) -> Option<(Point2d, Point2d)> {
    let first = *ring.first()?;
    let (lo, hi) = ring.iter().fold((first, first), |(lo, hi), p| {
        (
            Point2d::new(lo.x_m.min(p.x_m), lo.y_m.min(p.y_m)),
            Point2d::new(hi.x_m.max(p.x_m), hi.y_m.max(p.y_m)),
        )
    });
    (lo.x_m <= hi.x_m && lo.y_m <= hi.y_m).then_some((lo, hi))
}

/// twice the signed area of a ring
fn ring_area2(ring: &[Point2d]) -> f64 {
    let n = ring.len();
    (0..n)
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            a.x_m * b.y_m - b.x_m * a.y_m
        })
        .sum()
}

/// the mean of a ring's corners, inside it when it is convex
fn ring_mean(ring: &[Point2d]) -> Point2d {
    let n = ring.len() as f64;
    let (x, y) = ring
        .iter()
        .fold((0.0, 0.0), |(x, y), p| (x + p.x_m, y + p.y_m));
    Point2d::new(x / n, y / n)
}

/// a wall of the field bounds, for a region's corner past it: a point's
/// coordinate along the wall's inward normal, which falls below the wall's
/// own past it, the wall's, and the outward normal
type BarrierWall = (fn(&Point2d) -> f64, f64, (f64, f64));

/// a side of a plan's node box, for a region's corner past it: a point's
/// coordinate along the side's inward normal, the box's side and the field
/// bounds' on that axis ([`Barriers::separate_within`])
type BarrierSide = (fn(&Point2d) -> f64, f64, f64);

/// the region a plan makes for a blocker of an obstacle its ends are parked
/// against ([`Barriers::parked_region`]): its ring, counter-clockwise, its
/// box and its corner farthest toward each wall, -x, +x, -y, +y
#[derive(Debug, Clone)]
struct ParkedRegion {
    ring: Vec<Point2d>,
    bounds: (Point2d, Point2d),
    reaches: [Option<Point2d>; 4],
}

/// a link of [`Barriers`]: a path between the hubs of two blockers, or from
/// one to beyond a wall, every point of which lies in the region of one of
/// the two
#[derive(Debug, Clone)]
struct BarrierLink {
    /// the blockers it joins; [`Barriers::outside`] for the field's outside
    ends: [usize; 2],
    path: [Point2d; 3],
    /// how many points of `path` it runs through
    len: usize,
}

/// what walls a key's plans apart. Each convex part of every obstacle is a
/// blocker. A blocker's region is the robot centers at which every body the
/// plans sweep overlaps it: the part grown by the body ([`barrier_body`]).
/// Two blockers whose regions meet are linked through a point of both, and a
/// blocker whose region reaches past a wall is linked to the field's
/// outside. A robot center on a plan's route never enters a
/// region, nor leaves the field: every node stands inside the field bounds,
/// a box, and so does every edge between two of them. So a route crosses no
/// link, and no cycle of links; one that a start and goal stand on either
/// side of ([`Self::separate`]) walls them apart, and the plan finds no
/// route.
#[derive(Debug, Clone)]
pub(crate) struct Barriers {
    /// by blocker, the obstacle it is a part of
    owners: Vec<usize>,
    links: Vec<BarrierLink>,
    /// by blocker, the point its links run from
    hubs: Vec<Point2d>,
    /// by blocker, the corner of its region farthest toward each wall, in
    /// the order -x, +x, -y, +y
    reaches: Vec<[Option<Point2d>; 4]>,
    /// by blocker, its convex part, counter-clockwise
    parts: Vec<Vec<Point2d>>,
    /// by blocker, the box of its region
    boxes: Vec<(Point2d, Point2d)>,
    /// by blocker, its region, for a held or turning outline's barriers,
    /// once made
    regions: Vec<std::sync::OnceLock<Vec<Point2d>>>,
    /// a held or turning outline's body turned half round, in
    /// [`crate::field::hull_sort_key`] order; empty for a disk
    sorted_body: Vec<Point2d>,
    /// a held or turning outline's hull, robot-relative and
    /// counter-clockwise, with its inradius about the robot center
    hull: Option<(Vec<Point2d>, f64)>,
    /// the field bounds
    bounds: (Point2d, Point2d),
}

impl Barriers {
    /// the barriers of `obstacles` (a plan's hard set, read by the authored
    /// outlines behind any stand-ins) against the body `ctx` sweeps, inside
    /// `bounds`; `None` when the body is too thin to shrink by the slack
    pub(crate) fn new(
        obstacles: &[&Obstacle],
        ctx: &SweepCtx,
        bounds: (Point2d, Point2d),
    ) -> Option<Self> {
        // the swept outline's hull, which the body and a parked obstacle's
        // region are made from
        let outline_hull = match &ctx.model {
            ClearanceModel::Swept { outline, .. } => {
                Some(crate::field::convex_hull(outline.clone()))
            }
            ClearanceModel::Point { .. } => None,
        };
        let body = barrier_body(ctx, outline_hull.as_deref())?;
        let bounds_of = |ring: &[Point2d]| {
            ring.iter().fold(
                (
                    Point2d::new(f64::INFINITY, f64::INFINITY),
                    Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
                ),
                |(lo, hi), p| {
                    (
                        Point2d::new(lo.x_m.min(p.x_m), lo.y_m.min(p.y_m)),
                        Point2d::new(hi.x_m.max(p.x_m), hi.y_m.max(p.y_m)),
                    )
                },
            )
        };
        // the body turned half round: a region is a part plus this
        let flipped: Vec<Point2d> = match &body {
            BarrierBody::Disk(_) => Vec::new(),
            BarrierBody::Polygon(ring) => {
                ring.iter().map(|h| Point2d::new(-h.x_m, -h.y_m)).collect()
            }
        };
        let (body_lo, body_hi) = match &body {
            BarrierBody::Disk(r) => (Point2d::new(-r, -r), Point2d::new(*r, *r)),
            BarrierBody::Polygon(_) => bounds_of(&flipped),
        };
        let mut owners = Vec::new();
        let mut parts: Vec<Vec<Point2d>> = Vec::new();
        for (k, o) in obstacles.iter().enumerate() {
            for part in convex_parts(&o.shape) {
                if part.len() >= 3 && ring_area2(&part) > 0.0 {
                    owners.push(k);
                    parts.push(part);
                }
            }
        }
        let hubs: Vec<Point2d> = parts.iter().map(|part| ring_mean(part)).collect();
        // a region's box is its part's box grown by the body's, the box of
        // their sum
        let boxes: Vec<(Point2d, Point2d)> = parts
            .iter()
            .map(|part| {
                let (lo, hi) = bounds_of(part);
                (
                    Point2d::new(lo.x_m + body_lo.x_m, lo.y_m + body_lo.y_m),
                    Point2d::new(hi.x_m + body_hi.x_m, hi.y_m + body_hi.y_m),
                )
            })
            .collect();
        let mut sorted_body = flipped.clone();
        sorted_body.sort_unstable_by_key(|&p| crate::field::hull_sort_key(p));
        let regions: Vec<std::sync::OnceLock<Vec<Point2d>>> =
            parts.iter().map(|_| std::sync::OnceLock::new()).collect();
        let region = |i: usize| regions[i].get_or_init(|| sum_hull(&parts[i], &sorted_body));
        // a point of both regions of parts `i` and `j`, when they meet: for
        // a circle, the middle of the parts' nearest points, no farther than
        // the radius from either
        let meet = |i: usize, j: usize| match &body {
            BarrierBody::Disk(r) => {
                let (d, p, q) = nearest_points(&parts[i], &parts[j]);
                (d <= 2.0 * r).then(|| Point2d::new(0.5 * (p.x_m + q.x_m), 0.5 * (p.y_m + q.y_m)))
            }
            BarrierBody::Polygon(_) => {
                let common = clip_convex(region(i), region(j));
                (common.len() >= 3 && ring_area2(&common) > 1e-12).then(|| ring_mean(&common))
            }
        };
        let outside = owners.len();
        let mut links = Vec::new();
        let mut reaches: Vec<[Option<Point2d>; 4]> = vec![[None; 4]; parts.len()];
        // the parts of one polygon meet along the cuts between them: two
        // that share a corner are linked through it, a point of both
        let mut corners: std::collections::HashMap<(u64, u64), Vec<usize>> =
            std::collections::HashMap::new();
        for (i, part) in parts.iter().enumerate() {
            for p in part {
                corners
                    .entry((p.x_m.to_bits(), p.y_m.to_bits()))
                    .or_default()
                    .push(i);
            }
        }
        let mut joined = std::collections::HashSet::new();
        for (&(x, y), sharing) in &corners {
            for (a, &i) in sharing.iter().enumerate() {
                for &j in &sharing[a + 1..] {
                    if owners[i] == owners[j] && joined.insert((i.min(j), i.max(j))) {
                        links.push(BarrierLink {
                            ends: [i, j],
                            path: [
                                hubs[i],
                                Point2d::new(f64::from_bits(x), f64::from_bits(y)),
                                hubs[j],
                            ],
                            len: 3,
                        });
                    }
                }
            }
        }
        // the parts of different obstacles whose regions meet are linked
        // through a point of both
        for i in 0..parts.len() {
            for j in i + 1..parts.len() {
                if owners[i] == owners[j] {
                    continue;
                }
                let ((lo_i, hi_i), (lo_j, hi_j)) = (boxes[i], boxes[j]);
                if hi_i.x_m < lo_j.x_m
                    || hi_j.x_m < lo_i.x_m
                    || hi_i.y_m < lo_j.y_m
                    || hi_j.y_m < lo_i.y_m
                {
                    continue;
                }
                if let Some(common) = meet(i, j) {
                    links.push(BarrierLink {
                        ends: [i, j],
                        path: [hubs[i], common, hubs[j]],
                        len: 3,
                    });
                }
            }
            // the region's corner farthest past each wall, outside the field:
            // the part's corner that far one way plus the turned body's
            let (lo, hi) = bounds;
            let walls: [BarrierWall; 4] = [
                (|p| p.x_m, lo.x_m, (-1.0, 0.0)),
                (|p| -p.x_m, -hi.x_m, (1.0, 0.0)),
                (|p| p.y_m, lo.y_m, (0.0, -1.0)),
                (|p| -p.y_m, -hi.y_m, (0.0, 1.0)),
            ];
            for (side, (key, wall, (dx, dy))) in walls.into_iter().enumerate() {
                let least = |ring: &[Point2d]| {
                    ring.iter()
                        .copied()
                        .min_by(|a, b| key(a).total_cmp(&key(b)))
                };
                let Some(p) = least(&parts[i]) else {
                    continue;
                };
                let corner = match &body {
                    BarrierBody::Disk(r) => Point2d::new(p.x_m + r * dx, p.y_m + r * dy),
                    BarrierBody::Polygon(_) => match least(&flipped) {
                        Some(h) => Point2d::new(p.x_m + h.x_m, p.y_m + h.y_m),
                        None => continue,
                    },
                };
                reaches[i][side] = Some(corner);
                if key(&corner) < wall - 1e-9 {
                    links.push(BarrierLink {
                        ends: [i, outside],
                        path: [hubs[i], corner, corner],
                        len: 2,
                    });
                }
            }
        }
        // a region of a part an end is parked against is made again for
        // each plan from the hull and the parts kept here
        // ([`Self::separate_within`])
        let hull = match (&body, outline_hull) {
            (BarrierBody::Polygon(_), Some(hull)) => inradius(&hull).map(|reach| (hull, reach)),
            _ => None,
        };
        Some(Barriers {
            owners,
            links,
            hubs,
            reaches,
            parts,
            boxes,
            regions,
            sorted_body,
            hull,
            bounds,
        })
    }

    /// the index the field's outside takes among the blockers
    fn outside(&self) -> usize {
        self.owners.len()
    }

    /// whether the barriers wall `start` from `goal` with the obstacles
    /// `ignored` left out (those an end is parked against or stands inside,
    /// which its edges may come into): a cycle of links over the blockers
    /// left, through the outside or not, that the segment between them
    /// crosses an odd number of times. Any path between them crosses that
    /// closed curve an odd number of times too, so no route avoids it. False
    /// whenever an end stands outside the field bounds or the segment
    /// grazes a link, which leaves the plan to its search.
    pub(crate) fn separate(
        &self,
        start: Point2d,
        goal: Point2d,
        ignored: impl Fn(usize) -> bool,
    ) -> bool {
        self.separate_linked(start, goal, |b| ignored(self.owners[b]), |_| false, &[])
    }

    /// [`Self::separate`], with each blocker whose region reaches past a
    /// side of `inner` by [`NODE_BOX_SLACK_M`] linked to the outside as
    /// well, and the parts of the obstacles in `parked` kept as blockers of
    /// a region of their own. `inner` is a box every node of the plan stands
    /// in ([`SweepCtx::node_box`]), so its route runs inside it, and inside
    /// the field bounds, and no route crosses a link to beyond either. A
    /// region past a side of `inner` holds a point outside it, the region's
    /// corner that far, and the segment from the blocker's hub to that
    /// corner lies in the region, which is convex. The outside of a box is
    /// connected and both ends stand inside it, so a cycle closed through
    /// the outside of `inner` walls the ends apart as one closed beyond the
    /// field bounds does. The slack covers the rounding of the box's sides
    /// and the corners of a cached key baked at a heading within its
    /// tolerance.
    ///
    /// `ignored` leaves out the obstacles an end is parked against or stands
    /// inside, as [`Self::separate`] does; `parked` names some of them again,
    /// each with the deepest any edge of the plan may reach into it
    /// ([`PlanSweep::parked_depths`]). For a held or turning outline a part
    /// of such an obstacle is a blocker whose region is the centers at which
    /// the hull, its sides moved in by that depth and the barrier slack,
    /// still overlaps it: there the hull reaches deeper into the part than
    /// that ([`Self::parked_region`]), which no edge does. Such a region
    /// holds its part, as the hull holds the robot center, and so its hub.
    /// It is linked as the key's regions are.
    pub(crate) fn separate_within(
        &self,
        start: Point2d,
        goal: Point2d,
        ignored: impl Fn(usize) -> bool,
        parked: &[(usize, f64)],
        inner: (Point2d, Point2d),
    ) -> bool {
        let outside = self.outside();
        let mut extra = Vec::new();
        // each blocker's region, as this plan reads it: its own, with its
        // box, for a part of a parked obstacle; none made, when no obstacle
        // is parked against
        let mut own: Vec<Option<ParkedRegion>> = Vec::new();
        let mut reaches = std::borrow::Cow::Borrowed(self.reaches.as_slice());
        if let (Some((hull, reach)), false) = (&self.hull, parked.is_empty()) {
            own = vec![None; self.owners.len()];
            for &(k, depth) in parked {
                for i in (0..self.owners.len()).filter(|&i| self.owners[i] == k) {
                    if let Some(made) = self.parked_region(i, hull, *reach, depth) {
                        reaches.to_mut()[i] = made.reaches;
                        own[i] = Some(made);
                    }
                }
            }
        }
        let made = |b: usize| own.get(b).is_some_and(Option::is_some);
        let kept = |b: usize| made(b) || !ignored(self.owners[b]);
        if own.iter().any(Option::is_some) {
            let region = |i: usize| match &own[i] {
                Some(made) => (made.ring.as_slice(), made.bounds),
                None => (
                    self.regions[i]
                        .get_or_init(|| sum_hull(&self.parts[i], &self.sorted_body))
                        .as_slice(),
                    self.boxes[i],
                ),
            };
            for i in (0..self.owners.len()).filter(|&i| made(i)) {
                for j in (0..self.owners.len()).filter(|&j| j != i && kept(j)) {
                    // a pair of parked parts is met once, from the lower
                    if self.owners[j] == self.owners[i] || (made(j) && j < i) {
                        continue;
                    }
                    let ((ring_i, (lo_i, hi_i)), (ring_j, (lo_j, hi_j))) = (region(i), region(j));
                    if hi_i.x_m < lo_j.x_m
                        || hi_j.x_m < lo_i.x_m
                        || hi_i.y_m < lo_j.y_m
                        || hi_j.y_m < lo_i.y_m
                    {
                        continue;
                    }
                    let common = clip_convex(ring_i, ring_j);
                    if common.len() >= 3 && ring_area2(&common) > 1e-12 {
                        extra.push(BarrierLink {
                            ends: [i, j],
                            path: [self.hubs[i], ring_mean(&common), self.hubs[j]],
                            len: 3,
                        });
                    }
                }
            }
        }
        let (lo, hi) = self.bounds;
        // by side of the box: a point's key along it, the box's side and the
        // field bounds'
        let sides: [BarrierSide; 4] = [
            (|p| p.x_m, inner.0.x_m, lo.x_m),
            (|p| -p.x_m, -inner.1.x_m, -hi.x_m),
            (|p| p.y_m, inner.0.y_m, lo.y_m),
            (|p| -p.y_m, -inner.1.y_m, -hi.y_m),
        ];
        for (i, reaches) in reaches.iter().enumerate() {
            for (corner, (key, side, wall)) in reaches.iter().zip(sides) {
                // a parked part's region is linked past the field bounds
                // here, as the key links the others
                let past = |c: &Point2d| {
                    key(c) < side - NODE_BOX_SLACK_M || (made(i) && key(c) < wall - 1e-9)
                };
                if let Some(corner) = corner.filter(past) {
                    extra.push(BarrierLink {
                        ends: [i, outside],
                        path: [self.hubs[i], corner, corner],
                        len: 2,
                    });
                }
            }
        }
        self.separate_linked(
            start,
            goal,
            |b| made(b) || ignored(self.owners[b]),
            made,
            &extra,
        )
    }

    /// the region of blocker `i`, a part of an obstacle a plan's ends are
    /// parked against, for the outline `hull` (inradius `reach`) held to
    /// reach no deeper into it than `depth`
    /// ([`Self::separate_within`]): the part plus the hull turned half
    /// round, its sides moved in by `depth` and [`BARRIER_SLACK_M`], each
    /// at least that far, as the hull scaled about the robot center by
    /// what leaves its nearest side that far in moves every side; with its
    /// corner farthest toward each wall. `None` when the hull has no room
    /// for that.
    fn parked_region(
        &self,
        i: usize,
        hull: &[Point2d],
        reach: f64,
        depth: f64,
    ) -> Option<ParkedRegion> {
        let scale = 1.0 - (depth + BARRIER_SLACK_M) / reach;
        if scale.is_nan() || scale <= 0.0 {
            return None;
        }
        let mut flipped: Vec<Point2d> = hull
            .iter()
            .map(|h| Point2d::new(-h.x_m * scale, -h.y_m * scale))
            .collect();
        let part = &self.parts[i];
        let keys: [fn(&Point2d) -> f64; 4] = [|p| p.x_m, |p| -p.x_m, |p| p.y_m, |p| -p.y_m];
        let reaches = keys.map(|key| {
            let least = |ring: &[Point2d]| {
                ring.iter()
                    .copied()
                    .min_by(|a, b| key(a).total_cmp(&key(b)))
            };
            let (p, h) = (least(part)?, least(&flipped)?);
            Some(Point2d::new(p.x_m + h.x_m, p.y_m + h.y_m))
        });
        flipped.sort_unstable_by_key(|&p| crate::field::hull_sort_key(p));
        let ring = sum_hull(part, &flipped);
        let bounds = ring.iter().fold(
            (
                Point2d::new(f64::INFINITY, f64::INFINITY),
                Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
            ),
            |(lo, hi), p| {
                (
                    Point2d::new(lo.x_m.min(p.x_m), lo.y_m.min(p.y_m)),
                    Point2d::new(hi.x_m.max(p.x_m), hi.y_m.max(p.y_m)),
                )
            },
        );
        Some(ParkedRegion {
            ring,
            bounds,
            reaches,
        })
    }

    /// [`Self::separate`] over the key's links and `extra`: a key's link
    /// is left out when a blocker it joins is `left_out`, one of `extra`
    /// only when such a blocker is not also `remade`, a region made for the
    /// plan
    fn separate_linked(
        &self,
        start: Point2d,
        goal: Point2d,
        left_out: impl Fn(usize) -> bool,
        remade: impl Fn(usize) -> bool,
        extra: &[BarrierLink],
    ) -> bool {
        let (lo, hi) = self.bounds;
        let inside =
            |p: Point2d| p.x_m >= lo.x_m && p.x_m <= hi.x_m && p.y_m >= lo.y_m && p.y_m <= hi.y_m;
        if !inside(start) || !inside(goal) {
            return false;
        }
        let outside = self.outside();
        let kept = |b: usize| b == outside || !left_out(b);
        let kept_extra = |b: usize| kept(b) || remade(b);
        // each kept link's crossing parity with the segment
        let orient = |p: Point2d, q: Point2d, r: Point2d| {
            (q.x_m - p.x_m) * (r.y_m - p.y_m) - (q.y_m - p.y_m) * (r.x_m - p.x_m)
        };
        const GRAZE: f64 = 1e-10;
        let mut adjacency: Vec<Vec<(usize, bool)>> = vec![Vec::new(); outside + 1];
        let key_links = self.links.iter().map(|link| (link, false));
        for (link, made) in key_links.chain(extra.iter().map(|link| (link, true))) {
            let [a, b] = link.ends;
            let kept = |b: usize| if made { kept_extra(b) } else { kept(b) };
            if !kept(a) || !kept(b) {
                continue;
            }
            let mut odd = false;
            for w in link.path[..link.len].windows(2) {
                let (p, q) = (w[0], w[1]);
                let (d1, d2) = (orient(start, goal, p), orient(start, goal, q));
                let (d3, d4) = (orient(p, q, start), orient(p, q, goal));
                if [d1, d2, d3, d4].iter().any(|d| d.abs() < GRAZE) {
                    return false;
                }
                if (d1 > 0.0) != (d2 > 0.0) && (d3 > 0.0) != (d4 > 0.0) {
                    odd = !odd;
                }
            }
            adjacency[a].push((b, odd));
            adjacency[b].push((a, odd));
        }
        // a spanning forest by search, each blocker's parity the sum of its
        // tree path's from the root; a link off the tree closes the cycle of
        // its tree paths, whose parity is theirs and its own together
        let mut parity: Vec<Option<bool>> = vec![None; outside + 1];
        let mut stack = Vec::new();
        for root in 0..=outside {
            if parity[root].is_some() {
                continue;
            }
            parity[root] = Some(false);
            stack.push(root);
            while let Some(u) = stack.pop() {
                let pu = parity[u].unwrap_or(false);
                for &(v, odd) in &adjacency[u] {
                    match parity[v] {
                        None => {
                            parity[v] = Some(pu != odd);
                            stack.push(v);
                        }
                        Some(pv) => {
                            if (pu != odd) != pv {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    }
}

// Tests

#[cfg(test)]
mod tests {
    use super::*;
    use crate::field::parse_game_pack;

    /// Every validation lock reports contention separately from a changed
    /// slot. A retry baked for the recorded inputs remains usable afterward.
    #[test]
    fn slot_validation_retries_busy_slots_and_warm_sets() {
        use std::sync::Arc;
        let base = Arc::new(CornerSubgraph::default());
        let inputs = RetryInputs {
            words: vec![1],
            extras: vec![],
        };
        let held = [(Arc::clone(&base), inputs.clone())];
        let used = [(base.serial.0, RetryBakes::ARCS, None)];
        for slot in [&base.arcs, &base.walls, &base.outline] {
            let lock = slot.0.lock().unwrap();
            assert_eq!(slots_stand(&held, &used, &[]), Err(()));
            drop(lock);
        }
        {
            let _lock = base.wall_candidates.0.lock().unwrap();
            assert_eq!(
                slots_stand(
                    &held,
                    &[(base.serial.0, KeptSlot::WALL_CANDIDATES, None)],
                    &[]
                ),
                Err(())
            );
        }
        {
            let _lock = base.barriers.0.lock().unwrap();
            assert_eq!(
                slots_stand(&held, &[(base.serial.0, KeptSlot::BARRIERS, None)], &[]),
                Err(())
            );
        }
        let set = base.warm.set_for(inputs).unwrap();
        let arcs = base.arcs.offer(CornerSubgraph::default());
        set.arcs.keep(arcs);
        {
            let _lock = base.warm.0.lock().unwrap();
            assert_eq!(slots_stand(&held, &used, &[]), Err(()));
        }
        {
            let _lock = set.arcs.0.lock().unwrap();
            assert_eq!(slots_stand(&held, &used, &[]), Err(()));
        }
        assert_eq!(slots_stand(&held, &used, &[]), Ok(true));
        let other = [(
            base,
            RetryInputs {
                words: vec![2],
                extras: vec![],
            },
        )];
        assert_eq!(slots_stand(&other, &used, &[]), Ok(false));
    }

    /// an outline's overlap with a polygon passes over the polygon's
    /// corners outside the outline's band of heights; it answers as testing
    /// every corner does, for outlines across, inside and around grid and
    #[test]
    fn empty_retry_extensions_share_rows_and_bake_writers_never_block_readers() {
        use std::sync::Arc;
        let base = CornerSubgraph {
            corners: vec![Point2d::new(2.0, 2.0), Point2d::new(3.0, 2.0)],
            adjacency: Arc::new(vec![vec![(3, 1.0)], vec![(2, 1.0)]]),
            baked: 2,
            ..CornerSubgraph::default()
        };
        let inputs = RetryInputs {
            words: vec![1],
            extras: Vec::new(),
        };
        let warm = base.warm.set_for(inputs.clone()).unwrap();
        assert!(Arc::ptr_eq(
            &warm,
            &base.warm.set_for(inputs.clone()).unwrap()
        ));
        let at = Point2d::new(-1000.0, -1000.0);
        let bake = || {
            let plan = PlanSweep::new(at, at, &[], 0.4, None, &SweepHeading::Travel, &[], None);
            VisibilityGraph::bake_warm_retries(
                (&base, inputs.clone(), None),
                RetryBakes::ARCS,
                &[],
                0.4,
                &[],
                &[],
                &plan,
                &|| true,
            );
        };
        let writer = warm.baking.lock().unwrap();
        std::thread::scope(|scope| scope.spawn(bake).join().unwrap());
        assert!(warm.arcs.get().is_none());
        assert!(base.warm.find(|| inputs.clone()).is_some());
        drop(writer);
        bake();
        let arcs = warm.arcs.get().unwrap();
        assert!(Arc::ptr_eq(&arcs.adjacency, &base.adjacency));
        assert_eq!(arcs.baked, 2);
        assert!(!arcs.lazy);
        bake();
        assert!(Arc::ptr_eq(&arcs, &warm.arcs.get().unwrap()));
    }

    /// jittered polygons
    /// the field frame's rotation is the cosine and sine of a zero heading
    /// to the bit
    #[test]
    fn the_field_frame_rotation_is_a_zero_headings() {
        let (c, s) = field_frame_rotation();
        assert_eq!(c.to_bits(), 0.0f64.cos_p().to_bits());
        assert_eq!(s.to_bits(), 0.0f64.sin_p().to_bits());
    }

    #[test]
    fn outline_overlap_answers_as_testing_every_corner() {
        let every_corner = |poly: &[Point2d], vertices: &[Point2d]| {
            let shape = Shape::Polygon {
                vertices: vertices.to_vec(),
            };
            (0..poly.len()).any(|i| {
                crate::geometry::segment_crosses_shape(poly[i], poly[(i + 1) % poly.len()], &shape)
            }) || poly
                .iter()
                .any(|p| crate::geometry::point_in_shape(*p, &shape))
                || vertices.iter().any(|p| point_in_polygon(*p, poly))
        };
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut cases, mut hits, mut held) = (0, 0, 0);
        for round in 0..400 {
            let n = 3 + (next() * 40.0) as usize;
            let scale = if round % 3 == 0 { 0.1 } else { 1.0 };
            let vertices: Vec<Point2d> = (0..n)
                .map(|k| {
                    let angle = std::f64::consts::TAU * (k as f64 + 0.7 * next()) / n as f64;
                    let radius = scale * (1.0 + 2.0 * next());
                    let p = Point2d::new(5.0 + radius * angle.cos(), 5.0 + radius * angle.sin());
                    if round % 2 == 0 {
                        Point2d::new((p.x_m * 8.0).round() / 8.0, (p.y_m * 8.0).round() / 8.0)
                    } else {
                        p
                    }
                })
                .collect();
            let shape = Shape::Polygon {
                vertices: vertices.clone(),
            };
            for _ in 0..30 {
                let (w, h) = (0.125 * (1.0 + 8.0 * next()), 0.125 * (1.0 + 8.0 * next()));
                let at = Point2d::new(
                    ((5.0 + 8.0 * (next() - 0.5)) * 8.0).round() / 8.0,
                    ((5.0 + 8.0 * (next() - 0.5)) * 8.0).round() / 8.0,
                );
                let poly = [
                    Point2d::new(at.x_m - w, at.y_m - h),
                    Point2d::new(at.x_m + w, at.y_m - h),
                    Point2d::new(at.x_m + w, at.y_m + h),
                    Point2d::new(at.x_m - w, at.y_m + h),
                ];
                let expected = every_corner(&poly, &vertices);
                assert_eq!(
                    polygon_intersects_shape(&poly, &shape),
                    expected,
                    "{poly:?} {vertices:?}"
                );
                hits += usize::from(expected);
                held += usize::from(vertices.iter().all(|p| point_in_polygon(*p, &poly)));
                cases += 1;
            }
        }
        assert!(
            hits > cases / 5 && hits < cases * 4 / 5 && held > 20,
            "{hits} and {held} of {cases}"
        );
        // slivers inside a square outline at every height of it, its faces
        // included, each found by its corners alone
        let square = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(0.0, 1.0),
        ];
        for k in 0..=64 {
            let y = f64::from(k) / 64.0;
            let sliver = [
                Point2d::new(0.25, y),
                Point2d::new(0.75, y),
                Point2d::new(0.5, (y - 1.0 / 128.0).max(0.0)),
            ];
            let expected = every_corner(&square, &sliver);
            let shape = Shape::Polygon {
                vertices: sliver.to_vec(),
            };
            assert_eq!(
                polygon_intersects_shape(&square, &shape),
                expected,
                "{sliver:?}"
            );
        }
    }

    /// a node's outline made on first use from the outline's sort order is
    /// the run sorted whole: ties, signed zeros, near-duplicates and
    /// non-finite coordinates included
    #[test]
    fn a_node_outline_made_on_use_is_the_run_sorted_whole() {
        let mut state = 0x51a7_ed0d_u64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            state >> 11
        };
        let pool = [
            0.0,
            -0.0,
            0.44,
            -0.44,
            1e-10,
            -3e-10,
            2.0,
            f64::INFINITY,
            f64::NAN,
        ];
        let mut coord = move |spread: f64| {
            if next() % 4 == 0 {
                pool[(next() % pool.len() as u64) as usize]
            } else {
                ((next() % 4001) as f64 / 2000.0 - 1.0) * spread
            }
        };
        let (c, s) = field_frame_rotation();
        let mut want = Vec::new();
        for _ in 0..5_000 {
            let len = 2 + (coord(1.0).abs().min(1.0) * 40.0) as usize;
            let outline: Vec<Point2d> = (0..len)
                .map(|_| Point2d::new(coord(0.6), coord(0.6)))
                .collect();
            let nodes: Vec<Point2d> = (0..6)
                .map(|_| Point2d::new(coord(8.0), coord(8.0)))
                .collect();
            let outlines = NodeOutlines::of(&outline, &nodes);
            for (k, &node) in nodes.iter().enumerate().rev() {
                outlines.make(k);
                sorted_run(&outline, node, c, s, &mut want);
                let made = &outlines.vertices.borrow()[k * len..(k + 1) * len];
                let bits = |run: &[SortedVertex]| {
                    run.iter()
                        .map(|&(key, p)| (key, p.x_m.to_bits(), p.y_m.to_bits()))
                        .collect::<Vec<_>>()
                };
                assert_eq!(bits(made), bits(&want));
            }
        }
    }

    #[test]
    fn merged_sorted_outline_runs_hull_as_the_sorted_pair() {
        // two placements of one outline, each sorted on its own and merged,
        // give the hull the pair sorted together gives, bit for bit; ties,
        // signed zeros, near-duplicates and non-finite coordinates included.
        let mut state = 0x9e37_79b9_7f4a_7c15u64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            state >> 11
        };
        let pool = [
            0.0,
            -0.0,
            0.44,
            -0.44,
            1e-10,
            -3e-10,
            2.0,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NAN,
        ];
        let coord = |next: &mut dyn FnMut() -> u64, finite: bool| loop {
            let v = if next() % 3 == 0 {
                pool[(next() % pool.len() as u64) as usize]
            } else {
                (next() % 801) as f64 / 400.0 - 1.0
            };
            if !finite || v.is_finite() {
                return v;
            }
        };
        let (mut merged, mut hull, mut want, mut want_hull) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for case in 0..20_000 {
            let finite = case % 4 != 0;
            let len = 2 + (next() % 11) as usize;
            let outline: Vec<Point2d> = (0..len)
                .map(|_| Point2d::new(coord(&mut next, finite), coord(&mut next, finite)))
                .collect();
            let ends = [
                Point2d::new(coord(&mut next, finite), coord(&mut next, finite)),
                Point2d::new(coord(&mut next, finite), coord(&mut next, finite)),
            ];
            let (mut run_a, mut run_b) = (Vec::new(), Vec::new());
            let (c, s) = field_frame_rotation();
            sorted_run(&outline, ends[0], c, s, &mut run_a);
            sorted_run(&outline, ends[1], c, s, &mut run_b);
            merge_sorted_runs(&run_a, &run_b, &mut merged);
            crate::field::sorted_convex_hull_into(&mut merged, &mut hull);
            want.clear();
            for &end in &ends {
                want.extend(outline.iter().map(|&p| placed(p, end, c, s)));
            }
            crate::field::convex_hull_into(&mut want, &mut want_hull);
            let bits = |v: &[Point2d]| -> Vec<(u64, u64)> {
                v.iter()
                    .map(|p| (p.x_m.to_bits(), p.y_m.to_bits()))
                    .collect()
            };
            assert_eq!(bits(&hull), bits(&want_hull), "case {case}");
        }
    }

    /// a held or turning outline placed on a path that its [`Clearance`]
    /// reads as covering a vertex of the shape reads blocked in the hull
    /// test, the endpoint hull's and the certificate's, however near the
    /// margin the vertex stands, and one on a path it reads as apart from
    /// the shape reads clear: random outlines with and without an
    /// extension, against rectangles, circles and convex and concave
    /// polygons, two centers or four on paths that leave a vertex just
    /// inside or just outside one of the outline's sides or its inner disc,
    /// and paths just apart or just short of apart along a side or beside
    /// the path
    #[test]
    fn an_engulfed_vertex_is_read_blocked_by_the_hull_test() {
        let mut seed = 0x00c1_ea7a_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut engulfed, mut tried) = (0usize, 0usize);
        let (mut near, mut separated, mut apart_tried) = (0usize, 0usize, 0usize);
        for case in 0..400 {
            let half = 0.2 + 0.4 * next();
            let width = 0.2 + 0.4 * next();
            let footprint = RobotFootprint::new(
                vec![
                    Point2d::new(-half, -width),
                    Point2d::new(half, -width),
                    Point2d::new(half, width),
                    Point2d::new(-half, width),
                ],
                crate::field::RobotExtension {
                    front_m: if case % 3 == 0 {
                        0.1 + 0.3 * next()
                    } else {
                        0.0
                    },
                    ..crate::field::RobotExtension::none()
                },
            )
            .expect("footprint");
            let start = std::f64::consts::TAU * next();
            let sweep = if case % 2 == 0 {
                SweepHeading::Hold(start)
            } else {
                SweepHeading::Rotating {
                    start_rad: start,
                    targets_rad: vec![start + 3.0 * (next() - 0.5)],
                }
            };
            let (cx, cy) = (4.0 + 2.0 * next(), 3.0 + 2.0 * next());
            let shape = match case % 5 {
                0 => Shape::Rectangle {
                    min: Point2d::new(cx, cy),
                    max: Point2d::new(cx + 0.1 + 1.2 * next(), cy + 0.1 + 1.2 * next()),
                },
                1 | 2 => {
                    let n = 3 + (next() * 6.0) as usize;
                    let r = 0.2 + 0.6 * next();
                    let phase = std::f64::consts::TAU * next();
                    Shape::Polygon {
                        vertices: (0..n)
                            .map(|k| {
                                let a = phase + std::f64::consts::TAU * k as f64 / n as f64;
                                let r = if case % 5 == 2 && k % 2 == 1 {
                                    0.4 * r
                                } else {
                                    r
                                };
                                Point2d::new(cx + r * a.cos(), cy + r * a.sin())
                            })
                            .collect(),
                    }
                }
                3 => Shape::Circle {
                    center: Point2d::new(cx, cy),
                    radius_m: 0.05 + 0.5 * next(),
                },
                _ => {
                    let s = 0.5 + 0.7 * next();
                    let t = 0.1 + 0.3 * next();
                    Shape::Polygon {
                        vertices: [(0.0, 0.0), (s, 0.0), (s, t), (t, t), (t, s), (0.0, s)]
                            .iter()
                            .map(|&(x, y)| Point2d::new(cx + x, cy + y))
                            .collect(),
                    }
                }
            };
            let obstacle = Obstacle {
                shape: shape.clone(),
                ..wall_obstacle()
            };
            let ctx = SweepCtx::new(
                footprint.circumradius_m(),
                Some(&footprint),
                &sweep,
                &[&obstacle],
            );
            let clearance = ctx.clearance(&shape).expect("a field-frame outline");
            let mut hull = Vec::new();
            for trial in 0..400 {
                let count = if trial % 2 == 0 { 2 } else { 4 };
                let q = clearance.vertices[(next() * clearance.vertices.len() as f64) as usize];
                let (nx, ny, h) = clearance.sides[(next() * clearance.sides.len() as f64) as usize];
                let inside = h - ENGULF_M * [0.5, 0.999, 1.001, 2.0, 8.0][(next() * 5.0) as usize];
                let t = 0.4 * (next() - 0.5);
                // the outline point at `inside` along the side's normal
                let offset = Point2d::new(nx * inside - ny * t, ny * inside + nx * t);
                let center = Point2d::new(q.x_m - offset.x_m, q.y_m - offset.y_m);
                let (dx, dy) = (next() - 0.5, next() - 0.5);
                let centers: Vec<Point2d> = (0..count)
                    .map(|i| {
                        let along = [-1.0, 1.0, -0.3, 0.6][i] * next();
                        Point2d::new(center.x_m + along * dx, center.y_m + along * dy)
                    })
                    .collect();
                tried += 1;
                if clearance.engulfs(&centers) {
                    engulfed += 1;
                    ctx.placed_hull(&centers, &mut hull);
                    assert!(
                        polygon_intersects_shape(&hull, &shape),
                        "case {case}, trial {trial}: {centers:?} engulfing {q:?}"
                    );
                }
            }
            // a vertex a little nearer a center's path than the inner disc
            // reaches, and paths that stand just apart from the shape, or
            // just short of apart, along one of the outline's sides or
            // beside the path itself
            let radius = match &shape {
                Shape::Circle { radius_m, .. } => *radius_m,
                _ => 0.0,
            };
            for trial in 0..400 {
                let q = clearance.vertices[(next() * clearance.vertices.len() as f64) as usize];
                let gap = clearance.inner * [0.0, 0.5, 0.999][(next() * 3.0) as usize];
                let turn = std::f64::consts::TAU * next();
                let center = Point2d::new(q.x_m + gap * turn.cos(), q.y_m + gap * turn.sin());
                let (dx, dy) = (next() - 0.5, next() - 0.5);
                let centers = [center, Point2d::new(center.x_m + dx, center.y_m + dy)];
                if clearance.inner > 0.0 {
                    near += 1;
                    assert!(clearance.engulfs(&centers), "case {case}, trial {trial}");
                    ctx.placed_hull(&centers, &mut hull);
                    assert!(polygon_intersects_shape(&hull, &shape));
                }
                let gap = [0.5, 0.999, 1.001, 2.0, 1e3][(next() * 5.0) as usize] * SEPARATE_M;
                let (dx, dy) = (next() - 0.5, next() - 0.5);
                let least = |nx: f64, ny: f64| {
                    clearance
                        .vertices
                        .iter()
                        .map(|v| nx * v.x_m + ny * v.y_m)
                        .fold(f64::INFINITY, f64::min)
                        - radius
                };
                let t = 2.0 * (next() - 0.5);
                let centers = if trial % 2 == 0 {
                    // apart along a side, the path leaving it square or
                    // running along it
                    let (nx, ny, h) =
                        clearance.sides[(next() * clearance.sides.len() as f64) as usize];
                    let reach = least(nx, ny) - h - gap;
                    let c = Point2d::new(nx * reach - ny * t, ny * reach + nx * t);
                    let along = if next() < 0.5 { 0.0 } else { -next() };
                    [
                        c,
                        Point2d::new(c.x_m - ny * dx + nx * along, c.y_m + nx * dx + ny * along),
                    ]
                } else {
                    // apart beside the path, along its normal
                    let length = (dx * dx + dy * dy).sqrt();
                    let (nx, ny) = (-dy / length, dx / length);
                    let reach = clearance
                        .ring
                        .iter()
                        .map(|p| nx * p.x_m + ny * p.y_m)
                        .fold(f64::NEG_INFINITY, f64::max);
                    let off = least(nx, ny) - reach - gap;
                    let c = Point2d::new(nx * off + dx * t, ny * off + dy * t);
                    [c, Point2d::new(c.x_m + dx, c.y_m + dy)]
                };
                apart_tried += 1;
                if clearance.separates(&centers) {
                    separated += 1;
                    ctx.placed_hull(&centers, &mut hull);
                    assert!(
                        !polygon_intersects_shape(&hull, &shape),
                        "case {case}, trial {trial}: {centers:?} apart from {shape:?}"
                    );
                }
            }
        }
        assert!(
            engulfed > tried / 4 && engulfed < tried,
            "{engulfed} of {tried} engulfed"
        );
        assert!(
            near > 1_000 && separated > 1_000 && separated < apart_tried,
            "{near} covered from the inner disc, {separated} of {apart_tried} separated"
        );
    }

    /// a travel-aligned outline turned to face an edge and read as apart
    /// from a shape ([`SweepCtx::turned_apart`]) reads clear in the hull
    /// test of its placements at both ends: random outlines with and
    /// without an extension, against rectangles, circles and convex and
    /// concave polygons, on edges placed just apart or just short of apart
    /// along the edge's normal, and anywhere near the shape
    #[test]
    fn a_turned_outline_read_apart_is_read_clear_by_the_hull_test() {
        let mut seed = 0x7a2e_d0ffu64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut apart, mut tried) = (0usize, 0usize);
        for case in 0..300 {
            let half = 0.2 + 0.4 * next();
            let width = 0.2 + 0.4 * next();
            let footprint = RobotFootprint::new(
                vec![
                    Point2d::new(-half, -width),
                    Point2d::new(half, -width),
                    Point2d::new(half, width),
                    Point2d::new(-half, width),
                ],
                crate::field::RobotExtension {
                    front_m: if case % 3 == 0 {
                        0.1 + 0.3 * next()
                    } else {
                        0.0
                    },
                    ..crate::field::RobotExtension::none()
                },
            )
            .expect("footprint");
            let (cx, cy) = (4.0 + 2.0 * next(), 3.0 + 2.0 * next());
            let shape = match case % 4 {
                0 => Shape::Rectangle {
                    min: Point2d::new(cx, cy),
                    max: Point2d::new(cx + 0.1 + 1.2 * next(), cy + 0.1 + 1.2 * next()),
                },
                1 => Shape::Circle {
                    center: Point2d::new(cx, cy),
                    radius_m: 0.05 + 0.5 * next(),
                },
                _ => {
                    let n = 3 + (next() * 6.0) as usize;
                    let r = 0.2 + 0.6 * next();
                    let phase = std::f64::consts::TAU * next();
                    Shape::Polygon {
                        vertices: (0..n)
                            .map(|k| {
                                let a = phase + std::f64::consts::TAU * k as f64 / n as f64;
                                let r = if case % 4 == 3 && k % 2 == 1 {
                                    0.4 * r
                                } else {
                                    r
                                };
                                Point2d::new(cx + r * a.cos(), cy + r * a.sin())
                            })
                            .collect(),
                    }
                }
            };
            let obstacle = Obstacle {
                shape: shape.clone(),
                ..wall_obstacle()
            };
            let ctx = SweepCtx::new(
                footprint.circumradius_m(),
                Some(&footprint),
                &SweepHeading::Travel,
                &[&obstacle],
            );
            let ClearanceModel::Swept { outline, .. } = &ctx.model else {
                panic!("a footprint sweeps its outline");
            };
            let (_, low, high) = *ctx.turning_hull().expect("a travel-aligned outline");
            for trial in 0..200 {
                let heading = std::f64::consts::TAU * next();
                let length = 0.05 + 2.0 * next();
                let (dx, dy) = (length * heading.cos(), length * heading.sin());
                let a = if trial % 2 == 0 {
                    // just apart, or just short of it, beside the edge
                    let (s, c) = dy.atan2_p(dx).sin_cos_p();
                    let (least, _) = shape_extent_along(&shape, (-s, c)).expect("an extent");
                    let gap = [0.5, 0.999, 1.001, 2.0, 1e3][(next() * 5.0) as usize] * SEPARATE_M;
                    let off = least - high - gap;
                    let t = 2.0 * (next() - 0.5);
                    Point2d::new(-s * off + c * t, c * off + s * t)
                } else {
                    Point2d::new(cx + 3.0 * (next() - 0.5), cy + 3.0 * (next() - 0.5))
                };
                let b = Point2d::new(a.x_m + dx, a.y_m + dy);
                let (s, c) = (b.y_m - a.y_m).atan2_p(b.x_m - a.x_m).sin_cos_p();
                tried += 1;
                if ctx.turned_apart(&shape, a, b, c, s) {
                    apart += 1;
                    let placed_points: Vec<Point2d> = [a, b]
                        .iter()
                        .flat_map(|&center| outline.iter().map(move |&p| placed(p, center, c, s)))
                        .collect();
                    let hull = crate::field::convex_hull(placed_points);
                    assert!(
                        !polygon_intersects_shape(&hull, &shape),
                        "case {case}, trial {trial}: {a:?} -> {b:?} apart from {shape:?}, \
                         outline reaching {low} to {high}"
                    );
                }
            }
        }
        assert!(
            apart > tried / 4 && apart < tried,
            "{apart} of {tried} apart"
        );
    }

    /// near 1e8 m the separation certificate's 10 nm margin is below the
    /// rounding of a projection, and a rectangle's corner strictly inside
    /// the swept hull of a held diamond would read apart; outside the
    /// certificates' domain the hull test decides, and reads it blocked
    #[test]
    fn far_from_the_field_the_hull_test_decides_separation() {
        let footprint = RobotFootprint::new(
            vec![
                Point2d::new(-0.6, 0.0),
                Point2d::new(0.0, -0.6),
                Point2d::new(0.6, 0.0),
                Point2d::new(0.0, 0.6),
            ],
            crate::field::RobotExtension::none(),
        )
        .expect("footprint");
        let shape = Shape::Rectangle {
            min: Point2d::new(99999976.59999989, 99999976.0),
            max: Point2d::new(99999976.69999988, 99999976.1),
        };
        let obstacle = Obstacle {
            shape: shape.clone(),
            ..wall_obstacle()
        };
        let ctx = SweepCtx::new(
            footprint.circumradius_m(),
            Some(&footprint),
            &SweepHeading::Hold(0.0),
            &[&obstacle],
        );
        let k = 99999976.0;
        let centers = [
            Point2d::new(k - 2.0, k + 2.0),
            Point2d::new(k + 2.0, k - 2.0),
        ];
        let clearance = ctx.clearance(&shape).expect("a field-frame outline");
        assert!(!clearance.separates(&centers));
        let mut hull = Vec::new();
        ctx.placed_hull(&centers, &mut hull);
        assert!(polygon_intersects_shape(&hull, &shape));
        assert_eq!(ctx.hull_meets(0, &shape, &centers), None);
    }

    /// a path of 2.5e-162 m, whose squared length underflows: its normal
    /// is not read from the squares, and a circle the held square's
    /// placements overlap by 5 cm is not read apart from them
    #[test]
    fn a_path_too_short_to_square_gives_no_normal() {
        let footprint = RobotFootprint::new(
            vec![
                Point2d::new(-0.5, -0.5),
                Point2d::new(0.5, -0.5),
                Point2d::new(0.5, 0.5),
                Point2d::new(-0.5, 0.5),
            ],
            crate::field::RobotExtension::none(),
        )
        .expect("footprint");
        let shape = Shape::Circle {
            center: Point2d::new(0.0, 1.45),
            radius_m: 1.0,
        };
        let obstacle = Obstacle {
            shape: shape.clone(),
            ..wall_obstacle()
        };
        let ctx = SweepCtx::new(
            footprint.circumradius_m(),
            Some(&footprint),
            &SweepHeading::Hold(0.0),
            &[&obstacle],
        );
        let centers = [Point2d::new(0.0, 0.0), Point2d::new(2.5e-162, 0.0)];
        let clearance = ctx.clearance(&shape).expect("a clearance");
        assert!(!clearance.separates(&centers));
        let mut hull = Vec::new();
        ctx.placed_hull(&centers, &mut hull);
        assert!(polygon_intersects_shape(&hull, &shape));
        assert_ne!(ctx.hull_meets(0, &shape, &centers), Some(false));
        assert!(!unit_normal(0.0, 1.1247));
        assert!(unit_normal(0.6, 0.8));
    }

    /// a sliver footprint 1 um by 5 nm, at 11 m from its center, whose
    /// skinned outline's rounded area has the wrong sign: wound by the
    /// exact sign its sides' normals point out, and a circle whose center
    /// lies inside the hull of its placements 2 um apart, though outside
    /// both, is not read apart from it
    #[test]
    fn a_sliver_footprint_is_wound_by_its_exact_area() {
        let footprint = RobotFootprint::new(
            vec![
                Point2d::new(10.8, 11.4),
                Point2d::new(10.800001, 11.4),
                Point2d::new(10.800001, 11.400000005),
                Point2d::new(10.8, 11.400000005),
            ],
            crate::field::RobotExtension::none(),
        )
        .expect("footprint");
        let shape = Shape::Circle {
            center: Point2d::new(10.800000431225534, 11.399999929904734),
            radius_m: 1e-10,
        };
        let obstacle = Obstacle {
            shape: shape.clone(),
            ..wall_obstacle()
        };
        let ctx = SweepCtx::new(
            footprint.circumradius_m(),
            Some(&footprint),
            &SweepHeading::Hold(0.0),
            &[&obstacle],
        );
        let ClearanceModel::Swept { outline, .. } = &ctx.model else {
            panic!("a footprint sweeps its outline");
        };
        let hull = ctx.field_frame_hull().expect("a field-frame outline");
        assert!(sides_bound(&hull.sides, outline));
        let centers = [Point2d::new(0.0, -1e-6), Point2d::new(0.0, 1e-6)];
        let clearance = ctx.clearance(&shape).expect("a clearance");
        assert!(!clearance.separates(&centers));
        let mut placed_hull = Vec::new();
        ctx.placed_hull(&centers, &mut placed_hull);
        assert!(polygon_intersects_shape(&placed_hull, &shape));
        assert_ne!(ctx.hull_meets(0, &shape, &centers), Some(false));
        // a ring wound the wrong way bounds nothing, and its sides certify
        // nothing either
        let mut reversed = hull.ring.clone();
        reversed.reverse();
        assert!(!sides_bound(&ring_sides(&reversed), outline));
    }

    /// a point-mode edge from (2, 2) to (3, 2), a metre short of a polygon
    /// whose near face rises from 2 + 0.9e-9 m to 2 + 2.1e-9 m along the
    /// edge's line, clears it by its 0.45 m radius: the face's ends lie
    /// within a 1e-9 cross product of the edge's line but a metre beyond its
    /// end, and the predicate reads the segments apart
    #[test]
    fn an_edge_short_of_a_face_on_its_line_is_admitted() {
        let poly = circle_test_obstacle(Shape::Polygon {
            vertices: vec![
                Point2d::new(4.0, 2.0 + 0.9e-9),
                Point2d::new(5.0, 2.0 + 2.1e-9),
                Point2d::new(5.0, 3.0),
                Point2d::new(4.0, 3.0),
            ],
        });
        assert!(swept_circle_clear(
            Point2d::new(2.0, 2.0),
            Point2d::new(3.0, 2.0),
            &[&poly],
            0.45,
            &[],
            &[],
            &[],
            &[],
            false,
            None,
        ));
        assert!(circle_compare_reference(
            Point2d::new(2.0, 2.0),
            Point2d::new(3.0, 2.0),
            &[&poly],
            0.45,
            &[],
            &[],
            &[],
            &[]
        ));
    }

    #[test]
    fn a_placed_outlines_hull_is_the_hull_of_every_placed_point() {
        // placed_hull's runs, sorted and merged, give the hull of every
        // placement sorted at once, bit for bit: one to five centers,
        // outlines of 1 to 40 vertices (whole sorts up to
        // PLACED_HULL_SORT_MAX, merged runs past it), with ties, signed
        // zeros, near-duplicates and non-finite coordinates.
        let mut state = 0x2545_f491_4f6c_dd1du64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            state >> 11
        };
        let pool = [
            0.0,
            -0.0,
            0.44,
            -0.44,
            1e-10,
            -3e-10,
            2.0,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NAN,
        ];
        let coord = |next: &mut dyn FnMut() -> u64, finite: bool| loop {
            let v = if next() % 3 == 0 {
                pool[(next() % pool.len() as u64) as usize]
            } else {
                (next() % 801) as f64 / 400.0 - 1.0
            };
            if !finite || v.is_finite() {
                return v;
            }
        };
        let bits = |v: &[Point2d]| -> Vec<(u64, u64)> {
            v.iter()
                .map(|p| (p.x_m.to_bits(), p.y_m.to_bits()))
                .collect()
        };
        let mut ctx = SweepCtx::new(
            0.6,
            Some(&square_footprint(0.4)),
            &SweepHeading::Hold(0.0),
            &[],
        );
        let (mut hull, mut want, mut want_hull) = (Vec::new(), Vec::new(), Vec::new());
        let mut merged_cases = 0;
        for case in 0..20_000 {
            let finite = case % 4 != 0;
            let len = 1 + (next() % 40) as usize;
            let outline: Vec<Point2d> = (0..len)
                .map(|_| Point2d::new(coord(&mut next, finite), coord(&mut next, finite)))
                .collect();
            let centers: Vec<Point2d> = (0..1 + next() % 5)
                .map(|_| Point2d::new(coord(&mut next, finite), coord(&mut next, finite)))
                .collect();
            if len > PLACED_HULL_SORT_MAX && centers.len() * len > 3 {
                merged_cases += 1;
            }
            ctx.model = ClearanceModel::Swept {
                outline: outline.clone(),
                bounds: (Point2d::new(-1.0, -1.0), Point2d::new(1.0, 1.0)),
                travel_aligned: false,
                circumradius_m: 1.0,
            };
            ctx.outline_order = std::cell::OnceCell::new();
            ctx.placed_hull(&centers, &mut hull);
            let (c, s) = (0.0f64.cos(), 0.0f64.sin());
            want.clear();
            for &center in &centers {
                want.extend(outline.iter().map(|&p| placed(p, center, c, s)));
            }
            crate::field::convex_hull_into(&mut want, &mut want_hull);
            assert_eq!(bits(&hull), bits(&want_hull), "case {case}");
        }
        assert!(merged_cases > 10_000, "{merged_cases} cases merged runs");
    }

    #[test]
    fn circle_broad_phase_skips_distant_obstacle_distance_tests() {
        let pack = tiny_pack_with_one_obstacle();
        let obstacles = [&pack.obstacles[0]];
        let ctx = SweepCtx::new(0.45, None, &SweepHeading::Travel, &obstacles);
        CIRCLE_DISTANCE_TESTS.with(|count| count.set(0));
        assert!(line_of_sight_with_escape(
            Point2d::new(1.0, 1.0),
            Point2d::new(8.0, 1.0),
            &obstacles,
            &ctx,
            &[],
            &[],
            &[],
            &[],
        ));
        assert_eq!(CIRCLE_DISTANCE_TESTS.with(|count| count.get()), 0);
        CIRCLE_DISTANCE_TESTS.with(|count| count.set(0));
        assert!(swept_circle_clear(
            Point2d::new(1.0, 1.0),
            Point2d::new(8.0, 1.0),
            &obstacles,
            0.45,
            &[],
            &[],
            &[],
            &[],
            false,
            None,
        ));
        assert_eq!(CIRCLE_DISTANCE_TESTS.with(|count| count.get()), 1);
    }

    #[allow(clippy::too_many_arguments)]
    fn circle_compare_reference(
        a: Point2d,
        b: Point2d,
        obstacles: &[&Obstacle],
        radius: f64,
        exempt_a: &[usize],
        exempt_b: &[usize],
        inside_a: &[usize],
        inside_b: &[usize],
    ) -> bool {
        let ctx = SweepCtx::new(radius, None, &SweepHeading::Travel, obstacles);
        let reference = swept_circle_clear(
            a, b, obstacles, radius, exempt_a, exempt_b, inside_a, inside_b, false, None,
        );
        let actual = line_of_sight_with_escape(
            a, b, obstacles, &ctx, exempt_a, exempt_b, inside_a, inside_b,
        );
        assert_eq!(actual, reference, "{a:?} -> {b:?}, radius={radius:?}");
        actual
    }

    fn circle_test_obstacle(shape: Shape) -> Obstacle {
        Obstacle {
            id: "shape".into(),
            shape,
            alliance: Alliance::Neutral,
            note: None,
        }
    }

    fn adjacent_float(value: f64, up: bool) -> f64 {
        if value.is_nan() || (up && value == f64::INFINITY) || (!up && value == f64::NEG_INFINITY) {
            return value;
        }
        if value == 0.0 {
            return f64::from_bits(if up { 1 } else { (1u64 << 63) | 1 });
        }
        f64::from_bits(if value.is_sign_positive() == up {
            value.to_bits() + 1
        } else {
            value.to_bits() - 1
        })
    }

    #[test]
    fn circle_broad_phase_and_predicate_read_separated_near_collinear_segments_clear() {
        // these segments lie a metre apart with each one's far end within
        // a few nanometres of the other's line; the crossing predicate
        // reads them apart, and the distance broad phase agrees with the
        // full test
        let c = Point2d::new(2.0, 0.9e-9);
        let d = Point2d::new(3.0, 2.1e-9);
        assert!(!segments_intersect(
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            c,
            d
        ));
        let rect = circle_test_obstacle(Shape::Rectangle {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(1.0, 1.0),
        });
        assert!(circle_cull_shape_safe(&rect.shape));
        assert!(circle_bounds_disjoint(
            c,
            d,
            0.45,
            crate::field::shape_aabb(&rect.shape)
        ));
        assert!(circle_compare_reference(
            c,
            d,
            &[&rect],
            0.45,
            &[],
            &[],
            &[],
            &[]
        ));
        let poly = circle_test_obstacle(Shape::Polygon {
            vertices: vec![c, d, Point2d::new(3.0, 1.0), Point2d::new(2.0, 1.0)],
        });
        assert!(circle_compare_reference(
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            &[&poly],
            0.45,
            &[],
            &[],
            &[],
            &[],
        ));
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(1.0, -1.2e-9);
        let rect = circle_test_obstacle(Shape::Rectangle {
            min: Point2d::new(2.0, -1.5e-9),
            max: Point2d::new(3.0, 1.0),
        });
        assert!(circle_cull_shape_safe(&rect.shape));
        assert!(circle_bounds_disjoint(
            a,
            b,
            0.3,
            crate::field::shape_aabb(&rect.shape)
        ));
        assert!(circle_compare_reference(
            a,
            b,
            &[&rect],
            0.3,
            &[],
            &[],
            &[],
            &[]
        ));
    }

    #[test]
    fn circle_broad_phase_keeps_polygon_and_unsafe_shape_distance_work() {
        let p = Point2d::new;
        let shapes = vec![
            Shape::Polygon {
                vertices: vec![p(4.0, 4.0), p(6.0, 4.0), p(6.0, 6.0), p(4.0, 6.0)],
            },
            Shape::Polygon {
                vertices: vec![p(4.0, 4.0), p(f64::NAN, 4.0), p(6.0, 6.0), p(4.0, 6.0)],
            },
            Shape::Polygon { vertices: vec![] },
            Shape::Polygon {
                vertices: vec![p(4.0, 4.0)],
            },
            Shape::Polygon {
                vertices: vec![p(4.0, 4.0), p(6.0, 6.0), p(6.0, 4.0), p(4.0, 6.0)],
            },
            Shape::Rectangle {
                min: p(6.0, 6.0),
                max: p(4.0, 4.0),
            },
            Shape::Rectangle {
                min: p(4.0, 4.0),
                max: p(4.0, 6.0),
            },
            Shape::Rectangle {
                min: p(f64::NAN, 4.0),
                max: p(6.0, 6.0),
            },
            Shape::Rectangle {
                min: p(4.0, 4.0),
                max: p(f64::INFINITY, 6.0),
            },
            Shape::Rectangle {
                min: p(4.0, 4.0),
                max: p(4.0000001, 6.0),
            },
            Shape::Rectangle {
                min: p(1e200, 1e200),
                max: p(2e200, 2e200),
            },
            Shape::Circle {
                center: p(5.0, 5.0),
                radius_m: -1.0,
            },
            Shape::Circle {
                center: p(5.0, 5.0),
                radius_m: 0.0,
            },
            Shape::Circle {
                center: p(5.0, 5.0),
                radius_m: f64::NAN,
            },
            Shape::Circle {
                center: p(5.0, 5.0),
                radius_m: f64::INFINITY,
            },
            Shape::Circle {
                center: p(f64::NAN, 5.0),
                radius_m: 1.0,
            },
            Shape::Circle {
                center: p(1e200, 5.0),
                radius_m: 1.0,
            },
        ];
        for shape in shapes {
            assert!(!circle_cull_shape_safe(&shape), "{shape:?}");
            let obstacle = circle_test_obstacle(shape);
            let ctx = SweepCtx::new(0.45, None, &SweepHeading::Travel, &[&obstacle]);
            assert_eq!(
                ctx.aabbs,
                vec![(
                    p(f64::NEG_INFINITY, f64::NEG_INFINITY),
                    p(f64::INFINITY, f64::INFINITY),
                )]
            );
            circle_compare_reference(
                p(1.0, 1.0),
                p(8.0, 1.0),
                &[&obstacle],
                0.45,
                &[],
                &[],
                &[],
                &[],
            );
        }
    }

    #[test]
    fn circle_broad_phase_preserves_contact_special_inputs_and_escape() {
        let p = Point2d::new;
        let shapes = [
            Shape::Rectangle {
                min: p(4.0, 4.0),
                max: p(6.0, 6.0),
            },
            Shape::Circle {
                center: p(5.0, 5.0),
                radius_m: 1.0,
            },
        ];
        let radii = [
            0.0,
            -0.0,
            -0.45,
            1e-6,
            1e-3,
            0.45,
            2.0,
            128.0,
            129.0,
            f64::NAN,
            f64::INFINITY,
        ];
        for shape in shapes {
            let obstacle = circle_test_obstacle(shape);
            for radius in radii {
                let contact = 4.0 - radius;
                for y in [
                    contact,
                    adjacent_float(contact, true),
                    adjacent_float(contact, false),
                    contact + 1e-9,
                    contact - 1e-9,
                    f64::NAN,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    1e200,
                ] {
                    circle_compare_reference(
                        p(1.0, y),
                        p(8.0, y),
                        &[&obstacle],
                        radius,
                        &[],
                        &[],
                        &[],
                        &[],
                    );
                }
                for (a, b) in [
                    (p(1.0, 1.0), p(1.0, 1.0)),
                    (p(1.0, 1.0), p(1.0 + 1e-6, 1.0)),
                    (p(-128.0, 1.0), p(128.0, 1.0)),
                    (p(-129.0, 1.0), p(129.0, 1.0)),
                ] {
                    circle_compare_reference(a, b, &[&obstacle], radius, &[], &[], &[], &[]);
                }
            }
            for (a, b) in [
                (p(5.0, 5.0), p(8.0, 5.0)),
                (p(8.0, 5.0), p(5.0, 5.0)),
                (p(5.0, 5.0), p(5.5, 5.0)),
                (p(1.0, 1.0), p(8.0, 1.0)),
            ] {
                for mask in 0..16 {
                    let list = |bit| {
                        if mask & bit != 0 {
                            &[0usize][..]
                        } else {
                            &[][..]
                        }
                    };
                    circle_compare_reference(
                        a,
                        b,
                        &[&obstacle],
                        0.45,
                        list(1),
                        list(2),
                        list(4),
                        list(8),
                    );
                }
            }
        }
    }

    #[test]
    fn circle_broad_phase_matches_seeded_shipped_pack_edges() {
        let pack =
            parse_game_pack(include_str!("../../../assets/fields/rebuilt-2026.toml")).unwrap();
        let (obstacles, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let mut seed = 42u64;
        for i in 0..10_000 {
            let mut next = || {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                (seed >> 11) as f64 / (1u64 << 53) as f64
            };
            let a = Point2d::new(next() * 18.0 - 1.0, next() * 10.0 - 1.0);
            let b = Point2d::new(next() * 18.0 - 1.0, next() * 10.0 - 1.0);
            let radius = [0.001, 0.1, 0.45, 1.0][i % 4];
            let ea = endpoint_escape_set(a, &obstacles, radius);
            let eb = endpoint_escape_set(b, &obstacles, radius);
            circle_compare_reference(a, b, &obstacles, radius, &ea, &eb, &[], &[]);
        }
    }

    /// a fresh tiny test pack with one rectangular obstacle in the middle
    /// of the field. Used by several tests.
    fn tiny_pack_with_one_obstacle() -> GamePack {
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

    /// same field with no obstacles.
    fn tiny_pack_empty() -> GamePack {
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
    fn empty_field_has_direct_edge_start_to_end() {
        // with nothing in the way, the start and end should see each other
        // directly and the graph should have exactly one edge.
        let pack = tiny_pack_empty();
        let start = Point2d::new(1.0, 1.0);
        let end = Point2d::new(9.0, 9.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.0, 0, &[]);

        assert_eq!(graph.len(), 2); // just start and end
        assert!(graph.has_edge(0, 1));
        assert!(graph.has_edge(1, 0)); // edges are bidirectional
    }

    #[test]
    fn obstacle_in_the_way_blocks_direct_edge() {
        // start on one side, end on the other, obstacle blocks direct line.
        let pack = tiny_pack_with_one_obstacle();
        let start = Point2d::new(2.0, 5.0);
        let end = Point2d::new(8.0, 5.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.0, 0, &[]);

        // start and end should not have a direct edge (the rect blocks it).
        assert!(!graph.has_edge(0, 1));
    }

    #[test]
    fn obstacle_not_in_the_way_allows_direct_edge() {
        // same obstacle, but start and end are on the same side of it.
        let pack = tiny_pack_with_one_obstacle();
        let start = Point2d::new(1.0, 1.0);
        let end = Point2d::new(3.0, 3.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.0, 0, &[]);

        assert!(graph.has_edge(0, 1));
    }

    #[test]
    fn rectangle_produces_four_corner_nodes() {
        // start + end + 4 rectangle corners = 6 nodes.
        let pack = tiny_pack_with_one_obstacle();
        let start = Point2d::new(1.0, 1.0);
        let end = Point2d::new(9.0, 9.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.0, 0, &[]);

        assert_eq!(graph.len(), 6);
    }

    #[test]
    fn corner_nodes_are_inflated_outward() {
        // with robot_radius = 0.5 and the rect at (4..6, 4..6), the inflated
        // corners should be outside the original rect.
        let pack = tiny_pack_with_one_obstacle();
        let start = Point2d::new(0.5, 0.5);
        let end = Point2d::new(9.5, 9.5);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.5, 0, &[]);

        // skip start (0) and end (1); check the four corners.
        for i in 2..graph.len() {
            let node = graph.node(i);
            // each corner should be outside the rect [4, 6] x [4, 6].
            let inside_x = node.x_m >= 4.0 && node.x_m <= 6.0;
            let inside_y = node.y_m >= 4.0 && node.y_m <= 6.0;
            let inside = inside_x && inside_y;
            assert!(
                !inside,
                "corner node {:?} at index {} is still inside the obstacle",
                node, i
            );
        }
    }

    /// a vertex partway along a straight edge has no bisector; its node goes
    /// the radius off the edge on the outside, whichever way the polygon is
    /// wound.
    #[test]
    fn a_straight_edge_vertex_inflates_outward_in_either_winding() {
        let p = Point2d::new;
        let ccw = vec![
            p(0.0, 0.0),
            p(1.0, 0.0),
            p(2.0, 0.0),
            p(2.0, 2.0),
            p(0.0, 2.0),
        ];
        let cw: Vec<Point2d> = ccw.iter().rev().copied().collect();
        for (ring, straight) in [(ccw, 1), (cw, 3)] {
            let mut nodes = Vec::new();
            append_inflated_corners(
                &Shape::Polygon {
                    vertices: ring.clone(),
                },
                0.45,
                &mut nodes,
            );
            assert_eq!(ring[straight], p(1.0, 0.0));
            let node = nodes[straight];
            assert!(
                (node.x_m - 1.0).abs() < 1e-12 && (node.y_m + 0.45).abs() < 1e-12,
                "{ring:?}: the straight-edge vertex inflated to {node:?}"
            );
        }
    }

    #[test]
    fn start_and_end_indices_are_always_0_and_1() {
        let pack = tiny_pack_with_one_obstacle();
        let start = Point2d::new(1.0, 1.0);
        let end = Point2d::new(9.0, 9.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.1, 0, &[]);

        assert_eq!(graph.start_index(), 0);
        assert_eq!(graph.end_index(), 1);
        assert_eq!(graph.node(0), start);
        assert_eq!(graph.node(1), end);
    }

    #[test]
    fn when_direct_blocked_path_exists_through_graph() {
        // start on one side, end on the other, obstacle blocks direct.
        // the graph should still be connected: start and end should each
        // reach at least one corner, and there should be some path from
        // start's corner-neighbors to end's corner-neighbors.
        //
        // which corner bridges the two depends on the geometry: with a small
        // robot radius and a compact rectangle the path may run
        // corner -> corner -> end rather than corner -> end directly. The
        // assertion is connectivity, which is what the search in the next
        // module needs.
        let pack = tiny_pack_with_one_obstacle();
        let start = Point2d::new(2.0, 5.0);
        let end = Point2d::new(8.0, 5.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.1, 0, &[]);

        // start must reach at least one corner node.
        let start_neighbors = graph.neighbors(0);
        let start_reaches_corner = start_neighbors.iter().any(|(idx, _)| *idx >= 2);
        assert!(
            start_reaches_corner,
            "start node should see at least one corner"
        );

        // end must reach at least one corner node.
        let end_neighbors = graph.neighbors(1);
        let end_reaches_corner = end_neighbors.iter().any(|(idx, _)| *idx >= 2);
        assert!(
            end_reaches_corner,
            "end node should see at least one corner"
        );

        // and there must be some path between them through the graph; a BFS
        // from the start answers that.
        let mut visited = vec![false; graph.len()];
        let mut queue = vec![0];
        visited[0] = true;
        while let Some(node) = queue.pop() {
            for (neighbor, _) in graph.neighbors(node) {
                if !visited[*neighbor] {
                    visited[*neighbor] = true;
                    queue.push(*neighbor);
                }
            }
        }
        assert!(
            visited[1],
            "end node is not reachable from start node through the graph"
        );
    }

    #[test]
    fn edges_are_symmetric() {
        // if A has an edge to B, B has an edge to A with the same weight.
        let pack = tiny_pack_with_one_obstacle();
        let start = Point2d::new(1.0, 1.0);
        let end = Point2d::new(9.0, 9.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.1, 0, &[]);

        for i in 0..graph.len() {
            for (j, weight_ij) in graph.neighbors(i) {
                // Find the back-edge
                let back = graph
                    .neighbors(*j)
                    .iter()
                    .find(|(k, _)| *k == i)
                    .expect("missing back-edge");
                assert!((back.1 - weight_ij).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn edge_weights_are_euclidean_distance() {
        let pack = tiny_pack_empty();
        let start = Point2d::new(0.0, 0.0);
        let end = Point2d::new(3.0, 4.0);
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.0, 0, &[]);

        let (_, weight) = graph.neighbors(0)[0];
        assert!((weight - 5.0).abs() < 1e-9);
    }

    #[test]
    fn circle_obstacle_produces_a_ring_of_nodes() {
        // circle obstacles get approximated as a ring of 12 points (sized by the
        // secant of the half-angle so the chords between nodes stay outside the
        // clearance radius). Expected: 2 (start/end) + 12 (circle) = 14 nodes.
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
        let graph = VisibilityGraph::build(
            &pack,
            Point2d::new(1.0, 1.0),
            Point2d::new(9.0, 9.0),
            Alliance::Neutral,
            0.1,
            0,
            &[],
        );
        assert_eq!(graph.len(), 14);
    }

    #[test]
    fn circle_node_chords_clear_the_robot_clearance() {
        // Regression: the ring nodes are sized so the chords between adjacent
        // nodes (which the planned path actually travels) stay outside the
        // clearance radius (obstacle_radius + robot_radius). A ring placed
        // exactly at the clearance radius would let each chord cut inside it and
        // the robot would clip the obstacle.
        let center = Point2d::new(5.0, 5.0);
        let obs_r = 0.5;
        let robot_r = 0.5;
        let clearance = Shape::Circle {
            center,
            radius_m: obs_r + robot_r,
        };

        let mut nodes = Vec::new();
        append_inflated_corners(
            &Shape::Circle {
                center,
                radius_m: obs_r,
            },
            robot_r,
            &mut nodes,
        );

        let n = nodes.len();
        assert!(n >= 8, "circle is approximated by a ring of nodes");
        for i in 0..n {
            let a = nodes[i];
            let b = nodes[(i + 1) % n];
            assert!(
                !crate::geometry::segment_crosses_shape(a, b, &clearance),
                "chord between adjacent circle nodes must not cut inside the clearance radius",
            );
        }
    }

    #[test]
    fn physical_obstacles_active_for_both_alliances() {
        // §5.1: physical structures are always active regardless of the planning
        // alliance (the blue obstacle physically exists for a red robot too), so
        // a blue-authored obstacle blocks the direct edge for both alliances.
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
id = "blueThing"
type = "rectangle"
minM = [4.0, 4.0]
maxM = [6.0, 6.0]
alliance = "blue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [5.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        let start = Point2d::new(2.0, 5.0);
        let end = Point2d::new(8.0, 5.0);

        // Blue: obstacle applies, direct edge blocked.
        let blue_graph = VisibilityGraph::build(&pack, start, end, Alliance::Blue, 0.0, 0, &[]);
        assert!(!blue_graph.has_edge(0, 1));

        // Red: the same physical obstacle still exists => direct edge blocked too.
        let red_graph = VisibilityGraph::build(&pack, start, end, Alliance::Red, 0.0, 0, &[]);
        assert!(!red_graph.has_edge(0, 1));
    }

    #[test]
    fn build_from_obstacles_isolates_out_of_region_endpoint() {
        use crate::field::KeepIn;
        // the obstacle-list builder must gate edges on keep-in exactly like
        // build_keep_in: the start node is retained even when it sits outside the
        // region (so a path could terminate there), but every edge touching it
        // must be dropped, or the planner routes out of bounds. An out-of-region
        // start is therefore isolated.
        let region = [KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(3.0, 3.0),
        }];
        let graph = VisibilityGraph::build_from_obstacles(
            Point2d::new(5.0, 5.0), // start: outside the region
            Point2d::new(1.5, 1.5), // end: inside the region
            &[],                    // no hard obstacles
            0.0,                    // robot radius
            &region,
        );
        assert!(
            graph.neighbors(graph.start_index()).is_empty(),
            "an out-of-keep-in start must be isolated in build_from_obstacles, \
             else Dijkstra plans a route that leaves the region"
        );
    }

    #[test]
    fn build_from_obstacles_connects_in_region_endpoints() {
        use crate::field::KeepIn;
        // Guard against over-gating: two endpoints both inside the region must
        // still connect through the (convex) keep-in area.
        let region = [KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(10.0, 10.0),
        }];
        let graph = VisibilityGraph::build_from_obstacles(
            Point2d::new(1.0, 1.0),
            Point2d::new(8.0, 8.0),
            &[],
            0.0,
            &region,
        );
        assert!(
            !graph.neighbors(graph.start_index()).is_empty(),
            "two in-region endpoints must still connect"
        );
    }

    /// keep-in boundary endpoints are admitted by center; sweep and corner
    /// clearance still use the footprint. The 2026-08-21 stress run measured
    /// full-footprint admission rejecting east-edge insets of 0.00 and 0.40 m,
    /// while 0.45 m passed: half the length of its 0.90 x 0.86 m robot.
    #[test]
    fn a_goal_on_the_keep_in_boundary_keeps_its_edges() {
        use crate::field::KeepIn;
        let region = [KeepIn::Rect {
            min: Point2d::new(5.50, 2.00),
            max: Point2d::new(9.00, 6.00),
        }];
        let fp = square_footprint(0.45);
        let start = Point2d::new(6.50, 4.03);
        for inset in [0.00, 0.20, 0.40, 0.45, 0.60] {
            let goal = Point2d::new(9.00 - inset, 4.03);
            let graph = VisibilityGraph::build_from_obstacles_with_footprint(
                start,
                goal,
                &[],
                fp.circumradius_m(),
                &region,
                &[],
                Some(&fp),
                &SweepHeading::Travel,
            );
            assert!(
                graph.has_edge(graph.start_index(), graph.end_index()),
                "a goal {inset} m inside the keep-in boundary keeps its edges"
            );
        }
    }

    /// the other half of the same sentence: honored ON the boundary, not beyond
    /// it. A center outside the region stays isolated, so the plan fails instead
    /// of leaving the area the author fenced.
    #[test]
    fn a_goal_past_the_keep_in_boundary_is_still_isolated() {
        use crate::field::KeepIn;
        let region = [KeepIn::Rect {
            min: Point2d::new(5.50, 2.00),
            max: Point2d::new(9.00, 6.00),
        }];
        let fp = square_footprint(0.45);
        let graph = VisibilityGraph::build_from_obstacles_with_footprint(
            Point2d::new(6.50, 4.03),
            Point2d::new(9.01, 4.03),
            &[],
            fp.circumradius_m(),
            &region,
            &[],
            Some(&fp),
            &SweepHeading::Travel,
        );
        assert!(
            graph.neighbors(graph.end_index()).is_empty(),
            "an endpoint whose center is outside the keep-in must stay isolated"
        );
    }

    /// endpoint admission covers the endpoints alone, not the space between
    /// them. Both of these sit on the boundary with a wall between them, and the
    /// direct edge is still refused on obstacle clearance.
    #[test]
    fn a_boundary_endpoint_does_not_loosen_obstacle_clearance() {
        use crate::field::KeepIn;
        let region = [KeepIn::Rect {
            min: Point2d::new(3.00, 1.00),
            max: Point2d::new(7.00, 6.00),
        }];
        let wall = wall_obstacle(); // x 4..5, y 1..6
        let obstacles = [&wall];
        let fp = square_footprint(0.44);
        let graph = VisibilityGraph::build_from_obstacles_with_footprint(
            Point2d::new(3.00, 3.00), // on the west boundary
            Point2d::new(7.00, 3.00), // on the east boundary
            &obstacles,
            fp.circumradius_m(),
            &region,
            &[],
            Some(&fp),
            &SweepHeading::Travel,
        );
        assert!(
            !graph.has_edge(graph.start_index(), graph.end_index()),
            "the direct edge drives through the wall and must still be refused"
        );
    }

    /// a policy keep-out the robot is standing in the middle of: leg z9 of the
    /// 2026-08-21 stress run, start (6.50, 6.60) at the exact center of
    /// `.avoid(Region.circle(6.50, 6.60, 1.00))` with target (9.50, 6.60)
    /// outside it. Every edge from that start begins with the center inside the
    /// circle, so without a containment exemption the start is isolated, the leg
    /// is skipped, and the robot holds 3.000 m short of its target.
    fn avoid_circle() -> crate::field::Obstacle {
        crate::field::Obstacle {
            id: "customAvoid".to_string(),
            shape: Shape::Circle {
                center: Point2d::new(6.50, 6.60),
                radius_m: 1.00,
            },
            alliance: crate::field::Alliance::Neutral,
            note: None,
        }
    }

    #[test]
    fn a_start_inside_an_escapable_region_can_drive_out_of_it() {
        let region = avoid_circle();
        let obstacles = [&region];
        let fp = square_footprint(0.44);
        for footprint in [Some(&fp), None] {
            let graph = VisibilityGraph::build_from_obstacles_prefab(
                Point2d::new(6.50, 6.60),
                Point2d::new(9.50, 6.60),
                &obstacles,
                fp.circumradius_m(),
                &[],
                &[],
                footprint,
                &SweepHeading::Travel,
                &[0],
                None,
            );
            assert!(
                graph.has_edge(graph.start_index(), graph.end_index()),
                "a start inside a policy keep-out must be able to leave it \
                 (footprint mode: {})",
                footprint.is_some()
            );
        }
    }

    /// a start 5 cm inside an escapable circle, its goal straight across
    /// it: the edge between them leaves the region once, but only past its
    /// middle, 1 m deeper in than the start, and is refused in both modes.
    /// The start keeps edges out of the region on its own side.
    #[test]
    fn a_start_inside_an_escapable_region_does_not_cross_it() {
        let region = avoid_circle();
        let obstacles = [&region];
        let fp = square_footprint(0.44);
        for footprint in [Some(&fp), None] {
            let graph = VisibilityGraph::build_from_obstacles_prefab(
                Point2d::new(5.55, 6.60),
                Point2d::new(9.50, 6.60),
                &obstacles,
                fp.circumradius_m(),
                &[],
                &[],
                footprint,
                &SweepHeading::Hold(0.0),
                &[0],
                None,
            );
            assert!(
                !graph.has_edge(graph.start_index(), graph.end_index()),
                "an escape must not drive across the region it leaves \
                 (footprint mode: {})",
                footprint.is_some()
            );
            assert!(
                !graph.neighbors(graph.start_index()).is_empty(),
                "the start still leaves the region (footprint mode: {})",
                footprint.is_some()
            );
        }
    }

    /// a start inside an escapable region drawn against the field's bottom
    /// wall, nearer that wall than any other edge of it. The wall is no way
    /// out, so every route leaves up or sideways, and none crosses the
    /// region: its center never stands farther from the region's outline
    /// inside the field than the start, by more than the escape's rise
    /// ([`escapes_region`]). A rectangle and a circle centered on the
    /// wall, goals across, beside and above, in point and footprint mode.
    #[test]
    fn a_start_inside_a_region_against_a_wall_leaves_it_without_crossing_it() {
        let pack = open_field();
        let field = Some(pack.coordinate_bounds());
        let regions = [
            Obstacle {
                id: "wallRectangle".into(),
                shape: Shape::Rectangle {
                    min: Point2d::new(4.0, 0.0),
                    max: Point2d::new(8.0, 3.0),
                },
                alliance: crate::field::Alliance::Neutral,
                note: None,
            },
            Obstacle {
                id: "wallCircle".into(),
                shape: Shape::Circle {
                    center: Point2d::new(6.0, 0.0),
                    radius_m: 2.5,
                },
                alliance: crate::field::Alliance::Neutral,
                note: None,
            },
        ];
        let fp = square_footprint(0.3);
        for region in &regions {
            for start in [(6.0, 0.5), (4.5, 0.5), (4.4, 1.5)] {
                let start = Point2d::new(start.0, start.1);
                assert!(point_in_shape(start, &region.shape));
                for goal in [(12.0, 1.0), (1.0, 1.0), (6.0, 6.5)] {
                    let goal = Point2d::new(goal.0, goal.1);
                    for footprint in [None, Some(&fp)] {
                        let reach = footprint.map_or(0.4, |fp| fp.circumradius_m());
                        let pieces = exit_pieces(&region.shape, field, reach);
                        let from = exit_depth(start, &region.shape, &pieces);
                        let floor =
                            from + reach.min(0.5 * from).min(ESCAPE_RISE_M) + DEPTH_TOLERANCE_M;
                        let context = format!(
                            "{}, start {start:?}, goal {goal:?}, footprint {}",
                            region.id,
                            footprint.is_some()
                        );
                        let route = crate::pathfinding::find_path_with_footprint(
                            &pack,
                            start,
                            goal,
                            Alliance::Blue,
                            reach,
                            0,
                            0,
                            std::slice::from_ref(region),
                            &[],
                            footprint,
                            &SweepHeading::Hold(0.0),
                        )
                        .unwrap_or_else(|| panic!("{context}: a route leaves the region"))
                        .waypoints;
                        for pair in route.windows(2) {
                            let steps = (distance(pair[0], pair[1]) / 0.01).ceil() as usize;
                            for i in 0..=steps {
                                let t = i as f64 / steps.max(1) as f64;
                                let p = Point2d::new(
                                    pair[0].x_m + (pair[1].x_m - pair[0].x_m) * t,
                                    pair[0].y_m + (pair[1].y_m - pair[0].y_m) * t,
                                );
                                let depth = exit_depth(p, &region.shape, &pieces);
                                assert!(
                                    depth <= floor,
                                    "{context}: {p:?} stands {depth:.3} m from the way out, \
                                     the start {from:.3} m"
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_start_inside_a_pack_obstacle_still_has_no_route() {
        // a pose inside a solid object is a localization error rather than a
        // policy conflict. Same geometry and the same call as the escapable
        // case, with the obstacle left off the escapable list.
        let solid = avoid_circle();
        let obstacles = [&solid];
        let fp = square_footprint(0.44);
        for footprint in [Some(&fp), None] {
            let graph = VisibilityGraph::build_from_obstacles_prefab(
                Point2d::new(6.50, 6.60),
                Point2d::new(9.50, 6.60),
                &obstacles,
                fp.circumradius_m(),
                &[],
                &[],
                footprint,
                &SweepHeading::Travel,
                &[],
                None,
            );
            assert!(
                graph.neighbors(graph.start_index()).is_empty(),
                "a start inside a solid obstacle must stay isolated \
                 (footprint mode: {})",
                footprint.is_some()
            );
        }
    }

    #[test]
    fn an_escape_may_not_re_enter_the_region_it_left() {
        // two points diametrically opposite outside the region: the edge between
        // them passes through the region and neither endpoint is inside, so it is
        // refused the ordinary way. The escape permission admits only the edge
        // from the contained start out to one of them.
        let region = avoid_circle();
        let obstacles = [&region];
        let fp = square_footprint(0.44);
        let west = Point2d::new(3.50, 6.60);
        let east = Point2d::new(9.50, 6.60);
        for footprint in [Some(&fp), None] {
            let graph = VisibilityGraph::build_from_obstacles_prefab(
                west,
                east,
                &obstacles,
                fp.circumradius_m(),
                &[],
                &[],
                footprint,
                &SweepHeading::Travel,
                &[0],
                None,
            );
            assert!(
                !graph.has_edge(graph.start_index(), graph.end_index()),
                "neither endpoint is inside the region, so the straight line \
                 through it must still be refused (footprint mode: {})",
                footprint.is_some()
            );
        }
    }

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
        .expect("valid footprint")
    }

    fn wall_obstacle() -> crate::field::Obstacle {
        crate::field::Obstacle {
            id: "wall".to_string(),
            shape: Shape::Rectangle {
                min: Point2d::new(4.0, 1.0),
                max: Point2d::new(5.0, 6.0),
            },
            alliance: crate::field::Alliance::Neutral,
            note: None,
        }
    }

    #[test]
    fn short_edge_swept_footprint_still_gets_a_midpoint_sample() {
        // an edge shorter than the 8 cm sampling stride takes no interior sample
        // when `steps` clamps to 1 against a `1..steps` loop, and an obstacle
        // overlapped only by the swept footprint along the edge goes unseen. A
        // 6 cm edge whose midpoint footprint overlaps the wall must be rejected.
        let wall = wall_obstacle();
        let obstacles = [&wall];
        let fp = square_footprint(0.44);
        // Vertical 6 cm edge just west of the wall's west face (x = 4): the
        // footprint at its midpoint (3.6, 3.0) spans x in [3.16, 4.04] and
        // overlaps the wall.
        let a = Point2d::new(3.6, 2.97);
        let b = Point2d::new(3.6, 3.03);
        assert!(
            !line_of_sight_with_ctx(
                a,
                b,
                &obstacles,
                &SweepCtx::new(
                    fp.circumradius_m(),
                    Some(&fp),
                    &SweepHeading::Travel,
                    &obstacles
                )
            ),
            "a sub-stride edge must still get a midpoint footprint sample"
        );
        // Control: the same short edge well clear of the wall stays clear.
        let a = Point2d::new(2.0, 2.97);
        let b = Point2d::new(2.0, 3.03);
        assert!(line_of_sight_with_ctx(
            a,
            b,
            &obstacles,
            &SweepCtx::new(
                fp.circumradius_m(),
                Some(&fp),
                &SweepHeading::Travel,
                &obstacles
            )
        ));
    }

    /// the region the outline sweeps between two samples is not the union of
    /// the outline at the samples: a pointy-top hexagon (the Python
    /// `RobotFootprint.hexagon`) moving along +X has its apex edges at 30 degrees to
    /// travel, so between samples 8.33 cm apart the union dips
    /// (4.17 cm) * tan(30 degrees) = 2.4 cm below the apex line. A 1 cm pole sitting 1 cm
    /// inside the true band there is hit by the robot and must be refused.
    #[test]
    fn a_pole_between_two_sweep_samples_is_still_hit() {
        let circ = 0.5;
        let hexagon = RobotFootprint::new(
            (0..6)
                .map(|i| {
                    let a = std::f64::consts::FRAC_PI_6 + std::f64::consts::TAU * (i as f64) / 6.0;
                    Point2d::new(circ * a.cos(), circ * a.sin())
                })
                .collect(),
            crate::field::RobotExtension::none(),
        )
        .expect("valid footprint");
        // (0.5, 5) -> (8.5, 5): 8 m, 96 samples 8.33 cm apart at x = 0.5 + i/12.
        let (a, b) = (Point2d::new(0.5, 5.0), Point2d::new(8.5, 5.0));
        let pole = |y: f64| Obstacle {
            id: "pole".to_string(),
            shape: Shape::Circle {
                center: Point2d::new(0.5 + 48.5 / 12.0, y),
                radius_m: 0.005,
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        for sweep in [SweepHeading::Travel, SweepHeading::Hold(0.0)] {
            // Apex line at y = 5.5; the pole spans 5.485..5.495.
            let hit = pole(5.49);
            let obstacles = [&hit];
            let ctx = SweepCtx::new(circ, Some(&hexagon), &sweep, &obstacles);
            assert!(
                !line_of_sight_with_ctx(a, b, &obstacles, &ctx),
                "{sweep:?}: a pole 1 cm inside the swept band, midway between two samples, \
                 must be refused"
            );
            // Control: the same pole 1 cm above the apex line is clear.
            let miss = pole(5.51);
            let obstacles = [&miss];
            let ctx = SweepCtx::new(circ, Some(&hexagon), &sweep, &obstacles);
            assert!(line_of_sight_with_ctx(a, b, &obstacles, &ctx));
        }
    }

    /// a build tests the obstacle that refused its last edge first, which
    /// may only spare work: every edge of a grid over a small field reads as
    /// it does to a context that has tested no edge before it, for a held
    /// square and a turning robot's hull.
    #[test]
    fn the_last_refusal_changes_no_edge() {
        let place = |id: &str, shape| Obstacle {
            id: id.to_string(),
            shape,
            alliance: Alliance::Neutral,
            note: None,
        };
        let (wall, pole, block) = (
            wall_obstacle(),
            place(
                "pole",
                Shape::Circle {
                    center: Point2d::new(2.4, 2.2),
                    radius_m: 0.3,
                },
            ),
            place(
                "block",
                Shape::Polygon {
                    vertices: vec![
                        Point2d::new(6.2, 3.1),
                        Point2d::new(7.3, 3.6),
                        Point2d::new(6.6, 4.4),
                    ],
                },
            ),
        );
        let obstacles = [&wall, &pole, &block];
        let square = square_footprint(0.44);
        let turning = SweepHeading::Rotating {
            start_rad: 0.0,
            targets_rad: vec![1.0],
        };
        let nodes: Vec<Point2d> = (0..9)
            .flat_map(|i| (0..7).map(move |j| Point2d::new(0.5 + f64::from(i), 0.4 + f64::from(j))))
            .collect();
        for sweep in [SweepHeading::Hold(0.3), turning, SweepHeading::Travel] {
            let fresh =
                || SweepCtx::new(square.circumradius_m(), Some(&square), &sweep, &obstacles);
            let kept = fresh();
            let (mut clear, mut refused) = (0, 0);
            for (i, &a) in nodes.iter().enumerate() {
                for &b in &nodes[..i] {
                    let reads = line_of_sight_with_ctx(a, b, &obstacles, &kept);
                    assert_eq!(
                        reads,
                        line_of_sight_with_ctx(a, b, &obstacles, &fresh()),
                        "{sweep:?}: {a:?} to {b:?}"
                    );
                    *if reads { &mut clear } else { &mut refused } += 1;
                }
            }
            assert!(
                clear > 100 && refused > 100,
                "{clear} clear, {refused} refused"
            );
        }
    }

    #[test]
    fn start_touching_an_obstacle_can_still_escape() {
        // Robot parked with its bumper pressed into the wall's west face (center
        // 0.3 m from the face; footprint half-width 0.44 m -> 0.14 m of overlap).
        // goal well clear on the same side. Without escape exemptions every edge
        // from the start begins in contact and the start node disconnects.
        let wall = wall_obstacle();
        let obstacles = [&wall];
        let fp = square_footprint(0.44);
        let graph = VisibilityGraph::build_from_obstacles_with_footprint(
            Point2d::new(3.7, 3.0), // overlapping the inflated (and physical) face
            Point2d::new(1.0, 3.0),
            &obstacles,
            fp.circumradius_m(),
            &[],
            &[],
            Some(&fp),
            &SweepHeading::Travel,
        );
        let path = crate::pathfinding::dijkstra(&graph, graph.start_index(), graph.end_index());
        assert!(
            path.is_some(),
            "a pose against an obstacle must be able to plan an escape"
        );
    }

    #[test]
    fn escape_does_not_permit_driving_through_the_obstacle() {
        // start pressed against the WEST face, goal pressed against the east
        // face: both endpoints get escape exemptions for the wall, but the
        // direct edge would carry the robot center through the wall interior;
        // it must be refused, and the route must go around without crossing the
        // physical shape.
        let wall = wall_obstacle();
        let obstacles = [&wall];
        let fp = square_footprint(0.44);
        let start = Point2d::new(3.7, 3.0);
        let end = Point2d::new(5.3, 3.0);
        let graph = VisibilityGraph::build_from_obstacles_with_footprint(
            start,
            end,
            &obstacles,
            fp.circumradius_m(),
            &[],
            &[],
            Some(&fp),
            &SweepHeading::Travel,
        );
        assert!(
            !graph.has_edge(graph.start_index(), graph.end_index()),
            "the direct start->end edge crosses the wall interior and must be refused"
        );
        let path = crate::pathfinding::dijkstra(&graph, graph.start_index(), graph.end_index())
            .expect("a route around the wall should exist");
        // the center path stays out of the physical shape.
        let pts: Vec<Point2d> = path.path.iter().map(|&i| graph.node(i)).collect();
        for w in pts.windows(2) {
            assert!(
                !segment_crosses_shape(w[0], w[1], &wall.shape),
                "escape route must go AROUND the wall, not through it: {:?} -> {:?}",
                w[0],
                w[1]
            );
        }
    }

    /// a point-mode goal parked on a trench's top face at exactly the radius
    /// (the sim pack): the route to it may end in contact but may not ride
    /// the band in from a clear start. An edge in contact at every sample,
    /// admitted because its far end is clear, would take this route 0.23 m
    /// from the trench, 22 cm deeper than the goal stands.
    #[test]
    fn an_arrival_at_a_parked_goal_keeps_the_radius_until_it_arrives() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/planning/fields/rebuilt2026Sim.toml"
        ))
        .expect("sim pack");
        let pack = parse_game_pack(&text).expect("sim pack parses");
        let r = 0.45;
        let trench: Vec<&Obstacle> = pack
            .obstacles
            .iter()
            .filter(|o| o.id == "trenchLeft")
            .collect();
        assert_eq!(trench.len(), 1);
        let (start, goal) = (Point2d::new(2.9, 4.2), Point2d::new(5.02896, 7.2409));
        for (from, to) in [(start, goal), (goal, start)] {
            let path = point_mode_plan(&pack, from, to, r);
            let clearance = route_clearance(&path, &trench);
            assert!(
                clearance >= r - 1e-6,
                "route {path:?} passes {clearance:.4} m from the trench"
            );
        }
    }

    /// a footprint start or goal whose centre stands inside a solid obstacle
    /// (2 cm into a 4 cm wall) has no route, held or travel-facing, as in
    /// point mode: the first sample of an edge west is already out of the
    /// wall, so only the centre-crossing test refuses it.
    #[test]
    fn a_footprint_endpoint_centred_inside_a_solid_wall_has_no_route() {
        let pack = parse_game_pack(
            r#"
[meta]
name = "Thin"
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
minM = [4.94, 0.0]
maxM = [4.98, 8.0]
"#,
        )
        .unwrap();
        let square = square_footprint(0.44);
        let inside = Point2d::new(4.96, 4.0);
        let west = Point2d::new(2.0, 4.0);
        for sweep in [SweepHeading::Hold(0.0), SweepHeading::Travel] {
            for (start, end) in [(inside, west), (west, inside)] {
                let path = crate::pathfinding::find_path_with_footprint(
                    &pack,
                    start,
                    end,
                    Alliance::Blue,
                    square.circumradius_m(),
                    0,
                    0,
                    &[],
                    &[],
                    Some(&square),
                    &sweep,
                );
                assert_eq!(path, None, "{sweep:?} {start:?} -> {end:?}");
            }
        }
    }

    /// a wall thinner than the sweep's sample spacing, spanning the field: a
    /// robot parked against its west face may escape back west, but not step
    /// straight over it to a goal beyond, whatever the clearance model. There
    /// is no route around.
    #[test]
    fn an_escape_does_not_step_over_a_thin_wall() {
        let toml = r#"
[meta]
name = "Thin"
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
minM = [4.94, 0.0]
maxM = [4.98, 8.0]
"#;
        let pack = parse_game_pack(toml).unwrap();
        let fp = square_footprint(0.44);
        // the outline spans x 4.08..4.96 at the start, 2 cm into the wall.
        let start = Point2d::new(4.52, 4.0);
        for (footprint, sweep) in [
            (Some(&fp), SweepHeading::Hold(0.0)),
            (Some(&fp), SweepHeading::Travel),
            (None, SweepHeading::Travel),
        ] {
            let plan = |end: Point2d| {
                crate::pathfinding::find_path_with_footprint(
                    &pack,
                    start,
                    end,
                    Alliance::Blue,
                    fp.circumradius_m(),
                    0,
                    0,
                    &[],
                    &[],
                    footprint,
                    &sweep,
                )
            };
            let label = format!("footprint {}, {sweep:?}", footprint.is_some());
            assert!(plan(Point2d::new(2.0, 4.0)).is_some(), "{label}");
            assert_eq!(plan(Point2d::new(7.0, 4.0)), None, "{label}");
        }
    }

    // Point-mode clearance

    /// Closest approach of the robot center along the leg `a`->`b` to `shape`:
    /// zero when the leg crosses it, else the nearest of the shape's vertices
    /// (a circle's rim) to the segment and of the leg's endpoints to the shape.
    fn leg_clearance(a: Point2d, b: Point2d, shape: &Shape) -> f64 {
        if segment_crosses_shape(a, b, shape) {
            return 0.0;
        }
        let mut best = point_shape_distance(a, shape).min(point_shape_distance(b, shape));
        let vertices: Vec<Point2d> = match shape {
            Shape::Rectangle { min, max } => vec![
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ],
            Shape::Polygon { vertices } => vertices.clone(),
            Shape::Circle { center, radius_m } => {
                return best.min(distance_point_to_segment(*center, a, b) - radius_m);
            }
        };
        for v in vertices {
            best = best.min(distance_point_to_segment(v, a, b));
        }
        best
    }

    fn route_clearance(path: &[Point2d], obstacles: &[&Obstacle]) -> f64 {
        path.windows(2)
            .flat_map(|w| {
                obstacles
                    .iter()
                    .map(move |o| leg_clearance(w[0], w[1], &o.shape))
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// every leg of a point-mode `route` keeps the radius off every
    /// obstacle, except that a leg from its start or to its goal may come as
    /// close to an obstacle as that end stands, and no closer.
    fn assert_route_presses_no_deeper(
        route: &[Point2d],
        obstacles: &[&Obstacle],
        r: f64,
        label: &str,
    ) {
        let last = route.len() - 1;
        for (i, leg) in route.windows(2).enumerate() {
            for o in obstacles {
                let mut allowed = r;
                if i == 0 {
                    allowed = allowed.min(point_shape_distance(route[0], &o.shape));
                }
                if i + 1 == last {
                    allowed = allowed.min(point_shape_distance(route[last], &o.shape));
                }
                let clearance = leg_clearance(leg[0], leg[1], &o.shape);
                assert!(
                    clearance >= allowed - DEPTH_TOLERANCE_M,
                    "{label}: leg {leg:?} of {route:?} passes {clearance:.4} m from {}, \
                     allowed {allowed:.4} m",
                    o.id
                );
            }
        }
    }

    /// the shipped 2026 pack
    fn shipped_pack() -> GamePack {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/fields/rebuilt-2026.toml"
        ))
        .expect("shipped pack");
        parse_game_pack(&text).expect("shipped pack parses")
    }

    /// how many plans on this thread have made a retry so far
    fn second_builds() -> usize {
        crate::pathfinding::SECOND_BUILDS.with(|n| n.get())
    }

    fn point_mode_plan(
        pack: &GamePack,
        start: Point2d,
        end: Point2d,
        radius_m: f64,
    ) -> Vec<Point2d> {
        crate::pathfinding::find_path(
            pack,
            start,
            end,
            Alliance::Blue,
            radius_m,
            pack.default_avoid_mask(),
            0,
            &[],
            &[],
        )
        .expect("a route exists")
        .waypoints
    }

    /// radius-only planning describes the robot as the circle of
    /// `robot_radius_m`, and every edge of the route has to be as clear as the
    /// corner nodes are: a straight line that misses the raw rectangle by less
    /// than the radius drives the bumpers into it.
    #[test]
    fn point_mode_edges_keep_the_robot_radius_off_a_rectangle() {
        let pack = tiny_pack_with_one_obstacle(); // wall at [4,6] x [4,6]
        let r = 0.45;
        // the straight line y = 3.75 passes 0.25 m under the wall's bottom face.
        let (start, end) = (Point2d::new(1.0, 3.75), Point2d::new(9.0, 3.75));
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Blue, r, 0, &[]);
        assert!(
            !graph.has_edge(graph.start_index(), graph.end_index()),
            "the direct edge passes 0.25 m from the wall with a 0.45 m robot"
        );
        let path = point_mode_plan(&pack, start, end, r);
        let obstacles: Vec<&Obstacle> = pack.obstacles.iter().collect();
        let clearance = route_clearance(&path, &obstacles);
        assert!(
            clearance >= r - 1e-6,
            "route {path:?} passes {clearance:.3} m from the wall, under the {r} m radius"
        );
        // the same plan at zero radius is the straight line: the rule adds
        // nothing when there is no radius to keep.
        let path = point_mode_plan(&pack, start, end, 0.0);
        assert_eq!(path, vec![start, end]);
    }

    /// the same rule for a circle: the center stays `obstacle_radius + r` off
    /// the pole. Ring nodes sit on that ring by construction, and a chord that
    /// skips a ring node cuts inside it.
    #[test]
    fn point_mode_edges_keep_the_robot_radius_off_a_circle() {
        let toml = r#"
[meta]
name = "Pole"
year = 2026
version = 1

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "pole"
shape = "circle"
centerM = [5.0, 5.0]
radiusM = 0.45
"#;
        let pack = parse_game_pack(toml).unwrap();
        let r = 0.45;
        let (start, end) = (Point2d::new(2.0, 4.6), Point2d::new(8.0, 5.4));
        let path = point_mode_plan(&pack, start, end, r);
        let obstacles: Vec<&Obstacle> = pack.obstacles.iter().collect();
        let clearance = route_clearance(&path, &obstacles);
        assert!(
            clearance >= r - 1e-6,
            "route {path:?} passes {clearance:.3} m from the pole rim, under the {r} m radius"
        );
    }

    /// the shipped pack with the radius the wrappers send for a 0.88 m square
    /// robot on the plain-circle shortcut (its circumradius, 0.622 m). The
    /// route from (7.0, 2.5) to (2.5, 6.5) threads between the hub and a
    /// trench, and every leg has to hold the radius off every hard obstacle.
    #[test]
    fn point_mode_routes_on_the_shipped_pack_hold_the_radius() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/fields/rebuilt-2026.toml"
        ))
        .expect("shipped pack");
        let pack = parse_game_pack(&text).expect("shipped pack parses");
        let r = 0.622;
        let routes = [
            (Point2d::new(7.0, 2.5), Point2d::new(2.5, 6.5)),
            (Point2d::new(1.5, 1.0), Point2d::new(7.5, 7.0)),
            (Point2d::new(2.0, 4.0), Point2d::new(7.0, 4.0)),
            (Point2d::new(7.0, 7.0), Point2d::new(1.5, 2.0)),
        ];
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        for (start, end) in routes {
            let path = point_mode_plan(&pack, start, end, r);
            let clearance = route_clearance(&path, &hard);
            assert!(
                clearance >= r - 1e-6,
                "{start:?} -> {end:?}: route {path:?} passes {clearance:.3} m from an \
                 obstacle, under the {r} m radius"
            );
        }
    }

    /// a wedge sharper than 60 degrees based on the field wall: the only way
    /// past is round its tip, whose clamped miter node sits twice the radius
    /// out along the bisector, closer than the radius to both edge lines, so
    /// no edge can leave it. The tip's two bevel nodes each hold the radius
    /// off one edge, and the route rounds the tip through them.
    #[test]
    fn a_route_rounds_the_tip_of_an_acute_wedge() {
        let r = 0.45;
        for degrees in [10.0f64, 20.0, 40.0] {
            let w = 11.0 * (degrees.to_radians() / 2.0).tan();
            let toml = format!(
                "[meta]\nname = \"Wedge\"\nyear = 2026\nversion = 1\n\n[field]\n\
                 lengthM = 16.0\nwidthM = 10.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n\
                 [[obstacles]]\nid = \"wedge\"\nshape = \"polygon\"\n\
                 verticesM = [[5.0, 5.0], [16.0, {:?}], [16.0, {:?}]]\n",
                5.0 - w,
                5.0 + w
            );
            let pack = parse_game_pack(&toml).unwrap();
            let half = w * 5.0 / 11.0 + 1.0;
            let path = point_mode_plan(
                &pack,
                Point2d::new(10.0, 5.0 + half),
                Point2d::new(10.0, 5.0 - half),
                r,
            );
            let obstacles: Vec<&Obstacle> = pack.obstacles.iter().collect();
            let clearance = route_clearance(&path, &obstacles);
            assert!(
                clearance >= r - 1e-6,
                "{degrees} degrees: route {path:?} passes {clearance:.3} m from the wedge"
            );
        }
    }

    /// a goal parked 0.615 m off the lower face of a 13.7 degree wedge, at
    /// the 0.622 m radius. The top face's bevel node past the tip sees the
    /// goal, and the edge between them is in contact with the wedge the
    /// whole way, one run anchored at the goal, so the contact rule alone
    /// admits it; it passes 0.0008 m from the tip. An edge from a start or
    /// goal comes no closer to the obstacle the endpoint is parked against
    /// than the endpoint stands.
    #[test]
    fn an_arrival_through_a_bevel_node_presses_no_deeper_than_its_goal() {
        let pack = parse_game_pack(
            "[meta]\nname = \"Wedge\"\nyear = 2026\nversion = 1\n\n[field]\n\
             lengthM = 16.54\nwidthM = 8.07\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n\
             [[obstacles]]\nid = \"wedge\"\nshape = \"polygon\"\n\
             verticesM = [[3.0, 2.0], [5.5, 2.3], [3.0, 2.6]]\n",
        )
        .unwrap();
        let hard: Vec<&Obstacle> = pack.obstacles.iter().collect();
        let r = 0.622;
        let (start, goal) = (Point2d::new(1.7232, 7.297), Point2d::new(4.6964, 1.5845));
        assert!(point_shape_distance(goal, &hard[0].shape) < r);
        for (from, to) in [(start, goal), (goal, start)] {
            let path = point_mode_plan(&pack, from, to, r);
            assert_route_presses_no_deeper(&path, &hard, r, "wedge");
        }
    }

    /// a held 0.88 m square behind the shipped pack's tower: the
    /// footprint's circumradius takes the tower's miter nodes out of the
    /// field, so only the arc retry, rounding the corner through its arc,
    /// finds a route. Both ends are clear, so the whole route is: the square
    /// placed every centimetre along it overlaps nothing.
    #[test]
    fn a_held_square_rounds_the_corner_whose_miter_node_is_out_of_bounds() {
        let pack = shipped_pack();
        let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
        let half = 0.44;
        let square = square_footprint(half);
        let (start, end) = (Point2d::new(7.38, 6.25), Point2d::new(0.46, 3.42));
        let before = second_builds();
        let path = crate::pathfinding::find_path_with_footprint(
            &pack,
            start,
            end,
            Alliance::Blue,
            square.circumradius_m(),
            0,
            0,
            &[],
            &[],
            Some(&square),
            &SweepHeading::Hold(0.0),
        )
        .expect("the held square has a route")
        .waypoints;
        assert_eq!(second_builds(), before + 1, "the first build found a route");
        for leg in path.windows(2) {
            let steps = (distance(leg[0], leg[1]) / 0.01).ceil() as usize;
            for i in 0..=steps {
                let t = i as f64 / steps as f64;
                let c = Point2d::new(
                    leg[0].x_m + (leg[1].x_m - leg[0].x_m) * t,
                    leg[0].y_m + (leg[1].y_m - leg[0].y_m) * t,
                );
                let outline: Vec<Point2d> =
                    [(-half, -half), (half, -half), (half, half), (-half, half)]
                        .iter()
                        .map(|&(x, y)| Point2d::new(c.x_m + x, c.y_m + y))
                        .collect();
                for o in &hard {
                    assert!(
                        !polygon_intersects_shape(&outline, &o.shape),
                        "{path:?}: the square at {c:?} overlaps {}",
                        o.id
                    );
                }
            }
        }
    }

    /// two blocks meet corner to corner across a 1.1 m diagonal gap that a
    /// 0.5 m robot fits through. Each corner's miter node stands within the
    /// radius of the other block, so neither has an edge; their arc nodes
    /// carry the route through the gap.
    #[test]
    fn a_corner_whose_miter_node_sits_in_another_band_is_rounded_through_its_arc() {
        let pack = parse_game_pack(
            r#"
[meta]
name = "Gap"
year = 2026
version = 1

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "a"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [5.0, 5.0]

[[obstacles]]
id = "b"
shape = "rectangle"
minM = [5.7778, 5.7778]
maxM = [10.0, 10.0]
"#,
        )
        .unwrap();
        let r = 0.5;
        let path = crate::pathfinding::find_path(
            &pack,
            Point2d::new(2.0, 8.0),
            Point2d::new(8.0, 2.0),
            Alliance::Blue,
            r,
            0,
            0,
            &[],
            &[],
        )
        .expect("a route through the gap")
        .waypoints;
        let obstacles: Vec<&Obstacle> = pack.obstacles.iter().collect();
        let clearance = route_clearance(&path, &obstacles);
        assert!(
            clearance >= r - 1e-6,
            "route {path:?} passes {clearance:.3} m"
        );
    }

    /// arc nodes are a second try: a plan that routes without them returns
    /// that route, every waypoint a node of the graph without arcs. Here a
    /// held square on the shipped pack would drive 0.19 m less through the
    /// arc of a corner whose miter is out of bounds; the plan does not pay
    /// the arc rows for it.
    #[test]
    fn a_plan_that_routes_without_arc_nodes_keeps_that_route() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/fields/rebuilt-2026.toml"
        ))
        .expect("shipped pack");
        let pack = parse_game_pack(&text).expect("shipped pack parses");
        let square = square_footprint(0.44);
        let r = square.circumradius_m();
        let sweep = SweepHeading::Hold(0.0);
        let (start, end) = (
            Point2d::new(0.7186849331649702, 2.154158719309804),
            Point2d::new(0.6759127425621861, 7.176939516033232),
        );
        let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
        let (lo, hi) = pack.coordinate_bounds();
        let bounds = [crate::field::KeepIn::Rect { min: lo, max: hi }];
        let plan = PlanSweep::new(start, end, &hard, r, Some(&square), &sweep, &[], None);
        let plain = VisibilityGraph::build_from_obstacles_prefab_with_sweep(
            start,
            end,
            &hard,
            r,
            &[],
            &bounds,
            None,
            &plan,
        );
        let arcs = VisibilityGraph::build_with_corner_arcs(
            start,
            end,
            &hard,
            r,
            &[],
            &bounds,
            &plan,
            Retry::Arcs,
        )
        .expect("a corner has lost its node");
        let without = crate::pathfinding::dijkstra(&plain, 0, 1).expect("a route without arcs");
        let with = crate::pathfinding::dijkstra(&arcs, 0, 1).expect("a route with arcs");
        assert!(with.total_distance_m < without.total_distance_m - 0.1);

        let path = crate::pathfinding::find_path_with_footprint(
            &pack,
            start,
            end,
            Alliance::Blue,
            r,
            0,
            0,
            &[],
            &[],
            Some(&square),
            &sweep,
        )
        .expect("a route")
        .waypoints;
        for w in &path {
            assert!(
                plain.nodes().contains(w),
                "waypoint {w:?} is not a node of the graph without arcs"
            );
        }
    }

    /// the shipped pack at the 0.51 m radius: a start beside the tower's
    /// top-left corner, between the tower and the field wall. That corner's
    /// node is out of the field, so only the arc retry, rounding it
    /// through its arc, finds a route. Both ends stand clear of everything
    /// by the radius, and so does every leg.
    #[test]
    fn a_route_rounds_corners_whose_miter_node_is_unusable() {
        let pack = shipped_pack();
        let r = 0.51;
        let (start, end) = (Point2d::new(0.57, 4.75), Point2d::new(3.47, 0.67));
        let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
        for end in [start, end] {
            assert!(hard
                .iter()
                .all(|o| point_shape_distance(end, &o.shape) >= r));
        }
        let before = second_builds();
        let path =
            crate::pathfinding::find_path(&pack, start, end, Alliance::Blue, r, 0, 0, &[], &[])
                .expect("a route exists")
                .waypoints;
        assert_eq!(second_builds(), before + 1, "the first build found a route");
        let clearance = route_clearance(&path, &hard);
        assert!(
            clearance >= r - 1e-6,
            "route {path:?} passes {clearance:.3} m from an obstacle"
        );
        let (lo, hi) = pack.coordinate_bounds();
        let bounds = crate::field::KeepIn::Rect { min: lo, max: hi };
        for w in &path[1..path.len() - 1] {
            assert!(
                bounds.allows_center(*w, r),
                "waypoint {w:?} is out of bounds"
            );
        }
    }

    /// A route only a retry finds is within a bound as the plain search's
    /// is: the first build holding none says nothing of it.
    #[test]
    fn a_bounded_search_keeps_a_route_only_a_retry_finds() {
        use crate::pathfinding::{find_path_with_footprint_cached, find_path_within};
        let pack = shipped_pack();
        let radius = 0.51;
        let (start, end) = (Point2d::new(0.57, 4.75), Point2d::new(3.47, 0.67));
        let sweep = SweepHeading::Hold(0.0);
        let plain = |a: Point2d, b: Point2d, cache: Option<&crate::pathfinding::PlanGraphCache>| {
            find_path_with_footprint_cached(
                &pack,
                a,
                b,
                Alliance::Blue,
                radius,
                0,
                0,
                &[],
                &[],
                None,
                &sweep,
                cache,
            )
        };
        let before = second_builds();
        let full = plain(start, end, None).expect("a route exists");
        assert!(second_builds() > before, "the first build found no route");
        let cache = crate::pathfinding::PlanGraphCache::new();
        plain(Point2d::new(1.0, 2.0), Point2d::new(8.0, 2.0), Some(&cache));
        let found = find_path_within(
            &pack,
            (start, end),
            Alliance::Blue,
            radius,
            (0, 0),
            &[],
            &[],
            None,
            &sweep,
            &cache,
            full.total_distance_m + 1e-6,
        )
        .expect("a route within the length")
        .expect("a route");
        assert_eq!(found.waypoints, full.waypoints);
    }

    /// how far a held axis-aligned square of half-width `half` centered at
    /// `c` reaches into `shape`: the shortest move that parts the two, zero
    /// when apart. Exact for a rectangle and a circle.
    fn held_square_depth(c: Point2d, half: f64, shape: &Shape) -> f64 {
        match shape {
            Shape::Rectangle { min, max } => {
                let x = (c.x_m + half - min.x_m).min(max.x_m - (c.x_m - half));
                let y = (c.y_m + half - min.y_m).min(max.y_m - (c.y_m - half));
                x.min(y).max(0.0)
            }
            Shape::Circle { center, radius_m } => {
                let (dx, dy) = ((center.x_m - c.x_m).abs(), (center.y_m - c.y_m).abs());
                if dx <= half && dy <= half {
                    radius_m + (half - dx).min(half - dy)
                } else {
                    let (ox, oy) = ((dx - half).max(0.0), (dy - half).max(0.0));
                    (radius_m - (ox * ox + oy * oy).sqrt()).max(0.0)
                }
            }
            Shape::Polygon { .. } => unreachable!("no polygon in these packs"),
        }
    }

    /// every leg of a held square's `route` keeps it clear of every
    /// obstacle, except that a leg from its start or to its goal may reach
    /// as deep into an obstacle as that end does, and no deeper; checked
    /// every centimetre.
    fn assert_held_square_presses_no_deeper(
        route: &[Point2d],
        obstacles: &[&Obstacle],
        half: f64,
        label: &str,
    ) {
        let last = route.len() - 2;
        for (i, leg) in route.windows(2).enumerate() {
            for o in obstacles {
                let mut allowed = 0.0f64;
                if i == 0 {
                    allowed = allowed.max(held_square_depth(route[0], half, &o.shape));
                }
                if i == last {
                    allowed = allowed.max(held_square_depth(route[last + 1], half, &o.shape));
                }
                let steps = (distance(leg[0], leg[1]) / 0.01).ceil().max(1.0) as usize;
                for k in 0..=steps {
                    let t = k as f64 / steps as f64;
                    let c = Point2d::new(
                        leg[0].x_m + (leg[1].x_m - leg[0].x_m) * t,
                        leg[0].y_m + (leg[1].y_m - leg[0].y_m) * t,
                    );
                    let depth = held_square_depth(c, half, &o.shape);
                    assert!(
                        depth <= allowed + DEPTH_TOLERANCE_M,
                        "{label}: {route:?}: the square at {c:?} is {depth:.4} m into {}, \
                         allowed {allowed:.4} m",
                        o.id
                    );
                }
            }
        }
    }

    /// the shipped pack at the 0.51, 0.622 and 0.65 m radii and with a held
    /// 0.88 m square, from fixed-seed random starts and goals, half of them
    /// parked in an obstacle's clearance band: every leg keeps the radius
    /// (the square keeps clear), except that while a start's or goal's
    /// contact run with an obstacle lasts, legs may come as close to it as
    /// that end stands, and no closer. The corpus plans 2,400 pairs, 1,200
    /// of them from a parked start, and finds 2,127 routes. Under the
    /// contact rule alone it finds 2,025, and 363 of them have a leg more
    /// than 1 cm deeper than its end, the worst 0.58 m.
    #[test]
    fn routes_on_the_shipped_pack_press_no_deeper_than_their_ends() {
        let pack = shipped_pack();
        let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
        let (lo, hi) = pack.coordinate_bounds();
        let mut state: u64 = 0x5eed;
        let mut next = || {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let half = 0.44;
        let square = square_footprint(half);
        let modes: [(f64, Option<&RobotFootprint>, SweepHeading); 4] = [
            (0.51, None, SweepHeading::Travel),
            (0.622, None, SweepHeading::Travel),
            (0.65, None, SweepHeading::Travel),
            (
                square.circumradius_m(),
                Some(&square),
                SweepHeading::Hold(0.0),
            ),
        ];
        let (mut routes, mut parked) = (0, 0);
        for (r, footprint, sweep) in &modes {
            let cache = crate::pathfinding::PlanGraphCache::new();
            let reach = footprint.map_or(*r, |f| f.circumradius_m());
            let mut pairs = 0;
            while pairs < 600 {
                // a point anywhere, or one parked within reach of a face
                let mut point = |parked: bool| {
                    if !parked {
                        return Point2d::new(
                            lo.x_m + next() * (hi.x_m - lo.x_m),
                            lo.y_m + next() * (hi.y_m - lo.y_m),
                        );
                    }
                    let o = hard[(next() * hard.len() as f64) as usize % hard.len()];
                    let Shape::Rectangle { min, max } = o.shape else {
                        unreachable!("the shipped pack is rectangles");
                    };
                    let (u, offset) = (next(), reach * (0.05 + 0.95 * next()));
                    match (next() * 4.0) as usize {
                        0 => Point2d::new(min.x_m - offset, min.y_m + u * (max.y_m - min.y_m)),
                        1 => Point2d::new(max.x_m + offset, min.y_m + u * (max.y_m - min.y_m)),
                        2 => Point2d::new(min.x_m + u * (max.x_m - min.x_m), min.y_m - offset),
                        _ => Point2d::new(min.x_m + u * (max.x_m - min.x_m), max.y_m + offset),
                    }
                };
                let parks = pairs % 2 == 1;
                let (start, end) = (point(parks), point(false));
                if hard
                    .iter()
                    .any(|o| point_in_shape(start, &o.shape) || point_in_shape(end, &o.shape))
                    || [start, end].iter().any(|p| {
                        p.x_m < lo.x_m || p.x_m > hi.x_m || p.y_m < lo.y_m || p.y_m > hi.y_m
                    })
                {
                    continue;
                }
                pairs += 1;
                parked += usize::from(parks);
                let Some(route) = crate::pathfinding::find_path_with_footprint_cached(
                    &pack,
                    start,
                    end,
                    Alliance::Blue,
                    *r,
                    0,
                    0,
                    &[],
                    &[],
                    *footprint,
                    sweep,
                    Some(&cache),
                ) else {
                    continue;
                };
                routes += 1;
                let label = format!("r {r}, {sweep:?}");
                match footprint {
                    None => assert_runs_press_no_deeper(&route.waypoints, &hard, *r, &label),
                    Some(_) => assert_turned_square_presses_no_deeper(&route.waypoints, &hard, 0.0),
                }
            }
        }
        assert_eq!(parked, 1200);
        assert!(routes >= 2000, "only {routes} routes");
    }

    /// the Field pack's red tower at the 0.65 m radius: a start 0.6176 m
    /// below it. Under the contact rule alone, a leg from the start to the
    /// tower's top-left miter node passes 0.0171 m from the tower's corner.
    /// The start slides west along the face at its own depth to past the
    /// tower's end, and every leg holds it.
    #[test]
    fn a_start_below_the_red_tower_leaves_no_deeper_than_it_stands() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/planning/fields/rebuilt2026Field.toml"
        ))
        .expect("field pack");
        let pack = parse_game_pack(&text).expect("field pack parses");
        let r = 0.65;
        let (hard, _) = pack.planning_sets(Alliance::Red, pack.default_avoid_mask(), 0);
        let start = Point2d::new(15.7185, 2.8932);
        let tower = hard
            .iter()
            .map(|o| point_shape_distance(start, &o.shape))
            .fold(f64::INFINITY, f64::min);
        assert!((tower - 0.6176).abs() < 1e-4, "{tower}");
        for goal in [Point2d::new(15.0, 6.0), Point2d::new(14.0, 6.5)] {
            let route = crate::pathfinding::find_path(
                &pack,
                start,
                goal,
                Alliance::Red,
                r,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
            )
            .expect("a route north")
            .waypoints;
            assert_route_presses_no_deeper(&route, &hard, r, "red tower");
        }
    }

    /// the shipped pack at the 0.51 m radius: a goal 0.2225 m off
    /// trenchRight's west face. Under the contact rule alone, the last leg
    /// from (5.735, 0.7693) passes 0.032 m from the trench; no leg comes
    /// closer to it than the goal stands.
    #[test]
    fn an_arrival_beside_the_trench_presses_no_deeper_than_its_goal() {
        let pack = shipped_pack();
        let r = 0.51;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(9.6012, 2.6005), Point2d::new(3.8075, 1.3084));
        let route = point_mode_plan(&pack, start, goal, r);
        assert_route_presses_no_deeper(&route, &hard, r, "trench");
    }

    /// a point robot of 0.51 m centred behind the shipped tower, 0.5625 m
    /// off its west face and off the wall: every corner node there is out of
    /// the field and the start stands in the tower's band, so no leg leaves
    /// it except along the face. Its slide-out node past the tower's end
    /// gives it a two-leg route out.
    #[test]
    fn a_point_robot_centred_behind_the_tower_slides_out() {
        let pack = shipped_pack();
        let r = 0.51;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(0.5625, 3.75), Point2d::new(3.47, 0.67));
        let route = point_mode_plan(&pack, start, goal, r);
        assert_eq!(route.len(), 3, "{route:?}");
        assert_eq!(route[1].x_m, start.x_m, "slides along the face: {route:?}");
        assert_route_presses_no_deeper(&route, &hard, r, "behind the tower");
    }

    /// a point robot of 0.622 m behind the shipped tower, 0.21 m off the
    /// wall and 0.51 m under the depot, to a goal parked under the tower's
    /// south-west corner. The tower stands 1 m off the wall and the field
    /// bounds hold every corner node the radius off it, so the tower's back
    /// has none, and every other way out passes within the radius of the
    /// tower, which the start, 0.95 m from it, may not. The wall-band retry
    /// admits the tower's arc nodes out to the start's own distance from the
    /// wall, and the route runs down the tower's back through one, cached or
    /// not.
    #[test]
    fn a_start_between_the_tower_and_the_wall_rounds_the_tower_at_its_own_wall_distance() {
        let pack = shipped_pack();
        let r = 0.622;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(0.2065, 4.9245), Point2d::new(0.9748, 2.9336));
        let plan = |cache: Option<&crate::pathfinding::PlanGraphCache>| {
            crate::pathfinding::find_path_with_footprint_cached(
                &pack,
                start,
                goal,
                Alliance::Blue,
                r,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                None,
                &SweepHeading::Travel,
                cache,
            )
            .expect("a route down the tower's back")
            .waypoints
        };
        let route = plan(None);
        let cache = crate::pathfinding::PlanGraphCache::new();
        assert_eq!(plan(Some(&cache)), route);
        assert_eq!(plan(Some(&cache)), route);
        let inner = &route[1..route.len() - 1];
        assert!(inner.iter().any(|p| p.x_m < r), "{route:?}");
        assert!(route.iter().all(|p| p.x_m >= start.x_m), "{route:?}");
        assert_route_presses_no_deeper(&route, &hard, r, "tower's back");
    }

    /// the wall-band candidates on the shipped pack at the 0.622 m radius,
    /// and those a plan enables: every candidate is a node the field bounds
    /// refuse with its center inside the field; for a start 0.21 m off the
    /// wall behind the tower the enabled ones stand no nearer a wall than
    /// the start, and with both ends inside the bounds' limit none is.
    #[test]
    fn wall_band_nodes_stand_no_nearer_a_wall_than_the_nearer_end() {
        let pack = shipped_pack();
        let r = 0.622;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(0.2065, 4.9245), Point2d::new(0.9748, 2.9336));
        let sweep = SweepCtx::new(r, None, &SweepHeading::Travel, &hard);
        let (lo, hi) = pack.coordinate_bounds();
        let bounds = [crate::field::KeepIn::Rect { min: lo, max: hi }];
        let candidates = wall_band_candidates(&hard, r, &[], &bounds, &sweep);
        for &node in &candidates {
            assert!(!sweep.allows_center(&bounds[0], node, r), "{node:?}");
            assert!(bounds[0].allows_center(node, 0.0), "{node:?}");
        }
        let enabled = |ends: [Point2d; 2]| {
            let plan = PlanSweep::new(
                ends[0],
                ends[1],
                &hard,
                r,
                None,
                &SweepHeading::Travel,
                &[],
                None,
            );
            candidates
                .iter()
                .copied()
                .filter(|&node| plan.enables_wall_node(node, &hard, &bounds, r))
                .collect::<Vec<_>>()
        };
        let nodes = enabled([start, goal]);
        assert!(!nodes.is_empty());
        for &node in &nodes {
            assert!(
                node.x_m >= start.x_m
                    && node.x_m <= hi.x_m - r
                    && node.y_m >= lo.y_m + r
                    && node.y_m <= hi.y_m - r,
                "{node:?}"
            );
        }
        assert!(enabled([Point2d::new(3.0, 3.0), goal]).is_empty());
    }

    /// how far a held convex `outline`, centred at `c`, overlaps the
    /// rectangle `min`..`max`: the least push that parts them, by separating
    /// axes.
    fn held_outline_depth(c: Point2d, outline: &[Point2d], min: Point2d, max: Point2d) -> f64 {
        let n = outline.len();
        let mut axes = vec![(1.0, 0.0), (0.0, 1.0)];
        for i in 0..n {
            let (a, b) = (outline[i], outline[(i + 1) % n]);
            let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
            let len = (dx * dx + dy * dy).sqrt();
            axes.push((dy / len, -dx / len));
        }
        let corners = [
            min,
            Point2d::new(max.x_m, min.y_m),
            max,
            Point2d::new(min.x_m, max.y_m),
        ];
        let span = |pts: &mut dyn Iterator<Item = f64>| {
            pts.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                (lo.min(v), hi.max(v))
            })
        };
        axes.iter()
            .map(|&(nx, ny)| {
                let (a0, a1) = span(
                    &mut outline
                        .iter()
                        .map(|p| nx * (c.x_m + p.x_m) + ny * (c.y_m + p.y_m)),
                );
                let (b0, b1) = span(&mut corners.iter().map(|p| nx * p.x_m + ny * p.y_m));
                (a1 - b0).min(b1 - a0)
            })
            .fold(f64::INFINITY, f64::min)
            .max(0.0)
    }

    /// a 0.88 m square turned by `heading` takes no leg deeper into a
    /// rectangle than its start or goal stands while that end's contact run
    /// with it lasts, through the first leg that does not overlap it all the
    /// way, and none into it otherwise; read every 5 mm
    fn assert_turned_square_presses_no_deeper(route: &[Point2d], hard: &[&Obstacle], heading: f64) {
        let (sin, cos) = heading.sin_cos();
        let outline: Vec<Point2d> = [(-0.44, -0.44), (0.44, -0.44), (0.44, 0.44), (-0.44, 0.44)]
            .iter()
            .map(|&(x, y)| Point2d::new(x * cos - y * sin, x * sin + y * cos))
            .collect();
        let legs = route.len() - 1;
        let along = |leg: &[Point2d], min: Point2d, max: Point2d| {
            let steps = (distance(leg[0], leg[1]) / 0.005).ceil().max(1.0) as usize;
            (0..=steps)
                .map(|k| {
                    let t = k as f64 / steps as f64;
                    let c = Point2d::new(
                        leg[0].x_m + (leg[1].x_m - leg[0].x_m) * t,
                        leg[0].y_m + (leg[1].y_m - leg[0].y_m) * t,
                    );
                    (c, held_outline_depth(c, &outline, min, max))
                })
                .collect::<Vec<_>>()
        };
        for o in hard {
            let Shape::Rectangle { min, max } = o.shape else {
                continue;
            };
            let full: Vec<bool> = route
                .windows(2)
                .map(|leg| along(leg, min, max).iter().all(|&(_, d)| d > 0.0))
                .collect();
            let start_run = full.iter().position(|&f| !f).unwrap_or(legs - 1);
            let goal_run = full.iter().rposition(|&f| !f).unwrap_or(0);
            for (i, leg) in route.windows(2).enumerate() {
                let mut allowed = 0.0f64;
                if i <= start_run {
                    allowed = allowed.max(held_outline_depth(route[0], &outline, min, max));
                }
                if i >= goal_run {
                    allowed = allowed.max(held_outline_depth(route[legs], &outline, min, max));
                }
                for (c, depth) in along(leg, min, max) {
                    assert!(
                        depth <= allowed + DEPTH_TOLERANCE_M,
                        "{route:?}: the square at {c:?} is {depth:.4} m into {}, allowed \
                         {allowed:.4} m",
                        o.id
                    );
                }
            }
        }
    }

    /// a held 0.88 m square turned 45 degrees, from the open field to a goal
    /// between the shipped red tower, the red depot and the wall, the
    /// square's corner past the wall and 0.27 m into the depot. The way in
    /// rounds the tower's south-east corner beside the wall, where the
    /// field bounds hold every node out. The wall-band retry admits the
    /// tower's arc nodes out to the goal's own distance from the wall, and
    /// the route arrives through one, cached or not, no deeper into the
    /// depot than the goal stands.
    #[test]
    fn a_turned_square_reaches_a_goal_between_the_tower_and_the_wall() {
        let pack = shipped_pack();
        let square = square_footprint(0.44);
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(13.6956, 2.9607), Point2d::new(16.5118, 2.9168));
        let heading = std::f64::consts::FRAC_PI_4;
        let plan = |cache: Option<&crate::pathfinding::PlanGraphCache>| {
            crate::pathfinding::find_path_with_footprint_cached(
                &pack,
                start,
                goal,
                Alliance::Blue,
                square.circumradius_m(),
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(heading),
                cache,
            )
            .expect("a route in beside the tower")
            .waypoints
        };
        let route = plan(None);
        let cache = crate::pathfinding::PlanGraphCache::new();
        assert_eq!(plan(Some(&cache)), route);
        assert_eq!(plan(Some(&cache)), route);
        let reach = 0.44 * std::f64::consts::SQRT_2;
        let inner = &route[1..route.len() - 1];
        assert!(
            inner.iter().any(|p| p.x_m > pack.length_m - reach),
            "{route:?}"
        );
        assert!(route.iter().all(|p| p.x_m <= goal.x_m), "{route:?}");
        assert_turned_square_presses_no_deeper(&route, &hard, heading);
    }

    /// a held 0.88 m square parked over a 5 cm pole, the pole 0.3 m west of
    /// its center. Under the contact rule alone the square drives west over
    /// the pole: its center stays off the pole and contact is one run, but
    /// the pole passes under the square's middle. The square slides off the
    /// pole first and never reaches deeper than it stands.
    #[test]
    fn a_held_square_does_not_drive_over_a_pole_under_it() {
        let pack = parse_game_pack(
            "[meta]\nname = \"Pole\"\nyear = 2026\nversion = 1\n\n[field]\n\
             lengthM = 12.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n\
             [[obstacles]]\nid = \"pole\"\nshape = \"circle\"\ncenterM = [3.0, 2.0]\n\
             radiusM = 0.025\n",
        )
        .unwrap();
        let hard: Vec<&Obstacle> = pack.obstacles.iter().collect();
        let half = 0.44;
        let square = square_footprint(half);
        let start = Point2d::new(3.3, 2.0);
        assert!(held_square_depth(start, half, &hard[0].shape) > 0.1);
        for goal in [Point2d::new(1.0, 2.3), Point2d::new(1.0, 1.7)] {
            let route = crate::pathfinding::find_path_with_footprint(
                &pack,
                start,
                goal,
                Alliance::Blue,
                square.circumradius_m(),
                0,
                0,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(0.0),
            )
            .expect("a route off the pole")
            .waypoints;
            assert_held_square_presses_no_deeper(&route, &hard, half, "pole");
        }
    }

    /// a start 0.1 m off a 0.15 m post at the 0.4 m radius: every edge out
    /// of the post's band is in contact at each of its interior samples, and
    /// clear only at its far end, a ring node or the goal 5.2 m away. Such a
    /// run may end at the clear far end; the floor holds it no deeper than
    /// the start stands.
    #[test]
    fn a_start_beside_a_post_leaves_by_a_run_that_ends_at_the_far_end() {
        let pack = parse_game_pack(
            "[meta]\nname = \"Post\"\nyear = 2026\nversion = 1\n\n[field]\n\
             lengthM = 12.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n\
             [[obstacles]]\nid = \"post\"\nshape = \"circle\"\ncenterM = [10.0, 6.0]\n\
             radiusM = 0.15\n",
        )
        .unwrap();
        let hard: Vec<&Obstacle> = pack.obstacles.iter().collect();
        let r = 0.4;
        let (start, goal) = (
            Point2d::new(10.199665755649699, 6.157629505862019),
            Point2d::new(5.074377009514356, 7.239644824500663),
        );
        assert!((point_shape_distance(start, &hard[0].shape) - 0.1044).abs() < 1e-4);
        let route = point_mode_plan(&pack, start, goal, r);
        assert_route_presses_no_deeper(&route, &hard, r, "post");
    }

    /// a pack on a 12 x 8 m field holding one polygon, `vertices`
    fn polygon_pack(vertices: &[(f64, f64)]) -> GamePack {
        let points = vertices
            .iter()
            .map(|(x, y)| format!("[{x:?}, {y:?}]"))
            .collect::<Vec<_>>()
            .join(", ");
        parse_game_pack(&format!(
            "[meta]\nname = \"Polygon\"\nyear = 2026\nversion = 1\n\n[field]\n\
             lengthM = 12.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n\
             [[obstacles]]\nid = \"u\"\nshape = \"polygon\"\nverticesM = [{points}]\n"
        ))
        .expect("the polygon pack parses")
    }

    /// rectangles, each its min and max corner as `[x0, y0, x1, y1]`, as
    /// obstacles, for measuring a route against a concave shape's convex
    /// pieces
    fn rectangles(pieces: &[[f64; 4]]) -> Vec<Obstacle> {
        pieces
            .iter()
            .map(|&[x0, y0, x1, y1]| Obstacle {
                id: format!("piece {x0} {y0}"),
                shape: Shape::Rectangle {
                    min: Point2d::new(x0, y0),
                    max: Point2d::new(x1, y1),
                },
                alliance: Alliance::Neutral,
                note: None,
            })
            .collect()
    }

    fn held_square_plan(pack: &GamePack, start: Point2d, goal: Point2d) -> Option<Vec<Point2d>> {
        let square = square_footprint(0.44);
        crate::pathfinding::find_path_with_footprint(
            pack,
            start,
            goal,
            Alliance::Blue,
            square.circumradius_m(),
            0,
            0,
            &[],
            &[],
            Some(&square),
            &SweepHeading::Hold(0.0),
        )
        .map(|p| p.waypoints)
    }

    /// a held 0.88 m square 0.02 m into the left arm of a U, beside the
    /// notch, bound for goals up and to the left. The U's hull holds the
    /// notch, so read on the hull the start stands 0.42 m deep and a leg
    /// over the left arm's top, 0.39 m into the arm, reads no deeper. Read
    /// on the U's pieces (its two arms and its bar), every leg stays within
    /// 0.02 m of the left arm.
    #[test]
    fn a_square_beside_a_notch_goes_no_deeper_into_the_arm_it_touches() {
        let u = [
            (3.0, 2.0),
            (6.0, 2.0),
            (6.0, 4.0),
            (5.1, 4.0),
            (5.1, 3.0),
            (3.9, 3.0),
            (3.9, 4.0),
            (3.0, 4.0),
        ];
        let pack = polygon_pack(&u);
        let pieces = rectangles(&[
            [5.1, 2.0, 6.0, 4.0],
            [3.0, 2.0, 5.1, 3.0],
            [3.0, 3.0, 3.9, 4.0],
        ]);
        let pieces: Vec<&Obstacle> = pieces.iter().collect();
        let start = Point2d::new(4.32, 3.5);
        assert!((held_square_depth(start, 0.44, &pieces[2].shape) - 0.02).abs() < 1e-9);
        let mut routed = 0;
        for goal in [(3.3, 5.0), (3.6, 5.5), (3.5, 7.0), (4.0, 7.0)] {
            let goal = Point2d::new(goal.0, goal.1);
            if let Some(route) = held_square_plan(&pack, start, goal) {
                assert_held_square_presses_no_deeper(&route, &pieces, 0.44, "notch");
                routed += 1;
            }
        }
        assert!(routed > 0);
    }

    /// a held 0.88 m square in the notch of a U 3.2 m wide, 0.09 m into the
    /// bar. Read on the U's hull, the notch is solid, the square stands
    /// deep inside it, and no leg out of the notch keeps to that depth, so
    /// no route leaves. Read on the U's pieces it leaves by the notch's
    /// mouth to every goal, no deeper than 0.09 m into the bar and clear of
    /// the arms.
    #[test]
    fn a_square_parked_in_a_notch_leaves_by_its_mouth() {
        let u = [
            (2.0, 2.0),
            (6.0, 2.0),
            (6.0, 5.0),
            (5.6, 5.0),
            (5.6, 2.3),
            (2.4, 2.3),
            (2.4, 5.0),
            (2.0, 5.0),
        ];
        let pack = polygon_pack(&u);
        let pieces = rectangles(&[
            [5.6, 2.0, 6.0, 5.0],
            [2.0, 2.0, 5.6, 2.3],
            [2.0, 2.3, 2.4, 5.0],
        ]);
        let pieces: Vec<&Obstacle> = pieces.iter().collect();
        let start = Point2d::new(3.5, 2.65);
        assert!((held_square_depth(start, 0.44, &pieces[1].shape) - 0.09).abs() < 1e-9);
        for goal in [(9.0, 6.0), (1.0, 7.0), (4.0, 1.0), (4.0, 4.0), (5.3, 4.0)] {
            let goal = Point2d::new(goal.0, goal.1);
            let route = held_square_plan(&pack, start, goal)
                .unwrap_or_else(|| panic!("no route out of the notch to {goal:?}"));
            assert_held_square_presses_no_deeper(&route, &pieces, 0.44, "notch");
        }
    }

    /// a U whose notch is 0.6 m wide, at the 0.5 m radius: a start 0.1 m
    /// above the left arm and a goal 0.4 m above the right one. The direct
    /// edge stays in the U's band the whole way, one run, and passes 0.27 m
    /// from the right arm's inner corner. Depth is read on the whole U, so
    /// the run keeps the nearer end's 0.1 m and the edge is taken, as it is
    /// from a start inside the U as a region, whose run sets no floor.
    #[test]
    fn a_run_over_a_narrow_notch_reads_its_depth_on_the_whole_u() {
        let u = Obstacle {
            id: "u".into(),
            shape: Shape::Polygon {
                vertices: [
                    (2.0, 1.0),
                    (4.6, 1.0),
                    (4.6, 3.0),
                    (3.6, 3.0),
                    (3.6, 2.0),
                    (3.0, 2.0),
                    (3.0, 3.0),
                    (2.0, 3.0),
                ]
                .iter()
                .map(|&(x, y)| Point2d::new(x, y))
                .collect(),
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let obstacles = [&u];
        let r = 0.5;
        let corner = Point2d::new(3.6, 3.0);
        let goal = Point2d::new(4.4, 3.4);
        assert!((point_shape_distance(goal, &u.shape) - 0.4).abs() < 1e-9);
        let direct_to = |start: Point2d, goal: Point2d, escapable: &[usize]| {
            let graph = VisibilityGraph::build_from_obstacles_prefab(
                start,
                goal,
                &obstacles,
                r,
                &[],
                &[],
                None,
                &SweepHeading::Travel,
                escapable,
                None,
            );
            graph.has_edge(graph.start_index(), graph.end_index())
        };
        let direct = |start: Point2d, escapable: &[usize]| direct_to(start, goal, escapable);
        let parked = Point2d::new(2.5, 3.1);
        assert!((distance_point_to_segment(corner, parked, goal) - 0.2704).abs() < 1e-4);
        assert!(direct(parked, &[]), "passes 0.27 m from the right arm");
        let inside = Point2d::new(2.5, 2.8);
        assert!(point_in_shape(inside, &u.shape));
        assert!(distance_point_to_segment(corner, inside, goal) < 0.141);
        assert!(
            direct(inside, &[0]),
            "leaves the region 0.14 m from the right arm, in the start's run"
        );
        // a goal parked as near the right arm as the edge passes it takes
        // the edge
        assert!(direct_to(parked, Point2d::new(4.4, 3.1), &[]));
    }

    /// how much of `route`, by length, runs with the center outside `pack`'s
    /// field bounds
    fn outside_the_field(pack: &GamePack, route: &[Point2d]) -> f64 {
        let (lo, hi) = pack.coordinate_bounds();
        route
            .windows(2)
            .map(|w| {
                let steps = 1000;
                let out = (0..steps)
                    .filter(|&k| {
                        let t = (k as f64 + 0.5) / steps as f64;
                        let x = w[0].x_m + (w[1].x_m - w[0].x_m) * t;
                        let y = w[0].y_m + (w[1].y_m - w[0].y_m) * t;
                        x < lo.x_m || x > hi.x_m || y < lo.y_m || y > hi.y_m
                    })
                    .count();
                distance(w[0], w[1]) * out as f64 / steps as f64
            })
            .sum()
    }

    /// smoothing keeps an end outside the field on its own way in: a
    /// shortcut from it comes into the field within two corner radii past
    /// its way straight in, as its graph edges do. On the shipped pack a
    /// 0.88 m square held square to the field, starting 0.23 m past the top
    /// wall near the blue end and bound for the red end, comes in by a
    /// node 0.66 m below the wall, 4.2 m along it, and keeps 1.13 m of its
    /// route outside. The shortcut from the start straight to the next
    /// node, 11.5 m along, runs 2.99 m outside and is not taken.
    #[test]
    fn a_smoothed_route_from_outside_the_field_comes_in_by_its_own_way() {
        let pack = shipped_pack();
        let square = square_footprint(0.44);
        let route = crate::pathfinding::find_path_with_footprint(
            &pack,
            Point2d::new(1.6055, 8.2993),
            Point2d::new(15.9582, 4.1626),
            Alliance::Blue,
            square.circumradius_m(),
            pack.default_avoid_mask(),
            0,
            &[],
            &[],
            Some(&square),
            &SweepHeading::Hold(0.0),
        )
        .expect("a route")
        .waypoints;
        let spent = outside_the_field(&pack, &route);
        assert!(spent < 1.2, "{spent:.2} m outside the field: {route:?}");
    }

    /// an end outside the field bounds takes its own way in: it enables
    /// wall-band nodes only within two corner radii of itself or at an
    /// obstacle it is parked against, and its own edges come into the field
    /// within two corner radii past its way straight in. On the Field pack,
    /// a goal 0.38 m past the bottom wall at the far end of the field,
    /// reached at the 0.51 m radius, a start 0.06 m past that wall and a
    /// start 0.25 m past the top wall, each bound for the far end at 0.4 m,
    /// keep less than 0.75 m, 0.5 m and 0.5 m of their route with the
    /// center outside the field.
    #[test]
    fn an_end_outside_the_field_widens_the_wall_band_only_near_itself() {
        let pack = field_pack();
        let outside = |route: &[Point2d]| outside_the_field(&pack, route);
        for (alliance, r, start, goal, most) in [
            (
                Alliance::Blue,
                0.51,
                (0.8864, 0.6489),
                (15.7454, -0.3779),
                0.75,
            ),
            (
                Alliance::Red,
                0.4,
                (0.1456, -0.0576),
                (14.5616, 0.3705),
                0.5,
            ),
            (Alliance::Red, 0.4, (3.3661, 8.3155), (16.1054, 6.4381), 0.5),
        ] {
            let route = crate::pathfinding::find_path(
                &pack,
                Point2d::new(start.0, start.1),
                Point2d::new(goal.0, goal.1),
                alliance,
                r,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
            )
            .expect("a route")
            .waypoints;
            let spent = outside(&route);
            assert!(spent < most, "{spent:.2} m outside the field: {route:?}");
        }
    }

    /// a chevron read whole: a start 0.4 m off its left wing and a goal
    /// off its right, at 0.622 m, route over its point, where both wings
    /// meet. Read piece by piece, the point belonged to the right wing too,
    /// which neither end stood near, and held the start's run the full
    /// radius off it; no route was left.
    #[test]
    fn a_route_over_a_chevrons_point_keeps_its_depth_on_the_whole_chevron() {
        let pack = parse_game_pack(
            r#"
[meta]
name = "Chevron"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "chevron"
shape = "polygon"
verticesM = [[12.0, 1.0], [13.5, 2.2], [15.0, 1.0], [13.5, 4.0]]
"#,
        )
        .expect("pack parses");
        let r = 0.622;
        let route = point_mode_plan(
            &pack,
            Point2d::new(11.682, 1.627),
            Point2d::new(15.183, 1.36),
            r,
        );
        let chevron: Vec<&Obstacle> = pack.obstacles.iter().collect();
        assert_runs_press_no_deeper(&route, &chevron, r, "the chevron");
    }

    /// an end outside the field bounds enables a wall-band node on its way
    /// in: within two corner radii of it, or beside an obstacle it is
    /// parked against, however far along that obstacle. A start 0.1 m past
    /// the bottom wall, parked under a bar that runs 3 m along it, enables
    /// a node 0.2 m off the wall at the bar's far end, 2.6 m away; the same
    /// node past the bar's end, clear of it, it does not.
    #[test]
    fn an_end_outside_the_field_enables_wall_nodes_along_what_it_is_parked_against() {
        let bar = region("bar", &[(2.0, 0.3), (5.0, 0.3), (5.0, 0.8), (2.0, 0.8)]);
        let hard = [&bar];
        let bounds = [crate::field::KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(10.0, 6.0),
        }];
        let r = 0.5;
        let (start, goal) = (Point2d::new(2.2, -0.1), Point2d::new(8.0, 4.0));
        let plan = PlanSweep::new(
            start,
            goal,
            &hard,
            r,
            None,
            &SweepHeading::Travel,
            &[],
            None,
        );
        assert!(point_shape_distance(start, &bar.shape) < r);
        assert!(plan.enables_wall_node(Point2d::new(4.8, 0.2), &hard, &bounds, r));
        assert!(!plan.enables_wall_node(Point2d::new(8.0, 0.2), &hard, &bounds, r));
        assert!(plan.enables_wall_node(Point2d::new(2.9, 0.2), &hard, &bounds, r));
    }

    /// two slide lines that are one line give one slide-out node. A start
    /// 0.3 m off a 12-gon's side slides along that side's line and along the
    /// line supporting the 12-gon at its nearest point, the same line; the
    /// two, rounding their directions apart, landed one ulp apart, and a
    /// plan with the cache and one without took a different one of them.
    #[test]
    fn slide_lines_that_are_one_line_give_one_node() {
        let twelve = region(
            "twelve",
            &[
                (5.546325, 2.082783),
                (5.20913, 2.515643),
                (4.700681, 2.721914),
                (4.157217, 2.646325),
                (3.724357, 2.30913),
                (3.518086, 1.800681),
                (3.593675, 1.257217),
                (3.93087, 0.824357),
                (4.439319, 0.618086),
                (4.982783, 0.693675),
                (5.415643, 1.03087),
                (5.621914, 1.539319),
            ],
        );
        let hard = [&twelve];
        let r = 0.4;
        let start = Point2d::new(3.8725325162393087, 0.5054703832911803);
        let plan = PlanSweep::new(
            start,
            Point2d::new(10.98, 6.21),
            &hard,
            r,
            None,
            &SweepHeading::Travel,
            &[],
            None,
        );
        let nodes = &plan.extras(Retry::Slides, &hard, r, &[], &[]).nodes;
        assert!(!nodes.is_empty());
        for (i, &a) in nodes.iter().enumerate() {
            for &b in &nodes[i + 1..] {
                assert!(distance(a, b) > SAME_NODE_M, "{a:?} and {b:?}");
            }
        }
    }

    fn chevron_field() -> GamePack {
        parse_game_pack(
            r#"
[meta]
name = "Chevron"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "chevron"
shape = "polygon"
verticesM = [[12.0, 1.0], [13.5, 2.2], [15.0, 1.0], [13.5, 4.0]]
"#,
        )
        .expect("pack parses")
    }

    /// a start in a chevron's notch, 0.57 m under its inner corner, at the
    /// 0.5 m radius, leaves by a contact run whose depth is read on the whole
    /// chevron: read on the piece nearest the start alone, the run's first
    /// leg passed the other wing 0.40 m nearer than the start stands.
    #[test]
    fn a_run_out_of_a_chevrons_notch_keeps_its_depth_on_both_wings() {
        let pack = chevron_field();
        let r = 0.5;
        let route = point_mode_plan(
            &pack,
            Point2d::new(13.571, 1.628),
            Point2d::new(4.032, 5.521),
            r,
        );
        let chevron: Vec<&Obstacle> = pack.obstacles.iter().collect();
        assert_runs_press_no_deeper(&route, &chevron, r, "the chevron");
    }

    /// a start 0.1 m above the left arm of a U whose notch is 0.979 m wide,
    /// at the 0.5 m radius, bound for a point past the right arm. The
    /// straight edge at 0.1 m over both arms leaves the U's band over the
    /// notch by only 0.39 mm and comes back 0.4 m into it over the right arm:
    /// a second run, which no end anchors, and the edge is refused. A run
    /// starts only at the depth tolerance into the band, so the graze over
    /// the notch ends the start's run.
    #[test]
    fn a_run_that_grazes_the_bands_edge_ends_there() {
        let u = region(
            "u",
            &[
                (2.0, 1.0),
                (4.979, 1.0),
                (4.979, 3.0),
                (3.979, 3.0),
                (3.979, 1.5),
                (3.0, 1.5),
                (3.0, 3.0),
                (2.0, 3.0),
            ],
        );
        let obstacles = [&u];
        let (start, goal) = (Point2d::new(2.5, 3.1), Point2d::new(5.6, 3.1));
        let over_the_notch = distance(Point2d::new(3.0, 3.0), Point2d::new(3.4895, 3.1));
        assert!(over_the_notch > 0.5 - DEPTH_TOLERANCE_M && over_the_notch < 0.5);
        let graph = VisibilityGraph::build_from_obstacles_prefab(
            start,
            goal,
            &obstacles,
            0.5,
            &[],
            &[],
            None,
            &SweepHeading::Travel,
            &[],
            None,
        );
        assert!(!graph.has_edge(graph.start_index(), graph.end_index()));
    }

    /// how deep a square of half-width `half`, held square and centered at
    /// `c`, reaches into the convex counter-clockwise `ring`: the least
    /// overlap along its axes and the ring's side normals, zero apart
    fn held_square_ring_depth(c: Point2d, half: f64, ring: &[Point2d]) -> f64 {
        let n = ring.len();
        let mut axes = vec![(1.0, 0.0), (0.0, 1.0)];
        axes.extend((0..n).filter_map(|i| outward_normal(ring[i], ring[(i + 1) % n])));
        axes.iter()
            .map(|&(nx, ny)| {
                let at = c.x_m * nx + c.y_m * ny;
                let reach = half * (nx.abs() + ny.abs());
                let (lo, hi) = ring
                    .iter()
                    .map(|p| p.x_m * nx + p.y_m * ny)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                        (lo.min(v), hi.max(v))
                    });
                (at + reach - lo).min(hi - (at - reach))
            })
            .fold(f64::INFINITY, f64::min)
            .max(0.0)
    }

    /// a held 0.88 m square bound for goals under an L traced with 128
    /// points, each up to 0.1 mm off the L's sides: the tracing's jitter
    /// cuts the L into dozens of slivers, and read sliver by sliver a goal
    /// reaches into only a few of them, so a run along the L's underside
    /// reached into the rest past the surface and the goal at (6.2, 1.93)
    /// got no route. The slivers merge back within 0.5 mm, both goals route
    /// along the underside, and no leg reaches into a merged piece more
    /// than 1 mm deeper than its ends do.
    #[test]
    fn a_square_arrives_under_a_traced_outline() {
        let ring = crate::geometry::tests::traced_l(1e-4);
        let vertices = ring
            .iter()
            .map(|p| format!("[{:?}, {:?}]", p.x_m, p.y_m))
            .collect::<Vec<_>>()
            .join(", ");
        let pack = parse_game_pack(&format!(
            r#"
[meta]
name = "Traced"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "tracedL"
shape = "polygon"
verticesM = [{vertices}]
"#
        ))
        .expect("pack parses");
        let pieces: Vec<Vec<Point2d>> = crate::geometry::merge_pieces(
            crate::geometry::convex_pieces(&pack.obstacles[0].shape).expect("not convex"),
        )
        .into_iter()
        .map(|(piece, _)| piece)
        .collect();
        let start = Point2d::new(3.534, 3.233);
        for (goal, piece) in [Point2d::new(5.577, 1.922), Point2d::new(6.2, 1.93)]
            .into_iter()
            .flat_map(|goal| pieces.iter().map(move |piece| (goal, piece)))
        {
            let route = held_square_plan(&pack, start, goal).expect("a route under the L");
            let depth = |c: Point2d| held_square_ring_depth(c, 0.44, piece);
            let allowed = depth(start).max(depth(goal)) + DEPTH_TOLERANCE_M;
            for leg in route.windows(2) {
                for k in 0..=400 {
                    let t = k as f64 / 400.0;
                    let c = Point2d::new(
                        leg[0].x_m + (leg[1].x_m - leg[0].x_m) * t,
                        leg[0].y_m + (leg[1].y_m - leg[0].y_m) * t,
                    );
                    assert!(
                        depth(c) <= allowed,
                        "{c:?} of {route:?}: {} m deep",
                        depth(c)
                    );
                }
            }
        }
    }

    fn traced_pack(ring: &[Point2d]) -> GamePack {
        let vertices = ring
            .iter()
            .map(|p| format!("[{:?}, {:?}]", p.x_m, p.y_m))
            .collect::<Vec<_>>()
            .join(", ");
        parse_game_pack(&format!(
            r#"
[meta]
name = "Traced"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "traced"
shape = "polygon"
verticesM = [{vertices}]
"#
        ))
        .expect("pack parses")
    }

    /// how far the convex `outline` (robot-relative) centered at `c`
    /// overlaps the convex `ring`: the least overlap of the two across every
    /// side's normal of either, negative when they stand apart. Along a
    /// straight move of the center each normal's overlap is the lesser of
    /// two linear functions, so the whole is concave.
    fn outline_overlap(c: Point2d, outline: &[Point2d], ring: &[Point2d]) -> f64 {
        let placed: Vec<Point2d> = outline
            .iter()
            .map(|p| Point2d::new(c.x_m + p.x_m, c.y_m + p.y_m))
            .collect();
        let normals = |r: &[Point2d]| {
            (0..r.len())
                .filter_map(|i| outward_normal(r[i], r[(i + 1) % r.len()]))
                .collect::<Vec<_>>()
        };
        let span = |r: &[Point2d], (nx, ny): (f64, f64)| {
            r.iter()
                .map(|p| p.x_m * nx + p.y_m * ny)
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                    (lo.min(v), hi.max(v))
                })
        };
        normals(&placed)
            .into_iter()
            .chain(normals(ring))
            .map(|n| {
                let ((a0, a1), (b0, b1)) = (span(&placed, n), span(ring, n));
                (a1 - b0).min(b1 - a0)
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// how far the convex `outline` centered at `c` reaches into the convex
    /// `ring`, zero when they stand apart ([`outline_overlap`])
    fn outline_ring_depth(c: Point2d, outline: &[Point2d], ring: &[Point2d]) -> f64 {
        outline_overlap(c, outline, ring).max(0.0)
    }

    /// the deepest the convex `outline` reaches into the convex `ring` as its
    /// center moves from `a` to `b`: the overlap is concave along the move,
    /// so a ternary search closes on its peak
    fn deepest_along(a: Point2d, b: Point2d, outline: &[Point2d], ring: &[Point2d]) -> f64 {
        let at = |t: f64| {
            let c = Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t);
            outline_overlap(c, outline, ring)
        };
        let (mut lo, mut hi) = (0.0f64, 1.0f64);
        for _ in 0..100 {
            let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if at(m1) < at(m2) {
                lo = m1;
            } else {
                hi = m2;
            }
        }
        at(0.0).max(at(1.0)).max(at((lo + hi) / 2.0)).max(0.0)
    }

    /// a footprint's route keeps each piece of a traced obstacle to one
    /// contact run from each end: a leg reaches into a piece no deeper than
    /// the start does while the start's run with that piece lasts (through
    /// the first leg not in contact with it all the way), no deeper than
    /// the goal from the goal's run on, and not at all between, beyond the
    /// tolerance. `outline` is the footprint's convex outline as the plan
    /// carries it, robot-relative.
    fn assert_one_run_per_piece(
        route: &[Point2d],
        pieces: &[Vec<Point2d>],
        outline: &[Point2d],
        label: &str,
    ) {
        let legs = route.len() - 1;
        let sample = |a: Point2d, b: Point2d, k: usize, steps: usize| {
            let t = k as f64 / steps as f64;
            Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t)
        };
        for piece in pieces {
            let depth = |c: Point2d| outline_ring_depth(c, outline, piece);
            let touching = |a: Point2d, b: Point2d| {
                let steps = (distance(a, b) / 0.01).ceil().max(1.0) as usize;
                (0..=steps).all(|k| depth(sample(a, b, k, steps)) > 0.0)
            };
            let full: Vec<bool> = route.windows(2).map(|w| touching(w[0], w[1])).collect();
            let start_run = full.iter().position(|&f| !f).unwrap_or(legs - 1);
            let goal_run = full.iter().rposition(|&f| !f).unwrap_or(0);
            for (i, leg) in route.windows(2).enumerate() {
                let mut allowed = 0.0f64;
                if i <= start_run {
                    allowed = allowed.max(depth(route[0]));
                }
                if i >= goal_run {
                    allowed = allowed.max(depth(route[legs]));
                }
                let deepest = deepest_along(leg[0], leg[1], outline, piece);
                assert!(
                    deepest <= allowed + DEPTH_TOLERANCE_M,
                    "{label}: leg {i} of {route:?} reaches {deepest:.5} m into a piece, allowed {allowed:.5} m",
                );
            }
        }
    }

    /// the outline a held or turning footprint is carried with, robot-relative
    fn carried_outline(
        footprint: &crate::field::RobotFootprint,
        sweep: &SweepHeading,
    ) -> Vec<Point2d> {
        SweepCtx::new(footprint.circumradius_m(), Some(footprint), sweep, &[])
            .field_frame_hull()
            .expect("a held or turning outline")
            .ring
            .clone()
    }

    /// a footprint's route touches a shape, read on `pieces` (its split,
    /// unmerged), in one run from each end: from the start's first sample
    /// clear of it to the goal's last, no sample reaches into any piece
    /// deeper than the tolerance
    fn assert_contact_with_shape_ends_once(
        route: &[Point2d],
        pieces: &[Vec<Point2d>],
        outline: &[Point2d],
        label: &str,
    ) {
        let samples: Vec<Point2d> = route
            .windows(2)
            .flat_map(|leg| {
                let steps = (distance(leg[0], leg[1]) / 0.005).ceil().max(1.0) as usize;
                (0..steps).map(move |k| {
                    let t = k as f64 / steps as f64;
                    Point2d::new(
                        leg[0].x_m + (leg[1].x_m - leg[0].x_m) * t,
                        leg[0].y_m + (leg[1].y_m - leg[0].y_m) * t,
                    )
                })
            })
            .chain(route.last().copied())
            .collect();
        let depth = |c: Point2d| {
            pieces
                .iter()
                .map(|piece| outline_ring_depth(c, outline, piece))
                .fold(0.0, f64::max)
        };
        let clear: Vec<bool> = samples.iter().map(|&c| depth(c) <= 0.0).collect();
        let (Some(first), Some(last)) = (
            clear.iter().position(|&c| c),
            clear.iter().rposition(|&c| c),
        ) else {
            return;
        };
        for &c in &samples[first..=last] {
            assert!(
                depth(c) <= DEPTH_TOLERANCE_M,
                "{label}: {c:?} of {route:?} comes back {:.4} m into the shape",
                depth(c)
            );
        }
    }

    /// a held 0.88 m square 0.287 m into the left arm of a U traced with
    /// 128 points, 0.05 mm and 0.1 mm of jitter, bound out past the arm.
    /// Contact with a piece ends once along a run and does not begin again:
    /// a route that slides off the arm along the bar, leaves the U as it
    /// climbs the notch and comes back into the arm 0.287 m deep near its
    /// top, the start's depth there, is a second run with that arm, and is
    /// refused. Read on the U's unmerged pieces, the route's contact with
    /// the U ends once: a merged piece spanning the notch would read the
    /// climb as still in contact.
    #[test]
    fn a_run_off_a_traced_arm_does_not_come_back_into_it() {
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
        for jitter in [5e-5, 1e-4] {
            let pack = traced_pack(&crate::geometry::tests::traced(&corners, 128, jitter));
            let pieces: Vec<Vec<Point2d>> = crate::geometry::merge_pieces(
                crate::geometry::convex_pieces(&pack.obstacles[0].shape).expect("not convex"),
            )
            .into_iter()
            .map(|(piece, _)| piece)
            .collect();
            let (start, goal) = (
                Point2d::new(3.652863, 2.88088),
                Point2d::new(0.751778, 3.124317),
            );
            let route = held_square_plan(&pack, start, goal).expect("a route out of the notch");
            let outline = carried_outline(&square_footprint(0.44), &SweepHeading::Hold(0.0));
            let label = format!("{jitter} m of jitter");
            assert_one_run_per_piece(&route, &pieces, &outline, &label);
            assert_contact_with_shape_ends_once(
                &route,
                &crate::geometry::convex_pieces(&pack.obstacles[0].shape).expect("not convex"),
                &outline,
                &label,
            );
        }
    }

    /// a 0.88 m square turning from 0 to 90 degrees, parked against the
    /// right arm of a U traced with 200 points and 0.1 mm of jitter,
    /// reaching past the arm's inner face into the bar, bound past the left
    /// arm. Its run slides round the arm's foot and under the bar, contact
    /// with the bar's piece and the slivers along the inner face ending as
    /// it slides off them. Along the start's run a node takes on no piece
    /// the one before it does not touch, so the run under the bar does not
    /// come back up into them 0.1 m deep, and the route keeps each piece to
    /// one contact run.
    #[test]
    fn a_run_round_a_traced_u_does_not_come_back_into_a_piece_it_left() {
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
        let pack = traced_pack(&crate::geometry::tests::traced_from(&corners, 200, 1e-4, 0));
        let pieces: Vec<Vec<Point2d>> = crate::geometry::merge_pieces(
            crate::geometry::convex_pieces(&pack.obstacles[0].shape).expect("not convex"),
        )
        .into_iter()
        .map(|(piece, _)| piece)
        .collect();
        let square = square_footprint(0.44);
        let sweep = SweepHeading::Rotating {
            start_rad: 0.0,
            targets_rad: vec![std::f64::consts::FRAC_PI_2],
        };
        let outline = carried_outline(&square, &sweep);
        let (start, goal) = (Point2d::new(5.2245, 2.4788), Point2d::new(2.9504, 4.183));
        let route = crate::pathfinding::find_path_with_footprint(
            &pack,
            start,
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
        .expect("a route round the U")
        .waypoints;
        assert_one_run_per_piece(&route, &pieces, &outline, "round the U");
    }

    /// a traced obstacle's case: the jitter, the tracing, the heading, and
    /// the start and goal
    type TracedCase<'a> = (f64, u64, &'a SweepHeading, (f64, f64), (f64, f64));

    /// the L from (4, 2.3) to (7, 5) traced with 128 points, a 0.88 m square
    /// planned on each tracing: `cases` hold the jitter, the tracing
    /// ([`crate::geometry::tests::traced_from`]), the heading and the start
    /// and goal. Every case routes, keeping each merged piece to one
    /// contact run.
    fn assert_traced_l_routes_keep_one_run(cases: &[TracedCase]) {
        let corners = [
            (4.0, 2.3),
            (7.0, 2.3),
            (7.0, 2.8),
            (4.5, 2.8),
            (4.5, 5.0),
            (4.0, 5.0),
        ];
        let square = square_footprint(0.44);
        for &(jitter, tracing, sweep, (sx, sy), (gx, gy)) in cases {
            let pack = traced_pack(&crate::geometry::tests::traced_from(
                &corners, 128, jitter, tracing,
            ));
            let pieces: Vec<Vec<Point2d>> = crate::geometry::merge_pieces(
                crate::geometry::convex_pieces(&pack.obstacles[0].shape).expect("not convex"),
            )
            .into_iter()
            .map(|(piece, _)| piece)
            .collect();
            let route = crate::pathfinding::find_path_with_footprint(
                &pack,
                Point2d::new(sx, sy),
                Point2d::new(gx, gy),
                Alliance::Blue,
                square.circumradius_m(),
                0,
                0,
                &[],
                &[],
                Some(&square),
                sweep,
            )
            .expect("a route")
            .waypoints;
            assert_one_run_per_piece(
                &route,
                &pieces,
                &carried_outline(&square, sweep),
                &format!("{jitter} m, tracing {tracing}, {sweep:?}"),
            );
        }
    }

    /// 0.88 m squares held at 45 degrees, parked under L shapes traced with
    /// 128 points and 2 and 5 mm of jitter. Along the start's run a piece's
    /// floor is the start's depth only while the node nearer the start
    /// touches the piece; past that the piece holds the full clearance. A
    /// run edge between two nodes clear of a piece the run has left can
    /// still cut back into it, the overlap along a straight edge being
    /// concave: read at the start's depth, such edges took routes 1.6 and
    /// 3.1 mm deeper than their start.
    #[test]
    fn a_piece_a_run_has_left_holds_the_full_clearance() {
        let held = SweepHeading::Hold(std::f64::consts::FRAC_PI_4);
        assert_traced_l_routes_keep_one_run(&[
            (
                2e-3,
                8,
                &held,
                (4.436723338330078, 2.1226132151534998),
                (3.7939974359699016, 7.925318055197505),
            ),
            (
                5e-3,
                19,
                &held,
                (7.446206355184442, 2.4587570386520894),
                (1.8077969701512568, 0.954640961398959),
            ),
        ]);
    }

    /// 0.88 m squares held at 45 degrees and turning from 0 to 90 degrees,
    /// parked against L shapes traced with 128 points and 0.5 to 5 mm of
    /// jitter, among the slivers the jitter leaves. An edge into a contact
    /// node from outside its run is anchored at the node and may come the
    /// tolerance deeper than it, so a node up to the tolerance deeper than
    /// the goal would put such a leg up to twice the tolerance deeper than
    /// the goal (on these tracings 1.01 to 1.18 mm); such a node keeps to
    /// its run's edges. Every route keeps each piece to one contact run
    /// within the tolerance.
    #[test]
    fn an_edge_into_a_contact_node_takes_the_tolerance_once() {
        let turning = SweepHeading::Rotating {
            start_rad: 0.0,
            targets_rad: vec![std::f64::consts::FRAC_PI_2],
        };
        let held = SweepHeading::Hold(std::f64::consts::FRAC_PI_4);
        let cases = [
            (
                5e-4,
                3,
                &turning,
                (4.276669772525965, 2.274389209140021),
                (2.9765100266199642, 5.59768587510411),
            ),
            (
                2e-3,
                0,
                &turning,
                (4.323495256573481, 5.556106241565376),
                (9.270627277154269, 5.24982351948),
            ),
            (
                2e-3,
                7,
                &held,
                (4.160274038043526, 1.8920574384662827),
                (3.5616264994185776, 2.9396650026116404),
            ),
            (
                2e-3,
                7,
                &turning,
                (4.349820459788139, 5.023284681233901),
                (4.0891861418971756, 1.8856037460757262),
            ),
            (
                5e-3,
                1,
                &turning,
                (4.340961172182939, 5.557445923670068),
                (9.270627277154269, 5.24982351948),
            ),
        ];
        assert_traced_l_routes_keep_one_run(&cases);
    }

    /// 0.88 m squares held at 0 and 45 degrees and one turning from 0 to 90
    /// degrees, among U shapes traced with 128 and 200 points, 0.05 and 0.1
    /// mm of jitter, three tracings of each. From ends parked against the
    /// U, some reaching past an arm's face into the pieces behind it (the
    /// pairs a 32,000-plan sweep of 40 tracings found leaving a piece and
    /// coming back into it, 4 to 475 mm too deep), and from random starts
    /// parked up to 0.4 m into it: every route keeps each of its merged
    /// pieces to one contact run from each end.
    #[test]
    fn routes_among_traced_us_keep_each_piece_to_one_run() {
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
        let outline: Vec<Point2d> = corners.iter().map(|&(x, y)| Point2d::new(x, y)).collect();
        let u = Shape::Polygon {
            vertices: outline.clone(),
        };
        let square = square_footprint(0.44);
        let sweeps = [
            SweepHeading::Hold(0.0),
            SweepHeading::Hold(std::f64::consts::FRAC_PI_4),
            SweepHeading::Rotating {
                start_rad: 0.0,
                targets_rad: vec![std::f64::consts::FRAC_PI_2],
            },
        ];
        // a start and a goal, (x, y) each
        type Pair = ((f64, f64), (f64, f64));
        // by sweep, the parked pairs
        let found: [&[Pair]; 3] = [
            &[
                ((3.652863, 2.88088), (0.751778, 3.124317)),
                ((0.9056, 5.4975), (3.6551, 2.8503)),
                ((1.2563, 1.9498), (3.8354, 2.5069)),
                ((2.1466, 0.3713), (3.7512, 2.8696)),
                ((3.5133, 2.7736), (0.2479, 6.4982)),
                ((2.2089, 5.1683), (3.8864, 2.6862)),
                ((3.6506, 4.2522), (1.8373, 2.7195)),
            ],
            &[
                ((5.2594, 2.7458), (4.0489, 3.077)),
                ((3.5732, 3.8286), (2.4013, 2.0785)),
                ((3.5213, 2.9298), (2.6206, 4.2463)),
            ],
            &[
                ((5.2245, 2.4788), (2.9504, 4.183)),
                ((1.0081, 0.7821), (3.6473, 2.6332)),
                ((3.515, 2.5981), (1.0164, 4.5333)),
                ((5.318, 2.4559), (0.2316, 3.37)),
                ((3.3294, 1.5319), (3.6689, 2.6664)),
                ((3.9709, 2.5489), (2.2981, 1.0235)),
                ((1.7815, 1.4618), (3.8684, 2.6273)),
            ],
        ];
        let mut seed = 0x0e5c_a9e5_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        // the random pairs drawn up front, then each tracing planned on its
        // own thread
        // points, jitter, tracing, and by sweep the pairs to plan
        type Tracing = (usize, f64, u64, Vec<Vec<(Point2d, Point2d)>>);
        let tracings: Vec<Tracing> = [128, 200]
            .into_iter()
            .flat_map(|points| [5e-5, 1e-4].map(move |jitter| (points, jitter)))
            .flat_map(|(points, jitter)| (0..3).map(move |tracing| (points, jitter, tracing)))
            .map(|(points, jitter, tracing)| {
                let pairs = found
                    .iter()
                    .map(|found| {
                        let mut pairs: Vec<(Point2d, Point2d)> = found
                            .iter()
                            .map(|&((sx, sy), (gx, gy))| {
                                (Point2d::new(sx, sy), Point2d::new(gx, gy))
                            })
                            .collect();
                        for _ in 0..2 {
                            // a start parked against the U, its center outside
                            // it and within 0.4 m of it; a goal anywhere clear
                            // of it
                            let mut clear = |x: (f64, f64), y: (f64, f64), within: f64| loop {
                                let p = Point2d::new(x.0 + x.1 * next(), y.0 + y.1 * next());
                                let off = point_shape_distance(p, &u);
                                if !point_in_polygon(p, &outline) && off > 0.04 && off < within {
                                    break p;
                                }
                            };
                            let start = clear((2.4, 3.4), (1.4, 3.7), 0.4);
                            let goal = clear((0.7, 10.6), (0.7, 6.6), f64::INFINITY);
                            pairs.push((start, goal));
                        }
                        pairs
                    })
                    .collect();
                (points, jitter, tracing, pairs)
            })
            .collect();
        let routed: usize = std::thread::scope(|scope| {
            let runs: Vec<_> = tracings
                .iter()
                .map(|(points, jitter, tracing, pairs)| {
                    let (sweeps, square, corners) = (&sweeps, &square, &corners);
                    scope.spawn(move || {
                        let ring = crate::geometry::tests::traced_from(
                            corners, *points, *jitter, *tracing,
                        );
                        let pack = traced_pack(&ring);
                        let pieces: Vec<Vec<Point2d>> = crate::geometry::merge_pieces(
                            crate::geometry::convex_pieces(&pack.obstacles[0].shape)
                                .expect("not convex"),
                        )
                        .into_iter()
                        .map(|(piece, _)| piece)
                        .collect();
                        let mut routed = 0;
                        for (sweep, pairs) in sweeps.iter().zip(pairs) {
                            let carried = carried_outline(square, sweep);
                            for &(start, goal) in pairs {
                                let Some(route) = crate::pathfinding::find_path_with_footprint(
                                    &pack,
                                    start,
                                    goal,
                                    Alliance::Blue,
                                    square.circumradius_m(),
                                    0,
                                    0,
                                    &[],
                                    &[],
                                    Some(square),
                                    sweep,
                                )
                                .map(|p| p.waypoints) else {
                                    continue;
                                };
                                routed += 1;
                                assert_one_run_per_piece(
                                    &route,
                                    &pieces,
                                    &carried,
                                    &format!(
                                        "{points} points, {jitter} m, tracing {tracing}, {sweep:?}"
                                    ),
                                );
                            }
                        }
                        routed
                    })
                })
                .collect();
            runs.into_iter()
                .map(|run| run.join().expect("a tracing's routes keep to one run"))
                .sum()
        });
        assert!(routed >= 150, "{routed} routes");
    }

    /// two packs with different concave polygons at obstacle 0, a U and an
    /// L traced with 128 points, planned in turn through one plan cache:
    /// each plan agrees to the bit with the same plan made without a
    /// cache. The convex pieces a cache entry keeps
    /// ([`CornerSubgraph::pieces`]) are read only for the polygon they were
    /// split from: the U's pieces, kept in a store a plan over the L then
    /// takes them from ([`SweepCtx::seed_pieces`]), leave the L read by its
    /// own pieces and merge slacks.
    #[test]
    fn kept_pieces_serve_only_the_polygon_they_were_split_from() {
        let u = crate::geometry::tests::traced(
            &[
                (3.0, 2.0),
                (5.2, 2.0),
                (5.2, 4.5),
                (4.7, 4.5),
                (4.7, 2.5),
                (3.5, 2.5),
                (3.5, 4.5),
                (3.0, 4.5),
            ],
            128,
            1e-4,
        );
        let l = crate::geometry::tests::traced_l(1e-4);
        let packs = [traced_pack(&u), traced_pack(&l)];
        let square = square_footprint(0.44);
        let sweep = SweepHeading::Hold(0.0);
        let pairs = [
            ((3.652863, 2.88088), (0.751778, 3.124317)),
            ((3.534, 3.233), (6.2, 1.93)),
            ((5.6, 1.6), (2.4, 5.6)),
        ];
        let plan = |pack: &GamePack, (s, g): ((f64, f64), (f64, f64)), cache| {
            crate::pathfinding::find_path_with_footprint_cached(
                pack,
                Point2d::new(s.0, s.1),
                Point2d::new(g.0, g.1),
                Alliance::Blue,
                square.circumradius_m(),
                0,
                0,
                &[],
                &[],
                Some(&square),
                &sweep,
                cache,
            )
            .map(|p| {
                p.waypoints
                    .iter()
                    .map(|q| (q.x_m.to_bits(), q.y_m.to_bits()))
                    .collect::<Vec<_>>()
            })
        };
        let cache = crate::pathfinding::PlanGraphCache::new();
        for _ in 0..2 {
            for pack in &packs {
                for &pair in &pairs {
                    assert_eq!(plan(pack, pair, Some(&cache)), plan(pack, pair, None));
                }
            }
        }
        // one store shared by both polygons at obstacle 0
        let ctx = |shape: &Shape| {
            let obstacle = Obstacle {
                id: "traced".into(),
                shape: shape.clone(),
                alliance: Alliance::Neutral,
                note: None,
            };
            SweepCtx::new(square.circumradius_m(), Some(&square), &sweep, &[&obstacle])
        };
        let (u, l) = (&packs[0].obstacles[0].shape, &packs[1].obstacles[0].shape);
        let store = CornerSubgraph::default();
        let first = ctx(u);
        let _ = first.convex_pieces_of(0, u);
        first.keep_pieces(&store);
        let second = ctx(l);
        second.seed_pieces(&store);
        let (pieces, merged) = convex_piece_shapes(l).expect("the L is not convex");
        assert_eq!(second.convex_pieces_of(0, l).into_owned(), pieces);
        let slacks: Vec<f64> = merged
            .iter()
            .map(|&m| {
                if m {
                    crate::geometry::PIECE_MERGE_M
                } else {
                    0.0
                }
            })
            .collect();
        assert_eq!(second.merge_slacks(0, l), slacks);
    }

    /// a polygon's convex pieces read through a cache's store
    /// ([`PieceStore`]) are the pieces it splits into on its own, to the
    /// bit, whichever polygons the store took first; once the store holds
    /// [`PIECE_STORE_POLYGONS`] it splits a new polygon without keeping it.
    #[test]
    fn a_stored_split_is_the_polygons_own() {
        let u = crate::geometry::tests::traced(
            &[
                (3.0, 2.0),
                (5.2, 2.0),
                (5.2, 4.5),
                (4.7, 4.5),
                (4.7, 2.5),
                (3.5, 2.5),
                (3.5, 4.5),
                (3.0, 4.5),
            ],
            128,
            1e-4,
        );
        let l = crate::geometry::tests::traced_l(1e-4);
        let bits = |pieces: &Option<(Vec<Shape>, Vec<bool>)>| {
            pieces.as_ref().map(|(shapes, merged)| {
                let words: Vec<u64> = shapes
                    .iter()
                    .flat_map(|shape| match shape {
                        Shape::Polygon { vertices } => vertices
                            .iter()
                            .flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
                            .collect::<Vec<_>>(),
                        other => panic!("a convex piece is a polygon, not {other:?}"),
                    })
                    .collect();
                (words, merged.clone())
            })
        };
        let polygon = |vertices: &[Point2d]| Shape::Polygon {
            vertices: vertices.to_vec(),
        };
        let (u, l) = (polygon(&u), polygon(&l));
        let store = PieceStore::default();
        for shape in [&u, &l, &u, &l] {
            assert_eq!(
                bits(&store.pieces(shape)),
                bits(&convex_piece_shapes(shape))
            );
        }
        assert_eq!(store.0.lock().unwrap().len(), 2);
        for k in 0..PIECE_STORE_POLYGONS {
            let x = k as f64;
            store.split(&polygon(&[
                Point2d::new(x, 0.0),
                Point2d::new(x + 0.5, 0.0),
                Point2d::new(x + 0.5, 0.5),
            ]));
        }
        assert_eq!(store.0.lock().unwrap().len(), PIECE_STORE_POLYGONS);
        let late = polygon(&crate::geometry::tests::traced_l(5e-5));
        assert_eq!(
            bits(&store.pieces(&late)),
            bits(&convex_piece_shapes(&late))
        );
        assert_eq!(store.0.lock().unwrap().len(), PIECE_STORE_POLYGONS);
    }

    /// a stored planning outline is the outline the polygon makes at that
    /// radius, and a radius of its own is stored apart
    #[test]
    fn a_stored_outline_is_the_polygons_own_at_its_radius() {
        let u = Shape::Polygon {
            vertices: crate::geometry::tests::traced(
                &[
                    (3.0, 2.0),
                    (5.2, 2.0),
                    (5.2, 4.5),
                    (4.7, 4.5),
                    (4.7, 2.5),
                    (3.5, 2.5),
                    (3.5, 4.5),
                    (3.0, 4.5),
                ],
                128,
                1e-4,
            ),
        };
        let bits = |outline: &Option<Shape>| match outline {
            Some(Shape::Polygon { vertices }) => Some(
                vertices
                    .iter()
                    .flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
                    .collect::<Vec<u64>>(),
            ),
            None => None,
            Some(other) => panic!("a planning outline is a polygon, not {other:?}"),
        };
        let store = PieceStore::default();
        for radius in [0.3, 0.45, 0.3, 0.45] {
            let own = planning_outline(&u, radius);
            assert!(own.is_some(), "the traced U simplifies at {radius} m");
            assert_eq!(bits(&store.outline(&u, radius)), bits(&own));
        }
        assert_eq!(store.1.lock().unwrap().len(), 2);
        let small = Shape::Polygon {
            vertices: vec![
                Point2d::new(0.0, 0.0),
                Point2d::new(1.0, 0.0),
                Point2d::new(0.0, 1.0),
            ],
        };
        assert!(store.outline(&small, 0.3).is_none());
        assert_eq!(store.1.lock().unwrap().len(), 2);
    }

    /// a rectangle as an obstacle, for the barrier tests
    fn bar(id: &str, (x0, y0): (f64, f64), (x1, y1): (f64, f64)) -> Obstacle {
        Obstacle {
            id: id.into(),
            shape: Shape::Rectangle {
                min: Point2d::new(x0, y0),
                max: Point2d::new(x1, y1),
            },
            alliance: Alliance::Neutral,
            note: None,
        }
    }

    /// a point robot's barriers among `obstacles` in a 10 m by 8 m field
    fn point_barriers(obstacles: &[Obstacle], radius_m: f64) -> Barriers {
        let refs: Vec<&Obstacle> = obstacles.iter().collect();
        let ctx = SweepCtx::new(radius_m, None, &SweepHeading::Travel, &refs);
        Barriers::new(
            &refs,
            &ctx,
            (Point2d::new(0.0, 0.0), Point2d::new(10.0, 8.0)),
        )
        .expect("a 0.3 m point holds the slack")
    }

    /// a bar that stops 0.2 m short of either wall walls the field apart for
    /// a robot 0.3 m in radius, which cannot pass the gaps: the ends either
    /// side of it are walled apart, ends on one side are not, and an end
    /// parked against the bar, whose edges may come into it, is not walled
    /// from anything by it. A robot 0.15 m in radius passes the gaps.
    #[test]
    fn a_bar_wall_to_wall_walls_its_sides_apart() {
        let wall = [bar("bar", (4.9, 0.2), (5.1, 7.8))];
        let barriers = point_barriers(&wall, 0.3);
        let (left, right) = (Point2d::new(2.0, 4.0), Point2d::new(8.0, 3.0));
        assert!(barriers.separate(left, right, |_| false));
        assert!(barriers.separate(right, left, |_| false));
        assert!(!barriers.separate(left, Point2d::new(3.0, 6.5), |_| false));
        assert!(!barriers.separate(left, right, |k| k == 0));
        assert!(!point_barriers(&wall, 0.15).separate(left, right, |_| false));
        // an end outside the field bounds is left to the search
        assert!(!barriers.separate(Point2d::new(-1.0, 4.0), right, |_| false));
    }

    /// two bars from the walls with a 0.5 m gap between them: a robot whose
    /// two radii, less the slack, span the gap is walled to one side, one
    /// that fits through it is not
    #[test]
    fn bars_whose_regions_meet_across_a_gap_wall_it() {
        let bars = [
            bar("low", (4.9, -0.5), (5.1, 3.75)),
            bar("high", (4.9, 4.25), (5.1, 8.5)),
        ];
        let (left, right) = (Point2d::new(2.0, 1.0), Point2d::new(8.0, 7.0));
        assert!(point_barriers(&bars, 0.252).separate(left, right, |_| false));
        assert!(!point_barriers(&bars, 0.25).separate(left, right, |_| false));
    }

    /// four bars round a pocket, apart from every wall, wall an end inside
    /// it from one outside through a cycle of links with no wall in it; an
    /// end that the segment to the other passes exactly through a link's
    /// corner on is left to the search
    #[test]
    fn a_ring_of_bars_walls_its_pocket() {
        let ring = [
            bar("south", (3.0, 2.0), (7.0, 2.3)),
            bar("east", (6.8, 2.4), (7.1, 5.8)),
            bar("north", (3.0, 5.9), (7.0, 6.2)),
            bar("west", (2.9, 2.4), (3.2, 5.8)),
        ];
        let barriers = point_barriers(&ring, 0.3);
        let (pocket, field) = (Point2d::new(5.0, 4.1), Point2d::new(9.0, 7.5));
        assert!(barriers.separate(pocket, field, |_| false));
        assert!(!barriers.separate(pocket, Point2d::new(5.5, 3.0), |_| false));
        assert!(!barriers.separate(pocket, field, |k| k == 1));
        let hub = ring_mean(&convex_parts(&ring[0].shape)[0]);
        let through = Point2d::new(2.0 * hub.x_m - pocket.x_m, 2.0 * hub.y_m - pocket.y_m);
        assert!(!barriers.separate(pocket, through, |_| false));
    }

    /// on the Field pack, plans through a cache, which reads the key's
    /// barriers, agree to the bit with the same plans made without one, for
    /// a point robot and a held, turning and travel-facing 0.88 m square,
    /// over seeded start and goal pairs clear of the obstacles or parked
    /// against them; and the barriers refuse a share of them, the pairs the
    /// trench bars, bumps and hub wall apart for the turning square and the
    /// point.
    #[test]
    fn plans_the_barriers_refuse_find_no_route_without_them() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/planning/fields/rebuilt2026Field.toml"
        ))
        .expect("Field pack");
        let pack = parse_game_pack(&text).expect("Field pack parses");
        let (lo, hi) = pack.coordinate_bounds();
        let square = square_footprint(0.44);
        let models: [(f64, Option<&crate::field::RobotFootprint>, SweepHeading); 4] = [
            (0.622, None, SweepHeading::Travel),
            (
                square.circumradius_m(),
                Some(&square),
                SweepHeading::Hold(0.4),
            ),
            (
                square.circumradius_m(),
                Some(&square),
                SweepHeading::Rotating {
                    start_rad: 0.2,
                    targets_rad: vec![2.1],
                },
            ),
            (square.circumradius_m(), Some(&square), SweepHeading::Travel),
        ];
        let mut seed = 0x0b57_ac1e_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let point = |next: &mut dyn FnMut() -> f64| loop {
            let p = Point2d::new(
                lo.x_m + 0.3 + (hi.x_m - lo.x_m - 0.6) * next(),
                lo.y_m + 0.3 + (hi.y_m - lo.y_m - 0.6) * next(),
            );
            if !pack.point_in_obstacle(p, Alliance::Blue) {
                return p;
            }
        };
        let bits = |route: Option<crate::pathfinding::PlannedPath>| {
            route.map(|r| {
                r.waypoints
                    .iter()
                    .map(|p| (p.x_m.to_bits(), p.y_m.to_bits()))
                    .collect::<Vec<_>>()
            })
        };
        let before = crate::pathfinding::BARRIER_REFUSALS.with(|n| n.get());
        for (radius, footprint, sweep) in &models {
            let cache = crate::pathfinding::PlanGraphCache::new();
            for _ in 0..40 {
                let (start, goal) = (point(&mut next), point(&mut next));
                let plan = |cache| {
                    crate::pathfinding::find_path_with_footprint_cached(
                        &pack,
                        start,
                        goal,
                        Alliance::Blue,
                        *radius,
                        0,
                        0,
                        &[],
                        &[],
                        *footprint,
                        sweep,
                        cache,
                    )
                };
                // the first cached plan of the key enters it; the second
                // reads its barriers
                let _ = plan(Some(&cache));
                assert_eq!(
                    bits(plan(Some(&cache))),
                    bits(crate::pathfinding::searching_in_full(|| plan(None))),
                    "{start:?} -> {goal:?}, {sweep:?}"
                );
            }
        }
        let refused = crate::pathfinding::BARRIER_REFUSALS.with(|n| n.get()) - before;
        assert!(refused >= 20, "{refused} plans refused");
    }

    /// the plan that bakes a key asks its barriers once the entry is made:
    /// on the Field pack a turning square's first plan of a fresh cache
    /// that the trench bars, bumps and hub wall from its goal finds no
    /// route before its contact retry, and before any retry unless it builds
    /// with its own nodes first, as the uncached plan finds none
    #[test]
    fn a_keys_first_plan_asks_its_barriers_before_its_retries() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/planning/fields/rebuilt2026Field.toml"
        ))
        .expect("Field pack");
        let pack = parse_game_pack(&text).expect("Field pack parses");
        let square = square_footprint(0.44);
        let sweep = SweepHeading::Rotating {
            start_rad: 0.2,
            targets_rad: vec![2.1],
        };
        let (lo, hi) = pack.coordinate_bounds();
        let mut seed = 0x51ed_270b_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut point = || loop {
            let p = Point2d::new(
                lo.x_m + 0.3 + (hi.x_m - lo.x_m - 0.6) * next(),
                lo.y_m + 0.3 + (hi.y_m - lo.y_m - 0.6) * next(),
            );
            if !pack.point_in_obstacle(p, Alliance::Blue) {
                return p;
            }
        };
        let plan =
            |start: Point2d, goal: Point2d, cache: Option<&crate::pathfinding::PlanGraphCache>| {
                crate::pathfinding::find_path_with_footprint_cached(
                    &pack,
                    start,
                    goal,
                    Alliance::Blue,
                    square.circumradius_m(),
                    0,
                    0,
                    &[],
                    &[],
                    Some(&square),
                    &sweep,
                    cache,
                )
            };
        let mut refused = 0;
        for _ in 0..40 {
            let (start, goal) = (point(), point());
            let cache = crate::pathfinding::PlanGraphCache::new();
            let asked = crate::pathfinding::BARRIER_REFUSALS.with(|n| n.get());
            let retried = crate::pathfinding::RETRIES.with(|r| r.borrow().len());
            let found = plan(start, goal, Some(&cache));
            if crate::pathfinding::BARRIER_REFUSALS.with(|n| n.get()) > asked {
                let retries = crate::pathfinding::RETRIES.with(|r| r.borrow()[retried..].to_vec());
                assert!(
                    retries.is_empty() || retries == [Retry::Slides],
                    "{start:?} -> {goal:?} made {retries:?} before its barriers refused it"
                );
                assert!(
                    found.is_none()
                        && crate::pathfinding::searching_in_full(|| plan(start, goal, None))
                            .is_none()
                );
                refused += 1;
            }
        }
        assert!(refused >= 10, "{refused} first plans refused");
    }

    /// a merged piece stands up to 0.5 mm past the pieces it covers, so a
    /// footprint's depth read on it is held 0.5 mm under its end's: a held
    /// square 0.05 m under a bar traced with 10 µm of jitter, its slivers
    /// merged back, leaves past the bar's end by an edge that rises into the
    /// bar 0.3 mm deeper than it starts, and not by one that rises 0.7 mm.
    /// Under the same bar as an authored rectangle, read whole, 0.7 mm
    /// stands within the tolerance.
    #[test]
    fn a_merged_piece_holds_a_footprints_depth_half_a_millimetre_under() {
        let bar = [(2.0, 3.0), (6.0, 3.0), (6.0, 3.5), (2.0, 3.5)];
        let traced = traced_pack(&crate::geometry::tests::traced(&bar, 64, 1e-5));
        let plain = parse_game_pack(
            r#"
[meta]
name = "Bar"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "bar"
shape = "rectangle"
minM = [2.0, 3.0]
maxM = [6.0, 3.5]
"#,
        )
        .expect("pack parses");
        let square = square_footprint(0.44);
        let start = Point2d::new(5.5, 3.0 - 0.44 + 0.05);
        // the square overlaps the bar until its center passes x = 6.44
        let edge = |pack: &GamePack, rise: f64| {
            let goal = Point2d::new(7.44, start.y_m + rise * 1.94 / 0.94);
            let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
            let graph = VisibilityGraph::build_from_obstacles_prefab(
                start,
                goal,
                &hard,
                square.circumradius_m(),
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(0.0),
                &[],
                None,
            );
            graph.has_edge(graph.start_index(), graph.end_index())
        };
        assert!(edge(&traced, 0.3e-3));
        assert!(!edge(&traced, 0.7e-3));
        assert!(edge(&plain, 0.7e-3));
    }

    fn open_field() -> GamePack {
        parse_game_pack(
            r#"
[meta]
name = "Open"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "none"
"#,
        )
        .expect("pack parses")
    }

    fn region(id: &str, points: &[(f64, f64)]) -> Obstacle {
        Obstacle {
            id: id.into(),
            shape: Shape::Polygon {
                vertices: points.iter().map(|&(x, y)| Point2d::new(x, y)).collect(),
            },
            alliance: Alliance::Neutral,
            note: None,
        }
    }

    /// a start inside a concave `.avoid(Region)` leaves it through its
    /// interior, from one arm across the bar, in one run: a V whose left
    /// arm the start stands in, and an L against the right wall whose
    /// upright the start stands in. Every goal routes at 0.5 m and 0.622 m,
    /// and no leg re-enters the region once it has left.
    #[test]
    fn a_start_inside_a_concave_region_leaves_it_through_its_interior() {
        let pack = open_field();
        let v = region(
            "v",
            &[
                (3.0, 5.5),
                (5.0, 5.5),
                (5.0, 7.5),
                (4.1, 6.2),
                (3.9, 6.2),
                (3.0, 7.5),
            ],
        );
        let l = region(
            "l",
            &[
                (14.3, 1.4),
                (16.541, 1.4),
                (16.541, 1.9),
                (14.8, 1.9),
                (14.8, 3.6),
                (14.3, 3.6),
            ],
        );
        let cases = [
            (
                &v,
                (3.063, 6.924),
                &[(6.8, 1.3), (10.4, 3.2), (1.0, 1.0), (8.0, 7.0), (3.0, 4.5)][..],
            ),
            (
                &l,
                (14.55, 3.2),
                &[
                    (8.0, 4.0),
                    (15.6, 6.0),
                    (10.0, 0.7),
                    (12.0, 7.0),
                    (15.9, 0.6),
                ][..],
            ),
        ];
        for (shape, start, goals) in cases {
            let start = Point2d::new(start.0, start.1);
            assert!(point_in_shape(start, &shape.shape));
            for r in [0.5, 0.622] {
                for &(x, y) in goals {
                    let goal = Point2d::new(x, y);
                    let route = crate::pathfinding::find_path(
                        &pack,
                        start,
                        goal,
                        Alliance::Blue,
                        r,
                        0,
                        0,
                        std::slice::from_ref(shape),
                        &[],
                    )
                    .unwrap_or_else(|| panic!("{}, r {r}: a route to {goal:?}", shape.id))
                    .waypoints;
                    // the region is left once: after the first leg that ends
                    // outside it, no leg enters it
                    let out = route
                        .iter()
                        .position(|&p| !point_in_shape(p, &shape.shape))
                        .expect("the route leaves the region");
                    for leg in route[out..].windows(2) {
                        assert!(
                            !segment_crosses_shape(leg[0], leg[1], &shape.shape),
                            "{}, r {r}: {route:?} enters the region again",
                            shape.id
                        );
                    }
                }
            }
        }
    }

    /// a 0.4 m square held square, starting inside a U-shaped
    /// `.avoid(Region)` in its left arm, bound for a goal 0.05 m into the
    /// right arm's top. The edge leaves the region, crosses the notch clear
    /// of it, and runs into the goal 0.2 m into the right arm, a piece the
    /// start's outline never reaches. The start sets no floor on the arm it
    /// stands in; the goal's 0.05 m holds on the other, and refuses the edge.
    #[test]
    fn a_square_leaving_a_concave_region_keeps_the_goals_floor_on_the_far_arm() {
        let u = Obstacle {
            id: "u".into(),
            shape: Shape::Polygon {
                vertices: [
                    (2.0, 1.0),
                    (4.6, 1.0),
                    (4.6, 3.0),
                    (3.6, 3.0),
                    (3.6, 2.0),
                    (3.0, 2.0),
                    (3.0, 3.0),
                    (2.0, 3.0),
                ]
                .iter()
                .map(|&(x, y)| Point2d::new(x, y))
                .collect(),
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let obstacles = [&u];
        let square = square_footprint(0.2);
        let start = Point2d::new(2.5, 2.8);
        let edge = |goal: Point2d| {
            let graph = VisibilityGraph::build_from_obstacles_prefab(
                start,
                goal,
                &obstacles,
                square.circumradius_m(),
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(0.0),
                &[0],
                None,
            );
            graph.has_edge(graph.start_index(), graph.end_index())
        };
        let arm = Shape::Rectangle {
            min: Point2d::new(3.6, 1.0),
            max: Point2d::new(4.6, 3.0),
        };
        let goal = Point2d::new(4.4, 3.15);
        assert!((held_square_depth(goal, 0.2, &arm) - 0.05).abs() < 1e-9);
        assert!(held_square_depth(Point2d::new(3.6, 3.0034), 0.2, &arm) > 0.19);
        assert!(!edge(goal), "runs 0.2 m into the right arm");
        // an edge to a goal clear of the arm leaves the region
        assert!(edge(Point2d::new(4.4, 4.0)));
    }

    /// a node for an end nearer a wall than the field bounds let corner
    /// nodes stand: as near the wall as the end, never with its center past
    /// the wall, and for an outline that turns with its edges, only as near
    /// as keeps the body at any heading within the end's overhang when the
    /// end faces along the wall. A 0.88 m square reaches 0.44 m facing
    /// along the wall and 0.62 m turned 45 degrees.
    #[test]
    fn a_node_near_the_wall_keeps_the_body_within_the_ends_overhang() {
        let square = square_footprint(0.44);
        let bounds = crate::field::KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(12.0, 8.0),
        };
        let r = square.circumradius_m();
        let travel = SweepCtx::new(r, Some(&square), &SweepHeading::Travel, &[]);
        let held = SweepCtx::new(r, Some(&square), &SweepHeading::Hold(0.0), &[]);
        let point = SweepCtx::new(0.5, None, &SweepHeading::Travel, &[]);
        // an end 0.3 m off the wall overhangs it 0.14 m facing along it
        let end = [Point2d::new(0.3, 4.0)];
        let at = |x: f64| Point2d::new(x, 2.0);
        let turn = r + OUTLINE_SKIN_M - 0.44;
        assert!(!travel.allows_as_near_as(&bounds, &end, at(0.3 + turn - 1e-6), r));
        assert!(travel.allows_as_near_as(&bounds, &end, at(0.3 + turn + 1e-6), r));
        assert!(held.allows_as_near_as(&bounds, &end, at(0.3), r));
        assert!(!held.allows_as_near_as(&bounds, &end, at(0.3 - 1e-6), r));
        // an end outside the field widens no node past the wall
        let outside = [Point2d::new(-0.2, 4.0)];
        assert!(point.allows_as_near_as(&bounds, &outside, at(0.0), 0.5));
        assert!(!point.allows_as_near_as(&bounds, &outside, at(-0.1), 0.5));
        assert!(!held.allows_as_near_as(&bounds, &outside, at(-0.1), r));
        let ring = crate::field::KeepIn::Circle {
            center: Point2d::new(6.0, 4.0),
            radius_m: 3.0,
        };
        let beyond = [Point2d::new(9.5, 4.0)];
        assert!(point.allows_as_near_as(&ring, &beyond, Point2d::new(9.0, 4.0), 0.5));
        assert!(!point.allows_as_near_as(&ring, &beyond, Point2d::new(9.2, 4.0), 0.5));
    }

    /// a point robot of 0.5 m parked 0.3 m under a block that stands 0.4 m
    /// off the field's right wall: the slide east along the block's bottom
    /// face ends past the wall, and the slide-out gate leaves that node out
    /// while the slide west keeps its node. A keep-in short of the wall
    /// gates the same way.
    #[test]
    fn a_slide_out_node_stands_no_nearer_the_wall_than_its_end() {
        let block = Obstacle {
            id: "block".into(),
            shape: Shape::Rectangle {
                min: Point2d::new(10.8, 3.0),
                max: Point2d::new(11.6, 5.0),
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let hard = [&block];
        let r = 0.5;
        let start = Point2d::new(11.3, 2.7);
        let bounds = [crate::field::KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(12.0, 8.0),
        }];
        let slide_outs = |keep_in: &[crate::field::KeepIn]| {
            let plan = PlanSweep::new(
                start,
                Point2d::new(2.0, 7.0),
                &hard,
                r,
                None,
                &SweepHeading::Travel,
                &[],
                None,
            );
            plan.extras(Retry::Slides, &hard, r, keep_in, &bounds)
                .nodes
                .clone()
        };
        let nodes = slide_outs(&[]);
        assert!(
            nodes.contains(&Point2d::new(10.8 - r, start.y_m)),
            "{nodes:?}"
        );
        assert!(nodes.iter().all(|p| p.x_m <= 12.0 - r), "{nodes:?}");
        let keep_in = [crate::field::KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(11.7, 8.0),
        }];
        let nodes = slide_outs(&keep_in);
        assert!(nodes.iter().all(|p| p.x_m <= 11.7 - r), "{nodes:?}");
    }

    /// an endpoint past a block's corner, facing neither face square on,
    /// slides along the line that touches the block's hull at the corner
    /// as well as along both faces.
    #[test]
    fn an_endpoint_past_a_corner_slides_along_the_line_touching_it() {
        let block = Shape::Rectangle {
            min: Point2d::new(4.0, 2.0),
            max: Point2d::new(6.0, 4.0),
        };
        let mut dirs = Vec::new();
        slide_directions(Point2d::new(6.3, 4.4), &block, 0.6, &mut dirs);
        let tangent = |d: &(f64, f64)| (d.0 * 0.3 + d.1 * 0.4).abs() < 1e-12;
        assert_eq!(dirs.iter().filter(|d| tangent(d)).count(), 2, "{dirs:?}");
        assert!(
            dirs.contains(&(1.0, 0.0)) && dirs.contains(&(0.0, 1.0)),
            "{dirs:?}"
        );
    }

    /// a 0.88 m square held at 45 degrees, its lower-left side 0.016 m over
    /// a block's top-right corner: the least push that parts them is square
    /// to that side, so along the side the depth cannot rise. The endpoint
    /// slides along it, down and to the right, to where it clears the
    /// block's corner-radius region, a node no face or corner line gives.
    #[test]
    fn a_turned_square_slides_along_the_side_of_its_overlap() {
        let block = Obstacle {
            id: "block".into(),
            shape: Shape::Rectangle {
                min: Point2d::new(4.0, 2.0),
                max: Point2d::new(6.0, 4.0),
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let hard = [&block];
        let square = square_footprint(0.44);
        let r = square.circumradius_m();
        let start = Point2d::new(6.4, 4.2);
        let plan = PlanSweep::new(
            start,
            Point2d::new(10.0, 7.0),
            &hard,
            r,
            Some(&square),
            &SweepHeading::Hold(std::f64::consts::FRAC_PI_4),
            &[],
            None,
        );
        let nodes = plan.extras(Retry::Slides, &hard, r, &[], &[]).nodes.clone();
        let along = |p: &Point2d| {
            let (dx, dy) = (p.x_m - start.x_m, p.y_m - start.y_m);
            dx > 0.1 && (dx + dy).abs() < 1e-9
        };
        assert!(nodes.iter().any(along), "{nodes:?}");
    }

    /// the retries a plan builds, in order, and its route
    fn plan_retries(
        plan: impl FnOnce() -> Option<Vec<Point2d>>,
    ) -> (Vec<Retry>, Option<Vec<Point2d>>) {
        crate::pathfinding::RETRIES.with(|r| r.borrow_mut().clear());
        let route = plan();
        (
            crate::pathfinding::RETRIES.with(|r| r.borrow().clone()),
            route,
        )
    }

    /// a plan whose start stands nearer a wall than corner nodes may builds
    /// with its own nodes from the first. A point robot of 0.65 m, 0.11 m
    /// off the shipped field's bottom wall, bound across the field: corners
    /// alone, held 0.65 m off the wall, route it 22.7 m round the far side
    /// of the hub, and a first build that finds that route tries nothing
    /// else. Built with the wall-band nodes from the first, the route runs
    /// along the wall at the start's own distance, 13.1 m, and no later
    /// retry is built.
    #[test]
    fn a_start_in_the_wall_band_builds_with_its_own_nodes_from_the_first() {
        let pack = shipped_pack();
        let r = 0.65;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (
            Point2d::new(1.4095837916078107, 0.1070662808900055),
            Point2d::new(11.363465557391109, 7.178979115909402),
        );
        let (retries, route) = plan_retries(|| Some(point_mode_plan(&pack, start, goal, r)));
        assert_eq!(retries, [Retry::Slides]);
        let route = route.expect("a route");
        let length: f64 = route.windows(2).map(|w| distance(w[0], w[1])).sum();
        assert!(length < 13.2, "{length}: {route:?}");
        assert_runs_press_no_deeper(&route, &hard, r, "along the wall");
    }

    /// point mode: every leg holds the radius off every obstacle, except
    /// that while the start's (the goal's) contact run with an obstacle
    /// lasts, legs may come as near it as the start (the goal) stands. The
    /// run lasts through the first leg that is not within the radius of the
    /// obstacle at every point, sampled every centimetre.
    fn assert_runs_press_no_deeper(
        route: &[Point2d],
        obstacles: &[&Obstacle],
        r: f64,
        label: &str,
    ) {
        let legs = route.len() - 1;
        for o in obstacles {
            let touching = |a: Point2d, b: Point2d| {
                let steps = (distance(a, b) / 0.01).ceil().max(1.0) as usize;
                (0..=steps).all(|k| {
                    let t = k as f64 / steps as f64;
                    let c = Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t);
                    point_shape_distance(c, &o.shape) < r
                })
            };
            let full: Vec<bool> = route.windows(2).map(|w| touching(w[0], w[1])).collect();
            let start_run = full.iter().position(|&f| !f).unwrap_or(legs - 1);
            let goal_run = full.iter().rposition(|&f| !f).unwrap_or(0);
            for (i, leg) in route.windows(2).enumerate() {
                let mut allowed = r;
                if i <= start_run {
                    allowed = allowed.min(point_shape_distance(route[0], &o.shape));
                }
                if i >= goal_run {
                    allowed = allowed.min(point_shape_distance(route[legs], &o.shape));
                }
                let clearance = leg_clearance(leg[0], leg[1], &o.shape);
                assert!(
                    clearance >= allowed - DEPTH_TOLERANCE_M,
                    "{label}: leg {i} of {route:?} passes {clearance:.4} m from {}, allowed \
                     {allowed:.4} m",
                    o.id
                );
            }
        }
    }

    fn field_pack() -> GamePack {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/planning/fields/rebuilt2026Field.toml"
        ))
        .expect("field pack");
        parse_game_pack(&text).expect("field pack parses")
    }

    /// a point robot of 0.622 m parked 0.46 m off the lower-left side of the
    /// Field pack's hexagonal hub, bound east past the hub. Every way east
    /// passes the hub's lower-left corner nearer than the start stands, and
    /// the gap under the hub is too narrow for the full radius, so neither
    /// its first build, with its own nodes, nor anything but the last retry
    /// routes it: the start's contact nodes, the hub's
    /// corner nodes at the start's own distance, carry its contact run
    /// round the corner and along the hub's underside at 0.46 m, and the
    /// route leaves from the last of them.
    #[test]
    fn a_start_parked_against_the_hub_follows_it_round_at_its_own_distance() {
        let pack = field_pack();
        let r = 0.622;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(3.7212, 3.4751), Point2d::new(7.0, 3.0));
        let (retries, route) = plan_retries(|| {
            crate::pathfinding::find_path(
                &pack,
                start,
                goal,
                Alliance::Blue,
                r,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
            )
            .map(|p| p.waypoints)
        });
        assert_eq!(retries, [Retry::Slides, Retry::Contact]);
        let route = route.expect("a route round the hub");
        assert!(route.len() >= 4, "{route:?}");
        assert_runs_press_no_deeper(&route, &hard, r, "hub");
        let hub = &hard.iter().find(|o| o.id == "hub").unwrap().shape;
        let stands = point_shape_distance(start, hub);
        assert!(
            leg_clearance(route[1], route[2], hub) < r
                && leg_clearance(route[1], route[2], hub) > stands - DEPTH_TOLERANCE_M
        );
    }

    /// a point robot of 0.622 m parked past the shipped red tower's
    /// south-east corner, 0.44 m from it, bound north. It stands on the arc
    /// round that corner at its own distance: every straight way west passes
    /// under the tower nearer than that, and east the tower stands too close
    /// to the wall. Its contact nodes on the corner arcs carry the run round
    /// the corner, along the tower's underside and up its west face at 0.44
    /// m, and the route leaves from there.
    #[test]
    fn a_start_past_a_corner_follows_the_arc_round_it() {
        let pack = shipped_pack();
        let r = 0.622;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(15.7524, 3.2826), Point2d::new(15.2578, 7.2813));
        let route = crate::pathfinding::find_path(
            &pack,
            start,
            goal,
            Alliance::Blue,
            r,
            pack.default_avoid_mask(),
            0,
            &[],
            &[],
        )
        .expect("a route round the tower")
        .waypoints;
        assert!(route.len() > 4, "{route:?}");
        assert_runs_press_no_deeper(&route, &hard, r, "tower");
    }

    /// a corner's contact nodes stand at half its arc's spacing, 45 degrees
    /// apart round a right angle, while every one stays nearer the corner
    /// than the radius and is admitted; a corner where one would stand the
    /// radius off, or where one is refused, keeps the arc's spacing.
    #[test]
    fn contact_arcs_halve_the_spacing_where_every_node_keeps_contact() {
        let square = Shape::Rectangle {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(1.0, 1.0),
        };
        let mut out = Vec::new();
        append_contact_arcs(&square, 0.3, 0.6, |_| true, &mut out);
        assert_eq!(out.len(), 8, "{out:?}");
        // 0.3 / cos(22.5 degrees) out from each corner
        for node in &out {
            let corner = Point2d::new(
                node.x_m.round().clamp(0.0, 1.0),
                node.y_m.round().clamp(0.0, 1.0),
            );
            assert!((distance(*node, corner) - 0.324_7).abs() < 1e-4, "{node:?}");
        }
        out.clear();
        // 0.58 / cos(22.5 degrees) is 0.628, past the radius
        append_contact_arcs(&square, 0.58, 0.6, |_| true, &mut out);
        assert_eq!(out.len(), 16, "{out:?}");
        out.clear();
        // the half-spaced nodes past x = 1.2 stand at the right-hand corners
        append_contact_arcs(&square, 0.3, 0.6, |node| node.x_m < 1.2, &mut out);
        assert_eq!(out.len(), 12, "{out:?}");
        assert_eq!(out.iter().filter(|node| node.x_m > 1.0).count(), 8);
    }

    /// a plan without a cache sweeps the pairs of its retries' corners only
    /// as its search comes to need them, and every pair of the route it
    /// finds, so it routes as a cached plan does. A point robot of 0.65 m
    /// on the shipped field, down the far side past the trench and the
    /// hub, finds its route in a retry, along a straight run that passes
    /// another node: the plan without a cache leaves that node out as the
    /// cached one does.
    #[test]
    fn an_uncached_plan_routes_as_a_cached_one_through_retry_corners() {
        let pack = shipped_pack();
        let (start, goal) = (
            Point2d::new(10.223557129305272, 7.725388989636677),
            Point2d::new(13.077445466035204, 2.9678342417909254),
        );
        let plan = |cache: Option<&crate::pathfinding::PlanGraphCache>| {
            crate::pathfinding::find_path_with_footprint_cached(
                &pack,
                start,
                goal,
                Alliance::Blue,
                0.65,
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                None,
                &SweepHeading::Travel,
                cache,
            )
            .map(|found| found.waypoints)
        };
        let (retries, uncached) = plan_retries(|| plan(None));
        assert!(!retries.is_empty(), "the route comes from a retry");
        let cache = crate::pathfinding::PlanGraphCache::new();
        assert_eq!(uncached, plan(Some(&cache)));
        let route = uncached.expect("a route");
        for w in route.windows(3) {
            let turn = (w[1].x_m - w[0].x_m) * (w[2].y_m - w[1].y_m)
                - (w[1].y_m - w[0].y_m) * (w[2].x_m - w[1].x_m);
            assert!(turn.abs() > 1e-9, "a waypoint on a straight run: {route:?}");
        }
    }

    /// a contact run past a polygon of 8 or more vertices, planned against
    /// a coarser stand-in that covers it, is held to the authored outline,
    /// as the end's own edges are. A point robot of 0.6 m bound for a goal
    /// 0.151 m off a 16-gon reaches it through contact nodes round the
    /// 16-gon; judged against the stand-in, up to 0.0375 m outside, the last
    /// leg passed 0.120 m from the authored outline, 31 mm nearer than the
    /// goal stands.
    #[test]
    fn a_contact_run_past_a_many_sided_polygon_keeps_to_its_authored_outline() {
        let pack = parse_game_pack(
            r#"
[meta]
name = "Gons"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "sixteen"
shape = "polygon"
verticesM = [[7.133637, 3.289273], [7.302433, 3.214008], [7.487182, 3.209067], [7.659759, 3.275204], [7.79389, 3.402348], [7.869155, 3.571143], [7.874095, 3.755893], [7.807959, 3.92847], [7.680815, 4.062601], [7.512019, 4.137865], [7.32727, 4.142806], [7.154693, 4.07667], [7.020562, 3.949525], [6.945297, 3.78073], [6.940357, 3.59598], [7.006493, 3.423404]]

[[obstacles]]
id = "twelve"
shape = "polygon"
verticesM = [[4.418369, 2.727342], [3.910299, 2.511316], [3.578311, 2.070198], [3.51136, 1.522184], [3.727386, 1.014114], [4.168504, 0.682126], [4.716518, 0.615175], [5.224588, 0.8312], [5.556576, 1.272319], [5.623527, 1.820333], [5.407501, 2.328402], [4.966383, 2.660391]]

[[obstacles]]
id = "sixteenLarge"
shape = "polygon"
verticesM = [[2.966687, 3.786848], [3.296697, 3.621244], [3.66496, 3.594535], [4.015411, 3.710787], [4.294699, 3.952302], [4.460302, 4.282311], [4.487011, 4.650574], [4.370759, 5.001026], [4.129244, 5.280313], [3.799235, 5.445917], [3.430972, 5.472626], [3.08052, 5.356374], [2.801233, 5.114859], [2.635629, 4.784849], [2.60892, 4.416586], [2.725172, 4.066135]]

[[obstacles]]
id = "post"
shape = "rectangle"
minM = [4.967431, 1.722875]
maxM = [5.032761, 4.530164]

[[obstacles]]
id = "bar"
shape = "rectangle"
minM = [8.075301, 3.427557]
maxM = [9.473351, 3.499784]
"#,
        )
        .expect("pack parses");
        let r = 0.6;
        let (start, goal) = (
            Point2d::new(4.930155, 3.116243),
            Point2d::new(6.996972, 3.2142),
        );
        let route = point_mode_plan(&pack, start, goal, r);
        let authored: Vec<&Obstacle> = pack.obstacles.iter().collect();
        assert_runs_press_no_deeper(&route, &authored, r, "the 16-gon's authored outline");
    }

    fn box_on_field(shape: &str) -> GamePack {
        parse_game_pack(&format!(
            r#"
[meta]
name = "Box"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "box"
{shape}
"#
        ))
        .expect("pack parses")
    }

    /// a start standing exactly on a box's top face leaves it in every
    /// clearance model, the box authored as a rectangle or as a polygon:
    /// straight up, along the face, or along the face and round the corner.
    /// No leg's center passes through the box.
    #[test]
    fn a_start_on_a_face_leaves_it_in_every_mode() {
        let square = square_footprint(0.44);
        let quarter = std::f64::consts::FRAC_PI_2;
        let modes: [(&str, Option<&crate::field::RobotFootprint>, SweepHeading); 5] = [
            ("point", None, SweepHeading::Travel),
            ("held at 0", Some(&square), SweepHeading::Hold(0.0)),
            (
                "held at 45",
                Some(&square),
                SweepHeading::Hold(0.5 * quarter),
            ),
            (
                "rotating",
                Some(&square),
                SweepHeading::Rotating {
                    start_rad: 0.0,
                    targets_rad: vec![quarter],
                },
            ),
            ("travel-facing", Some(&square), SweepHeading::Travel),
        ];
        for text in [
            "shape = \"rectangle\"\nminM = [4.0, 3.0]\nmaxM = [6.0, 5.0]",
            "shape = \"polygon\"\nverticesM = [[4.0, 3.0], [6.0, 3.0], [6.0, 5.0], [4.0, 5.0]]",
        ] {
            let pack = box_on_field(text);
            let block = &pack.obstacles[0].shape;
            for (name, footprint, sweep) in &modes {
                let r = footprint.map_or(0.5, |f| f.circumradius_m());
                for goal in [(5.0, 7.0), (1.0, 5.0), (1.0, 4.0)] {
                    let goal = Point2d::new(goal.0, goal.1);
                    let route = crate::pathfinding::find_path_with_footprint(
                        &pack,
                        Point2d::new(5.0, 5.0),
                        goal,
                        Alliance::Blue,
                        r,
                        0,
                        0,
                        &[],
                        &[],
                        *footprint,
                        sweep,
                    )
                    .unwrap_or_else(|| panic!("{text}, {name}: a route to {goal:?}"))
                    .waypoints;
                    for leg in route.windows(2) {
                        assert!(
                            !crate::geometry::segment_enters_shape(leg[0], leg[1], block),
                            "{text}, {name}: {route:?} passes through the box"
                        );
                    }
                }
            }
        }
    }

    /// a retry build that first asks whether its start and goal meet over
    /// the rows its search reaches ([`VisibilityGraph::reach`]) finds no
    /// route exactly where one that judges every pair finds none, and where
    /// a route clears builds the same graph, edge for edge. Seeded ends on
    /// the shipped pack, some parked against an obstacle, for held and
    /// turning squares; both outcomes occur.
    #[test]
    fn a_retry_that_asks_first_whether_its_ends_meet_builds_as_one_that_judges_every_pair() {
        let pack = shipped_pack();
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (lo, hi) = pack.coordinate_bounds();
        let bounds = [crate::field::KeepIn::Rect { min: lo, max: hi }];
        let mut seed = 0x7265_6163_685f_3121_u64;
        let mut random = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1_u64 << 53) as f64
        };
        let (mut routed, mut refused) = (0, 0);
        for case in 0..24 {
            let square = square_footprint(0.3 + 0.15 * random());
            let r = square.circumradius_m();
            let mut end = || Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
            let (start, goal) = (end(), end());
            let heading = (2.0 * random() - 1.0) * std::f64::consts::PI;
            let sweep = if case % 2 == 0 {
                SweepHeading::Hold(heading)
            } else {
                SweepHeading::Rotating {
                    start_rad: heading,
                    targets_rad: vec![heading + 2.0],
                }
            };
            for retry in [Retry::Slides, Retry::Contact] {
                let build = |first: bool| {
                    REACH_FIRST.with(|on| on.set(first));
                    let plan =
                        PlanSweep::new(start, goal, &hard, r, Some(&square), &sweep, &[], None);
                    let graph = VisibilityGraph::build_with_corner_arcs(
                        start,
                        goal,
                        &hard,
                        r,
                        &[],
                        &bounds,
                        &plan,
                        retry,
                    );
                    REACH_FIRST.with(|on| on.set(true));
                    graph
                };
                let (Some(asked), Some(judged)) = (build(true), build(false)) else {
                    continue;
                };
                let found = crate::pathfinding::dijkstra(&judged, 0, 1).is_some();
                assert_eq!(
                    crate::pathfinding::dijkstra(&asked, 0, 1).is_some(),
                    found,
                    "case {case}, {retry:?}"
                );
                if found {
                    assert_eq!(asked.edges, judged.edges, "case {case}, {retry:?}");
                    routed += 1;
                } else {
                    refused += 1;
                }
            }
        }
        assert!(
            routed > 0 && refused > 0,
            "{routed} routed, {refused} refused"
        );
    }

    /// a build that sweeps a plan's own-node pairs only as a route needs
    /// them keeps no pair it did not sweep, and finds the route one that
    /// sweeps every pair finds. On the shipped pack at 0.65 m, for plans
    /// from ends parked against the hub, the tower and the trench, each
    /// build of each plan is made both ways: every edge the lazy graph
    /// keeps the eager one has, and both route alike.
    #[test]
    fn a_lazy_build_keeps_only_edges_it_swept_and_routes_as_an_eager_one() {
        let pack = shipped_pack();
        let r = 0.65;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (lo, hi) = pack.coordinate_bounds();
        let bounds = [crate::field::KeepIn::Rect { min: lo, max: hi }];
        let ends = [
            (
                Point2d::new(3.795052593046322, 6.143265555690034),
                Point2d::new(15.80576864610808, 4.1848209533404575),
            ),
            (Point2d::new(3.8, 4.0), Point2d::new(12.0, 1.0)),
            (Point2d::new(1.4, 3.7), Point2d::new(8.0, 7.2)),
            (Point2d::new(4.6, 7.2), Point2d::new(11.9, 3.0)),
        ];
        let (mut compared, mut left_out) = (0, 0);
        for (start, goal) in ends {
            for retry in [Retry::Slides, Retry::Contact] {
                let build = |eager: bool| {
                    EAGER_SWEEPS.with(|e| e.set(eager));
                    let plan = PlanSweep::new(
                        start,
                        goal,
                        &hard,
                        r,
                        None,
                        &SweepHeading::Travel,
                        &[],
                        None,
                    );
                    let graph = VisibilityGraph::build_with_corner_arcs(
                        start,
                        goal,
                        &hard,
                        r,
                        &[],
                        &bounds,
                        &plan,
                        retry,
                    );
                    EAGER_SWEEPS.with(|e| e.set(false));
                    graph
                };
                let (Some(lazy), Some(eager)) = (build(false), build(true)) else {
                    continue;
                };
                compared += 1;
                let edges =
                    |g: &VisibilityGraph| (0..g.len()).map(|i| g.neighbors(i).len()).sum::<usize>();
                if edges(&lazy) < edges(&eager) {
                    left_out += 1;
                }
                for i in 0..lazy.len() {
                    for &(j, _) in lazy.neighbors(i) {
                        assert!(
                            eager.neighbors(i).iter().any(|&(k, _)| k == j),
                            "{start:?} -> {goal:?}, {retry:?}: edge {i} -> {j} kept unswept"
                        );
                    }
                }
                let search = |g: &VisibilityGraph| {
                    crate::pathfinding::dijkstra(g, 0, 1).map(|found| found.total_distance_m)
                };
                assert_eq!(
                    search(&lazy),
                    search(&eager),
                    "{start:?} -> {goal:?}, {retry:?}"
                );
            }
        }
        assert!(
            compared >= 4 && left_out >= 1,
            "{compared} builds, {left_out} with pairs left unswept"
        );
    }

    /// with a footprint a plan sweeps its start's and goal's rows only as a
    /// route comes to need them, and routes as a plan that sweeps every pair
    /// at once, to the bit: for held, turning and travel-facing squares on
    /// the shipped pack, from ends parked against the hub, the tower and the
    /// trench, and from ends on the field's mirror line, where routes round
    /// either side of the hub tie.
    #[test]
    fn a_footprint_plan_sweeping_its_rows_as_needed_routes_as_an_eager_one() {
        let pack = shipped_pack();
        let square = square_footprint(0.44);
        let r = square.circumradius_m();
        let quarter = std::f64::consts::FRAC_PI_2;
        let sweeps = [
            SweepHeading::Hold(0.0),
            SweepHeading::Hold(0.5 * quarter),
            SweepHeading::Rotating {
                start_rad: 0.0,
                targets_rad: vec![quarter],
            },
            SweepHeading::Travel,
        ];
        let (lo, hi) = pack.coordinate_bounds();
        let mid = 0.5 * (lo.y_m + hi.y_m);
        let mut ends = vec![
            (
                Point2d::new(3.795052593046322, 6.143265555690034),
                Point2d::new(15.80576864610808, 4.1848209533404575),
            ),
            (Point2d::new(3.8, 4.0), Point2d::new(12.0, 1.0)),
            (Point2d::new(1.4, 3.7), Point2d::new(8.0, 7.2)),
            (Point2d::new(4.6, 7.2), Point2d::new(11.9, 3.0)),
        ];
        for (x0, x1) in [(1.5, 15.0), (2.5, 8.0), (6.0, 14.0), (14.5, 2.0)] {
            ends.push((Point2d::new(x0, mid), Point2d::new(x1, mid)));
        }
        let path_bits = |path: Option<crate::pathfinding::PlannedPath>| {
            path.map(|path| {
                path.waypoints
                    .iter()
                    .flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
                    .collect::<Vec<u64>>()
            })
        };
        let (mut routed, mut compared) = (0, 0);
        for sweep in &sweeps {
            let plans = |eager: bool| {
                EAGER_SWEEPS.with(|e| e.set(eager));
                let cache = crate::pathfinding::PlanGraphCache::new();
                let plan = |(start, goal): (Point2d, Point2d), cache| {
                    path_bits(crate::pathfinding::find_path_with_footprint_cached(
                        &pack,
                        start,
                        goal,
                        Alliance::Blue,
                        r,
                        pack.default_avoid_mask(),
                        0,
                        &[],
                        &[],
                        Some(&square),
                        sweep,
                        cache,
                    ))
                };
                // the first plan of a key bakes it; the plans after it build
                // over the baked corners
                let _ = plan(
                    (Point2d::new(2.0, 2.0), Point2d::new(14.0, 6.0)),
                    Some(&cache),
                );
                let found: Vec<_> = ends
                    .iter()
                    .flat_map(|&pair| [plan(pair, Some(&cache)), plan(pair, None)])
                    .collect();
                EAGER_SWEEPS.with(|e| e.set(false));
                found
            };
            let (lazy, eager) = (plans(false), plans(true));
            for (k, (lazy, eager)) in lazy.iter().zip(&eager).enumerate() {
                assert_eq!(lazy, eager, "{sweep:?}: {:?}", ends[k / 2]);
                routed += usize::from(lazy.is_some());
                compared += 1;
            }
        }
        assert!(
            compared == 64 && routed >= 40,
            "{routed} of {compared} plans routed"
        );
    }

    /// an edge from a start inside a concave region leaves the region once:
    /// from inside the left arm of a U, a straight edge that crosses the
    /// notch and passes through the right arm is refused, and one that
    /// leaves over the left arm's top clear of the U is taken.
    #[test]
    fn an_edge_from_inside_a_concave_region_does_not_enter_it_again() {
        let u = region(
            "u",
            &[
                (2.0, 1.0),
                (4.6, 1.0),
                (4.6, 3.0),
                (3.6, 3.0),
                (3.6, 2.0),
                (3.0, 2.0),
                (3.0, 3.0),
                (2.0, 3.0),
            ],
        );
        let obstacles = [&u];
        let start = Point2d::new(2.5, 2.6);
        assert!(point_in_shape(start, &u.shape));
        let direct = |goal: Point2d| {
            let graph = VisibilityGraph::build_from_obstacles_prefab(
                start,
                goal,
                &obstacles,
                0.5,
                &[],
                &[],
                None,
                &SweepHeading::Travel,
                &[0],
                None,
            );
            graph.has_edge(graph.start_index(), graph.end_index())
        };
        assert!(!direct(Point2d::new(6.0, 2.6)), "through the right arm");
        assert!(direct(Point2d::new(2.5, 5.0)), "up over the left arm's top");
    }

    /// a contact node carries its end's run on and nothing else: in the
    /// last retry's graph for the start parked against the Field pack's
    /// hub, no node outside the start's run has an edge into one of the
    /// start's contact nodes.
    #[test]
    fn a_contact_node_is_entered_only_along_its_ends_run() {
        let pack = field_pack();
        let r = 0.622;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(3.7212, 3.4751), Point2d::new(7.0, 3.0));
        let (lo, hi) = pack.coordinate_bounds();
        let bounds = [crate::field::KeepIn::Rect { min: lo, max: hi }];
        let plan = PlanSweep::new(
            start,
            goal,
            &hard,
            r,
            None,
            &SweepHeading::Travel,
            &[],
            None,
        );
        let graph = VisibilityGraph::build_with_corner_arcs(
            start,
            goal,
            &hard,
            r,
            &[],
            &bounds,
            &plan,
            Retry::Contact,
        )
        .expect("the start has contact nodes");
        let own = plan.extras(Retry::Contact, &hard, r, &[], &bounds);
        let first = graph.corner_end;
        let contact = |k: usize| k >= first && own.contact_of(k - first).is_some();
        let starts = first + own.walls..first + own.walls + own.starts;
        let run = |k: usize| k == 0 || (contact(k) && starts.contains(&k));
        assert!((0..graph.len()).any(|k| contact(k) && starts.contains(&k)));
        for from in 0..graph.len() {
            for &(to, _) in graph.neighbors(from) {
                if contact(to) && starts.contains(&to) {
                    assert!(run(from), "{from} -> {to}");
                }
            }
        }
    }

    /// a point robot of 0.65 m parked 0.28 m off the red trench's end and
    /// 0.37 m off the red bump beside it. Its contact run with the bump
    /// ends on the leg to the trench's corner node at the start's trench
    /// distance, 0.66 m from the bump; the leg along the trench's top from
    /// there passes 0.58 m from the bump, contact beginning again, and is
    /// refused.
    #[test]
    fn a_contact_run_that_ended_does_not_begin_again() {
        let pack = shipped_pack();
        let r = 0.65;
        let (hard, _) = pack.planning_sets(Alliance::Blue, pack.default_avoid_mask(), 0);
        let (start, goal) = (Point2d::new(11.0408, 6.6883), Point2d::new(13.0386, 2.9137));
        if let Some(route) = crate::pathfinding::find_path(
            &pack,
            start,
            goal,
            Alliance::Blue,
            r,
            pack.default_avoid_mask(),
            0,
            &[],
            &[],
        ) {
            assert_runs_press_no_deeper(&route.waypoints, &hard, r, "trench");
        }
    }

    /// a held 0.88 m square turned 45 degrees, planned for red, parked in
    /// the pocket between the shipped blue tower, the blue depot and the
    /// wall with its corner past the wall. The way out passes the depot's
    /// lower-right corner with less room than the square's circumradius,
    /// where corner and arc nodes stand too far off, and its first build,
    /// with its own nodes, finds nothing; the last retry passes the corner
    /// by an outline corner, the square just clear of the depot.
    #[test]
    fn a_turned_square_in_the_pocket_passes_the_depot_by_an_outline_corner() {
        let pack = shipped_pack();
        let square = square_footprint(0.44);
        let heading = std::f64::consts::FRAC_PI_4;
        let (start, goal) = (
            Point2d::new(0.3828942091025544, 4.635347955482562),
            Point2d::new(4.123427538614157, 7.9456455101471635),
        );
        let (retries, route) = plan_retries(|| {
            crate::pathfinding::find_path_with_footprint(
                &pack,
                start,
                goal,
                Alliance::Red,
                square.circumradius_m(),
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&square),
                &SweepHeading::Hold(heading),
            )
            .map(|p| p.waypoints)
        });
        assert_eq!(retries, [Retry::Slides, Retry::Contact]);
        let route = route.expect("a route past the depot's corner");
        let depot_corner = Point2d::new(0.682, 5.43 - 0.44 * std::f64::consts::SQRT_2);
        assert!(
            route.iter().any(|p| distance(*p, depot_corner) < 1e-3),
            "{route:?}"
        );
        let (hard, _) = pack.planning_sets(Alliance::Red, pack.default_avoid_mask(), 0);
        assert_turned_square_presses_no_deeper(&route, &hard, heading);
    }

    /// a start that stands exactly on an obstacle's face slides both ways
    /// along it, as one a hair off the face does.
    #[test]
    fn an_endpoint_on_a_face_slides_along_it() {
        let block = Shape::Rectangle {
            min: Point2d::new(4.0, 2.0),
            max: Point2d::new(6.0, 4.0),
        };
        for endpoint in [
            Point2d::new(5.0, 2.0),
            Point2d::new(4.0, 2.0),
            Point2d::new(5.0, 1.999),
        ] {
            let mut dirs = Vec::new();
            slide_directions(endpoint, &block, 0.5, &mut dirs);
            assert!(
                dirs.contains(&(1.0, 0.0)) && dirs.contains(&(-1.0, 0.0)),
                "{endpoint:?}: {dirs:?}"
            );
        }
    }

    /// a goal 1 cm off a box's corner, at the 0.5 m radius, reached from 3 m
    /// up and to the left. The direct chord passes 2.0 micrometres nearer
    /// the corner than the goal stands, within the depth tolerance, and is
    /// the route.
    #[test]
    fn a_chord_micrometres_nearer_than_its_goal_is_the_route() {
        let pack = parse_game_pack(
            "[meta]\nname = \"Box\"\nyear = 2026\nversion = 1\n\n[field]\n\
             lengthM = 12.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n\
             [[obstacles]]\nid = \"box\"\nshape = \"rectangle\"\nminM = [4.0, 3.0]\n\
             maxM = [6.0, 5.0]\n",
        )
        .unwrap();
        let (start, goal) = (
            Point2d::new(3.8437513957, 7.0855435829),
            Point2d::new(6.0070710678, 5.0070710678),
        );
        let corner = Point2d::new(6.0, 5.0);
        let short = distance(goal, corner) - distance_point_to_segment(corner, start, goal);
        assert!(short > 1e-6 && short < DEPTH_TOLERANCE_M, "{short}");
        let route = point_mode_plan(&pack, start, goal, 0.5);
        assert_eq!(route, vec![start, goal]);
    }

    /// a U-shaped obstacle whose arms stand 4 m apart: a start 0.1 m above
    /// the left arm and a goal 0.4 m above the right one, at the 0.5 m
    /// radius. The direct edge is in contact near each end and clear over
    /// the notch, two runs. Held to the deeper end's floor alone, the run
    /// into the goal passes 0.37 m from the right arm's inner corner, deeper
    /// than the goal stands; each run is held to its own end.
    #[test]
    fn each_contact_run_against_a_concave_shape_keeps_its_own_ends_floor() {
        let u = Obstacle {
            id: "u".into(),
            shape: Shape::Polygon {
                vertices: vec![
                    Point2d::new(0.0, 0.0),
                    Point2d::new(6.0, 0.0),
                    Point2d::new(6.0, 3.0),
                    Point2d::new(5.0, 3.0),
                    Point2d::new(5.0, 1.0),
                    Point2d::new(1.0, 1.0),
                    Point2d::new(1.0, 3.0),
                    Point2d::new(0.0, 3.0),
                ],
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let obstacles = [&u];
        let (start, goal) = (Point2d::new(0.5, 3.1), Point2d::new(5.5, 3.4));
        let r = 0.5;
        assert!(leg_clearance(start, goal, &u.shape) >= 0.1 - 1e-9);
        assert!(distance_point_to_segment(Point2d::new(5.0, 3.0), start, goal) < 0.4 - 1e-3);
        let graph = VisibilityGraph::build_from_obstacles(start, goal, &obstacles, r, &[]);
        assert!(
            !graph.has_edge(graph.start_index(), graph.end_index()),
            "the direct edge arrives deeper than the goal stands"
        );
    }

    /// a start inside a U-shaped `.avoid(Region)`, in its left arm, at the
    /// 0.5 m radius: the edge east leaves the region once, crosses the notch
    /// clear of it, and passes 0.28 m over the right arm. Contact resumes
    /// after the band was left: the edge runs through the region's clearance
    /// zone after its exit, and is refused.
    #[test]
    fn an_exit_from_a_concave_region_keeps_one_contact_run() {
        let u = Obstacle {
            id: "u".into(),
            shape: Shape::Polygon {
                vertices: vec![
                    Point2d::new(0.0, 0.0),
                    Point2d::new(6.0, 0.0),
                    Point2d::new(6.0, 3.0),
                    Point2d::new(5.0, 3.0),
                    Point2d::new(5.0, 1.0),
                    Point2d::new(1.0, 1.0),
                    Point2d::new(1.0, 3.0),
                    Point2d::new(0.0, 3.0),
                ],
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let obstacles = [&u];
        let (start, goal) = (Point2d::new(0.5, 2.5), Point2d::new(8.0, 3.8));
        assert!(point_in_shape(start, &u.shape));
        let r = 0.5;
        let far = |t: f64| {
            let p = Point2d::new(
                start.x_m + (goal.x_m - start.x_m) * t,
                start.y_m + (goal.y_m - start.y_m) * t,
            );
            point_shape_distance(p, &u.shape)
        };
        assert!(far(0.33) > r && far(0.6) < r);
        let graph = VisibilityGraph::build_from_obstacles_prefab(
            start,
            goal,
            &obstacles,
            r,
            &[],
            &[],
            None,
            &SweepHeading::Travel,
            &[0],
            None,
        );
        assert!(!graph.has_edge(graph.start_index(), graph.end_index()));
        let convex = Obstacle {
            id: "block".into(),
            shape: Shape::Rectangle {
                min: Point2d::new(0.0, 0.0),
                max: Point2d::new(1.0, 3.0),
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let graph = VisibilityGraph::build_from_obstacles_prefab(
            start,
            goal,
            &[&convex],
            r,
            &[],
            &[],
            None,
            &SweepHeading::Travel,
            &[0],
            None,
        );
        assert!(
            graph.has_edge(graph.start_index(), graph.end_index()),
            "an exit from the left arm alone is admitted"
        );
    }

    /// a goal parked 0.18 m off the shipped tower's west face, between it
    /// and the wall, at the 0.622 m radius and with a held 0.88 m square.
    /// The first build finds no route. Held to the contact rule alone, the
    /// retry's route arrives across the tower's top-left corner: 0.048 m
    /// from the tower in point mode, and with the square about 0.30 m into
    /// it where the goal leaves it 0.26 m in. The retry's route arrives no
    /// deeper than the goal stands.
    #[test]
    fn a_second_build_route_to_a_parked_goal_arrives_no_deeper_than_the_goal() {
        let pack = shipped_pack();
        let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
        let (start, end) = (Point2d::new(9.5989, 1.0963), Point2d::new(0.8193, 4.0689));
        let r = 0.622;
        let before = second_builds();
        let point =
            crate::pathfinding::find_path(&pack, start, end, Alliance::Blue, r, 0, 0, &[], &[])
                .expect("a point-mode route");
        assert_eq!(second_builds(), before + 1, "the first build found a route");
        assert_route_presses_no_deeper(&point.waypoints, &hard, r, "point");
        let half = 0.44;
        let square = square_footprint(half);
        let before = second_builds();
        let held = crate::pathfinding::find_path_with_footprint(
            &pack,
            start,
            end,
            Alliance::Blue,
            square.circumradius_m(),
            0,
            0,
            &[],
            &[],
            Some(&square),
            &SweepHeading::Hold(0.0),
        )
        .expect("a held route");
        assert_eq!(second_builds(), before + 1, "the first build found a route");
        // the shortest move that parts the held square at `c` from a
        // rectangle
        let depth = |c: Point2d, shape: &Shape| match shape {
            Shape::Rectangle { min, max } => {
                let x = (c.x_m + half - min.x_m).min(max.x_m - (c.x_m - half));
                let y = (c.y_m + half - min.y_m).min(max.y_m - (c.y_m - half));
                x.min(y).max(0.0)
            }
            _ => unreachable!("the shipped pack is rectangles"),
        };
        let w = &held.waypoints;
        for (i, leg) in w.windows(2).enumerate() {
            for o in &hard {
                let mut allowed = 0.0f64;
                if i == 0 {
                    allowed = allowed.max(depth(w[0], &o.shape));
                }
                if i + 2 == w.len() {
                    allowed = allowed.max(depth(w[w.len() - 1], &o.shape));
                }
                let steps = (distance(leg[0], leg[1]) / 0.01).ceil() as usize;
                for k in 0..=steps {
                    let t = k as f64 / steps as f64;
                    let c = Point2d::new(
                        leg[0].x_m + (leg[1].x_m - leg[0].x_m) * t,
                        leg[0].y_m + (leg[1].y_m - leg[0].y_m) * t,
                    );
                    assert!(
                        depth(c, &o.shape) <= allowed + DEPTH_TOLERANCE_M,
                        "{w:?}: the square at {c:?} is {:.3} m into {}, its end {allowed:.3} m",
                        depth(c, &o.shape),
                        o.id
                    );
                }
            }
        }
    }

    /// a start parked within the radius of an obstacle keeps its edges in
    /// point mode, the way it does with a footprint: the sweep may stay in
    /// contact with that obstacle while leaving it, and driving through it is
    /// still refused.
    #[test]
    fn point_mode_start_touching_an_obstacle_can_still_escape() {
        let wall = wall_obstacle(); // x 4..5, y 1..6
        let obstacles = [&wall];
        let r = 0.44;
        // 0.3 m off the west face: inside the clearance band.
        let start = Point2d::new(3.7, 3.0);
        let graph = VisibilityGraph::build_from_obstacles(
            start,
            Point2d::new(1.0, 3.0),
            &obstacles,
            r,
            &[],
        );
        assert!(
            crate::pathfinding::dijkstra(&graph, graph.start_index(), graph.end_index()).is_some(),
            "a pose against an obstacle must be able to plan an escape in point mode"
        );
        // goal pressed against the east face: the direct edge carries the
        // center through the wall and is refused; the route goes around and
        // holds the radius everywhere but at its two parked endpoints.
        let end = Point2d::new(5.3, 3.0);
        let graph = VisibilityGraph::build_from_obstacles(start, end, &obstacles, r, &[]);
        assert!(!graph.has_edge(graph.start_index(), graph.end_index()));
        let path = crate::pathfinding::dijkstra(&graph, graph.start_index(), graph.end_index())
            .expect("a route around the wall exists");
        let pts: Vec<Point2d> = path.path.iter().map(|&i| graph.node(i)).collect();
        assert!(pts.len() >= 4, "route must go around: {pts:?}");
        for w in pts.windows(2) {
            assert!(!segment_crosses_shape(w[0], w[1], &wall.shape));
        }
        for w in pts[1..pts.len() - 1].windows(2) {
            let d = leg_clearance(w[0], w[1], &wall.shape);
            assert!(
                d >= r - 1e-6,
                "interior leg {w:?} passes {d:.3} m from the wall"
            );
        }
    }

    // Sweep heading

    fn rect_footprint(
        half_x: f64,
        half_y: f64,
        ext: crate::field::RobotExtension,
    ) -> RobotFootprint {
        RobotFootprint::new(
            vec![
                Point2d::new(-half_x, -half_y),
                Point2d::new(half_x, -half_y),
                Point2d::new(half_x, half_y),
                Point2d::new(-half_x, half_y),
            ],
            ext,
        )
        .expect("valid footprint")
    }

    #[test]
    fn clear_endpoint_does_not_skip_contact_before_the_first_sweep_sample() {
        let footprint = rect_footprint(0.2, 0.2, crate::field::RobotExtension::none());
        for angle in [0.0_f64, std::f64::consts::FRAC_PI_2, 0.37] {
            let rotate = |p: Point2d| {
                Point2d::new(
                    p.x_m * angle.cos() - p.y_m * angle.sin(),
                    p.x_m * angle.sin() + p.y_m * angle.cos(),
                )
            };
            let start = rotate(Point2d::new(2.0, 2.0));
            let end = rotate(Point2d::new(5.0, 5.0));
            let obstacle = Obstacle {
                id: "near corner sliver".into(),
                shape: Shape::Circle {
                    center: rotate(Point2d::new(2.205, 1.81)),
                    radius_m: 0.0001,
                },
                alliance: Alliance::Neutral,
                note: None,
            };
            let obstacles = [&obstacle];
            let sweep = SweepCtx::new(
                footprint.circumradius_m(),
                Some(&footprint),
                &SweepHeading::Hold(angle),
                &obstacles,
            );
            let mut outline = vec![Point2d::new(0.0, 0.0); sweep.outline_len()];
            sweep.place_outline(start, 0.0, &mut outline);
            assert!(!polygon_intersects_shape(&outline, &obstacle.shape));
            let escapes = endpoint_escape_set(start, &obstacles, sweep.reach_m());
            assert_eq!(escapes, [0]);
            assert!(!line_of_sight_with_escape(
                start,
                end,
                &obstacles,
                &sweep,
                &escapes,
                &[],
                &[],
                &[]
            ));
            assert!(!line_of_sight_with_escape(
                end,
                start,
                &obstacles,
                &sweep,
                &[],
                &escapes,
                &[],
                &[]
            ));
        }
    }

    /// against a concave shape, contact along an edge can return at the far
    /// end without reaching the samples beside it: a comb whose base a start
    /// is parked against, with one narrow tooth under the other end. Leaving
    /// the base is an escape; the far end is not exempted, and its own
    /// contact with the tooth refuses the edge.
    #[test]
    fn an_escape_edge_is_refused_for_contact_at_its_far_end() {
        let p = Point2d::new;
        let comb = |bar_top: f64, tooth_x: f64, tooth_top: f64| Obstacle {
            id: "comb".into(),
            shape: Shape::Polygon {
                vertices: vec![
                    p(-0.5, -0.8),
                    p(tooth_x + 0.01, -0.8),
                    p(tooth_x + 0.01, tooth_top),
                    p(tooth_x - 0.01, tooth_top),
                    p(tooth_x - 0.01, -0.6),
                    p(0.5, -0.6),
                    p(0.5, bar_top),
                    p(-0.5, bar_top),
                ],
            },
            alliance: Alliance::Neutral,
            note: None,
        };
        let clear = |a: Point2d, b: Point2d, comb: &Obstacle, ctx: &SweepCtx| {
            line_of_sight_with_escape(a, b, &[comb], ctx, &[0], &[], &[], &[])
        };
        // point mode at 0.45 m: the tooth tip is 0.445 m below the far end,
        // and the last sample, 8 cm short of it, is 0.4505 m from the tip.
        let (a, b) = (p(0.0, 0.0), p(2.0, 0.0));
        let comb_near = comb(-0.3, 2.0, -0.445);
        let comb_far = comb(-0.3, 2.0, -0.455);
        let ctx = SweepCtx::new(0.45, None, &SweepHeading::Travel, &[&comb_near]);
        assert!(!clear(a, b, &comb_near, &ctx));
        assert!(clear(a, b, &comb_far, &ctx));
        // a 0.2 m square held square, on a 20 m edge whose samples stand
        // 21 cm apart: the outline at the far end overlaps the tooth by 1 mm.
        let square = square_footprint(0.1);
        let (a, b) = (p(0.0, 0.0), p(20.0, 0.0));
        let comb_near = comb(-0.05, 20.0, -0.099);
        let comb_far = comb(-0.05, 20.0, -0.101);
        let ctx = SweepCtx::new(
            square.circumradius_m(),
            Some(&square),
            &SweepHeading::Hold(0.0),
            &[&comb_near],
        );
        assert!(!clear(a, b, &comb_near, &ctx));
        assert!(clear(a, b, &comb_far, &ctx));
    }

    #[test]
    fn rectangular_bounds_use_the_held_bumper_outline() {
        let half = 18.25 * 0.0254;
        let fp = rect_footprint(half, half, crate::field::RobotExtension::none());
        let radius = fp.circumradius_m();
        let region = crate::field::KeepIn::Rect {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(16.541, 8.0693),
        };
        let corner = Point2d::new(5.26 + radius, 1.3 - radius);
        assert!(!region.allows_center(corner, radius));
        for heading in [0.0, std::f64::consts::PI] {
            let ctx = SweepCtx::new(radius, Some(&fp), &SweepHeading::Hold(heading), &[]);
            assert!(ctx.allows_center(&region, corner, radius));
        }
        for heading in [
            SweepHeading::Travel,
            SweepHeading::Hold(std::f64::consts::FRAC_PI_4),
            SweepHeading::Rotating {
                start_rad: 0.0,
                targets_rad: vec![std::f64::consts::FRAC_PI_2],
            },
        ] {
            let ctx = SweepCtx::new(radius, Some(&fp), &heading, &[]);
            assert!(!ctx.allows_center(&region, corner, radius));
        }
        let circle = SweepCtx::new(radius, None, &SweepHeading::Hold(0.0), &[]);
        assert!(!circle.allows_center(&region, corner, radius));
    }

    #[test]
    fn rectangular_bounds_preserve_unskinned_directional_extensions() {
        let fp = rect_footprint(
            0.4,
            0.2,
            crate::field::RobotExtension {
                front_m: 0.3,
                left_m: 0.15,
                ..crate::field::RobotExtension::none()
            },
        );
        let region = crate::field::KeepIn::Rect {
            min: Point2d::new(-2.0, -2.0),
            max: Point2d::new(2.0, 2.0),
        };
        let radius = fp.circumradius_m();
        let held = SweepCtx::new(radius, Some(&fp), &SweepHeading::Hold(0.0), &[]);
        assert!(held.allows_center(&region, Point2d::new(1.3, 1.65), radius));
        assert!(!held.allows_center(&region, Point2d::new(1.3 + 1e-8, 1.65), radius));
        assert!(!held.allows_center(&region, Point2d::new(1.3, 1.65 + 1e-8), radius));
        assert!(held.allows_center(&region, Point2d::new(-1.59, -1.79), radius));
        let reversed = SweepCtx::new(
            radius,
            Some(&fp),
            &SweepHeading::Hold(std::f64::consts::PI),
            &[],
        );
        assert!(!reversed.allows_center(&region, Point2d::new(-1.59, -1.79), radius));
    }

    #[test]
    fn circular_keep_ins_retain_rotation_safe_clearance() {
        let fp = rect_footprint(0.4, 0.2, crate::field::RobotExtension::none());
        let radius = fp.circumradius_m();
        let region = crate::field::KeepIn::Circle {
            center: Point2d::new(0.0, 0.0),
            radius_m: 2.0,
        };
        let held = SweepCtx::new(radius, Some(&fp), &SweepHeading::Hold(0.0), &[]);
        assert!(held.allows_center(&region, Point2d::new(1.5, 0.0), radius));
        assert!(!held.allows_center(&region, Point2d::new(1.6, 0.0), radius));
    }

    /// a face at x = `face_x` spanning y 3..7, east of the middle of the
    /// (5, 1) -> (5, 9) leg the tests below drive; both endpoints are well
    /// out of its reach, so no escape exemption applies.
    fn east_face(face_x: f64) -> Obstacle {
        Obstacle {
            id: "face".to_string(),
            shape: Shape::Rectangle {
                min: Point2d::new(face_x, 3.0),
                max: Point2d::new(face_x + 1.0, 7.0),
            },
            alliance: Alliance::Neutral,
            note: None,
        }
    }

    fn direct_edge_admitted(fp: &RobotFootprint, sweep: &SweepHeading, face: &Obstacle) -> bool {
        let obstacles = [face];
        let graph = VisibilityGraph::build_from_obstacles_with_footprint(
            Point2d::new(5.0, 1.0),
            Point2d::new(5.0, 9.0),
            &obstacles,
            fp.circumradius_m(),
            &[],
            &[],
            Some(fp),
            sweep,
        );
        graph.has_edge(graph.start_index(), graph.end_index())
    }

    /// a holonomic leg holds its heading in the field frame while it
    /// translates. A 0.9 x 0.7 rectangle held at heading 0 driving north past
    /// a face 0.37 m east of the leg reaches 0.45 m east of its center and
    /// overlaps the face by 0.08 m; swept along the direction of travel it
    /// would present its 0.35 m half-width and clear.
    #[test]
    fn a_held_heading_is_swept_in_the_field_frame() {
        let fp = rect_footprint(0.45, 0.35, crate::field::RobotExtension::none());
        let face = east_face(5.37);
        assert!(
            !direct_edge_admitted(&fp, &SweepHeading::Hold(0.0), &face),
            "held at heading 0 the 0.45 m half-length faces the wall"
        );
        assert!(
            direct_edge_admitted(&fp, &SweepHeading::Hold(std::f64::consts::FRAC_PI_2), &face),
            "held at heading pi/2 the 0.35 m half-width faces the wall and clears"
        );
        assert!(
            direct_edge_admitted(&fp, &SweepHeading::Travel, &face),
            "a face-travel drive presents its half-width to the wall"
        );
    }

    /// the extension is robot-frame: a front extension held at heading 0
    /// points east whichever way the leg goes.
    #[test]
    fn an_extension_turns_with_the_held_heading() {
        let ext = crate::field::RobotExtension {
            front_m: 0.3,
            back_m: 0.0,
            left_m: 0.0,
            right_m: 0.0,
        };
        let fp = rect_footprint(0.4, 0.4, ext);
        let face = east_face(5.5);
        assert!(
            !direct_edge_admitted(&fp, &SweepHeading::Hold(0.0), &face),
            "the 0.3 m front extension held at heading 0 reaches 0.7 m east"
        );
        assert!(
            direct_edge_admitted(&fp, &SweepHeading::Travel, &face),
            "face-travel carries the extension north, and the 0.4 m side clears"
        );
    }

    /// a leg that turns is planned against the hull of its outline over the
    /// whole turn: 0.9 x 0.7 turning from 0 to pi/2 reaches its circumradius
    /// (0.57 m) in every direction and cannot pass a face 0.5 m off the leg,
    /// although either end heading alone would (0.45 m and 0.35 m).
    #[test]
    fn a_rotating_leg_is_swept_as_the_hull_over_its_turn() {
        let fp = rect_footprint(0.45, 0.35, crate::field::RobotExtension::none());
        let face = east_face(5.5);
        let turn = SweepHeading::Rotating {
            start_rad: 0.0,
            targets_rad: vec![std::f64::consts::FRAC_PI_2],
        };
        assert!(!direct_edge_admitted(&fp, &turn, &face));
        assert!(direct_edge_admitted(&fp, &SweepHeading::Hold(0.0), &face));
        assert!(direct_edge_admitted(
            &fp,
            &SweepHeading::Hold(std::f64::consts::FRAC_PI_2),
            &face
        ));
    }

    /// the hull covers the outline at every heading in the turn and stands
    /// no more than the documented excess outside it.
    #[test]
    fn the_rotation_hull_covers_every_heading_within_a_centimetre() {
        let fp = rect_footprint(0.45, 0.35, crate::field::RobotExtension::none());
        let eff = fp.effective_vertices();
        let (start, target) = (0.3, 0.3 + 2.4);
        let hull = rotation_hull(&eff, start, &[target]);
        let rc = fp.circumradius_m();
        for i in 0..=240 {
            let h = start + (target - start) * (i as f64) / 240.0;
            for v in rotate_outline(&eff, h) {
                assert!(
                    point_in_polygon(v, &hull)
                        || point_shape_distance(
                            v,
                            &Shape::Polygon {
                                vertices: hull.clone()
                            }
                        ) < 1e-9,
                    "outline vertex {v:?} at heading {h} escapes the hull"
                );
            }
        }
        for v in &hull {
            let r = (v.x_m * v.x_m + v.y_m * v.y_m).sqrt();
            assert!(
                r <= rc + ROTATION_HULL_EXCESS_M + 1e-9,
                "hull vertex {v:?} stands {} m outside the circumradius",
                r - rc
            );
        }
    }

    #[test]
    fn the_rotation_hull_covers_reversals_and_the_pi_seam() {
        let fp = rect_footprint(
            0.45,
            0.35,
            crate::field::RobotExtension {
                front_m: 0.2,
                ..crate::field::RobotExtension::none()
            },
        );
        let eff = fp.effective_vertices();
        let rc = fp.circumradius_m();
        let covered = |hull: &[Point2d], h: f64| {
            rotate_outline(&eff, h).into_iter().all(|v| {
                point_in_polygon(v, hull)
                    || point_shape_distance(
                        v,
                        &Shape::Polygon {
                            vertices: hull.to_vec(),
                        },
                    ) < 1e-9
            })
        };
        for (start, targets) in [(0.0, vec![2.0, -1.0]), (3.0, vec![-3.0]), (0.5, vec![0.5])] {
            let hull = rotation_hull(&eff, start, &targets);
            let mut cur = start;
            for &target in &targets {
                let delta = crate::field::wrap_pi(target - cur);
                for i in 0..=120 {
                    let h = cur + delta * (i as f64) / 120.0;
                    assert!(
                        covered(&hull, h),
                        "heading {h} escapes the hull of {start} -> {targets:?}"
                    );
                }
                cur = target;
            }
            for v in &hull {
                let r = (v.x_m * v.x_m + v.y_m * v.y_m).sqrt();
                assert!(r <= rc + ROTATION_HULL_EXCESS_M + 1e-9);
            }
        }
        // 3.0 -> -3.0 is a 0.28 rad turn through pi, not a 6 rad turn back
        // through zero: the extended nose at heading 0 stays uncovered.
        let hull = rotation_hull(&eff, 3.0, &[-3.0]);
        assert!(!covered(&hull, 0.0));
    }

    #[test]
    fn keep_in_endpoint_slack_admits_a_last_ulp_miss_only() {
        let pack = tiny_pack_empty();
        let region = [crate::field::KeepIn::Rect {
            min: Point2d::new(1.0, 1.0),
            max: Point2d::new(8.0, 8.0),
        }];
        for (past, admitted) in [(0.0, true), (5e-7, true), (2e-6, false)] {
            let goal = Point2d::new(8.0 + past, 5.0);
            let graph = VisibilityGraph::build_keep_in(
                &pack,
                Point2d::new(2.0, 5.0),
                goal,
                Alliance::Neutral,
                0.3,
                0,
                &[],
                &region,
            );
            assert_eq!(
                graph.has_edge(graph.start_index(), graph.end_index()),
                admitted,
                "goal {past} m past the boundary"
            );
        }
    }

    #[test]
    fn corner_nodes_must_satisfy_every_keep_in() {
        // wall [4,4]-[6,6] inflated by 0.3 puts its corners at 3.7 and 6.3.
        let pack = tiny_pack_with_one_obstacle();
        let rect = crate::field::KeepIn::Rect {
            min: Point2d::new(1.0, 1.0),
            max: Point2d::new(6.2, 9.0),
        };
        let circle = crate::field::KeepIn::Circle {
            center: Point2d::new(5.0, 3.7),
            radius_m: 1.9,
        };
        let corners = |keep_in: &[crate::field::KeepIn]| {
            VisibilityGraph::build_keep_in(
                &pack,
                Point2d::new(2.0, 2.0),
                Point2d::new(2.0, 8.0),
                Alliance::Neutral,
                0.3,
                0,
                &[],
                keep_in,
            )
            .len()
                - 2
        };
        assert_eq!(corners(&[]), 4);
        assert_eq!(corners(&[rect]), 2);
        assert_eq!(corners(&[circle]), 2);
        assert_eq!(corners(&[rect, circle]), 1);
    }

    #[test]
    fn a_reflex_corner_node_is_isolated_and_routes_still_clear_the_notch() {
        // an L whose inner corner (3,3) inflates into the obstacle body.
        let toml = r#"
[meta]
name = "L"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"

[[field.obstacles]]
id = "ell"
type = "polygon"
verticesM = [[2.0, 2.0], [6.0, 2.0], [6.0, 3.0], [3.0, 3.0], [3.0, 6.0], [2.0, 6.0]]
alliance = "neutral"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [5.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
        let pack = parse_game_pack(toml).unwrap();
        let (start, end) = (Point2d::new(4.5, 4.5), Point2d::new(1.0, 1.0));
        let graph = VisibilityGraph::build(&pack, start, end, Alliance::Neutral, 0.3, 0, &[]);
        let reflex = Point2d::new(3.0, 3.0);
        let notch_node = (2..graph.len())
            .min_by(|&a, &b| {
                distance(graph.node(a), reflex).total_cmp(&distance(graph.node(b), reflex))
            })
            .unwrap();
        assert!(point_in_shape(
            graph.node(notch_node),
            &pack.obstacles[0].shape
        ));
        assert!(graph.neighbors(notch_node).is_empty());

        let route = crate::pathfinding::find_path(
            &pack,
            start,
            end,
            Alliance::Neutral,
            0.3,
            0,
            0,
            &[],
            &[],
        )
        .expect("a route out of the notch");
        assert!(route.waypoints.len() >= 3);
        for w in route.waypoints.windows(2) {
            assert!(!segment_crosses_shape(w[0], w[1], &pack.obstacles[0].shape));
            assert!(!shape_within_reach_of_segment(
                &pack.obstacles[0].shape,
                w[0],
                w[1],
                0.3
            ));
        }
    }

    #[test]
    fn sweep_heading_follows_the_rotation_spec() {
        use crate::rotation::{HeadingSpec, RotationKeyframe};
        assert_eq!(
            SweepHeading::from_heading_spec(&HeadingSpec::face_travel(1.0)),
            SweepHeading::Travel
        );
        assert_eq!(
            SweepHeading::from_heading_spec(&HeadingSpec::hold(1.0)),
            SweepHeading::Hold(1.0)
        );
        let kf = |angle_rad: f64| RotationKeyframe {
            at_fraction: 1.0,
            angle_rad,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        };
        // keyframes at the start heading (modulo 2 pi) are a hold.
        let mut spec = HeadingSpec::hold(1.0);
        spec.keyframes = vec![kf(1.0 + std::f64::consts::TAU)];
        assert_eq!(
            SweepHeading::from_heading_spec(&spec),
            SweepHeading::Hold(1.0)
        );
        // anything else turns through the targets in order, repeats dropped.
        spec.keyframes = vec![kf(2.0), kf(2.0), kf(-1.0)];
        assert_eq!(
            SweepHeading::from_heading_spec(&spec),
            SweepHeading::Rotating {
                start_rad: 1.0,
                targets_rad: vec![2.0, -1.0],
            }
        );
    }

    /// the shipped pack: a 0.88 m square holding heading 0 fits the 1.30 m
    /// corridor between the field wall and trenchRight and drives straight
    /// along y = 0.7 through it. The same square turning through a quarter
    /// turn on that leg sweeps its 0.622 m circumradius in every direction:
    /// 1.244 m still fits the corridor, but not along y = 0.7 (0.7 + 0.622 >
    /// 1.30), so the turning route detours to the trench's corner nodes and
    /// keeps its center the circumradius off trenchRight, tangent to the
    /// face at the closest approach.
    #[test]
    fn a_held_square_routes_through_the_trench_corridor() {
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/fields/rebuilt-2026.toml"
        ))
        .expect("shipped pack");
        let pack = parse_game_pack(&text).expect("shipped pack parses");
        let fp = rect_footprint(0.44, 0.44, crate::field::RobotExtension::none());
        let (start, end) = (Point2d::new(2.0, 0.7), Point2d::new(7.5, 0.7));
        let plan = |sweep: &SweepHeading| {
            crate::pathfinding::find_path_with_footprint(
                &pack,
                start,
                end,
                Alliance::Blue,
                fp.circumradius_m(),
                pack.default_avoid_mask(),
                0,
                &[],
                &[],
                Some(&fp),
                sweep,
            )
        };
        let held = plan(&SweepHeading::Hold(0.0)).expect("the held square fits the corridor");
        assert_eq!(
            held.waypoints,
            vec![start, end],
            "held: {:?}",
            held.waypoints
        );
        let turning = plan(&SweepHeading::Rotating {
            start_rad: 0.0,
            targets_rad: vec![std::f64::consts::FRAC_PI_2],
        })
        .expect("the turning square's 1.244 m hull fits the 1.30 m corridor");
        assert!(
            turning.waypoints.len() > 2,
            "a turning leg along y = 0.7 would carry the hull into trenchRight; it has to \
             detour: {:?}",
            turning.waypoints
        );
        let trench = Shape::Rectangle {
            min: Point2d::new(4.05, 1.3),
            max: Point2d::new(5.26, 1.6),
        };
        for w in turning.waypoints.windows(2) {
            let d = leg_clearance(w[0], w[1], &trench);
            assert!(
                d >= fp.circumradius_m() - 1e-6,
                "turning leg {w:?} passes {d:.4} m from trenchRight, inside the 0.622 m hull"
            );
        }
    }

    /// a corner node of one obstacle can stand inside another obstacle's
    /// clearance band (two elements 0.5 m apart, a 0.9 m robot). Every edge
    /// out of that node carries the robot into the second obstacle, so none
    /// may be admitted, and the route has to go around the pair.
    #[test]
    fn point_mode_refuses_edges_from_a_node_inside_another_obstacles_band() {
        let toml = r#"
[meta]
name = "Gap"
year = 2026
version = 1

[field]
lengthM = 12.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "A"
shape = "rectangle"
minM = [4.0, 4.0]
maxM = [5.0, 6.0]

[[obstacles]]
id = "B"
shape = "rectangle"
minM = [5.5, 0.0]
maxM = [6.5, 10.0]
"#;
        let pack = parse_game_pack(toml).unwrap();
        let r = 0.45;
        let path = point_mode_plan(&pack, Point2d::new(4.8, 8.0), Point2d::new(4.8, 2.0), r);
        let obstacles: Vec<&Obstacle> = pack.obstacles.iter().collect();
        let clearance = route_clearance(&path, &obstacles);
        assert!(
            clearance >= r - 1e-6,
            "route {path:?} passes {clearance:.3} m from an obstacle (the 0.5 m gap between A \
             and B does not fit a {r} m robot)"
        );
    }

    /// a differential drivetrain faces its direction of travel whatever the
    /// rotation spec says, so its footprint is swept along each edge: a 0.7 x
    /// 0.9 body (0.45 m half-width) driving north past a face 0.40 m east of
    /// the leg does not fit, although the same body held at heading 0 (0.35 m
    /// east) would.
    #[test]
    fn a_tank_leg_is_swept_along_its_travel_whatever_the_spec_says() {
        use crate::follower::FollowerKind;
        use crate::rotation::HeadingSpec;
        assert_eq!(
            SweepHeading::for_leg(FollowerKind::Differential, &HeadingSpec::hold(0.0)),
            SweepHeading::Travel
        );
        assert_eq!(
            SweepHeading::for_leg(FollowerKind::Trajectory, &HeadingSpec::hold(0.0)),
            SweepHeading::Hold(0.0)
        );
        // the whole way through the replanner: the planned route's center
        // stays the tank body's half-width off the face.
        let toml = r#"
[meta]
name = "Face"
year = 2026
version = 1

[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "face"
shape = "rectangle"
minM = [5.4, 3.0]
maxM = [6.4, 7.0]
"#;
        let pack = std::sync::Arc::new(parse_game_pack(toml).unwrap());
        let fp = rect_footprint(0.35, 0.45, crate::field::RobotExtension::none());
        let config = crate::replanner::ReplannerConfig {
            pack,
            alliance: Alliance::Blue,
            robot_radius_m: fp.circumradius_m(),
            obstacle_margin_m: 0.0,
            robot_footprint: Some(fp),
            constraints: crate::trajectory::TrajectoryConstraints {
                max_velocity_mps: 5.0,
                max_acceleration_mps2: 2.0,
                max_centripetal_mps2: 100.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            },
            gains: crate::follower::FollowerGains::defaults(),
            heading: HeadingSpec::hold(0.0),
            end_position: Point2d::new(5.0, 9.0),
            settings: crate::replanner::ReplanSettings::default(),
            avoid_zone_mask: 0,
            custom_obstacles: Vec::new(),
            keep_in: Vec::new(),
            cross_order: Vec::new(),
            terrain_cross_speed_mps: vec![],
            follower_kind: FollowerKind::Differential,
            track_m: 0.6,
            curve_mode: crate::spline::SegmentMode::Smooth,
            via_points: Vec::new(),
            via_speed_caps: Vec::new(),
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        };
        let traj = crate::replanner::Replanner::plan_route(&config, Point2d::new(5.0, 1.0))
            .expect("a route around the face exists");
        let face = Shape::Rectangle {
            min: Point2d::new(5.4, 3.0),
            max: Point2d::new(6.4, 7.0),
        };
        let mut closest = f64::INFINITY;
        for i in 0..=400 {
            let p = traj.sample(traj.duration_s() * (i as f64) / 400.0).position;
            closest = closest.min(point_shape_distance(p, &face));
        }
        assert!(
            closest >= 0.45 - 0.01,
            "tank route center passes {closest:.3} m from the face; the body needs 0.45 m"
        );
    }

    /// an outline vertex resting exactly on an obstacle face at the inflation
    /// radius is touching, not colliding: the corner-hug edge between the two
    /// nodes either side of a face (a circle outline whose radius is the
    /// inflation radius, a square held at 45 degrees whose diagonal is) has to be
    /// admitted, or a footprint sized exactly to its inflation finds no route
    /// past any pillar.
    #[test]
    fn an_outline_tangent_to_a_face_at_the_inflation_radius_is_admitted() {
        let toml = r#"
[meta]
name = "Pillar"
year = 2026
version = 1

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "pillar"
shape = "rectangle"
minM = [9.5, 9.0]
maxM = [10.5, 11.0]
"#;
        let pack = parse_game_pack(toml).unwrap();
        let (start, end) = (Point2d::new(2.0, 10.0), Point2d::new(18.0, 10.0));
        let plan = |fp: &RobotFootprint, inflation: f64, sweep: &SweepHeading| {
            crate::pathfinding::find_path_with_footprint(
                &pack,
                start,
                end,
                Alliance::Blue,
                inflation,
                0,
                0,
                &[],
                &[],
                Some(fp),
                sweep,
            )
        };
        let circle = RobotFootprint::new(
            (0..32)
                .map(|i| {
                    let a = std::f64::consts::TAU * (i as f64) / 32.0;
                    Point2d::new(0.4 * a.cos(), 0.4 * a.sin())
                })
                .collect(),
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        for sweep in [SweepHeading::Hold(0.0), SweepHeading::Travel] {
            assert!(
                plan(&circle, 0.4, &sweep).is_some(),
                "{sweep:?}: a 0.4 m circle outline at 0.4 m inflation must route past the pillar"
            );
        }
        let square = rect_footprint(0.4, 0.4, crate::field::RobotExtension::none());
        assert!(
            plan(
                &square,
                square.circumradius_m(),
                &SweepHeading::Hold(std::f64::consts::FRAC_PI_4)
            )
            .is_some(),
            "a 0.8 m square held at 45 degrees at circumradius inflation must route past the pillar"
        );
    }

    /// the cache key treats headings modulo 2 pi: the boot bake at pi serves a
    /// leg authored at -pi, and a last-ulp difference is no difference.
    #[test]
    fn sweep_headings_are_equal_modulo_two_pi() {
        use std::f64::consts::{PI, TAU};
        assert_eq!(SweepHeading::Hold(PI), SweepHeading::Hold(-PI));
        assert_eq!(
            SweepHeading::Hold(1.0),
            SweepHeading::Hold(1.0 + TAU + 1e-10)
        );
        assert_ne!(SweepHeading::Hold(1.0), SweepHeading::Hold(1.001));
        assert_ne!(SweepHeading::Hold(0.0), SweepHeading::Travel);
        assert_eq!(
            SweepHeading::Rotating {
                start_rad: -PI,
                targets_rad: vec![0.5, TAU],
            },
            SweepHeading::Rotating {
                start_rad: PI,
                targets_rad: vec![0.5 - TAU, 0.0],
            }
        );
        assert_ne!(
            SweepHeading::Rotating {
                start_rad: 0.0,
                targets_rad: vec![0.5],
            },
            SweepHeading::Rotating {
                start_rad: 0.0,
                targets_rad: vec![0.5, 1.0],
            }
        );
    }

    // planning outlines

    /// a convex ring of `n` vertices: the shape a CAD export of a curved field
    /// element takes, and the case the vertex cap covers.
    fn convex_ring(n: usize) -> Vec<Point2d> {
        (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / (n as f64);
                Point2d::new(8.0 + 1.5 * a.cos(), 4.0 + 1.5 * a.sin())
            })
            .collect()
    }

    fn ring_obstacle(n: usize) -> Obstacle {
        Obstacle {
            id: "ring".into(),
            shape: Shape::Polygon {
                vertices: convex_ring(n),
            },
            alliance: Alliance::Neutral,
            note: None,
        }
    }

    /// total candidate-edge intersection tests a build of this obstacle set
    /// would run: every node pair against every obstacle edge. This is the term
    /// that takes a dense outline into seconds per plan, and the pin below bounds
    /// it. It is a count rather than an elapsed time, so the bound holds
    /// independently of the machine the suite runs on.
    fn intersection_tests(obstacles: &[&Obstacle], radius_m: f64) -> u64 {
        let coarse = planning_obstacles(obstacles, radius_m);
        let planned: Vec<&Obstacle> = match &coarse {
            Some(o) => o.iter().collect(),
            None => obstacles.to_vec(),
        };
        let edges: u64 = planned
            .iter()
            .map(|o| match &o.shape {
                Shape::Rectangle { .. } => 4,
                Shape::Polygon { vertices } => vertices.len() as u64,
                Shape::Circle { .. } => 12,
            })
            .sum();
        let graph = VisibilityGraph::build_from_obstacles(
            Point2d::new(2.0, 4.0),
            Point2d::new(14.0, 4.0),
            &planned,
            radius_m,
            &[],
        );
        let n = graph.len() as u64;
        n * (n - 1) / 2 * edges
    }

    #[test]
    fn dense_outlines_no_longer_cost_the_cube_of_their_vertex_count() {
        // planning against every authored vertex makes each one a node and tests
        // every candidate edge against every authored edge, putting this count at
        // 137_280 for 64 vertices, 8_487_168 for 256 and 2_051_841_600 for 1600 -
        // plans of 0.4 ms, 22 ms and 5.5 s. The stand-in outline is a function of
        // the bumper radius rather than of how finely the author traced the curve,
        // so the count is 17_952 at every size below: a 32-corner ring either way.
        //
        // the budget leaves room for the tolerance to be retuned. It bounds the
        // authored-vertex graph, which exceeds it even at 64 vertices, rather than
        // pinning an exact number.
        const BUDGET: u64 = 100_000;
        for n in [64usize, 256, 1024] {
            let ring = ring_obstacle(n);
            let tests = intersection_tests(&[&ring], 0.45);
            assert!(
                tests <= BUDGET,
                "{n}-vertex outline costs {tests} intersection tests, over the {BUDGET} budget"
            );
        }
    }

    #[test]
    fn a_coarse_outline_is_planned_against_exactly_as_authored() {
        // the conformance fixtures are byte-compared by four language suites, so
        // the simplifier must not reach anything they cover. The floor is 8
        // vertices and the largest outline in the bundled and regression packs is the
        // 6-vertex hub hexagon. This test pins the floor; the next one pins the
        // bundled and regression packs.
        for n in 3..SIMPLIFY_MIN_VERTICES {
            let shape = Shape::Polygon {
                vertices: convex_ring(n),
            };
            assert!(
                planning_outline(&shape, 0.45).is_none(),
                "a {n}-vertex outline must be planned against as authored"
            );
        }
        // and an outline whose detail is already coarser than the bumper
        // radius is left alone whatever its vertex count: a 12-gon 3 m across
        // has nothing to shed at a 2.8 cm tolerance.
        let dodecagon = Shape::Polygon {
            vertices: convex_ring(12),
        };
        assert!(planning_outline(&dodecagon, 0.45).is_none());
    }

    #[test]
    fn planning_outlines_are_untouched_for_bundled_and_regression_packs() {
        // Fixture parity, checked against the packs on disk: every polygon in
        // every pack, at every radius a real robot could carry.
        let dirs = [
            concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/fields"),
            concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../tests/fixtures/planning/fields"
            ),
        ];
        let entries = dirs.into_iter().flat_map(|dir| {
            std::fs::read_dir(dir).unwrap_or_else(|e| panic!("read field directory {dir}: {e}"))
        });
        let mut polygons = 0;
        let mut packs = 0;
        for entry in entries {
            let path = entry.expect("readable dir entry").path();
            if path.extension().and_then(|e| e.to_str()) != Some("toml") {
                continue;
            }
            let text = std::fs::read_to_string(&path).expect("readable pack");
            let pack = parse_game_pack(&text).unwrap_or_else(|e| panic!("{path:?}: {e}"));
            packs += 1;
            // zones are in the sweep too: a Composer `.avoid(Region)` turns one
            // into a planning obstacle, so a dense zone outline would reach the
            // simplifier the same way an obstacle would.
            let shapes = pack
                .obstacles
                .iter()
                .chain(pack.terrain.iter().map(|t| &t.obstacle))
                .chain(pack.avoid_zones.iter().map(|z| &z.obstacle))
                .map(|o| &o.shape)
                .chain(pack.zones.iter().map(|z| &z.shape));
            for shape in shapes {
                if !matches!(shape, Shape::Polygon { .. }) {
                    continue;
                }
                polygons += 1;
                for radius in [0.05, 0.30, 0.45, 0.60, 0.90] {
                    assert!(
                        planning_outline(shape, radius).is_none(),
                        "{path:?} has a polygon the simplifier would rewrite at radius {radius}; \
                         the conformance fixtures would move"
                    );
                }
            }
        }
        assert!(
            packs >= 5,
            "expected bundled and regression packs, found {packs}"
        );
        assert!(polygons >= 3, "expected pack polygons, found {polygons}");
    }

    #[test]
    fn a_simplified_outline_covers_the_one_it_replaces() {
        // a stand-in SMALLER than the authored outline would route the bumpers
        // through the shaved slivers: `segment_crosses_shape` and the
        // swept-footprint check both test against whatever shape planning hands
        // them. Sampling covers the interior as well as the boundary, since
        // "every vertex is inside" is a weaker claim than containment.
        for n in [64usize, 200, 256, 1024] {
            let original = convex_ring(n);
            let shape = Shape::Polygon {
                vertices: original.clone(),
            };
            let Some(Shape::Polygon { vertices: cover }) = planning_outline(&shape, 0.45) else {
                panic!("a {n}-vertex ring should simplify");
            };
            assert!(cover.len() < n);
            for i in 0..2000 {
                // a spiral fill of the authored disc: every one of these
                // points is inside the authored outline, so every one must be
                // inside the stand-in too.
                let t = i as f64 / 2000.0;
                let a = t * std::f64::consts::TAU * 37.0;
                let r = 1.5 * t.sqrt() * 0.999;
                let p = Point2d::new(8.0 + r * a.cos(), 4.0 + r * a.sin());
                assert!(
                    point_in_polygon(p, &cover),
                    "{n}-vertex ring: {p:?} is inside the authored outline but outside its \
                     stand-in"
                );
            }
        }
    }

    #[test]
    fn a_concave_outline_is_simplified_or_refused_but_never_shrunk() {
        // a traced star: alternating radii, every other corner reflex. The
        // simplifier may decline this shape, since the offset can fold a thin arm
        // over itself and declining costs only speed; an outline it does return
        // has to cover the authored one.
        let star: Vec<Point2d> = (0..240)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / 240.0;
                let r = 1.5 + 0.35 * (a * 6.0).sin();
                Point2d::new(8.0 + r * a.cos(), 4.0 + r * a.sin())
            })
            .collect();
        let shape = Shape::Polygon {
            vertices: star.clone(),
        };
        if let Some(Shape::Polygon { vertices: cover }) = planning_outline(&shape, 0.45) {
            assert!(crate::field::is_simple_polygon(&cover));
            for v in &star {
                assert!(point_in_polygon(*v, &cover), "{v:?} escaped the stand-in");
            }
        }
    }

    /// a traced L, 128 points starting partway along an edge, authored either
    /// way round. Its reflex corner's offset has to move out into the notch
    /// with the rest of the outline, or no stand-in ever covers the original
    /// and every traced point stays a node.
    #[test]
    fn a_dense_concave_outline_simplifies_to_a_cover() {
        let p = Point2d::new;
        let corners = [
            p(8.0, 2.0),
            p(10.0, 2.0),
            p(10.0, 3.0),
            p(7.0, 3.0),
            p(7.0, 6.0),
            p(6.0, 6.0),
            p(6.0, 2.0),
        ];
        let mut ell = Vec::new();
        for i in 0..corners.len() {
            let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
            let steps = (distance(a, b) / 0.125).round() as usize;
            for s in 0..steps {
                let t = s as f64 / steps as f64;
                ell.push(p(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t));
            }
        }
        assert_eq!(ell.len(), 128);
        let reversed: Vec<Point2d> = ell.iter().rev().copied().collect();
        for ring in [ell, reversed] {
            let obstacle = Obstacle {
                id: "ell".into(),
                shape: Shape::Polygon {
                    vertices: ring.clone(),
                },
                alliance: Alliance::Neutral,
                note: None,
            };
            let Some(Shape::Polygon { vertices: cover }) = planning_outline(&obstacle.shape, 0.45)
            else {
                panic!("the traced L should simplify");
            };
            assert!(cover.len() < 10, "{} corners", cover.len());
            assert!(outline_covers(&cover, &ring));
            assert!(intersection_tests(&[&obstacle], 0.45) <= 100_000);
        }
    }

    #[test]
    fn a_route_past_a_dense_outline_still_clears_the_authored_one() {
        // end to end: plan against the stand-in, then check the waypoints against
        // the authored outline. A route produced on the stand-in has to be legal
        // on the real geometry.
        let ring = ring_obstacle(256);
        let mut pack = parse_game_pack(
            "[meta]\nname = \"Ring\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.0\n\
             widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n",
        )
        .expect("bench pack parses");
        pack.obstacles.push(ring.clone());
        let path = crate::pathfinding::find_path(
            &pack,
            Point2d::new(2.0, 4.0),
            Point2d::new(14.0, 4.0),
            Alliance::Blue,
            0.45,
            0,
            0,
            &[],
            &[],
        )
        .expect("a route past the ring exists");
        for w in path.waypoints.windows(2) {
            assert!(
                !segment_crosses_shape(w[0], w[1], &ring.shape),
                "route leg {:?} -> {:?} cuts the authored outline",
                w[0],
                w[1]
            );
        }
    }
}

/// The turning certificate's hulls, depths, sweeps and shortcuts against
/// [`rotation_hull`], [`PoseDepth`], [`SweepCtx::new`] and
/// [`polygon_intersects_shape`].
#[cfg(test)]
mod turn_hull_tests {
    use super::*;

    struct Random(u64);

    impl Random {
        fn unit(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1_u64 << 53) as f64
        }

        fn within(&mut self, low: f64, high: f64) -> f64 {
            low + (high - low) * self.unit()
        }

        fn pick(&mut self, count: usize) -> usize {
            ((self.unit() * count as f64) as usize).min(count - 1)
        }

        fn point(&mut self, half: f64) -> Point2d {
            Point2d::new(self.within(-half, half), self.within(-half, half))
        }
    }

    /// An outline: a rectangle, a convex or notched polygon, a sliver, a
    /// point at the center, or vertices off the center.
    fn outline(random: &mut Random) -> Vec<Point2d> {
        let (hx, hy) = (random.within(0.1, 0.6), random.within(0.1, 0.6));
        match random.pick(6) {
            0 => vec![
                Point2d::new(-hx, -hy),
                Point2d::new(hx, -hy),
                Point2d::new(hx, hy),
                Point2d::new(-hx, hy),
            ],
            1 => (0..random.pick(5) + 3)
                .map(|k| {
                    let angle = k as f64 * 1.1 + random.within(0.0, 0.5);
                    Point2d::new(hx * angle.cos(), hy * angle.sin())
                })
                .collect(),
            2 => vec![
                Point2d::new(-hx, -hy),
                Point2d::new(hx, -hy),
                Point2d::new(hx, 0.0),
                Point2d::new(0.0, 0.0),
                Point2d::new(0.0, hy),
                Point2d::new(-hx, hy),
            ],
            3 => vec![Point2d::new(-hx, 0.0), Point2d::new(hx, 1e-12)],
            4 => vec![Point2d::new(0.0, 0.0); 3],
            _ => vec![
                Point2d::new(0.2 + hx, 0.1),
                Point2d::new(0.3 + hx, 0.4 + hy),
                Point2d::new(0.1, 0.2 + hy),
            ],
        }
    }

    /// A heading pair: equal, a tiny turn, a turn across the wrap at pi,
    /// one wider than a hull's sample step, or any.
    fn headings(random: &mut Random) -> (f64, f64) {
        let pi = std::f64::consts::PI;
        let from = random.within(-pi, pi);
        let to = match random.pick(5) {
            0 => from,
            1 => from + random.within(-1e-11, 1e-11),
            2 => {
                let edge = if from > 0.0 { pi } else { -pi };
                edge - (from - edge) * 0.01
            }
            3 => from + random.within(-3.0, 3.0),
            _ => random.within(-pi, pi),
        };
        (from, to)
    }

    fn shape(random: &mut Random) -> Shape {
        let at = random.point(1.0);
        let (w, h) = (random.within(0.0, 1.0), random.within(0.01, 1.0));
        match random.pick(4) {
            0 => Shape::Rectangle {
                min: at,
                max: Point2d::new(at.x_m + w, at.y_m + h),
            },
            1 => Shape::Polygon {
                vertices: (0..random.pick(5) + 3)
                    .map(|k| {
                        let angle = k as f64 * 0.9 + random.within(0.0, 0.4);
                        Point2d::new(at.x_m + w * angle.cos(), at.y_m + h * angle.sin())
                    })
                    .collect(),
            },
            2 => Shape::Polygon {
                vertices: vec![
                    at,
                    Point2d::new(at.x_m + w + 0.2, at.y_m),
                    Point2d::new(at.x_m + w + 0.2, at.y_m + h),
                    Point2d::new(at.x_m + 0.1, at.y_m + 0.3 * h),
                    Point2d::new(at.x_m, at.y_m + h),
                ],
            },
            _ => Shape::Circle {
                center: at,
                radius_m: w,
            },
        }
    }

    fn bits(points: &[Point2d]) -> Vec<u64> {
        points
            .iter()
            .flat_map(|p| [p.x_m.to_bits(), p.y_m.to_bits()])
            .collect()
    }

    /// Every hull [`TurnHulls::hull`] gives, kept, made again or with its
    /// sines and cosines read back, is the one [`rotation_hull`] makes.
    #[test]
    fn turn_hulls_are_rotation_hulls() {
        let mut random = Random(0x68756c6c);
        for _ in 0..300 {
            let outline = outline(&mut random);
            let mut hulls = TurnHulls::new(&outline);
            let pairs: Vec<(f64, f64)> = (0..40).map(|_| headings(&mut random)).collect();
            for _ in 0..80 {
                let (from, to) = pairs[random.pick(pairs.len())];
                assert_eq!(
                    bits(&hulls.hull(from, to).points),
                    bits(&rotation_hull(&outline, from, &[to])),
                    "{outline:?} {from} {to}"
                );
            }
        }
    }

    /// [`TurnDepth`], made over kept hulls and reused across obstacles,
    /// reads every depth and every excess as [`PoseDepth::turning`] does.
    #[test]
    fn turn_depths_are_pose_depths() {
        let mut random = Random(0x6465707468);
        let mut depth = TurnDepth::default();
        let (mut exceeded, mut held) = (0, 0);
        for _ in 0..300 {
            let outline = outline(&mut random);
            let mut hulls = TurnHulls::new(&outline);
            for _ in 0..20 {
                let shape = shape(&mut random);
                let pieces = ObstaclePieces::new(&shape);
                let (from, to) = headings(&mut random);
                depth.set(&mut hulls, (from, to), &pieces);
                let fresh = PoseDepth::turning(&outline, from, to, &shape);
                for _ in 0..10 {
                    let (a, b) = (random.point(1.5), random.point(1.5));
                    let depths = fresh.depths(a);
                    assert_eq!(
                        depth
                            .depths(a)
                            .iter()
                            .map(|d| d.to_bits())
                            .collect::<Vec<_>>(),
                        depths.iter().map(|d| d.to_bits()).collect::<Vec<_>>()
                    );
                    let floors: Vec<f64> =
                        depths.iter().map(|d| d * random.within(0.0, 1.2)).collect();
                    let exceeds = fresh.exceeds(a, b, &floors);
                    assert_eq!(depth.exceeds(a, b, &floors), exceeds);
                    if exceeds {
                        exceeded += 1;
                    } else {
                        held += 1;
                    }
                }
            }
        }
        assert!(
            exceeded > 1000 && held > 1000,
            "{exceeded} exceeded, {held} held"
        );
    }

    /// The sweep context [`TurnHulls::sweep`] makes holds the model
    /// [`SweepCtx::new`] makes for a rotating outline with one target.
    #[test]
    fn turn_sweeps_are_sweep_contexts() {
        let mut random = Random(0x7377656570);
        for _ in 0..300 {
            let outline = outline(&mut random);
            let Some(footprint) =
                RobotFootprint::new(outline.clone(), crate::field::RobotExtension::none())
            else {
                continue;
            };
            let eff = footprint.effective_vertices();
            let mut hulls = TurnHulls::new(&eff);
            let (from, to) = headings(&mut random);
            let radius = random.within(0.1, 1.0);
            let sweep = SweepHeading::Rotating {
                start_rad: from,
                targets_rad: vec![to],
            };
            let (mut made, mut kept) = (Vec::new(), Vec::new());
            TurnHulls::sweep(hulls.hull(from, to), radius).model_words(&mut made);
            SweepCtx::new(radius, Some(&footprint), &sweep, &[]).model_words(&mut kept);
            assert_eq!(made, kept);
        }
    }

    /// Whenever one side of each piece holds a chord to its floor
    /// ([`TurnHulls::sides_hold`]), the turning depth reads no excess along
    /// it; the sides hold some chords and not others.
    #[test]
    fn sides_that_hold_a_chord_leave_no_excess() {
        let mut random = Random(0x7369646573);
        let (mut holds, mut open) = (0, 0);
        for _ in 0..400 {
            let outline = outline(&mut random);
            let mut hulls = TurnHulls::new(&outline);
            for _ in 0..20 {
                let shape = shape(&mut random);
                let pieces = ObstaclePieces::new(&shape);
                let (from, to) = headings(&mut random);
                let fresh = PoseDepth::turning(&outline, from, to, &shape);
                let a = random.point(1.5);
                let b = Point2d::new(
                    a.x_m + random.within(-0.2, 0.2),
                    a.y_m + random.within(-0.2, 0.2),
                );
                let floors: Vec<f64> = fresh
                    .depths(a)
                    .iter()
                    .map(|d| d * random.within(0.8, 1.05))
                    .collect();
                if hulls.sides_hold((from, to), a, b, &pieces, &floors) {
                    holds += 1;
                    assert!(!fresh.exceeds(a, b, &floors), "{outline:?} {shape:?}");
                } else {
                    open += 1;
                }
            }
        }
        assert!(holds > 1000 && open > 1000, "{holds} held, {open} open");
    }

    /// Whenever an outline placed at both ends of a chord stands past one
    /// side of a rectangle ([`SweepCtx::placed_apart_from_rect`]), the hull
    /// of those placements meets none of it, down to placements a few
    /// micrometres off its side; some placements stand apart and some not.
    #[test]
    fn outlines_apart_from_a_rectangle_meet_none_of_it() {
        let mut random = Random(0x61706172);
        let (mut apart, mut near) = (0, 0);
        let mut hull = Vec::new();
        for _ in 0..3000 {
            let outline = outline(&mut random);
            let Some(footprint) =
                RobotFootprint::new(outline.clone(), crate::field::RobotExtension::none())
            else {
                continue;
            };
            let (from, to) = headings(&mut random);
            let sweep = SweepHeading::Rotating {
                start_rad: from,
                targets_rad: vec![to],
            };
            let ctx = SweepCtx::new(0.5, Some(&footprint), &sweep, &[]);
            let (min, max) = (random.point(1.0), random.point(1.0));
            let (min, max) = (
                Point2d::new(min.x_m.min(max.x_m), min.y_m.min(max.y_m)),
                Point2d::new(min.x_m.max(max.x_m), min.y_m.max(max.y_m)),
            );
            let rect = Shape::Rectangle { min, max };
            // a center the outline's reach stands off one side by up to a
            // few micrometres either way
            let reach = footprint.circumradius_m() * 1.02;
            let gap = random.within(-5e-6, 5e-6) * if random.pick(2) == 0 { 1.0 } else { 1e5 };
            let a = match random.pick(4) {
                0 => Point2d::new(max.x_m + reach + gap, random.within(min.y_m, max.y_m)),
                1 => Point2d::new(min.x_m - reach - gap, random.within(min.y_m, max.y_m)),
                2 => Point2d::new(random.within(min.x_m, max.x_m), max.y_m + reach + gap),
                _ => Point2d::new(random.within(min.x_m, max.x_m), min.y_m - reach - gap),
            };
            let b = Point2d::new(
                a.x_m + random.within(-0.3, 0.3),
                a.y_m + random.within(-0.3, 0.3),
            );
            ctx.placed_hull(&[a, b], &mut hull);
            if ctx.placed_apart_from_rect(&[a, b], min, max) {
                apart += 1;
                assert!(!polygon_intersects_shape(&hull, &rect), "{hull:?} {rect:?}");
            } else {
                near += 1;
            }
        }
        assert!(apart > 500 && near > 500, "{apart} apart, {near} near");
    }
}
