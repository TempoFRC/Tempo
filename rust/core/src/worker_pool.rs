//! Planning work off the control loop.
//!
//! A robot's auto runtime never plans on its control thread
//! ([`PlanningMode::Robot`](crate::auto_runtime::PlanningMode::Robot)): leg
//! plans, look-ahead plans, replans and plan-graph bakes run as jobs on
//! worker threads, started once per process and kept for its life. The
//! workers come in two classes, and no worker moves between them:
//!
//! - One urgent worker runs the jobs a thread is blocked on ([`Lane::Now`]):
//!   a leg's plan, the negotiation of a route's junctions, the first leg's
//!   plan a warm-up asks for, each look-ahead plan a replay runtime asks
//!   for, and a look-ahead plan a held leg comes to wait on or a replan the
//!   follower has missed for a couple of loops ([`Ticket::urgent`]). It runs under `SCHED_BATCH` at nice 0
//!   ([`run_beside_the_loop`]): threads at normal priority share a core with
//!   it fairly, and it never preempts one as it wakes. It has work only while
//!   a thread waits on it: as a leg starts or holds, as a replan is made, and
//!   while a disabled robot warms up.
//! - Background workers run what nothing waits on yet: look-ahead plans,
//!   replans and plan-graph bakes ([`Lane::Ahead`], [`Lane::Soon`],
//!   [`Lane::Background`]). Each drops
//!   below the loop as it starts ([`run_below_the_loop`]). One serves a
//!   machine with three cores or fewer, such as a roboRIO, and two a larger
//!   one, so the planning threads never outnumber the cores the loop leaves.
//!
//! A Linux thread may always lower its priority, but raising it needs
//! `CAP_SYS_NICE` or an `RLIMIT_NICE` that allows it, which the user robot
//! code runs as (the roboRIO's `lvuser`) lacks, and a thread at nice 19
//! beside a busy one at nice 0 gets about 1.5% of a core. So a background
//! job a thread comes to wait on moves to the urgent worker: one no
//! background worker has started is taken from its queue, and one running
//! is made again there, from the same inputs, when it has run for little of
//! its core or its worker is starved, and is otherwise left to finish
//! ([`restarts`]). Both runs read a shared plan cache as the first run to
//! ask read it ([`shared_answer`]), so they make one result to the bit. A
//! job is made again at most once, and only one run of a job lands its
//! result.
//!
//! The control thread only ever hands a job over (a channel send, which
//! never blocks) and waits for a job's result on a flag of the job's own,
//! with a timeout, never on a lock a worker holds ([`Ticket::wait`]). A job
//! whose [`Ticket`] was dropped before a worker reached it is skipped; one
//! already running sees the drop through [`Cancel`], or at a check deep in
//! planning ([`stop_if_cancelled`]), and stops early. A job that panics lands as a
//! [`Landed::Fault`] carrying the panic message. Console lines go to a chore
//! thread of their own ([`say`]), and plans and results the loop is done
//! with to a reclaimer thread ([`retire`]).
//!
//! wasm32 has no threads: [`submit`] refuses every job there, and callers
//! do the work in place.

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
#[cfg(not(target_arch = "wasm32"))]
use std::sync::mpsc;
use std::sync::Arc;
use std::time::Duration;

/// Which worker class takes a job.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Lane {
    /// work a thread waits for, which the urgent worker runs
    Now,
    /// a look-ahead plan for a leg the route has not reached: a background
    /// worker's until a thread waits on it ([`Ticket::urgent`])
    Ahead,
    /// a replan, which the follower drives on without until it lands: a
    /// background worker's until the follower has missed it for a couple of
    /// loops ([`Ticket::urgent`])
    Soon,
    /// a head start nothing waits on: plan-graph bakes
    Background,
    /// a plan made ahead in case it is wanted, such as a warm-up's plans of
    /// an auto's later legs. Background workers take spare jobs before
    /// bakes in bursts of at most eight while bakes wait. A spare run gives
    /// its worker back at a cancellation check
    /// ([`stop_if_cancelled`]) whenever a look-ahead plan or a replan waits in
    /// its class's queue, and is made again from its inputs once the queue
    /// has room, so it never holds a plan anything waits on behind it
    Spare,
}

/// A job's owner before any run has taken it.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const QUEUED: u64 = 0;
/// A job's owner while a test's gate holds it ([`hold_plans`]).
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const HELD: u64 = u64::MAX - 1;
/// A job's owner once a run has landed its result, or the job was skipped.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const FINISHED: u64 = u64::MAX;

/// The state a job's ticket and its runs share.
pub(crate) struct JobFlags {
    /// set once nothing wants the result
    cancelled: AtomicBool,
    /// whether a thread that comes to wait on the job moves it to the urgent
    /// worker: a background job's
    promotable: bool,
    /// set once the job is the urgent worker's: submitted [`Lane::Now`], or
    /// waited on since
    urgent: AtomicBool,
    /// which run may land the result: [`QUEUED`], [`HELD`], a run's id, or
    /// [`FINISHED`]
    owner: AtomicU64,
    /// the cancellation checks the job's runs have passed
    /// ([`stop_if_cancelled`])
    checks: AtomicU64,
    /// the job's number, unique in the process
    number: u64,
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
impl JobFlags {
    fn new(lane: Lane) -> Arc<Self> {
        Arc::new(JobFlags {
            cancelled: AtomicBool::new(false),
            promotable: lane != Lane::Now,
            urgent: AtomicBool::new(lane == Lane::Now),
            owner: AtomicU64::new(QUEUED),
            checks: AtomicU64::new(0),
            number: {
                static JOBS: AtomicU64 = AtomicU64::new(0);
                JOBS.fetch_add(1, Ordering::Relaxed)
            },
        })
    }
}

/// One run of a job: the job's flags, the run's id, the progress count of
/// the worker class it runs on ([`Ticket::progress`]), and the answers the
/// job's runs share, for a job that can be made again ([`shared_answer`]).
/// A run stops at its next check once the job is cancelled or another run
/// owns it.
#[derive(Clone)]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct Run {
    flags: Arc<JobFlags>,
    id: u64,
    progress: &'static AtomicU64,
    answers: Option<Arc<Answers>>,
    /// for a [`Lane::Spare`] run on a background worker, the count of the
    /// look-ahead plans and replans queued for its class, which it gives its
    /// worker to
    yields_to: Option<&'static AtomicUsize>,
}

/// The answers to the questions the runs of one job ask of state other
/// jobs change ([`shared_answer`]), for a job a background worker starts
/// and the urgent worker can make again. Each is kept with how many times
/// the run that asked it had asked the same question before.
#[derive(Default)]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) struct Answers(std::sync::Mutex<Vec<Answer>>);

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct Answer {
    question: Box<dyn std::any::Any + Send + Sync>,
    asked: usize,
    answer: Box<dyn std::any::Any + Send + Sync>,
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
impl Answer {
    /// whether this answers `question` with an `A`
    fn answers<Q: PartialEq + 'static, A: 'static>(&self, question: &Q) -> bool {
        self.answer.is::<A>()
            && self
                .question
                .downcast_ref::<Q>()
                .is_some_and(|asked| asked == question)
    }
}

/// The answer to `question` that every run of the calling job gets, for a
/// question whose answer depends on state other jobs change, such as which
/// entry of a shared plan cache a key finds. The first run of the job to
/// ask it for the n-th time gets `ask`'s answer, and every other run of the
/// job gets that answer when it asks it for the n-th time. A run makes the
/// same questions in the same order from the same answers, so a job made
/// again from its captured inputs gets the result its first run would
/// have, whatever other jobs did to that state in between. Off a worker,
/// and for a job only one run ever makes, this is `ask()`; `question` is
/// built only when the answer is shared.
pub(crate) fn shared_answer<Q, A>(question: impl FnOnce() -> Q, ask: impl FnOnce() -> A) -> A
where
    Q: PartialEq + Send + Sync + 'static,
    A: Clone + Send + Sync + 'static,
{
    #[cfg(not(target_arch = "wasm32"))]
    {
        let answers = CURRENT.with(|current| {
            current
                .borrow()
                .as_ref()
                .and_then(|run| run.answers.clone())
        });
        let Some(answers) = answers else {
            return ask();
        };
        let question = question();
        // the answer kept for this run's next asking of the question, if
        // any, and how many times this run has asked it
        let kept = |list: &[Answer]| {
            ASKED.with(|asked| {
                let asked = asked.borrow();
                let before = asked
                    .iter()
                    .filter(|&&i| list[i].answers::<Q, A>(&question))
                    .count();
                let found = list
                    .iter()
                    .position(|a| a.asked == before && a.answers::<Q, A>(&question));
                (before, found)
            })
        };
        let take = |list: &[Answer], i: usize| {
            ASKED.with(|asked| asked.borrow_mut().push(i));
            list[i]
                .answer
                .downcast_ref::<A>()
                .cloned()
                .expect("an answer of the asked type")
        };
        {
            let list = answers.0.lock().unwrap_or_else(|e| e.into_inner());
            if let (_, Some(i)) = kept(&list) {
                return take(&list, i);
            }
        }
        // asked with no lock held: another run of the job may answer the
        // same asking meanwhile, and its answer stands
        let answer = ask();
        let mut list = answers.0.lock().unwrap_or_else(|e| e.into_inner());
        match kept(&list) {
            (_, Some(i)) => take(&list, i),
            (before, None) => {
                list.push(Answer {
                    question: Box::new(question),
                    asked: before,
                    answer: Box::new(answer.clone()),
                });
                ASKED.with(|asked| asked.borrow_mut().push(list.len() - 1));
                answer
            }
        }
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = question;
        ask()
    }
}

/// `work` run with none of the calling job's shared answers
/// ([`shared_answer`]): each question it asks is answered from the state as
/// it stands. For work whose writes are the same whichever run makes them,
/// such as a bake ahead of a plan, which a run made again then finds done
/// rather than making again from its first run's answers. The job's other
/// questions, before and after, are shared as before.
pub(crate) fn unshared<T>(work: impl FnOnce() -> T) -> T {
    #[cfg(not(target_arch = "wasm32"))]
    {
        struct Restore(Option<Arc<Answers>>);
        impl Drop for Restore {
            fn drop(&mut self) {
                if let Some(answers) = self.0.take() {
                    CURRENT.with(|current| {
                        if let Some(run) = current.borrow_mut().as_mut() {
                            run.answers = Some(answers);
                        }
                    });
                }
            }
        }
        let _restore = Restore(CURRENT.with(|current| {
            current
                .borrow_mut()
                .as_mut()
                .and_then(|run| run.answers.take())
        }));
        work()
    }
    #[cfg(target_arch = "wasm32")]
    {
        work()
    }
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
impl Run {
    fn stopped(&self) -> bool {
        self.flags.cancelled.load(Ordering::Relaxed)
            || self.flags.owner.load(Ordering::Relaxed) != self.id
    }
}

/// A running job's view of whether its result is still wanted.
pub(crate) struct Cancel(#[cfg_attr(target_arch = "wasm32", allow(dead_code))] Option<Run>);

impl Cancel {
    /// Whether the job's [`Ticket`] was dropped, so nothing will read its
    /// result, or another run of the job took it over.
    pub(crate) fn is_cancelled(&self) -> bool {
        self.0.as_ref().is_some_and(Run::stopped)
    }

    /// A token that is never cancelled, for work done in place.
    pub(crate) fn never() -> Self {
        Cancel(None)
    }
}

/// What a finished job left.
#[derive(Debug)]
pub(crate) enum Landed<T> {
    Done(T),
    /// the job panicked, with the panic message, or ended without a result
    Fault(String),
}

/// Where a job's result lands: a flag the waiting thread reads without a
/// lock, and the result behind a lock only the landing run takes before the
/// flag is set. No thread waiting on a job ever waits for a lock a planning
/// worker holds, so a worker below the loop that is preempted mid-landing
/// never holds up the loop.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct Slot<T> {
    /// set once the result is in `value`, or the job ended without one
    ready: AtomicBool,
    value: std::sync::Mutex<Option<Result<T, String>>>,
    /// the threads that wait for the job, which the landing wakes: the one
    /// that asked for it, and any other that has waited on it since
    askers: std::sync::Mutex<Vec<std::thread::Thread>>,
    /// set once the ticket is gone, so nothing will read the result
    dropped: AtomicBool,
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
impl<T> Slot<T> {
    /// A slot for a job the calling thread asks for.
    fn new() -> Arc<Self> {
        Arc::new(Slot {
            ready: AtomicBool::new(false),
            value: std::sync::Mutex::new(None),
            askers: std::sync::Mutex::new(vec![std::thread::current()]),
            dropped: AtomicBool::new(false),
        })
    }

    /// wake every thread waiting for the job. Only a landing run and a
    /// thread about to wait take the list's lock, each for an instant.
    fn wake(&self) {
        let askers = self.askers.lock().unwrap_or_else(|e| e.into_inner());
        for asker in askers.iter() {
            asker.unpark();
        }
    }

    /// note the calling thread as one the landing wakes. A landing that
    /// holds the list is waking the threads already on it, and the result
    /// is in: this thread never waits for a worker's lock, and finds the
    /// result when its timed wait looks again.
    fn expect_wake(&self) {
        let me = std::thread::current();
        if let Ok(mut askers) = self.askers.try_lock() {
            if !askers.iter().any(|asker| asker.id() == me.id()) {
                askers.push(me);
            }
        }
    }

    /// Land `result`, or hand it back when the ticket is gone.
    fn deliver(&self, result: Result<T, String>) -> Result<(), Result<T, String>> {
        if self.dropped.load(Ordering::SeqCst) {
            return Err(result);
        }
        *self.value.lock().unwrap_or_else(|e| e.into_inner()) = Some(result);
        self.ready.store(true, Ordering::SeqCst);
        // a ticket dropped while the result landed finds the flag, or this
        // finds the ticket gone, and one of them takes the result: here,
        // it is freed on the worker
        if self.dropped.load(Ordering::SeqCst) {
            drop(self.value.lock().unwrap_or_else(|e| e.into_inner()).take());
        }
        self.wake();
        Ok(())
    }

    /// The job ended without a result: a waiter finds it ended.
    fn end(&self) {
        if !self.ready.load(Ordering::SeqCst) {
            self.ready.store(true, Ordering::SeqCst);
            self.wake();
        }
    }
}

/// A slot fed by hand, standing in for a worker ([`Ticket::by_hand`]): its
/// result lands once, and one dropped unsent lands as having ended.
#[cfg(test)]
pub(crate) struct Landing<T> {
    slot: Arc<Slot<T>>,
    sent: bool,
}

#[cfg(test)]
impl<T> Landing<T> {
    /// Land `result`, or hand it back when the ticket is gone.
    pub(crate) fn send(&mut self, result: Result<T, String>) -> Result<(), Result<T, String>> {
        self.slot.deliver(result)?;
        self.sent = true;
        Ok(())
    }
}

#[cfg(test)]
impl<T> Drop for Landing<T> {
    fn drop(&mut self) {
        if !self.sent {
            self.slot.end();
        }
    }
}

/// The handle to a job's result. Dropping it cancels the job, unless the
/// job was handed over to run to its end ([`submit_detached`]).
pub(crate) struct Ticket<T: Send + 'static> {
    slot: Arc<Slot<T>>,
    /// what the job's runs read of its ticket
    flags: Arc<JobFlags>,
    /// the job, while a queue or a worker has it, for a waiter to move it
    /// to the urgent worker ([`Self::urgent`]). The ticket never keeps the
    /// job's work alive, so the work and what it captured are freed on a
    /// worker.
    #[cfg(not(target_arch = "wasm32"))]
    job: std::sync::Weak<pool::Job>,
    /// the progress count of the urgent workers of the job's pool
    #[cfg(not(target_arch = "wasm32"))]
    urgent_progress: &'static AtomicU64,
    cancels: bool,
}

impl<T: Send + 'static> Drop for Ticket<T> {
    /// A ticket dropped cancels its job at once. A result that has landed
    /// and that nothing will read is freed on the reclaimer thread
    /// ([`retire`]), not here, where this may be the control thread.
    fn drop(&mut self) {
        self.slot.dropped.store(true, Ordering::SeqCst);
        if self.cancels {
            self.flags.cancelled.store(true, Ordering::Relaxed);
        }
        if self.slot.ready.load(Ordering::SeqCst) {
            // the job takes this lock only to free the result itself, when
            // it finds the ticket gone, so a held lock is a result the
            // worker frees
            if let Ok(mut value) = self.slot.value.try_lock() {
                if let Some(result) = value.take() {
                    retire(Box::new(result));
                }
            }
        }
    }
}

impl<T: Send + 'static> Ticket<T> {
    /// This ticket, dropping which leaves its job to run to its end, as a
    /// job handed over with nothing waiting on it does
    /// ([`submit_detached`]): for work that reports what it found itself.
    pub(crate) fn outlived_by_its_job(mut self) -> Self {
        self.cancels = false;
        self
    }

    /// Wait until the job has finished, without taking its result, for a
    /// test that advances only once a plan has landed.
    #[cfg(test)]
    pub(crate) fn wait_ready(&self) {
        while !self.slot.ready.load(Ordering::SeqCst) {
            std::thread::yield_now();
        }
    }

    /// whether the job has finished, without taking its result
    #[cfg(test)]
    pub(crate) fn is_ready(&self) -> bool {
        self.slot.ready.load(Ordering::SeqCst)
    }

    /// whether the job is the urgent worker's
    #[cfg(test)]
    pub(crate) fn is_urgent(&self) -> bool {
        self.flags.urgent.load(Ordering::Relaxed)
    }

    /// How much work the workers that can make this job have done
    /// ([`Progress`]).
    pub(crate) fn progress(&self) -> Progress {
        Progress {
            job: self.flags.number,
            own: self.flags.checks.load(Ordering::Relaxed),
            #[cfg(not(target_arch = "wasm32"))]
            urgent: self.urgent_progress.load(Ordering::Relaxed),
            #[cfg(target_arch = "wasm32")]
            urgent: 0,
        }
    }

    /// A thread waits on the job from here: a background job moves to the
    /// urgent worker. The calling thread only flags the job and hands it
    /// over (a channel send); the urgent worker takes it from the
    /// background queue, or makes it again, or leaves a background worker
    /// to finish it ([`restarts`]). The job is held before it is flagged: a
    /// background worker that takes a flagged job from its queue leaves it
    /// to the urgent worker and lets its reference go, which would
    /// otherwise free a job no worker has run. A job already freed has
    /// landed or ended, and its slot says which.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub(crate) fn urgent(&self) {
        if !self.flags.promotable || self.flags.urgent.load(Ordering::Acquire) {
            return;
        }
        #[cfg(not(target_arch = "wasm32"))]
        let job = self.job.upgrade();
        let flagged_here = !self.flags.urgent.swap(true, Ordering::AcqRel);
        #[cfg(test)]
        if flagged_here {
            if let Some(flagged) = FLAGGED.with(|flagged| flagged.borrow_mut().take()) {
                flagged();
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(job) = job.filter(|_| flagged_here) {
            pool::Pool::promote(job);
        }
        #[cfg(target_arch = "wasm32")]
        let _ = flagged_here;
    }

    fn landed(result: Result<T, String>) -> Landed<T> {
        match result {
            Ok(product) => Landed::Done(product),
            Err(reason) => Landed::Fault(reason),
        }
    }

    fn ended() -> Landed<T> {
        Landed::Fault("the planning worker ended without a result".into())
    }

    /// The result if the job has finished, without waiting. Once the flag
    /// is set no run takes the lock again, so this never waits on it.
    pub(crate) fn poll(&self) -> Option<Landed<T>> {
        if !self.slot.ready.load(Ordering::Acquire) {
            return None;
        }
        let result = self
            .slot
            .value
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .take();
        Some(result.map_or_else(Self::ended, Self::landed))
    }

    /// The result if the job finishes within `timeout`, never waiting on a
    /// lock. A thread at a real-time priority parks until the job's landing
    /// wakes it or the timeout passes, which its scheduler keeps to within
    /// microseconds; any other thread watches the flag until then, since a
    /// parked normal thread can wake milliseconds late behind the threads
    /// sharing its core. wasm32 has no worker to wait on and only looks.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub(crate) fn wait(&self, timeout: Duration) -> Option<Landed<T>> {
        #[cfg(target_arch = "wasm32")]
        {
            let _ = timeout;
            self.poll()
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let deadline = std::time::Instant::now() + timeout;
            let parks = real_time_thread();
            if parks {
                self.slot.expect_wake();
            }
            loop {
                if let Some(landed) = self.poll() {
                    return Some(landed);
                }
                let now = std::time::Instant::now();
                if now >= deadline {
                    return None;
                }
                if parks {
                    std::thread::park_timeout(deadline - now);
                } else {
                    std::hint::spin_loop();
                }
            }
        }
    }

    /// The result, waiting for as long as the job takes
    /// ([`PlanningMode::Replay`](crate::auto_runtime::PlanningMode::Replay)),
    /// which makes the job urgent ([`Self::urgent`]). The landing wakes the
    /// thread that asked for the job; another thread looks again every
    /// millisecond.
    pub(crate) fn wait_all(&self) -> Landed<T> {
        self.urgent();
        self.slot.expect_wake();
        loop {
            if let Some(landed) = self.poll() {
                return landed;
            }
            std::thread::park_timeout(Duration::from_millis(1));
        }
    }

    /// A ticket fed by hand, standing in for a worker. Its job reads as a
    /// background one, which a wait can make urgent.
    #[cfg(test)]
    pub(crate) fn by_hand() -> (Landing<T>, Self) {
        let slot = Slot::new();
        static NO_PROGRESS: AtomicU64 = AtomicU64::new(0);
        let ticket = Ticket {
            slot: Arc::clone(&slot),
            flags: JobFlags::new(Lane::Ahead),
            #[cfg(not(target_arch = "wasm32"))]
            job: std::sync::Weak::new(),
            #[cfg(not(target_arch = "wasm32"))]
            urgent_progress: &NO_PROGRESS,
            cancels: true,
        };
        (Landing { slot, sent: false }, ticket)
    }
}

/// How much work the workers that can make a job have done, as a thread
/// waiting on the job reads it ([`Ticket::progress`]): every cancellation
/// check ([`stop_if_cancelled`]) a job on the urgent workers of its pool has
/// passed and every job they have finished, and the checks the job's own
/// runs have passed, a background run's included. Work that stands still
/// while a thread waits on the job is a wedge: the urgent workers, which run
/// every job a thread waits on, are stuck, and no background run is making
/// the job. Work on other background jobs never counts, since none of it
/// brings the job nearer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Progress {
    job: u64,
    own: u64,
    urgent: u64,
}

impl Progress {
    /// Whether work that can make a job was done between `earlier` and
    /// this look. `earlier` may be a look at another job, as when a thread
    /// stops waiting on one job and waits on the next: then only the urgent
    /// workers' work counts, since the other job's runs bring this one no
    /// nearer.
    pub(crate) fn moved_since(&self, earlier: &Progress) -> bool {
        self.urgent != earlier.urgent || (self.job == earlier.job && self.own != earlier.own)
    }

    /// Work counted as `urgent` checks of the urgent workers alone, for a
    /// test that stands in for a job's progress.
    #[cfg(test)]
    pub(crate) fn urgent_only(urgent: u64) -> Self {
        Progress {
            job: 0,
            own: 0,
            urgent,
        }
    }
}

/// Whether the calling thread runs under a real-time scheduling policy
/// (`SCHED_FIFO` or `SCHED_RR`), as the kernel said within the last second:
/// robot code sets its loop's priority once, and asking costs a system call.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn real_time_thread() -> bool {
    #[cfg(target_os = "linux")]
    {
        extern "C" {
            fn sched_getscheduler(pid: std::os::raw::c_int) -> std::os::raw::c_int;
        }
        thread_local! {
            static SAID: std::cell::Cell<Option<(bool, std::time::Instant)>> =
                const { std::cell::Cell::new(None) };
        }
        SAID.with(|said| match said.get() {
            Some((real_time, at)) if at.elapsed() < Duration::from_secs(1) => real_time,
            _ => {
                // SCHED_FIFO 1, SCHED_RR 2
                let real_time = matches!(unsafe { sched_getscheduler(0) }, 1 | 2);
                said.set(Some((real_time, std::time::Instant::now())));
                real_time
            }
        })
    }
    #[cfg(not(target_os = "linux"))]
    {
        false
    }
}

#[cfg(not(target_arch = "wasm32"))]
thread_local! {
    /// on a worker, the run it is making
    static CURRENT: std::cell::RefCell<Option<Run>> = const { std::cell::RefCell::new(None) };
    /// on a worker, the shared answers its run has taken, by their place
    /// in the job's list ([`shared_answer`])
    static ASKED: std::cell::RefCell<Vec<usize>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// What a job unwinds with when [`stop_if_cancelled`] ends it.
struct CancelledJob;

/// What a [`Lane::Spare`] run unwinds with when [`stop_if_cancelled`] gives
/// its worker to a plan waiting in its class's queue; the job goes back in
/// the queue.
struct YieldedJob;

/// End the job the calling thread runs if it was cancelled or another run
/// of it took it over, by unwinding to the worker, which drops its result.
/// A [`Lane::Spare`] run on a background worker also unwinds here while a
/// look-ahead plan or a replan waits in its class's queue, and its worker
/// puts the job back in the queue. Planning calls it only where it holds no
/// shared memo, so a memo never keeps half a result. Each call counts as
/// progress of the job and of its worker class ([`Ticket::progress`]). A
/// no-op off a worker.
pub(crate) fn stop_if_cancelled() {
    #[cfg(not(target_arch = "wasm32"))]
    let (stop, yields) = CURRENT.with(|current| {
        let current = current.borrow();
        let Some(run) = current.as_ref() else {
            return (None, false);
        };
        run.progress.fetch_add(1, Ordering::Relaxed);
        run.flags.checks.fetch_add(1, Ordering::Relaxed);
        let yields = run
            .yields_to
            .is_some_and(|queued| queued.load(Ordering::Acquire) > 0);
        (Some(run.stopped()), yields)
    });
    #[cfg(target_arch = "wasm32")]
    let (stop, yields): (Option<bool>, bool) = (None, false);
    #[cfg(test)]
    {
        let reached = CHECKS.with(|checks| checks.get()) + 1;
        CHECKS.with(|checks| checks.set(reached));
        if CANCEL_AFTER
            .with(|after| after.get())
            .is_some_and(|after| reached > after)
        {
            std::panic::resume_unwind(Box::new(CancelledJob));
        }
    }
    if stop == Some(true) {
        std::panic::resume_unwind(Box::new(CancelledJob));
    }
    if yields {
        std::panic::resume_unwind(Box::new(YieldedJob));
    }
}

#[cfg(test)]
thread_local! {
    /// set on a test's thread, the checks ([`stop_if_cancelled`]) its work
    /// passes before it is cancelled at the next one
    static CANCEL_AFTER: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
    /// the checks this thread has reached
    static CHECKS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// `work` run on the calling thread as a job cancelled once it has passed
/// `passes` checks ([`stop_if_cancelled`]), never with none: its result
/// unless it was cancelled, and the checks it reached.
#[cfg(test)]
pub(crate) fn cancelled_after<T>(
    passes: Option<usize>,
    work: impl FnOnce() -> T,
) -> (Option<T>, usize) {
    CHECKS.with(|checks| checks.set(0));
    CANCEL_AFTER.with(|after| after.set(passes));
    let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(work));
    CANCEL_AFTER.with(|after| after.set(None));
    let reached = CHECKS.with(|checks| checks.get());
    match outcome {
        Ok(product) => (Some(product), reached),
        Err(payload) if payload.is::<CancelledJob>() => (None, reached),
        Err(payload) => std::panic::resume_unwind(payload),
    }
}

/// [`submit`] found no worker to run the job and could start none.
#[derive(Debug)]
pub(crate) struct Refused;

/// A background job's run that has used less CPU time than this when a
/// thread comes to wait on it is early: the urgent worker makes the job
/// again, repeating at most this much work.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const EARLY_CPU: Duration = Duration::from_millis(2);

/// The share of its core below which a background worker is starved: a
/// thread at nice 19 beside a busy one at nice 0 gets about 1.5%, and one
/// beside a loop that leaves its core idle between ticks most of it.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const STARVED_SHARE: f64 = 0.25;

/// How often an idle urgent worker looks at a job a thread waits on that a
/// background worker was left to finish, and the least wall time it reads a
/// share over.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const WATCH: Duration = Duration::from_millis(10);

/// Whether a background run of a job a thread has come to wait on is made
/// again on the urgent worker: one that has used `cpu` of its core in the
/// `wall` time since it started. An early run is, since little work is
/// repeated, and so is one whose worker is starved, which the urgent worker
/// overtakes; a run getting a fair share of its core is left to finish, and
/// the urgent worker watches it ([`WATCH`]) in case its worker is starved
/// later. A job is made again at most once, repeating at most the CPU time
/// its abandoned run used: `EARLY_CPU`, or under a quarter of the wall time
/// it ran.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
fn restarts(cpu: Duration, wall: Duration) -> bool {
    cpu < EARLY_CPU || starved(cpu, wall)
}

/// Whether a run given `cpu` of its core over `wall` was starved.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
fn starved(cpu: Duration, wall: Duration) -> bool {
    cpu.as_secs_f64() < STARVED_SHARE * wall.as_secs_f64()
}

#[cfg(not(target_arch = "wasm32"))]
mod pool {
    use super::{
        Cancel, JobFlags, Lane, Refused, Run, Slot, Ticket, FINISHED, HELD, QUEUED, WATCH,
    };

    /// How a run of a job ended ([`Task::run`]).
    pub(super) enum Ran {
        /// it landed the job's result
        Landed,
        /// it ended without landing: cancelled, or another run owns the job
        Lost,
        /// it gave its worker to a waiting plan ([`super::YieldedJob`])
        Yielded,
    }
    use std::collections::VecDeque;
    use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, AtomicUsize, Ordering};
    use std::sync::{mpsc, Arc, Mutex, OnceLock};
    use std::time::Duration;

    /// How often an idle worker looks for a job a submit could not wake it
    /// for.
    const IDLE_LOOK: Duration = Duration::from_millis(20);

    /// A job's work, which lands its result on the job's slot.
    pub(super) trait Task: Send + Sync {
        /// Make the result as `run`, and land it if `run` still owns the
        /// job.
        fn run(&self, run: &Run) -> Ran;
        /// Whether the work can be made again from its inputs.
        fn again(&self) -> bool;
        /// The job ended without a result.
        fn end(&self);
    }

    /// Work that runs once.
    struct Once<T, F> {
        work: Mutex<Option<F>>,
        slot: Arc<Slot<T>>,
    }

    /// Work that can be made again from the inputs it captured, so the
    /// urgent worker can take over a job a starved background worker runs.
    struct Again<T, F> {
        work: F,
        slot: Arc<Slot<T>>,
    }

    /// Land `outcome`, the result run `run` made, if the run still owns the
    /// job, so one run of a job lands. A result no run owns is dropped here,
    /// and a run that gave its worker up lands nothing.
    fn land<T>(slot: &Slot<T>, run: &Run, outcome: std::thread::Result<T>) -> Ran {
        if outcome
            .as_ref()
            .is_err_and(|payload| payload.is::<super::YieldedJob>())
        {
            return Ran::Yielded;
        }
        let result = outcome.map_err(|payload| panic_text(payload.as_ref()));
        if run
            .flags
            .owner
            .compare_exchange(run.id, FINISHED, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Ran::Lost;
        }
        // a dropped ticket leaves the result nowhere to go, and it is
        // dropped here, on the worker
        let _ = slot.deliver(result);
        Ran::Landed
    }

    impl<T, F> Task for Once<T, F>
    where
        T: Send + 'static,
        F: FnOnce(&Cancel) -> T + Send + 'static,
    {
        fn run(&self, run: &Run) -> Ran {
            let work = self.work.lock().unwrap_or_else(|e| e.into_inner()).take();
            let Some(work) = work else {
                return Ran::Lost;
            };
            let token = Cancel(Some(run.clone()));
            let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| work(&token)));
            land(&self.slot, run, outcome)
        }

        fn again(&self) -> bool {
            false
        }

        fn end(&self) {
            self.slot.end();
        }
    }

    impl<T, F> Task for Again<T, F>
    where
        T: Send + 'static,
        F: Fn(&Cancel) -> T + Send + Sync + 'static,
    {
        fn run(&self, run: &Run) -> Ran {
            let token = Cancel(Some(run.clone()));
            let outcome =
                std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| (self.work)(&token)));
            land(&self.slot, run, outcome)
        }

        fn again(&self) -> bool {
            true
        }

        fn end(&self) {
            self.slot.end();
        }
    }

    /// Where a background worker's run of a job started: its id, the
    /// worker's CPU-time clock, and the CPU and wall time at its start,
    /// which the urgent worker reads when a thread comes to wait on the job.
    #[derive(Default)]
    struct Started {
        run: AtomicU64,
        clock: AtomicI32,
        cpu_ns: AtomicU64,
        wall_ns: AtomicU64,
    }

    impl Started {
        /// Note run `run` starting on the calling thread, whose CPU clock is
        /// `clock`, before it takes the job: whoever sees the run own the
        /// job sees this.
        fn note(&self, run: u64, clock: Option<i32>) {
            let clock = clock.unwrap_or(-1);
            self.clock.store(clock, Ordering::Relaxed);
            let cpu = cpu_time(clock).unwrap_or_default();
            self.cpu_ns.store(cpu.as_nanos() as u64, Ordering::Relaxed);
            self.wall_ns.store(wall_ns(), Ordering::Relaxed);
            self.run.store(run, Ordering::Release);
        }

        /// The CPU time the run has used and the wall time since it
        /// started. Where the platform reads no thread's CPU time, the run
        /// counts as having had its whole core.
        fn sample(&self) -> (Duration, Duration) {
            let wall = Duration::from_nanos(
                wall_ns().saturating_sub(self.wall_ns.load(Ordering::Relaxed)),
            );
            let cpu = cpu_time(self.clock.load(Ordering::Relaxed)).map_or(wall, |now| {
                now.saturating_sub(Duration::from_nanos(self.cpu_ns.load(Ordering::Relaxed)))
            });
            (cpu, wall)
        }
    }

    /// A job handed to the pool.
    pub(super) struct Job {
        flags: Arc<JobFlags>,
        lane: Lane,
        task: Box<dyn Task>,
        pool: &'static Pool,
        /// the count of the test gate that held the job ([`super::hold_plans`])
        gate: Option<Arc<AtomicUsize>>,
        /// set once the job is out of the pool's count
        finished: AtomicBool,
        started: Started,
        /// the answers its runs share, for a background job the urgent
        /// worker can make again ([`super::shared_answer`])
        answers: Option<Arc<super::Answers>>,
    }

    impl Job {
        /// Take the job out of the pool's count, and its gate's, once.
        fn finish(&self) {
            if !self.finished.swap(true, Ordering::AcqRel) {
                self.pool.outstanding.fetch_sub(1, Ordering::AcqRel);
                if let Some(gate) = &self.gate {
                    gate.fetch_sub(1, Ordering::AcqRel);
                }
            }
        }

        /// Let a job a gate held go to its worker class.
        pub(super) fn release(job: Arc<Job>) {
            let _ =
                job.flags
                    .owner
                    .compare_exchange(HELD, QUEUED, Ordering::AcqRel, Ordering::Acquire);
            let pool = job.pool;
            pool.dispatch(job);
        }

        /// Start the job's run `id` on this thread, unless another run took
        /// the job first. A background worker notes the run's start before
        /// it takes the job.
        fn claim(&self, id: u64, clock: Option<Option<i32>>) -> bool {
            if let Some(clock) = clock {
                self.started.note(id, clock);
            }
            self.flags
                .owner
                .compare_exchange(QUEUED, id, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
        }

        /// Take the job over from its background run `from` as run `to`,
        /// unless the run has landed or the job was cancelled.
        fn take_over(&self, from: u64, to: u64) -> bool {
            !self.flags.cancelled.load(Ordering::Relaxed)
                && self
                    .flags
                    .owner
                    .compare_exchange(from, to, Ordering::AcqRel, Ordering::Acquire)
                    .is_ok()
        }

        /// The id of the background run that owns the job, if one does and
        /// the job can be made again.
        fn background_run(&self) -> Option<u64> {
            let owner = self.flags.owner.load(Ordering::Acquire);
            (self.task.again()
                && !self.flags.cancelled.load(Ordering::Relaxed)
                && owner == self.started.run.load(Ordering::Acquire)
                && owner != QUEUED)
                .then_some(owner)
        }
    }

    impl Drop for Job {
        /// A job dropped with no run landed ends: a waiter sees it ended.
        fn drop(&mut self) {
            if self.flags.owner.load(Ordering::Acquire) != FINISHED {
                self.task.end();
            }
            self.finish();
        }
    }

    /// A job a thread waits on that a background worker was left to finish,
    /// with the run's CPU and wall time when the urgent worker last looked.
    struct Watched {
        job: Arc<Job>,
        run: u64,
        cpu: Duration,
        wall: Duration,
    }

    /// The jobs handed to a worker class and not yet taken, read only by
    /// its workers.
    struct Queue {
        incoming: mpsc::Receiver<Arc<Job>>,
        /// the urgent worker's jobs in order; a background worker's
        /// look-ahead plans and replans, then spare plans, then bakes
        lanes: [VecDeque<Arc<Job>>; 3],
        /// spare dequeues while a bake waits, reset by a bake dequeue or
        /// an empty bake queue; live plans leave the count unchanged
        spare_burst: usize,
        /// the urgent class's: waited-on jobs left to a background worker
        watched: Vec<Watched>,
    }

    /// The most spare jobs taken ahead of a waiting bake. Live plans keep
    /// priority over both, and every background worker shares the count.
    const SPARE_BURST_LIMIT: usize = 8;

    impl Queue {
        fn pop(&mut self) -> Option<Arc<Job>> {
            if self.lanes[2].is_empty() {
                self.spare_burst = 0;
            }
            if let Some(job) = self.lanes[0].pop_front() {
                return Some(job);
            }
            if self.spare_burst < SPARE_BURST_LIMIT {
                if let Some(job) = self.lanes[1].pop_front() {
                    if !self.lanes[2].is_empty() {
                        self.spare_burst += 1;
                    }
                    return Some(job);
                }
            }
            self.spare_burst = 0;
            self.lanes[2].pop_front()
        }
    }

    /// What a worker found to do.
    enum Found {
        /// run `.1` of the job
        Run(Arc<Job>, u64),
        /// nothing: look again within this long
        Idle(Duration),
    }

    /// A class's counts in one word: its live workers in the low 16 bits,
    /// the jobs they run now in the next 16, and above those the jobs handed
    /// to the class that no worker has taken from its queue. Each change is
    /// one atomic operation on the word, and a worker that takes a job moves
    /// it from queued to running in one, so a worker ending as surplus reads
    /// every count at one instant and ends only if none has moved since
    /// ([`Class::surplus`]).
    struct Counts(AtomicU64);

    const ONE_WORKER: u64 = 1;
    const ONE_RUNNING: u64 = 1 << 16;
    const ONE_QUEUED: u64 = 1 << 32;

    impl Counts {
        fn load(&self) -> u64 {
            self.0.load(Ordering::Acquire)
        }

        fn workers(word: u64) -> usize {
            (word & 0xffff) as usize
        }

        fn running(word: u64) -> usize {
            ((word >> 16) & 0xffff) as usize
        }

        fn queued(word: u64) -> usize {
            (word >> 32) as usize
        }

        fn add(&self, delta: u64) {
            self.0.fetch_add(delta, Ordering::AcqRel);
        }

        fn sub(&self, delta: u64) {
            self.0.fetch_sub(delta, Ordering::AcqRel);
        }

        /// A job taken from the queue to run: one fewer queued, one more
        /// running, in one step.
        fn take(&self) {
            self.add(ONE_RUNNING.wrapping_sub(ONE_QUEUED));
        }
    }

    /// A live worker: its thread, which a submit wakes, and the scheduling
    /// policy and nice value it runs at, read once it has left or taken its
    /// class's priority ([`super::scheduling`]).
    struct Worker {
        thread: std::thread::Thread,
        scheduling: Option<(i32, i32)>,
    }

    struct Class {
        urgent: bool,
        submit: mpsc::Sender<Arc<Job>>,
        queue: Mutex<Queue>,
        /// the live workers
        threads: Mutex<Vec<Worker>>,
        /// how many workers the class keeps
        size: usize,
        /// live worker threads, the jobs they run, and the jobs queued
        counts: Counts,
        /// the cancellation checks jobs on the class's workers have passed
        /// and the jobs they have finished ([`super::Ticket::progress`])
        progress: AtomicU64,
        /// a background class's look-ahead plans and replans handed to it
        /// and not yet taken from its queue, which a [`Lane::Spare`] run
        /// gives its worker to
        live_queued: AtomicUsize,
    }

    impl Class {
        fn new(urgent: bool, size: usize) -> Self {
            let (submit, incoming) = mpsc::channel();
            Class {
                urgent,
                submit,
                queue: Mutex::new(Queue {
                    incoming,
                    lanes: std::array::from_fn(|_| VecDeque::new()),
                    spare_burst: 0,
                    watched: Vec::new(),
                }),
                threads: Mutex::new(Vec::new()),
                size,
                counts: Counts(AtomicU64::new(0)),
                progress: AtomicU64::new(0),
                live_queued: AtomicUsize::new(0),
            }
        }

        /// The live worker threads.
        fn workers(&self) -> usize {
            Counts::workers(self.counts.load())
        }

        /// Hand `job` to the class's workers and wake them. No worker ever
        /// waits in a receive on the channel, so the send takes no lock a
        /// worker holds. Every worker runs under `SCHED_BATCH`, which never
        /// preempts its waker as it wakes (an unpark took at most 19 us on a
        /// SystemCore at normal priority, against 1.8 ms for a waking
        /// `SCHED_OTHER` worker). A worker that is starting or
        /// ending holds the thread list for a moment, and the job then waits
        /// for an idle worker's next look.
        fn hand(&self, job: Arc<Job>) {
            self.counts.add(ONE_QUEUED);
            if !self.urgent && matches!(job.lane, Lane::Ahead | Lane::Soon) {
                self.live_queued.fetch_add(1, Ordering::AcqRel);
            }
            // the receiver lives as long as the pool
            let _ = self.submit.send(job);
            if let Ok(threads) = self.threads.try_lock() {
                for worker in threads.iter() {
                    worker.thread.unpark();
                }
            }
        }

        /// Whether this idle worker is one more than the class needs: more
        /// of its workers wait for jobs than its size, as after a worker the
        /// hold watchdog gave up on returns, and no job waits in the class's
        /// queue, which one of them would leave to fewer workers. If so it is
        /// uncounted, and the caller ends. The counts it decides on are the
        /// ones it uncounts itself from: a worker that has taken a job since,
        /// or a job handed over since, moves them, and it looks again.
        fn surplus(&self) -> bool {
            while let Some(seen) = self.surplus_at() {
                if self.retire(seen) {
                    return true;
                }
            }
            false
        }

        /// The counts at which an idle worker is surplus ([`Self::surplus`]),
        /// as they are now; none while it is not.
        fn surplus_at(&self) -> Option<u64> {
            let word = self.counts.load();
            let idle = Counts::workers(word).saturating_sub(Counts::running(word));
            (idle > self.size && Counts::queued(word) == 0).then_some(word)
        }

        /// Uncount one worker as surplus at counts `seen`, unless any count
        /// has moved since.
        fn retire(&self, seen: u64) -> bool {
            self.counts
                .0
                .compare_exchange(seen, seen - ONE_WORKER, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
        }

        /// The next job for a worker of this class. A job taken leaves the
        /// queued count and joins the running one in one step
        /// ([`Counts::take`]), so no idle worker ever reads this one as idle
        /// with the job out of the queue.
        fn next(&self, pool: &Pool, clock: Option<i32>) -> Found {
            let mut queue = self.queue.lock().unwrap_or_else(|e| e.into_inner());
            while let Ok(job) = queue.incoming.try_recv() {
                let lane = match (self.urgent, job.lane) {
                    (false, Lane::Spare) => 1,
                    (false, Lane::Background) => 2,
                    _ => 0,
                };
                queue.lanes[lane].push_back(job);
            }
            while let Some(job) = queue.pop() {
                if !self.urgent && matches!(job.lane, Lane::Ahead | Lane::Soon) {
                    self.live_queued.fetch_sub(1, Ordering::AcqRel);
                }
                let id = next_run();
                if self.urgent {
                    if job.claim(id, None) {
                        return self.found(pool, job, id, true);
                    }
                    // a thread waits on a job a background worker is
                    // running: made again here, or left to finish there
                    if let Some(from) = job.background_run() {
                        let (cpu, wall) = job.started.sample();
                        if super::restarts(cpu, wall) {
                            if job.take_over(from, id) {
                                return self.found(pool, job, id, true);
                            }
                        } else {
                            queue.watched.push(Watched {
                                job,
                                run: from,
                                cpu,
                                wall,
                            });
                        }
                    }
                    // left to its background run, held by a gate, landed,
                    // or another urgent worker's
                    self.counts.sub(ONE_QUEUED);
                    continue;
                }
                // a job a thread waits on is the urgent worker's
                if !job.flags.urgent.load(Ordering::Acquire) && job.claim(id, Some(clock)) {
                    return self.found(pool, job, id, true);
                }
                self.counts.sub(ONE_QUEUED);
            }
            if !self.urgent {
                return Found::Idle(IDLE_LOOK);
            }
            // an idle urgent worker takes over a watched run whose worker
            // has been starved since it last looked
            let mut i = 0;
            while i < queue.watched.len() {
                let watched = &mut queue.watched[i];
                if watched.job.background_run() != Some(watched.run) {
                    queue.watched.swap_remove(i);
                    continue;
                }
                let (cpu, wall) = watched.job.started.sample();
                if wall.saturating_sub(watched.wall) >= WATCH {
                    if super::starved(
                        cpu.saturating_sub(watched.cpu),
                        wall.saturating_sub(watched.wall),
                    ) {
                        let watched = queue.watched.swap_remove(i);
                        let id = next_run();
                        if watched.job.take_over(watched.run, id) {
                            return self.found(pool, watched.job, id, false);
                        }
                        continue;
                    }
                    watched.cpu = cpu;
                    watched.wall = wall;
                }
                i += 1;
            }
            Found::Idle(if queue.watched.is_empty() {
                IDLE_LOOK
            } else {
                WATCH
            })
        }

        /// Run `id` of `job` for this worker, counted as running; a job
        /// `queued` leaves the queued count in the same step.
        fn found(&self, pool: &Pool, job: Arc<Job>, id: u64, queued: bool) -> Found {
            if queued {
                self.counts.take();
            } else {
                self.counts.add(ONE_RUNNING);
            }
            let running = pool.running.fetch_add(1, Ordering::AcqRel) + 1;
            pool.most_running.fetch_max(running, Ordering::AcqRel);
            Found::Run(job, id)
        }
    }

    /// The id of a new run, never [`QUEUED`], [`HELD`] or [`FINISHED`].
    fn next_run() -> u64 {
        static RUNS: AtomicU64 = AtomicU64::new(1);
        RUNS.fetch_add(1, Ordering::Relaxed)
    }

    pub(super) struct Pool {
        urgent: Class,
        background: Class,
        /// the line said when an urgent worker started above nice 0
        /// ([`Self::say_lowered`]), once
        lowered: OnceLock<String>,
        /// jobs handed over and not yet finished or skipped
        pub(super) outstanding: AtomicUsize,
        /// jobs a worker is running now, and the most at once
        pub(super) running: AtomicUsize,
        pub(super) most_running: AtomicUsize,
    }

    impl Pool {
        pub(super) fn new(urgent: usize, background: usize) -> Self {
            Pool {
                urgent: Class::new(true, urgent),
                background: Class::new(false, background),
                lowered: OnceLock::new(),
                outstanding: AtomicUsize::new(0),
                running: AtomicUsize::new(0),
                most_running: AtomicUsize::new(0),
            }
        }

        fn class(&self, urgent: bool) -> &Class {
            if urgent {
                &self.urgent
            } else {
                &self.background
            }
        }

        /// Start workers until each class has its size, or the OS refuses a
        /// thread. Returns the live worker count.
        pub(super) fn start(&'static self) -> usize {
            self.start_up_to(true, self.urgent.size) + self.start_up_to(false, self.background.size)
        }

        /// The live urgent worker threads.
        #[cfg(test)]
        pub(super) fn urgent_workers(&self) -> usize {
            self.urgent.workers()
        }

        /// Count `n` workers of a class that never start, so a submit
        /// starts none and the calling thread stands in for them
        /// ([`Self::look_as`]).
        #[cfg(test)]
        pub(super) fn pretend_workers(&self, urgent: bool, n: usize) {
            self.class(urgent).counts.add(n as u64 * ONE_WORKER);
        }

        /// A worker's look at its class's queue, made on the calling
        /// thread: the job and run it would start, if any, counted as
        /// running. The job is not run.
        #[cfg(test)]
        pub(super) fn look_as(&'static self, urgent: bool) -> Option<(Arc<Job>, u64)> {
            match self.class(urgent).next(self, cpu_clock()) {
                Found::Run(job, id) => Some((job, id)),
                Found::Idle(_) => None,
            }
        }

        /// Take and run one job on the calling thread, standing in for a
        /// worker counted by [`Self::pretend_workers`].
        #[cfg(test)]
        pub(super) fn run_as(&'static self, urgent: bool) {
            let (job, id) = self.look_as(urgent).expect("a job is queued");
            self.execute(self.class(urgent), job, id);
        }

        /// The counts at which an idle worker of a class is surplus, as
        /// they are now ([`Class::surplus`]).
        #[cfg(test)]
        pub(super) fn surplus_at(&self, urgent: bool) -> Option<u64> {
            self.class(urgent).surplus_at()
        }

        /// Uncount a worker of a class as surplus at counts `seen`, unless
        /// any count has moved since ([`Class::surplus`]).
        #[cfg(test)]
        pub(super) fn retire(&self, urgent: bool, seen: u64) -> bool {
            self.class(urgent).retire(seen)
        }

        /// The live worker threads.
        pub(super) fn workers(&self) -> usize {
            self.urgent.workers() + self.background.workers()
        }

        /// Start urgent workers until `size` are live; see
        /// [`Self::start_up_to`].
        pub(super) fn start_urgent_up_to(&'static self, size: usize) -> usize {
            self.start_up_to(true, size)
        }

        /// Start workers of a class until `size` are live, or the OS refuses
        /// a thread. Each worker is counted before it is started, so callers
        /// racing here never start more than `size` between them. Returns
        /// the class's live worker count.
        fn start_up_to(&'static self, urgent: bool, size: usize) -> usize {
            let class = self.class(urgent);
            loop {
                let word = class.counts.load();
                let live = Counts::workers(word);
                if live >= size {
                    return live;
                }
                if class
                    .counts
                    .0
                    .compare_exchange(word, word + ONE_WORKER, Ordering::AcqRel, Ordering::Acquire)
                    .is_err()
                {
                    continue;
                }
                let spawned = std::thread::Builder::new()
                    .name(
                        if urgent {
                            "tempo-urgent"
                        } else {
                            "tempo-planner"
                        }
                        .into(),
                    )
                    .spawn(move || self.work(urgent));
                if spawned.is_err() {
                    class.counts.sub(ONE_WORKER);
                    return class.workers();
                }
            }
        }

        /// Run `job` as run `id` on this thread, which the caller has
        /// counted as running.
        fn execute(&self, class: &'static Class, job: Arc<Job>, id: u64) {
            let run = Run {
                flags: Arc::clone(&job.flags),
                id,
                progress: &class.progress,
                answers: job.answers.clone(),
                yields_to: (!class.urgent && job.lane == Lane::Spare && job.task.again())
                    .then_some(&class.live_queued),
            };
            if job.flags.cancelled.load(Ordering::Relaxed) {
                // skipped: nothing will read its result
                if job
                    .flags
                    .owner
                    .compare_exchange(id, FINISHED, Ordering::AcqRel, Ordering::Acquire)
                    .is_ok()
                {
                    job.finish();
                }
            } else {
                let outer =
                    super::CURRENT.with(|current| current.borrow_mut().replace(run.clone()));
                let asked = super::ASKED.with(|asked| std::mem::take(&mut *asked.borrow_mut()));
                let ran = job.task.run(&run);
                super::ASKED.with(|now| *now.borrow_mut() = asked);
                super::CURRENT.with(|current| *current.borrow_mut() = outer);
                match ran {
                    Ran::Landed => job.finish(),
                    Ran::Lost => {}
                    // back in the queue behind the plan it gave way to, to
                    // be made again from its inputs, its answers kept
                    Ran::Yielded => {
                        if job
                            .flags
                            .owner
                            .compare_exchange(id, QUEUED, Ordering::AcqRel, Ordering::Acquire)
                            .is_ok()
                        {
                            class.hand(Arc::clone(&job));
                        }
                    }
                }
            }
            drop(job);
            class.progress.fetch_add(1, Ordering::Relaxed);
            class.counts.sub(ONE_RUNNING);
            self.running.fetch_sub(1, Ordering::AcqRel);
        }

        fn work(&'static self, urgent: bool) {
            let class = self.class(urgent);
            if urgent {
                super::run_beside_the_loop();
            } else {
                super::run_below_the_loop();
            }
            let scheduling = super::scheduling();
            if let Some((_, nice)) = scheduling.filter(|&(_, nice)| urgent && nice > 0) {
                self.say_lowered(nice);
            }
            let clock = cpu_clock();
            let me = std::thread::current();
            class
                .threads
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .push(Worker {
                    thread: me.clone(),
                    scheduling,
                });
            let leave = || {
                class
                    .threads
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .retain(|worker| worker.thread.id() != me.id());
            };
            loop {
                match class.next(self, clock) {
                    Found::Run(job, id) => {
                        self.execute(class, job, id);
                        if class.surplus() {
                            leave();
                            return;
                        }
                    }
                    Found::Idle(look) => {
                        if class.surplus() {
                            leave();
                            return;
                        }
                        std::thread::park_timeout(look);
                    }
                }
            }
        }

        /// Say once that an urgent worker runs at `nice`, above 0: it took
        /// the nice of the thread that started the pool, which a worker
        /// cannot lower without a privilege robot code lacks. The line goes
        /// through the chore thread ([`super::say`]), so the worker never
        /// waits on the console.
        fn say_lowered(&self, nice: i32) {
            let line = format!(
                "[Tempo] the urgent planning worker runs at nice {nice}, not 0: the planning \
                 pool was started from a thread lowered to nice {nice}, and a worker cannot \
                 raise its priority without a privilege, so the plans a leg waits for get \
                 less of a core under load. Initialize Tempo on the robot program's main \
                 thread, before any thread lowers its priority."
            );
            if self.lowered.set(line.clone()).is_ok() {
                super::say(line);
            }
        }

        /// The line said when an urgent worker started above nice 0, if
        /// one did ([`Self::say_lowered`]).
        #[cfg(test)]
        pub(super) fn lowered(&self) -> Option<&str> {
            self.lowered.get().map(String::as_str)
        }

        /// The highest nice value among the live urgent workers, as each
        /// read it as it started; none while none runs, or where the
        /// platform reads no nice value.
        pub(super) fn urgent_nice(&self) -> Option<i32> {
            let threads = self
                .urgent
                .threads
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            threads
                .iter()
                .filter_map(|worker| worker.scheduling.map(|(_, nice)| nice))
                .max()
        }

        /// Hand `job` to the class it belongs to now: the urgent worker's
        /// once a thread waits on it, else its lane's.
        fn dispatch(&self, job: Arc<Job>) {
            let urgent = job.flags.urgent.load(Ordering::Acquire);
            self.class(urgent).hand(job);
        }

        /// A thread has come to wait on background `job`: the urgent worker
        /// takes it ([`Class::next`]).
        pub(super) fn promote(job: Arc<Job>) {
            let pool = job.pool;
            pool.urgent.hand(job);
        }

        /// Hand `task`, built around the job's slot, to the class `lane`
        /// names; one a closed test gate holds waits in the gate.
        fn submit_task<T: Send + 'static>(
            &'static self,
            lane: Lane,
            task: impl FnOnce(Arc<Slot<T>>) -> Box<dyn Task>,
        ) -> Result<Ticket<T>, Refused> {
            let class = self.class(lane == Lane::Now);
            if class.workers() == 0 {
                self.start();
                if class.workers() == 0 {
                    return Err(Refused);
                }
            }
            let slot = Slot::new();
            let flags = JobFlags::new(lane);
            let gate = super::gated();
            if gate.is_some() {
                flags.owner.store(HELD, Ordering::Release);
            }
            let task = task(Arc::clone(&slot));
            let answers = (flags.promotable && task.again()).then(Default::default);
            let job = Arc::new(Job {
                flags: Arc::clone(&flags),
                lane,
                task,
                pool: self,
                gate,
                finished: AtomicBool::new(false),
                started: Started::default(),
                answers,
            });
            self.outstanding.fetch_add(1, Ordering::AcqRel);
            let ticket = Ticket {
                slot,
                flags,
                job: Arc::downgrade(&job),
                urgent_progress: &self.urgent.progress,
                cancels: true,
            };
            if job.gate.is_some() {
                super::hold(job);
            } else {
                self.dispatch(job);
            }
            Ok(ticket)
        }

        pub(super) fn submit<T: Send + 'static>(
            &'static self,
            lane: Lane,
            work: impl FnOnce(&Cancel) -> T + Send + 'static,
        ) -> Result<Ticket<T>, Refused> {
            self.submit_task(lane, |slot| {
                Box::new(Once {
                    work: Mutex::new(Some(work)),
                    slot,
                })
            })
        }

        pub(super) fn submit_again<T: Send + 'static>(
            &'static self,
            lane: Lane,
            work: impl Fn(&Cancel) -> T + Send + Sync + 'static,
        ) -> Result<Ticket<T>, Refused> {
            self.submit_task(lane, |slot| Box::new(Again { work, slot }))
        }
    }

    fn panic_text(payload: &(dyn std::any::Any + Send)) -> String {
        if payload.is::<super::CancelledJob>() {
            "the job was cancelled".to_string()
        } else if let Some(text) = payload.downcast_ref::<&str>() {
            (*text).to_string()
        } else if let Some(text) = payload.downcast_ref::<String>() {
            text.clone()
        } else {
            "a non-string panic payload".to_string()
        }
    }

    /// The background workers a machine gets: one on three cores or fewer,
    /// two on more, so with the urgent worker the planning threads never
    /// outnumber the cores a loop leaves past two.
    pub(super) fn background_size() -> usize {
        match std::thread::available_parallelism() {
            Ok(cores) if cores.get() > 3 => 2,
            _ => 1,
        }
    }

    pub(super) fn global() -> &'static Pool {
        static POOL: OnceLock<Pool> = OnceLock::new();
        POOL.get_or_init(|| Pool::new(1, background_size()))
    }

    /// Nanoseconds since the pool first read the clock.
    fn wall_ns() -> u64 {
        static EPOCH: OnceLock<std::time::Instant> = OnceLock::new();
        EPOCH
            .get_or_init(std::time::Instant::now)
            .elapsed()
            .as_nanos() as u64
    }

    /// The calling thread's CPU-time clock, which any thread of the process
    /// can read ([`cpu_time`]).
    #[cfg(target_os = "linux")]
    pub(super) fn cpu_clock() -> Option<i32> {
        use std::os::raw::{c_int, c_ulong};
        extern "C" {
            fn pthread_self() -> c_ulong;
            fn pthread_getcpuclockid(thread: c_ulong, clock: *mut c_int) -> c_int;
        }
        let mut clock: c_int = 0;
        // SAFETY: a libc query of the calling thread into a local.
        (unsafe { pthread_getcpuclockid(pthread_self(), &mut clock) } == 0).then_some(clock)
    }

    /// The CPU time `clock` reads, or none for no clock or one whose thread
    /// has ended.
    #[cfg(target_os = "linux")]
    pub(super) fn cpu_time(clock: i32) -> Option<Duration> {
        use std::os::raw::{c_int, c_long};
        #[repr(C)]
        struct Timespec {
            tv_sec: c_long,
            tv_nsec: c_long,
        }
        extern "C" {
            fn clock_gettime(clock: c_int, time: *mut Timespec) -> c_int;
        }
        if clock == -1 {
            return None;
        }
        let mut time = Timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: a libc read of a clock into a local; a clock whose thread
        // has ended reads as an error.
        if unsafe { clock_gettime(clock, &mut time) } != 0 {
            return None;
        }
        Some(Duration::new(time.tv_sec as u64, time.tv_nsec as u32))
    }

    #[cfg(not(target_os = "linux"))]
    fn cpu_clock() -> Option<i32> {
        None
    }

    #[cfg(not(target_os = "linux"))]
    fn cpu_time(_clock: i32) -> Option<Duration> {
        None
    }
}

/// A test suite's hold on the planning jobs its own thread submits, for a
/// suite that must land a plan at a tick of its choosing ([`hold_plans`]).
/// Packaged runtime code never closes one: only the test export
/// `tempo_test_plan_gate_v1` and the crate's tests do. A held job waits in
/// the gate, not on a worker, so a gate never takes a worker from another
/// thread's jobs; a gate removed, or whose thread ends, lets its jobs go to
/// the pool.
struct PlanGate {
    closed: bool,
    #[cfg(not(target_arch = "wasm32"))]
    held: Vec<Arc<pool::Job>>,
    /// jobs submitted while the gate was closed whose results have not
    /// landed
    count: Arc<AtomicUsize>,
}

impl Drop for PlanGate {
    fn drop(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        for job in self.held.drain(..) {
            pool::Job::release(job);
        }
    }
}

thread_local! {
    static PLAN_GATE: std::cell::RefCell<Option<PlanGate>> =
        const { std::cell::RefCell::new(None) };
}

/// The count of this thread's gate, with a job added to it, if the gate is
/// closed: the job submitted now waits in it ([`hold`]).
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
fn gated() -> Option<Arc<AtomicUsize>> {
    PLAN_GATE
        .try_with(|gate| {
            let gate = gate.borrow();
            let gate = gate.as_ref().filter(|gate| gate.closed)?;
            gate.count.fetch_add(1, Ordering::AcqRel);
            Some(Arc::clone(&gate.count))
        })
        .ok()
        .flatten()
}

/// Keep `job` in this thread's gate until it is released.
#[cfg(not(target_arch = "wasm32"))]
fn hold(job: Arc<pool::Job>) {
    let job = PLAN_GATE.with(|gate| match gate.borrow_mut().as_mut() {
        Some(gate) => {
            gate.held.push(job);
            None
        }
        None => Some(job),
    });
    if let Some(job) = job {
        pool::Job::release(job);
    }
}

/// Close a gate on this thread's planning jobs: every job it submits from
/// here waits in the gate, holding no worker, until [`release_plans`]. Other
/// threads' jobs are never held.
pub(crate) fn hold_plans() {
    PLAN_GATE.with(|gate| {
        let mut gate = gate.borrow_mut();
        match gate.as_mut() {
            Some(gate) => gate.closed = true,
            None => {
                *gate = Some(PlanGate {
                    closed: true,
                    #[cfg(not(target_arch = "wasm32"))]
                    held: Vec::new(),
                    count: Arc::new(AtomicUsize::new(0)),
                })
            }
        }
    });
}

/// How many jobs this thread's gate has held whose results have not landed.
pub(crate) fn plans_held() -> usize {
    PLAN_GATE.with(|gate| {
        gate.borrow()
            .as_ref()
            .map_or(0, |gate| gate.count.load(Ordering::Acquire))
    })
}

/// Open this thread's gate, hand the jobs it held to the pool, and wait
/// until every one has landed its result, for at most `limit`. Returns how
/// many have not landed, which is 0 unless the limit passed. Jobs submitted
/// afterwards go to the pool at once.
pub(crate) fn release_plans(limit: Duration) -> usize {
    let opened = PLAN_GATE.with(|gate| {
        let mut gate = gate.borrow_mut();
        let gate = gate.as_mut()?;
        gate.closed = false;
        #[cfg(not(target_arch = "wasm32"))]
        let held = std::mem::take(&mut gate.held);
        #[cfg(target_arch = "wasm32")]
        let held = ();
        Some((held, Arc::clone(&gate.count)))
    });
    let Some((held, count)) = opened else {
        return 0;
    };
    #[cfg(not(target_arch = "wasm32"))]
    for job in held {
        pool::Job::release(job);
    }
    #[cfg(target_arch = "wasm32")]
    let () = held;
    let deadline = std::time::Instant::now() + limit;
    while count.load(Ordering::Acquire) > 0 && std::time::Instant::now() < deadline {
        std::thread::sleep(Duration::from_micros(100));
    }
    count.load(Ordering::Acquire)
}

/// Remove this thread's gate; the jobs it held go to the pool.
pub(crate) fn drop_plan_gate() {
    let gate = PLAN_GATE.with(|gate| gate.borrow_mut().take());
    drop(gate);
}

/// The pool the calling thread's jobs go to: the process's, or in a test
/// that stalls its worker on purpose, a pool of the test's own
/// ([`isolate`]).
#[cfg(not(target_arch = "wasm32"))]
fn pool_here() -> &'static pool::Pool {
    #[cfg(test)]
    if let Some(pool) = ISOLATED.with(|isolated| isolated.get()) {
        return pool;
    }
    pool::global()
}

#[cfg(all(test, not(target_arch = "wasm32")))]
thread_local! {
    static ISOLATED: std::cell::Cell<Option<&'static pool::Pool>> =
        const { std::cell::Cell::new(None) };
}

/// Send the calling thread's jobs to a pool of its own from here, for a test
/// whose jobs stall their worker on purpose, so the other tests running
/// beside it never wait behind the stall for the one urgent worker.
#[cfg(all(test, not(target_arch = "wasm32")))]
pub(crate) fn isolate() {
    ISOLATED.with(|isolated| {
        if isolated.get().is_none() {
            isolated.set(Some(Box::leak(Box::new(pool::Pool::new(1, 1)))));
        }
    });
}

/// Hand `work` to the pool. The class `lane` names runs it, and its result
/// lands on the returned [`Ticket`].
pub(crate) fn submit<T: Send + 'static>(
    lane: Lane,
    work: impl FnOnce(&Cancel) -> T + Send + 'static,
) -> Result<Ticket<T>, Refused> {
    #[cfg(test)]
    if REFUSE.with(|refuse| refuse.get()) {
        return Err(Refused);
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        pool_here().submit(lane, work)
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (lane, work);
        Err(Refused)
    }
}

/// [`submit`] for work that can be made again from the inputs it captured,
/// to the same result: a background job of this kind that a thread comes to
/// wait on while a starved background worker runs it is made again on the
/// urgent worker ([`restarts`]). Its runs share their answers from state
/// other jobs change, such as a shared plan cache ([`shared_answer`]), so
/// the inputs it captured are all it reads.
pub(crate) fn submit_again<T: Send + 'static>(
    lane: Lane,
    work: impl Fn(&Cancel) -> T + Send + Sync + 'static,
) -> Result<Ticket<T>, Refused> {
    #[cfg(test)]
    if REFUSE.with(|refuse| refuse.get()) {
        return Err(Refused);
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        pool_here().submit_again(lane, work)
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (lane, work);
        Err(Refused)
    }
}

/// Hand `work` to the pool to run to its end, with nothing waiting on it: a
/// plan-graph bake.
pub(crate) fn submit_detached(
    lane: Lane,
    work: impl FnOnce() + Send + 'static,
) -> Result<(), Refused> {
    let mut ticket = submit(lane, move |_: &Cancel| work())?;
    ticket.cancels = false;
    Ok(())
}

/// Start the pool's workers if they are not running, so the first plan a
/// leg needs finds one. Returns the live worker count.
pub fn start() -> usize {
    #[cfg(not(target_arch = "wasm32"))]
    {
        let _ = (chores(), reclaimer());
        pool::global().start()
    }
    #[cfg(target_arch = "wasm32")]
    {
        0
    }
}

/// Start one urgent worker beyond the pool's, up to two more, for a pool
/// whose job has run far past any plan: the auto runtime's hold watchdog
/// calls it, so the plans after a worker that never returns still run.
/// Once more urgent workers are idle than the one the pool keeps, the extra
/// ones end.
pub(crate) fn add_worker() {
    #[cfg(not(target_arch = "wasm32"))]
    {
        let pool = pool_here();
        let live = pool.start_urgent_up_to(1);
        let _ = pool.start_urgent_up_to((live + 1).min(3));
    }
}

/// The highest nice value among the process pool's live urgent workers,
/// as each read it as it started: 0 for a pool started from a thread at
/// nice 0 or below, and the starting thread's nice above that, which a
/// worker cannot lower ([`run_beside_the_loop`]). None while no urgent
/// worker runs, and where the platform reads no nice value.
pub fn urgent_nice() -> Option<i32> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        pool::global().urgent_nice()
    }
    #[cfg(target_arch = "wasm32")]
    {
        None
    }
}

/// The live worker threads, urgent and background.
pub fn workers() -> usize {
    #[cfg(not(target_arch = "wasm32"))]
    {
        pool::global().workers()
    }
    #[cfg(target_arch = "wasm32")]
    {
        0
    }
}

/// Jobs handed to the pool and not yet finished: zero once every plan and
/// bake asked for so far is done.
pub fn outstanding() -> usize {
    #[cfg(not(target_arch = "wasm32"))]
    {
        pool::global().outstanding.load(Ordering::Acquire)
    }
    #[cfg(target_arch = "wasm32")]
    {
        0
    }
}

/// Runs a worker is making now. A run that lost to another run of its
/// job, as a background run does once the urgent worker has made its job
/// again, keeps going to its next cancellation check after the job has left
/// [`outstanding`], so the workers are quiet only when both are zero.
pub fn running() -> usize {
    #[cfg(not(target_arch = "wasm32"))]
    {
        pool::global().running.load(Ordering::Acquire)
    }
    #[cfg(target_arch = "wasm32")]
    {
        0
    }
}

/// The most jobs the pool's workers have run at once.
pub fn most_running() -> usize {
    #[cfg(not(target_arch = "wasm32"))]
    {
        pool::global().most_running.load(Ordering::Acquire)
    }
    #[cfg(target_arch = "wasm32")]
    {
        0
    }
}

/// How many console lines wait for the chore thread before more are
/// dropped ([`say`]).
#[cfg(not(target_arch = "wasm32"))]
const CHORE_BACKLOG: usize = 128;

/// The chore thread: a thread of its own below the loop, fed through a
/// bounded channel, so a console that stalls holds up neither the loop nor
/// the planning workers, nor the reclaimer ([`retire`]).
#[cfg(not(target_arch = "wasm32"))]
fn chores() -> Option<&'static mpsc::SyncSender<String>> {
    static CHORES: std::sync::OnceLock<Option<mpsc::SyncSender<String>>> =
        std::sync::OnceLock::new();
    CHORES
        .get_or_init(|| {
            let (sender, lines) = mpsc::sync_channel::<String>(CHORE_BACKLOG);
            std::thread::Builder::new()
                .name("tempo-chores".into())
                .spawn(move || {
                    run_below_the_loop();
                    for line in lines {
                        eprintln!("{line}");
                    }
                })
                .ok()
                .map(|_| sender)
        })
        .as_ref()
}

/// The reclaimer thread: frees what the loop is done with, from a queue that
/// takes every object whatever the thread is doing, so no object is freed on
/// the control thread while the thread is alive. A queued node is one box
/// pointer.
#[cfg(not(target_arch = "wasm32"))]
fn reclaimer() -> Option<&'static mpsc::Sender<Box<dyn Send>>> {
    static RECLAIMER: std::sync::OnceLock<Option<mpsc::Sender<Box<dyn Send>>>> =
        std::sync::OnceLock::new();
    RECLAIMER
        .get_or_init(|| {
            let (sender, objects) = mpsc::channel::<Box<dyn Send>>();
            std::thread::Builder::new()
                .name("tempo-reclaim".into())
                .spawn(move || {
                    run_below_the_loop();
                    for object in objects {
                        drop(object);
                    }
                })
                .ok()
                .map(|_| sender)
        })
        .as_ref()
}

/// Start a thread named `name` (15 bytes at most show on Linux) that runs
/// `work` below the loop ([`run_below_the_loop`]): work no thread waits for,
/// started from a thread at any priority. A thread left at its creator's
/// scheduling holds a core against a robot loop at normal priority for as
/// long as it works: on a roboRIO on 2026-11-12 the two crossing-variant
/// bakes a C++ robot's configure starts, then unnamed and at nice 0, each
/// held a core for 8 to 14 ms while the robot thread waited inside its first
/// disabled loop. Returns whether the OS started the thread; where it did
/// not, and on wasm, which has no threads, `work` is dropped without
/// running.
pub(crate) fn spawn_below_the_loop(name: &str, work: impl FnOnce() + Send + 'static) -> bool {
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::thread::Builder::new()
            .name(name.into())
            .spawn(move || {
                run_below_the_loop();
                work();
            })
            .is_ok()
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (name, work);
        false
    }
}

/// Whether every console line but a fatal one is dropped
/// ([`set_console`]).
static CONSOLE_QUIET: AtomicBool = AtomicBool::new(false);
/// The warning codes whose console lines are dropped, one bit per
/// [`crate::auto_log::WarningCode::code`] ([`set_console`]).
pub(crate) const DEFAULT_CONSOLE_SILENCED: u32 = 1 << crate::auto_log::WarningCode::PlanWait.code();
static CONSOLE_SILENCED: AtomicU32 = AtomicU32::new(DEFAULT_CONSOLE_SILENCED);

/// Drop console lines: every line but a fatal one when `quiet`, and the
/// lines of each warning code whose bit `silenced` sets. A dropped line
/// still reaches the route's log as a warning event when warnings are
/// logged. Process-wide, as the console is.
pub fn set_console(quiet: bool, silenced: u32) {
    CONSOLE_QUIET.store(quiet, Ordering::Relaxed);
    CONSOLE_SILENCED.store(silenced, Ordering::Relaxed);
}

/// The settings [`set_console`] last made: quiet, and the silenced codes'
/// bits.
pub fn console_settings() -> (bool, u32) {
    (
        CONSOLE_QUIET.load(Ordering::Relaxed),
        CONSOLE_SILENCED.load(Ordering::Relaxed),
    )
}

/// [`say`] for a warning with `code`: dropped when its code is silenced or
/// the console is quiet, unless the warning is fatal.
pub(crate) fn say_warning(code: crate::auto_log::WarningCode, line: String) {
    if !code.is_fatal() && console().1 & (1 << code.code()) != 0 {
        return;
    }
    if code.is_fatal() {
        write_line(line);
    } else {
        say(line);
    }
}

/// Whether [`say_warning`] prints a line with `code` as the console is set:
/// a fatal one always, and any other unless its code is silenced or the
/// console is quiet. A caller whose line costs planning to word asks first.
pub(crate) fn says_warning(code: crate::auto_log::WarningCode) -> bool {
    let (quiet, silenced) = console();
    code.is_fatal() || (!quiet && silenced & (1 << code.code()) == 0)
}

/// Write a console line from the chore thread, so the control thread never
/// waits on the console's lock. A line the thread has no room for, or that
/// no chore thread could be started for, is dropped, as is every line while
/// the console is quiet ([`set_console`]).
pub(crate) fn say(line: String) {
    if console().0 {
        return;
    }
    write_line(line);
}

/// The console settings in force: quiet, and the silenced codes' bits.
fn console() -> (bool, u32) {
    #[cfg(test)]
    if let Some(settings) = CONSOLE_FOR_TEST.with(std::cell::Cell::get) {
        return settings;
    }
    (
        CONSOLE_QUIET.load(Ordering::Relaxed),
        CONSOLE_SILENCED.load(Ordering::Relaxed),
    )
}

#[cfg(test)]
thread_local! {
    /// console settings for one test's thread, so tests running side by
    /// side do not see each other's ([`console_while`])
    static CONSOLE_FOR_TEST: std::cell::Cell<Option<(bool, u32)>> =
        const { std::cell::Cell::new(None) };
}

/// `work` run on the calling thread with the console set as
/// [`set_console`] would set it.
#[cfg(test)]
pub(crate) fn console_while<T>(quiet: bool, silenced: u32, work: impl FnOnce() -> T) -> T {
    CONSOLE_FOR_TEST.with(|settings| settings.set(Some((quiet, silenced))));
    let result = work();
    CONSOLE_FOR_TEST.with(|settings| settings.set(None));
    result
}

fn write_line(line: String) {
    #[cfg(test)]
    let Some(line) = SAID.with(|said| match said.borrow_mut().as_mut() {
        Some(lines) => {
            lines.push(line);
            None
        }
        None => Some(line),
    }) else {
        return;
    };
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(chores) = chores() {
        let _ = chores.try_send(line);
    }
    #[cfg(target_arch = "wasm32")]
    eprintln!("{line}");
}

#[cfg(test)]
thread_local! {
    /// set on a test's thread, the lines said on it, kept instead of
    /// printed ([`said_while`])
    static SAID: std::cell::RefCell<Option<Vec<String>>> = const { std::cell::RefCell::new(None) };
}

/// `work` run on the calling thread with each line it says ([`say`]) kept
/// instead of printed: its result and those lines.
#[cfg(test)]
pub(crate) fn said_while<T>(work: impl FnOnce() -> T) -> (T, Vec<String>) {
    SAID.with(|said| *said.borrow_mut() = Some(Vec::new()));
    let result = work();
    let lines = SAID
        .with(|said| said.borrow_mut().take())
        .unwrap_or_default();
    (result, lines)
}

/// Drop `value`, a plan or result the loop is done with, on the reclaimer
/// thread, so its trajectories are freed off the loop. Only when no
/// reclaimer thread exists or it has ended is the value dropped in place. A
/// value that owns a job's ticket cancels the job only when it drops: cancel
/// the ticket first where the job should stop now.
pub(crate) fn retire(value: Box<dyn Send>) {
    #[cfg(test)]
    RETIRED.with(|retired| retired.set(retired.get() + 1));
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(reclaimer) = reclaimer() {
        if let Err(mpsc::SendError(value)) = reclaimer.send(value) {
            drop(value);
        }
        return;
    }
    drop(value);
}

#[cfg(test)]
thread_local! {
    /// how many values [`retire`] has taken on this thread, for tests that
    /// check a branch hands its plan over
    pub(crate) static RETIRED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Put the calling thread below any loop it serves: `SCHED_BATCH` at nice
/// 19, the least share of a core the kernel gives a normal thread, and a
/// policy whose threads never preempt a running normal thread as they wake.
/// A robot loop at normal priority then keeps its core while a worker wakes
/// to look for a job, and takes a shared core back at the scheduler's next
/// tick; one at real-time priority always has it. Robot code commonly
/// raises its main thread to real-time priority (WPILib's
/// `Threads.setCurrentThreadPriority(true, 99)`), and a Linux thread
/// inherits its creator's policy, so a worker started from that thread
/// would otherwise contend with the loop at the loop's priority. On a
/// SystemCore four leg-start probe runs at normal priority had five ticks
/// over 2 ms with the workers at `SCHED_OTHER` and nice 19, each a wait the
/// loop was held up in, and none with `SCHED_BATCH`; `SCHED_IDLE` workers
/// held a waker up to 3.3 ms in a wake-up test. Each change lowers the
/// thread's priority, which the OS always allows. Returns whether the
/// thread now runs at that priority.
#[cfg(target_os = "linux")]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn run_below_the_loop() -> bool {
    const SCHED_BATCH: std::os::raw::c_int = 3;
    set_policy(SCHED_BATCH) && set_nice(19)
}

/// Put the calling thread, an urgent worker, beside the loop: `SCHED_BATCH`
/// at nice 0. Its weight is nice 0's, a normal thread's, so threads at
/// normal priority share a core with it fairly and never starve it; and a
/// batch thread never preempts a running thread as it wakes, so a loop at
/// normal priority keeps its core while the worker wakes for a plan, giving
/// it a share only from the scheduler's next tick. On a roboRIO at normal
/// priority the leg-start probe had 2 ticks over 2 ms in a run with the
/// urgent worker under `SCHED_BATCH`, against 18 under `SCHED_OTHER`, both
/// at nice 0 (2026-10-08). A thread started from a loop at real-time
/// priority inherits the loop's policy, under which it would hold the
/// loop's core for as long as it plans, so it leaves it; a negative nice
/// value it inherits becomes 0. The OS allows each change without a
/// privilege; a nice value above 0 is kept, since lowering the value needs
/// `CAP_SYS_NICE` or an `RLIMIT_NICE` robot code lacks. Returns whether the
/// thread runs under `SCHED_BATCH` at nice 0.
#[cfg(target_os = "linux")]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn run_beside_the_loop() -> bool {
    use std::os::raw::{c_int, c_uint};
    extern "C" {
        fn sched_getscheduler(pid: c_int) -> c_int;
        fn getpriority(which: c_int, who: c_uint) -> c_int;
    }
    const SCHED_BATCH: c_int = 3;
    // SAFETY: a libc query of the calling thread.
    let batch = unsafe { sched_getscheduler(0) } == SCHED_BATCH || set_policy(SCHED_BATCH);
    // SAFETY: a libc query of the calling thread; `who` 0 names it.
    let nice = unsafe { getpriority(0, 0) };
    batch && (nice == 0 || (nice < 0 && set_nice(0)))
}

/// The calling thread's scheduling policy and nice value.
#[cfg(target_os = "linux")]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn scheduling() -> Option<(i32, i32)> {
    use std::os::raw::{c_int, c_uint};
    extern "C" {
        fn sched_getscheduler(pid: c_int) -> c_int;
        fn getpriority(which: c_int, who: c_uint) -> c_int;
    }
    // SAFETY: libc queries of the calling thread; `who` 0 names it.
    Some(unsafe { (sched_getscheduler(0), getpriority(0, 0)) })
}

/// Elsewhere no policy or nice value is read.
#[cfg(not(target_os = "linux"))]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn scheduling() -> Option<(i32, i32)> {
    None
}

/// Set the calling thread's scheduling policy, at static priority 0,
/// returning whether the OS took it.
#[cfg(target_os = "linux")]
fn set_policy(policy: std::os::raw::c_int) -> bool {
    use std::os::raw::{c_int, c_ulong};
    #[repr(C)]
    struct SchedParam {
        sched_priority: c_int,
    }
    extern "C" {
        fn pthread_self() -> c_ulong;
        fn pthread_setschedparam(thread: c_ulong, policy: c_int, param: *const SchedParam)
            -> c_int;
    }
    let param = SchedParam { sched_priority: 0 };
    // SAFETY: a plain libc call on the calling thread with a valid parameter.
    unsafe { pthread_setschedparam(pthread_self(), policy, &param) == 0 }
}

/// Set the calling thread's nice value (a per-thread value on Linux),
/// returning whether the OS took it. Lowering the value needs `CAP_SYS_NICE`
/// or an `RLIMIT_NICE` that allows it, which the user robot code runs as may
/// lack; raising it is always allowed.
#[cfg(target_os = "linux")]
fn set_nice(nice: i32) -> bool {
    extern "C" {
        fn setpriority(which: i32, who: u32, prio: i32) -> i32;
    }
    const PRIO_PROCESS: i32 = 0;
    // SAFETY: a plain libc call; `who` 0 names the calling thread.
    unsafe { setpriority(PRIO_PROCESS, 0, nice) == 0 }
}

/// Elsewhere a new thread starts at normal priority whatever its creator's,
/// and no robot runs.
#[cfg(not(target_os = "linux"))]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn run_below_the_loop() -> bool {
    true
}

/// See the Linux [`run_beside_the_loop`]; elsewhere a new thread starts at
/// normal priority.
#[cfg(not(target_os = "linux"))]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn run_beside_the_loop() -> bool {
    true
}

#[cfg(test)]
thread_local! {
    /// set on a test's thread, every job it submits is refused, as when the
    /// OS refuses the pool's threads
    pub(crate) static REFUSE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// set on a test's thread, run once by [`Ticket::urgent`] after it
    /// flags a job urgent and before it hands the job to the urgent worker
    static FLAGGED: std::cell::RefCell<Option<Box<dyn FnOnce()>>> =
        const { std::cell::RefCell::new(None) };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_job_lands_on_its_ticket() {
        let ticket = submit(Lane::Now, |_| 41 + 1).expect("a worker takes the job");
        match ticket.wait(Duration::from_secs(10)) {
            Some(Landed::Done(answer)) => assert_eq!(answer, 42),
            other => panic!("the job did not land: {other:?}"),
        }
        assert!(workers() >= 2, "an urgent and a background worker");
    }

    #[test]
    fn a_panicking_job_lands_as_a_fault_with_its_message() {
        let ticket = submit(Lane::Now, |_| -> u32 { panic!("the planner fell over") })
            .expect("a worker takes the job");
        match ticket.wait_all() {
            Landed::Fault(reason) => assert!(reason.contains("the planner fell over"), "{reason}"),
            Landed::Done(_) => panic!("a panic landed as a result"),
        }
        // the worker survives the panic and takes the next job
        let next = submit(Lane::Now, |_| 7).expect("a worker takes the job");
        assert!(matches!(next.wait_all(), Landed::Done(7)));
    }

    #[test]
    fn a_dropped_ticket_cancels_its_job() {
        // a background worker of its own, which no other test's bakes keep
        isolate();
        let (seen_tx, seen_rx) = mpsc::channel();
        let (go_tx, go_rx) = mpsc::channel::<()>();
        let ticket = submit(Lane::Background, move |cancel| {
            let _ = go_rx.recv_timeout(Duration::from_secs(10));
            let _ = seen_tx.send(cancel.is_cancelled());
        })
        .expect("a worker takes the job");
        drop(ticket);
        let _ = go_tx.send(());
        // the job either never ran (its sender dropped unsent) or saw the
        // cancellation
        match seen_rx.recv_timeout(Duration::from_secs(10)) {
            Ok(cancelled) => assert!(cancelled, "a running job saw no cancellation"),
            Err(mpsc::RecvTimeoutError::Disconnected) => {}
            Err(mpsc::RecvTimeoutError::Timeout) => panic!("the job hung"),
        }
    }

    /// a job deep in work that checks ([`stop_if_cancelled`]) ends at the
    /// first check after its ticket drops, and its worker takes the next job
    #[test]
    fn a_cancelled_job_ends_at_its_next_check() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        let (started_tx, started) = mpsc::channel();
        let (ended_tx, ended) = mpsc::channel::<()>();
        let ticket = pool
            .submit(Lane::Now, move |_| {
                let _ended = ended_tx;
                let _ = started_tx.send(());
                let until = std::time::Instant::now() + Duration::from_secs(30);
                while std::time::Instant::now() < until {
                    stop_if_cancelled();
                    std::thread::sleep(Duration::from_micros(100));
                }
            })
            .unwrap();
        started
            .recv_timeout(Duration::from_secs(10))
            .expect("the job starts");
        let dropped = std::time::Instant::now();
        drop(ticket);
        assert_eq!(
            ended.recv_timeout(Duration::from_secs(10)),
            Err(mpsc::RecvTimeoutError::Disconnected),
            "the job ends"
        );
        assert!(
            dropped.elapsed() < Duration::from_secs(5),
            "{:?}",
            dropped.elapsed()
        );
        let next = pool.submit(Lane::Now, |_| 3).unwrap();
        assert!(matches!(
            next.wait(Duration::from_secs(10)),
            Some(Landed::Done(3))
        ));
        stop_if_cancelled();
    }

    /// a wait on a job never takes a lock its worker holds: one caught
    /// mid-landing, holding the result's lock with the flag unset, leaves
    /// the wait to time out on its own clock; a landing reaches the waiting
    /// thread at once, a job that ends without a result lands as having
    /// ended, and a result whose ticket is gone comes back to the job
    #[test]
    fn a_wait_never_waits_on_its_worker() {
        let (mut landing, ticket) = Ticket::<u32>::by_hand();
        let held = landing.slot.value.lock().unwrap();
        let started = std::time::Instant::now();
        assert!(ticket.wait(Duration::from_millis(20)).is_none());
        assert!(
            started.elapsed() < Duration::from_secs(2),
            "{:?}",
            started.elapsed()
        );
        drop(held);
        let waiter = std::thread::spawn(move || {
            let started = std::time::Instant::now();
            let landed = ticket.wait(Duration::from_secs(20));
            (
                landed.map(|landed| matches!(landed, Landed::Done(7))),
                started.elapsed(),
            )
        });
        std::thread::sleep(Duration::from_millis(5));
        assert!(landing.send(Ok(7)).is_ok());
        let (landed, waited) = waiter.join().unwrap();
        assert_eq!(landed, Some(true));
        assert!(waited < Duration::from_secs(10), "{waited:?}");
        let (landing, ticket) = Ticket::<u32>::by_hand();
        drop(landing);
        assert!(matches!(ticket.poll(), Some(Landed::Fault(reason)) if reason.contains("ended")));
        let (mut landing, ticket) = Ticket::<u32>::by_hand();
        drop(ticket);
        assert_eq!(
            landing.send(Ok(1)).err().map(|result| result.ok()),
            Some(Some(1))
        );
    }

    #[test]
    fn a_detached_job_runs_to_its_end() {
        isolate();
        let (done_tx, done_rx) = mpsc::channel();
        submit_detached(Lane::Background, move || {
            let _ = done_tx.send(());
        })
        .expect("a worker takes the job");
        assert!(
            done_rx.recv_timeout(Duration::from_secs(10)).is_ok(),
            "the job ran"
        );
    }

    /// a spare job gives its background worker to a look-ahead plan queued
    /// behind it at its next check and is made again once the worker is
    /// free: the plan lands before the spare job that was running as it was
    /// asked for, and every spare job lands
    #[test]
    fn a_spare_job_gives_its_worker_to_a_queued_look_ahead_plan() {
        isolate();
        let order = Arc::new(std::sync::Mutex::new(Vec::new()));
        let (started_tx, started) = mpsc::channel::<usize>();
        let started_tx = std::sync::Mutex::new(started_tx);
        let spares: Vec<_> = (0..6usize)
            .map(|i| {
                let order = Arc::clone(&order);
                let started_tx = std::sync::Mutex::new(started_tx.lock().unwrap().clone());
                submit_again(Lane::Spare, move |_| {
                    let _ = started_tx.lock().unwrap().send(i);
                    for _ in 0..50 {
                        stop_if_cancelled();
                        std::thread::sleep(Duration::from_millis(1));
                    }
                    order.lock().unwrap().push(format!("spare {i}"));
                })
                .expect("the pool takes the spare job")
            })
            .collect();
        assert_eq!(
            started.recv_timeout(Duration::from_secs(10)),
            Ok(0),
            "the first spare job runs"
        );
        let live = {
            let order = Arc::clone(&order);
            submit_again(Lane::Ahead, move |_| {
                order.lock().unwrap().push("look-ahead".to_string());
            })
            .expect("the pool takes the plan")
        };
        assert!(matches!(
            live.wait(Duration::from_secs(10)),
            Some(Landed::Done(()))
        ));
        for spare in &spares {
            assert!(matches!(
                spare.wait(Duration::from_secs(30)),
                Some(Landed::Done(()))
            ));
        }
        let order = order.lock().unwrap();
        assert_eq!(order[0], "look-ahead", "the plan went first: {order:?}");
        assert_eq!(order.len(), 7, "every spare job landed: {order:?}");
    }

    #[test]
    fn construction_bakes_run_within_eight_spare_dequeues() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        pool.pretend_workers(false, 1);
        let submit = |lane| pool.submit(lane, |_| ()).unwrap();
        let mut spares =
            std::collections::VecDeque::from([submit(Lane::Spare), submit(Lane::Spare)]);
        let bakes: Vec<_> = (0..3).map(|_| submit(Lane::Background)).collect();
        for bake in bakes {
            for _ in 0..8 {
                pool.run_as(false);
                assert!(matches!(
                    spares.pop_front().unwrap().poll(),
                    Some(Landed::Done(()))
                ));
                assert!(
                    bake.poll().is_none(),
                    "warm plans get the first eight turns"
                );
                // One spare stays queued while the next is submitted.
                spares.push_back(submit(Lane::Spare));
            }
            // Live plans keep priority even when a bake is due, without
            // starting another burst of spare work ahead of that bake.
            let ahead = submit(Lane::Ahead);
            let soon = submit(Lane::Soon);
            for live in [ahead, soon] {
                pool.run_as(false);
                assert!(matches!(live.poll(), Some(Landed::Done(()))));
                assert!(bake.poll().is_none());
            }
            pool.run_as(false);
            assert!(
                matches!(bake.poll(), Some(Landed::Done(()))),
                "a bake runs after at most eight spare dequeues while it waits"
            );
        }
        for spare in spares {
            pool.run_as(false);
            assert!(matches!(spare.poll(), Some(Landed::Done(()))));
        }
        assert!(pool.look_as(false).is_none());
    }

    /// callers racing to start urgent workers start no more than the cap
    /// between them, and an urgent worker beyond the pool's one stays while
    /// another is stuck on a job and ends once both are idle
    #[test]
    fn a_pool_keeps_its_size_and_ends_its_extra_workers() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        let racers: Vec<_> = (0..8)
            .map(|_| std::thread::spawn(move || pool.start_urgent_up_to(2)))
            .collect();
        for racer in racers {
            assert!(racer.join().unwrap() <= 2);
        }
        let settled = |live: usize| {
            let deadline = std::time::Instant::now() + Duration::from_secs(10);
            while pool.urgent_workers() != live {
                assert!(std::time::Instant::now() < deadline, "{live} workers");
                std::thread::sleep(Duration::from_millis(1));
            }
        };
        // with nothing to do, the extra worker ends as it looks for a job;
        // a job wakes one parked to look
        let _ = pool.submit(Lane::Now, |_| ()).unwrap().wait_all();
        settled(1);
        let (release, stuck) = mpsc::channel::<()>();
        let held = pool
            .submit(Lane::Now, move |_| {
                let _ = stuck.recv();
            })
            .unwrap();
        assert_eq!(pool.start_urgent_up_to(2), 2);
        let other = pool.submit(Lane::Now, |_| 5).unwrap();
        assert!(matches!(
            other.wait(Duration::from_secs(10)),
            Some(Landed::Done(5))
        ));
        assert_eq!(pool.urgent_workers(), 2, "the extra worker stays");
        drop(release);
        let _ = held.wait_all();
        let _ = pool.submit(Lane::Now, |_| ()).unwrap().wait_all();
        let _ = pool.submit(Lane::Now, |_| ()).unwrap().wait_all();
        settled(1);
    }

    /// an idle worker that finds itself one more than its class needs
    /// ends only if no count has moved since it looked: one that finds two
    /// idle workers and an empty queue, while the other worker takes a job
    /// that blocks and a second job arrives, stays for the second job
    #[test]
    fn a_surplus_worker_stays_for_a_job_handed_over_as_it_ends() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        // two urgent workers, as after the hold watchdog added one, which
        // this thread stands in for
        pool.pretend_workers(true, 2);
        let seen = pool
            .surplus_at(true)
            .expect("two idle workers and an empty queue: one is surplus");
        let blocking = pool.submit(Lane::Now, |_| 1u8).unwrap();
        let taken = pool.look_as(true).expect("the other worker takes the job");
        let waiting = pool.submit(Lane::Now, |_| 2u8).unwrap();
        assert!(!pool.retire(true, seen), "the first worker stays");
        assert!(
            pool.surplus_at(true).is_none(),
            "one idle worker for the queued job"
        );
        assert_eq!(pool.urgent_workers(), 2);
        assert!(
            pool.look_as(true).is_some(),
            "the first worker takes the queued job"
        );
        drop((taken, blocking, waiting));
    }

    /// a console line goes to its writer thread without waiting, and lines
    /// past its backlog are dropped
    #[test]
    fn console_lines_never_wait() {
        let started = std::time::Instant::now();
        for i in 0..(4 * CHORE_BACKLOG) {
            say(format!("[Tempo] test line {i}"));
        }
        assert!(started.elapsed() < Duration::from_secs(1));
    }

    #[test]
    fn a_refused_submit_says_so() {
        REFUSE.with(|refuse| refuse.set(true));
        let refused = submit(Lane::Now, |_| ()).is_err();
        REFUSE.with(|refuse| refuse.set(false));
        assert!(refused);
    }

    /// the calling thread's scheduling policy and nice value
    #[cfg(target_os = "linux")]
    fn policy_and_nice() -> (i32, i32) {
        extern "C" {
            fn sched_getscheduler(pid: i32) -> i32;
            fn getpriority(which: i32, who: u32) -> i32;
        }
        // SAFETY: libc queries of the calling thread
        unsafe { (sched_getscheduler(0), getpriority(0, 0)) }
    }

    /// the nice values of workers started from a thread at nice `start`, an
    /// urgent worker's and a background worker's: an urgent worker leaves a
    /// negative nice for 0 and keeps a positive one, which it cannot lower
    /// without a privilege, so it is never below the thread that started
    /// it; a background worker raises its nice to 19, the most there is
    #[cfg(target_os = "linux")]
    fn worker_nices(start: i32) -> (i32, i32) {
        (start.max(0), start.max(19))
    }

    /// workers started from a thread at real-time priority leave it: a
    /// background job runs under `SCHED_BATCH` at nice 19, below the loop,
    /// and an urgent one under `SCHED_BATCH` at nice 0, or at the starting
    /// thread's nice when that is higher, which never preempts a running
    /// thread as it wakes and gets a fair share of a core against threads
    /// at its nice. Skipped where the OS refuses the test real-time priority
    /// (no `rtprio` allowance).
    #[cfg(target_os = "linux")]
    #[test]
    fn workers_started_from_a_real_time_thread_leave_its_priority() {
        use std::os::raw::{c_int, c_ulong};
        #[repr(C)]
        struct SchedParam {
            sched_priority: c_int,
        }
        extern "C" {
            fn pthread_self() -> c_ulong;
            fn pthread_setschedparam(
                thread: c_ulong,
                policy: c_int,
                param: *const SchedParam,
            ) -> c_int;
        }
        const SCHED_FIFO: c_int = 1;
        let observed = std::thread::spawn(|| {
            let param = SchedParam { sched_priority: 10 };
            // SAFETY: a libc call on the calling thread with a valid parameter
            let raised = unsafe { pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) };
            if raised != 0 {
                return None;
            }
            // a private pool, started from this real-time thread
            let start = policy_and_nice().1;
            let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
            assert_eq!(pool.start(), 2);
            let seen = |lane| match pool.submit(lane, |_| policy_and_nice()) {
                Ok(ticket) => match ticket.wait(Duration::from_secs(10)) {
                    Some(Landed::Done(seen)) => seen,
                    other => panic!("the job did not land: {other:?}"),
                },
                Err(Refused) => panic!("the private pool takes the job"),
            };
            Some((start, seen(Lane::Background), seen(Lane::Now)))
        })
        .join()
        .expect("the test thread ran");
        let Some((start, background, urgent)) = observed else {
            eprintln!("skipped: the OS refused this test real-time priority");
            return;
        };
        let (urgent_nice, background_nice) = worker_nices(start);
        assert_eq!(
            background,
            (3, background_nice),
            "a background job's policy and nice, started at nice {start}"
        );
        assert_eq!(
            urgent,
            (3, urgent_nice),
            "an urgent job's policy and nice, started at nice {start}"
        );
    }

    /// a thread started below the loop carries its name and runs under
    /// `SCHED_BATCH` at nice 19, whatever the thread that started it runs at
    #[cfg(target_os = "linux")]
    #[test]
    fn a_thread_spawned_below_the_loop_is_named_and_lowered() {
        let (sender, seen) = mpsc::channel();
        assert!(spawn_below_the_loop("tempo-bake", move || {
            let name = std::thread::current().name().map(str::to_string);
            let comm = std::fs::read_to_string("/proc/thread-self/comm").unwrap_or_default();
            sender.send((name, comm, policy_and_nice())).unwrap();
        }));
        let (name, comm, scheduling) = seen
            .recv_timeout(Duration::from_secs(10))
            .expect("the thread ran its work");
        assert_eq!(name.as_deref(), Some("tempo-bake"));
        assert_eq!(comm.trim(), "tempo-bake", "the name the kernel shows");
        assert_eq!(scheduling, (3, 19), "SCHED_BATCH at nice 19");
    }

    /// a pool started from a thread at nice 0 runs its urgent worker at
    /// nice 0 and says nothing; one started lazily, by the first job a
    /// thread at nice 19 asks for, runs it at 19, which the worker cannot
    /// lower, and says once that the pool was started from a lowered
    /// thread. The first half is skipped where this process may run no
    /// thread at nice 0 (started under `nice` without a privilege).
    #[cfg(target_os = "linux")]
    #[test]
    fn an_urgent_worker_started_from_a_lowered_thread_says_so() {
        let settled = |pool: &'static pool::Pool| {
            let deadline = std::time::Instant::now() + Duration::from_secs(10);
            while pool.urgent_nice().is_none() {
                assert!(std::time::Instant::now() < deadline, "the worker starts");
                std::thread::sleep(Duration::from_millis(1));
            }
        };
        let at_zero = std::thread::spawn(move || {
            if !set_nice(0) {
                return None;
            }
            let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
            assert_eq!(pool.start(), 2);
            settled(pool);
            Some((pool.urgent_nice(), pool.lowered().map(str::to_string)))
        })
        .join()
        .expect("the test thread ran");
        match at_zero {
            Some((nice, said)) => {
                assert_eq!(nice, Some(0));
                assert_eq!(said, None);
            }
            None => eprintln!("skipped: no thread at nice 0 in this process"),
        }
        let (nice, said) = std::thread::spawn(move || {
            assert!(set_nice(19), "a thread may always raise its nice");
            let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
            let ticket = pool.submit(Lane::Now, |_| ()).unwrap();
            assert!(matches!(ticket.wait_all(), Landed::Done(())));
            settled(pool);
            (pool.urgent_nice(), pool.lowered().map(str::to_string))
        })
        .join()
        .expect("the test thread ran");
        assert_eq!(nice, Some(19));
        let said = said.expect("the pool says why");
        assert!(
            said.starts_with("[Tempo]") && said.contains("nice 19") && said.contains("lowered"),
            "{said}"
        );
    }

    /// a result that has landed and whose ticket is dropped is freed on the
    /// reclaimer thread, not on the thread that drops the ticket, and the
    /// job is cancelled at once
    #[test]
    fn a_landed_result_is_freed_off_the_thread_that_drops_its_ticket() {
        struct Marker(Arc<std::sync::Mutex<Option<std::thread::ThreadId>>>);
        impl Drop for Marker {
            fn drop(&mut self) {
                *self.0.lock().unwrap() = Some(std::thread::current().id());
            }
        }
        let freed = Arc::new(std::sync::Mutex::new(None));
        let marker = Marker(Arc::clone(&freed));
        let ticket = submit(Lane::Now, move |_| marker).expect("a worker takes the job");
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        while !ticket.slot.ready.load(Ordering::SeqCst) {
            assert!(std::time::Instant::now() < deadline, "the job lands");
            std::thread::sleep(Duration::from_millis(1));
        }
        let flags = Arc::clone(&ticket.flags);
        drop(ticket);
        assert!(
            flags.cancelled.load(Ordering::Relaxed),
            "the job is cancelled"
        );
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        let thread = loop {
            if let Some(thread) = *freed.lock().unwrap() {
                break thread;
            }
            assert!(std::time::Instant::now() < deadline, "the result is freed");
            std::thread::sleep(Duration::from_millis(1));
        };
        assert_ne!(thread, std::thread::current().id());
    }

    /// a retired value is freed off the calling thread however much the
    /// console has backed up
    #[test]
    fn a_retired_value_is_freed_off_the_caller_while_the_console_is_full() {
        struct Marker(Arc<std::sync::Mutex<Option<std::thread::ThreadId>>>);
        impl Drop for Marker {
            fn drop(&mut self) {
                *self.0.lock().unwrap() = Some(std::thread::current().id());
            }
        }
        for _ in 0..4 * CHORE_BACKLOG {
            say(String::new());
        }
        let freed = Arc::new(std::sync::Mutex::new(None));
        retire(Box::new(Marker(Arc::clone(&freed))));
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        let thread = loop {
            if let Some(thread) = *freed.lock().unwrap() {
                break thread;
            }
            assert!(std::time::Instant::now() < deadline, "the value is freed");
            std::thread::sleep(Duration::from_millis(1));
        };
        assert_ne!(thread, std::thread::current().id());
    }

    /// the name of the worker thread a job ran on
    fn worker_name() -> String {
        std::thread::current()
            .name()
            .unwrap_or_default()
            .to_string()
    }

    /// every cancellation check a job passes counts as its progress, once
    /// for the job and once for its worker class; a job a thread waits on
    /// runs on the urgent worker and a look-ahead plan on a background one,
    /// and neither worker's priority moves
    #[test]
    fn a_job_counts_its_checks_and_runs_on_its_class() {
        isolate();
        // this thread starts its pool's workers
        #[cfg(target_os = "linux")]
        let start = policy_and_nice().1;
        let ticket = submit(Lane::Now, |_| {
            for _ in 0..50 {
                stop_if_cancelled();
            }
            worker_name()
        })
        .expect("a worker takes the job");
        match ticket.wait_all() {
            Landed::Done(name) => assert_eq!(name, "tempo-urgent"),
            Landed::Fault(reason) => panic!("{reason}"),
        }
        let progress = ticket.progress();
        assert_eq!(progress.own, 50, "each check is the job's progress");
        assert!(progress.urgent >= 50, "and its worker class's");
        let ahead = submit_again(Lane::Ahead, |_| worker_name()).expect("a worker takes it");
        match ahead.wait(Duration::from_secs(30)) {
            Some(Landed::Done(name)) => assert_eq!(name, "tempo-planner"),
            other => panic!("the look-ahead did not land: {other:?}"),
        }
        #[cfg(target_os = "linux")]
        for lane in [Lane::Now, Lane::Background] {
            let seen = submit(lane, |_| policy_and_nice()).expect("a worker takes the job");
            let (urgent, background) = worker_nices(start);
            let nice = if lane == Lane::Now {
                urgent
            } else {
                background
            };
            match seen.wait(Duration::from_secs(30)) {
                Some(Landed::Done(seen)) => {
                    assert_eq!(seen, (3, nice), "{lane:?}, started at nice {start}")
                }
                other => panic!("the job did not land: {other:?}"),
            }
        }
    }

    /// what a job a thread waits on counts as progress: the checks its own
    /// runs pass, a background run's included, and the checks and finished
    /// jobs of the urgent workers, which run every waited job; never the
    /// checks of a bake on a background worker, which bring the job no
    /// nearer. Across a change from one waited job to another only the
    /// urgent workers' work counts.
    #[test]
    fn a_job_s_progress_is_its_own_runs_and_the_urgent_workers() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        assert_eq!(pool.start(), 2);
        let (release, stuck) = mpsc::channel::<()>();
        let (began, baking) = mpsc::channel::<()>();
        let bake = pool
            .submit(Lane::Background, move |_| {
                let _ = began.send(());
                while stuck.try_recv() == Err(mpsc::TryRecvError::Empty) {
                    stop_if_cancelled();
                    std::thread::sleep(Duration::from_micros(100));
                }
            })
            .unwrap();
        baking
            .recv_timeout(Duration::from_secs(10))
            .expect("the bake starts");
        // queued behind the bake on the one background worker
        let ahead = pool
            .submit_again(Lane::Ahead, |_| {
                for _ in 0..50 {
                    stop_if_cancelled();
                }
            })
            .unwrap();
        let (waited, baked) = (ahead.progress(), bake.progress());
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        while bake.progress().own < baked.own + 100 {
            assert!(std::time::Instant::now() < deadline, "the bake checks");
            std::thread::sleep(Duration::from_millis(1));
        }
        assert!(bake.progress().moved_since(&baked));
        assert!(!ahead.progress().moved_since(&waited), "a bake's checks");
        assert!(
            !ahead.progress().moved_since(&bake.progress()),
            "another job's checks"
        );
        let urgent = pool
            .submit(Lane::Now, |_| {
                for _ in 0..10 {
                    stop_if_cancelled();
                }
            })
            .unwrap();
        assert!(matches!(urgent.wait_all(), Landed::Done(())));
        // the finish counts once its worker is done with the job, after
        // the result has landed
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        while ahead.progress().urgent < waited.urgent + 11 {
            assert!(std::time::Instant::now() < deadline, "the urgent job ends");
            std::thread::sleep(Duration::from_millis(1));
        }
        let after_urgent = ahead.progress();
        assert_eq!(
            (after_urgent.own, after_urgent.urgent),
            (waited.own, waited.urgent + 11),
            "an urgent job's checks and its finish"
        );
        assert!(after_urgent.moved_since(&waited));
        assert!(after_urgent.moved_since(&baked), "across jobs");
        drop(release);
        assert!(matches!(bake.wait_all(), Landed::Done(())));
        match ahead.wait(Duration::from_secs(10)) {
            Some(Landed::Done(())) => {}
            other => panic!("the look-ahead did not land: {other:?}"),
        }
        let landed = ahead.progress();
        assert_eq!(
            (landed.own, landed.urgent),
            (waited.own + 50, waited.urgent + 11),
            "its own background run's checks"
        );
        assert!(landed.moved_since(&after_urgent));
    }

    /// a plan a thread waits on never waits for a bake: the urgent worker
    /// takes it while the one background worker is at the bake
    #[test]
    fn a_bake_never_holds_up_a_plan() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        assert_eq!(pool.start(), 2);
        let planned = Arc::new(AtomicBool::new(false));
        let seen = Arc::clone(&planned);
        let started = Arc::new(AtomicBool::new(false));
        let began = Arc::clone(&started);
        let bake = pool
            .submit(Lane::Background, move |_| {
                began.store(true, Ordering::SeqCst);
                let until = std::time::Instant::now() + Duration::from_secs(10);
                while !seen.load(Ordering::SeqCst) && std::time::Instant::now() < until {
                    stop_if_cancelled();
                    std::hint::spin_loop();
                }
                seen.load(Ordering::SeqCst)
            })
            .expect("the pool takes the bake");
        while !started.load(Ordering::SeqCst) {
            std::thread::yield_now();
        }
        let flag = Arc::clone(&planned);
        let plan = pool
            .submit(Lane::Now, move |_| {
                flag.store(true, Ordering::SeqCst);
                worker_name()
            })
            .expect("the pool takes the plan");
        match plan.wait_all() {
            Landed::Done(name) => assert_eq!(name, "tempo-urgent"),
            Landed::Fault(reason) => panic!("{reason}"),
        }
        match bake.wait_all() {
            Landed::Done(saw) => assert!(saw, "the bake ran on beside the plan"),
            Landed::Fault(reason) => panic!("{reason}"),
        }
    }

    /// a look-ahead plan a thread comes to wait on that no background
    /// worker has started, its one worker at a bake, runs on the urgent
    /// worker at once and only there
    #[test]
    fn a_queued_look_ahead_a_thread_waits_on_moves_to_the_urgent_worker() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        assert_eq!(pool.start(), 2);
        let (release, stuck) = mpsc::channel::<()>();
        let (began, baking) = mpsc::channel::<()>();
        let bake = pool
            .submit(Lane::Background, move |_| {
                let _ = began.send(());
                let _ = stuck.recv_timeout(Duration::from_secs(30));
            })
            .unwrap();
        baking
            .recv_timeout(Duration::from_secs(10))
            .expect("the bake starts");
        let runs = Arc::new(AtomicUsize::new(0));
        let counted = Arc::clone(&runs);
        let ahead = pool
            .submit_again(Lane::Ahead, move |_| {
                counted.fetch_add(1, Ordering::SeqCst);
                worker_name()
            })
            .unwrap();
        assert!(
            ahead.wait(Duration::from_millis(50)).is_none(),
            "queued behind the bake"
        );
        ahead.urgent();
        assert!(ahead.is_urgent());
        match ahead.wait(Duration::from_secs(10)) {
            Some(Landed::Done(name)) => assert_eq!(name, "tempo-urgent"),
            other => panic!("the plan did not land: {other:?}"),
        }
        drop(release);
        let _ = bake.wait_all();
        assert_eq!(runs.load(Ordering::SeqCst), 1, "one run");
    }

    /// a look-ahead plan a thread comes to wait on just as its background
    /// worker looks at its queue runs on the urgent worker: the background
    /// worker finds the job flagged urgent between the flag and the job's
    /// hand-over, and lets its reference go, and the job stays alive for
    /// the urgent worker
    #[test]
    fn a_job_flagged_as_its_background_worker_looks_still_runs() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        assert_eq!(pool.start_urgent_up_to(1), 1);
        // this thread is the background worker
        pool.pretend_workers(false, 1);
        let ahead = pool.submit_again(Lane::Ahead, |_| worker_name()).unwrap();
        FLAGGED.with(|flagged| {
            *flagged.borrow_mut() = Some(Box::new(move || {
                assert!(
                    pool.look_as(false).is_none(),
                    "the background worker leaves a flagged job"
                );
            }))
        });
        ahead.urgent();
        assert!(
            FLAGGED.with(|flagged| flagged.borrow().is_none()),
            "flagged"
        );
        match ahead.wait(Duration::from_secs(10)) {
            Some(Landed::Done(name)) => assert_eq!(name, "tempo-urgent"),
            other => panic!("the plan did not land: {other:?}"),
        }
    }

    /// a look-ahead plan a thread comes to wait on while a background
    /// worker runs it with little of its core is made again on the urgent
    /// worker from the same inputs; the background run stops at its next
    /// check, and only the urgent run's result lands
    #[test]
    fn a_starved_look_ahead_is_made_again_and_lands_once() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        assert_eq!(pool.start(), 2);
        let started = Arc::new(AtomicUsize::new(0));
        let ended = Arc::new(AtomicUsize::new(0));
        let (begun, finished) = (Arc::clone(&started), Arc::clone(&ended));
        let ahead = pool
            .submit_again(Lane::Ahead, move |_| {
                begun.fetch_add(1, Ordering::SeqCst);
                // a run on the background worker sleeps between checks, as
                // a worker the kernel gives no time does; the urgent run
                // makes the same answer at once
                while worker_name() != "tempo-urgent" {
                    stop_if_cancelled();
                    std::thread::sleep(Duration::from_millis(1));
                }
                finished.fetch_add(1, Ordering::SeqCst);
                41 + 1
            })
            .unwrap();
        while started.load(Ordering::SeqCst) == 0 {
            std::thread::sleep(Duration::from_millis(1));
        }
        ahead.urgent();
        match ahead.wait(Duration::from_secs(10)) {
            Some(Landed::Done(answer)) => assert_eq!(answer, 42),
            other => panic!("the plan did not land: {other:?}"),
        }
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        while pool.outstanding.load(Ordering::SeqCst) > 0 {
            assert!(std::time::Instant::now() < deadline, "the job finishes");
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(started.load(Ordering::SeqCst), 2, "made twice");
        assert_eq!(
            ended.load(Ordering::SeqCst),
            1,
            "the background run stopped at its check"
        );
    }

    /// a background run that lost to the urgent run of its job keeps
    /// running after the job has left the outstanding count, until its next
    /// check: a wait for quiet workers watches the running count too
    #[test]
    fn a_lost_run_outlasts_its_job_in_the_running_count() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        assert_eq!(pool.start(), 2);
        let started = Arc::new(AtomicUsize::new(0));
        let release = Arc::new(AtomicBool::new(false));
        let (begun, go) = (Arc::clone(&started), Arc::clone(&release));
        let ahead = pool
            .submit_again(Lane::Ahead, move |_| {
                begun.fetch_add(1, Ordering::SeqCst);
                // the background run is past its last check, as a plan
                // finishing its trajectory is
                while worker_name() != "tempo-urgent" && !go.load(Ordering::SeqCst) {
                    std::thread::sleep(Duration::from_millis(1));
                }
                42
            })
            .unwrap();
        while started.load(Ordering::SeqCst) == 0 {
            std::thread::sleep(Duration::from_millis(1));
        }
        ahead.urgent();
        assert!(matches!(
            ahead.wait(Duration::from_secs(10)),
            Some(Landed::Done(42))
        ));
        let deadline = std::time::Instant::now() + Duration::from_secs(10);
        while pool.outstanding.load(Ordering::SeqCst) > 0 || pool.running.load(Ordering::SeqCst) > 1
        {
            assert!(std::time::Instant::now() < deadline, "the urgent run ends");
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(
            pool.outstanding.load(Ordering::SeqCst),
            0,
            "the job is done"
        );
        assert_eq!(
            pool.running.load(Ordering::SeqCst),
            1,
            "its background run still runs"
        );
        release.store(true, Ordering::SeqCst);
        while pool.running.load(Ordering::SeqCst) > 0 {
            assert!(std::time::Instant::now() < deadline, "the lost run ends");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    /// the runs of a look-ahead job share the answers to the questions they
    /// ask of state other jobs change: the run made again on the urgent
    /// worker gets, for each asking of each question, what the background
    /// run got, though the state has moved since. Work off a worker, and a
    /// job only one run makes, ask afresh.
    #[test]
    fn the_runs_of_a_job_share_their_answers() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        assert_eq!(pool.start(), 2);
        let state = Arc::new(AtomicU64::new(1));
        assert_eq!(shared_answer(|| "q", || state.load(Ordering::SeqCst)), 1);
        let (asked, first_run) = mpsc::channel();
        let read = Arc::clone(&state);
        let ahead = pool
            .submit_again(Lane::Ahead, move |_| {
                let next = || read.fetch_add(1, Ordering::SeqCst);
                let answers = (
                    shared_answer(|| "q", next),
                    shared_answer(|| "q", next),
                    shared_answer(|| "r", next),
                    shared_answer(|| 7u32, next),
                );
                if worker_name() == "tempo-planner" {
                    let _ = asked.send(answers);
                    loop {
                        stop_if_cancelled();
                        std::thread::sleep(Duration::from_millis(1));
                    }
                }
                answers
            })
            .unwrap();
        let first = first_run
            .recv_timeout(Duration::from_secs(10))
            .expect("the background run asks");
        assert_eq!(first, (1, 2, 3, 4), "each asking its own answer");
        state.store(100, Ordering::SeqCst);
        ahead.urgent();
        match ahead.wait(Duration::from_secs(10)) {
            Some(Landed::Done(answers)) => assert_eq!(answers, first, "made again"),
            other => panic!("the look-ahead did not land: {other:?}"),
        }
        let read = Arc::clone(&state);
        let once = pool
            .submit(Lane::Ahead, move |_| {
                shared_answer(|| "q", || read.load(Ordering::SeqCst))
            })
            .unwrap();
        assert!(matches!(once.wait_all(), Landed::Done(100)));
    }

    /// a background run is made again when it is early or starved, and
    /// otherwise left to finish: the work repeated is at most 2 ms, or under
    /// a quarter of the wall time the abandoned run had
    #[test]
    fn a_running_job_is_made_again_only_when_early_or_starved() {
        let ms = Duration::from_millis;
        assert!(restarts(ms(1), ms(1)), "early");
        assert!(restarts(ms(1), ms(500)), "early and starved");
        assert!(restarts(ms(20), ms(1000)), "starved at 2%");
        assert!(!restarts(ms(20), ms(25)), "at 80% of its core");
        assert!(!restarts(ms(3), ms(10)), "at 30% of its core");
        assert!(starved(ms(1), ms(10)));
        assert!(!starved(ms(5), ms(10)));
    }

    /// two threads' gates are their own: one thread's jobs wait in its
    /// gate, holding no worker, while another thread's go to the pool;
    /// another thread closing a gate never opens the first; a release
    /// returns once the held results have landed; and a gate whose thread
    /// ends lets its jobs go
    #[test]
    fn a_gate_holds_its_own_thread_s_jobs_without_a_worker() {
        let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
        assert_eq!(pool.start(), 2);
        hold_plans();
        let held = pool.submit(Lane::Now, |_| 1u8).unwrap();
        let ahead = pool.submit_again(Lane::Ahead, |_| 2u8).unwrap();
        assert_eq!(plans_held(), 2);
        let (other, stranded) = std::thread::spawn(move || {
            hold_plans();
            let stranded = pool.submit(Lane::Now, |_| 4u8).unwrap();
            drop_plan_gate();
            let free = pool.submit(Lane::Now, |_| 3u8).unwrap();
            let landed = free.wait(Duration::from_secs(10));
            hold_plans();
            let left = pool.submit(Lane::Now, |_| 5u8).unwrap();
            (
                landed.map(|l| matches!(l, Landed::Done(3))),
                (stranded, left),
            )
        })
        .join()
        .unwrap();
        assert_eq!(other, Some(true), "another thread's job ran past this gate");
        assert!(
            held.poll().is_none() && ahead.poll().is_none(),
            "still held"
        );
        ahead.urgent();
        assert!(
            ahead.wait(Duration::from_millis(50)).is_none(),
            "a wait does not open a gate"
        );
        assert_eq!(plans_held(), 2, "the other thread left this gate closed");
        assert_eq!(release_plans(Duration::from_secs(10)), 0);
        assert!(matches!(held.poll(), Some(Landed::Done(1))));
        assert!(matches!(ahead.poll(), Some(Landed::Done(2))));
        assert_eq!(plans_held(), 0);
        let free = pool.submit(Lane::Now, |_| 6u8).unwrap();
        assert!(matches!(
            free.wait(Duration::from_secs(10)),
            Some(Landed::Done(6))
        ));
        drop_plan_gate();
        let (removed, ended) = stranded;
        assert!(matches!(
            removed.wait(Duration::from_secs(10)),
            Some(Landed::Done(4))
        ));
        assert!(matches!(
            ended.wait(Duration::from_secs(10)),
            Some(Landed::Done(5))
        ));
    }

    /// pin the calling thread to two of the cores it may run on, which the
    /// threads it starts inherit; none where it may run on fewer
    #[cfg(target_os = "linux")]
    fn pin_to_two_cores() -> Option<()> {
        extern "C" {
            fn sched_getaffinity(pid: i32, size: usize, mask: *mut u8) -> i32;
            fn sched_setaffinity(pid: i32, size: usize, mask: *const u8) -> i32;
        }
        let mut mask = [0u8; 128];
        // SAFETY: libc calls on the calling thread with a mask of the size given
        if unsafe { sched_getaffinity(0, mask.len(), mask.as_mut_ptr()) } != 0 {
            return None;
        }
        let cores: Vec<usize> = (0..mask.len() * 8)
            .filter(|core| mask[core / 8] & (1 << (core % 8)) != 0)
            .take(2)
            .collect();
        if cores.len() < 2 {
            return None;
        }
        let mut pinned = [0u8; 128];
        for core in cores {
            pinned[core / 8] |= 1 << (core % 8);
        }
        // SAFETY: as above
        (unsafe { sched_setaffinity(0, pinned.len(), pinned.as_ptr()) } == 0).then_some(())
    }

    /// spin on this thread until it has used `cpu` of its core, checking
    /// for cancellation between steps
    #[cfg(target_os = "linux")]
    fn burn(cpu: Duration) {
        let clock = pool::cpu_clock().expect("a CPU clock");
        let from = pool::cpu_time(clock).expect("a CPU time");
        let mut x = 1u64;
        while pool::cpu_time(clock).expect("a CPU time") - from < cpu {
            for _ in 0..10_000 {
                x = std::hint::black_box(x.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1));
            }
            stop_if_cancelled();
        }
    }

    /// The jobs threads wait on under a CPU hog at normal priority on each
    /// of two cores, as a roboRIO's two cores under a busy JVM, get a fair
    /// share of a core: a plan asked for at once, a look-ahead plan waited
    /// on while the hogs starve its background worker, and a plan asked for
    /// while a bake keeps the background worker busy each burn `CPU`, and
    /// each gets at least a quarter of the CPU time the hog that got least
    /// had in the same wall time. A worker at nice 19 gets about 1.5% of it,
    /// whatever else loads the machine.
    #[cfg(target_os = "linux")]
    #[test]
    fn a_waited_plan_is_never_starved_by_busy_threads_at_normal_priority() {
        const CPU: Duration = Duration::from_millis(40);
        let shares = std::thread::spawn(move || {
            pin_to_two_cores()?;
            let pool: &'static pool::Pool = Box::leak(Box::new(pool::Pool::new(1, 1)));
            assert_eq!(pool.start(), 2);
            let stop = Arc::new(AtomicBool::new(false));
            let (clocks_tx, clocks) = mpsc::channel();
            let hogs: Vec<_> = (0..2)
                .map(|_| {
                    let stop = Arc::clone(&stop);
                    let clocks_tx = clocks_tx.clone();
                    std::thread::spawn(move || {
                        let _ = clocks_tx.send(pool::cpu_clock().expect("a CPU clock"));
                        while !stop.load(Ordering::Relaxed) {
                            std::hint::spin_loop();
                        }
                    })
                })
                .collect();
            let clocks: Vec<i32> = clocks.iter().take(2).collect();
            let hogged = || -> Vec<Duration> {
                clocks
                    .iter()
                    .map(|clock| pool::cpu_time(*clock).expect("a hog's CPU time"))
                    .collect()
            };
            // the share of a hog's CPU time the job's `CPU` was, over the
            // wall time from `began` to its landing
            let share = |ticket: Ticket<()>, began: Vec<Duration>| {
                match ticket.wait(Duration::from_secs(120)) {
                    Some(Landed::Done(())) => {}
                    other => panic!("the plan did not land: {other:?}"),
                }
                let least = hogged()
                    .iter()
                    .zip(&began)
                    .map(|(now, then)| now.saturating_sub(*then))
                    .min()
                    .expect("two hogs");
                CPU.as_secs_f64() / least.as_secs_f64().max(1e-9)
            };
            let began = hogged();
            let now = share(pool.submit(Lane::Now, |_| burn(CPU)).unwrap(), began);
            let ahead = pool.submit_again(Lane::Ahead, |_| burn(CPU)).unwrap();
            std::thread::sleep(Duration::from_millis(30));
            let began = hogged();
            ahead.urgent();
            let ahead = share(ahead, began);
            let baking = Arc::new(AtomicBool::new(true));
            let bakes = Arc::clone(&baking);
            let bake = pool
                .submit(Lane::Background, move |_| {
                    while bakes.load(Ordering::Relaxed) {
                        burn(Duration::from_millis(1));
                    }
                })
                .unwrap();
            std::thread::sleep(Duration::from_millis(30));
            let began = hogged();
            let beside = share(pool.submit(Lane::Now, |_| burn(CPU)).unwrap(), began);
            baking.store(false, Ordering::Relaxed);
            let _ = bake.wait_all();
            stop.store(true, Ordering::Relaxed);
            for hog in hogs {
                let _ = hog.join();
            }
            Some([now, ahead, beside])
        })
        .join()
        .expect("the test thread ran");
        let Some(shares) = shares else {
            eprintln!("skipped: fewer than two cores");
            return;
        };
        for (what, share) in ["at once", "waited on", "beside a bake"].iter().zip(shares) {
            assert!(
                share >= 0.25,
                "a plan {what} had {share:.3} of a hog's CPU time"
            );
        }
    }
}
