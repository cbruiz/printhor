//! The motion core (`with-motion-core`): the motion queue (the look-ahead chaining) and the
//! stepping run on the core dedicated to the motion (RP2040: core 1), with the stepper task and its
//! step ticker. The G-code parsing, the construction of the moves of a host, every other command, the
//! I/O, the heaters and the drivers stay on the main core.
//!
//! # Moves of a host: built on the main core, queued on the motion core
//!
//! A host sends a line once the previous one got its `ok`, so the lines are handled one after the
//! other: to overlap the work of both cores, each move is split between them. The main core parses a
//! `G0`/`G1` of a host (a non-blocking issuer) and builds its segment
//! (`MotionPlanner::build_move`: the kinematics, the speed, acceleration and jerk limits and the
//! rates), then hands it to the motion core and answers `ok`. The motion core queues it
//! (`MotionPlanner::schedule_built_move`: the throughput slowdown, the corner projections and the
//! look-ahead chaining) while the main core handles the next line.
//!
//! * The moves are committed when built: the last planned position (and the logical extruder
//!   position) advance then, so the next move is built from the end of this one, whether it is
//!   queued yet or not. The motion commands that compute their own start (arcs, Bézier curves,
//!   retraction, homing, probing, `G92`) run on the motion core and are awaited, so the position is
//!   up to date when the next move is built.
//! * One `ok` per line: the motion core queues a built move as a blocking issuer does (with the
//!   motion queue full it waits for a free slot, never deferring the answer), and its inbox (one
//!   command) is the flow control: while it is full, the next move is not accepted, so not answered.
//! * The same order as before: every command that does not run on the motion core waits first for
//!   the built moves to be queued ([barrier]), so a setting change (`M204`...), a report (`M114`) or
//!   a wait (`M400`) acts after the moves sent before it. Not a stop (`M410`, `M112`): it acts at
//!   once, and the moves built before it, answered and not queued yet (one waiting for a slot, one
//!   in the inbox), are discarded as the queued ones (each keeps the aborts counted when its command
//!   began, see `BuiltMove`). The errors of a move (homing required, printer halted...) are found
//!   when it is built, before its `ok`. A built move can only fail when queued on an internal
//!   error, reported then with its `Error:` line.
//!
//! The other motion commands (and every command of a blocking issuer, such as a print job) run on
//! the motion core and their result is awaited ([execute]): their answers do not change.
//!
//! The callers hand their work over in turns, in the order they asked for it ([CALLER]): the moves
//! of a host during a print job alternate with the job's for the slots of the queue, as without the
//! motion core.
use crate::hwa;
use crate::processing::{CodeExecutionResult, CodeExecutionSuccess, GCodeCmd, GCodeProcessor, GCodeValue};
use core::cell::Cell;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::semaphore::{FairSemaphore, Semaphore, SemaphoreReleaser};
use embassy_sync::signal::Signal;
use hwa::CommChannel;
use hwa::controllers::motion_control::BuiltMove;

/// The work handed to the motion core
enum Work {
    /// A motion command to execute there, whose result is awaited (paired by `id`)
    Command { id: u32, gc: GCodeCmd, blocking: bool },
    /// A move built by the main core, already answered: to queue (`gc` for an error report)
    Built { gc: GCodeCmd, built: BuiltMove },
}

struct Request {
    channel: CommChannel,
    work: Work,
}

/// The inbox of the motion core: one request (the flow control of the built moves)
static REQUESTS: Channel<CriticalSectionRawMutex, Request, 1> = Channel::new();
static RESULTS: Channel<CriticalSectionRawMutex, (u32, CodeExecutionResult), 1> = Channel::new();
/// The callers that may wait for their turn at once: the control task (the hosts), the print job and
/// the integration scenarios
const CALLERS: usize = 4;
/// The callers take turns to hand their work over, in the order they asked for it (FIFO).
///
/// Not a mutex: a print job holds the turn while its move waits for a slot of the full queue, and
/// would take it again with its next line (in the same poll) before the control task ran, so the
/// moves of a host (Pronterface during a job) waited for the whole job. The built moves take it too:
/// otherwise both would wait at once to send to the inbox, whose single waker would have them wake
/// each other in a loop (the main core busy) while the motion core waits for a slot
static CALLER: FairSemaphore<CriticalSectionRawMutex, CALLERS> = FairSemaphore::new(1);
/// The id of the last command awaited, its result paired by it (changed with the turn held)
static LAST_ID: critical_section::Mutex<Cell<u32>> = critical_section::Mutex::new(Cell::new(0));
/// Built moves accepted and not yet queued
static PENDING: critical_section::Mutex<Cell<u32>> = critical_section::Mutex::new(Cell::new(0));
/// Signaled when the last built move is queued
static DRAINED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Waits for the turn of a caller (see [CALLER])
async fn turn() -> SemaphoreReleaser<'static, FairSemaphore<CriticalSectionRawMutex, CALLERS>> {
    loop {
        match CALLER.acquire(1).await {
            Ok(turn) => return turn,
            // More callers waiting than expected: it asks again
            Err(_) => embassy_time::Timer::after(embassy_time::Duration::from_millis(1)).await,
        }
    }
}

/// Changes the count of built moves pending by `delta`: the new count
fn pending_add(delta: i32) -> u32 {
    critical_section::with(|cs| {
        let count = PENDING.borrow(cs);
        let new = (count.get() as i32 + delta).max(0) as u32;
        count.set(new);
        new
    })
}

/// Whether the command is built on the main core and queued on the motion core: a move of a
/// non-blocking issuer (a host, see the module doc)
pub fn builds_on_main_core(value: &GCodeValue, blocking: bool) -> bool {
    // With the bed leveling applied a move may be split (it would be several segments): planned on
    // the motion core as the arcs
    #[cfg(feature = "with-mesh-leveling")]
    if crate::hwa::controllers::motion_control::bed_mesh::is_active() {
        return false;
    }
    !blocking && matches!(value, GCodeValue::G0(_) | GCodeValue::G1(_))
}

/// Whether the command runs on the motion core: the other ones that plan motion or drive the motors
pub fn runs_on_motion_core(value: &GCodeValue) -> bool {
    match value {
        GCodeValue::G0(_)
        | GCodeValue::G1(_)
        | GCodeValue::G4(_)
        | GCodeValue::G28(_)
        | GCodeValue::G92(_) => true,
        #[cfg(feature = "with-firmware-retraction")]
        GCodeValue::G10 | GCodeValue::G11 => true,
        #[cfg(feature = "with-arcs")]
        GCodeValue::G2(_) | GCodeValue::G3(_) => true,
        #[cfg(feature = "with-beziers")]
        GCodeValue::G5(_) => true,
        #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
        GCodeValue::G30(_) => true,
        #[cfg(feature = "with-mesh-leveling")]
        GCodeValue::G29 => true,
        _ => false,
    }
}

/// Hands a built move over to the motion core: answered (QUEUED) as soon as it is accepted. With a
/// print job running, its turn comes after the job's command waiting for a slot (see [CALLER]): the
/// move enters the inbox while the motion core queues the job's, and they take turns for the slots,
/// as without the motion core
pub async fn queue_built_move(channel: CommChannel, gc: &GCodeCmd, built: BuiltMove) -> CodeExecutionResult {
    let _turn = turn().await;
    pending_add(1);
    REQUESTS
        .send(Request {
            channel,
            work: Work::Built { gc: gc.clone(), built },
        })
        .await;
    Ok(CodeExecutionSuccess::QUEUED)
}

/// Executes a motion command on the motion core and returns its result
pub async fn execute(channel: CommChannel, gc: &GCodeCmd, blocking: bool) -> CodeExecutionResult {
    let _turn = turn().await;
    let id = critical_section::with(|cs| {
        let last_id = LAST_ID.borrow(cs);
        last_id.set(last_id.get().wrapping_add(1));
        last_id.get()
    });
    REQUESTS
        .send(Request {
            channel,
            work: Work::Command { id, gc: gc.clone(), blocking },
        })
        .await;
    loop {
        let (result_id, result) = RESULTS.receive().await;
        // Otherwise, the late result of a command whose caller stopped waiting: dropped
        if result_id == id {
            return result;
        }
    }
}

/// Waits until the built moves accepted so far are queued: every command that does not run on the
/// motion core is executed after it, in the order the host sent them (see the module doc)
pub async fn barrier() {
    while pending_add(0) > 0 {
        // The signal is the fast path; the period only covers a missed one (several waiters)
        let _ = embassy_time::with_timeout(embassy_time::Duration::from_millis(5), DRAINED.wait()).await;
    }
}

/// Runs the motion commands and queues the built moves, on the motion core (spawned there, with
/// the stepper task)
#[embassy_executor::task(pool_size = 1)]
pub async fn task_motion_core(mut processor: GCodeProcessor) -> ! {
    hwa::info!("[task_motion_core] Started");
    loop {
        let request = REQUESTS.receive().await;
        match request.work {
            Work::Command { id, gc, blocking } => {
                let result = processor.execute_here(request.channel, &gc, blocking).await;
                RESULTS.send((id, result)).await;
            }
            Work::Built { gc, built } => {
                // Blocking: with the queue full it waits for a slot (its `ok` was already sent)
                let result = processor
                    .motion_planner
                    .schedule_built_move(request.channel, built, true, &processor.event_bus, gc.order_num, gc.line_tag)
                    .await;
                match &result {
                    Ok(CodeExecutionSuccess::DEFERRED(_)) => {
                        hwa::error!("[task_motion_core] A built move was deferred");
                    }
                    Ok(_) => {}
                    Err(e) => {
                        crate::tasks::task_control::write_error(&mut processor, request.channel, &gc, e).await;
                    }
                }
                if pending_add(-1) == 0 {
                    DRAINED.signal(());
                }
            }
        }
        // The executor of the motion core is cooperative: with the inbox always full (a host
        // streaming moves), receiving does not wait, and queueing back to back would starve the
        // stepper task until the step queue ran dry (ticker stalls). It gets its turn after each
        // request
        embassy_futures::yield_now().await;
    }
}
