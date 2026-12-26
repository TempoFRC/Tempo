// Saving before the app goes away: a closed window, or a restart into an
// update.
//
// The page writes an edit 0.6 s after it settles and queues its workspace
// files one after another (web/src/workspace/persist.ts). A webview that is
// destroyed runs neither the timer nor the queue, and the next start reads
// the files, so an app that ended right after an edit would lose it. The
// shell sends the page SAVE_EVENT with a request id and waits for
// `finish_save` with that id (web/src/platform/saveRequest.ts), at most
// ANSWER_WINDOW. A close request for the main window is held for that wait,
// and a window asked to close a second time closes at once.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::Sender;
use std::sync::Mutex;
use std::time::Duration;

use tauri::{Emitter as _, Manager as _};

pub(crate) const SAVE_EVENT: &str = "tempo://save-requested";
const ANSWER_WINDOW: Duration = Duration::from_secs(3);

/// Whether the main window has been asked to close and waits for the page.
#[derive(Default)]
pub(crate) struct PendingClose(AtomicBool);

/// The save requests the page has not answered yet, by id.
#[derive(Default)]
pub(crate) struct PageSaves {
    next: AtomicU64,
    waiting: Mutex<HashMap<u64, Sender<()>>>,
}

impl PageSaves {
    fn waiting(&self) -> std::sync::MutexGuard<'_, HashMap<u64, Sender<()>>> {
        self.waiting
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// The page answered request `id`.
    fn answer(&self, id: u64) {
        if let Some(waiter) = self.waiting().remove(&id) {
            let _ = waiter.send(());
        }
    }
}

/// Ask the page to write what it holds, and wait until it answers or
/// `answer_window` has passed.
fn page_saved_within<R: tauri::Runtime>(app: &tauri::AppHandle<R>, answer_window: Duration) {
    let saves = app.state::<PageSaves>();
    let id = saves.next.fetch_add(1, Ordering::SeqCst);
    let (answered, answer) = std::sync::mpsc::channel();
    saves.waiting().insert(id, answered);
    if app.emit_to("main", SAVE_EVENT, id).is_ok() {
        let _ = answer.recv_timeout(answer_window);
    }
    saves.waiting().remove(&id);
}

/// Ask the page to write what it holds, and wait for its answer, at most
/// ANSWER_WINDOW. The updater calls this before a step that ends the app.
pub(crate) async fn page_saved<R: tauri::Runtime>(app: &tauri::AppHandle<R>) {
    let app = app.clone();
    let _ =
        tauri::async_runtime::spawn_blocking(move || page_saved_within(&app, ANSWER_WINDOW)).await;
}

/// Ask the page to save before `window` closes. True when the close request
/// is held for the page's answer, false when the window closes now.
pub(crate) fn hold<R: tauri::Runtime>(window: &tauri::Window<R>) -> bool {
    hold_for(window, ANSWER_WINDOW)
}

fn hold_for<R: tauri::Runtime>(window: &tauri::Window<R>, answer_window: Duration) -> bool {
    if window.label() != "main" {
        return false;
    }
    if window
        .state::<PendingClose>()
        .0
        .swap(true, Ordering::SeqCst)
    {
        return false;
    }
    let window = window.clone();
    std::thread::spawn(move || {
        page_saved_within(window.app_handle(), answer_window);
        let _ = window.destroy();
    });
    true
}

/// The page's answer to SAVE_EVENT: everything it held when request `id`
/// arrived is written.
#[tauri::command]
pub(crate) fn finish_save(saves: tauri::State<'_, PageSaves>, id: u64) {
    saves.answer(id);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicUsize;
    use std::sync::Arc;
    use std::time::Instant;
    use tauri::Listener as _;

    fn app() -> tauri::App<tauri::test::MockRuntime> {
        tauri::test::mock_builder()
            .manage(PendingClose::default())
            .manage(PageSaves::default())
            .build(tauri::generate_context!())
            .unwrap()
    }

    fn window(
        app: &tauri::App<tauri::test::MockRuntime>,
        label: &str,
    ) -> tauri::Window<tauri::test::MockRuntime> {
        let view = tauri::WebviewWindowBuilder::new(app, label, Default::default())
            .build()
            .unwrap();
        view.as_ref().window()
    }

    /// A page that answers every save request with the id `answer` makes of
    /// the request's own.
    fn page(
        app: &tauri::App<tauri::test::MockRuntime>,
        answer: impl Fn(u64) -> u64 + Send + 'static,
    ) {
        let handle = app.handle().clone();
        app.listen_any(SAVE_EVENT, move |event| {
            let id: u64 = event.payload().parse().unwrap();
            handle.state::<PageSaves>().answer(answer(id));
        });
    }

    #[test]
    fn the_wait_ends_when_the_page_answers_the_request() {
        let app = app();
        window(&app, "main");
        page(&app, |id| id);
        let asked = Instant::now();
        page_saved_within(app.handle(), Duration::from_secs(60));
        assert!(asked.elapsed() < Duration::from_secs(30));
        assert!(app.state::<PageSaves>().waiting().is_empty());
    }

    #[test]
    fn a_page_that_does_not_answer_is_waited_for_only_so_long() {
        let app = app();
        window(&app, "main");
        let window = Duration::from_millis(150);
        let asked = Instant::now();
        page_saved_within(app.handle(), window);
        assert!(asked.elapsed() >= window);
        // an answer to another request ends no wait.
        page(&app, |id| id + 1000);
        let asked = Instant::now();
        page_saved_within(app.handle(), window);
        assert!(asked.elapsed() >= window);
        assert!(app.state::<PageSaves>().waiting().is_empty());
    }

    #[test]
    fn a_close_request_waits_for_the_page_and_a_second_one_closes() {
        let app = app();
        let main = window(&app, "main");
        let asked = Arc::new(AtomicUsize::new(0));
        let heard = asked.clone();
        app.listen_any(SAVE_EVENT, move |_| {
            heard.fetch_add(1, Ordering::SeqCst);
        });
        assert!(hold_for(&main, Duration::from_secs(60)));
        let waited = Instant::now();
        while asked.load(Ordering::SeqCst) == 0 && waited.elapsed() < Duration::from_secs(10) {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(asked.load(Ordering::SeqCst), 1);
        assert!(!hold_for(&main, Duration::from_secs(60)));
        assert_eq!(asked.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn only_the_main_window_waits_for_the_page() {
        let app = app();
        let other = window(&app, "secondary");
        assert!(!hold_for(&other, Duration::from_secs(60)));
        assert!(!app.state::<PendingClose>().0.load(Ordering::SeqCst));
    }
}
