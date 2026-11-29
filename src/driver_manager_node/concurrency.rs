use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};

/// A named thread that runs until its handle is dropped.
///
/// `body` is handed the flag it must poll and return on; dropping the handle clears the flag
/// and joins, so whatever the body owns (a socket, publishers) is closed by the time the drop
/// returns. A body that blocks must wake often enough to see the flag (`udp::RECV_TIMEOUT`).
///
/// rclrs installs no SIGINT handler, so on Ctrl-C the process ends without any of this
/// running; it matters when the node is torn down in an orderly way (an error out of `spin`,
/// a failed construction, a test).
pub struct BackgroundThread {
    running: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl BackgroundThread {
    pub fn spawn(name: &str, body: impl FnOnce(&AtomicBool) + Send + 'static) -> io::Result<Self> {
        let running = Arc::new(AtomicBool::new(true));
        let handle = thread::Builder::new().name(name.into()).spawn({
            let running = Arc::clone(&running);
            move || body(&running)
        })?;
        Ok(Self {
            running,
            handle: Some(handle),
        })
    }
}

impl Drop for BackgroundThread {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

/// Locks through a poisoned mutex. Everything this node keeps behind one is plain state another
/// thread can go on with (counters, the newest cmd_vel, a publish order), and a panic elsewhere
/// must not take the command path or the status table down with it.
pub fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}
