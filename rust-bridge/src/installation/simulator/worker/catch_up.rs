//! Give the simulation thread one extra priority level while it catches up.
use serde_json::{json, Value};
use std::{
    marker::PhantomData,
    rc::Rc,
    time::{Duration, Instant},
};

#[cfg(windows)]
fn change(raise: bool) -> bool {
    use windows_sys::Win32::System::Threading::{
        GetCurrentProcess, GetCurrentThread, GetPriorityClass, GetThreadPriority,
        SetThreadPriority, NORMAL_PRIORITY_CLASS, THREAD_PRIORITY_ABOVE_NORMAL,
        THREAD_PRIORITY_NORMAL,
    };
    let (normal, higher) = (THREAD_PRIORITY_NORMAL, THREAD_PRIORITY_ABOVE_NORMAL);
    let (from, to) = if raise {
        (normal, higher)
    } else {
        (higher, normal)
    };
    // SAFETY: The pseudo-handles refer to this process and this thread only.
    // Do not change a custom priority. Do not call CloseHandle on these handles.
    unsafe {
        let current = GetCurrentThread();
        (!raise || GetPriorityClass(GetCurrentProcess()) == NORMAL_PRIORITY_CLASS)
            && GetThreadPriority(current) == from
            && SetThreadPriority(current, to) != 0
    }
}

#[cfg(not(windows))]
fn change(_: bool) -> bool {
    false
}

pub(super) struct Worker {
    active: bool,
    disabled: bool,
    count: u64,
    recovered: Option<Instant>,
    set: fn(bool) -> bool,
    // The pseudo-handle in change() always selects the calling thread.
    owner: PhantomData<Rc<()>>,
}

impl Default for Worker {
    fn default() -> Self {
        Self {
            active: false,
            disabled: !cfg!(windows),
            count: 0,
            recovered: None,
            set: change,
            owner: PhantomData,
        }
    }
}

impl Worker {
    pub(super) fn update(&mut self, now: Instant, lag_ms: f64, connected: bool) {
        if self.disabled {
            return;
        }
        if !self.active {
            if connected && lag_ms >= 100. {
                self.active = (self.set)(true);
                self.disabled = !self.active;
                self.count += u64::from(self.active);
            }
            return;
        }
        if !connected {
            self.restore();
        } else if lag_ms > 25. {
            self.recovered = None;
        } else if now.duration_since(*self.recovered.get_or_insert(now)) >= Duration::from_secs(2) {
            self.restore();
        }
    }

    fn restore(&mut self) {
        self.recovered = None;
        if (self.set)(false) {
            self.active = false;
        } else {
            self.disabled = true;
        }
    }

    pub(super) fn status(&self) -> Value {
        json!({"restorePending":self.active, "disabled":self.disabled, "raises":self.count})
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if self.active {
            self.restore();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;

    thread_local! {
        static CALLS: RefCell<Vec<bool>> = const {RefCell::new(Vec::new())};
    }

    fn worker() -> Worker {
        CALLS.with(|c| c.borrow_mut().clear());
        Worker {
            disabled: false,
            set: |up| {
                CALLS.with(|c| c.borrow_mut().push(up));
                true
            },
            ..Worker::default()
        }
    }

    #[test]
    fn require_a_delay_and_two_seconds_of_recovery() {
        let mut w = worker();
        let now = Instant::now();
        w.update(now, 120., false);
        w.update(now, 99., true);
        assert_eq!(w.count, 0);
        w.update(now, 100., true);
        w.update(now, 25., true);
        w.update(now + Duration::from_secs(1), 26., true);
        w.update(now + Duration::from_secs(2), 2., true);
        w.update(now + Duration::from_millis(3999), 2., true);
        assert!(w.active);
        w.update(now + Duration::from_secs(4), 2., true);
        assert!(!w.active);
        drop(w);
        CALLS.with(|c| assert_eq!(*c.borrow(), [true, false]));
    }

    #[test]
    fn restore_on_disconnect_and_early_return() {
        let now = Instant::now();
        let mut w = worker();
        w.update(now, 120., true);
        w.update(now, 120., false);
        assert!(!w.active);
        w.update(now, 120., true);
        assert_eq!(w.count, 2);
        drop(w);
        CALLS.with(|c| assert_eq!(*c.borrow(), [true, false, true, false]));
    }

    #[test]
    fn retry_a_failed_restore_only_at_exit() {
        let mut w = worker();
        w.set = |up| {
            CALLS.with(|c| c.borrow_mut().push(up));
            up
        };
        let now = Instant::now();
        w.update(now, 100., true);
        w.update(now, 0., false);
        assert!(w.disabled && w.active);
        w.update(now, 100., true);
        w.update(now, 0., false);
        drop(w);
        CALLS.with(|c| assert_eq!(*c.borrow(), [true, false, false]));
    }

    #[test]
    fn leave_a_custom_priority_alone() {
        let mut w = worker();
        w.set = |up| {
            CALLS.with(|c| c.borrow_mut().push(up));
            false
        };
        for _ in 0..3 {
            w.update(Instant::now(), 500., true);
        }
        assert!(w.disabled && !w.active);
        drop(w);
        CALLS.with(|c| assert_eq!(*c.borrow(), [true]));
    }
}
