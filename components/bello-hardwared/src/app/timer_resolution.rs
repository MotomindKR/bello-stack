/// Holds the Windows system timer at 1 ms. Its default ~15.6 ms tick makes
/// timed waits overshoot control periods and trips the TX silence watchdog.
pub(super) struct TimerResolution;

impl TimerResolution {
    pub(super) fn raise() -> Self {
        #[cfg(windows)]
        // SAFETY: timeBeginPeriod has no memory-safety preconditions.
        if unsafe { windows_sys::Win32::Media::timeBeginPeriod(1) } != 0 {
            tracing::warn!("could not raise the Windows timer resolution to 1 ms");
        }
        Self
    }
}

#[cfg(windows)]
impl Drop for TimerResolution {
    fn drop(&mut self) {
        // SAFETY: pairs with the timeBeginPeriod call in raise.
        unsafe { windows_sys::Win32::Media::timeEndPeriod(1) };
    }
}
