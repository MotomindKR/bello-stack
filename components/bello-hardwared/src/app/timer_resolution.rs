/// Holds the Windows system timer at 1 ms. Its default ~15.6 ms tick makes
/// timed waits overshoot control periods and trips the TX silence watchdog.
pub(super) struct TimerResolution {
    #[cfg(windows)]
    raised: bool,
}

impl TimerResolution {
    pub(super) fn raise() -> Self {
        Self {
            #[cfg(windows)]
            raised: {
                // SAFETY: timeBeginPeriod has no memory-safety preconditions.
                let raised = unsafe { windows_sys::Win32::Media::timeBeginPeriod(1) } == 0;
                if !raised {
                    tracing::warn!("could not raise the Windows timer resolution to 1 ms");
                }
                raised
            },
        }
    }
}

#[cfg(windows)]
impl Drop for TimerResolution {
    fn drop(&mut self) {
        if self.raised {
            // SAFETY: pairs with the successful timeBeginPeriod call in raise.
            unsafe { windows_sys::Win32::Media::timeEndPeriod(1) };
        }
    }
}
