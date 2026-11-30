pub mod config;
#[cfg(unix)]
pub mod socket;
/// Recommended WatchFrames client receive limit for the largest supported camera.
pub const MAX_FRAME_MESSAGE_BYTES: usize = 32 * 1024 * 1024;

#[cfg(all(unix, feature = "sim-pipe"))]
pub mod sim_pipe;
#[cfg(unix)]
pub fn monotonic_ns() -> u64 {
    let mut time = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // CLOCK_MONOTONIC is common to all local source, recorder and controller processes.
    assert_eq!(
        unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut time) },
        0
    );
    time.tv_sec as u64 * 1_000_000_000 + time.tv_nsec as u64
}
