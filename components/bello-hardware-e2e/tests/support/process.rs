use std::ffi::{OsStr, OsString};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};

use anyhow::{Context, Result, bail};
#[cfg(unix)]
use nix::{
    sys::signal::{Signal, kill},
    unistd::Pid,
};

pub struct ManagedProcess {
    name: &'static str,
    executable: PathBuf,
    arguments: Vec<OsString>,
    child: Option<Child>,
    #[cfg(unix)]
    suspended: bool,
}

impl ManagedProcess {
    pub fn spawn(
        name: &'static str,
        executable: impl AsRef<Path>,
        arguments: impl IntoIterator<Item = impl AsRef<OsStr>>,
    ) -> Result<Self> {
        let mut process = Self {
            name,
            executable: executable.as_ref().to_owned(),
            arguments: arguments
                .into_iter()
                .map(|argument| argument.as_ref().to_owned())
                .collect(),
            child: None,
            #[cfg(unix)]
            suspended: false,
        };
        process.restart()?;
        Ok(process)
    }

    pub fn ensure_running(&mut self) -> Result<()> {
        let child = self
            .child
            .as_mut()
            .with_context(|| format!("{} is not running", self.name))?;
        if let Some(status) = child
            .try_wait()
            .with_context(|| format!("checking {} process", self.name))?
        {
            self.child = None;
            bail!("{} exited early with {status}", self.name);
        }
        Ok(())
    }

    pub fn pid(&self) -> Result<u32> {
        self.child
            .as_ref()
            .map(std::process::Child::id)
            .with_context(|| format!("{} is not running", self.name))
    }

    pub fn restart(&mut self) -> Result<()> {
        self.stop();
        let child = Command::new(&self.executable)
            .args(&self.arguments)
            .stdin(Stdio::null())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit())
            .spawn()
            .with_context(|| {
                format!("starting {} from {}", self.name, self.executable.display())
            })?;
        self.child = Some(child);
        Ok(())
    }

    #[cfg(unix)]
    pub fn suspend(&mut self) -> Result<()> {
        self.ensure_running()?;
        let child = self.child.as_ref().expect("checked running child");
        kill(Pid::from_raw(child.id() as i32), Signal::SIGSTOP)
            .with_context(|| format!("suspending {} process", self.name))?;
        self.suspended = true;
        Ok(())
    }

    #[cfg(unix)]
    pub fn resume(&mut self) -> Result<()> {
        self.ensure_running()?;
        let child = self.child.as_ref().expect("checked running child");
        kill(Pid::from_raw(child.id() as i32), Signal::SIGCONT)
            .with_context(|| format!("resuming {} process", self.name))?;
        self.suspended = false;
        Ok(())
    }

    #[cfg(unix)]
    pub fn interrupt(&mut self) -> Result<()> {
        self.ensure_running()?;
        if self.suspended {
            let child = self.child.as_ref().expect("checked running child");
            kill(Pid::from_raw(child.id() as i32), Signal::SIGCONT)
                .with_context(|| format!("resuming {} process for shutdown", self.name))?;
            self.suspended = false;
        }
        let child = self.child.as_ref().expect("checked running child");
        kill(Pid::from_raw(child.id() as i32), Signal::SIGINT)
            .with_context(|| format!("interrupting {} process", self.name))
    }

    pub fn stop(&mut self) {
        #[cfg(unix)]
        let suspended = std::mem::take(&mut self.suspended);
        let Some(mut child) = self.child.take() else {
            return;
        };
        #[cfg(unix)]
        {
            use std::time::{Duration, Instant};

            if matches!(child.try_wait(), Ok(Some(_))) {
                return;
            }
            let pid = Pid::from_raw(child.id() as i32);
            if suspended {
                let _ = kill(pid, Signal::SIGCONT);
            }
            let _ = kill(pid, Signal::SIGINT);
            // Allow the daemon to drain gRPC before escalating to SIGKILL.
            let deadline = Instant::now() + Duration::from_secs(3);
            while Instant::now() < deadline {
                match child.try_wait() {
                    Ok(Some(_)) => return,
                    Ok(None) => std::thread::sleep(Duration::from_millis(10)),
                    Err(_) => break,
                }
            }
        }
        let _ = child.kill();
        let _ = child.wait();
    }
}

impl Drop for ManagedProcess {
    fn drop(&mut self) {
        self.stop();
    }
}
