//! Approval for motions. The answer comes only from the controlling terminal
//! (`/dev/tty`), never from stdin, a script or the model. Each prompt shows a
//! new four-digit code, so nothing typed before the prompt can approve it.
//! Without a terminal every motion is refused. Approval is off only when the
//! caller says so explicitly (`--no-approval`); even then, clearing a robot
//! fault is refused unless a person approves it on the terminal.

use std::fs::{File, OpenOptions};
use std::io::{IsTerminal, Read, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::path::PathBuf;

use tokio::io::unix::AsyncFd;

pub enum Approver {
    Off,
    Terminal { path: PathBuf, code: fn() -> String },
}

#[cfg(target_os = "linux")]
const O_NONBLOCK: i32 = 0o4000;
#[cfg(not(target_os = "linux"))]
const O_NONBLOCK: i32 = 0x0004;

impl Approver {
    pub fn terminal() -> Self {
        Approver::Terminal {
            path: "/dev/tty".into(),
            code: fresh_code,
        }
    }

    /// True only if the person typed this prompt's code on the terminal.
    /// Dropping the future (the person spoke, the turn was abandoned)
    /// withdraws the request.
    pub async fn approve(&self, what: &str) -> bool {
        match self {
            Approver::Off => true,
            Approver::Terminal { path, code } => ask(path, &code(), what).await.unwrap_or(false),
        }
    }

    /// Like `approve`, but `--no-approval` does not waive it: clearing a robot
    /// fault always needs a person at the terminal.
    pub async fn approve_recovery(&self, what: &str) -> bool {
        match self {
            Approver::Off => false,
            Approver::Terminal { .. } => self.approve(what).await,
        }
    }
}

async fn ask(path: &PathBuf, code: &str, what: &str) -> Option<bool> {
    // A fresh open per prompt, non-blocking so that dropping this future
    // leaves no reader behind that could eat a later answer.
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(O_NONBLOCK)
        .open(path)
        .ok()?;
    if !file.is_terminal() {
        return None;
    }
    // SAFETY: `file` owns its descriptor and nothing else closes or replaces it
    // while the AsyncFd holds it.
    let mut tty = unsafe { AsyncFd::register(file) }.ok()?;
    drain(&mut tty);
    let prompt = format!(
        "\nEfferent wants to:\n{what}Type {code} and press Enter to allow, anything else to refuse: "
    );
    tty.get_mut().write_all(prompt.as_bytes()).ok()?;
    let line = read_line(&mut tty).await?;
    Some(line.trim() == code)
}

/// Discard anything typed before the prompt appeared.
fn drain(tty: &mut AsyncFd<File>) {
    let mut buf = [0u8; 256];
    while matches!(tty.get_mut().read(&mut buf), Ok(n) if n > 0) {}
}

async fn read_line(tty: &mut AsyncFd<File>) -> Option<String> {
    let mut line = Vec::new();
    let mut buf = [0u8; 64];
    loop {
        let mut ready = tty.readable_mut().await.ok()?;
        match ready.try_io(|fd| fd.get_mut().read(&mut buf)) {
            Ok(Ok(0)) => return Some(String::from_utf8_lossy(&line).into()),
            Ok(Ok(n)) => {
                line.extend_from_slice(&buf[..n]);
                if line.contains(&b'\n') || line.len() > 64 {
                    return Some(String::from_utf8_lossy(&line).into());
                }
            }
            Ok(Err(_)) => return None,
            Err(_would_block) => continue,
        }
    }
}

fn fresh_code() -> String {
    let mut bytes = [0u8; 4];
    let seed = File::open("/dev/urandom").and_then(|mut f| f.read_exact(&mut bytes));
    let n = match seed {
        Ok(()) => u32::from_le_bytes(bytes),
        Err(_) => std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.subsec_nanos()),
    };
    format!("{}", 1000 + n % 9000)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn a_file_or_pipe_holding_the_code_cannot_approve() {
        // Same as stdin redirected from a file: the code is there, but it is
        // not a terminal, so the motion is refused.
        let path = std::env::temp_dir().join(format!("efferent-approve-{}", std::process::id()));
        std::fs::write(&path, "1234\n").unwrap();
        let approver = Approver::Terminal {
            path: path.clone(),
            code: || "1234".into(),
        };
        assert!(!approver.approve("pick apple\n").await);
        std::fs::remove_file(path).unwrap();
    }

    #[tokio::test]
    async fn no_terminal_means_refused() {
        for path in ["/dev/null", "/nonexistent/tty"] {
            let approver = Approver::Terminal {
                path: path.into(),
                code: || "1234".into(),
            };
            assert!(!approver.approve("pick apple\n").await, "{path}");
        }
    }

    #[test]
    fn codes_are_four_digits() {
        for _ in 0..50 {
            let c = fresh_code();
            assert!(c.len() == 4 && c.bytes().all(|b| b.is_ascii_digit()), "{c}");
        }
    }
}
