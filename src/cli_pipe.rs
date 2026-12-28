//! `--pipe NAME`: the official progress pipe (cli_pipe.cpp), on Linux only as in the official command lines.
//!
//! The run opens a pipe the caller made and reads, and writes one JSON line for each step:
//! `{"message":"...","plate_count":N,"plate_index":N,"plate_percent":P,"total_percent":T}`, with `warning` in place of `message`
//! for a slicing warning. A pipe nobody opens within a second is left unused. A thread writes, the latest step alone when
//! several come before it has.

use serde_json::json;
use std::io::Write;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

/// `PIPE_BUFFER_SIZE` of the official command lines.
const PIPE_BUFFER_SIZE: usize = 512;

#[derive(Default)]
struct State {
    plate_count: i32,
    plate_index: i32,
    progress: i32,
    total_progress: i32,
    message: String,
    /// -1 for a step of the progress.
    warning_step: i32,
    exit: bool,
    data_ready: bool,
}

/// `cli_callback_mgr_t`: the writer of one run.
pub struct Pipe {
    state: Arc<(Mutex<State>, Condvar)>,
    writer: Option<std::thread::JoinHandle<()>>,
}

/// Lines 62-103 `notify`, its text: the record and its newline within 511 bytes, a longer message cut at a character.
fn record(state: &State) -> String {
    let key = if state.warning_step >= 0 { "warning" } else { "message" };
    let mut text = state.message.as_str();
    loop {
        let mut line = libslic3r::app_slice::json_dump(&json!({
            "plate_index": state.plate_index, "plate_count": state.plate_count, "plate_percent": state.progress, "total_percent": state.total_progress, key: text,
        }));
        if line.len() + 1 < PIPE_BUFFER_SIZE || text.is_empty() {
            line.push('\n');
            return line;
        }
        let cut = (line.len() + 1 - (PIPE_BUFFER_SIZE - 1)).clamp(1, text.len());
        let mut keep = text.len() - cut;
        while !text.is_char_boundary(keep) {
            keep -= 1;
        }
        text = &text[..keep];
    }
}

/// Lines 157-176: opens the pipe for writing without waiting, 50 times 20 ms apart.
#[cfg(unix)]
fn open(name: &str) -> Option<std::fs::File> {
    use std::os::unix::fs::OpenOptionsExt;
    // O_NONBLOCK of <fcntl.h>.
    let nonblock = if cfg!(target_os = "linux") { 0o4000 } else { 0x0004 };
    for attempt in 0..50 {
        if attempt > 0 {
            std::thread::sleep(Duration::from_millis(20));
        }
        if let Ok(file) = std::fs::OpenOptions::new().write(true).custom_flags(nonblock).open(name) {
            return Some(file);
        }
    }
    None
}

#[cfg(not(unix))]
fn open(_name: &str) -> Option<std::fs::File> {
    None
}

impl Pipe {
    /// `start`: `None` for a pipe nobody reads, and the run goes on without it. A reader that goes away ends no run: the
    /// Rust runtime ignores SIGPIPE.
    pub fn start(name: &str) -> Option<Self> {
        let mut file = open(name)?;
        let state = Arc::new((Mutex::new(State { warning_step: -1, ..State::default() }), Condvar::new()));
        let of_writer = Arc::clone(&state);
        let writer = std::thread::spawn(move || {
            let (state, changed) = &*of_writer;
            std::thread::sleep(Duration::from_millis(20));
            loop {
                let mut now = changed.wait_while(state.lock().unwrap_or_else(|e| e.into_inner()), |now| !now.data_ready && !now.exit).unwrap_or_else(|e| e.into_inner());
                if now.data_ready {
                    let _ = file.write(record(&now).as_bytes());
                    now.data_ready = false;
                }
                if now.exit {
                    return;
                }
            }
        });
        Some(Self { state, writer: Some(writer) })
    }

    fn change(&self, change: impl FnOnce(&mut State)) {
        change(&mut self.state.0.lock().unwrap_or_else(|e| e.into_inner()));
        self.state.1.notify_one();
    }

    /// `set_plate_info`: the plate now sliced, from 1 (0 after the plates), and how many the run slices.
    pub fn set_plate_info(&self, index: i32, count: i32) {
        self.change(|state| (state.plate_index, state.plate_count, state.progress) = (index, count, 0));
    }

    /// Lines 126-155 `update`: one step, or a warning when `warning_step` is not -1. A step that was passed says nothing.
    pub fn update(&self, percent: i32, message: &str, warning_step: i32) {
        self.change(|state| {
            if state.progress >= percent && warning_step == -1 {
                return;
            }
            if warning_step == -1 {
                state.progress = percent;
                let (index, count) = (state.plate_index, state.plate_count);
                let total = if index < 1 {
                    percent
                } else if count <= 1 {
                    (3. + 0.9 * f64::from(percent)) as i32
                } else {
                    let before = ((index - 1) as f32 * 90.) / count as f32;
                    (f64::from(3. + before) + f64::from(percent as f32) * 0.9 / f64::from(count)) as i32
                };
                state.total_progress = total.max(state.total_progress);
            }
            state.message = message.to_owned();
            state.warning_step = warning_step;
            state.data_ready = true;
        });
    }

    /// `stop`: writes what waits, ends the writer and closes the pipe.
    pub fn stop(&mut self) {
        self.change(|state| state.exit = true);
        if let Some(writer) = self.writer.take() {
            let _ = writer.join();
        }
    }
}

/// The pipe of this process's run.
static OF_RUN: Mutex<Option<Pipe>> = Mutex::new(None);

/// main.cpp 83-89: `--pipe NAME`, from the start of the run.
pub fn start_of_run(name: &str) {
    let Some(pipe) = Pipe::start(name) else { return };
    pipe.update(1, "Start to load files", -1);
    *OF_RUN.lock().unwrap_or_else(|e| e.into_inner()) = Some(pipe);
    use libslic3r::app_slice::cli_run_steps::{set_pipe, PipeSay};
    set_pipe(Box::new(|say| {
        let of_run = OF_RUN.lock().unwrap_or_else(|e| e.into_inner());
        let Some(pipe) = of_run.as_ref() else { return };
        match say {
            PipeSay::Step(percent, message) => pipe.update(percent, message, -1),
            PipeSay::Warning(message) => pipe.update(0, message, 0),
            PipeSay::Plate(index, count) => pipe.set_plate_info(index, count),
        }
    }));
}

/// cli_slice_run.cpp 381-385, 472-473 and 501-505: the last step of a run that went well, `plates` of them sliced, and the end of
/// the pipe.
pub fn end_of_run(went_well: bool, plates: i32) {
    if let Some(mut pipe) = OF_RUN.lock().unwrap_or_else(|e| e.into_inner()).take() {
        if went_well {
            pipe.set_plate_info(0, plates);
            pipe.update(100, "All done, Success", -1);
        }
        pipe.stop();
    }
}

impl Drop for Pipe {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_long_message_is_cut_at_a_character() {
        let state = State { plate_index: 1, plate_count: 2, progress: 10, total_progress: 7, message: "ä\"".repeat(300), warning_step: 3, ..State::default() };
        let line = record(&state);
        assert!(line.len() < PIPE_BUFFER_SIZE && line.ends_with("\n"), "{}", line.len());
        let read: serde_json::Value = serde_json::from_str(&line).unwrap();
        assert!(read["warning"].as_str().unwrap().len() > 80);
        assert_eq!(record(&State { message: "Slicing mesh".into(), warning_step: -1, ..State::default() }),
            "{\"message\":\"Slicing mesh\",\"plate_count\":0,\"plate_index\":0,\"plate_percent\":0,\"total_percent\":0}\n");
    }

    #[cfg(unix)]
    #[test]
    fn the_reader_gets_the_steps() {
        use std::io::Read;
        let folder = tempfile::tempdir().unwrap();
        let path = folder.path().join("pipe");
        assert!(std::process::Command::new("mkfifo").arg(&path).status().unwrap().success());
        let of_reader = path.clone();
        let reader = std::thread::spawn(move || {
            let mut text = String::new();
            std::fs::File::open(of_reader).unwrap().read_to_string(&mut text).unwrap();
            text
        });
        let mut pipe = Pipe::start(path.to_str().unwrap()).unwrap();
        let wait = || std::thread::sleep(Duration::from_millis(60));
        pipe.update(1, "Start to load files", -1);
        wait();
        pipe.set_plate_info(2, 3);
        pipe.update(50, "Slicing mesh", -1);
        wait();
        pipe.update(50, "said before", -1);
        pipe.update(0, "a warning", 4);
        pipe.stop();
        assert_eq!(
            reader.join().unwrap(),
            "{\"message\":\"Start to load files\",\"plate_count\":0,\"plate_index\":0,\"plate_percent\":1,\"total_percent\":1}\n\
             {\"message\":\"Slicing mesh\",\"plate_count\":3,\"plate_index\":2,\"plate_percent\":50,\"total_percent\":48}\n\
             {\"plate_count\":3,\"plate_index\":2,\"plate_percent\":50,\"total_percent\":48,\"warning\":\"a warning\"}\n"
        );
    }
}
