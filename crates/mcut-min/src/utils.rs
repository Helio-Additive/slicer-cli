//! mcut's include/mcut/internal/utils.h: the kernel's logger and the ordered pair. (The debug
//! macros `log_msg` and `MCUT_ASSERT` are empty in the engine's release build of libmcut.a;
//! `SAFE_ACCESS(var, i)` is `var.at(i)` in every build (utils.h 94-97 define
//! PEDANTIC_SUBSCRIPT_ACCESS unconditionally), so a missing key or index throws
//! `std::out_of_range`, which the front end reports as MC_RESULT_MAX_ENUM.)

/// utils.h 113-235, `logger_t`: text is kept only when verbose (the engine's context never is:
/// `mcCreateContext(&context, 0)`, MeshBoolean.cpp 655), and `flush`'s terminal dump is `#if 0`.
#[derive(Debug, Clone, Default)]
pub struct logger_t {
    m_buffer: String,
    m_verbose: bool,
    m_prepend: String,
    m_reason_for_failure: String,
}

impl logger_t {
    /// utils.h 124-130, the constructor
    pub fn new() -> Self {
        logger_t::default()
    }
    /// utils.h 138-141, `get_log_string()`
    pub fn get_log_string(&self) -> String {
        self.m_buffer.clone()
    }
    /// utils.h 143-147, `set_reason_for_failure(msg)`: only the first reason is kept
    pub fn set_reason_for_failure(&mut self, msg: &str) {
        if self.m_reason_for_failure.is_empty() {
            // NOTE
            self.m_reason_for_failure = msg.to_string();
        }
    }
    /// utils.h 149-153, `get_reason_for_failure()`
    pub fn get_reason_for_failure(&self) -> String {
        self.m_reason_for_failure.clone()
    }
    /// utils.h 155-158, `verbose()`
    pub fn verbose(&self) -> bool {
        self.m_verbose
    }
    /// utils.h 160-163, `set_verbose(b)`
    pub fn set_verbose(&mut self, b: bool) {
        self.m_verbose = b;
    }
    /// utils.h 165-168, `reset()`
    pub fn reset(&mut self) {
        self.m_prepend.clear();
    }
    /// utils.h 170-176, `indent()`
    pub fn indent(&mut self) {
        if !self.verbose() {
            return;
        }
        self.m_prepend.push_str("  ");
    }
    /// utils.h 178-185, `unindent()`
    pub fn unindent(&mut self) {
        if !self.verbose() {
            return;
        }
        self.m_prepend.pop();
        self.m_prepend.pop();
    }
    /// utils.h 187-194, `operator<<(const T&)`: the text is appended when verbose
    pub fn write<T: std::fmt::Display>(&mut self, output: T) -> &mut Self {
        if self.verbose() {
            self.m_buffer.push_str(&output.to_string());
        }
        self
    }
    /// utils.h 196-206, `operator<<(std::endl)`: a newline when verbose, then `flush()`
    pub fn endl(&mut self) -> &mut Self {
        if self.verbose() {
            self.m_buffer.push('\n');
            self.flush();
        }
        self
    }
    /// utils.h 216-228, `flush()`: the terminal dump is `#if 0`
    pub fn flush(&mut self) {
        if !self.verbose() {
            #[allow(clippy::needless_return)]
            return;
        }
    }
}

/// utils.h 237-244, `pair<T>`: a `std::pair` whose first member is the smaller
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct pair<T>(pub T, pub T);

impl<T: PartialOrd + Copy> pair<T> {
    /// utils.h 239-243, the constructor
    pub fn new(a: T, b: T) -> Self {
        if a < b {
            pair(a, b)
        } else {
            pair(b, a)
        }
    }
}

/// utils.h 246-250, `make_pair(a, b)`
pub fn make_pair<T: PartialOrd + Copy>(a: T, b: T) -> pair<T> {
    pair::new(a, b)
}
