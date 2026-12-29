//! The exceptions of the G-code export, which the `GCode` class of each engine throws.

/// An exception of the export: what the C++ throws, with its type. A bare message is a `RuntimeError`.
#[derive(Debug)]
pub struct Thrown {
    /// The type as cli_plate_print.cpp:1341-1363 names it: `typeid(e).name()` but for those it knows.
    pub kind: &'static str,
    pub message: String,
}

impl Thrown {
    pub fn slicing_error(message: &str) -> Self {
        Self { kind: "N6Slic3r12SlicingErrorE", message: message.to_owned() }
    }

    pub fn logic_error(message: &str) -> Self {
        Self { kind: "N6Slic3r10LogicErrorE", message: message.to_owned() }
    }

    pub fn invalid_argument(message: String) -> Self {
        Self { kind: "N6Slic3r15InvalidArgumentE", message }
    }
}

impl From<String> for Thrown {
    fn from(message: String) -> Self {
        Self { kind: "RuntimeError", message }
    }
}

impl From<crate::flow::FlowError> for Thrown {
    fn from(error: crate::flow::FlowError) -> Self {
        let (kind, message) = error.exception();
        Self { kind, message }
    }
}

impl From<&str> for Thrown {
    fn from(message: &str) -> Self {
        message.to_owned().into()
    }
}

/// What a function of the export returns that throws in the C++.
pub type ExportResult<T> = Result<T, Thrown>;
