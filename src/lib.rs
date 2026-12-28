//! The command line of the Rust slicing engine.
//!
//! Two programs are built from this package:
//!
//! - `slicer_cli-rust` ([`engine_cli`]): the fourth program beside
//!   `slicer_cli`, `slicer_cli-orcaslicer` and `slicer_cli-snapmaker`. It runs
//!   the in-progress Rust port of the Bambu Studio engine
//!   (`crates/libslic3r`).
//! - `slicer-parity` ([`parity`]): a development tool, not packaged. It runs
//!   one job through `slicer_cli` and through the Rust engine so the two
//!   G-codes can be scored against each other.

mod cli_assemble;
mod cli_command_line;
mod cli_engine_info;
mod cli_gcode_timing;
mod cli_model_load;
mod cli_orient_report;
mod cli_printer_catalog;
mod calib_args;
mod cli_import_positions;
mod cli_layout_command;
mod cli_load_custom_gcodes;
mod cli_repetitions;
mod cli_run_steps;
mod cli_simplify;
mod cli_slice_plate;
mod desktop_presets;
mod layout_plan;
pub mod engine_choice;
pub mod engine_cli;
mod nlohmann;
pub mod parity;
