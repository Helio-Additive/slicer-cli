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

mod cli_command_line;
mod cli_gcode_timing;
mod cli_json_config;
mod cli_load_settings;
mod cli_named_presets;
mod cli_nozzle_diameter;
mod cli_user_presets;
mod cli_utils;
mod cli_printer_catalog;
mod desktop_presets;
pub mod engine_choice;
pub mod engine_cli;
pub mod parity;
