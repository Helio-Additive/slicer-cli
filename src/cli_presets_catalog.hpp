// cli_presets_catalog.hpp — --presets-catalog: this engine's whole preset
// catalog as one JSON document.
#pragma once

struct CliOptions;

namespace slicer_cli {

/// The catalog format version (catalog_version in the document,
/// schemas/presets-catalog.schema.json). Raised when a field changes meaning
/// or is removed; a new field keeps it.
constexpr int PRESETS_CATALOG_VERSION = 1;

/// --presets-catalog: loads this engine's system presets once and writes
/// every printer, process and filament preset with its metadata, and for
/// each printer what --list-presets --printer NAME reports for it, as one
/// JSON document on stdout. Returns the exit code.
int run_presets_catalog(const CliOptions& o);

} // namespace slicer_cli
