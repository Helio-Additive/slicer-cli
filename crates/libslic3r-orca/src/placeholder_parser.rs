//! OrcaSlicer's `PlaceholderParser.cpp`, where it is not Snapmaker Orca's: the two follow one file, whose port is
//! `libslic3r_snapmaker::placeholder_parser`, and OrcaSlicer's is its later state (`Language::Orca`). Every line number
//! is of `references/OrcaSlicer/src/libslic3r/PlaceholderParser.cpp`.

use libslic3r::config::{ConfigOptionResolver, ConfigurationError, DynamicConfig};
use libslic3r::placeholder_parser::{MacroContext, PlaceholderParser, PlaceholderParserException};
use libslic3r_snapmaker::placeholder_parser::{update_user_name, Language};

/// 112-118 the body of `PlaceholderParser::PlaceholderParser(const DynamicConfig *external_config)`
pub fn placeholder_parser(this: &mut PlaceholderParser<'_>) {
    this.set("version", crate::libslic3r_version::SOFTFEVER_VERSION.to_string());
    this.apply_env_variables();
    this.update_timestamp();
    update_user_name(this.config_writable());
}

/// 151-157 `static inline bool opts_equal(const DynamicConfig &config_old, const DynamicConfig &config_new, const std::string &opt_key)`:
/// the types are not compared first.
pub fn opts_equal(config_old: &DynamicConfig, config_new: &DynamicConfig, opt_key: &str) -> Result<bool, ConfigurationError> {
    let opt_new = config_new.option(opt_key).expect("opts_equal: opt_new != nullptr");
    config_old.option(opt_key).map_or(Ok(false), |opt_old| opt_new.operator_eq(opt_old))
}

/// 2674-2685 `static std::string process_macro(const std::string &templ, client::MyContext &context)`
pub fn process_macro(templ: &str, context: MacroContext<'_>) -> Result<String, PlaceholderParserException> {
    libslic3r_snapmaker::placeholder_parser::process_macro(templ, context, Language::Orca)
}
