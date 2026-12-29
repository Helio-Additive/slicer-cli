//! PrintConfig.hpp:2047-2107, PrintConfig.cpp:11379-11913 (Bambu Studio 7aff212): the options of the command line that are
//! no print settings, and the configuration that holds both.
//!
//! The options are the engine's own ([`crate::engine::Engine::cli_config_defs`]).

use crate::config::{CfgResult, ConfigBase, ConfigDef, ConfigOption, ConfigOptionResolver, DynamicConfig};
use crate::print_config::config_def::{print_config_def, DynamicPrintConfig, PrintConfigDef};
use std::collections::BTreeMap;
use std::sync::LazyLock;

/// The three definitions of an engine.
pub struct CliConfigDefs {
    /// `CLIActionsConfigDef`: the options representing actions.
    pub actions: ConfigDef,
    /// `CLITransformConfigDef`: the options representing transforms.
    pub transforms: ConfigDef,
    /// `CLIMiscConfigDef`: all options that are not actions or transforms.
    pub misc: ConfigDef,
}

/// `cli_actions_config_def`, `cli_transform_config_def` and `cli_misc_config_def` of the installed engine.
pub fn cli_config_defs() -> &'static CliConfigDefs {
    static DEFS: LazyLock<CliConfigDefs> = LazyLock::new(|| crate::engine::engine().cli_config_defs());
    &DEFS
}

/// PrintConfig.hpp:2089-2104 `DynamicPrintAndCLIConfig::PrintAndCLIConfigDef`: an option named twice is the first one's.
fn print_and_cli_config_def() -> &'static ConfigDef {
    static DEF: LazyLock<ConfigDef> = LazyLock::new(|| {
        let cli = cli_config_defs();
        let mut this = ConfigDef::new();
        for options in [&print_config_def().options, &cli.actions.options, &cli.transforms.options, &cli.misc.options] {
            for (key, def) in options {
                this.options.entry(key.clone()).or_insert_with(|| def.clone());
            }
        }
        for (key, def) in &this.options {
            this.by_serialization_key_ordinal.insert(def.serialization_key_ordinal, key.clone());
        }
        this
    });
    &DEF
}

/// PrintConfig.hpp:2075-2107 `class DynamicPrintAndCLIConfig : public DynamicPrintConfig`.
#[derive(Clone)]
pub struct DynamicPrintAndCliConfig {
    base: DynamicConfig,
}

impl Default for DynamicPrintAndCliConfig {
    fn default() -> Self {
        Self::new()
    }
}

impl std::ops::Deref for DynamicPrintAndCliConfig {
    type Target = DynamicConfig;
    fn deref(&self) -> &DynamicConfig {
        &self.base
    }
}

impl std::ops::DerefMut for DynamicPrintAndCliConfig {
    fn deref_mut(&mut self) -> &mut DynamicConfig {
        &mut self.base
    }
}

impl DynamicPrintAndCliConfig {
    /// An empty configuration.
    pub fn new() -> Self {
        Self { base: DynamicConfig::with_def(print_and_cli_config_def(), Some(Self::handle_legacy)) }
    }

    /// `def()`
    pub fn def() -> &'static ConfigDef {
        print_and_cli_config_def()
    }

    /// PrintConfig.cpp:11904-11911: the names of older versions are those of print settings alone.
    fn handle_legacy(opt_key: &mut String, value: &mut String) {
        let cli = cli_config_defs();
        if !cli.actions.has(opt_key) && !cli.transforms.has(opt_key) && !cli.misc.has(opt_key) {
            PrintConfigDef::handle_legacy(opt_key, value);
        }
    }

    /// `DynamicPrintConfig::validate(under_cli)` of the base class.
    pub fn validate(&self, under_cli: bool) -> CfgResult<BTreeMap<String, String>> {
        DynamicPrintConfig { base: self.base.clone() }.validate(under_cli)
    }

    /// Creates every option of the command line that is not given yet, at its default.
    pub fn create_cli_defaults(&mut self) -> CfgResult<()> {
        let cli = cli_config_defs();
        for def in [&cli.actions, &cli.transforms, &cli.misc] {
            for key in def.options.keys() {
                self.base.option_mut(key, true)?;
            }
        }
        Ok(())
    }

    /// `option<ConfigOptionStrings>(key)->values`; empty for an option the engine does not have.
    pub fn strings(&self, key: &str) -> &[String] {
        self.base.option(key).and_then(ConfigOption::vector_values_any).and_then(|v| v.downcast_ref::<Vec<String>>()).map_or(&[], Vec::as_slice)
    }

    /// `option<ConfigOptionInts>(key)->values`; empty for an option the engine does not have.
    pub fn ints(&self, key: &str) -> &[i32] {
        self.base.option(key).and_then(ConfigOption::vector_values_any).and_then(|v| v.downcast_ref::<Vec<i32>>()).map_or(&[], Vec::as_slice)
    }
}
