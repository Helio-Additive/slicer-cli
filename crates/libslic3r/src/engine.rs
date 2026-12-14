//! The seam between what Bambu Studio, OrcaSlicer and Snapmaker Orca share and what each does its
//! own way.
//!
//! In C++ each program compiles its own `libslic3r`, and a difference between them is a difference
//! between source files. Here the shared code is this crate, and it asks the installed [`Engine`]
//! wherever the three sources differ. `libslic3r-bambu`, `libslic3r-orca` and
//! `libslic3r-snapmaker` implement the trait, each from its own engine's source at the pin.
//!
//! A method is added when a difference is ported, named after the C++ it stands for, and without a
//! default body: an engine that has not answered yet does not compile, rather than answering as
//! another engine. Code the three share does not belong behind this trait.
//!
//! One engine per process, as one program is one engine in C++. A program installs its engine
//! before it uses this crate: `libslic3r_bambu::install()`.

use crate::config::{CfgResult, ConfigDef, ConfigOption, ConfigOptionDef};
use crate::print_config::config_def::{DynamicPrintConfig, PrintConfigDef, StaticPrintConfigClass};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::OnceLock;

/// What the shared code asks its engine. Implementations cite their engine's file and line.
pub trait Engine: Send + Sync {
    /// `SLIC3R_APP_NAME` (version.inc, into libslic3r_version.h): the name in the G-code header.
    fn slic3r_app_name(&self) -> &'static str;

    /// `SLIC3R_APP_KEY` (version.inc, into libslic3r_version.h): the name in a 3MF's `Application`
    /// and of the settings file.
    fn slic3r_app_key(&self) -> &'static str;

    /// `SLIC3R_VERSION` (version.inc, into libslic3r_version.h).
    fn slic3r_version(&self) -> &'static str;

    /// `SLIC3R_APP_FULL_NAME` (libslic3r.h): the name in messages.
    fn slic3r_app_full_name(&self) -> &'static str;

    /// `GCODEVIEWER_APP_NAME` (libslic3r.h).
    fn gcodeviewer_app_name(&self) -> &'static str;

    /// `GCODEVIEWER_APP_KEY` (libslic3r.h).
    fn gcodeviewer_app_key(&self) -> &'static str;

    /// `SCALING_FACTOR` (libslic3r.h): the millimetres one coordinate unit stands for.
    fn scaling_factor(&self) -> f64;

    /// Whether `Point(double x, double y)` (Point.hpp) rounds with `std::round`, halves away from zero, instead of with
    /// `lrint`, halves to even.
    fn point_rounds_half_away(&self) -> bool;

    /// The ClipperLib the engine's polygon operations run on (the head of its clipper.cpp).
    fn clipper_lib(&self) -> ClipperLib;

    /// `PrintConfigDef::PrintConfigDef()` (PrintConfig.cpp): the engine's table of settings. `def` holds
    /// Bambu Studio's; an engine whose table differs removes, changes and adds options.
    fn print_config_def(&self, def: &mut PrintConfigDef);

    /// PrintConfig.hpp, PRINT_CONFIG_CLASS_DEFINE: the engine's static configuration classes and their members.
    fn static_print_config_classes(&self) -> &'static [StaticPrintConfigClass];

    /// A member of those classes whose class is an enum, default-constructed; `None` for any other class.
    fn new_static_member(&self, cls: &str) -> Option<Box<dyn ConfigOption>>;

    /// `StaticPrintConfig::StaticCache::finalize()` (PrintConfig.hpp), for one member: its value from the
    /// default of its definition.
    fn set_static_default(&self, opt: &mut dyn ConfigOption, def: &ConfigOptionDef);

    /// `double ConfigBase::get_abs_value(const t_config_option_key &opt_key) const` (Config.cpp): the
    /// configuration is given as its `option()` and its `def()`.
    fn get_abs_value(&self, option: &OptionOf<'_>, def: Option<&'static ConfigDef>, opt_key: &str) -> CfgResult<f64>;

    /// `PrintConfigDef::handle_legacy(t_config_option_key &opt_key, std::string &value)` (PrintConfig.cpp).
    fn handle_legacy(&self, opt_key: &mut String, value: &mut String);

    /// `PrintConfigDef::handle_legacy_composite(DynamicPrintConfig &config)` (PrintConfig.cpp): the conversions of old settings
    /// that take more than one of them, made once the whole configuration is loaded.
    fn handle_legacy_composite(&self, config: &mut DynamicPrintConfig) -> CfgResult<()>;

    /// `ConfigBase::load_from_json` (Config.cpp): what becomes of the array `values` of the option `optdef`.
    fn load_from_json_array(&self, optdef: Option<&ConfigOptionDef>, values: &[crate::config::JsonValue]) -> crate::config::JsonArray;

    /// `ConfigBase::load_from_json` (Config.cpp): what becomes of a key that not every engine takes the same.
    fn load_from_json_key(&self, key: &str) -> crate::config::JsonKey;

    /// Whether `ConfigBase::load_from_json` and `load_string_map` (Config.cpp) give the auxiliary fans the values of other
    /// fans where a file has none for them, and take a `reduce_infill_retraction` of 0 as a mode.
    fn config_base_converts_fan_settings(&self) -> bool;

    /// Whether `ConfigOptionFloatsTempl::deserialize` (Config.hpp) reads an empty text as one 0.
    fn config_option_floats_reads_empty_as_zero(&self) -> bool;

    /// Whether the vector classes of Config.hpp leave a `nil` out of a vector that cannot hold one, instead of refusing it.
    fn config_option_vector_skips_nil(&self) -> bool;

    /// `ConfigBase::load_from_gcode_file` (Config.cpp): the texts of which one starts a line of a G-code file that this engine
    /// reads the configuration of.
    fn gcode_file_headers(&self) -> Vec<String>;

    /// `ConfigBase::load_from_gcode_file` (Config.cpp): the options that hold the pictures of a G-code file, with their values;
    /// `lines` are those after its header. `None`: the engine does not read them, and looks for the configuration from its
    /// place in the file on instead of from the file's start.
    fn gcode_file_thumbnails(&self, lines: &[&[u8]]) -> Option<Vec<(String, String)>>;

    /// `void DynamicPrintConfig::normalize_fdm()` (PrintConfig.cpp).
    fn normalize_fdm(&self, this: &mut DynamicPrintConfig) -> CfgResult<()>;

    /// `void DynamicPrintConfig::normalize_fdm_1()` (PrintConfig.cpp).
    fn normalize_fdm_1(&self, this: &mut DynamicPrintConfig) -> CfgResult<()>;

    /// `t_config_option_keys DynamicPrintConfig::normalize_fdm_2(int num_objects, int used_filaments, DynamicConfig *ori_values)`
    /// (PrintConfig.cpp); only Bambu Studio's has the last argument.
    fn normalize_fdm_2(
        &self,
        this: &mut DynamicPrintConfig,
        num_objects: i32,
        used_filaments: i32,
        ori_values: Option<&mut crate::config::DynamicConfig>,
    ) -> CfgResult<Vec<String>>;

    /// `void DynamicPrintConfig::set_num_extruders(unsigned int num_extruders)` (PrintConfig.cpp).
    fn set_num_extruders(&self, this: &mut DynamicPrintConfig, num_extruders: u32) -> CfgResult<()>;

    /// `void DynamicPrintConfig::set_num_filaments(unsigned int num_filaments)` (PrintConfig.cpp).
    fn set_num_filaments(&self, this: &mut DynamicPrintConfig, num_filaments: u32) -> CfgResult<()>;

    /// `DynamicPrintConfig::validate(bool under_cli)` (PrintConfig.cpp): every invalid value, by its key.
    fn validate(&self, config: &DynamicPrintConfig, under_cli: bool) -> CfgResult<BTreeMap<String, String>>;

    /// `Print::apply()` (PrintApply.cpp), the part that raises `has_scarf_joint_seam`: whether an object, a part, a
    /// layer range or a filament of the model asks for a scarf seam.
    fn model_uses_scarf_seam(&self, model: &crate::model::Model, config: &crate::print_config::config_def::DynamicPrintConfig) -> bool;

    /// `PrintObjectConfig PrintObject::object_config_from_model_object(const PrintObjectConfig &default_object_config,
    /// const ModelObject &object, size_t num_extruders, ...)` (PrintObject.cpp).
    fn object_config_from_model_object(
        &self,
        default_object_config: &DynamicPrintConfig,
        object: &crate::model::ModelObject,
        num_extruders: usize,
        variant_index: &mut Vec<i32>,
    ) -> DynamicPrintConfig;

    /// `PrintRegionConfig region_config_from_model_volume(const PrintRegionConfig &default_or_parent_region_config, const
    /// DynamicPrintConfig *layer_range_config, const ModelVolume &volume, size_t num_extruders, ...)` (PrintObject.cpp).
    /// `object` is `volume.get_object()`, `model` its model.
    fn region_config_from_model_volume(
        &self,
        default_or_parent_region_config: &DynamicPrintConfig,
        layer_range_config: Option<&DynamicPrintConfig>,
        volume: &crate::model::ModelVolume,
        object: &crate::model::ModelObject,
        model: Option<&crate::model::Model>,
        num_extruders: usize,
        variant_index: &mut Vec<i32>,
    ) -> DynamicPrintConfig;

    /// `generate_print_object_regions()` and `verify_update_print_object_regions()` (PrintApply.cpp): whether a region of a
    /// part or a modifier gets a region for each painted filament. `object` holds the volumes.
    fn mm_paint_applies_to_parent_region(
        &self,
        layer_range: &crate::print::faithful::LayerRangeRegions,
        parent_region_id: i32,
        object: &crate::model::ModelObject,
    ) -> bool;

    /// The body of `PlaceholderParser::PlaceholderParser(const DynamicConfig *external_config)` (PlaceholderParser.cpp).
    fn placeholder_parser(&self, this: &mut crate::placeholder_parser::PlaceholderParser<'_>);

    /// `opts_equal(const DynamicConfig &config_old, const DynamicConfig &config_new, const std::string &opt_key)`
    /// (PlaceholderParser.cpp).
    fn placeholder_parser_opts_equal(
        &self,
        config_old: &crate::config::DynamicConfig,
        config_new: &crate::config::DynamicConfig,
        opt_key: &str,
    ) -> CfgResult<bool>;

    /// `process_macro(const std::string &templ, client::MyContext &context)` (PlaceholderParser.cpp) with the engine's
    /// grammar of the custom G-code language, `client::macro_processor`.
    fn process_macro(
        &self,
        templ: &str,
        context: crate::placeholder_parser::MacroContext<'_>,
    ) -> Result<String, crate::placeholder_parser::PlaceholderParserException>;

    /// Whether `GCodeReader` (GCodeReader.hpp) follows G90 and G91, so that the X, Y and Z of a line are increments after
    /// a G91.
    fn g_code_reader_follows_relative_xyz(&self) -> bool;

    /// `Flow PrintRegion::flow(const PrintObject &object, FlowRole role, double layer_height, bool first_layer) const`
    /// (PrintRegion.cpp), the region, the object and the print given as their configurations.
    fn print_region_flow(
        &self,
        print_config: &crate::print_config::PrintConfig,
        object_config: &crate::print_config::PrintObjectConfig,
        region_config: &crate::region_config::PrintRegionConfig,
        role: crate::flow::FlowRole,
        layer_height: f64,
        first_layer: bool,
    ) -> Result<crate::flow::Flow, String>;

    /// `Flow LayerRegion::bridging_flow(FlowRole role, bool thick_bridge) const` (LayerRegion.cpp); `layer_height` is
    /// `this->layer()->height`.
    fn layer_region_bridging_flow(
        &self,
        this: &crate::layer::LayerRegion,
        role: crate::flow::FlowRole,
        thick_bridge: bool,
        layer_height: f64,
    ) -> crate::Result<crate::flow::Flow>;

    /// `void PrintObject::slice_volumes()` (PrintObjectSlice.cpp), the block "make_slices in parallel": the XY contour and
    /// hole size compensation, the Elephant foot compensation and `Layer::make_slices()`. The function takes the object and
    /// `num_extruders > 1 && this->is_mm_painted()`. `None`: the steps `PrintObject::slice()` of this crate has, Bambu Studio's.
    fn make_slices_compensated(&self) -> Option<fn(&mut crate::print_object::PrintObject, bool) -> crate::Result<()>>;

    /// `void Layer::make_perimeters()` (Layer.cpp): the walls, the gap fill and the fill surfaces of every region of the layer,
    /// with `LayerRegion::make_perimeters` and PerimeterGenerator.cpp below it. `object_layers` is described at
    /// `Layer::make_perimeters_in_object`.
    fn layer_make_perimeters(&self, this: &mut crate::layer::Layer, object_layers: Option<&[crate::layer::Layer]>) -> crate::Result<()>;

    /// Whether `layer_make_perimeters` reads another layer of the object than its own for a reason that the shared code does
    /// not know. The caller then hands it a copy of all the layers.
    fn make_perimeters_reads_object_layers(&self, config: &crate::print_config::PrintObjectConfig) -> bool;

    /// The width `BeadingStrategyFactory::makeStrategy` (BeadingStrategyFactory.cpp) gives its `DistributedBeadingStrategy`.
    fn beading_strategy_optimal_width(&self, preferred_bead_width_outer: crate::Coord, preferred_bead_width_inner: crate::Coord, max_bead_count: crate::Coord) -> crate::Coord;

    /// `ExtrusionLine::simplify()` (Arachne/utils/ExtrusionLine.cpp): removes the junctions of a wall that bend it by less
    /// than the resolution.
    fn extrusion_line_simplify(&self, this: &mut crate::arachne::utils::extrusion_line::ExtrusionLine, smallest_line_segment_squared: crate::Coord, allowed_error_distance_squared: crate::Coord, maximum_extrusion_area_deviation: crate::Coord);

    /// `PrintObject::prepare_infill()` (PrintObject.cpp): the types of the surfaces, the shells, the bridges and the infill
    /// combined over several layers, from the slices and the perimeters.
    fn print_object_prepare_infill(&self, this: &mut crate::print_object::PrintObject) -> crate::Result<()>;

    /// `std::string Print::export_gcode(const std::string& path_template, GCodeProcessorResult* result, ...)` (Print.cpp) with
    /// `GCode::do_export()` (GCode.cpp) below it: the G-code of the finished print, written to `output_path`.
    fn export_gcode(&self, print: &crate::print::Print, output_path: &std::path::Path) -> crate::Result<()>;

    /// Whether `PrintConfig`, `PrintObjectConfig` and `PrintRegionConfig` of this crate keep the engine's static
    /// classes beside their fields ([`crate::engine_options::EngineOptions`]): its options are not the fields.
    fn keeps_own_options(&self) -> bool;

    /// The fields of those three structs for which the engine has the option in another form, or under another name: the
    /// key of the field and the value it reads as. `config` is the whole configuration.
    fn shared_settings(&self, config: &crate::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)>;
}

/// `ConfigBase::option(const t_config_option_key &opt_key) const` of one configuration.
pub type OptionOf<'a> = dyn Fn(&str) -> Option<&'a dyn ConfigOption> + 'a;

// The installed engine's scale, as bits: read in every geometry loop, so kept beside the engine
// and not asked of it. Before an engine is installed it is the base's, Bambu Studio's
// (libslic3r.h:58); nothing can be sliced before one is.
static SCALING_FACTOR: AtomicU64 = AtomicU64::new(0.00001_f64.to_bits());
static UNITS_PER_MM: AtomicU64 = AtomicU64::new(100_000.0_f64.to_bits());

/// The polygon clipping library of an engine. The versions differ in the polygons they return, not only in speed: in
/// rounding, in which collinear edges they join, in how they nest holes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ClipperLib {
    /// ClipperLib 6.2.9, 16 February 2015, as Bambu Studio has changed it (src/clipper).
    V6_2_9,
    /// ClipperLib 6.4.2, 27 February 2017, as Snapmaker Orca has changed it (deps_src/clipper).
    V6_4_2,
    /// Clipper2 (deps_src/clipper2). Not in this crate: the engine that has it cannot run the polygon operations yet.
    Clipper2,
}

// The installed engine's ClipperLib, kept beside the engine for the same reason as the scale.
static CLIPPER_LIB: AtomicU8 = AtomicU8::new(ClipperLib::V6_2_9 as u8);

// The installed engine's answer to `point_rounds_half_away`, kept here for the same reason.
static POINT_ROUNDS_HALF_AWAY: AtomicBool = AtomicBool::new(false);

#[inline(always)]
pub(crate) fn point_rounds_half_away() -> bool {
    POINT_ROUNDS_HALF_AWAY.load(Ordering::Relaxed)
}

#[inline(always)]
pub(crate) fn clipper_lib() -> ClipperLib {
    match CLIPPER_LIB.load(Ordering::Relaxed) {
        0 => ClipperLib::V6_2_9,
        1 => ClipperLib::V6_4_2,
        _ => ClipperLib::Clipper2,
    }
}

#[inline(always)]
pub(crate) fn scaling_factor() -> f64 {
    f64::from_bits(SCALING_FACTOR.load(Ordering::Relaxed))
}

#[inline(always)]
pub(crate) fn units_per_mm() -> f64 {
    f64::from_bits(UNITS_PER_MM.load(Ordering::Relaxed))
}

static INSTALLED: OnceLock<&'static dyn Engine> = OnceLock::new();

/// A second, different engine was installed in one process.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("libslic3r already slices as {installed}; one process cannot also slice as {refused}.")]
pub struct AlreadyInstalled {
    /// Name and version of the engine that stays.
    pub installed: String,
    /// Name and version of the engine that was refused.
    pub refused: String,
}

fn title(engine: &dyn Engine) -> String {
    format!("{} {}", engine.slic3r_app_name(), engine.slic3r_version())
}

/// Makes `engine` answer for this process. Installing the same engine again changes nothing.
pub fn install(engine: &'static dyn Engine) -> Result<(), AlreadyInstalled> {
    let installed = *INSTALLED.get_or_init(|| {
        let scale = engine.scaling_factor();
        SCALING_FACTOR.store(scale.to_bits(), Ordering::Relaxed);
        UNITS_PER_MM.store((1.0 / scale).round().to_bits(), Ordering::Relaxed);
        CLIPPER_LIB.store(engine.clipper_lib() as u8, Ordering::Relaxed);
        POINT_ROUNDS_HALF_AWAY.store(engine.point_rounds_half_away(), Ordering::Relaxed);
        engine
    });
    // The key is what tells the apps apart; two engine values without fields may share an address.
    if installed.slic3r_app_key() == engine.slic3r_app_key() && installed.slic3r_version() == engine.slic3r_version() {
        return Ok(());
    }
    Err(AlreadyInstalled { installed: title(installed), refused: title(engine) })
}

/// The installed engine, or `None` before a program has chosen one.
pub fn installed() -> Option<&'static dyn Engine> {
    INSTALLED.get().copied()
}

/// The installed engine.
///
/// # Panics
/// When none is installed. There is no default: G-code that names the wrong program would be worse.
pub fn engine() -> &'static dyn Engine {
    match INSTALLED.get() {
        Some(engine) => *engine,
        None => not_installed(),
    }
}

#[cfg(not(feature = "bambu-pin-engine"))]
#[cold]
fn not_installed() -> &'static dyn Engine {
    panic!("libslic3r: no engine is installed. A program names its engine before it slices, as libslic3r_bambu::install() does.")
}

#[cfg(feature = "bambu-pin-engine")]
fn not_installed() -> &'static dyn Engine {
    &bambu_pin::BambuPin
}

/// Whether this build answers as Bambu Studio's pin when no engine is installed (the feature
/// `bambu-pin-engine`). This crate's own tests compare with that pin's output and cannot install
/// `libslic3r-bambu`: in a unit test it would be linked to another copy of this crate.
pub const BAMBU_PIN_ENGINE: bool = cfg!(feature = "bambu-pin-engine");

// libslic3r-bambu's own file, so there is one place that states the pin's identity.
#[cfg(feature = "bambu-pin-engine")]
#[path = "../../libslic3r-bambu/src/libslic3r_version.rs"]
mod bambu_version;

#[cfg(feature = "bambu-pin-engine")]
mod bambu_pin {
    use super::bambu_version;

    pub struct BambuPin;

    impl super::Engine for BambuPin {
        fn slic3r_app_name(&self) -> &'static str {
            bambu_version::SLIC3R_APP_NAME
        }
        fn slic3r_app_key(&self) -> &'static str {
            bambu_version::SLIC3R_APP_KEY
        }
        fn slic3r_version(&self) -> &'static str {
            bambu_version::SLIC3R_VERSION
        }
        fn slic3r_app_full_name(&self) -> &'static str {
            bambu_version::SLIC3R_APP_FULL_NAME
        }
        fn gcodeviewer_app_name(&self) -> &'static str {
            bambu_version::GCODEVIEWER_APP_NAME
        }
        fn gcodeviewer_app_key(&self) -> &'static str {
            bambu_version::GCODEVIEWER_APP_KEY
        }
        fn scaling_factor(&self) -> f64 {
            0.00001 // libslic3r.h:58
        }
        fn point_rounds_half_away(&self) -> bool {
            false // Point.hpp:179
        }
        fn clipper_lib(&self) -> super::ClipperLib {
            super::ClipperLib::V6_2_9 // src/clipper/clipper.cpp:4
        }
        fn print_config_def(&self, _def: &mut super::PrintConfigDef) {}
        fn static_print_config_classes(&self) -> &'static [super::StaticPrintConfigClass] {
            crate::print_config::config_def::STATIC_PRINT_CONFIG_CLASSES
        }
        fn new_static_member(&self, cls: &str) -> Option<Box<dyn super::ConfigOption>> {
            crate::print_config::config_def::new_static_enum_member(cls)
        }
        fn set_static_default(&self, opt: &mut dyn super::ConfigOption, def: &super::ConfigOptionDef) {
            crate::print_config::config_def::set_static_default(opt, def)
        }
        fn get_abs_value(&self, option: &super::OptionOf<'_>, def: Option<&'static super::ConfigDef>, opt_key: &str) -> super::CfgResult<f64> {
            crate::config::get_abs_value(option, def, opt_key)
        }
        fn handle_legacy(&self, opt_key: &mut String, value: &mut String) {
            crate::print_config::config_def::handle_legacy(opt_key, value)
        }
        fn handle_legacy_composite(&self, _config: &mut super::DynamicPrintConfig) -> super::CfgResult<()> {
            Ok(())
        }
        fn normalize_fdm(&self, this: &mut super::DynamicPrintConfig) -> super::CfgResult<()> {
            this.normalize_fdm_bambu()
        }
        fn normalize_fdm_1(&self, this: &mut super::DynamicPrintConfig) -> super::CfgResult<()> {
            this.normalize_fdm_1_bambu()
        }
        fn normalize_fdm_2(
            &self,
            this: &mut super::DynamicPrintConfig,
            num_objects: i32,
            used_filaments: i32,
            ori_values: Option<&mut crate::config::DynamicConfig>,
        ) -> super::CfgResult<Vec<String>> {
            this.normalize_fdm_2_bambu(num_objects, used_filaments, ori_values)
        }
        fn set_num_extruders(&self, this: &mut super::DynamicPrintConfig, num_extruders: u32) -> super::CfgResult<()> {
            this.set_num_extruders_bambu(num_extruders)
        }
        fn set_num_filaments(&self, this: &mut super::DynamicPrintConfig, num_filaments: u32) -> super::CfgResult<()> {
            this.set_num_filaments_bambu(num_filaments)
        }
        fn load_from_json_array(&self, optdef: Option<&super::ConfigOptionDef>, values: &[crate::config::JsonValue]) -> crate::config::JsonArray {
            crate::config::load_from_json_array(optdef, values)
        }
        fn load_from_json_key(&self, key: &str) -> crate::config::JsonKey {
            crate::config::load_from_json_key(key)
        }
        fn config_base_converts_fan_settings(&self) -> bool {
            true
        }
        fn config_option_floats_reads_empty_as_zero(&self) -> bool {
            false
        }
        fn config_option_vector_skips_nil(&self) -> bool {
            false
        }
        fn gcode_file_headers(&self) -> Vec<String> {
            vec![format!("; {}", self.slic3r_app_name())] // Config.cpp:1483-1484
        }
        fn gcode_file_thumbnails(&self, _lines: &[&[u8]]) -> Option<Vec<(String, String)>> {
            None
        }
        fn validate(&self, config: &super::DynamicPrintConfig, under_cli: bool) -> super::CfgResult<super::BTreeMap<String, String>> {
            crate::print_config::config_def::validate_dynamic_print_config(config, under_cli)
        }
        fn model_uses_scarf_seam(&self, model: &crate::model::Model, config: &crate::print_config::config_def::DynamicPrintConfig) -> bool {
            crate::print_apply::model_uses_scarf_seam(model, config)
        }
        fn object_config_from_model_object(
            &self,
            default_object_config: &super::DynamicPrintConfig,
            object: &crate::model::ModelObject,
            num_extruders: usize,
            variant_index: &mut Vec<i32>,
        ) -> super::DynamicPrintConfig {
            crate::print_apply::object_config_from_model_object_bambu(default_object_config, object, num_extruders, variant_index)
        }
        fn region_config_from_model_volume(
            &self,
            default_or_parent_region_config: &super::DynamicPrintConfig,
            layer_range_config: Option<&super::DynamicPrintConfig>,
            volume: &crate::model::ModelVolume,
            object: &crate::model::ModelObject,
            model: Option<&crate::model::Model>,
            num_extruders: usize,
            variant_index: &mut Vec<i32>,
        ) -> super::DynamicPrintConfig {
            crate::print_apply::region_config_from_model_volume_bambu(
                default_or_parent_region_config,
                layer_range_config,
                volume,
                object,
                model,
                num_extruders,
                variant_index,
            )
        }
        fn mm_paint_applies_to_parent_region(
            &self,
            layer_range: &crate::print::faithful::LayerRangeRegions,
            parent_region_id: i32,
            object: &crate::model::ModelObject,
        ) -> bool {
            true
        }
        fn placeholder_parser(&self, this: &mut crate::placeholder_parser::PlaceholderParser<'_>) {
            crate::placeholder_parser::placeholder_parser(this)
        }
        fn placeholder_parser_opts_equal(
            &self,
            config_old: &crate::config::DynamicConfig,
            config_new: &crate::config::DynamicConfig,
            opt_key: &str,
        ) -> super::CfgResult<bool> {
            crate::placeholder_parser::opts_equal(config_old, config_new, opt_key)
        }
        fn process_macro(
            &self,
            templ: &str,
            context: crate::placeholder_parser::MacroContext<'_>,
        ) -> Result<String, crate::placeholder_parser::PlaceholderParserException> {
            crate::placeholder_parser::process_macro(templ, context)
        }
        fn g_code_reader_follows_relative_xyz(&self) -> bool {
            false
        }
        fn print_region_flow(
        &self,
        print_config: &crate::print_config::PrintConfig,
        object_config: &crate::print_config::PrintObjectConfig,
        region_config: &crate::region_config::PrintRegionConfig,
        role: crate::flow::FlowRole,
        layer_height: f64,
        first_layer: bool,
    ) -> Result<crate::flow::Flow, String> {
            crate::print_region::print_region_flow_bambu(print_config, object_config, region_config, role, layer_height, first_layer)
        }
        fn layer_region_bridging_flow(
        &self,
        this: &crate::layer::LayerRegion,
        role: crate::flow::FlowRole,
        thick_bridge: bool,
        layer_height: f64,
    ) -> crate::Result<crate::flow::Flow> {
            this.bridging_flow_bambu(role, thick_bridge, layer_height)
        }
        fn make_slices_compensated(&self) -> Option<fn(&mut crate::print_object::PrintObject, bool) -> crate::Result<()>> {
            None
        }
        fn layer_make_perimeters(&self, this: &mut crate::layer::Layer, object_layers: Option<&[crate::layer::Layer]>) -> crate::Result<()> {
            this.make_perimeters_in_object_bambu(object_layers)
        }
        fn make_perimeters_reads_object_layers(&self, config: &crate::print_config::PrintObjectConfig) -> bool {
            false
        }
        fn beading_strategy_optimal_width(&self, preferred_bead_width_outer: crate::Coord, preferred_bead_width_inner: crate::Coord, max_bead_count: crate::Coord) -> crate::Coord {
            let _ = (preferred_bead_width_outer, max_bead_count);
            preferred_bead_width_inner
        }
        fn extrusion_line_simplify(&self, this: &mut crate::arachne::utils::extrusion_line::ExtrusionLine, smallest_line_segment_squared: crate::Coord, allowed_error_distance_squared: crate::Coord, maximum_extrusion_area_deviation: crate::Coord) {
            this.simplify_bambu(smallest_line_segment_squared, allowed_error_distance_squared, maximum_extrusion_area_deviation)
        }
        fn print_object_prepare_infill(&self, this: &mut crate::print_object::PrintObject) -> crate::Result<()> {
            this.prepare_infill_bambu()
        }
        fn export_gcode(&self, print: &crate::print::Print, output_path: &std::path::Path) -> crate::Result<()> {
            print.export_gcode_bambu(output_path)
        }
        fn keeps_own_options(&self) -> bool {
            false
        }
        fn shared_settings(&self, config: &crate::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)> {
            let _ = config;
        Vec::new()
        }
    }
}
