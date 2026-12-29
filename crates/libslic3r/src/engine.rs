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

/// The function [`Engine::chain_segments_exact`] answers with: the segments in their order, with whether each is reversed.
pub type ChainSegments = fn(&[[f64; 2]], &[bool], Option<&[f64; 2]>) -> Vec<(usize, bool)>;

/// The function [`Engine::triangle_mesh_slicer_coplanar_edges`] answers with.
pub type CoplanarEdges = fn(&crate::normal_utils::indexed_triangle_set, &[crate::triangle_mesh::Vec3i], &[f64; 16]) -> Vec<bool>;
/// The answer to [`Engine::load_project_settings`].
pub type LoadProjectSettings =
    fn(crate::app_slice::project_load::ProjectLoad<'_>) -> Result<crate::app_slice::project_load::LoadedSettings, crate::app_slice::project_load::ProjectRefusal>;

/// The answer to [`Engine::front_end_trims_filaments_for_switch`]: whether it changed the settings.
pub type TrimFilamentsForSwitch = fn(&mut DynamicPrintConfig, crate::app_slice::TrimForSwitch<'_>) -> Result<bool, String>;

/// What the readers of a 3MF project (Format/bbs_3mf.cpp `_BBS_3MF_Importer`) do differently.
#[derive(Clone, Copy, Debug)]
pub struct ProjectReader {
    /// What the relationship types of a file's middle and small cover picture start with.
    pub cover_thumbnail_schemas: &'static [&'static str],
    /// The prefixes of the metadata `Application` whose files are the engine's own kind of project, each before a version.
    pub applications: &'static [&'static str],
    /// The metadata that states the version of the engine's app, which counts before the one of `Application`.
    pub version_metadata: Option<&'static str>,
    /// The settings, the presets and the plates' G-code of a file are read whatever program wrote it.
    pub settings_of_every_file: bool,
    /// A model_settings.config that cannot be read refuses every file, not only one of `applications`.
    pub model_config_error_of_every_file: bool,
    /// The plates state a filament map, its mode and the filaments' flow types.
    pub plate_filament_maps: bool,
    /// The last layer of `other_layers_print_sequence` is kept one below INT_MAX.
    pub other_layers_end_below_int_max: bool,
    /// layer_heights_profile.txt may start with its format version, from 2 on with the profiles by the objects' ids.
    pub layer_heights_format_version: bool,
    /// The attributes of a triangle that hold the painted fuzzy skin, the first one stated counts.
    pub fuzzy_skin_attributes: &'static [&'static str],
    /// The mesh of a text part is centered as every other part's is.
    pub centers_text_parts: bool,
    /// The shift of a mesh that several parts share goes through the turn and scale of each part's component.
    pub shared_mesh_shift_by_component: bool,
    /// The parts state the text and the shape they were embossed from as PrusaSlicer's projects do (`slic3rpe:text`).
    pub text_configurations: bool,
    /// The objects state whether they drop to the bed.
    pub auto_drop: bool,
    /// The recipe of CAD parts is kept.
    pub cad_recipe: bool,
    /// The parts state the group "Assemble" merged them in.
    pub merged_groups: bool,
    /// An entry of the assembly view may stand for a part, whose number it states (`volume_id`). The older readers take each
    /// for the instance's, so that the last one counts.
    pub assembled_parts: bool,
    /// Whether an entry of the assembly view, its matrix and offset, is taken.
    pub may_read_assembly: fn(&crate::geometry::geometry::Transform3d, &crate::geometry::geometry::Vec3d) -> bool,
    /// The settings of a plate that only this engine's projects state: the option for the name and the text of a metadata.
    pub own_plate_setting: Option<PlateSetting>,
}

/// The setting a metadata of a plate stands for, `None` for a metadata the engine does not know.
pub type PlateSetting = fn(&str, &str) -> Option<(&'static str, Box<dyn crate::config::ConfigOption>)>;

impl ProjectReader {
    /// Bambu Studio's.
    pub const BAMBU_STUDIO: Self = Self {
        cover_thumbnail_schemas: &["http://schemas.bambulab.com/"],
        applications: &["BambuStudio-"],
        version_metadata: None,
        settings_of_every_file: false,
        model_config_error_of_every_file: false,
        plate_filament_maps: true,
        other_layers_end_below_int_max: true,
        layer_heights_format_version: false,
        fuzzy_skin_attributes: &["paint_fuzzy_skin"],
        centers_text_parts: false,
        shared_mesh_shift_by_component: false,
        text_configurations: false,
        auto_drop: false,
        cad_recipe: false,
        merged_groups: false,
        assembled_parts: true,
        may_read_assembly: |_, _| true,
        own_plate_setting: None,
    };
}

/// What the writers of a 3MF project (Format/bbs_3mf.cpp `_BBS_3MF_Exporter`) and the command line's export do differently.
#[derive(Clone, Copy, Debug)]
pub struct ProjectWriter {
    /// src/desktop_presets.cpp:806-850 `record_changed_settings` over the engine's own presets.
    pub record_changed_settings: RecordChangedSettings,
    /// `_add_content_types_file_to_archive`: the lines after the one of png.
    pub other_content_types: &'static str,
    /// `_rels/.rels` names a plate's picture only where the archive has it.
    pub refers_to_written_pictures_only: bool,
    /// A picture without light marks the plate's main picture as written (as upstream has it).
    pub no_light_picture_counts_as_main: bool,
    /// The relationship types of the middle and the small cover picture.
    pub cover_thumbnail_types: [&'static str; 2],
    /// The relationship type of a plate's G-code.
    pub gcode_type: &'static str,
    /// The namespace of the app's own in the model files, with the blank before it.
    pub own_namespace: &'static str,
    /// The metadata leaves out the designer's id, the dates, the profile's own texts and the MakerLab the file came from.
    pub private_metadata: bool,
    /// The prefixes of the metadata of the loaded file that are not written again.
    pub drops_metadata_of: &'static [&'static str],
    /// The metadata `Application`.
    pub application: fn() -> String,
    /// A metadata written right after `Application`: its key and value.
    pub version_after_application: Option<(&'static str, &'static str)>,
    /// The metadata that states the version of the format.
    pub version_key: &'static str,
    /// The model file of an object, from its name and its backup id.
    pub object_file_name: fn(&str, i32) -> String,
    /// What only Bambu Studio's projects state of the objects: the faces and identity of the parts, the type of the parts that are
    /// no model parts, the text parts and the assembly view, the cut of every object with the size of its connectors, the part of a
    /// brim ear, the nozzle statistics split by nozzle; the painted fuzzy skin comes before the seam.
    pub bambu_object_data: bool,
    /// The objects state whether they drop to the bed.
    pub states_auto_drop: bool,
    /// The settings of a part are escaped for XML.
    pub escapes_part_settings: bool,
    /// The paths of source files are not converted to this platform's.
    pub source_paths_as_stated: bool,
    /// The start of the element of an embossed shape.
    pub emboss_shape_element: &'static str,
    /// The layer height profiles are listed by the ids of the objects in the file.
    pub layer_heights_by_object_id: bool,
    /// The settings of a project state its print host (Config.cpp `ConfigBase::save_to_json`).
    pub states_print_host: bool,
    /// What a level of the settings files is indented by.
    pub settings_indent: &'static str,
    /// Metadata/plate_N.json states the time of the first layer.
    pub plate_states_first_layer_time: bool,
    /// The version in the project's settings.
    pub settings_version: fn() -> &'static str,
    /// The presets saved inside the project get the name they had in the loaded file.
    pub names_embedded_presets_as_the_file: bool,
    /// The place of an instance in the assembly view can be stored.
    pub may_store_assembly: fn(&crate::geometry::geometry::Transform3d, &crate::geometry::geometry::Vec3d) -> bool,
    /// The lines of a plate's own settings after `spiral_mode`: its filament map.
    pub filament_map_lines: FilamentMapLines,
    /// `_add_slice_info_config_file_to_archive` where the whole file differs.
    pub slice_info: Option<SliceInfo>,
    /// `Metadata/filament_sequence.json` is written.
    pub writes_filament_sequence: bool,
}

/// The lines for the settings of a plate, with the project's.
pub type FilamentMapLines =
    fn(&mut String, &crate::print_config::config_def::DynamicPrintConfig, Option<&crate::print_config::config_def::DynamicPrintConfig>);

/// The text of `Metadata/slice_info.config`.
pub type SliceInfo = fn(&crate::format::bbs_3mf::SliceInfoParams<'_>) -> Result<String, crate::format::bbs_3mf::Bbs3mfException>;

/// The settings of the project to write to a path, the presets saved inside it, and the settings that may be listed where only
/// some may.
pub type RecordChangedSettings = fn(
    &str,
    &mut crate::print_config::config_def::DynamicPrintConfig,
    &[crate::preset::Preset],
    Option<&std::collections::BTreeSet<String>>,
) -> Result<(), String>;

impl ProjectWriter {
    /// Bambu Studio's.
    pub const BAMBU_STUDIO: Self = Self {
        record_changed_settings: crate::app_slice::record_changed_settings,
        other_content_types: "",
        refers_to_written_pictures_only: false,
        no_light_picture_counts_as_main: false,
        cover_thumbnail_types: [
            "http://schemas.bambulab.com/package/2021/cover-thumbnail-middle",
            "http://schemas.bambulab.com/package/2021/cover-thumbnail-small",
        ],
        gcode_type: "http://schemas.bambulab.com/package/2021/gcode",
        own_namespace: " xmlns:BambuStudio=\"http://schemas.bambulab.com/package/2021\"",
        private_metadata: false,
        drops_metadata_of: &[],
        application: || format!("{}-{}", crate::utils::slic3r_app_key(), engine().app_version()),
        version_after_application: None,
        version_key: crate::format::bbs_3mf::BBS_3MF_VERSION,
        object_file_name: |_, backup_id| format!("3D/Objects/object_{backup_id}.model"),
        bambu_object_data: true,
        states_auto_drop: false,
        escapes_part_settings: false,
        source_paths_as_stated: false,
        emboss_shape_element: "      <BambuStudioShape",
        layer_heights_by_object_id: false,
        states_print_host: false,
        settings_indent: "    ",
        plate_states_first_layer_time: true,
        settings_version: || engine().app_version(),
        names_embedded_presets_as_the_file: true,
        may_store_assembly: |_, _| true,
        filament_map_lines: crate::format::bbs_3mf::filament_map_lines,
        slice_info: None,
        writes_filament_sequence: true,
    };
}


/// What the slicing asks of a belt printer (OrcaSlicer's BeltTransform.cpp and BeltSliceStrategy.cpp).
pub trait Belt: Sync {
    /// `BeltTransformPipeline::has_rotation()`: the mesh is turned.
    fn has_rotation(&self, print_config: &crate::print_config::config_def::DynamicPrintConfig) -> bool;

    /// `build_forward_transform(config).linear() * v`
    fn rotate(&self, print_config: &crate::print_config::config_def::DynamicPrintConfig, v: &crate::geometry::geometry::Vec3d) -> crate::geometry::geometry::Vec3d;

    /// `BeltSliceStrategy::apply_preslice_transforms()`: the rotation, and the lift that starts the slices at the belt below the
    /// object. Returns the lowest Z before the lift.
    fn apply_preslice_transforms(
        &self, print_config: &crate::print_config::config_def::DynamicPrintConfig, trafo: &mut crate::geometry::geometry::Transform3d,
        model_volumes: &[crate::model::ModelVolume],
    ) -> f64;

    /// `BeltTransformPipeline::compute_belt_height_and_floor()`
    fn compute_belt_height_and_floor(
        &self, print_config: &crate::print_config::config_def::DynamicPrintConfig, bb: &crate::bounding_box::BoundingBoxf3, original_height: f64,
    ) -> (f64, crate::slicing::BeltFloorParams);

    /// `BeltTransformPipeline::physical_tilt()`: the tilt about X and about Y, in degrees.
    fn physical_tilt(&self, print_config: &crate::print_config::config_def::DynamicPrintConfig) -> (f64, f64);
}

/// Which copies the check for toolpaths that cross compares, by engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConflictCheckCopies {
    /// The first copy of every print object.
    First,
    /// Every copy, but nothing on a plate with one print object and no prime tower.
    AllOfSeveralObjects,
    /// Every copy.
    All,
}

/// What the shared code asks its engine. Implementations cite their engine's file and line.
pub trait Engine: Send + Sync {
    /// `SLIC3R_APP_NAME` (version.inc, into libslic3r_version.h): the name in the G-code header.
    fn slic3r_app_name(&self) -> &'static str;

    /// `SLIC3R_APP_KEY` (version.inc, into libslic3r_version.h): the name in a 3MF's `Application`
    /// and of the settings file.
    fn slic3r_app_key(&self) -> &'static str;

    /// `SLIC3R_VERSION` (version.inc, into libslic3r_version.h).
    fn slic3r_version(&self) -> &'static str;

    /// The version the program writes about itself: in the first line of its G-code, as `{version}` in templates
    /// (`SLIC3R_VERSION` in Bambu Studio; the forks have a number of their own in version.inc).
    fn app_version(&self) -> &'static str;

    /// `SLIC3R_APP_FULL_NAME` (libslic3r.h): the name in messages.
    fn slic3r_app_full_name(&self) -> &'static str;

    /// `GCODEVIEWER_APP_NAME` (libslic3r.h).
    fn gcodeviewer_app_name(&self) -> &'static str;

    /// `GCODEVIEWER_APP_KEY` (libslic3r.h).
    fn gcodeviewer_app_key(&self) -> &'static str;

    /// `SCALING_FACTOR` (libslic3r.h): the millimetres one coordinate unit stands for.
    fn scaling_factor(&self) -> f64;

    /// Whether `coord_t` (libslic3r.h) is `int32_t`, not `int64_t`: arithmetic the C++ does in coord_t then wraps at 32 bits.
    fn coord_t_is_int32(&self) -> bool;

    /// Whether `VoronoiDiagram::detect_known_issues()` (Geometry/Voronoi.cpp) also looks for parabolic edges without a focus
    /// point and for a diagram that is not planar, and has the input rotated where it finds one.
    fn voronoi_issues_of_parabolic_edges_and_planarity(&self) -> bool;

    /// Whether `MedialAxis::build()` (Geometry/MedialAxis.cpp) closes an input without a valid Voronoi diagram and tries once more.
    fn medial_axis_closes_invalid_input(&self) -> bool;

    /// Whether `VoronoiDiagram::copy_to_local()` (Geometry/Voronoi.cpp) sets `m_is_modified`, so that the check of a diagram
    /// of rotated input looks at that diagram from the first angle on, and not only from the second.
    fn voronoi_copy_to_local_sets_modified(&self) -> bool;

    /// Whether `EdgeGrid::Grid::visit_cells_intersecting_line()` (EdgeGrid.hpp) clamps the end points of the line into the
    /// grid before it walks the cells, instead of taking them as they are.
    fn edge_grid_clamps_line_to_grid(&self) -> bool;

    /// What Lightning's `lineSegmentPolygonsIntersection` (TreeNode.cpp) compares against first. Its
    /// `Visitor::intersection_pt` is left uninitialised and is read before it is first written (Bambu Studio and
    /// Snapmaker Orca TreeNode.cpp:166, OrcaSlicer TreeNode.cpp:175), so the first comparison reads whatever the
    /// stack holds, which depends on the compiled program. The answer says whether the point is on the stack in the
    /// engine's reference build, where a call of `Node::realign` finds the x of the intersection found before. In the
    /// others it is kept in registers, and the start is taken as zero.
    fn lightning_intersection_starts_from_the_stack(&self) -> bool;

    /// `TreeSupportMeshGroupSettings(const PrintObject &print_object)` (Support/TreeSupportCommon.hpp): the settings of
    /// the organic tree support of one object, which each engine reads from its own options.
    fn tree_support_mesh_group_settings(
        &self,
        print_object: &crate::print::faithful::PrintObject,
        print: &crate::print::faithful::Print,
    ) -> crate::flow::FlowResult<crate::support::tree_support_common::TreeSupportMeshGroupSettings>;

    /// Whether the `polygons_simplify()` calls of the organic tree support (TreeSupport3D.cpp, TreeModelVolumes.cpp)
    /// end in a strictly simple Clipper union. Snapmaker Orca passes `polygons_strictly_simple`, which is false
    /// (TreeSupportCommon.hpp); Bambu Studio's polygons_simplify() always is (clipper.hpp SimplifyPolygons).
    fn tree_support_polygons_strictly_simple(&self) -> bool;

    /// Whether `TreeModelVolumes` (Support/TreeModelVolumes.cpp) adds the outline of a wide ring around the bed (and
    /// the wrapping detection area) to the outline of every layer, so that the collisions keep the trees on the bed.
    fn tree_model_volumes_adds_machine_borders(&self) -> bool;

    /// The part of `increase_single_area()` (Support/TreeSupport3D.cpp) after the radius has caught up: whether a
    /// branch that goes to the bed grows towards `bp_radius` (its `elephant_foot_increases`). `valid_with_radius` is
    /// the function's `validWithRadius`, given the element and the radius it reads.
    fn tree_support_increase_bp_foot(
        &self,
        config: &crate::support::tree_support_common::TreeSupportSettings,
        layer_idx: crate::support::tree_support_common::LayerIndex,
        current_elem: &mut crate::support::tree_support_3d::SupportElementState,
        radius: &mut crate::Coord,
        valid_with_radius: &dyn Fn(crate::Coord, &crate::support::tree_support_3d::SupportElementState, crate::Coord) -> bool,
    );

    /// The part of `increase_areas_one_layer()` (Support/TreeSupport3D.cpp) that adds the growth towards `bp_radius`
    /// to the movement speeds of a branch close to the bed.
    #[allow(clippy::too_many_arguments)]
    fn tree_support_bp_foot_extra_speed(
        &self,
        volumes: &crate::support::tree_model_volumes::TreeModelVolumes,
        config: &crate::support::tree_support_common::TreeSupportSettings,
        layer_idx: crate::support::tree_support_common::LayerIndex,
        elem: &crate::support::tree_support_3d::SupportElementState,
        parent: &crate::support::tree_support_3d::SupportElementState,
        ceiled_parent_radius: crate::Coord,
        extra_speed: &mut crate::Coord,
        extra_slow_speed: &mut crate::Coord,
    );

    /// `merge_influence_areas_two_elements()` (Support/TreeSupport3D.cpp): how far the thinner of two branches is
    /// grown to test whether it merges with the thicker one, from the radius of the thicker one and the difference of
    /// the two radii.
    fn tree_support_merge_reach(
        &self,
        config: &crate::support::tree_support_common::TreeSupportSettings,
        bigger_radius: crate::Coord,
        real_radius_delta: crate::Coord,
    ) -> crate::Coord;

    /// Whether `make_expolygons()` (TriangleMeshSlicer.cpp) removes the short backtracks of the united loops before it
    /// closes them with `offset2_ex`, when it both grows and shrinks.
    fn triangle_mesh_slicer_removes_short_backtracks(&self) -> bool;

    /// `coplanar_edges()` (TriangleMeshSlicer.cpp of OrcaSlicer), from the mesh, the edges of its faces and `params.trafo` (its
    /// matrix, row after row): the edges between triangles of one plane, whose points `slice_mesh()` leaves out of its loops.
    /// `None`: the engine keeps them.
    fn triangle_mesh_slicer_coplanar_edges(&self) -> Option<CoplanarEdges>;

    /// Whether `slice_make_lines()` and `slice_slabs_make_lines()` (TriangleMeshSlicer.cpp) sort the lines of each layer, so that
    /// the loops do not depend on the order the threads of the C++ add them in.
    fn triangle_mesh_slicer_sorts_lines(&self) -> bool;

    /// Whether `Point(double x, double y)` (Point.hpp) rounds with `std::round`, halves away from zero, instead of with
    /// `lrint`, halves to even.
    fn point_rounds_half_away(&self) -> bool;

    /// Whether the engine is built with the Eigen 3.3 of its own sources. The sum of three `float` products is
    /// `x + (y + z)` there (Redux.h `redux_novec_unroller`); the later versions take the first two as a packet,
    /// `(x + y) + z`, and fuse the third product of a dot product (InnerProduct.h).
    fn eigen_3_3(&self) -> bool;

    /// Whether `ConfigOptionBool::deserialize` (Config.hpp) takes the first value of a list, as OrcaSlicer's does.
    fn config_option_bool_reads_first_of_list(&self) -> bool;

    /// Whether `ConfigOptionPoints::deserialize` (Config.hpp) refuses the syntax of an exclusion volume (`|`, `;`, `..`), which
    /// OrcaSlicer has an option of its own for.
    fn config_option_points_refuse_volumes(&self) -> bool;

    /// The ClipperLib the engine's polygon operations run on (the head of its clipper.cpp).
    fn clipper_lib(&self) -> ClipperLib;

    /// The functions of ClipperUtils.cpp of an engine whose polygon operations run on Clipper2; none for the others,
    /// whose ClipperUtils.cpp is `crate::clipper_utils` over `crate::clipper`.
    fn clipper_utils(&self) -> Option<&'static dyn crate::clipper_utils::cpp::Clipper2Utils>;

    /// `PrintConfigDef::PrintConfigDef()` (PrintConfig.cpp): the engine's table of settings. `def` holds
    /// Bambu Studio's; an engine whose table differs removes, changes and adds options.
    fn print_config_def(&self, def: &mut PrintConfigDef);

    /// `cli_actions_config_def`, `cli_transform_config_def` and `cli_misc_config_def` (PrintConfig.cpp): the options of the
    /// engine's command line that are no print settings.
    fn cli_config_defs(&self) -> crate::cli_config_def::CliConfigDefs;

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

    /// `DynamicPrintConfig::handle_legacy_composite(const std::map<std::string, std::string> &key_values)` (PrintConfig.hpp
    /// of Bambu Studio from `7aff212` on): the conversions of old settings that need the keys of the file (version, name,
    /// inherits), made at the end of `ConfigBase::load_from_json()` and `load_string_map()`. An engine whose Config.cpp
    /// makes no such call keeps this answer.
    fn handle_legacy_composite_key_values(&self, config: &mut DynamicPrintConfig, key_values: &BTreeMap<String, String>) -> CfgResult<()> {
        let _ = (config, key_values);
        Ok(())
    }

    /// `ConfigBase::load_from_json` (Config.cpp): what becomes of the array `values` of the option `optdef`.
    fn load_from_json_array(&self, optdef: Option<&ConfigOptionDef>, values: &[crate::config::JsonValue]) -> crate::config::JsonArray;

    /// `ConfigBase::load_from_json` (Config.cpp): what becomes of a key that not every engine takes the same.
    fn load_from_json_key(&self, key: &str) -> crate::config::JsonKey;

    /// cli_snapmaker.cpp `convert_flow_type_spelling`: the flow types of a settings file in the spelling of another engine,
    /// read as this engine's own. Each is put into `config` and taken out of the substitutions of `context`.
    fn convert_flow_type_spelling(
        &self,
        config: &mut crate::print_config::config_def::DynamicPrintConfig,
        context: &mut crate::config::ConfigSubstitutionContext,
    ) -> Vec<FlowTypeConversion>;

    /// Whether `ConfigBase::load_from_json` and `load_string_map` (Config.cpp) give the auxiliary fans the values of other
    /// fans where a file has none for them, and take a `reduce_infill_retraction` of 0 as a mode.
    fn config_base_converts_fan_settings(&self) -> bool;

    /// Whether the `operator==` of the settings made of doubles (Config.hpp) is `is_approx()`: the single ones, those that may
    /// be a percentage, and the lists that may hold "nil".
    fn config_compares_floats_approximately(&self) -> bool;

    /// Whether `escape_strings_cstyle` (Config.cpp) puts a text that holds a semicolon in quotes.
    fn config_quotes_semicolons(&self) -> bool;

    /// The names of the engine in the front end's sentences and records.
    fn front_end_names(&self) -> FrontEndNames;

    /// Whether result.json names the nozzle of each filament on a printer with several (cli_plate_report.cpp:152-170).
    fn plate_report_names_nozzles(&self) -> bool;

    /// Whether result.json names the nozzle of the rack each filament printed with (cli_plate_report.cpp:173-183).
    fn plate_report_names_rack_nozzles(&self) -> bool;

    /// Whether the front end lists the replaced settings and the warnings of the plates in result.json with a class of their
    /// own (`strict_mode` and `warnings`, cli_result_json.cpp:278-306), and says each replaced setting on stderr
    /// (cli_engine_events.cpp:129-147).
    fn front_end_lists_classed_warnings(&self) -> bool;

    /// The percentages `PrintObject::slice()` reports (PrintObjectSlice.cpp).
    fn slicing_status_percents(&self) -> &'static [usize];

    /// Whether `Print::process()` slices every object before it makes the walls of the first (Print.cpp:3506-3533 of
    /// OrcaSlicer), or each object's walls after its slices (Print.cpp:1920-1931).
    fn print_slices_objects_first(&self) -> bool;

    /// The exception of `Flow::with_spacing()` (Flow.cpp) for a line narrower than its layer is high: `typeid(e).name()` and
    /// `what()`.
    fn with_spacing_exception(&self) -> (&'static str, &'static str);

    /// Whether the front end lays a run's settings over the filament options of cli_filament_config.cpp
    /// `set_default_config` as well as over `FullPrintConfig::defaults()` (cli_load_slice_inputs.cpp:1243-1253).
    fn front_end_sets_filament_defaults(&self) -> bool;

    /// cli_named_presets.cpp:36-45 `this_engine_profiles_dir`: the engine's own presets beside the program in `exe_dir`.
    fn engine_profiles_dir(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf>;

    /// cli_preset_staging.cpp:200-225 `engine_resources_root`: the engine's own data files beside the program in `exe_dir`.
    fn engine_resources_root(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf>;

    /// desktop_presets.cpp:435-503 `desktop_bed_type`: the plate type the application selects for a picked printer, as a
    /// `BedType`, and the reason.
    fn desktop_bed_type(&self, printer: &crate::desktop_presets::PickedPrinter<'_>) -> (i32, String);

    /// cli_engine_events.cpp:247-304 `slice_warning_sentence` with `bed_temperature_detail` before it: what the application
    /// says for a warning of the G-code, or the warning's own text when it has no words for it. `config` is
    /// `Print::full_print_config()`.
    fn slice_warning_sentence(&self, key: &str, config: &DynamicPrintConfig, used_extruders: &[usize]) -> String;

    /// What the front end adds to the sentence of a check that refused the print, where only this engine has it
    /// (cli_plate_print.cpp:903-957). `applied` makes the print as `Print::apply()` left it; `tower_misfit` says why the prime tower
    /// does not fit the bed.
    fn add_validation_advice(
        &self, validation: &crate::print_base::StringObjectException, config: &DynamicPrintConfig,
        applied: &dyn Fn() -> Option<crate::print::faithful::Print>, tower_misfit: &crate::app_slice::PrimeTowerMisfit, message: &mut String,
    );

    /// PrintConfig.hpp `get_bed_temp_key`: the setting with the temperature of a plate, empty for one without.
    fn bed_temp_key(&self, bed_type: i32) -> String;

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

    /// `generate_print_object_regions()` and `verify_update_print_object_regions()` (PrintApply.cpp): the options that name the
    /// filament of a painted region.
    fn painted_region_filament_keys(&self) -> &'static [&'static str];

    /// `unsigned int PrintRegion::extruder(FlowRole role) const` (PrintRegion.cpp): the 1-based filament a region prints a
    /// role with, from the region's options `m_config`. OrcaSlicer has a filament for each kind of wall and of solid infill.
    fn region_extruder(&self, m_config: &crate::print_config::config_def::DynamicPrintConfig, role: crate::flow::FlowRole) -> Result<u32, String>;

    /// `segmentation_by_painting()` (MultiMaterialSegmentation.cpp): whether the painted triangles are projected in the frame of
    /// the slices, `(trafo_sliced() * get_matrix()).cast<float>()`; if not, the lines of `trafo().cast<float>() *
    /// get_matrix().cast<float>()` are moved by `center_offset()` after.
    fn paint_is_projected_in_the_frame_of_the_slices(&self) -> bool;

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

    /// The commands besides `G0` to `G3` whose `Z` `GCodeProcessor::get_last_z_from_gcode` (GCodeProcessor.cpp) reads,
    /// each with the space after it.
    fn g_code_processor_last_z_commands(&self) -> &'static [&'static str];

    /// Whether `ModelObject::raw_indexed_triangle_set` (Model.cpp) points the triangles of a volume at the volume's own
    /// vertices. Without it the triangles of every volume after the first index the vertices of the volumes before it.
    fn raw_indexed_triangle_set_offsets_volumes(&self) -> bool;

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

    /// `Flow LayerRegion::flow(FlowRole role, double layer_height) const` (LayerRegion.cpp).
    fn layer_region_flow(&self, this: &crate::layer::LayerRegion, role: crate::flow::FlowRole, layer_height: f64) -> crate::Result<crate::flow::Flow>;

    /// `Flow LayerRegion::bridging_flow(FlowRole role, bool thick_bridge) const` (LayerRegion.cpp); `layer_height` is
    /// `this->layer()->height`.
    fn layer_region_bridging_flow(
        &self,
        this: &crate::layer::LayerRegion,
        role: crate::flow::FlowRole,
        thick_bridge: bool,
        layer_height: f64,
    ) -> crate::Result<crate::flow::Flow>;

    /// `void PrintObject::slice_volumes()` (PrintObjectSlice.cpp), its end: the interlocking beams, then the XY contour and
    /// hole size compensation, the Elephant foot compensation and `Layer::make_slices()`; then `fix_slicing_errors()` of
    /// `PrintObject::slice()`. The function takes the object and `num_extruders > 1 && this->is_mm_painted()`. `None`: the steps
    /// `PrintObject::slice()` of this crate has, Bambu Studio's, which do not repair the layers of the live print.
    fn make_slices_compensated(&self) -> Option<fn(&mut crate::print_object::PrintObject, bool) -> crate::Result<()>>;

    /// The lines that `static Points spreadDotsArea(const ExPolygon &polygons, Point grid_size)` (Interlocking/VoxelUtils.cpp)
    /// puts its dots on: the engine's `ipAlignedRectilinear` at 90 degrees, solid, its lines not connected. `spacing` is
    /// `unscaled(grid_size.x())`.
    fn spread_dots_lines(&self, polygons: &crate::geometry::ExPolygon, spacing: f64) -> crate::Result<Vec<crate::geometry::Polyline>>;

    /// Whether the filament, the brim and the supports of an object painted with several filaments come from the project's
    /// Model, as those of an object without paint do, and whether a project of several objects with a painted seam keeps
    /// them apart. Every engine's C++ does that; the shared 3MF path has older steps for Bambu Studio's painted objects,
    /// whose G-code is compared with them.
    fn painted_objects_read_the_model(&self) -> bool;

    /// Whether the seam placer reads the exact edges of a painted seam and the surface that is not green
    /// ([`crate::print_object::SeamPainting`]), and turns the triangles of mirrored parts right (`fix_left_handed` of
    /// `its_transform`): OrcaSlicer's SeamPlacer.cpp 958-1010 and 1098-1176.
    fn seam_placer_reads_exact_paint(&self) -> bool;

    /// Whether a part of an object can say where its seam goes ("Precise Seam": the `PreciseSeam*` types of
    /// [`crate::model::ModelVolumeType`]): OrcaSlicer's GCode/PreciseSeam.cpp.
    fn has_precise_seam_modifiers(&self) -> bool;

    /// `trafo_for_bbox()` (PrintApply.cpp): whether the box of a part, which tells the parts that may overlap from those that
    /// cannot, lies where the part is in its object. `false`: every box is laid around the origin, so that all parts of an object
    /// seem to overlap.
    fn part_boxes_in_place(&self) -> bool;

    /// `slices_to_regions()` (PrintObjectSlice.cpp): which of two overlapping parts of an object keeps the overlap.
    fn overlap_carving(&self, config: &crate::print_config::config_def::DynamicPrintConfig) -> crate::print_object_slice::OverlapCarving;

    /// `Print::apply()` (PrintApply.cpp): whether an object painted with several filaments gets a region for every filament of
    /// the job. `false`: for the filaments it is painted with only.
    fn painted_regions_of_every_filament(&self) -> bool;

    /// `Print::apply()` (PrintApply.cpp), `num_total_filaments` of Snapmaker Orca: how many filaments an object or a part may
    /// name. `num_extruders` is the number of loaded ones; mixed filaments come after them where `config` defines some.
    fn num_total_filaments(&self, num_extruders: usize, config: &crate::print_config::config_def::DynamicPrintConfig) -> usize;

    /// `Print::apply()` (PrintApply.cpp): the highest painted filament an object gets a region for. OrcaSlicer has no limit (2163-2172):
    /// paint of a filament the job does not have gives a region too.
    fn highest_painted_filament(&self, num_extruders: usize, config: &crate::print_config::config_def::DynamicPrintConfig) -> usize {
        self.num_total_filaments(num_extruders, config)
    }

    /// `_BBS_3MF_Importer::_load_model_from_file()` (bbs_3mf.cpp): the highest filament an object of a project may name, from
    /// the settings of the project. An object that names a higher one prints with the default filament.
    fn max_filament_id_of_project(&self, project: &crate::print_config::config_def::DynamicPrintConfig) -> i32;

    /// `append_mixed_component_extruders()` (PrintApply.cpp of Snapmaker Orca): adds to `painting_extruders`, the filaments
    /// (from 1) that an object is painted with, the loaded filaments that a mixed one among them is made of.
    fn append_mixed_component_extruders(
        &self,
        painting_extruders: &mut Vec<u32>,
        num_extruders: usize,
        config: &crate::print_config::config_def::DynamicPrintConfig,
    );

    /// `apply_mm_segmentation()` with `multi_material_segmentation_by_painting()` (PrintObjectSlice.cpp,
    /// MultiMaterialSegmentation.cpp): the slices of an object painted with several filaments, split among the regions of the
    /// filaments. `None`: the steps `PrintObject::slice()` of this crate has, Bambu Studio's.
    fn apply_mm_segmentation(&self) -> Option<fn(&mut crate::print_object::PrintObject) -> crate::Result<()>>;

    /// `PrintObject::apply_conical_overhang()` (PrintObjectSlice.cpp), before the painted filaments: `make_overhang_printable` of
    /// the forks.
    fn apply_conical_overhang(&self) -> Option<fn(&mut crate::print_object::PrintObject) -> crate::Result<()>>;

    /// The steps of `PrintObject::slice_volumes()` (PrintObjectSlice.cpp of Snapmaker Orca) between the two segmentations, for
    /// the regions that print with a mixed filament. `None`: the engine has none.
    fn apply_mixed_region_surface_offsets(&self) -> Option<fn(&mut crate::print_object::PrintObject) -> crate::Result<()>>;

    /// `apply_fuzzy_skin_segmentation()` with `fuzzy_skin_segmentation_by_painting()` (PrintObjectSlice.cpp,
    /// MultiMaterialSegmentation.cpp): the slices of an object painted with fuzzy skin, split between its regions and those of
    /// their painted fuzzy skin. `None`: the live slice of this crate does not read the painted fuzzy skin, Bambu Studio's. The
    /// result is whether the paint drops the XY size compensation of the object, as painted filaments do.
    fn apply_fuzzy_skin_segmentation(&self) -> Option<fn(&mut crate::print_object::PrintObject) -> crate::Result<bool>>;

    /// Whether an object with painted fuzzy skin and an XY size compensation gets the warning that the compensation is not used
    /// (`PrintObject::slice_volumes()`, PrintObjectSlice.cpp). `applies` is the answer of `apply_fuzzy_skin_segmentation()`:
    /// OrcaSlicer (1437) warns only where the paint moved something, the others always do.
    fn warns_of_xy_compensation_with_fuzzy_paint(&self, applies: bool) -> bool;

    /// The limits at the end of `region_config_from_model_volume()` (PrintObject.cpp) for a region the live path makes without
    /// that function. Nothing for Bambu Studio, whose live path does not have them.
    fn limit_region_config(&self, config: &mut crate::region_config::PrintRegionConfig);

    /// What the front end and the start of `Print::apply` (PrintApply.cpp) change in a job's settings before the engine's classes
    /// are set from them. `None`: the steps `app_slice` has, Bambu Studio's.
    fn config_before_print_apply(&self) -> Option<fn(&mut DynamicPrintConfig, &FrontEndJob<'_>) -> Result<PrintApplySettings, String>>;

    /// Whether the filament switcher and the smart filament assignment that needs it are off unless a flag states them, whatever
    /// the project or its plate saved (cli_load_slice_inputs.cpp `apply_slice_setting_flags`; BambuStudio.cpp 4436-4439,
    /// OrcaSlicer.cpp 1374-1380).
    fn front_end_filament_switcher_off(&self) -> bool;

    /// The lists that number and name the nozzle variants of a setting that holds one value (or two) per variant
    /// (cli_project_load.cpp:71-105 `narrowed_file_value_printed`, by the engine's `*_options_with_variant`); `None` for
    /// any other setting, and for an engine without such lists.
    fn variant_index_keys(&self, key: &str) -> Option<(&'static str, &'static str)>;

    /// What the front end settles between the settings and the flags before it lays the flags over the settings
    /// (cli_load_slice_inputs.cpp `apply_slice_setting_flags`): it may add flags to `flags`, or refuse them.
    fn front_end_settles_flags(
        &self, config: &DynamicPrintConfig, flags: &mut std::collections::BTreeMap<String, String>,
    ) -> Result<(), crate::app_slice::plate_checks::PlateRefusal>;

    /// Whether a project with the engine's own settings is sliced from its loaded Model (`app_slice::project`): one
    /// `Print::apply` over the plate's objects. An engine that says no merges the project's parts into one mesh first.
    fn slices_project_from_model(&self) -> bool;

    /// Whether the steps of a print after its supports (the prime tower, the skirt, the brim, the export) run on the `Print` that
    /// `Print::apply` made of a loaded Model. An engine that says no has its own (`print_process_wipe_tower`,
    /// `print_process_skirt_brim`, `export_gcode`), which read the live print and its model.
    fn finishes_applied_print(&self) -> bool;

    /// What the engine's reader of a 3MF project (Format/bbs_3mf.cpp) reads in its own way.
    fn project_reader(&self) -> &'static ProjectReader;

    /// What the command line makes of a project's settings once it has read the file (src/cli_load_project_archive.cpp), where
    /// the engine has steps of its own. `None`: Bambu Studio's (`app_slice::project`).
    fn load_project_settings(&self) -> Option<LoadProjectSettings>;

    /// The placeholders of Bambu Studio's custom G-code the engine has no value for, each with what to write instead
    /// (src/cli_legacy_gcode.cpp `bambu_only_gcode_placeholder`).
    fn front_end_unbound_gcode_placeholders(&self) -> &'static [(&'static str, &'static str)];

    /// `PrintObject::is_support_necessary()` (PrintObject.cpp), which `generate_support_material()` asks for an object
    /// without supports. `None`: the print warns of no object that needs them.
    fn support_need_check(&self) -> Option<crate::support::support_need::SupportNeedCheck>;

    /// What the command line says about a plate between `Print::apply` and `Print::validate`, and what it refuses there
    /// (cli_plate_print.cpp). `None`: the records `PlateFilamentNotDefined`, `MoreFilamentsThanToolheads` and
    /// `ToolheadMapNeeded` of these lines are not written.
    fn check_applied_plate(&self) -> Option<fn(&crate::app_slice::plate_checks::AppliedPlate<'_>) -> Result<(), crate::app_slice::plate_checks::PlateRefusal>>;

    /// The filament of an object or a part that states none, or one the project does not have: `ModelVolume::extruder_id()`
    /// (Model.cpp) and `_BBS_3MF_Importer::_load_model_from_file` (bbs_3mf.cpp). 0 stands for the filaments of the print's settings.
    fn model_default_filament(&self) -> i32;

    /// Whether the front end takes an object that a project puts on filament 1 as one without a filament of its own, whose
    /// features keep the filaments the print's settings give them.
    ///
    /// FIDELITY-NOTE: no engine does so (`apply_to_print_region_config` in PrintObject.cpp takes every `extruder` but 0). Bambu
    /// Studio's answer is what the port does today. It differs from the C++ where the print has a feature filament above 1.
    fn front_end_takes_filament_one_as_default(&self) -> bool;

    /// Whether the front end assigns the filaments to the nozzles of the printer (cli_filament_config.cpp
    /// `apply_explicit_nozzle_mapping`, with the options `filament_map_mode` and `filament_nozzle_map`).
    fn front_end_maps_filaments_to_nozzles(&self) -> bool;

    /// TriangleSelector.hpp or Model.hpp, `EnforcerBlockerType::ExtruderMax`: the last filament a model can print with.
    fn last_filament(&self) -> i32;

    /// How the command line takes `--filament-map` and its mode (src/cli_filament_map.cpp); `None` where the engine's plates
    /// carry no map.
    fn front_end_filament_map_rules(&self) -> Option<crate::app_slice::FilamentMapRules>;

    /// Whether a filament has values for several extruder variants, which `filament_extruder_variant` and
    /// `filament_self_index` name (Print.cpp `update_filament_self_index_cache`).
    fn filament_has_extruder_variants(&self) -> bool;

    /// Whether a place in the list of filaments can be a mix of others (`filament_is_mixed`, `filament_mixed_components`).
    fn filament_slots_can_be_mixed(&self) -> bool;

    /// Whether a filament can ask for a nozzle of its own diameter (`filament_diameter_map`).
    fn filaments_select_nozzle_diameter(&self) -> bool;

    /// Whether the grouping of filaments on nozzles (FilamentGroup.cpp) knows the diameter of each nozzle and how many
    /// filaments it can take, leaves out the nozzles that can take none, and limits a group to the filaments of the print
    /// where nothing else limits it.
    fn filament_group_knows_nozzle_capacity(&self) -> bool;

    /// Whether the layers of a print whose filaments all lack a nozzle keep their filaments in the order given
    /// (ToolOrderUtils.cpp `reorder_filaments_for_multi_nozzle_extruder`).
    fn layers_without_nozzle_keep_their_filaments(&self) -> bool;

    /// Whether an extruder's nozzles are visited in ascending order after the one that printed last, instead of round
    /// from that one (the same function; the two differ from three nozzles on).
    fn nozzles_after_the_last_used_ascend(&self) -> bool;

    /// What the front end does with the filaments of a project that moved to another printer (cli_plate_print.cpp:337-347).
    /// `None`: they all stay.
    fn front_end_trims_filaments_for_switch(&self) -> Option<TrimFilamentsForSwitch>;

    /// Whether the front end turns off the prime tower of a plate that prints one filament (cli_plate_settings.cpp
    /// `disable_unused_prime_tower`).
    fn front_end_disables_unused_prime_tower(&self) -> bool;

    /// Whether the front end puts the prime tower back inside the plate when it loads a project or model files
    /// (cli_load_slice_inputs.cpp `put_project_towers_inside_plate`).
    fn front_end_puts_towers_inside_plate(&self) -> bool;

    /// The prime tower of a plate with two filaments and more as the front end estimates it for its refusals
    /// (cli_plate_arrange.cpp `downward_plate_bbox`). `None`: the plate prints none.
    fn front_end_prime_tower_box(&self, model: &crate::model::Model, config: &DynamicPrintConfig, plate_index: usize, bed: &crate::app_slice::TowerBed) -> Option<crate::app_slice::PrimeTowerBox>;

    /// Whether the plate's bed check reads each extruder's own area (`extruder_printable_area` and
    /// `extruder_printable_height`; cli_plate_arrange.cpp `check_objects_inside_bed`, cli_filament_map.cpp
    /// `extruder_reach_refusal`). An engine whose BuildVolume has one area says no.
    fn front_end_checks_extruder_areas(&self) -> bool;

    /// The state of a part against the bed, placed by `matrix` (Model.cpp `ModelObject::update_instances_print_volume_state`,
    /// `ModelInstance::calc_print_volume_state` of the OrcaSlicer family).
    fn volume_print_state(
        &self,
        vol: &crate::model::ModelVolume,
        matrix: &crate::geometry::geometry::Transform3d,
        build_volume: &crate::build_volume::BuildVolume,
    ) -> crate::build_volume::ObjectState;

    /// What `Print::export_cached_data` stores of a slicing in the engine's own way.
    fn cached_data_format(&self) -> &'static crate::print::cached_data::CachedDataFormat;

    /// What the engine's writer of a 3MF project (Format/bbs_3mf.cpp) writes in its own way.
    fn project_writer(&self) -> &'static ProjectWriter;

    /// Whether the front end corrects the filament volumes in the header of the G-code to cm3 (cli_plate_report.cpp
    /// `correct_filament_volume_line`).
    fn front_end_states_filament_volume_in_cm3(&self) -> bool;

    /// `void Layer::make_perimeters()` (Layer.cpp): the walls, the gap fill and the fill surfaces of every region of the layer,
    /// with `LayerRegion::make_perimeters` and PerimeterGenerator.cpp below it. `object_layers` is described at
    /// `Layer::make_perimeters_in_object`.
    fn layer_make_perimeters(&self, this: &mut crate::layer::Layer, object_layers: Option<&[crate::layer::Layer]>) -> crate::Result<()>;

    /// Whether `layer_make_perimeters` reads another layer of the object than its own for a reason that the shared code does
    /// not know. The caller then hands it a copy of all the layers.
    fn make_perimeters_reads_object_layers(&self, config: &crate::print_config::PrintObjectConfig) -> bool;

    /// The width `BeadingStrategyFactory::makeStrategy` (BeadingStrategyFactory.cpp) gives its `DistributedBeadingStrategy`.
    fn beading_strategy_optimal_width(&self, preferred_bead_width_outer: crate::Coord, preferred_bead_width_inner: crate::Coord, max_bead_count: crate::Coord) -> crate::Coord;

    /// What `simplify(Polygon &, ...)` (Arachne/WallToolPaths.cpp) takes for nothing in an outline.
    fn wall_tool_paths_simplify_tolerances(&self) -> crate::arachne::wall_tool_paths::SimplifyTolerances;

    /// Whether `WallToolPaths::getRegionOrder` (Arachne/WallToolPaths.cpp) has a rule of its own for the odd lines: they come
    /// after the walls with a lower inset around them, whatever the order of the walls.
    fn region_order_lets_odd_lines_wait(&self) -> bool;

    /// Whether `WideningBeadingStrategy::compute` (Arachne/BeadingStrategy/WideningBeadingStrategy.cpp) answers with one
    /// bead as wide as the place.
    fn widening_beading_strategy_makes_one_bead(&self, strategy: &crate::arachne::beading_strategy::widening_beading_strategy::WideningBeadingStrategy, thickness: crate::Coord, bead_count: crate::Coord) -> bool;

    /// Whether `SkeletalTrapezoidation::constructFromPolygons` (Arachne/SkeletalTrapezoidation.cpp) leaves the graph empty
    /// where the Voronoi diagram could not be repaired.
    fn invalid_voronoi_diagram_has_no_walls(&self) -> bool;

    /// `ExtrusionLine::simplify()` (Arachne/utils/ExtrusionLine.cpp): removes the junctions of a wall that bend it by less
    /// than the resolution.
    fn extrusion_line_simplify(&self, this: &mut crate::arachne::utils::extrusion_line::ExtrusionLine, smallest_line_segment_squared: crate::Coord, allowed_error_distance_squared: crate::Coord, maximum_extrusion_area_deviation: crate::Coord);

    /// `PrintObject::prepare_infill()` (PrintObject.cpp): the types of the surfaces, the shells, the bridges and the infill
    /// combined over several layers, from the slices and the perimeters.
    fn print_object_prepare_infill(&self, this: &mut crate::print_object::PrintObject) -> crate::Result<()>;

    /// `PrintObject::infill()` (PrintObject.cpp) with `Layer::make_fills()` (Fill/Fill.cpp) below it: the fills of every
    /// layer.
    fn print_object_infill(&self, this: &mut crate::print_object::PrintObject) -> crate::Result<()>;

    /// The id (`ObjectBase::s_last_id`) that the first object of the model files gets in the engine's program, and how many ids
    /// each file takes: its reader's model, object and volume with their settings and painted facets, and the copies of them.
    /// Measured on 1, 2, 3, 4, 6 and 8 files (`; model label id`, and the ids of the objects in result.json).
    fn ids_of_a_model_file(&self) -> (usize, usize);

    /// The painted facets of a part's texture displacement (`TEXTURE_DISPLACEMENT_MAX_LAYERS`, Model.hpp), which take an id each.
    fn texture_displacement_layers(&self) -> usize;

    /// What Auto Orient weighs and prints (Orient.cpp / Orient.hpp).
    fn orient_rules(&self) -> crate::orient::OrientRules;

    /// Whether the mesh simplification leaves out a collapse that breaks the link condition (`breaks_link_condition`,
    /// QuadricEdgeCollapse.cpp).
    fn simplify_keeps_link_condition(&self) -> bool;

    /// Whether the refusal of a plate without an object inside names `--allow-rotations` after an arrangement without rotations
    /// (cli_plate_arrange.cpp:177-181).
    fn refusal_names_allow_rotations(&self) -> bool;

    /// The belt printer of these settings (OrcaSlicer's `belt_printer`): it slices in a frame turned by the tilt of its belt.
    fn belt(&self, print_config: &crate::print_config::config_def::DynamicPrintConfig) -> Option<&'static dyn Belt>;

    /// `LayerRanges` (PrintApply.cpp): the height ranges of an object are scaled by the filaments' shrinkage, as the object is.
    fn height_ranges_follow_shrinkage(&self) -> bool;

    /// The height of an object that its layers are made for (`PrintObject::update_slicing_parameters`): over all its instances, or
    /// that of the first one in OrcaSlicer's `ModelObject::max_z`.
    fn model_object_max_z(&self, object: &crate::model::ModelObject) -> f64;

    /// The height over its bottom at which every layer of an object but the first is cut, where that is not its middle:
    /// OrcaSlicer's `compute_slice_z` (PrintObjectSlice.cpp).
    fn object_slice_z_offset(&self, region_configs: &[crate::print_config::config_def::DynamicPrintConfig]) -> Option<f64>;

    /// `PrintObject::ironing()` (PrintObject.cpp) with `Layer::make_ironing()` (Fill/Fill.cpp) below it.
    fn print_object_ironing(&self, this: &mut crate::print_object::PrintObject) -> crate::Result<()>;

    /// `Print::validate()` (Print.cpp) of the print the program slices: the exception that stops it, with an empty text
    /// where nothing does. `warnings` gets what does not stop it.
    fn print_validate(
        &self,
        this: &crate::print::Print,
        warnings: Option<&mut Vec<crate::print_base::StringObjectException>>,
    ) -> crate::print_base::StringObjectException;

    /// The hulls `Print::validate()` hands back for a print by object of `model` with the configuration `config`: those of
    /// the objects that stand too close to another one, and those of the objects that are too tall, with the height they
    /// may have. `several_objects` says that the live print has more than one object.
    fn print_by_object_collisions(
        &self,
        model: &crate::model::Model,
        config: &crate::print_config::config_def::DynamicPrintConfig,
        several_objects: bool,
    ) -> (Vec<crate::geometry::Polygon>, Vec<(crate::geometry::Polygon, f32)>);

    /// Whether `Print::validate()` hands back such hulls for a print by layer too.
    fn layered_print_has_collisions(&self) -> bool;

    /// `Print::extruders()` (Print.cpp): the 0-based filaments the print uses, sorted.
    fn print_extruders(&self, print: &crate::print::faithful::Print, conside_custom_gcode: bool) -> Vec<u32>;

    /// `PrintObject::estimate_curled_extrusions()` (PrintObject.cpp) of every object, after the walls and before the fills: the
    /// extrusions that curl up, in `Layer::curled_lines`. Bambu Studio has no such step.
    fn print_estimate_curled_extrusions(&self, this: &mut crate::print::Print) -> crate::Result<()>;

    /// `PrintObject::contour_z()` (PrintObject.cpp) of every object that asks for it, after the ironing and before the supports:
    /// OrcaSlicer's paths that follow the surface of the model. Bambu Studio and Snapmaker Orca have no such step.
    fn print_contour_z(&self, this: &mut crate::print::Print) -> crate::Result<()>;

    /// The step `psWipeTower` of `Print::process()` (Print.cpp): the order of the filaments on every layer and the prime
    /// tower. The supports are done, the brim, the skirt and the simplified toolpaths are not.
    fn print_process_wipe_tower(&self, this: &mut crate::print::Print) -> crate::Result<()>;

    /// The step `psSkirtBrim` of `Print::process()` (Print.cpp) of an engine whose export reads its own skirt. The shared
    /// step has made the brim; the toolpaths are not simplified yet.
    fn print_process_skirt_brim(&self, this: &mut crate::print::Print) -> crate::Result<()>;

    /// `bool PrintObject::has_brim() const` (Print.hpp) of an object of the model. `config` holds the object's `brim_type`,
    /// `brim_width` and `raft_layers`.
    fn print_object_has_brim(&self, config: &DynamicPrintConfig, object: &crate::model::ModelObject) -> bool;

    /// `make_brim()` (Brim.cpp) of the print whose first layers are done: the brim of every object and of its supports in print
    /// coordinates, and the area they cover. `obj_print_vec` has the filament of every object's outer wall, `extruder_params`
    /// and `print_speed_map` are the static tables of `Model`.
    #[allow(clippy::too_many_arguments)]
    fn make_brim(
        &self,
        print: &mut crate::print::faithful::Print,
        islands_area: &mut crate::geometry::Polygons,
        brim_map: &mut std::collections::BTreeMap<crate::object_id::ObjectID, crate::extrusion_entity_collection::ExtrusionEntityCollection>,
        support_brim_map: &mut std::collections::BTreeMap<crate::object_id::ObjectID, crate::extrusion_entity_collection::ExtrusionEntityCollection>,
        obj_print_vec: &[(crate::object_id::ObjectID, u32)],
        print_extruders: &[u32],
        extruder_params: &std::collections::BTreeMap<usize, crate::model::ExtruderParams>,
        print_speed_map: &crate::model::GlobalSpeedMap,
    ) -> crate::flow::FlowResult<()>;

    /// The end of `improve_ordering_by_two_exchanges_with_segment_flipping()` (ShortestPath.cpp), below `chain_polylines`:
    /// `out` is the order that two exchanges have shortened. Bambu Studio throws it away.
    fn improve_ordering_by_two_exchanges_with_segment_flipping(&self, polylines: &mut crate::geometry::Polylines, out: crate::geometry::Polylines);

    /// The entities that `chain_and_reorder_extrusion_entities()` (ShortestPath.cpp) keeps: it erases the others before it
    /// chains.
    fn extrusion_entity_has_endpoints(&self, entity: &crate::extrusion_entity::ExtrusionEntityType) -> bool;

    /// `chain_segments_exact()` (ShortestPath.cpp of OrcaSlicer): the shortest chain of 2 to 4 segments, from the first and the
    /// last point of each, whether it may be reversed, and the point to start near. `None`: the engine chains them greedily.
    fn chain_segments_exact(&self) -> Option<ChainSegments>;

    /// `SlicingParameters::create_from_config()` (Slicing.cpp): the layer heights, the gaps and the raft of one object. The
    /// grid and the single nozzle are Bambu Studio's multi-diameter layering, the compensation is
    /// [`Engine::print_shrinkage_compensation`]'s.
    fn slicing_parameters_create_from_config(
        &self,
        print_config: &crate::print_config::config_def::DynamicPrintConfig,
        object_config: &crate::print_config::config_def::DynamicPrintConfig,
        object_height: f64,
        object_extruders: &[u32],
        layer_grid_subdivision: i32,
        layer_grid_multiplier: i32,
        single_diameter_layering_nozzle: f64,
        object_shrinkage_compensation: &crate::geometry::geometry::Vec3d,
    ) -> crate::slicing::SlicingParams;

    /// `SlicingParameters::create_from_config` (Slicing.cpp) of an engine whose function takes the filament of an
    /// automatic raft and the nozzle diameter of the presets (Bambu Studio from 02.09.02, Slicing.hpp 46-48). An engine
    /// without the two arguments answers with [`Engine::slicing_parameters_create_from_config`].
    fn slicing_parameters_create_from_config_with_raft(
        &self,
        print_config: &crate::print_config::config_def::DynamicPrintConfig,
        object_config: &crate::print_config::config_def::DynamicPrintConfig,
        object_height: f64,
        object_extruders: &[u32],
        layer_grid_subdivision: i32,
        layer_grid_multiplier: i32,
        single_diameter_layering_nozzle: f64,
        object_shrinkage_compensation: &crate::geometry::geometry::Vec3d,
        _raft_filament_id: i32,
        _preset_nozzle_diameter: f64,
    ) -> crate::slicing::SlicingParams {
        self.slicing_parameters_create_from_config(
            print_config,
            object_config,
            object_height,
            object_extruders,
            layer_grid_subdivision,
            layer_grid_multiplier,
            single_diameter_layering_nozzle,
            object_shrinkage_compensation,
        )
    }

    /// Whether the settings ask for objects of another size to make up for the shrinkage of a filament
    /// (`Print::shrinkage_compensation()`, Print.cpp). Bambu Studio resizes the slices of a layer instead.
    fn filaments_compensate_shrinkage(&self, full_config: &crate::print_config::config_def::DynamicPrintConfig) -> bool;

    /// `Print::shrinkage_compensation()` (Print.cpp): the scale of every object of the print along each axis, 1 for an engine
    /// without it.
    fn print_shrinkage_compensation(&self, print: &crate::print::faithful::Print) -> crate::geometry::geometry::Vec3d;

    /// `layer_height_profile_from_ranges()` (Slicing.cpp): the height profile of an object from its height ranges.
    fn layer_height_profile_from_ranges(&self, slicing_params: &crate::slicing::SlicingParams, layer_config_ranges: &crate::model::TLayerConfigRanges) -> Vec<f64>;

    /// `generate_object_layers()` (Slicing.cpp): the bottom and the top of every layer of an object.
    fn generate_object_layers(&self, slicing_params: &crate::slicing::SlicingParams, layer_height_profile: &[f64], is_precise_z_height: bool) -> Vec<f64>;

    /// `PrintObject::update_layer_height_profile()` (PrintObject.cpp): the height profile of an object, from the one the maker
    /// drew or from its height ranges. `out_nozzle_range_reset` says that a drawn one was dropped. `print_object` is the
    /// object with its print, where the caller has them.
    fn update_layer_height_profile(
        &self,
        model_object: &crate::model::ModelObject,
        slicing_parameters: &crate::slicing::SlicingParams,
        layer_height_profile: &mut Vec<f64>,
        out_nozzle_range_reset: &mut bool,
        print_object: Option<(&crate::print::faithful::Print, &crate::print::faithful::PrintObject)>,
    ) -> bool;

    /// Whether the settings may give an object other layers than its own height, height ranges and height profile do: the
    /// zones painted with mixed filaments in Snapmaker Orca (PrintObject.cpp `layer_ranges_with_dithering()`).
    fn filaments_may_change_layer_heights(&self, config: &crate::print_config::config_def::DynamicPrintConfig) -> bool;

    /// `PrintObject::_generate_support_material()` (PrintObject.cpp) with Support/ below it: the support layers of one
    /// object. `this` is the object `idx` of `print`, taken out of it.
    fn print_object_generate_support_material(
        &self,
        this: &mut crate::print::faithful::PrintObject,
        idx: usize,
        print: &crate::print::faithful::Print,
        fill_factory: &dyn crate::support::support_common::SupportFillFactory,
    ) -> crate::Result<()>;

    /// `LayerRegion::simplify_path()` (LayerRegion.cpp): whether a path of this role is simplified by fitting arcs to it, in
    /// a print that is not a spiral vase.
    fn path_is_fitted_with_arcs(&self, print_config: &crate::print_config::PrintConfig, role: crate::extrusion_entity::ExtrusionRole) -> bool;

    /// Where the steps of the normal supports (Support/SupportMaterial.cpp) the engines share part.
    fn support_material_rules(&self) -> SupportMaterialRules;

    /// Where the steps of the organic tree supports (Support/TreeSupport3D.cpp, TreeModelVolumes.cpp and
    /// TreeSupportCommon.hpp) the engines share part.
    fn tree_support_rules(&self) -> TreeSupportRules;

    /// `PrintObjectSupportMaterial::trim_support_layers_by_object()` (Support/SupportMaterial.cpp): takes the object and the
    /// gap around it out of the support layers.
    fn trim_support_layers_by_object(
        &self,
        this: &crate::support::support_material::material::PrintObjectSupportMaterial<'_>,
        object: &crate::print::faithful::PrintObject,
        support_layers: &crate::support::support_layer::SupportGeneratorLayersPtr,
        gap_extra_above: f64,
        gap_extra_below: f64,
        gap_xy: f64,
        layer_storage: &mut crate::support::support_layer::SupportGeneratorLayerStorage,
    );

    /// The islands the live layer of a support layer carries in `Layer::lslices` (`live_support_layers_from_faithful`;
    /// the pin keeps the SupportLayer itself): the areas of the support layer inside which `GCode::needs_retraction()`
    /// (GCode.cpp) lets a support travel go without a retraction.
    fn support_layer_live_islands(&self, support_layer: &crate::print::faithful::SupportLayer) -> crate::geometry::ExPolygons;

    /// Whether `PrintObject::detect_overhangs_for_lift()` (PrintObject.cpp) adds the support layer of each object
    /// layer to that layer's overhangs, so that a travel over a support lifts as a travel over an overhang does.
    fn detect_overhangs_for_lift_registers_supports(&self) -> bool;

    /// `line_width` of `PrintObject::detect_overhangs_for_lift()` (PrintObject.cpp), in mm: a `float` in Bambu Studio, a
    /// `double` that may be a share of the first nozzle in the other two.
    fn detect_overhangs_for_lift_line_width(&self, object: &crate::print_object::PrintObject) -> f64;

    /// `ExPolygons expolys = ...` of `DistanceField::DistanceField()` (Fill/Lightning/DistanceField.cpp): the overhang of a
    /// layer of a lightning tree, closed and opened by half a cell to remove dangling lines, before it is sampled.
    fn lightning_distance_field_overhang_areas(&self, current_overhang: &[crate::geometry::Polygon], cell_size: crate::Coord) -> crate::geometry::ExPolygons;

    /// Fill/Lightning/DistanceField.cpp, the constructor: whether the box of the unsupported points is grown to hold every
    /// sample of the overhang, not only the outlines of the layer.
    fn lightning_distance_field_box_holds_samples(&self) -> bool;

    /// PrintObject.cpp `PrintObject::prepare_infill()`: whether a bottom surface on a support without a gap is told from a
    /// bridge (`should_refine_zero_gap_contact`).
    fn refines_zero_gap_contacts(&self) -> bool;

    /// `auto dmr = ...` of `Flow::with_cross_section()` (Flow.cpp): the diameter of the round extrusion that stands for a
    /// flow too small for the height of its layer, from its cross section.
    fn rounded_extrusion_diameter(&self, area: f32) -> f32;

    /// Fill/Lightning/TreeNode.cpp `Node::convertToPolylines(Polylines &, coord_t)`: the seed of the `std::mt19937_64` that
    /// picks the branches a line of the tree rooted at `root` goes on with. None where `rand()` picks them.
    fn lightning_tree_rng_seed(&self, root: &crate::geometry::Point) -> Option<u64>;

    /// `std::string Print::export_gcode(const std::string& path_template, GCodeProcessorResult* result, ...)` (Print.cpp) with
    /// `GCode::do_export()` (GCode.cpp) below it: the G-code of the finished print, written to `output_path`.
    fn export_gcode(&self, print: &crate::print::Print, output_path: &std::path::Path) -> crate::Result<()>;

    /// Whether `PrintConfig`, `PrintObjectConfig` and `PrintRegionConfig` of this crate keep the engine's static
    /// classes beside their fields ([`crate::engine_options::EngineOptions`]): its options are not the fields.
    fn keeps_own_options(&self) -> bool;

    /// The fields of those three structs for which the engine has the option in another form, or under another name: the
    /// key of the field and the value it reads as. `config` is the whole configuration.
    fn shared_settings(&self, config: &crate::print_config::config_def::DynamicPrintConfig) -> Vec<(&'static str, String)>;

    /// Whether the engine checks that its tree supports reach the overhangs it found (`PrintObject::warn_uncovered_overhangs`,
    /// PrintObject.cpp 6230 of Bambu Studio). The front end of the others says that nobody does (cli_plate_report.cpp 252-283).
    fn tree_support_coverage_is_checked(&self) -> bool;

    /// `arrangement::arrange(items, excludes, bed, params)` (Arrange.cpp), with the nester of the engine's libnest2d.
    fn arrange(
        &self, items: &mut crate::arrange::ArrangePolygons, excludes: &crate::arrange::ArrangePolygons, bed: &crate::geometry::Points,
        params: &crate::arrange::ArrangeParams,
    );

    /// What the command line does with its settings and items before it arranges a plate (`update_arrange_params` and the updates of
    /// the items, Arrange.cpp). Returns the bed to arrange on.
    fn arrange_update_params_and_items(
        &self, config: &crate::print_config::config_def::DynamicPrintConfig, selected: &mut crate::arrange::ArrangePolygons,
        unselected: &mut crate::arrange::ArrangePolygons, params: &mut crate::arrange::ArrangeParams,
    ) -> crate::geometry::Points;

    /// `get_arrange_polys(model, instances)` (ModelArrange.cpp), with the places of the instances in the model.
    fn get_arrange_polys(&self, model: &crate::model::Model, instances: &mut Vec<(usize, usize)>) -> crate::arrange::ArrangePolygons {
        crate::model_arrange::get_arrange_polys(model, instances)
    }

    /// `update_arrange_params(params, config, selected)` (Arrange.cpp)
    fn arrange_update_params(
        &self, params: &mut crate::arrange::ArrangeParams, config: &crate::print_config::config_def::DynamicPrintConfig,
        selected: &crate::arrange::ArrangePolygons,
    ) {
        crate::arrange::update_arrange_params(params, config, selected);
    }

    /// `update_selected_items_inflation(selected, config, params)` (Arrange.cpp)
    fn arrange_update_selected_items(
        &self, selected: &mut crate::arrange::ArrangePolygons, config: &crate::print_config::config_def::DynamicPrintConfig,
        params: &mut crate::arrange::ArrangeParams,
    ) {
        crate::arrange::update_selected_items_inflation(selected, config, params);
    }

    /// `update_unselected_items_inflation(unselected, config, params)` (Arrange.cpp)
    fn arrange_update_unselected_items(
        &self, unselected: &mut crate::arrange::ArrangePolygons, config: &crate::print_config::config_def::DynamicPrintConfig,
        params: &crate::arrange::ArrangeParams,
    ) {
        crate::arrange::update_unselected_items_inflation(unselected, config, params);
    }

    /// `get_shrink_bedpts(config, params)` (Arrange.cpp)
    fn arrange_shrunk_bed(
        &self, config: &crate::print_config::config_def::DynamicPrintConfig, params: &crate::arrange::ArrangeParams,
    ) -> crate::geometry::Points {
        crate::arrange::get_shrink_bedpts(config, params)
    }

    /// Whether `ArrangeParams::progressind`, unless it is set, writes each packed item to stdout (Arrange.hpp).
    fn arrange_tells_packed_items(&self) -> bool {
        false
    }

    /// How far the bed shrinks before anything else is said: `ArrangeParams::bed_shrink_x`, `bed_shrink_y`, and
    /// `BED_SHRINK_SEQ_PRINT` for a print by object (Arrange.hpp).
    fn arrange_bed_shrink(&self, is_seq_print: bool) -> f32;

    /// The setting of the toolhead's radius: `extruder_clearance_max_radius` or `extruder_clearance_radius`.
    fn extruder_clearance_radius_key(&self) -> &'static str;

    /// `get_instance_arrange_poly(instance, config)` (ModelArrange.cpp)
    fn get_instance_arrange_poly(
        &self, object: &crate::model::ModelObject, instance: &crate::model::ModelInstance,
        config: &crate::print_config::config_def::DynamicPrintConfig,
    ) -> crate::arrange::ArrangePolygon;

    /// `ModelInstance::apply_arrange_result(offs, rotation)`: Bambu Studio turns the instance by the angle, the others to it.
    fn apply_arrange_result(&self, object: &mut crate::model::ModelObject, instance: usize, offs: &crate::geometry::geometry::Vec2d, rotation: f64);

    /// The prime tower that the command line keeps clear of the arranged parts (cli_plate_arrange.cpp `place_arrange_wipe_tower`):
    /// `sliced_filaments` is the plate's count from its last slice, or 0. `None`: the shared front end works it out as Bambu
    /// Studio's.
    fn front_end_arrange_tower(
        &self, model: &crate::model::Model, config: &crate::print_config::config_def::DynamicPrintConfig, plate_index: usize,
        sliced_filaments: usize, plate_box: &crate::bounding_box::BoundingBoxf3, exclude_boxes: &[crate::bounding_box::BoundingBoxf],
    ) -> Option<crate::app_slice::ArrangeTower>;

    /// The prime towers of an arrangement over every plate of a project (cli_plate_plan.cpp `arrange_project_polygons`), by bed; their
    /// places go into `config`. `None`: the shared front end works them out as Bambu Studio's.
    fn front_end_project_towers(
        &self, job: &crate::app_slice::cli_plate_plan::ProjectTowers<'_>, config: &mut crate::print_config::config_def::DynamicPrintConfig,
    ) -> Option<Vec<(usize, crate::app_slice::cli_plate_plan::PlacedTower)>>;

    /// The prime tower that a plate of `--load-assemble-list` keeps clear of when the run arranges it (cli_plate_arrange.cpp
    /// `arrange_assemble_plate`): from the default corner, for the filaments of the plate's objects, over every object of the list
    /// (`global_model`). Its place goes into `config`. `None`: the shared front end works it out as Bambu Studio's.
    fn front_end_assemble_tower(
        &self, global_model: &crate::model::Model, config: &mut crate::print_config::config_def::DynamicPrintConfig, plate_index: usize,
        filaments: usize, plate_size: (i32, i32),
    ) -> Option<crate::app_slice::cli_plate_plan::PlacedTower>;

    /// Whether a face of an OBJ whose corners have these filaments stays unpainted (Model.cpp `obj_import_vertex_color_deal`):
    /// it is of the volume's own filament.
    fn obj_vertex_colors_leave_unpainted(&self, corners: [i32; 3], first_extruder_id: Option<u8>) -> bool;

    /// The same of a face with one filament (Model.cpp `obj_import_face_color_deal`).
    fn obj_face_color_leaves_unpainted(&self, filament_id: i32, first_extruder_id: Option<u8>) -> bool;

    /// The tower of such a plate whose objects keep the places of the list, put inside the plate (cli_plate_arrange.cpp
    /// `assemble_tower_inside_plate`). False: the shared front end does it as Bambu Studio's.
    fn front_end_assemble_tower_inside_plate(
        &self, model: &crate::model::Model, config: &mut crate::print_config::config_def::DynamicPrintConfig, plate_index: usize,
    ) -> bool;

    /// Whether an empty plate before the last one with a printable object stays after such an arrangement
    /// (`PartPlateList::rebuild_plates_after_arrangement`, PartPlate.cpp).
    fn front_end_keeps_empty_plates_between(&self) -> bool;

    /// Which copies of the objects the check for toolpaths that cross compares
    /// (`ConflictChecker::find_inter_of_lines_in_diff_objs`, ConflictChecker.cpp).
    fn conflict_check_copies(&self) -> ConflictCheckCopies;

    /// Whether that check is left out when an object of the plate has layer heights of its own (Print.cpp 2735-2743 of
    /// Snapmaker Orca).
    fn conflict_check_skips_own_layer_heights(&self) -> bool;
    /// ConflictChecker.cpp `ConflictChecker::line_intersect()`: whether two lines on top of each other are a conflict too.
    fn conflict_check_overlapping_lines(&self) -> bool;

    /// Whether two objects share their layers only when they also have the same place of the layers and the same layer heights
    /// of their own (`is_print_object_the_same` in Print.cpp).
    fn shared_objects_have_same_layer_heights(&self) -> bool;

    /// Whether the lowest and the highest point of an object are those of all the vertices of its first instance
    /// (`ModelObject::update_min_max_z()` in Model.cpp of OrcaSlicer), not those of the convex hulls of every instance.
    fn object_heights_of_every_vertex(&self) -> bool;

    /// Whether the errors of the organic supports go to stdout (`tree_supports_show_error()` in TreeSupportCommon.hpp): the
    /// line is commented out in Bambu Studio. There the message about placeable areas names no radius and no layer either
    /// (TreeModelVolumes.cpp 408 in Bambu Studio, 418 in OrcaSlicer).
    fn tree_support_errors_are_printed(&self) -> bool;

    /// Whether the STL reader takes a file for binary whose size is the header, the facet count and one record per facet,
    /// though none of the 128 bytes after its header is above 127 (admesh/stlinit.cpp 81-93 `stl_open_count_facets` in Bambu
    /// Studio, 78-90 in OrcaSlicer). Without it such a file is read as text.
    fn stl_binary_by_facet_count(&self) -> bool;

    /// Whether `stl_check_facets_nearby` leaves the mesh as it is when its tolerance is no positive number
    /// (admesh/connect.cpp 491-495 in OrcaSlicer).
    fn stl_nearby_check_needs_tolerance(&self) -> bool;

    /// Whether the statistics of a mesh are those of `its_quick_diagnostics`, which counts the edges of more than two
    /// triangles and the points where surfaces touch apart from the open edges (TriangleMesh.cpp 46-77 in Bambu Studio). If
    /// not, `its_face_neighbors` finds the open edges and nothing counts the others (TriangleMesh.cpp 59-68 in OrcaSlicer).
    fn mesh_stats_count_non_manifold_edges(&self) -> bool;

    /// Whether `ModelObject::split` gives the modifiers, the negative volumes and the support volumes of the object to the new
    /// objects, and counts its parts alone (Snapmaker Orca's Model.cpp 2160-2382). The others leave them out.
    fn split_keeps_other_volumes(&self) -> bool;

    /// Whether an instance in the assembly view takes the scale of the instance on the plate, which writes its matrix anew
    /// (`ModelInstance::get_assemble_transformation`, Model.cpp 3992-4000 in Bambu Studio). The others keep the matrix they read
    /// (Model.hpp 1452 in OrcaSlicer, 1307 in Snapmaker Orca).
    fn assembled_instance_takes_plate_scale(&self) -> bool;

    /// Whether the engine's `libslic3r` has the change that Bambu Studio made between its pins `56a57d0` (02.09.01.70)
    /// and `7aff212` (02.09.02.65) and that `gate`, one of [`crate::PIN_7AFF212_GATES`], stands for. Bambu Studio
    /// answers with the gate ([`crate::pin_7aff212_gate`]). An engine whose crate follows a source without the change
    /// answers no, and answers each gate from its own source once its crate moves on.
    fn pin_7aff212(&self, gate: &'static str) -> bool;
}

/// How the front end names an engine.
#[derive(Clone, Copy, Debug)]
pub struct FrontEndNames {
    /// The application in a sentence (`kThisApp`, cli_command_line.cpp:37-46).
    pub app: &'static str,
    /// `engine` of result.json and of the printed catalogues.
    pub engine: &'static str,
}

/// A setting of a settings file that another engine spells in its own way.
pub struct FlowTypeConversion {
    pub key: String,
    pub old_value: String,
    pub new_value: String,
    pub message: String,
}

/// What `Print::apply` keeps beside the settings its classes are set from.
pub struct PrintApplySettings {
    /// `print_variant_index`: where each of the printer's extruder variants stands in an object's or part's own values.
    pub print_variant_index: Vec<i32>,
    /// `m_ori_full_print_config`, before the filaments' values were reduced to those of their extruders; `None` where they were not.
    pub ori_full_print_config: Option<DynamicPrintConfig>,
    /// The prime tower's place, where one of these steps fitted it into the plate.
    pub fitted_tower: Option<FittedTower>,
}

impl Default for PrintApplySettings {
    fn default() -> Self {
        PrintApplySettings { print_variant_index: vec![0], ori_full_print_config: None, fitted_tower: None }
    }
}

/// A prime tower that was fitted into its plate. The command line checks the plate's objects against the bed before it
/// fits the tower, and tells of a tower that moved after that.
pub struct FittedTower {
    /// The event of a tower that moved.
    pub moved: Option<serde_json::Value>,
}

/// What the front end's steps on the settings of a plate ask about the job.
pub struct FrontEndJob<'a> {
    /// The plate's objects; `None` for one object without settings of its own.
    pub model: Option<&'a crate::model::Model>,
    /// The plate's objects where the plate holds them; `None` when they get their places later.
    pub placed_model: Option<&'a crate::model::Model>,
    /// The plate's own order of its objects, when it states one: by object, or by layer.
    pub plate_prints_by_object: Option<bool>,
    /// `Print::objects().size()` once the settings are applied.
    pub objects: usize,
    /// The input is a model file, not a project.
    pub model_file: bool,
    /// The place of the prime tower was given with the job.
    pub tower_given: bool,
    /// `--arrange` was given with the job.
    pub arranged: bool,
    /// The plate, from 0.
    pub plate_index: usize,
    /// The plate's number in the records of the run: 0 when no plate was chosen.
    pub plate_id: i32,
    /// `filament_volume_type` was given with the job.
    pub filament_volume_type_given: bool,
}

/// What the engines do differently in the steps of the organic tree supports they share ([`Engine::tree_support_rules`]).
/// The default is what Bambu Studio does.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TreeSupportRules {
    /// `TreeSupportSettings`: taken off the gap between the raft and the object before it is cut into layers of the largest
    /// height, so that rounding does not add a layer.
    pub raft_gap_layer_bias: f64,
    /// `TreeModelVolumes`: the support blockers of the object's layers are moved up by the layers of the raft.
    pub blockers_start_above_raft: bool,
    /// `TreeModelVolumes::calculateCollision()`: the last of the outlines is known by its place, so the support blockers are
    /// added and the areas simplified. The others compare its index with the number of outlines, which it never is.
    pub last_outline_is_found: bool,
    /// `generate_support_infill_lines()`: the lines of an interface are turned by an eighth of a circle to either side of
    /// the interface angle. The others turn them to one side or the other of zero.
    pub interface_lines_turn_about_their_angle: bool,
    /// The interface layers a tip could not make are kept with their depth, counted down along the branch and made from the
    /// slices of the branch (`SupportElementState::set_pending_roof_recovery()`).
    pub pending_roof_recovery: bool,
    /// `increase_single_area()` and `increase_areas_one_layer()`: the step of an area's growth where the settings give none.
    pub step_without_clearance: crate::Coord,
    /// `merge_influence_areas()`: the first buckets hold four areas on every machine.
    pub merge_buckets_of_four: bool,
    /// `InterfacePlacer::add_roof_unguarded()`: with base interface layers, one interface layer fewer is a top interface.
    pub base_interface_takes_one_layer: bool,
    /// `increase_areas_one_layer()`: an element whose area is lost is marked (`SupportElementState::verylost`), and its branch
    /// is drawn down to the first layer. Bambu Studio has the flags and never sets them.
    pub lost_branches_are_marked: bool,
    /// `TreeModelVolumes::clear_all_but_object_collision()`: the placeable areas of the smallest radius are kept, which the
    /// bottom contacts of the drawn branches are cut from.
    pub smallest_placeable_areas_are_kept: bool,
}

/// What the engines do differently in the steps of the normal supports they share ([`Engine::support_material_rules`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SupportMaterialRules {
    /// `raft_and_intermediate_support_layers()`: taken off the distance that is cut into layers of the largest height, so
    /// that rounding does not add a layer.
    pub layer_count_bias: f64,
    /// `SupportGridPattern`: a pixel of the grid is a part of the grid resolution as rounded to a coordinate.
    pub grid_pixel_of_rounded_resolution: bool,
    /// `bottom_contact_layers_and_layer_support_areas()`: with supports on the build plate only, the enforcers are projected
    /// down on their own and may rest on the model.
    pub enforcers_reach_the_model: bool,
    /// `Fill::connect_base_support()`: the costs that choose the arches are those of the line spacing of the call. Where
    /// the program keeps them in `static` variables, they are those of its first call.
    pub arch_costs_of_each_call: bool,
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
    /// Clipper2 2.0.1 (deps_src/clipper2), as OrcaSlicer has changed it, with no ClipperLib beside it.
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

// The installed engine's answer to `eigen_3_3`, kept here for the same reason.
static EIGEN_3_3: AtomicBool = AtomicBool::new(false);

#[inline(always)]
pub(crate) fn eigen_3_3() -> bool {
    EIGEN_3_3.load(Ordering::Relaxed)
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
        clipper2::set_v2_0_1(engine.clipper_lib() == ClipperLib::Clipper2);
        POINT_ROUNDS_HALF_AWAY.store(engine.point_rounds_half_away(), Ordering::Relaxed);
        EIGEN_3_3.store(engine.eigen_3_3(), Ordering::Relaxed);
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
    use super::{bambu_version, ConflictCheckCopies};

    pub struct BambuPin;

    impl super::Engine for BambuPin {
        fn slic3r_app_name(&self) -> &'static str {
            bambu_version::SLIC3R_APP_NAME
        }
        fn slic3r_app_key(&self) -> &'static str {
            bambu_version::SLIC3R_APP_KEY
        }
        fn slic3r_version(&self) -> &'static str {
            if crate::pin_7aff212_gate("PIN_7AFF212_VERSION") {
                bambu_version::SLIC3R_VERSION
            } else {
                bambu_version::SLIC3R_VERSION_PIN_56A57D0
            }
        }

        fn app_version(&self) -> &'static str {
            self.slic3r_version()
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
        fn coord_t_is_int32(&self) -> bool {
            true // libslic3r.h:40
        }
        fn voronoi_issues_of_parabolic_edges_and_planarity(&self) -> bool {
            false
        }
        fn medial_axis_closes_invalid_input(&self) -> bool {
            false
        }
        fn voronoi_copy_to_local_sets_modified(&self) -> bool {
            false
        }
        fn edge_grid_clamps_line_to_grid(&self) -> bool {
            false // EdgeGrid.hpp:291-366
        }
        fn lightning_intersection_starts_from_the_stack(&self) -> bool {
            false // TreeNode.cpp:166
        }
        fn tree_support_mesh_group_settings(
            &self,
            print_object: &crate::print::faithful::PrintObject,
            print: &crate::print::faithful::Print,
        ) -> crate::flow::FlowResult<crate::support::tree_support_common::TreeSupportMeshGroupSettings> {
            crate::support::tree_support_common::TreeSupportMeshGroupSettings::new(print_object, print)
        }
        fn tree_support_polygons_strictly_simple(&self) -> bool {
            true // Polygon.cpp:658-677, clipper.hpp:558-566
        }
        fn tree_model_volumes_adds_machine_borders(&self) -> bool {
            true // TreeModelVolumes.cpp:68-87, 130-133
        }
        fn tree_support_increase_bp_foot(
            &self,
            _config: &crate::support::tree_support_common::TreeSupportSettings,
            _layer_idx: crate::support::tree_support_common::LayerIndex,
            _current_elem: &mut crate::support::tree_support_3d::SupportElementState,
            _radius: &mut crate::Coord,
            _valid_with_radius: &dyn Fn(crate::Coord, &crate::support::tree_support_3d::SupportElementState, crate::Coord) -> bool,
        ) {
            // TreeSupport3D.cpp:1668-1674: the plate foot is applied to the slices.
        }
        fn tree_support_bp_foot_extra_speed(
            &self,
            _volumes: &crate::support::tree_model_volumes::TreeModelVolumes,
            _config: &crate::support::tree_support_common::TreeSupportSettings,
            _layer_idx: crate::support::tree_support_common::LayerIndex,
            _elem: &crate::support::tree_support_3d::SupportElementState,
            _parent: &crate::support::tree_support_3d::SupportElementState,
            _ceiled_parent_radius: crate::Coord,
            _extra_speed: &mut crate::Coord,
            _extra_slow_speed: &mut crate::Coord,
        ) {
        }
        fn tree_support_merge_reach(
            &self,
            config: &crate::support::tree_support_common::TreeSupportSettings,
            bigger_radius: crate::Coord,
            real_radius_delta: crate::Coord,
        ) -> crate::Coord {
            crate::support::tree_support_3d::merge_reach(config, bigger_radius, real_radius_delta)
        }
        fn triangle_mesh_slicer_removes_short_backtracks(&self) -> bool {
            true // TriangleMeshSlicer.cpp:1933-1934
        }
        fn triangle_mesh_slicer_coplanar_edges(&self) -> Option<super::CoplanarEdges> {
            None
        }
        fn triangle_mesh_slicer_sorts_lines(&self) -> bool {
            false
        }
        fn point_rounds_half_away(&self) -> bool {
            false // Point.hpp:179
        }
        fn eigen_3_3(&self) -> bool {
            false
        }
        fn config_option_bool_reads_first_of_list(&self) -> bool {
            false
        }
        fn config_option_points_refuse_volumes(&self) -> bool {
            false
        }
        fn clipper_lib(&self) -> super::ClipperLib {
            super::ClipperLib::V6_2_9 // src/clipper/clipper.cpp:4
        }
        fn clipper_utils(&self) -> Option<&'static dyn crate::clipper_utils::cpp::Clipper2Utils> {
            None
        }
        fn print_config_def(&self, _def: &mut super::PrintConfigDef) {}
        fn cli_config_defs(&self) -> crate::cli_config_def::CliConfigDefs {
            crate::cli_config_def::CliConfigDefs { actions: super::ConfigDef::new(), transforms: super::ConfigDef::new(), misc: super::ConfigDef::new() }
        }
        fn static_print_config_classes(&self) -> &'static [super::StaticPrintConfigClass] {
            if crate::pin_7aff212_gate("PIN_7AFF212_CONFIG") {
                crate::print_config::config_def::static_print_config_classes_pin_7aff212()
            } else {
                crate::print_config::config_def::STATIC_PRINT_CONFIG_CLASSES
            }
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
        fn handle_legacy_composite_key_values(
            &self,
            config: &mut super::DynamicPrintConfig,
            key_values: &std::collections::BTreeMap<String, String>,
        ) -> super::CfgResult<()> {
            if crate::pin_7aff212_gate("PIN_7AFF212_CONFIG") {
                config.normalize_legacy_print_extruder_id(key_values)?;
            }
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
        fn convert_flow_type_spelling(
            &self,
            _config: &mut crate::print_config::config_def::DynamicPrintConfig,
            _context: &mut crate::config::ConfigSubstitutionContext,
        ) -> Vec<super::FlowTypeConversion> {
            Vec::new()
        }
        fn config_base_converts_fan_settings(&self) -> bool {
            true
        }
        fn config_compares_floats_approximately(&self) -> bool {
            false
        }
        fn config_quotes_semicolons(&self) -> bool {
            false
        }
        fn front_end_names(&self) -> super::FrontEndNames {
            super::FrontEndNames { app: "BambuStudio", engine: "bambustudio" }
        }
        fn plate_report_names_nozzles(&self) -> bool {
            true
        }
        fn plate_report_names_rack_nozzles(&self) -> bool {
            true
        }
        fn front_end_lists_classed_warnings(&self) -> bool {
            false
        }
        fn print_slices_objects_first(&self) -> bool {
            false
        }
        fn slicing_status_percents(&self) -> &'static [usize] {
            &[5, 10, 10, 12, 14]
        }
        fn with_spacing_exception(&self) -> (&'static str, &'static str) {
            crate::flow::with_spacing_exception_bambu()
        }
        fn front_end_sets_filament_defaults(&self) -> bool {
            true
        }
        fn engine_profiles_dir(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
            crate::model_arrange::engine_profiles_dir_bambu(exe_dir)
        }
        fn engine_resources_root(&self, exe_dir: &std::path::Path) -> Option<std::path::PathBuf> {
            crate::model_arrange::engine_resources_root_bambu(exe_dir)
        }
        fn desktop_bed_type(&self, printer: &crate::desktop_presets::PickedPrinter<'_>) -> (i32, String) {
            crate::desktop_presets::desktop_bed_type_bambu(printer)
        }
        fn add_validation_advice(
            &self, _validation: &crate::print_base::StringObjectException, _config: &super::DynamicPrintConfig,
            _applied: &dyn Fn() -> Option<crate::print::faithful::Print>, _tower_misfit: &crate::app_slice::PrimeTowerMisfit, _message: &mut String,
        ) {
        }
        fn bed_temp_key(&self, bed_type: i32) -> String {
            crate::print_config::config_def::get_bed_temp_key(crate::print_config::enums::BedType::from_i32(bed_type))
        }
        fn slice_warning_sentence(&self, key: &str, _config: &super::DynamicPrintConfig, _used_extruders: &[usize]) -> String {
            crate::app_slice::engine_events::slice_warning_sentence_bambu(key)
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
        fn painted_region_filament_keys(&self) -> &'static [&'static str] {
            &["wall_filament", "solid_infill_filament", "sparse_infill_filament"]
        }
        fn region_extruder(&self, m_config: &crate::print_config::config_def::DynamicPrintConfig, role: crate::flow::FlowRole) -> Result<u32, String> {
            crate::print_region::extruder_of_config(m_config, role)
        }
        fn paint_is_projected_in_the_frame_of_the_slices(&self) -> bool {
            false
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
        fn g_code_processor_last_z_commands(&self) -> &'static [&'static str] {
            &["M9711 "]
        }
        fn raw_indexed_triangle_set_offsets_volumes(&self) -> bool {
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
        fn layer_region_flow(&self, this: &crate::layer::LayerRegion, role: crate::flow::FlowRole, layer_height: f64) -> crate::Result<crate::flow::Flow> {
            this.flow_bambu(role, layer_height)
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
        fn painted_objects_read_the_model(&self) -> bool {
            false
        }

        fn seam_placer_reads_exact_paint(&self) -> bool {
            false
        }

        fn has_precise_seam_modifiers(&self) -> bool {
            false
        }

        fn num_total_filaments(&self, num_extruders: usize, _config: &crate::print_config::config_def::DynamicPrintConfig) -> usize {
            num_extruders
        }

        fn max_filament_id_of_project(&self, project: &crate::print_config::config_def::DynamicPrintConfig) -> i32 {
            crate::format::bbs_3mf::max_filament_id_by_settings_id(project)
        }

        fn append_mixed_component_extruders(
            &self,
            _painting_extruders: &mut Vec<u32>,
            _num_extruders: usize,
            _config: &crate::print_config::config_def::DynamicPrintConfig,
        ) {
        }

        fn part_boxes_in_place(&self) -> bool {
            false
        }

        fn overlap_carving(&self, config: &crate::print_config::config_def::DynamicPrintConfig) -> crate::print_object_slice::OverlapCarving {
            crate::print_object_slice::OverlapCarving::Volumes { order_independent: config.opt_bool("enable_order_independent_overlap_carving") }
        }

        fn painted_regions_of_every_filament(&self) -> bool {
            true
        }

        fn apply_mm_segmentation(&self) -> Option<fn(&mut crate::print_object::PrintObject) -> crate::Result<()>> {
            None
        }

        fn apply_conical_overhang(&self) -> Option<fn(&mut crate::print_object::PrintObject) -> crate::Result<()>> {
            None
        }
        fn apply_mixed_region_surface_offsets(&self) -> Option<fn(&mut crate::print_object::PrintObject) -> crate::Result<()>> {
            None
        }

        fn apply_fuzzy_skin_segmentation(&self) -> Option<fn(&mut crate::print_object::PrintObject) -> crate::Result<bool>> {
            None
        }

        fn warns_of_xy_compensation_with_fuzzy_paint(&self, _applies: bool) -> bool {
            true
        }

        fn limit_region_config(&self, _config: &mut crate::region_config::PrintRegionConfig) {}

        fn make_slices_compensated(&self) -> Option<fn(&mut crate::print_object::PrintObject, bool) -> crate::Result<()>> {
            None
        }

        fn spread_dots_lines(&self, polygons: &crate::geometry::ExPolygon, spacing: f64) -> crate::Result<Vec<crate::geometry::Polyline>> {
            Ok(crate::interlocking::voxel_utils::spread_dots_lines_bambu(polygons, spacing))
        }

        fn config_before_print_apply(&self) -> Option<fn(&mut super::DynamicPrintConfig, &super::FrontEndJob<'_>) -> Result<super::PrintApplySettings, String>> {
            None
        }
        fn variant_index_keys(&self, key: &str) -> Option<(&'static str, &'static str)> {
            use crate::print_config::config_def::{
                filament_options_with_variant, print_options_with_variant, printer_options_with_variant_1, printer_options_with_variant_2,
            };
            if print_options_with_variant.contains(key) {
                Some(("print_extruder_id", "print_extruder_variant"))
            } else if filament_options_with_variant.contains(key) {
                Some(("filament_self_index", "filament_extruder_variant"))
            } else if printer_options_with_variant_1.contains(key) || printer_options_with_variant_2.contains(key) {
                Some(("printer_extruder_id", "printer_extruder_variant"))
            } else {
                None
            }
        }
        fn front_end_filament_switcher_off(&self) -> bool {
            true
        }
        fn front_end_settles_flags(
            &self, _: &super::DynamicPrintConfig, _: &mut std::collections::BTreeMap<String, String>,
        ) -> Result<(), crate::app_slice::plate_checks::PlateRefusal> {
            Ok(())
        }
        fn slices_project_from_model(&self) -> bool {
            true
        }
        fn finishes_applied_print(&self) -> bool {
            true
        }
        fn project_reader(&self) -> &'static super::ProjectReader {
            &super::ProjectReader::BAMBU_STUDIO
        }
        fn cached_data_format(&self) -> &'static crate::print::cached_data::CachedDataFormat {
            &crate::print::cached_data::CachedDataFormat::BAMBU_STUDIO
        }
        fn project_writer(&self) -> &'static super::ProjectWriter {
            &super::ProjectWriter::BAMBU_STUDIO
        }
        fn load_project_settings(&self) -> Option<super::LoadProjectSettings> {
            None
        }
        fn front_end_unbound_gcode_placeholders(&self) -> &'static [(&'static str, &'static str)] {
            &[]
        }

        fn support_need_check(&self) -> Option<crate::support::support_need::SupportNeedCheck> {
            None
        }
        fn check_applied_plate(
            &self,
        ) -> Option<fn(&crate::app_slice::plate_checks::AppliedPlate<'_>) -> Result<(), crate::app_slice::plate_checks::PlateRefusal>> {
            None
        }
        fn model_default_filament(&self) -> i32 {
            1
        }
        fn front_end_takes_filament_one_as_default(&self) -> bool {
            true
        }
        fn front_end_maps_filaments_to_nozzles(&self) -> bool {
            true
        }
        fn last_filament(&self) -> i32 {
            i32::from(crate::triangle_selector::EnforcerBlockerType::extruder_max().0)
        }
        fn front_end_filament_map_rules(&self) -> Option<crate::app_slice::FilamentMapRules> {
            Some(crate::app_slice::FilamentMapRules {
                bambu_lab_printers_only: false,
                rack_from_flags: true,
                as_print_apply_reads: false,
                plate_map_is_reported: false,
                plate_filaments: crate::app_slice::plate_filaments,
                plate_refusal: |_, _, _| None,
            })
        }
        fn filament_has_extruder_variants(&self) -> bool {
            true
        }
        fn filament_slots_can_be_mixed(&self) -> bool {
            true
        }
        fn filaments_select_nozzle_diameter(&self) -> bool {
            true
        }
        fn filament_group_knows_nozzle_capacity(&self) -> bool {
            true
        }
        fn layers_without_nozzle_keep_their_filaments(&self) -> bool {
            false
        }
        fn nozzles_after_the_last_used_ascend(&self) -> bool {
            true
        }
        fn front_end_trims_filaments_for_switch(&self) -> Option<super::TrimFilamentsForSwitch> {
            None
        }
        fn front_end_disables_unused_prime_tower(&self) -> bool {
            true
        }
        fn front_end_states_filament_volume_in_cm3(&self) -> bool {
            true
        }
        fn front_end_puts_towers_inside_plate(&self) -> bool {
            true
        }
        fn front_end_prime_tower_box(&self, model: &crate::model::Model, config: &crate::print_config::config_def::DynamicPrintConfig, plate_index: usize, bed: &crate::app_slice::TowerBed) -> Option<crate::app_slice::PrimeTowerBox> {
            crate::app_slice::bambu_prime_tower_box(model, config, plate_index, bed)
        }
        fn front_end_checks_extruder_areas(&self) -> bool {
            true
        }
        fn volume_print_state(
            &self,
            vol: &crate::model::ModelVolume,
            matrix: &crate::geometry::geometry::Transform3d,
            build_volume: &crate::build_volume::BuildVolume,
        ) -> crate::build_volume::ObjectState {
            crate::model::volume_print_state_bambu(vol, matrix, build_volume)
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
        /// WallToolPaths.cpp, `simplify`.
        fn wall_tool_paths_simplify_tolerances(&self) -> crate::arachne::wall_tool_paths::SimplifyTolerances {
            crate::arachne::wall_tool_paths::SimplifyTolerances::of_bambu()
        }

        fn region_order_lets_odd_lines_wait(&self) -> bool {
            true
        }

        /// WideningBeadingStrategy.cpp, `compute`.
        fn widening_beading_strategy_makes_one_bead(&self, strategy: &crate::arachne::beading_strategy::widening_beading_strategy::WideningBeadingStrategy, thickness: crate::Coord, _bead_count: crate::Coord) -> bool {
            use crate::arachne::beading_strategy::beading_strategy::BeadingStrategy;
            thickness < strategy.optimal_width()
        }

        fn invalid_voronoi_diagram_has_no_walls(&self) -> bool {
            false
        }

        fn extrusion_line_simplify(&self, this: &mut crate::arachne::utils::extrusion_line::ExtrusionLine, smallest_line_segment_squared: crate::Coord, allowed_error_distance_squared: crate::Coord, maximum_extrusion_area_deviation: crate::Coord) {
            this.simplify_bambu(smallest_line_segment_squared, allowed_error_distance_squared, maximum_extrusion_area_deviation)
        }
        fn print_object_prepare_infill(&self, this: &mut crate::print_object::PrintObject) -> crate::Result<()> {
            this.prepare_infill_bambu()
        }
        fn print_object_infill(&self, this: &mut crate::print_object::PrintObject) -> crate::Result<()> {
            this.infill_bambu()
        }
        fn texture_displacement_layers(&self) -> usize {
            0
        }
        fn orient_rules(&self) -> crate::orient::OrientRules {
            crate::orient::OrientRules::AREA_PARAMS
        }
        fn simplify_keeps_link_condition(&self) -> bool {
            true
        }
        fn refusal_names_allow_rotations(&self) -> bool {
            false
        }
        fn ids_of_a_model_file(&self) -> (usize, usize) {
            (18, 25)
        }
        fn belt(&self, _print_config: &crate::print_config::config_def::DynamicPrintConfig) -> Option<&'static dyn crate::engine::Belt> {
            None
        }
        fn height_ranges_follow_shrinkage(&self) -> bool {
            false
        }
        fn model_object_max_z(&self, object: &crate::model::ModelObject) -> f64 {
            object.bounding_box().max.z
        }
        fn object_slice_z_offset(&self, _region_configs: &[crate::print_config::config_def::DynamicPrintConfig]) -> Option<f64> {
            None
        }
        fn print_object_ironing(&self, this: &mut crate::print_object::PrintObject) -> crate::Result<()> {
            this.ironing_bambu()
        }
        fn print_validate(
            &self,
            this: &crate::print::Print,
            warnings: Option<&mut Vec<crate::print_base::StringObjectException>>,
        ) -> crate::print_base::StringObjectException {
            this.validate_bambu(warnings)
        }
        fn print_by_object_collisions(
            &self,
            model: &crate::model::Model,
            config: &crate::print_config::config_def::DynamicPrintConfig,
            several_objects: bool,
        ) -> (Vec<crate::geometry::Polygon>, Vec<(crate::geometry::Polygon, f32)>) {
            crate::print::by_object_collisions_bambu(model, config, several_objects)
        }
        fn layered_print_has_collisions(&self) -> bool {
            false
        }
        fn print_extruders(&self, print: &crate::print::faithful::Print, conside_custom_gcode: bool) -> Vec<u32> {
            print.extruders_bambu(conside_custom_gcode)
        }
        fn print_estimate_curled_extrusions(&self, _this: &mut crate::print::Print) -> crate::Result<()> {
            Ok(())
        }
        fn print_contour_z(&self, _this: &mut crate::print::Print) -> crate::Result<()> {
            Ok(())
        }
        fn print_process_wipe_tower(&self, this: &mut crate::print::Print) -> crate::Result<()> {
            this.process_wipe_tower_bambu()
        }
        fn print_process_skirt_brim(&self, _this: &mut crate::print::Print) -> crate::Result<()> {
            Ok(())
        }
        fn print_object_has_brim(&self, config: &super::DynamicPrintConfig, _: &crate::model::ModelObject) -> bool {
            crate::print::print_object_has_brim_bambu(config)
        }
        fn make_brim(
            &self,
            print: &mut crate::print::faithful::Print,
            islands_area: &mut crate::geometry::Polygons,
            brim_map: &mut std::collections::BTreeMap<crate::object_id::ObjectID, crate::extrusion_entity_collection::ExtrusionEntityCollection>,
            support_brim_map: &mut std::collections::BTreeMap<crate::object_id::ObjectID, crate::extrusion_entity_collection::ExtrusionEntityCollection>,
            obj_print_vec: &[(crate::object_id::ObjectID, u32)],
            print_extruders: &[u32],
            extruder_params: &std::collections::BTreeMap<usize, crate::model::ExtruderParams>,
            print_speed_map: &crate::model::GlobalSpeedMap,
        ) -> crate::flow::FlowResult<()> {
            crate::brim::loops::make_brim_map(print, None, islands_area, brim_map, support_brim_map, obj_print_vec, print_extruders, extruder_params, print_speed_map)
        }
        fn improve_ordering_by_two_exchanges_with_segment_flipping(&self, polylines: &mut crate::geometry::Polylines, out: crate::geometry::Polylines) {
            crate::shortest_path::improve_ordering_by_two_exchanges_with_segment_flipping_bambu(polylines, out)
        }
        fn extrusion_entity_has_endpoints(&self, entity: &crate::extrusion_entity::ExtrusionEntityType) -> bool {
            crate::shortest_path::extrusion_entity_has_endpoints_bambu(entity)
        }
        fn chain_segments_exact(&self) -> Option<super::ChainSegments> {
            None
        }
        fn slicing_parameters_create_from_config(
            &self,
            print_config: &crate::print_config::config_def::DynamicPrintConfig,
            object_config: &crate::print_config::config_def::DynamicPrintConfig,
            object_height: f64,
            object_extruders: &[u32],
            layer_grid_subdivision: i32,
            layer_grid_multiplier: i32,
            single_diameter_layering_nozzle: f64,
            _object_shrinkage_compensation: &crate::geometry::geometry::Vec3d,
        ) -> crate::slicing::SlicingParams {
            // Slicing.hpp 46-48: `int raft_filament_id = 0, double preset_nozzle_diameter = 0.`
            crate::slicing::SlicingParams::create_from_config_bambu(
                print_config,
                object_config,
                object_height,
                object_extruders,
                layer_grid_subdivision,
                layer_grid_multiplier,
                single_diameter_layering_nozzle,
                0,
                0.,
            )
        }
        fn slicing_parameters_create_from_config_with_raft(
            &self,
            print_config: &crate::print_config::config_def::DynamicPrintConfig,
            object_config: &crate::print_config::config_def::DynamicPrintConfig,
            object_height: f64,
            object_extruders: &[u32],
            layer_grid_subdivision: i32,
            layer_grid_multiplier: i32,
            single_diameter_layering_nozzle: f64,
            _object_shrinkage_compensation: &crate::geometry::geometry::Vec3d,
            raft_filament_id: i32,
            preset_nozzle_diameter: f64,
        ) -> crate::slicing::SlicingParams {
            crate::slicing::SlicingParams::create_from_config_bambu(
                print_config,
                object_config,
                object_height,
                object_extruders,
                layer_grid_subdivision,
                layer_grid_multiplier,
                single_diameter_layering_nozzle,
                raft_filament_id,
                preset_nozzle_diameter,
            )
        }
        fn filaments_compensate_shrinkage(&self, _full_config: &crate::print_config::config_def::DynamicPrintConfig) -> bool {
            false
        }
        fn print_shrinkage_compensation(&self, _print: &crate::print::faithful::Print) -> crate::geometry::geometry::Vec3d {
            crate::geometry::geometry::Vec3d::new(1., 1., 1.)
        }
        fn layer_height_profile_from_ranges(&self, slicing_params: &crate::slicing::SlicingParams, layer_config_ranges: &crate::model::TLayerConfigRanges) -> Vec<f64> {
            crate::slicing::layer_height_profile_from_ranges_bambu(slicing_params, layer_config_ranges)
        }
        fn generate_object_layers(&self, slicing_params: &crate::slicing::SlicingParams, layer_height_profile: &[f64], is_precise_z_height: bool) -> Vec<f64> {
            crate::slicing::generate_object_layers_bambu(slicing_params, layer_height_profile, is_precise_z_height)
        }
        fn update_layer_height_profile(
            &self,
            model_object: &crate::model::ModelObject,
            slicing_parameters: &crate::slicing::SlicingParams,
            layer_height_profile: &mut Vec<f64>,
            out_nozzle_range_reset: &mut bool,
            _print_object: Option<(&crate::print::faithful::Print, &crate::print::faithful::PrintObject)>,
        ) -> bool {
            crate::print::faithful::PrintObject::update_layer_height_profile_bambu(model_object, slicing_parameters, layer_height_profile, out_nozzle_range_reset)
        }
        fn filaments_may_change_layer_heights(&self, _config: &crate::print_config::config_def::DynamicPrintConfig) -> bool {
            false
        }
        fn print_object_generate_support_material(
            &self,
            this: &mut crate::print::faithful::PrintObject,
            idx: usize,
            print: &crate::print::faithful::Print,
            fill_factory: &dyn crate::support::support_common::SupportFillFactory,
        ) -> crate::Result<()> {
            crate::support::tree_support_3d::generate_support_material_bambu(this, idx, print, fill_factory)
        }

        fn path_is_fitted_with_arcs(&self, print_config: &crate::print_config::PrintConfig, _role: crate::extrusion_entity::ExtrusionRole) -> bool {
            print_config.arc_fitting_enabled
        }

        fn tree_support_rules(&self) -> super::TreeSupportRules {
            super::TreeSupportRules::default()
        }

        fn support_material_rules(&self) -> super::SupportMaterialRules {
            super::SupportMaterialRules { layer_count_bias: 0., grid_pixel_of_rounded_resolution: false, enforcers_reach_the_model: true, arch_costs_of_each_call: false }
        }

        fn trim_support_layers_by_object(
            &self,
            this: &crate::support::support_material::material::PrintObjectSupportMaterial<'_>,
            object: &crate::print::faithful::PrintObject,
            support_layers: &crate::support::support_layer::SupportGeneratorLayersPtr,
            gap_extra_above: f64,
            gap_extra_below: f64,
            gap_xy: f64,
            layer_storage: &mut crate::support::support_layer::SupportGeneratorLayerStorage,
        ) {
            this.trim_support_layers_by_object_bambu(object, support_layers, gap_extra_above, gap_extra_below, gap_xy, layer_storage)
        }
        fn support_layer_live_islands(&self, support_layer: &crate::print::faithful::SupportLayer) -> crate::geometry::ExPolygons {
            // GCode.cpp:8453-8462: `support_layer->support_islands`
            support_layer.support_islands.clone()
        }
        fn detect_overhangs_for_lift_registers_supports(&self) -> bool {
            // PrintObject.cpp:1280 `#define REGISTER_SUPPORTS_FOR_LIFT`, read at 1308-1322
            true
        }
        fn detect_overhangs_for_lift_line_width(&self, object: &crate::print_object::PrintObject) -> f64 {
            // PrintObject.cpp:1289-1291; one nozzle diameter leaves the width as it is
            object.config.line_width as f32 as f64
        }
        fn lightning_distance_field_box_holds_samples(&self) -> bool {
            false
        }
        fn refines_zero_gap_contacts(&self) -> bool {
            // PrintObject.cpp:932-957
            true
        }

        fn rounded_extrusion_diameter(&self, area: f32) -> f32 {
            // Flow.cpp:207
            (area as f64 / std::f64::consts::PI).sqrt() as f32
        }

        fn lightning_tree_rng_seed(&self, _root: &crate::geometry::Point) -> Option<u64> {
            None
        }

        fn lightning_distance_field_overhang_areas(&self, current_overhang: &[crate::geometry::Polygon], cell_size: crate::Coord) -> crate::geometry::ExPolygons {
            // DistanceField.cpp:47-48
            crate::fill::lightning::distance_field::distance_field_overhang_areas(current_overhang, cell_size)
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
        fn tree_support_coverage_is_checked(&self) -> bool {
            true
        }
        fn arrange(
            &self, items: &mut crate::arrange::ArrangePolygons, excludes: &crate::arrange::ArrangePolygons, bed: &crate::geometry::Points,
            params: &crate::arrange::ArrangeParams,
        ) {
            crate::arrange::arrange_bambu(items, excludes, bed, params);
        }
    
        fn arrange_update_params_and_items(
            &self, config: &crate::print_config::config_def::DynamicPrintConfig, selected: &mut crate::arrange::ArrangePolygons,
            unselected: &mut crate::arrange::ArrangePolygons, params: &mut crate::arrange::ArrangeParams,
        ) -> crate::geometry::Points {
            crate::arrange::update_params_and_items_bambu(config, selected, unselected, params)
        }
    
        fn arrange_bed_shrink(&self, _is_seq_print: bool) -> f32 {
            0.0
        }
    
        fn extruder_clearance_radius_key(&self) -> &'static str {
            "extruder_clearance_max_radius"
        }
    
        fn get_instance_arrange_poly(
            &self, object: &crate::model::ModelObject, instance: &crate::model::ModelInstance,
            config: &crate::print_config::config_def::DynamicPrintConfig,
        ) -> crate::arrange::ArrangePolygon {
            crate::model_arrange::get_instance_arrange_poly_bambu(object, instance, config)
        }
    
        fn apply_arrange_result(&self, object: &mut crate::model::ModelObject, instance: usize, offs: &crate::geometry::geometry::Vec2d, rotation: f64) {
            crate::model::ModelInstance::apply_arrange_result(object, instance, offs, rotation);
        }
    
        fn front_end_arrange_tower(
            &self, _model: &crate::model::Model, _config: &crate::print_config::config_def::DynamicPrintConfig, _plate_index: usize,
            _sliced_filaments: usize, _plate_box: &crate::bounding_box::BoundingBoxf3, _exclude_boxes: &[crate::bounding_box::BoundingBoxf],
        ) -> Option<crate::app_slice::ArrangeTower> {
            None
        }
        fn front_end_project_towers(
            &self, _job: &crate::app_slice::cli_plate_plan::ProjectTowers<'_>, _config: &mut crate::print_config::config_def::DynamicPrintConfig,
        ) -> Option<Vec<(usize, crate::app_slice::cli_plate_plan::PlacedTower)>> {
            None
        }
        fn front_end_assemble_tower(
            &self, _global_model: &crate::model::Model, _config: &mut crate::print_config::config_def::DynamicPrintConfig, _plate_index: usize,
            _filaments: usize, _plate_size: (i32, i32),
        ) -> Option<crate::app_slice::cli_plate_plan::PlacedTower> {
            None
        }
        fn obj_vertex_colors_leave_unpainted(&self, corners: [i32; 3], _first_extruder_id: Option<u8>) -> bool {
            corners.iter().all(|&filament| filament <= 1)
        }
        fn obj_face_color_leaves_unpainted(&self, filament_id: i32, _first_extruder_id: Option<u8>) -> bool {
            filament_id < 1
        }
        fn front_end_assemble_tower_inside_plate(
            &self, _model: &crate::model::Model, _config: &mut crate::print_config::config_def::DynamicPrintConfig, _plate_index: usize,
        ) -> bool {
            false
        }
        fn front_end_keeps_empty_plates_between(&self) -> bool {
            false
        }
        fn conflict_check_copies(&self) -> ConflictCheckCopies {
            ConflictCheckCopies::AllOfSeveralObjects
        }
        fn conflict_check_skips_own_layer_heights(&self) -> bool {
            false
        }
        fn conflict_check_overlapping_lines(&self) -> bool {
            true
        }
        fn shared_objects_have_same_layer_heights(&self) -> bool {
            true
        }
        fn object_heights_of_every_vertex(&self) -> bool {
            false
        }
        fn tree_support_errors_are_printed(&self) -> bool {
            false
        }
        fn stl_binary_by_facet_count(&self) -> bool {
            crate::pin_7aff212_gate("PIN_7AFF212_STL_BINARY")
        }
        fn stl_nearby_check_needs_tolerance(&self) -> bool {
            false
        }
        fn mesh_stats_count_non_manifold_edges(&self) -> bool {
            true
        }
        fn split_keeps_other_volumes(&self) -> bool {
            false
        }
        fn assembled_instance_takes_plate_scale(&self) -> bool {
            true
        }
        fn pin_7aff212(&self, gate: &'static str) -> bool {
            crate::pin_7aff212_gate(gate)
        }
    }
}
