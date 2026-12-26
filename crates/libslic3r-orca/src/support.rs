//! Support/ of OrcaSlicer: the supports, which are its own where they differ from Bambu Studio's (`libslic3r::support`).

pub mod belt_floor_context;
pub mod support_common;
pub mod support_material;
pub mod support_parameters;
pub mod tree_support;
pub mod tree_support_3d;
pub mod tree_support_common;

use crate::print::is_tree;
use libslic3r::print::faithful as pf;
use libslic3r::support::support_material::material::PrintObjectSupportMaterial;
use libslic3r::support::support_need::SupportNeed;
use libslic3r::support::tree_support_3d::get_bed_shape_with_excluded_area;
use libslic3r::{Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::print_object::PaintedSupports;
use support_parameters::SupportParameters;

fn support_parameters(object: &pf::PrintObject, print: &pf::Print) -> Result<SupportParameters> {
    SupportParameters::new(object, print).map_err(|e| Error::Slicing(format!("{e:?}")))
}

/// `void PrintObject::_generate_support_material()` (PrintObject.cpp). `this` is the object `idx` of `print`, taken out of
/// it.
///
/// FIDELITY-NOTE: partial: the belt floor (BeltFloorContext.cpp) is not ported; an object of a belt printer is refused.
pub fn generate_support_material(this: &mut pf::PrintObject, idx: usize, print: &pf::Print) -> Result<()> {
    if print.config().boolean("belt_printer") {
        return Err(Error::Slicing("the OrcaSlicer engine of this program does not make supports for a belt printer yet".to_string()));
    }
    if is_tree(this.config().int("support_type")) {
        let support_params = support_parameters(this, print)?;
        let bed = get_bed_shape_with_excluded_area(print.full_print_config(), false);
        let mut tree_support = tree_support::tree_support_new(this, print, support_params.clone(), &bed);
        return tree_support::generate(&mut tree_support, &support_params, &tree_support_3d::OrganicTreeSupport3D { idx, throw_on_cancel: &|| {} });
    }
    let support_params = support_parameters(this, print)?;
    let mut support_material = PrintObjectSupportMaterial {
        m_print: print,
        m_object_config: this.config().clone(),
        m_slicing_params: this.slicing_parameters().clone(),
        m_support_params: support_params.shared.clone(),
        layer_sharp_tails: Vec::new(),
        layer_sharp_tails_height: Vec::new(),
        layer_cantilevers: Vec::new(),
        custom_facets_projector: Some(&PaintedSupports),
    };
    support_material::generate(&mut support_material, &support_params, this)
}

/// PrintObject.cpp:5303-5317 `SupportNecessaryType PrintObject::is_support_necessary()`, with the words of
/// `generate_support_material()` (:980-986) and the layers `add_unsupported_heights` (cli_plate_report.cpp) reads before the
/// regions are cleared.
pub fn is_support_necessary(this: &mut pf::PrintObject, print: &pf::Print) -> Result<Option<SupportNeed>> {
    let cantilevel_dist_thresh = 6. / libslic3r::libslic3r::scaling_factor();
    let support_params = support_parameters(this, print)?;
    let bed = get_bed_shape_with_excluded_area(print.full_print_config(), false);
    let object = this.model_object(print).name.clone();
    let tops: Vec<f64> = this.m_layers.iter().map(|layer| layer.print_z).collect();
    let mut tree_support = tree_support::tree_support_new(this, print, support_params, &bed);
    // need to set support type to fully utilize the power of feature detection
    tree_support.support_type = libslic3r::print_config::enums::SupportType::StTreeAuto as i32;
    tree_support::detect_overhangs(&mut tree_support, true)?;
    let reason = if tree_support.has_sharp_tails {
        "floating regions"
    } else if tree_support.has_cantilever && tree_support.max_cantilever_dist > cantilevel_dist_thresh {
        "a floating cantilever"
    } else {
        return Ok(None);
    };
    let unsupported = |i: &usize| !tree_support.layer_sharp_tails[*i].is_empty() || !tree_support.layer_cantilevers[*i].is_empty();
    // `posSupportMaterial` is the eighth step of an object (Print.hpp:123-125).
    Ok(Some(SupportNeed { object, step: 7, reason, layers: (0..tops.len()).filter(unsupported).map(|i| (i, tops[i])).collect() }))
}
