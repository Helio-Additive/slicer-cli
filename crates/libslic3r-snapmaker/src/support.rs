//! Support/ of Snapmaker Orca: the supports, which are its own where they differ from Bambu Studio's
//! (`libslic3r::support`).

pub mod support_spots_generator;
pub mod support_common;
pub mod support_material;
pub mod support_parameters;
pub mod tree_support;
pub mod tree_support_3d;
pub mod tree_support_common;

use crate::config_access::ConfigAccess;
use libslic3r::config::ConfigEnum;
use libslic3r::print::faithful as pf;
use libslic3r::print_config::{config_def::is_tree, enums::SupportType};
use libslic3r::support::support_common::SupportFillFactory;
use libslic3r::support::support_material::material::PrintObjectSupportMaterial;
use libslic3r::support::support_need::SupportNeed;
use libslic3r::{Error, Result};
use support_parameters::SupportParameters;

/// PrintObject.cpp:4438-4449 `void PrintObject::_generate_support_material()`. `this` is the object `idx` of `print`,
/// taken out of it.
pub fn generate_support_material(this: &mut pf::PrintObject, idx: usize, print: &pf::Print, fill_factory: &dyn SupportFillFactory) -> Result<()> {
    if is_tree(SupportType::from_int(this.config().int("support_type"))) {
        // TreeSupport tree_support(*this, m_slicing_params); tree_support.generate();
        let support_params = SupportParameters::new(this, print).map_err(|e| Error::Slicing(format!("{e:?}")))?;
        let bed = libslic3r::support::tree_support_3d::get_bed_shape_with_excluded_area(print.full_print_config(), false);
        let organic = tree_support_3d::OrganicTreeSupport3D { idx, fill_factory, throw_on_cancel: &|| {} };
        let params = support_params.clone();
        let mut ts = tree_support::tree_support_new(this, print, support_params, &bed);
        return tree_support::generate(&mut ts, &params, fill_factory, &organic);
    }
    // PrintObjectSupportMaterial support_material(this, m_slicing_params);
    let support_params = SupportParameters::new(this, print).map_err(|e| Error::Slicing(format!("{e:?}")))?;
    let mut support_material = PrintObjectSupportMaterial {
        m_print: print,
        m_object_config: this.config().clone(),
        m_slicing_params: this.slicing_parameters().clone(),
        m_support_params: support_params.shared.clone(),
        layer_sharp_tails: Vec::new(),
        layer_sharp_tails_height: Vec::new(),
        layer_cantilevers: Vec::new(),
        support_floor: None,
        custom_facets_projector: Some(&crate::print_object::PaintedSupports),
    };
    support_material::generate(&mut support_material, &support_params, this, fill_factory)
}

/// PrintObject.cpp:4618-4632 `SupportNecessaryType PrintObject::is_support_necessary()`, with the words of
/// `generate_support_material()` (:660-663) and the layers `add_unsupported_heights` (cli_plate_report.cpp:217-240) reads
/// before the regions are cleared.
pub fn is_support_necessary(this: &mut pf::PrintObject, print: &pf::Print) -> Result<Option<SupportNeed>> {
    let cantilevel_dist_thresh = 6. / libslic3r::libslic3r::scaling_factor();
    let support_params = SupportParameters::new(this, print).map_err(|e| Error::Slicing(format!("{e:?}")))?;
    let bed = libslic3r::support::tree_support_3d::get_bed_shape_with_excluded_area(print.full_print_config(), false);
    let object = this.model_object(print).name.clone();
    let tops: Vec<f64> = this.m_layers.iter().map(|layer| layer.print_z).collect();
    let mut ts = tree_support::tree_support_new(this, print, support_params, &bed);
    ts.support_type = SupportType::StTreeAuto as i32; // need to set support type to fully utilize the power of feature detection
    tree_support::detect_overhangs(&mut ts, true)?;
    let reason = if ts.has_sharp_tails {
        "floating regions"
    } else if ts.has_cantilever && ts.max_cantilever_dist > cantilevel_dist_thresh {
        "floating cantilever"
    } else {
        return Ok(None);
    };
    let unsupported = |i: &usize| !ts.layer_sharp_tails[*i].is_empty() || !ts.layer_cantilevers[*i].is_empty();
    Ok(Some(SupportNeed { object, step: 6, reason, layers: (0..tops.len()).filter(unsupported).map(|i| (i, tops[i])).collect() }))
}
