//! Support/ of Snapmaker Orca: the supports, which are its own where they differ from Bambu Studio's
//! (`libslic3r::support`).

pub mod support_common;
pub mod support_material;
pub mod support_parameters;

use crate::config_access::ConfigAccess;
use libslic3r::config::ConfigEnum;
use libslic3r::print::faithful as pf;
use libslic3r::print_config::{config_def::is_tree, enums::SupportType};
use libslic3r::support::support_common::SupportFillFactory;
use libslic3r::support::support_material::material::PrintObjectSupportMaterial;
use libslic3r::{Error, Result};
use support_parameters::SupportParameters;

/// PrintObject.cpp:4425-4436 `void PrintObject::_generate_support_material()`. `this` is the object `idx` of `print`,
/// taken out of it.
pub fn generate_support_material(this: &mut pf::PrintObject, idx: usize, print: &pf::Print, fill_factory: &dyn SupportFillFactory) -> Result<()> {
    if is_tree(SupportType::from_int(this.config().int("support_type"))) {
        return libslic3r::support::tree_support_3d::generate_support_material_bambu(this, idx, print, fill_factory);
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
        custom_facets_projector: None,
    };
    support_material::generate(&mut support_material, &support_params, this, fill_factory)
}
