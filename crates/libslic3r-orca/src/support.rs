//! Support/ of OrcaSlicer: the supports, which are its own where they differ from Bambu Studio's (`libslic3r::support`).

pub mod support_common;
pub mod support_material;
pub mod support_parameters;

use crate::print::is_tree;
use libslic3r::print::faithful as pf;
use libslic3r::support::support_material::material::PrintObjectSupportMaterial;
use libslic3r::{Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::print_object::PaintedSupports;
use support_parameters::SupportParameters;

/// `void PrintObject::_generate_support_material()` (PrintObject.cpp). `this` is an object of `print`, taken out of it.
///
/// FIDELITY-NOTE: partial: the tree supports (TreeSupport.cpp, TreeSupport3D.cpp, TreeModelVolumes.cpp) and the belt floor
/// (BeltFloorContext.cpp) are not ported; an object that asks for them is refused.
pub fn generate_support_material(this: &mut pf::PrintObject, print: &pf::Print) -> Result<()> {
    if print.config().boolean("belt_printer") {
        return Err(Error::Slicing("the OrcaSlicer engine of this program does not make supports for a belt printer yet".to_string()));
    }
    if is_tree(this.config().int("support_type")) {
        return Err(Error::Slicing("the OrcaSlicer engine of this program does not make tree supports yet".to_string()));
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
        custom_facets_projector: Some(&PaintedSupports),
    };
    support_material::generate(&mut support_material, &support_params, this)
}
