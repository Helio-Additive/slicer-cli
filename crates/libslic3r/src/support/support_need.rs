//! Print.cpp and PrintObject.cpp: the warning about an object that is printed without supports and needs them.

use crate::layer::Layer;
use crate::print::faithful::{Print, PrintObject};
use crate::support::tree_support_3d::faithful_layers_from_live;
use crate::Result;

/// What `PrintObject::is_support_necessary()` found in an object.
#[derive(Debug, Clone, PartialEq)]
pub struct SupportNeed {
    /// The name of the object.
    pub object: String,
    /// `posSupportMaterial` (Print.hpp `PrintObjectStep`).
    pub step: i32,
    /// The reason in the words of the warning (PrintObject.cpp `reasons`).
    pub reason: &'static str,
    /// The layers with regions that nothing holds: the index and the top of each.
    pub layers: Vec<(usize, f64)>,
}

/// An engine's `PrintObject::is_support_necessary()`, for an object taken out of its print.
pub type SupportNeedCheck = fn(&mut PrintObject, &Print) -> Result<Option<SupportNeed>>;

/// Runs the check on the object of `print` that stands for the live object with these layers; `None` when there is none.
pub fn live_support_need(check: SupportNeedCheck, print: &mut Print, place: Option<usize>, live_layers: &[Layer]) -> Result<Option<SupportNeed>> {
    let Some(k) = place else { return Ok(None) };
    faithful_layers_from_live(&mut print.m_objects[k], live_layers);
    let mut object = print.m_objects.remove(k);
    let need = check(&mut object, print);
    print.m_objects.insert(k, object);
    need
}

/// PrintObject.cpp:6524-6538 `SupportNecessaryType PrintObject::is_support_necessary()`, with the words of
/// `generate_support_material()` (:1348-1354) and the layers `add_unsupported_heights` (cli_plate_report.cpp:215-240) reads
/// before `clear_support_layers()` (:1506-1518) empties them: the regions of a layer are kept by the tree support here,
/// not by the layer, so there is nothing to empty but the support layers.
pub fn is_support_necessary(this: &mut PrintObject, print: &Print) -> Result<Option<SupportNeed>> {
    use crate::support::support_parameters::SupportParameters;
    use crate::support::tree_support::TreeSupport;
    // const double cantilevel_dist_thresh = scale_(6);
    let cantilevel_dist_thresh = 6. / crate::libslic3r::scaling_factor();
    let object = this.model_object(print).name.clone();
    let tops: Vec<f64> = this.m_layers.iter().map(|layer| layer.print_z).collect();
    let need = {
        // TreeSupport tree_support(*this, m_slicing_params);
        let slicing_params = this.slicing_parameters().clone();
        let support_params = SupportParameters::new(this, print).map_err(crate::Error::Flow)?;
        let bed = crate::support::tree_support_3d::get_bed_shape_with_excluded_area(print.full_print_config(), false);
        let mut tree_support = TreeSupport::new(this, print, &slicing_params, support_params, &bed);
        // detect_overhangs() reads the painted facets of the object itself (TreeSupport.cpp:1132-1133).
        tree_support.custom_facets_projector = Some(Box::new(crate::print_object::faithful::PaintedSupports));
        // need to set support type to fully utilize the power of feature detection
        tree_support.support_type = crate::print_config::enums::SupportType::StTreeAuto as i32;
        tree_support.detect_overhangs(true)?;
        let reason = if tree_support.has_sharp_tails {
            Some("floating regions")
        } else if tree_support.has_cantilever && tree_support.max_cantilever_dist > cantilevel_dist_thresh {
            Some("floating cantilever")
        } else {
            None
        };
        reason.map(|reason| {
            let unsupported = |i: &usize| !tree_support.layer_sharp_tails[*i].is_empty() || !tree_support.layer_cantilevers[*i].is_empty();
            // `posSupportMaterial` is the sixth step of an object (Print.hpp 133-135).
            SupportNeed { object, step: 5, reason, layers: (0..tops.len()).filter(unsupported).map(|i| (i, tops[i])).collect() }
        })
    };
    // this->clear_support_layers();
    if this.m_shared_object.is_none() {
        this.m_support_layers.clear();
    }
    Ok(need)
}
