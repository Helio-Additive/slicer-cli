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
pub fn live_support_need(check: SupportNeedCheck, print: &mut Print, model_object_id: usize, live_layers: &[Layer]) -> Result<Option<SupportNeed>> {
    let Some(k) = print.m_objects.iter().position(|o| o.m_model_object == model_object_id) else { return Ok(None) };
    faithful_layers_from_live(&mut print.m_objects[k], live_layers);
    let mut object = print.m_objects.remove(k);
    let need = check(&mut object, print);
    print.m_objects.insert(k, object);
    need
}
