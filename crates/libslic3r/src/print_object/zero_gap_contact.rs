//! PrintObject.cpp 652-858 and 932-957: the bottom surfaces that stand on a support without a gap (GitHub #11540).

use super::{throw_if_canceled, PrintObject};
use crate::clipper::JoinType;
use crate::clipper_calls::{diff_ex, expand, intersection_ex, offset_ex, opening_ex, to_polygons, union_};
use crate::clipper_utils::cpp::{Expand, UnionEx};
use crate::flow::FlowRole;
use crate::gcode::wipe_tower::{cfg_enum, cfg_float};
use crate::geometry::{get_extents, ExPolygon, ExPolygons, Polygons};
use crate::layer::{Layer, LayerRegion};
use crate::libslic3r::{scaled_epsilon, scaling_factor};
use crate::print::faithful as pf;
use crate::print_config::enums::SupportType;
use crate::print_config::config_def::DynamicPrintConfig as PrintObjectConfig;
use crate::support::tree_support::CustomFacetsProjector;
use crate::surface::{Surface, SurfaceType, Surfaces};
use crate::triangle_selector::EnforcerBlockerType;
use crate::Result;

/// PrintObject.cpp:655 `const coord_t zero_gap_length_thresh = scale_(2);`: the minimum contact extent, mirroring
/// length_thresh_small_overhang in TreeSupport.cpp.
fn zero_gap_length_thresh() -> i64 {
    (2.0 / scaling_factor()) as i64
}

/// PrintObject.cpp:657-663 `double zero_gap_threshold_rad(const PrintObjectConfig &config)`: the same thresh_angle
/// convention as SupportMaterial::detect_overhangs: +1, clamp 89.
pub fn zero_gap_threshold_rad(config: &PrintObjectConfig) -> f64 {
    let support_threshold_angle = cfg_enum(config, "support_threshold_angle") as f64;
    let mut thresh_angle = if support_threshold_angle > 0. { support_threshold_angle + 1. } else { 0. };
    thresh_angle = thresh_angle.min(89.);
    // Geometry::deg2rad: T(PI) * angle / T(180.0)
    std::f64::consts::PI * thresh_angle / 180.0
}

/// PrintObject.cpp:665-673 `float scaled_external_perimeter_width(const Layer &layer)`: the real external-perimeter flow
/// width rather than config.line_width (which may be 0). Max across regions is conservative: a larger guard_r only
/// shrinks the Bottom mask.
fn scaled_external_perimeter_width(layer: &Layer) -> Result<f32> {
    let mut fw = 0f32;
    for layerm in layer.regions() {
        fw = fw.max(layerm.flow(FlowRole::ExternalPerimeter, layer.height)?.scaled_width() as f32);
    }
    Ok(fw)
}

/// PrintObject.cpp:675-694 `bool should_refine_zero_gap_contact(const PrintObjectConfig &config)`: Zero-gap Normal/auto
/// support only: refine stBottomBridge on fill_surfaces where a conservative top-contact candidate exists. Prefer false
/// Bridge over false Bottom. stNormalManual is not covered: its contacts come solely from the enforcer branch of
/// detect_contacts, so the geometric overhang mask would not describe them.
fn should_refine_zero_gap_contact(config: &PrintObjectConfig) -> bool {
    config.opt_bool("enable_support")
        && cfg_float(config, "support_top_z_distance") == 0.
        && cfg_enum(config, "support_type") == SupportType::StNormalAuto as i32
        && !config.opt_bool("support_on_build_plate_only")
        && !config.opt_bool("support_critical_regions_only")
        // Without interface layers the contact is printed with the sparse base pattern (see SupportParameters), which is
        // too weak a base for a regular bottom surface.
        && cfg_enum(config, "support_interface_top_layers") > 0
        // Classic support drops fill bridges from contacts only after process_external_surfaces assigns bridge_angle.
        // Keep legacy Bridge classification whenever bridge_no_support is on.
        && !config.opt_bool("bridge_no_support")
}

/// PrintObject.cpp:696-707 `bool is_significant_contact_piece(const ExPolygon &piece, float erode_r)`: mirror TreeSupport
/// check_small_overhang criterion B: keep pieces whose erosion remains non-empty and whose eroded bbox exceeds the length
/// threshold on at least one axis.
pub fn is_significant_contact_piece(piece: &ExPolygon, erode_r: f32) -> bool {
    if erode_r <= 0.0 {
        return false;
    }
    let eroded = offset_ex(piece, -erode_r);
    if eroded.is_empty() {
        return false;
    }
    let bbox_sz = get_extents(&eroded).size();
    bbox_sz.x > zero_gap_length_thresh() || bbox_sz.y > zero_gap_length_thresh()
}

/// PrintObject.cpp:709-717 `ExPolygons filter_significant_contact_pieces(ExPolygons pieces, float erode_r)`
pub fn filter_significant_contact_pieces(mut pieces: ExPolygons, erode_r: f32) -> ExPolygons {
    pieces.retain(|piece| is_significant_contact_piece(piece, erode_r));
    pieces
}

/// PrintObject.cpp:719-723 `struct ZeroGapContactMask`
#[derive(Default)]
struct ZeroGapContactMask {
    polygons: ExPolygons,
    /// leftover / inset sliver filter, <= the opening radius
    sliver_r: f32,
}

/// PrintObject.cpp:725-811 `ZeroGapContactMask compute_zero_gap_contact_mask(const PrintObject &object, const Layer &layer,
/// const Layer &lower_layer, size_t layer_id, const std::vector<Polygons> &blockers, const std::vector<Polygons>
/// &enforcers)`: Lightweight zero-gap top-contact candidate. Intentionally conservative vs classic detect_overhangs.
fn compute_zero_gap_contact_mask(supports: &ZeroGapSupports, layer: &Layer, lower_layer: &Layer, layer_id: usize) -> Result<ZeroGapContactMask> {
    let ZeroGapSupports { config, blockers, enforcers } = supports;
    let mut result = ZeroGapContactMask::default();
    let extrusion_width_scaled = scaled_external_perimeter_width(layer)?;
    if extrusion_width_scaled <= 0.0 {
        return Ok(result);
    }

    let threshold_rad = zero_gap_threshold_rad(config);
    let angle_offset = if threshold_rad > 0. {
        (lower_layer.height / threshold_rad.tan() / scaling_factor()) as f32
    } else {
        0.5f32 * extrusion_width_scaled
    };
    // Opening radius covering both the threshold angle and the small-overhang lower bound.
    let guard_r = (2.5f32 * extrusion_width_scaled).max(angle_offset);
    result.sliver_r = 2.5f32 * extrusion_width_scaled;
    if guard_r <= 0.0 {
        return Ok(result);
    }

    let lower_polygons = to_polygons(&lower_layer.lslices);

    // Automatic overhangs, approximating detect_overhangs: the opening drops what the threshold angle and small-overhang
    // removal would have dropped.
    let mut mask = ExPolygons::new();
    {
        let lower_expanded =
            if angle_offset > 0.0 { lower_polygons.as_slice().expand(angle_offset, JoinType::jtSquare, 0.) } else { lower_polygons.clone() };
        let raw = diff_ex(layer.lslices.as_slice(), lower_expanded.as_slice());
        if !raw.is_empty() {
            mask = intersection_ex(opening_ex(raw.as_slice(), guard_r).as_slice(), raw.as_slice());
            mask = filter_significant_contact_pieces(mask, guard_r);
        }
    }

    // Support enforcers, mirroring detect_contacts: they enforce support as if the slope were 90 degrees, so neither the
    // threshold angle nor small-overhang removal applies. Running the opening here would discard narrow painted strips that
    // do get a contact interface.
    if let Some(enforcers) = enforcers.get(layer_id).filter(|enforcers| !enforcers.is_empty()) {
        let mut enforced = diff_ex(
            intersection_ex(layer.lslices.as_slice(), enforcers.as_slice()).as_slice(),
            lower_polygons.as_slice().expand(0.05f32 * extrusion_width_scaled, JoinType::jtSquare, 0.).as_slice(),
        );
        enforced = filter_significant_contact_pieces(enforced, result.sliver_r);
        if !enforced.is_empty() {
            mask = if mask.is_empty() { enforced } else { mask.as_slice().union_ex((enforced.as_slice(), false)) };
        }
    }
    if mask.is_empty() {
        return Ok(result);
    }

    // Support blockers (expand slightly, matching SupportMaterial). Classic support lets an enforcer win over a blocker;
    // subtracting from the whole mask is stricter on purpose.
    if let Some(blockers) = blockers.get(layer_id).filter(|blockers| !blockers.is_empty()) {
        let blocker = expand(union_(blockers.as_slice()).as_slice(), (1000. * scaled_epsilon()) as f32);
        mask = diff_ex(mask.as_slice(), blocker.as_slice());
        if mask.is_empty() {
            return Ok(result);
        }
    }

    // Negative support_expansion shrinks contacts in classic support; mirror that. Classic support spares enforcers from it,
    // so applying it here is stricter on purpose.
    let xy_expansion = (cfg_float(config, "support_expansion") / scaling_factor()) as f32;
    if (xy_expansion as f64) < -scaled_epsilon() {
        mask = offset_ex(mask.as_slice(), xy_expansion);
        if mask.is_empty() {
            return Ok(result);
        }
    }

    // Lateral gap between support and object wall is not covered by the opening; erode so the unsupported rim stays Bridge.
    let xy_gap = (cfg_float(config, "support_object_xy_distance") / scaling_factor()) as f32;
    if xy_gap as f64 > scaled_epsilon() {
        mask = offset_ex(mask.as_slice(), -xy_gap);
        if mask.is_empty() {
            return Ok(result);
        }
    }

    // Re-filter leftover slivers after shrinks. Use sliver_r, not guard_r: the angle opening already ran, and xy_gap must
    // not apply that radius a second time.
    result.polygons = filter_significant_contact_pieces(mask, result.sliver_r);
    Ok(result)
}

/// PrintObject.cpp:813-858 `void refine_fill_surfaces_for_zero_gap_contact(LayerRegion &layerm, const ExPolygons &mask, float
/// sliver_r)`: Split each stBottomBridge fill surface into supported (stBottom) / unsupported (stBottomBridge). Only
/// significant contact pieces are promoted; everything else of the original surface stays a single Bridge remainder
/// (slivers are merged back, not left as separate islands). slices are left unchanged.
fn refine_fill_surfaces_for_zero_gap_contact(layerm: &mut LayerRegion, mask: &[ExPolygon], sliver_r: f32) {
    if mask.is_empty() || sliver_r <= 0.0 {
        return;
    }

    let mut out: Surfaces = Vec::with_capacity(layerm.fill_surfaces.surfaces.len());
    for surface in std::mem::take(&mut layerm.fill_surfaces.surfaces) {
        if surface.surface_type != SurfaceType::BottomBridge {
            out.push(surface);
            continue;
        }

        // fill_surfaces is already inset by perimeters; do not re-apply the full overhang opening radius here or a valid
        // contact would fail the bbox test.
        let mut promoted = intersection_ex(&surface.expolygon, mask);
        promoted.retain(|expoly| is_significant_contact_piece(expoly, sliver_r));
        if promoted.is_empty() {
            out.push(surface);
            continue;
        }

        // Remainder must be computed before moving promoted polygons.
        let remainder = diff_ex(&surface.expolygon, promoted.as_slice());
        out.extend(promoted.into_iter().map(|expolygon| Surface { expolygon, surface_type: SurfaceType::Bottom, ..surface.clone() }));
        // Original minus promoted: rim, true overhang, and rejected slivers stay Bridge together.
        out.extend(remainder.into_iter().map(|expolygon| Surface { expolygon, ..surface.clone() }));
    }
    layerm.fill_surfaces.surfaces = out;
}

/// What the refinement reads of the print object of `Print::apply()`.
#[derive(Clone)]
pub(crate) struct ZeroGapSupports {
    config: PrintObjectConfig,
    blockers: Vec<Polygons>,
    enforcers: Vec<Polygons>,
}

/// PrintObject.cpp:935-942. None for an object that is not refined.
pub(crate) fn zero_gap_supports(object: &pf::PrintObject, print: &pf::Print) -> Result<Option<ZeroGapSupports>> {
    // Gate ZERO_GAP_CONTACT (`=0`: every overhang is a bridge, as before).
    if !(object.layers().len() > 1 && should_refine_zero_gap_contact(object.config()) && crate::faithful_gate("ZERO_GAP_CONTACT")) {
        return Ok(None);
    }
    // Both sources must be collected, exactly like SupportAnnotations does: slice_support_*() only sees blocker / enforcer
    // volumes, painted-on-mesh ones arrive as custom facets.
    let canceled = |_| crate::Error::Cancelled;
    let painted = super::faithful::PaintedSupports;
    let mut blockers = object.slice_support_blockers(print).map_err(canceled)?;
    painted.project_and_append_custom_facets(object, print, false, EnforcerBlockerType::BLOCKER, &mut blockers, None);
    let mut enforcers = object.slice_support_enforcers(print).map_err(canceled)?;
    painted.project_and_append_custom_facets(object, print, false, EnforcerBlockerType::ENFORCER, &mut enforcers, None);
    Ok(Some(ZeroGapSupports { config: object.config().clone(), blockers, enforcers }))
}

/// PrintObject.cpp:943-956
pub(super) fn refine_zero_gap_contacts(this: &mut PrintObject) -> Result<()> {
    let Some(supports) = this.zero_gap_supports.take() else { return Ok(()) };
    let layers = &this.layers;
    let masks = PrintObject::parallel_for(layers.len(), |layer_id| match layer_id {
        0 => Ok(ZeroGapContactMask::default()),
        _ => compute_zero_gap_contact_mask(&supports, &layers[layer_id], &layers[layer_id - 1], layer_id),
    })?;
    for (layer, mask) in this.layers.iter_mut().zip(&masks) {
        for layerm in layer.regions_mut() {
            refine_fill_surfaces_for_zero_gap_contact(layerm, &mask.polygons, mask.sliver_r);
        }
    }
    throw_if_canceled(this)
}
