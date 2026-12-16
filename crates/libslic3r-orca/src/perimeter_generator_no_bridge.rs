//! PerimeterGenerator.cpp:2129-2336: the sacrificial bridges of counterbore holes.

use crate::clipper_utils::*;
use crate::perimeter_generator::PerimeterGenerator;
use libslic3r::bridge_detector::BridgeDetector;
use libslic3r::geometry::{ExPolygon, ExPolygons, Polygons};
use libslic3r::perimeter_generator::pgcu::simplify_p;
use libslic3r::surface::Surface;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::*;
use libslic3r_snapmaker::perimeter_generator::union_ex_2;

/// PrintConfig.hpp:416 `enum CounterboreHoleBridgingOption`: `chbNone`, `chbBridges`, `chbFilled`
const CHB_NONE: i32 = 0;
const CHB_FILLED: i32 = 2;

impl PerimeterGenerator<'_> {
    /// PerimeterGenerator.cpp:2130-2336 `void PerimeterGenerator::process_no_bridge(Surfaces& all_surfaces, coord_t
    /// perimeter_spacing, coord_t ext_perimeter_width)`. Orca: sacrificial bridge layer algorithm ported from SuperSlicer.
    pub(crate) fn process_no_bridge(&mut self, all_surfaces: &mut Vec<Surface>, perimeter_spacing: i64, ext_perimeter_width: i64) {
        let counterbore_hole_bridging = self.config.int("counterbore_hole_bridging");
        if counterbore_hole_bridging == CHB_NONE {
            return; // return if counterbore hole is not enabled
        }

        //store surface for bridge infill to avoid unsupported perimeters (but the first one, this one is always good)
        let Some(lower_slices) = self.lower_slices.filter(|lower_slices| !lower_slices.is_empty()) else {
            return;
        };
        let bridged_infill_margin = scale_(BRIDGE_INFILL_MARGIN);

        let mut surface_idx = 0usize;
        while surface_idx < all_surfaces.len() {
            let mut last: ExPolygons = vec![all_surfaces[surface_idx].expolygon.clone()];
            //compute our unsupported surface
            let unsupported = diff_ex_safety(last.as_slice(), lower_slices.as_slice());
            if !unsupported.is_empty() {
                //remove small overhangs
                let mut unsupported_filtered = opening_ex(unsupported.as_slice(), perimeter_spacing as f32);

                if !unsupported_filtered.is_empty() {
                    //extract only the useful part of the lower layer. The safety offset is really needed here.
                    let support = diff_ex_safety(last.as_slice(), unsupported.as_slice());
                    //only consider the part that can be bridged (really, by the bridge algorithm)
                    //a detector per island
                    let mut bridgeable = ExPolygons::new();
                    // ORCA: Relative/Align Bridge Angle
                    let custom_angle_deg = self.config.float("bridge_angle");
                    let detect_angle_rad = if custom_angle_deg > 0. && !self.config.boolean("relative_bridge_angle") {
                        libslic3r::geometry::deg2rad(custom_angle_deg)
                            + if self.config.boolean("align_infill_direction_to_model") { self.m_model_rotation_rad } else { 0. }
                    } else {
                        0.
                    };
                    for unsupported in &unsupported_filtered {
                        // Use a finer BridgeDetector. This affects coverage resolution, not extrusion spacing.
                        let mut detector = BridgeDetector::new(unsupported.clone(), &support, perimeter_spacing / 4);
                        if detector.detect_angle(detect_angle_rad) {
                            bridgeable.extend(union_ex_polygons(&detector.coverage_unclipped(-1., true)));
                        }
                    }
                    if !bridgeable.is_empty() && !all_surfaces[surface_idx].expolygon.holes.is_empty() {
                        // keep out if cannot be bridged or no holes to bridge
                        let bridge_anchor_offset = bridged_infill_margin.min(perimeter_spacing as f64).min(ext_perimeter_width as f64);

                        // Handle filled vs partial counterbore bridging modes.
                        if counterbore_hole_bridging == CHB_FILLED {
                            // shrink it to survive the strict bridge-candidate filter
                            unsupported_filtered = offset_ex(unsupported_filtered.as_slice(), (-perimeter_spacing) as f32);

                            //we bridge everything, even the not-bridgeable bits
                            let mut i = 0usize;
                            while i < unsupported_filtered.len() {
                                let poly_unsupp = &unsupported_filtered[i];
                                // Polygon.cpp `Polygon::simplify(double tolerance)` is `ExPolygon::simplify_p` of the contour alone.
                                let contour_simplified =
                                    simplify_p(&ExPolygon { contour: poly_unsupp.contour.clone(), holes: Vec::new() }, perimeter_spacing as f64);
                                let mut poly_unsupp_bigger = poly_unsupp.clone();
                                let contour_bigger = offset(&poly_unsupp_bigger.contour, bridged_infill_margin as f32);
                                if contour_bigger.len() == 1 {
                                    poly_unsupp_bigger.contour = contour_bigger[0].clone();
                                }

                                //check convex, has some bridge, not overhang
                                if contour_simplified.len() == 1
                                    && contour_bigger.len() == 1
                                    && contour_simplified[0].concave_points(0.).is_empty()
                                    && !intersection_ex(bridgeable.as_slice(), std::slice::from_ref(poly_unsupp)).is_empty()
                                    && diff_ex_safety(
                                        std::slice::from_ref(&poly_unsupp_bigger),
                                        union_ex_2(&last, &offset_ex(bridgeable.as_slice(), (bridged_infill_margin + (perimeter_spacing / 2) as f64) as f32))
                                            .as_slice(),
                                    )
                                    .is_empty()
                                {
                                    //ok, keep it
                                    i += 1;
                                } else {
                                    unsupported_filtered.remove(i);
                                }
                            }

                            // restore it back to its original size and add anchor
                            unsupported_filtered = offset_ex(unsupported_filtered.as_slice(), (perimeter_spacing as f64 + bridge_anchor_offset) as f32);
                            // clamp to the original surface, to avoid creating new unsupported areas
                            unsupported_filtered = intersection_ex(last.as_slice(), unsupported_filtered.as_slice());

                            for expol in &mut unsupported_filtered {
                                // Remove holes that need sacrificial fill, but keep holes
                                // whose wall is already supported by the lower layer.
                                let hole_wall_width = (ext_perimeter_width / 2) as f32;
                                let mut hole_idx = 0usize;
                                while hole_idx < expol.holes.len() {
                                    let mut hole_area_contour = expol.holes[hole_idx].clone();
                                    hole_area_contour.make_counter_clockwise();

                                    let hole_area: ExPolygons = vec![ExPolygon::new(hole_area_contour.clone())];
                                    let mut hole_wall_area = diff_ex_safety(offset_ex(&hole_area_contour, hole_wall_width).as_slice(), hole_area.as_slice());
                                    hole_wall_area = intersection_ex_safety(hole_wall_area.as_slice(), std::slice::from_ref(&*expol));
                                    if !hole_wall_area.is_empty() && intersection_ex_safety(hole_wall_area.as_slice(), lower_slices.as_slice()).is_empty() {
                                        expol.holes.remove(hole_idx);
                                    } else {
                                        hole_idx += 1; // keep this hole, it won't be bridged, so we need to keep it as a hole
                                    }
                                }

                                //detect inside volume
                                let mut surface_idx_other = 0usize;
                                while surface_idx_other < all_surfaces.len() {
                                    if surface_idx != surface_idx_other
                                        && !intersection_ex(std::slice::from_ref(&*expol), std::slice::from_ref(&all_surfaces[surface_idx_other].expolygon))
                                            .is_empty()
                                    {
                                        //this means that other_surf was inside an expol holes
                                        //as we removed them, we need to add a new one
                                        let new_poly = offset2_ex(
                                            std::slice::from_ref(&all_surfaces[surface_idx_other].expolygon),
                                            (-bridged_infill_margin - perimeter_spacing as f64) as f32,
                                            perimeter_spacing as f32,
                                        );
                                        for poly in &new_poly {
                                            let mut hole = poly.contour.clone();
                                            hole.make_clockwise();
                                            expol.holes.push(hole);
                                        }
                                        if new_poly.len() == 1 {
                                            all_surfaces[surface_idx_other].expolygon = new_poly[0].clone();
                                        } else {
                                            for poly in &new_poly {
                                                let mut new_surf = all_surfaces[surface_idx_other].clone();
                                                new_surf.expolygon = poly.clone();
                                                all_surfaces.push(new_surf);
                                            }
                                            all_surfaces.remove(surface_idx_other);
                                            if surface_idx_other < surface_idx {
                                                surface_idx -= 1;
                                            }
                                            surface_idx_other = surface_idx_other.wrapping_sub(1);
                                        }
                                    }
                                    surface_idx_other = surface_idx_other.wrapping_add(1);
                                }
                            }
                        } else {
                            // Orca: Partial counterbore bridging is mask-based. Preserve the supported
                            // remainder and use simplified BridgeDetector coverage to derive the
                            // bridgeable counterbore span. The span is grown from supported material,
                            // shrunk back, stripped from the remaining normal surface, and expanded back.
                            // It is then prevented from intruding deeper into it than the explicit anchor overlap.
                            // Finally, add the allowed anchor band from it then remove the
                            // narrow hole-side wall contact, which must remain unbridgeable.
                            let remaining = diff_ex_safety(last.as_slice(), unsupported_filtered.as_slice());

                            let mut bridgeable_filtered = ExPolygons::new();
                            for poly in &bridgeable {
                                bridgeable_filtered.extend(union_ex_polygons(&simplify_p(poly, perimeter_spacing as f64)));
                            }
                            bridgeable_filtered = opening_ex(bridgeable_filtered.as_slice(), ext_perimeter_width as f32);

                            // Get rid of coarseness of the resulted bridgeable area by using the original supported area as reference.
                            // This is to avoid keeping tiny bridgeable areas that are far from the supported area, or protrude into it.
                            bridgeable_filtered = union_ex_2(&offset_ex(remaining.as_slice(), perimeter_spacing as f32), &bridgeable_filtered);
                            bridgeable_filtered = offset_ex(bridgeable_filtered.as_slice(), (-perimeter_spacing) as f32);
                            bridgeable_filtered = diff_ex_safety(bridgeable_filtered.as_slice(), remaining.as_slice());
                            bridgeable_filtered = opening_ex(bridgeable_filtered.as_slice(), (ext_perimeter_width / 2) as f32); // filter noise from the diff_ex
                            bridgeable_filtered = offset_ex(bridgeable_filtered.as_slice(), perimeter_spacing as f32); // restore the size to the original bridgeable area
                            // Safety measure: Keep the bridge mask from intruding deeper into the
                            // supported anchor region than the explicit anchor overlap.
                            bridgeable_filtered =
                                diff_ex(bridgeable_filtered.as_slice(), offset_ex(remaining.as_slice(), (-bridge_anchor_offset) as f32).as_slice());

                            let bridge_anchor_areas =
                                intersection_ex(remaining.as_slice(), offset_ex(unsupported_filtered.as_slice(), bridge_anchor_offset as f32).as_slice());
                            unsupported_filtered = union_ex_2(&bridgeable_filtered, &bridge_anchor_areas); // add bridge anchor
                            // remove anchor area from hole-side walls, it must remain unbridgeable
                            unsupported_filtered = opening_ex(unsupported_filtered.as_slice(), bridge_anchor_offset as f32);

                            // update 'last' only if we have a valid bridgeable area, otherwise we will lose the original unsupported area
                            if !unsupported_filtered.is_empty() {
                                last = remaining;
                            }
                        }
                    } else {
                        unsupported_filtered.clear();
                    }

                    if !unsupported_filtered.is_empty() {
                        //add this directly to the infill list.
                        // this will avoid to throw wrong offsets into a good polygons
                        self.append_fill_surfaces(&unsupported_filtered);

                        // store the results
                        last = diff_ex_safety(last.as_slice(), unsupported_filtered.as_slice());
                        //remove "thin air" polygons (note: it assumes that all polygons below will be extruded)
                        let mut i = 0usize;
                        while i < last.len() {
                            if intersection_ex(support.as_slice(), std::slice::from_ref(&last[i])).is_empty() {
                                let thin_air = last.remove(i);
                                self.append_fill_surfaces(std::slice::from_ref(&thin_air));
                            } else {
                                i += 1;
                            }
                        }
                    }
                }
            }
            if last.is_empty() {
                all_surfaces.remove(surface_idx);
            } else {
                all_surfaces[surface_idx].expolygon = last[0].clone();
                for expolygon in &last[1..] {
                    let mut surface = all_surfaces[surface_idx].clone();
                    surface.expolygon = expolygon.clone();
                    all_surfaces.push(surface);
                }
                surface_idx += 1;
            }
        }
    }
}
