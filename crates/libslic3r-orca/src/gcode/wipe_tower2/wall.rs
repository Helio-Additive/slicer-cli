//! WipeTower2.cpp:2005-2158 and 2649-2802: what `finish_layer` prints of the prime tower: the fill of what the tool changes
//! leave free, the walls and the brim.

use super::*;
use crate::clipper_utils::{diff_ex, offset, offset_ex, union_};
use crate::fill_base::{Fill, FillParams};
use crate::infill_pattern::InfillPattern;
use libslic3r::gcode::wipe_tower::{contrust_gap_for_skip_points, generate_rectange, generate_rectange_polygon};
use libslic3r::geometry::{ExPolygon, Line, Polyline};
use libslic3r::surface::{Surface, SurfaceType};
use libslic3r_snapmaker::gcode::wipe_tower2::writer::sincos;
use libslic3r_snapmaker::libslic3r::{scaled_coord_of_float, unscale_};

/// `unscale(Point).cast<float>()`
fn unscale_cast_f(p: &Point) -> Vec2f {
    Vec2f::new(unscale_(p.x as f64) as f32, unscale_(p.y as f64) as f32)
}

/// Polygon.hpp `to_polyline(const Polygon&)`: the first point is added again at the end.
pub(crate) fn to_polyline(polygon: &Polygon) -> Polyline {
    let mut polyline = Polyline::new();
    polyline.points.extend_from_slice(polygon.points());
    polyline.points.extend(polygon.points().first().copied());
    polyline
}

/// The kinds of the points of the wall with the stabilization cone, WipeTower2.cpp:2743
#[derive(Clone, Copy, PartialEq, Eq)]
enum PointType {
    Arc,
    Corner,
    ArcStart,
    ArcEnd,
}

/// What the outline of a tower with ribs depends on. Both towers have the same function for it.
pub(crate) struct RibTower {
    pub width: f32,
    pub depth: f32,
    pub height: f32,
    pub rib_width: f32,
    pub rib_length: f32,
}

impl RibTower {
    /// WipeTower.cpp:5304-5338 and WipeTower2.cpp:2649-2688 `generate_rib_polygon`
    pub fn generate_rib_polygon(&self, wt_box: &BoxCoordinates, z_pos: f32, y_shift: f32) -> Polygon {
        let diagonal_width = scaled_coord_of_float(self.rib_width) / 2;
        let (a, b) = (self.width, self.depth);
        let mut line_1 = Line::new(new_scale(Vec2f::zero()), new_scale(Vec2f::new(a, b)));
        let mut line_2 = Line::new(new_scale(Vec2f::new(a, 0.)), new_scale(Vec2f::new(0., b)));
        let diagonal_extra_length = cpp_max(0., self.rib_length - unscale_(line_1.length()) as f32) / 2.;
        // `get_current_layer_rib_len`
        let rib_len = (self.height - z_pos).abs() / self.height * diagonal_extra_length;
        let diagonal_extra_length = scaled_coord_of_float(rib_len) as f32;
        let y_shift = Point::new(0, scaled_coord_of_float(y_shift));

        line_1.extend(diagonal_extra_length as f64);
        line_2.extend(diagonal_extra_length as f64);
        let (line_1, line_2) = (line_1.translate(-y_shift), line_2.translate(-y_shift));

        let poly = Polygon::from_points([wt_box.ld, wt_box.rd, wt_box.ru, wt_box.lu].map(new_scale).to_vec());
        let polygons = [generate_rectange(&line_1, diagonal_width), generate_rectange(&line_2, diagonal_width), poly];
        union_(polygons.as_slice()).swap_remove(0)
    }
}

impl WipeTower2 {
    /// WipeTower2.cpp:2053-2111: the infill that supports the material to be printed above.
    fn extrude_empty_grid(&self, writer: &mut WipeTowerWriter2, fill_box: &BoxCoordinates, first_layer: bool, feedrate: f32) {
        let pw = self.m_perimeter_width;
        let dy = fill_box.lu.y - fill_box.ld.y - pw;
        let mut left = fill_box.lu.x + 2. * pw;
        let mut right = fill_box.ru.x - 2. * pw;
        if dy <= pw {
            return;
        }

        writer
            .travel_to(fill_box.ld + Vec2f::new(pw * 2., 0.), 0.)
            .append(";--------------------\n; CP EMPTY GRID START\n")
            .comment_with_value(" layer #", self.m_num_layer_changes as i32 + 1);

        // Is there a soluble filament wiped/rammed at the next layer?
        // If so, the infill should not be sparse.
        let soluble_above = self.m_plan.get(self.m_layer_info + 1).is_some_and(|layer| {
            layer.tool_changes.iter().any(|tch| self.m_filpar[tch.new_tool].is_soluble || self.m_filpar[tch.old_tool].is_soluble)
        });
        if soluble_above || (first_layer && self.m_adhesion) {
            let mut sparse_factor = 1.5; // 1=solid, 2=every other line, etc.
            if first_layer {
                // the infill should touch perimeters
                left -= pw;
                right += pw;
                sparse_factor = 1.;
            }
            let mut y = fill_box.ld.y + pw;
            let n = (dy / (pw * sparse_factor)) as i32;
            let spacing = (dy - pw) / (n - 1) as f32;
            for i in 0..n {
                writer.extrude(writer.x(), y, feedrate).extrude(if i % 2 != 0 { left } else { right }, y, 0.);
                y += spacing;
            }
            writer.extrude(writer.x(), fill_box.lu.y, 0.);
        } else {
            // Extrude an inverse U at the left of the region and the sparse infill.
            writer.extrude_to(fill_box.lu + Vec2f::new(pw * 2., 0.), feedrate);

            let n = 1 + ((right - left) / self.m_bridging) as i32;
            let dx = (right - left) / n as f32;
            for i in 1..=n {
                let x = dx.mul_add(i as f32, left);
                writer.travel(x, writer.y(), 0.);
                writer.extrude(x, if i % 2 != 0 { fill_box.rd.y } else { fill_box.ru.y }, 0.);
            }
        }

        writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");
    }

    /// WipeTower2.cpp:2129-2168, the brim of the first layer. Returns its outermost line.
    fn extrude_brim(&mut self, writer: &mut WipeTowerWriter2, mut poly: Polygon, spacing: f32) -> Polygon {
        writer.append("; WIPE_TOWER_BRIM_START\n");
        let loops_num = ((self.wanted_brim_width() + spacing / 2.) / spacing) as usize;

        for _ in 0..loops_num {
            poly = offset(&poly, scale_(spacing as f64) as f32).swap_remove(0);
            let points = poly.points();
            let cp = poly.closest_point_index(&new_scale(writer.pos())) as usize;
            writer.travel_to(unscale_cast_f(&points[cp]), 0.);
            for i in (cp + 1..points.len()).chain(0..=cp) {
                writer.extrude_to(unscale_cast_f(&points[i]), 0.);
            }
        }
        writer.append("; WIPE_TOWER_BRIM_END\n");
        // Save actual brim width to be later passed to the Print object, which will use it for skirt calculation and pass it to
        // GLCanvas for precise preview box
        self.m_wipe_tower_brim_width_real = loops_num as f32 * spacing;

        // Compute actual first-layer bounding box from the outermost brim polygon, matching how WipeTower::get_bbx() uses
        // m_outer_wall extents.
        let b = poly.bounding_box();
        let unscale = |p: &Point| Vec2d::new(unscale_(p.x as f64), unscale_(p.y as f64));
        self.m_first_layer_bbx = Some(BoundingBoxf::new_from_points(unscale(&b.min), unscale(&b.max)));
        poly
    }

    /// WipeTower2.cpp:2005-2188
    pub fn finish_layer(&mut self) -> Result<ToolChangeResult, String> {
        self.m_current_layer_finished = true;

        let old_tool = self.m_current_tool;
        let pw = self.m_perimeter_width;

        let mut writer = self.new_writer();
        writer.set_y_shift(self.m_y_shift);

        // Slow down on the 1st layer.
        let first_layer = self.prints_as_first_layer();
        let feedrate_of = |speed: f32| {
            if first_layer {
                self.m_first_layer_speed * 60.
            } else {
                cpp_min(self.m_wipe_tower_max_purge_speed * 60., speed * 60.)
            }
        };
        let mut feedrate = feedrate_of(self.m_infill_speed);
        if self.m_enable_tower_interface_features && self.m_prev_layer_had_interface {
            feedrate = cpp_min(feedrate, 20. * 60.);
        }
        let wall_feedrate = feedrate_of(self.m_perimeter_speed);
        let layer = self.layer_info();
        let (layer_depth, layer_height, combined_away) = (layer.depth, layer.height, layer.combined_away);
        let toolchanges_depth = layer.toolchanges_depth();
        let current_depth = layer_depth - toolchanges_depth;
        let fill_box =
            BoxCoordinates::from_pos(Vec2f::new(pw, layer_depth - (current_depth - pw)), self.m_wipe_tower_width - 2. * pw, current_depth - pw);

        writer.set_initial_position(
            if self.m_left_to_right { fill_box.ru } else { fill_box.lu }, // so there is never a diagonal travel
            self.m_wipe_tower_width,
            self.m_wipe_tower_depth,
            self.m_internal_rotation,
        );

        let toolchanges_on_layer = toolchanges_depth > WT_EPSILON;

        // inner perimeter of the sparse section, if there is space for it:
        if fill_box.ru.y - fill_box.rd.y > pw - WT_EPSILON {
            writer.rectangle(fill_box.ld, fill_box.rd.x - fill_box.ld.x, fill_box.ru.y - fill_box.rd.y, feedrate);
        }

        // we are in one of the corners, travel to ld along the perimeter:
        if writer.x() as f64 > fill_box.ld.x as f64 + EPSILON {
            writer.travel(fill_box.ld.x, writer.y(), 0.);
        }
        if writer.y() as f64 > fill_box.ld.y as f64 + EPSILON {
            writer.travel(writer.x(), fill_box.ld.y, 0.);
        }

        // Extrude infill to support the material to be printed above.
        self.extrude_empty_grid(&mut writer, &fill_box, first_layer, feedrate);

        let spacing = (-self.m_layer_height).mul_add((1. - std::f64::consts::FRAC_PI_4) as f32, pw);

        let wt_box = BoxCoordinates::from_pos(Vec2f::zero(), self.m_wipe_tower_width, layer_depth + pw);
        let mut poly = if self.m_wall_type == WipeTowerWallType::WtwCone.to_int() {
            // outer contour (always)
            let infill_cone = first_layer && self.m_wipe_tower_width > 2. * spacing && self.m_wipe_tower_depth > 2. * spacing;
            self.generate_support_cone_wall(&mut writer, &wt_box, wall_feedrate, infill_cone, spacing)?
        } else {
            self.generate_support_rib_wall(&mut writer, &wt_box, wall_feedrate, self.m_wall_type == WipeTowerWallType::WtwRib.to_int())
        };

        // brim (first layer only)
        if first_layer {
            poly = self.extrude_brim(&mut writer, poly, spacing);
        }

        // Now prepare future wipe.
        let points = poly.points();
        let i = poly.closest_point_index(&new_scale(writer.pos())) as usize;
        writer.add_wipe_point(writer.pos());
        writer.add_wipe_point(unscale_cast_f(&points[if i == 0 { points.len() - 1 } else { i - 1 }]));

        // Ask our writer about how much material was consumed.
        // Skip this in case the layer is sparse and config option to not print sparse layers is enabled.
        // A folded layer prints nothing, so it consumes nothing and adds no height of its own.
        if (!self.m_sparse_layers_skipped || toolchanges_on_layer || first_layer) && !combined_away {
            self.count_used_filament(&mut writer);
            self.m_current_height += layer_height;
        }

        Ok(self.construct_tcr(&writer, false, old_tool, true, false))
    }

    /// WipeTower2.cpp:2649-2688
    pub(super) fn generate_rib_polygon(&self, wt_box: &BoxCoordinates) -> Polygon {
        let tower = RibTower {
            width: self.m_wipe_tower_width,
            depth: self.m_wipe_tower_depth,
            height: self.m_wipe_tower_height,
            rib_width: self.m_rib_width,
            rib_length: self.m_rib_length,
        };
        tower.generate_rib_polygon(wt_box, self.m_z_pos, self.m_y_shift)
    }

    /// WipeTower2.cpp:2690-2737
    fn generate_support_rib_wall(&mut self, writer: &mut WipeTowerWriter2, wt_box: &BoxCoordinates, feedrate: f32, rib_wall: bool) -> Polygon {
        let par = &self.m_filpar[self.m_current_tool];
        let (retract_length, retract_speed) = (par.retract_length, par.retract_speed * 60.);
        let wt_box_polygon = generate_rectange_polygon(wt_box.ld, wt_box.ru);
        let mut wall_polygon = if rib_wall { self.generate_rib_polygon(wt_box) } else { wt_box_polygon.clone() };
        // A shifted rectangle is left as it is, because the fillet will cause it to be suspended.
        if self.m_used_fillet && (rib_wall || self.m_y_shift as f64 <= EPSILON) {
            if rib_wall {
                wall_polygon = WipeTower::rounding_polygon(&wall_polygon, 2., 30. / 180. * PI);
            }
            wall_polygon = union_([wall_polygon, wt_box_polygon].as_slice()).swap_remove(0);
        }

        let (result_wall, insert_skip_polygon) = if self.m_use_gap_wall {
            // Cut the wall open at each toolchange's entry (see compute_wall_skip_points()). There are none during the
            // save_on_last_wipe planning passes, which therefore measure the un-gapped wall — same approximation as the BBL
            // tower.
            let layer_skip_points = self.m_wall_skip_points.get(self.m_layer_info).map_or(&[][..], Vec::as_slice);
            let gap_length = (2.5 * self.m_perimeter_width as f64) as f32;
            contrust_gap_for_skip_points(&wall_polygon, layer_skip_points, self.m_wipe_tower_width, gap_length as f64)
        } else {
            (vec![to_polyline(&wall_polygon)], wall_polygon)
        };
        writer.generate_path(&result_wall, feedrate, retract_length, retract_speed);
        // Tower-local shift that puts the rib wall's protruding first-layer min corner at the configured tower position, like
        // WipeTower::generate_support_wall_new(). Measured on the un-gapped outline so a wall gap cannot shift the tower.
        if rib_wall && self.is_first_layer() {
            self.m_rib_offset = -unscaled_f(&insert_skip_polygon.bounding_box().min);
        }

        insert_skip_polygon
    }

    /// The infill of the part of the cone below the tower on its first layer, WipeTower2.cpp:2765-2798. The part above it gets
    /// the same, mirrored.
    fn cone_infill(&self, poly: &Polygon, wt_box: &BoxCoordinates, spacing: f32) -> Result<Vec<Polyline>, String> {
        let wt_rectangle = Polygon::from_points([wt_box.ld, wt_box.rd, wt_box.ru, wt_box.lu].map(new_scale).to_vec());
        let delta = scale_(-spacing as f64 / 2.) as f32;
        let wt_rectangle = offset(&wt_rectangle, delta).swap_remove(0);
        let wt_contour = offset_ex(&ExPolygon::new(poly.clone()), delta).swap_remove(0);
        let mut infill_areas = diff_ex(&wt_contour, &wt_rectangle);
        if infill_areas.len() != 2 {
            return Ok(Vec::new());
        }
        let first_is_bottom = infill_areas[0].contour.points()[0].y < infill_areas[1].contour.points()[0].y;
        let bottom_expoly = infill_areas.swap_remove(if first_is_bottom { 0 } else { 1 });
        let mut filler = Fill::new_from_type(InfillPattern::MonotonicLine);
        filler.base.angle = std::f32::consts::PI * 45. / 180.;
        filler.base.spacing = spacing as f64;
        filler.base.set_bounding_box(&bottom_expoly.bounding_box());
        let params = FillParams { density: 1., ..Default::default() };
        let mut polylines = filler.fill_surface(&Surface::new(SurfaceType::Bottom, bottom_expoly), &params).map_err(|e| format!("{e:?}"))?;
        if let (Some(first), Some(last)) = (polylines.first(), polylines.last()) {
            if first.points[0].x > last.points[last.points.len() - 1].x {
                polylines.reverse();
                for p in &mut polylines {
                    p.reverse();
                }
            }
        }
        Ok(polylines)
    }

    /// WipeTower2.cpp:2743-2802: the wall with the stabilization cone.
    fn generate_support_cone_wall(
        &mut self,
        writer: &mut WipeTowerWriter2,
        wt_box: &BoxCoordinates,
        feedrate: f32,
        infill_cone: bool,
        spacing: f32,
    ) -> Result<Polygon, String> {
        let support_scale = self.cone_base().1;

        // the former should actually work in both cases, but let's stay on the safe side (the 2.6.0 is close)
        let layer = self.layer_info();
        let r = self.cone_radius(if self.m_sparse_layers_skipped { self.m_current_height + layer.height } else { layer.z });
        let center = wt_box.lu + wt_box.rd;
        let center = Vec2f::new(center.x / 2., center.y / 2.);
        let w = (wt_box.lu.y - wt_box.ld.y) as f64;

        // First generate vector of annotated point which form the boundary.
        let mut pts = vec![(wt_box.ru, PointType::Corner)];
        let alpha_start = ((0.5 * w) / r).asin();
        if !alpha_start.is_nan() && r > 0.5 * w + 0.01 {
            let mut alpha = alpha_start;
            while alpha < PI - alpha_start + 0.001 {
                let (sin, cos) = sincos(alpha);
                let pt = Vec2f::new((center.x as f64 + r * cos / support_scale) as f32, r.mul_add(sin, center.y as f64) as f32);
                pts.push((pt, if alpha == alpha_start { PointType::ArcStart } else { PointType::Arc }));
                alpha += (-2_f64).mul_add(alpha_start, PI) / 40.;
            }
            if let Some(last) = pts.last_mut() {
                last.1 = PointType::ArcEnd;
            }
        }
        pts.push((wt_box.lu, PointType::Corner));
        pts.push((wt_box.ld, PointType::Corner));
        for i in (1..=pts.len() - 3).rev() {
            // The size of the C++ vector grows as the points are added, so only the first of them can be the start.
            let tag = if i + 3 == pts.len() {
                PointType::ArcStart
            } else if i == 1 {
                PointType::ArcEnd
            } else {
                PointType::Arc
            };
            pts.push((Vec2f::new(pts[i].0.x, 2. * center.y - pts[i].0.y), tag));
        }
        pts.push((wt_box.rd, PointType::Corner));

        // Create a Polygon from the points.
        let poly = Polygon::from_points(pts.iter().map(|(pt, _)| new_scale(*pt)).collect());

        // Prepare polygons to be filled by infill.
        let polylines = if infill_cone && self.m_wipe_tower_width > 2. * spacing && self.m_wipe_tower_depth > 2. * spacing {
            self.cone_infill(&poly, wt_box, spacing)?
        } else {
            Vec::new()
        };

        // Find the closest corner and travel to it.
        let mut start_i = 0;
        let mut min_dist = f64::MAX;
        for (i, (pt, tag)) in pts.iter().enumerate() {
            if *tag == PointType::Corner {
                let d = *pt - writer.pos();
                let dist = (d.x * d.x + d.y * d.y) as f64;
                if dist < min_dist {
                    min_dist = dist;
                    start_i = i;
                }
            }
        }
        writer.travel_to(pts[start_i].0, 0.);

        // Now actually extrude the boundary (and possibly infill):
        for i in (start_i + 1..pts.len()).chain(0..start_i) {
            let (pt, tag) = pts[i];
            writer.extrude_to(pt, feedrate);
            if tag == PointType::ArcEnd && !polylines.is_empty() {
                // Extrude the infill and travel back to where we were.
                let infill_y = unscale_(polylines[0].points[0].y as f64);
                let mirror = (pt.y - center.y) as f64 * (infill_y - center.y as f64) < 0.;
                let side = if mirror { 1_f32 } else { -1. };
                let place = |p: &Point| center - (unscale_cast_f(p) - center) * side;
                for line in &polylines {
                    writer.travel_to(place(&line.points[0]), 0.);
                    for p in &line.points {
                        writer.extrude_to(place(p), 0.);
                    }
                }
                writer.travel_to(pt, 0.);
            }
        }
        writer.extrude_to(pts[start_i].0, feedrate);
        Ok(poly)
    }
}
