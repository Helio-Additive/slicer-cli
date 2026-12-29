//! OrcaSlicer's `GCode/TimelapsePosPicker.cpp`: a safe place for the toolhead while a time-lapse photo is taken, away from
//! the printed objects, the view of the camera and the rod. Every line number is of
//! `references/OrcaSlicer/src/libslic3r/GCode/TimelapsePosPicker.cpp`.
//!
//! The search for the nearest place in the safe areas is Bambu Studio's (`libslic3r::gcode::timelapse_pos_picker`), but for the
//! polygon library under it. An object is its place in `Print::objects()` where the C++ holds a pointer.

use crate::clipper_utils::{diff, diff_ex, intersection_ex, intersection_pl, offset, opening_ex, union_, union_ex};
use crate::print::{object_config, Print, PrintInstance};
use crate::print_config::bed_exclude::get_bed_excluded_area;
use libslic3r::bounding_box::BoundingBoxf3;
use libslic3r::clipper_utils::cpp::UnionEx;
use libslic3r::config::ConfigOptionPointsGroups;
use libslic3r::gcode::timelapse_pos_picker::{pick_pos_internal_with, DEFAULT_CAMERA_POS, DEFAULT_TIMELAPSE_POS, FILTER_THRESHOLD};
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Point, Polygon, Polygons, Vec2d};
use libslic3r::libslic3r::{scaling_factor, PointRound};
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::HashMap;

/// PrintConfig.hpp `PrintSequence::ByObject`
const BY_OBJECT: i32 = 1;

fn scale_(value: f64) -> f64 {
    value / scaling_factor()
}

fn unscale_(value: f64) -> f64 {
    value * scaling_factor()
}

/// Point.hpp `Point(double x, double y)`
fn point(x: f64, y: f64) -> Point {
    Point::new(x.point_round() as i64, y.point_round() as i64)
}

/// `Point(coord_t(scale_(x)), coord_t(scale_(y)))` of every point
fn scaled_polygon(points: &[Vec2d]) -> Polygon {
    Polygon::from_points(points.iter().map(|p| Point::new(scale_(p.x) as i64, scale_(p.y) as i64)).collect())
}

/// The rectangle of a bounding box in millimeters, from its lower left corner against the clock.
fn rectangle(bbox: &BoundingBoxf3) -> Polygon {
    Polygon::from_points(vec![
        point(scale_(bbox.min.x), scale_(bbox.min.y)),
        point(scale_(bbox.max.x), scale_(bbox.min.y)),
        point(scale_(bbox.max.x), scale_(bbox.max.y)),
        point(scale_(bbox.min.x), scale_(bbox.max.y)),
    ])
}

/// 146-150, 646-650, the lambda `range_intersect`
fn range_intersect(left1: i32, right1: i32, left2: i32, right2: i32) -> bool {
    (left1 <= left2 && left2 <= right1) || (left2 <= left1 && left1 <= right2)
}

/// `union_ex(const ExPolygons &subject, const Polygons &subject2)`
fn union_ex_2(subject: &[ExPolygon], subject2: &[Polygon]) -> ExPolygons {
    UnionEx::<&[Polygon]>::union_ex(subject, subject2)
}

/// TimelapsePosPicker.hpp:24-34 `struct PosPickCtx`
pub struct PosPickCtx {
    pub curr_pos: Point,
    /// `curr_layer->print_z` and the object of `curr_layer`
    pub print_z: f64,
    pub layer_object: usize,
    /// the extruder id to take picture
    pub picture_extruder_id: usize,
    pub curr_extruder_id: usize,
    /// printed objects, only have value in by object mode
    pub printed_objects: Option<Vec<usize>>,
    /// Farthest-point timelapse: plate-relative scaled point; when set, `pick_pos_internal` biases the picked snapshot position
    /// toward this point.
    pub farthest_point: Option<Point>,
}

/// TimelapsePosPicker.hpp:36-92 `class TimelapsePosPicker`: data are stored without plate offset.
pub struct TimelapsePosPicker<'a> {
    print: &'a Print<'a>,
    /// scaled data
    m_extruder_printable_area: Vec<ExPolygons>,
    /// scaled data
    m_bed_polygon: Polygon,
    /// unscaled data
    m_plate_offset: Point,
    m_plate_height: i32,
    m_plate_width: i32,
    /// `m_print_seq == PrintSequence::ByObject`
    m_by_object: bool,
    m_based_on_all_layer: bool,
    m_nozzle_height_to_rod: i32,
    m_nozzle_clearance_radius: i32,
    m_liftable_extruder_id: Option<usize>,
    m_extruder_height_gap: Option<i32>,
    /// By [`PrintInstance::unique_id`].
    bbox_cache: HashMap<usize, BoundingBoxf3>,
    m_all_layer_pos: Option<Point>,
}

impl<'a> TimelapsePosPicker<'a> {
    /// 29-45 `void TimelapsePosPicker::init(const Print* print_, const Point& plate_offset)`
    pub fn new(print: &'a Print<'a>, plate_offset: Point) -> Self {
        let config = print.config();
        let extruder_printable_height = config.floats("extruder_printable_height");
        let two_heights = config.floats("nozzle_diameter").len() > 1 && extruder_printable_height.len() > 1;
        let mut this = TimelapsePosPicker {
            print,
            m_extruder_printable_area: Vec::new(),
            m_bed_polygon: Polygon::new(),
            m_plate_offset: plate_offset,
            m_plate_height: 0,
            m_plate_width: 0,
            m_by_object: config.int("print_sequence") == BY_OBJECT,
            m_based_on_all_layer: config.int("timelapse_type") == crate::print::TL_SMOOTH,
            m_nozzle_height_to_rod: config.float("extruder_clearance_height_to_rod") as i32,
            m_nozzle_clearance_radius: config.float("extruder_clearance_radius") as i32,
            m_liftable_extruder_id: two_heights.then(|| usize::from(!(extruder_printable_height[0] < extruder_printable_height[1]))),
            m_extruder_height_gap: two_heights.then(|| (extruder_printable_height[0] - extruder_printable_height[1]).abs() as i32),
            bbox_cache: HashMap::new(),
            m_all_layer_pos: None,
        };
        this.construct_printable_area_by_printer();
        this
    }

    /// 69-79 `get_object_list`
    fn get_object_list(&self, printed_objects: Option<&[usize]>) -> Vec<usize> {
        printed_objects.map_or_else(|| (0..self.print.objects().len()).collect(), <[usize]>::to_vec)
    }

    /// 87-133 `void TimelapsePosPicker::construct_printable_area_by_printer()`: initializes the bed polygon, excludes specific
    /// areas, accounts for wipe towers, and calculates the printable area for each extruder.
    fn construct_printable_area_by_printer(&mut self) {
        let config = self.print.config();
        self.m_bed_polygon = scaled_polygon(config.points("printable_area"));

        let bed_bbox = BoundingBox::from_points(&self.m_bed_polygon.points);
        self.m_plate_height = unscale_(bed_bbox.max.y as f64) as i32;
        self.m_plate_width = unscale_(bed_bbox.max.x as f64) as i32;

        // Timelapse positions are selected in the bed plane. Use the resolved bed-level footprints instead of the legacy flat
        // point array, which cannot represent multiple or per-nozzle exclusion polygons.
        let bed_exclude_areas = get_bed_excluded_area(config);

        // Print.cpp:3696: a print without a tower has the `FakeWipeTower` of its constructor, at 0.
        let base_wp_pt = if self.print.has_wipe_tower() {
            let pos = self.print.fake_wipe_tower_pos();
            point(scale_((pos.x as i64) as f64), scale_((pos.y as i64) as f64))
        } else {
            Point::new(0, 0)
        };
        let wt_box = self.print.wipe_tower_data().bbx;
        let mut wipe_tower_area = Polygon::from_points(
            [(wt_box.min.x, wt_box.min.y), (wt_box.max.x, wt_box.min.y), (wt_box.max.x, wt_box.max.y), (wt_box.min.x, wt_box.max.y)]
                .iter()
                .map(|&(x, y)| point(scale_(x), scale_(y)) + base_wp_pt)
                .collect(),
        );
        wipe_tower_area = self.expand_object_projection(&wipe_tower_area, self.m_by_object, true);

        let bed = diff(std::slice::from_ref(&self.m_bed_polygon), &bed_exclude_areas[..]);
        let printable_area = diff_ex(&bed[..], std::slice::from_ref(&wipe_tower_area));
        let extruder_printable_areas = config.opt::<ConfigOptionPointsGroups>("extruder_printable_area").map_or(&[][..], |option| &option.values);
        self.m_extruder_printable_area = (0..config.floats("nozzle_diameter").len())
            .map(|idx| match extruder_printable_areas.get(idx) {
                Some(area) => intersection_ex(&printable_area[..], std::slice::from_ref(&scaled_polygon(area))),
                None => printable_area.clone(),
            })
            .collect();
    }

    /// 144-179 `ExPolygons TimelapsePosPicker::collect_object_slices_data(...)`: the objects within a height range of a layer.
    /// `by_object` decides the expand length of polygon.
    fn collect_object_slices_data(&mut self, ctx: &PosPickCtx, height_range: f32, object_list: &[usize], by_object: bool) -> ExPolygons {
        let z_target = ctx.print_z as f32;
        let other_end = (ctx.print_z + height_range as f64) as f32;
        let (z_low, z_high) = if height_range < 0.0 { (other_end, z_target) } else { (z_target, other_end) };
        if z_low <= 0.0 {
            return vec![ExPolygon::new(self.m_bed_polygon.clone())];
        }

        let print = self.print;
        let mut ret = ExPolygons::new();
        for &obj in object_list {
            for instance in print.instances_of(obj) {
                let instance_bbox = self.get_real_instance_bbox(instance);
                let higher_than_curr_layer = ctx.layer_object != obj && instance_bbox.max.z > z_target as f64;
                if range_intersect(instance_bbox.min.z as i32, instance_bbox.max.z as i32, z_low as i32, z_high as i32) {
                    ret.push(ExPolygon::new(self.expand_object_projection(&rectangle(&instance_bbox), by_object, higher_than_curr_layer)));
                }
            }
        }
        union_ex(&ret[..])
    }

    /// 182-189
    fn collect_limit_areas_for_camera(&mut self, object_list: &[usize]) -> Polygons {
        let areas: Polygons = object_list.iter().map(|&obj| self.get_limit_area_for_camera(obj)).collect();
        union_(&areas[..])
    }

    /// 192-269 `Polygons TimelapsePosPicker::collect_limit_areas_for_rod(...)`, scaled data
    fn collect_limit_areas_for_rod(&mut self, object_list: &[usize], ctx: &PosPickCtx) -> Polygons {
        let print = self.print;
        let rod_limit_height = self.m_nozzle_height_to_rod as f64 + ctx.print_z;
        let current = ctx.printed_objects.as_ref().and_then(|objects| objects.last().copied());
        let mut collision_obj_bboxs: Vec<BoundingBoxf3> = Vec::new();
        for &obj in object_list {
            if Some(obj) == current {
                continue;
            }
            let bbox = self.get_real_instance_bbox(&print.instances_of(obj)[0]);
            if bbox.max.z >= rod_limit_height {
                collision_obj_bboxs.push(self.expand_object_bbox(&bbox, self.m_by_object));
            }
        }
        if collision_obj_bboxs.is_empty() {
            return Polygons::new();
        }

        libslic3r::clipper::libcxx_sort(&mut collision_obj_bboxs, |lbbox, rbbox| {
            if lbbox.min.y == rbbox.min.y {
                return lbbox.max.y < rbbox.max.y;
            }
            lbbox.min.y < rbbox.min.y
        });

        let mut object_y_ranges = vec![(0, 0)];
        for bbox in &collision_obj_bboxs {
            let last = object_y_ranges.last_mut().expect("the list starts with a range");
            if last.1 as f64 >= bbox.min.y {
                last.1 = bbox.max.y as i32;
            } else {
                object_y_ranges.push((bbox.min.y as i32, bbox.max.y as i32));
            }
        }
        if object_y_ranges[object_y_ranges.len() - 1].1 < self.m_plate_height {
            object_y_ranges.push((self.m_plate_height, self.m_plate_height));
        }

        let unscaled_curr_pos = point(
            (ctx.curr_pos.x as f64).mul_add(scaling_factor(), -(self.m_plate_offset.x as f64)),
            (ctx.curr_pos.y as f64).mul_add(scaling_factor(), -(self.m_plate_offset.y as f64)),
        );
        let free = object_y_ranges.windows(2).find(|pair| unscaled_curr_pos.y >= pair[0].1 as i64 && unscaled_curr_pos.y <= pair[1].0 as i64);
        let Some((lower_y_pos, upper_y_pos)) = free.map(|pair| (pair[0].1, pair[1].0)).filter(|&range| range != (-1, -1)) else {
            return vec![self.m_bed_polygon.clone()];
        };

        let band = |from: i32, to: i32| {
            Polygon::from_points(vec![
                point(0.0, scale_(from as f64)),
                point(scale_(self.m_plate_width as f64), scale_(from as f64)),
                point(scale_(self.m_plate_width as f64), scale_(to as f64)),
                point(0.0, scale_(to as f64)),
            ])
        };
        vec![band(0, lower_y_pos), band(upper_y_pos, self.m_plate_height)]
    }

    /// 274-292: expand the object expolygon by safe distance, scaled data
    fn expand_object_projection(&self, poly: &Polygon, by_object: bool, higher_than_curr: bool) -> Polygon {
        let clearance = self.print.config().float("extruder_clearance_radius");
        let radius = scale_(if by_object && higher_than_curr { clearance } else { clearance / 2.0 }) as f32;
        // the input poly is bounding box, so we get the first offseted polygon is ok
        offset(poly, radius).into_iter().next().unwrap_or_default()
    }

    /// 295-310, unscaled data
    fn expand_object_bbox(&self, bbox: &BoundingBoxf3, by_object: bool) -> BoundingBoxf3 {
        let clearance = self.print.config().float("extruder_clearance_radius");
        let radius = (if by_object { clearance } else { clearance / 2.0 }) as f32 as f64;
        let mut ret = *bbox;
        ret.min.x -= radius;
        ret.min.y -= radius;
        ret.max.x += radius;
        ret.max.y += radius;
        ret
    }

    /// 313-333 `double TimelapsePosPicker::get_raft_height(const PrintObject* obj)`
    fn get_raft_height(&self, obj: usize) -> f64 {
        let object = &self.print.objects()[obj];
        let raft_layers = object_config(object).int("raft_layers");
        if raft_layers <= 0 {
            return 0.0;
        }
        let slice_params = object.slicing_parameters();
        let base_raft_layers = slice_params.base_raft_layers as i32;
        let interface_raft_layers = slice_params.interface_raft_layers as i32;

        let mut ret = self.print.config().float("initial_layer_print_height");
        if base_raft_layers - 1 > 0 {
            ret = ((base_raft_layers - 1) as f64).mul_add(slice_params.base_raft_layer_height, ret);
        }
        if interface_raft_layers - 1 > 0 {
            ret = ((interface_raft_layers - 1) as f64).mul_add(slice_params.interface_raft_layer_height, ret);
        }
        if raft_layers > 1 {
            ret += slice_params.contact_raft_layer_height;
        }
        ret + slice_params.gap_raft_object
    }

    /// 336-354: get the real instance bounding box, remove the plate offset and add raft height, unscaled data
    fn get_real_instance_bbox(&mut self, instance: &PrintInstance<'a>) -> BoundingBoxf3 {
        if let Some(found) = self.bbox_cache.get(&instance.unique_id) {
            return *found;
        }
        let mut bbox = instance.get_bounding_box();
        bbox.max.z += self.get_raft_height(instance.object_idx);
        // remove plate offset
        bbox.min.x -= self.m_plate_offset.x as f64;
        bbox.max.x -= self.m_plate_offset.x as f64;
        bbox.min.y -= self.m_plate_offset.y as f64;
        bbox.max.y -= self.m_plate_offset.y as f64;
        self.bbox_cache.insert(instance.unique_id, bbox);
        bbox
    }

    /// 356-372 `Polygon TimelapsePosPicker::get_limit_area_for_camera(const PrintObject* obj)`
    fn get_limit_area_for_camera(&mut self, obj: usize) -> Polygon {
        let print = self.print;
        let bbox = self.get_real_instance_bbox(&print.instances_of(obj)[0]);
        let radius = (self.m_nozzle_clearance_radius / 2) as f32;
        let offset_bbox = bbox.inflated(2.0f64.sqrt() * radius as f64);
        // Constrain the coordinates to the first quadrant.
        let corner = |x: f64, y: f64| point(scale_(x).max(0.0), scale_(y).max(0.0));
        Polygon::from_points(vec![
            DEFAULT_CAMERA_POS,
            corner(offset_bbox.max.x, offset_bbox.min.y),
            corner(offset_bbox.max.x, offset_bbox.max.y),
            corner(offset_bbox.min.x, offset_bbox.max.y),
        ])
    }

    /// 469-478 `Point TimelapsePosPicker::pick_pos(const PosPickCtx& ctx)`
    pub fn pick_pos(&mut self, ctx: &PosPickCtx) -> Point {
        let res = if self.m_based_on_all_layer { self.pick_pos_for_all_layer(ctx) } else { self.pick_pos_for_curr_layer(ctx) };
        point(unscale_(res.x as f64), unscale_(res.y as f64))
    }

    /// 481-492: get center point of curr object, scaled data
    fn get_object_center(&mut self, obj: usize) -> Point {
        let print = self.print;
        // in bambu studio, each object only has one instance
        let instance_bbox = self.get_real_instance_bbox(&print.instances_of(obj)[0]);
        let min_p = point(instance_bbox.min.x, instance_bbox.min.y);
        let max_p = point(instance_bbox.max.x, instance_bbox.max.y);
        point(scale_(((min_p.x + max_p.x) / 2) as f64), scale_(((min_p.y + max_p.y) / 2) as f64))
    }

    /// The height the other nozzle hangs lower than the one that takes the picture (515-519, 591-595).
    fn height_gap(&self, ctx: &PosPickCtx) -> f32 {
        if ctx.curr_extruder_id == ctx.picture_extruder_id || self.m_liftable_extruder_id.is_none_or(|id| id == ctx.picture_extruder_id) {
            return 0.0;
        }
        self.m_extruder_height_gap.map_or(0.0, |gap| gap as f32)
    }

    /// 513-553 `Point TimelapsePosPicker::pick_pos_for_curr_layer(const PosPickCtx& ctx)`, scaled data
    fn pick_pos_for_curr_layer(&mut self, ctx: &PosPickCtx) -> Point {
        let height_gap = -self.height_gap(ctx);
        let by_object = self.m_by_object;
        let object_list = self.get_object_list(ctx.printed_objects.as_deref());

        let layer_slices = self.collect_object_slices_data(ctx, height_gap, &object_list, by_object);
        let camera_limit_areas = self.collect_limit_areas_for_camera(&object_list);
        let rod_limit_areas = if by_object { self.collect_limit_areas_for_rod(&object_list, ctx) } else { Polygons::new() };
        let unplacable_area = union_ex_2(&union_ex_2(&layer_slices, &camera_limit_areas), &rod_limit_areas);

        let mut safe_area = diff_ex(&self.m_extruder_printable_area[ctx.picture_extruder_id][..], &unplacable_area[..]);
        safe_area = opening_ex(&safe_area[..], scale_(FILTER_THRESHOLD as f64) as f32);

        let current = ctx.printed_objects.as_ref().and_then(|objects| objects.last().copied()).filter(|_| by_object);
        let center_p = match current {
            Some(current) => self.get_object_center(current),
            None => self.get_objects_center(&object_list),
        };

        let mut path_collision_area = ExPolygons::new();
        if by_object {
            let object_without_curr = ctx.printed_objects.as_ref().map(|objects| &objects[..objects.len().saturating_sub(1)]);
            let object_list_without_curr = self.get_object_list(object_without_curr);
            let layer_slices_without_curr = self.collect_object_slices_data(ctx, height_gap, &object_list_without_curr, by_object);
            path_collision_area = union_ex_2(&layer_slices_without_curr, &rod_limit_areas);
        }

        pick_pos_internal_with(&center_p, &safe_area, by_object, &ctx.farthest_point, |path| intersection_pl(path, &path_collision_area[..]).is_empty())
    }

    /// 563-583: the average center of all instances of the provided objects, scaled data
    fn get_objects_center(&mut self, object_list: &[usize]) -> Point {
        if object_list.is_empty() {
            return Point::new(0, 0);
        }
        let print = self.print;
        let (mut sum_x, mut sum_y, mut total_instances) = (0.0, 0.0, 0usize);
        for &obj in object_list {
            for instance in print.instances_of(obj) {
                let bbox = self.get_real_instance_bbox(instance);
                let min_p = point(bbox.min.x, bbox.min.y);
                let max_p = point(bbox.max.x, bbox.max.y);
                sum_x += ((min_p.x + max_p.x) as f32 / 2.0f32) as f64;
                sum_y += ((min_p.y + max_p.y) as f32 / 2.0f32) as f64;
                total_instances += 1;
            }
        }
        Point::new(scale_(sum_x / total_instances as f64) as i64, scale_(sum_y / total_instances as f64) as i64)
    }

    /// 585-637 `Point TimelapsePosPicker::pick_pos_for_all_layer(const PosPickCtx& ctx)`
    fn pick_pos_for_all_layer(&mut self, ctx: &PosPickCtx) -> Point {
        if self.m_by_object {
            return DEFAULT_TIMELAPSE_POS;
        }
        if ctx.print_z < self.height_gap(ctx) as f64 {
            return DEFAULT_TIMELAPSE_POS;
        }
        if let Some(pos) = self.m_all_layer_pos {
            return pos;
        }

        let print = self.print;
        let object_list = self.get_object_list(None);
        let mut object_projections = Polygons::new();
        for &obj in &object_list {
            for instance in print.instances_of(obj) {
                let bbox = self.get_real_instance_bbox(instance);
                object_projections.push(self.expand_object_projection(&rectangle(&bbox), false, true));
            }
        }
        object_projections = union_(&object_projections[..]);
        let camera_limit_areas = self.collect_limit_areas_for_camera(&object_list);
        let unplacable_area = crate::clipper_utils::union_2(&object_projections, &camera_limit_areas);

        let extruder_printable_area = match &self.m_extruder_printable_area[..] {
            [] => ExPolygons::new(),
            [only] => only.clone(),
            [first, second, ..] => intersection_ex(&first[..], &second[..]),
        };

        let mut safe_area = diff_ex(&extruder_printable_area[..], &unplacable_area[..]);
        safe_area = opening_ex(&safe_area[..], scale_(FILTER_THRESHOLD as f64) as f32);

        let starting_pos = self.get_objects_center(&object_list);
        let pos = pick_pos_internal_with(&starting_pos, &safe_area, false, &None, |_| true);
        self.m_all_layer_pos = Some(pos);
        pos
    }

    /// 641-683 `bool TimelapsePosPicker::get_is_clear_to_x0(const PosPickCtx &ctx)`: whether the head can travel to X0 without
    /// crossing any other instance that is taller than the current print position.
    pub fn get_is_clear_to_x0(&mut self, ctx: &PosPickCtx) -> bool {
        let by_object = self.m_by_object;
        let object_list = self.get_object_list(ctx.printed_objects.as_deref());
        let z_target = ctx.print_z as f32;
        let z_low = (ctx.print_z - 0.5) as f32;
        let z_high = (ctx.print_z + 0.5) as f32;

        let print = self.print;
        let mut unclear_area = Polygons::new();
        for &obj in &object_list {
            for instance in print.instances_of(obj) {
                let instance_bbox = self.get_real_instance_bbox(instance);
                let is_curr_obj = Some(&obj) == object_list.last() || !by_object;
                let higher_than_curr_pos = instance_bbox.max.z > z_target as f64;
                if !is_curr_obj && range_intersect(instance_bbox.min.z as i32, instance_bbox.max.z as i32, z_low as i32, z_high as i32) {
                    unclear_area.push(self.expand_object_projection(&rectangle(&instance_bbox), by_object, higher_than_curr_pos));
                }
            }
        }

        let curr_pos_in_plate = point(
            ctx.curr_pos.x as f64 - scale_(self.m_plate_offset.x as f64),
            ctx.curr_pos.y as f64 - scale_(self.m_plate_offset.y as f64),
        );
        !unclear_area.iter().any(|contour| {
            let bbox = BoundingBox::from_points(&contour.points);
            curr_pos_in_plate.y >= bbox.min.y && curr_pos_in_plate.y <= bbox.max.y && bbox.min.x <= curr_pos_in_plate.x
        })
    }
}
