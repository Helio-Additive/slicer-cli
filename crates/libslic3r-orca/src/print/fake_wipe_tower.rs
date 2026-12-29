//! Print.hpp:823-897 `FakeWipeTower::getFakeExtrusionPathsFromWipeTower2()`: the prime tower of type 2 as the check of the
//! toolpaths for conflicts sees it.

use super::wipe_tower::WipeTowerData;
use libslic3r::extrusion_entity::{ExtrusionPath, ExtrusionRole};
use libslic3r::geometry::{Point, Polyline};
use libslic3r::clipper::sin_cos;
use libslic3r::libslic3r::fused;
use libslic3r_snapmaker::gcode::wipe_tower::Vec2f;
use libslic3r_snapmaker::gcode::wipe_tower2::plan::get_wipe_tower_cone_base;
use libslic3r_snapmaker::libslic3r::scale_;
use std::f64::consts::PI;

/// The place, the first layer's height and the angles of the tower (`set_fake_extrusion_data()`, `set_pos()`); its sizes are
/// those of `data`.
pub struct FakeWipeTower {
    pub pos: Vec2f,
    pub layer_height: f32,
    pub rotation_angle: f32,
    pub cone_angle: f32,
}

/// `Point::new_scale(x, y)`
fn new_scale(x: f64, y: f64) -> Point {
    Point::new(scale_(x) as i64, scale_(y) as i64)
}

impl FakeWipeTower {
    /// The paths of each layer. Every layer is as high as the first one.
    pub fn fake_extrusion_paths_from_wipe_tower2(&self, data: &WipeTowerData) -> Vec<Vec<ExtrusionPath>> {
        let (width, depth, brim_width) = (data.width, data.depth, data.brim_width);
        let (h, lh) = (data.height, self.layer_height);
        let mut d = scale_(depth as f64) as i32 as i64;
        let w = scale_(width as f64) as i32 as i64;
        let bd = scale_(brim_width as f64) as i32 as i64;
        let mut min_corner = Point::new(-bd, -bd);
        let mut max_corner = Point::new(min_corner.x + w + bd, min_corner.y + d + bd);
        let (half_width, half_depth) = (width as f64 / 2., depth as f64 / 2.);
        let (cone_base_r, cone_scale_x) = get_wipe_tower_cone_base(width as f64, h as f64, depth as f64, self.cone_angle as f64);
        let circle = || {
            let mut alpha = 0f64;
            std::iter::from_fn(move || {
                let at = alpha;
                alpha += 2. * PI / 20.;
                (at < 2.01 * PI).then(|| sin_cos(at))
            })
        };

        let mut paths: Vec<Vec<ExtrusionPath>> = Vec::new();
        let mut hh = 0f32;
        while hh < h {
            if hh != 0. {
                // The wipe tower may be getting smaller. Find the depth for this layer.
                let pairs = &data.z_and_depth_pairs;
                let i = (0..pairs.len() - 1).find(|&i| hh >= pairs[i].0 && hh < pairs[i + 1].0).unwrap_or(pairs.len() - 1);
                d = scale_(pairs[i].1 as f64) as i32 as i64;
                min_corner = Point::new(0, ((-d / 2) as f64 + scale_((pairs[0].1 / 2.) as f64)).round() as i64);
                max_corner = Point::new(min_corner.x + w, min_corner.y + d);
            }

            let path = |points: Vec<Point>| {
                let mut path = ExtrusionPath::new(ExtrusionRole::WipeTower);
                path.mm3_per_mm = 0.;
                path.width = 0.;
                path.height = lh as f64;
                path.polyline = Polyline::from_points(points);
                path
            };
            let mut layer = vec![path(vec![
                min_corner,
                Point::new(max_corner.x, min_corner.y),
                max_corner,
                Point::new(min_corner.x, max_corner.y),
                min_corner,
            ])];

            // We added the border, now add several parallel lines so we can detect an object that is fully inside the tower.
            // For now, simply use fixed spacing of 3mm.
            let spacing = scale_(3.);
            let mut y = (min_corner.y as f64 + spacing) as i64;
            while y < max_corner.y {
                layer.push(path(vec![Point::new(min_corner.x, y), Point::new(max_corner.x, y)]));
                y = (y as f64 + spacing) as i64;
            }

            // And of course the stabilization cone and its base...
            if cone_base_r > 0. {
                let r = cone_base_r * (1. - hh / h) as f64;
                layer.push(path(circle().map(|(sin, cos)| new_scale(half_width + r * cos / cone_scale_x, fused(r, sin, half_depth))).collect()));
                if hh == 0. {
                    // Cone brim.
                    let mut bw = brim_width;
                    while bw > 0. {
                        // see load_wipe_tower_preview, where the same is a bit clearer
                        let point = |(sin, cos): (f64, f64)| {
                            new_scale(
                                fused(cone_base_r * cos / cone_scale_x, 1. + cone_scale_x * bw as f64 / cone_base_r, half_width),
                                fused(cone_base_r * sin, 1. + bw as f64 / cone_base_r, half_depth),
                            )
                        };
                        layer.push(path(circle().map(point).collect()));
                        bw -= 3.;
                    }
                }
            }
            paths.push(layer);

            // Only the first layer has brim.
            if hh == 0. {
                min_corner = Point::new(min_corner.x + bd, min_corner.y + bd);
                max_corner = Point::new(max_corner.x - bd, max_corner.y - bd);
            }
            hh += lh;
        }

        // Rotate and translate the tower into the final position.
        let angle = self.rotation_angle * std::f32::consts::PI / 180.;
        let (sin, cos) = sin_cos(angle as f64);
        let shift = (scale_(self.pos.x as f64) as i64, scale_(self.pos.y as f64) as i64);
        for point in paths.iter_mut().flatten().flat_map(|path| path.polyline.points.iter_mut()) {
            let (x, y) = (point.x as f64, point.y as f64);
            *point = Point::new(fused(cos, x, -(sin * y)).round() as i64 + shift.0, fused(cos, y, sin * x).round() as i64 + shift.1);
        }
        paths
    }
}
