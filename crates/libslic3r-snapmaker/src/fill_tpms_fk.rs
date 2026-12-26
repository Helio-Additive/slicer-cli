//! Fill/FillTpmsFK.cpp: the infill of the Fischer-Koch S surface, which Bambu Studio does not have. The surface is cut by
//! marching squares over a grid.

use crate::clipper_utils::*;
use crate::fill_base::{remove_short, rotate_back, Fill, FillParams};
use crate::libslic3r::{scale_, unscale_};
use libslic3r::fill::fill_base::{multiline_fill, Fill as SharedFill};
use libslic3r::geometry::{ExPolygon, Point, Polyline, Polylines};
use libslic3r::libslic3r::EPSILON;
use libslic3r::texture_to_color::color_utils::LibcxxUnorderedMap;
use std::collections::{BTreeSet, HashMap};
use std::f64::consts::PI;

/// FillTpmsFK.hpp:25: correction applied to regular infill angle to maximize printing speed in default configuration (degrees)
const CORRECTION_ANGLE: f32 = -45.;

/// FillTpmsFK.cpp:21-125 `LineSegmentMerger::mergeSegments`
fn merge_segments(segments: &[(Point, Point)]) -> Polylines {
    let mut point_id_xy: Vec<Point> = Vec::new();
    let mut segment_ids: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut map_keyxy_pointid: HashMap<i64, usize> = HashMap::new();
    let mut point_id = |p: Point| {
        let combined_key = p.x << 32 | p.y as u32 as i64;
        *map_keyxy_pointid.entry(combined_key).or_insert_with(|| {
            point_id_xy.push(p);
            point_id_xy.len() - 1
        })
    };
    for &(first, second) in segments {
        let segmentid0 = point_id(first);
        let segmentid1 = point_id(second);
        if segmentid0 != segmentid1 {
            segment_ids.insert((segmentid0.min(segmentid1), segmentid0.max(segmentid1)));
        }
    }

    // Build the graph. (It is gone over in the order of the C++ library's table.)
    let mut graph: LibcxxUnorderedMap<Vec<usize>> = LibcxxUnorderedMap::new();
    for &(first, second) in &segment_ids {
        graph.entry(first).push(second);
        graph.entry(second).push(first);
    }
    let nodes = graph.keys();
    let mut visited = vec![false; point_id_xy.len()];
    let mut polylines: Vec<Vec<usize>> = Vec::new();

    let startnodes: Vec<usize> = nodes.iter().copied().filter(|&node| graph.entry(node).len() == 1).collect();

    // Find all connected components
    for point_first in startnodes.into_iter().chain(nodes) {
        if !visited[point_first] {
            polylines.push(dfs(point_first, &mut graph, &mut visited));
        }
    }

    polylines.into_iter().map(|pl| Polyline::from_points(pl.into_iter().map(|pid| point_id_xy[pid]).collect())).collect()
}

/// FillTpmsFK.cpp:128-151 `LineSegmentMerger::dfs`
fn dfs(start_node: usize, graph: &mut LibcxxUnorderedMap<Vec<usize>>, visited: &mut [bool]) -> Vec<usize> {
    let mut polyline = Vec::new();
    let mut stack = vec![start_node];
    while let Some(node) = stack.pop() {
        if std::mem::replace(&mut visited[node], true) {
            continue;
        }
        polyline.push(node);
        stack.extend(graph.entry(node).iter().copied().filter(|&neighbor| !visited[neighbor]));
    }
    polyline
}

/// FillTpmsFK.cpp:155-158 `struct MarchingSquares::Point`
#[derive(Clone, Copy)]
struct GridPoint {
    x: f64,
    y: f64,
}

/// FillTpmsFK.cpp:170-198
fn interpolate(posxy: &[Vec<GridPoint>], p1ij: [usize; 2], p2ij: [usize; 2], v1: f64, v2: f64, contour_value: f64) -> GridPoint {
    let p1 = posxy[p1ij[0]][p1ij[1]];
    let p2 = posxy[p2ij[0]][p2ij[1]];

    let denom = v2 - v1;
    let mu = if denom.abs() < 1e-12 {
        // avoid division by zero
        0.5
    } else {
        (contour_value - v1) / denom
    };
    GridPoint { x: mu.mul_add(p2.x - p1.x, p1.x), y: mu.mul_add(p2.y - p1.y, p1.y) }
}

/// FillTpmsFK.cpp:200-307
fn process_block(i: usize, j: usize, data: &[Vec<f64>], contour_value: f64, posxy: &[Vec<GridPoint>], contour_points: &mut Vec<GridPoint>) {
    // getGridValues
    let values = [data[i][j + 1], data[i + 1][j + 1], data[i + 1][j], data[i][j]];
    let mut index = 0;
    for (bit, value) in values.iter().enumerate() {
        // needContour
        if *value >= contour_value {
            index |= 1 << bit;
        }
    }
    // The four edges of the block.
    let edge_0_1 = || interpolate(posxy, [i, j + 1], [i + 1, j + 1], values[0], values[1], contour_value);
    let edge_3_0 = || interpolate(posxy, [i, j], [i, j + 1], values[3], values[0], contour_value);
    let edge_1_2 = || interpolate(posxy, [i + 1, j + 1], [i + 1, j], values[1], values[2], contour_value);
    let edge_2_3 = || interpolate(posxy, [i + 1, j], [i, j], values[2], values[3], contour_value);
    let edge_3_2 = || interpolate(posxy, [i, j], [i + 1, j], values[3], values[2], contour_value);
    match index {
        1 => contour_points.extend([edge_0_1(), edge_3_0()]),
        14 => contour_points.extend([edge_3_0(), edge_0_1()]),
        2 => contour_points.extend([edge_1_2(), edge_0_1()]),
        13 => contour_points.extend([edge_0_1(), edge_1_2()]),
        3 => contour_points.extend([edge_1_2(), edge_3_0()]),
        12 => contour_points.extend([edge_3_0(), edge_1_2()]),
        4 => contour_points.extend([edge_2_3(), edge_1_2()]),
        11 => contour_points.extend([edge_1_2(), edge_2_3()]),
        5 | 10 => contour_points.extend([edge_3_0(), edge_3_2(), edge_0_1(), edge_1_2()]),
        6 => contour_points.extend([edge_2_3(), edge_0_1()]),
        9 => contour_points.extend([edge_0_1(), edge_2_3()]),
        7 => contour_points.extend([edge_2_3(), edge_3_0()]),
        8 => contour_points.extend([edge_3_0(), edge_2_3()]),
        _ => {}
    }
}

/// FillTpmsFK.cpp:309-374. The blocks are independent of each other and their points are taken in the order of the blocks.
fn draw_contour(contour_value: f64, data: &[Vec<f64>], posxy: &[Vec<GridPoint>], repls: &mut Polylines) {
    if data.is_empty() || data[0].is_empty() {
        return;
    }
    let mut segments2: Vec<(Point, Point)> = Vec::new();
    for i in 0..data.len() - 1 {
        for j in 0..data[0].len() - 1 {
            let mut contour_points = Vec::new();
            process_block(i, j, data, contour_value, posxy, &mut contour_points);
            let scaled = |p: &GridPoint| Point::new(scale_(p.x) as i64, scale_(p.y) as i64);
            segments2.extend(contour_points.chunks_exact(2).map(|ends| (scaled(&ends[0]), scaled(&ends[1]))));
        }
    }
    repls.extend(merge_segments(&segments2));
}

/// FillTpmsFK.cpp:378-486 `FillTpmsFK::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let spacing = this.base.spacing;
    let infill_angle = (this.base.angle as f64 + ((CORRECTION_ANGLE * 2.) as f64 * PI) / 360.) as f32;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }

    let density_factor = 0.9f32.min(params.density);
    // Density adjusted to have a good %of weight.
    let vari_t = (4.18f32 as f64 * spacing * params.multiline as f64 / density_factor as f64) as f32;

    let bb = expolygon.contour.bounding_box();
    let center = bb.center();
    let cenpos = [unscale_(center.x as f64), unscale_(center.y as f64)];
    let size = bb.size();
    let xlen = unscale_(size.x as f64) as f32;
    let ylen = unscale_(size.y as f64) as f32;

    let delta = 0.4f32; // mesh step (adjust for quality/performance)
    let myperiod = (2. * PI / vari_t as f64) as f32;
    let c_z = (myperiod as f64 * this.base.z) as f32; // z height

    // scalar field Fischer-Koch
    // (The compiler makes one call of the sine and the cosine of the same angle, which `sin_cos` is here too.)
    let (sin_c_z, cos_c_z) = c_z.sin_cos();
    let cos_2c_z = (2. * c_z).cos();
    let scalar_field = |x: f32, y: f32| -> f32 {
        let a_x = myperiod * x;
        let b_y = myperiod * y;
        let (sin_a_x, cos_a_x) = a_x.sin_cos();
        let (sin_b_y, cos_b_y) = b_y.sin_cos();

        // Fischer - Koch S equation:
        // cos(2x)sin(y)cos(z) + cos(2y)sin(z)cos(x) + cos(2z)sin(x)cos(y) = 0
        (cos_2c_z * sin_a_x).mul_add(cos_b_y, ((2. * a_x).cos() * sin_b_y).mul_add(cos_c_z, (2. * b_y).cos() * sin_c_z * cos_a_x))
    };

    // Mesh generation
    let steps = |len: f32| std::iter::successors(Some(-len / 2. - 0.5), move |v| Some(v + delta)).take_while(move |v| *v < len / 2. + 0.5);
    let posxy: Vec<Vec<GridPoint>> =
        steps(ylen).map(|y| steps(xlen).map(|x| GridPoint { x: cenpos[0] + x as f64, y: cenpos[1] + y as f64 }).collect()).collect();

    let data: Vec<Vec<f64>> = posxy.iter().map(|row| row.iter().map(|p| scalar_field(p.x as f32, p.y as f32) as f64).collect()).collect();

    let mut polylines = Polylines::new();
    let contour_value = 0.; // offset from theoretical surface
    draw_contour(contour_value, &data, &posxy, &mut polylines);

    // Apply multiline offset if needed
    multiline_fill(&mut polylines, &params.shared(), spacing as f32);

    let mut polylines = intersection_pl(polylines.as_slice(), &expolygon);
    remove_short(this, &mut polylines);

    if !polylines.is_empty() {
        // connect lines
        let polylines_out_first_idx = polylines_out.len();

        //chain_infill not situable for this pattern due to internal "islands", this also affect performance a lot.
        SharedFill::connect_infill_expolygon(polylines, &expolygon, polylines_out, spacing, &params.shared());

        // new paths must be rotated back
        rotate_back(infill_angle, &mut polylines_out[polylines_out_first_idx..]);
    }
}
