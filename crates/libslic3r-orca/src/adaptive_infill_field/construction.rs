//! AdaptiveInfillField.cpp:53-146 and 215-489: how deep every node of a grid over the object lies in its body, the deepest
//! nodes as the centers of lobes, and how far each lobe reaches in every direction.

use super::{norm, squared_norm, step_along, sub, AdaptiveInfillField, Body, Lobe, Slice, Vec3d, AZIMUTH, POLAR, SAMPLES};
use crate::infill_pattern::AdaptiveInfillMode;
use libslic3r::clipper::sin_cos;
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon};
use libslic3r::print_object::PrintObject;
use libslic3r::Result;
use libslic3r_snapmaker::libslic3r::unscale_;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// At most 4 MB of body indices; finer cells would not change the grading.
const MAX_NODES: f64 = (1 << 20) as f64;
const MIN_CELL_SIZE: f64 = 0.5;
/// Two deepest points are in separate lobes when the depth between them drops below this ratio of the shallower one.
const NECK_RATIO: f64 = 0.8;
/// Lobes shallower than this ratio of the deepest one of their body are graded as part of it.
const MIN_LOBE_RATIO: f64 = 0.3;
/// A lobe reaches twice as far as the side towards its neighbour, so that the side is half way to the surface.
const LOBE_REACH: f64 = 2.;

/// AdaptiveInfillField.cpp:53-84. Squared distance transform of a line (Felzenszwalb & Huttenlocher); infinite samples are no
/// sites.
fn distance_transform_line(f: &[f32], d: &mut [f32], v: &mut Vec<usize>, s: &mut Vec<f64>) {
    v.clear();
    s.clear();
    for q in 0..f.len() {
        if f[q] == f32::INFINITY {
            continue;
        }
        let of = |q: usize| f[q] as f64 + (q * q) as f64;
        let mut x = f64::NEG_INFINITY;
        while let (Some(&site), Some(&start)) = (v.last(), s.last()) {
            x = (of(q) - f[site] as f64 - (site * site) as f64) / (2. * (q - site) as f64);
            if x > start {
                break;
            }
            v.pop();
            s.pop();
        }
        if v.is_empty() {
            x = f64::NEG_INFINITY;
        }
        v.push(q);
        s.push(x);
    }
    if v.is_empty() {
        d.fill(f32::INFINITY);
        return;
    }
    let mut j = 0;
    for (q, d) in d.iter_mut().enumerate() {
        while j + 1 < s.len() && s[j + 1] < q as f64 {
            j += 1;
        }
        let distance = q as f64 - v[j] as f64;
        *d = (distance * distance + f[v[j]] as f64) as f32;
    }
}

fn distance_transform_axis(grid: &mut [f32], size: [usize; 3], axis: usize) {
    let n = size[axis];
    let (a1, a2) = ((axis + 1) % 3, (axis + 2) % 3);
    let strides = [1, size[0], size[0] * size[1]];
    let (mut f, mut d) = (vec![0f32; n], vec![0f32; n]);
    let (mut v, mut s) = (Vec::with_capacity(n), Vec::with_capacity(n));
    for second in 0..size[a2] {
        for first in 0..size[a1] {
            let start = first * strides[a1] + second * strides[a2];
            for i in 0..n {
                f[i] = grid[start + i * strides[axis]];
            }
            distance_transform_line(&f, &mut d, &mut v, &mut s);
            for i in 0..n {
                grid[start + i * strides[axis]] = d[i];
            }
        }
    }
}

/// AdaptiveInfillField.cpp:111-146. Marks the nodes inside the expolygons with infinity, by even-odd scanlines.
fn rasterize(expolygons: &[ExPolygon], origin: [f64; 2], cell: f64, nx: usize, ny: usize, nodes: &mut [f32]) {
    let mut crossings: Vec<Vec<f64>> = vec![Vec::new(); ny];
    let node_from = |coordinate: f64, origin: f64| ((coordinate - origin) / cell).ceil() as i64;
    let mut add_crossings = |polygon: &Polygon| {
        let pts = &polygon.points;
        let at = |p: &Point| [unscale_(p.x as f64), unscale_(p.y as f64)];
        for i in 0..pts.len() {
            let a = at(&pts[i]);
            let b = at(&pts[if i + 1 == pts.len() { 0 } else { i + 1 }]);
            if a[1] == b[1] {
                continue;
            }
            let (lo, hi) = if b[1] < a[1] { (b[1], a[1]) } else { (a[1], b[1]) };
            let j0 = node_from(lo, origin[1]).max(0);
            let j1 = node_from(hi, origin[1]).min(ny as i64);
            for j in j0..j1 {
                let y = (j as f64).mul_add(cell, origin[1]);
                crossings[j as usize].push(a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]));
            }
        }
    };
    for expolygon in expolygons {
        add_crossings(&expolygon.contour);
        expolygon.holes.iter().for_each(&mut add_crossings);
    }
    for (xs, row) in crossings.iter_mut().zip(nodes.chunks_mut(nx)) {
        xs.sort_by(f64::total_cmp);
        for pair in xs.chunks_exact(2) {
            let i0 = node_from(pair[0], origin[0]).max(0);
            let i1 = node_from(pair[1], origin[0]).min(nx as i64);
            if i0 < i1 {
                row[i0 as usize..i1 as usize].fill(f32::INFINITY);
            }
        }
    }
}

/// Two passes of a box filter over the neighbouring directions, for each of the values of a direction.
fn smooth(values: &mut Vec<f64>, rows: usize, count: usize) {
    for _pass in 0..2 {
        let mut smoothed = vec![0f64; values.len()];
        for i in 0..rows {
            for j in 0..AZIMUTH {
                for k in 0..count {
                    let mut sum = 0.;
                    for row in [i.saturating_sub(1), i, (i + 1).min(rows - 1)] {
                        for dj in [AZIMUTH - 1, 0, 1] {
                            sum += values[(row * AZIMUTH + (j + dj) % AZIMUTH) * count + k];
                        }
                    }
                    smoothed[(i * AZIMUTH + j) * count + k] = sum / 9.;
                }
            }
        }
        *values = smoothed;
    }
}

fn node_depth(squared_distance: f32) -> f64 {
    (squared_distance as f64).sqrt() - 0.5
}

/// The grid while the bodies are looked for: the squared distances to the surface in cells, and the steps between nodes.
struct Grid {
    depth: Vec<f32>,
    /// the steps to the nodes beside a node, each with its axis, for the 2D modes those within a section
    steps: Vec<(usize, isize)>,
    /// the steps to the nodes around a node, for the 2D modes those within a section
    neighbours: Vec<isize>,
}

impl AdaptiveInfillField {
    /// AdaptiveInfillField.cpp:215-489
    pub fn new(slices: &[Slice], bbox: &BoundingBox, mode: AdaptiveInfillMode, throw_if_canceled: &(dyn Fn() -> Result<()> + Sync)) -> Result<Self> {
        let axis = match mode {
            AdaptiveInfillMode::NormalX => Some(0),
            AdaptiveInfillMode::NormalY => Some(1),
            AdaptiveInfillMode::NormalZ => Some(2),
            _ => None,
        };
        let min = [unscale_(bbox.min.x as f64), unscale_(bbox.min.y as f64), slices[0].bottom_z];
        let extent = sub([unscale_(bbox.max.x as f64), unscale_(bbox.max.y as f64), slices[slices.len() - 1].top_z], min);

        // Padded by a node on each side, so that the border of the grid is outside.
        let mut cell = MIN_CELL_SIZE.max((extent[0] * extent[1] * extent[2] / MAX_NODES).cbrt());
        let nodes = |cell: f64| extent.map(|length| (length / cell).ceil() as usize + 3);
        while nodes(cell).iter().fold(1., |product, &count| product * count as f64) > MAX_NODES {
            cell *= 1.1;
        }
        let mut this = Self {
            mode,
            axis,
            origin: min.map(|coordinate| coordinate - cell),
            cell,
            size: nodes(cell),
            body: Vec::new(),
            bodies: Vec::new(),
            lobes: Vec::new(),
            section: Vec::new(),
            depth: Vec::new(),
        };
        let grid = this.distances_to_surface(slices, throw_if_canceled)?;
        this.find_bodies(&grid)?;
        throw_if_canceled()?;

        if matches!(mode, AdaptiveInfillMode::SteppedShells | AdaptiveInfillMode::SmoothBlend | AdaptiveInfillMode::DistanceWarp) {
            this.depth = grid
                .depth
                .iter()
                .zip(&this.body)
                .map(|(&depth, &body)| if body >= 0 { (node_depth(depth).max(0.) * cell / this.bodies[body as usize].depth).min(1.) as f32 } else { 0. })
                .collect();
        }
        this.measure_lobes(&grid, throw_if_canceled)?;
        this.find_sections();
        this.spread_bodies(&grid);
        Ok(this)
    }

    fn has_lobes(&self) -> bool {
        self.mode != AdaptiveInfillMode::SteppedShells && self.mode != AdaptiveInfillMode::SmoothBlend
    }

    /// AdaptiveInfillField.cpp:235-283
    fn distances_to_surface(&self, slices: &[Slice], throw_if_canceled: &(dyn Fn() -> Result<()> + Sync)) -> Result<Grid> {
        let [nx, ny, nz] = self.size;
        let sections = PrintObject::parallel_for(nz, |k| {
            throw_if_canceled()?;
            let mut nodes = vec![0f32; nx * ny];
            let z = (k as f64).mul_add(self.cell, self.origin[2]);
            if let Some(slice) = slices.get(slices.partition_point(|slice| slice.top_z < z)).filter(|slice| z > slice.bottom_z) {
                rasterize(slice.expolygons, [self.origin[0], self.origin[1]], self.cell, nx, ny, &mut nodes);
            }
            Ok(nodes)
        })?;
        let mut depth = sections.concat();
        for axis in (0..3).filter(|&axis| Some(axis) != self.axis) {
            distance_transform_axis(&mut depth, self.size, axis);
            throw_if_canceled()?;
        }

        let (sy, sz) = (nx as isize, (nx * ny) as isize);
        let steps = [(0, 1), (0, -1), (1, sy), (1, -sy), (2, sz), (2, -sz)].into_iter().filter(|step| Some(step.0) != self.axis).collect();
        let mut neighbours = Vec::new();
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if [dx, dy, dz] != [0; 3] && self.axis.is_none_or(|axis| [dx, dy, dz][axis] == 0) {
                        neighbours.push(dz * sz + dy * sy + dx);
                    }
                }
            }
        }
        Ok(Grid { depth, steps, neighbours })
    }

    /// The place of a node along each axis.
    fn place(&self, i: usize) -> [usize; 3] {
        let [nx, ny, _] = self.size;
        [i % nx, i / nx % ny, i / (nx * ny)]
    }

    fn position(&self, i: usize) -> Vec3d {
        step_along(self.origin, self.cell, self.place(i).map(|k| k as f64))
    }

    fn node_of(&self, pt: Vec3d) -> Option<usize> {
        let mut idx = [0; 3];
        for a in 0..3 {
            let k = ((pt[a] - self.origin[a]) / self.cell).round() as i64;
            if k < 0 || k >= self.size[a] as i64 {
                return None;
            }
            idx[a] = k as usize;
        }
        Some(self.node(idx))
    }

    /// AdaptiveInfillField.cpp:285-342. Bodies are the connected inside nodes, none of which is on the border. The deepest
    /// nodes of a body are the centers of its lobes, unless the depth between them stays above NeckRatio; where the depth
    /// ties, the center is the node nearest to the middle of the tied nodes.
    fn find_bodies(&mut self, grid: &Grid) -> Result<()> {
        let depth = &grid.depth;
        self.body = vec![-1; depth.len()];
        for seed in 0..depth.len() {
            if depth[seed] == 0. || self.body[seed] >= 0 {
                continue;
            }
            let id = self.bodies.len() as i32;
            let mut body_nodes = vec![seed];
            self.body[seed] = id;
            let mut max_depth = 0f32;
            let mut k = 0;
            while k < body_nodes.len() {
                let node = body_nodes[k];
                max_depth = max_depth.max(depth[node]);
                for &(_, step) in &grid.steps {
                    let j = node.wrapping_add_signed(step);
                    if depth[j] > 0. && self.body[j] < 0 {
                        self.body[j] = id;
                        body_nodes.push(j);
                    }
                }
                k += 1;
            }
            self.bodies.push(Body { first_lobe: self.lobes.len(), lobes: 0, depth: node_depth(max_depth) * self.cell });
            if !self.has_lobes() {
                continue;
            }

            let mut peaks: Vec<usize> = body_nodes
                .into_iter()
                .filter(|&i| {
                    depth[i] as f64 >= MIN_LOBE_RATIO * MIN_LOBE_RATIO * max_depth as f64
                        && grid.neighbours.iter().all(|&n| depth[i.wrapping_add_signed(n)] <= depth[i])
                })
                .collect();
            peaks.sort_by(|&a, &b| depth[b].total_cmp(&depth[a]).then(a.cmp(&b)));
            let ties = self.lobes_of_peaks(depth, peaks)?;
            if let Some(body) = self.bodies.last_mut() {
                body.lobes = ties.len();
            }
            for tied in ties {
                let lobe = self.lobe_of(depth, &tied);
                self.lobes.push(lobe);
            }
        }
        Ok(())
    }

    /// Whether the depth between two nodes drops too low for one lobe.
    fn necked(&self, depth: &[f32], a: usize, b: usize) -> bool {
        let (pa, pb) = (self.position(a), self.position(b));
        let limit = NECK_RATIO * NECK_RATIO * depth[a].min(depth[b]) as f64;
        let between = sub(pb, pa);
        let samples = (norm(between) / (0.5 * self.cell)).ceil() as i32;
        (1..samples).any(|s| self.node_of(step_along(pa, s as f64 / samples as f64, between)).is_some_and(|node| (depth[node] as f64) < limit))
    }

    /// A peak joins the first lobe it sees without a neck, if it is as deep. The lobes are made one at a time, from the first
    /// remaining peak, testing the others in parallel.
    fn lobes_of_peaks(&self, depth: &[f32], mut peaks: Vec<usize>) -> Result<Vec<Vec<usize>>> {
        let mut ties = Vec::new();
        while let Some((&front, others)) = peaks.split_first() {
            let necked = PrintObject::parallel_for(others.len(), |k| Ok(self.necked(depth, front, others[k])))?;
            let mut tied = vec![front];
            let mut remaining = Vec::new();
            for (&peak, necked) in others.iter().zip(necked) {
                if necked {
                    remaining.push(peak);
                } else if depth[peak].sqrt() >= depth[front].sqrt() - 1. {
                    tied.push(peak);
                }
            }
            ties.push(tied);
            peaks = remaining;
        }
        Ok(ties)
    }

    fn lobe_of(&self, depth: &[f32], tied: &[usize]) -> Lobe {
        let mut middle = [0f64; 3];
        for &i in tied {
            let position = self.position(i);
            for a in 0..3 {
                middle[a] += position[a];
            }
        }
        let middle = middle.map(|sum| sum / tied.len() as f64);
        let mut center = self.position(tied[0]);
        for &i in tied {
            let position = self.position(i);
            if squared_norm(sub(position, middle)) < squared_norm(sub(center, middle)) {
                center = position;
            }
        }
        Lobe { center, depth: node_depth(depth[tied[0]]) * self.cell, reach: Vec::new(), mean_depth: Vec::new() }
    }

    fn direction(&self, direction: usize) -> Vec3d {
        let (i, j) = (direction / AZIMUTH, direction % AZIMUTH);
        let (sin_azimuth, cos_azimuth) = sin_cos(j as f64 * 2. * PI / AZIMUTH as f64);
        match self.axis {
            None => {
                let (sin_polar, cos_polar) = sin_cos((i as f64 + 0.5) * PI / POLAR as f64);
                [sin_polar * cos_azimuth, sin_polar * sin_azimuth, cos_polar]
            }
            Some(axis) => {
                let mut dir = [0.; 3];
                dir[(axis + 1) % 3] = cos_azimuth;
                dir[(axis + 2) % 3] = sin_azimuth;
                dir
            }
        }
    }

    /// AdaptiveInfillField.cpp:351-453. The reach of a lobe is the first exit along each direction from its center, smoothed
    /// over the directions. It is shortened towards a neighbouring lobe, from where the point is nearer to the other lobe
    /// relative to their depths.
    fn measure_lobes(&mut self, grid: &Grid, throw_if_canceled: &(dyn Fn() -> Result<()> + Sync)) -> Result<()> {
        let mut lobe_body = Vec::with_capacity(self.lobes.len());
        for (id, body) in self.bodies.iter().enumerate() {
            lobe_body.resize(body.first_lobe + body.lobes, id);
        }
        let this = &*self;
        let measured = PrintObject::parallel_for(lobe_body.len(), |l| {
            throw_if_canceled()?;
            let reach = this.reach_of_lobe(grid, l, lobe_body[l]);
            let mean_depth = if this.mode == AdaptiveInfillMode::DistanceWarp { this.mean_depth_of_lobe(&this.lobes[l], &reach) } else { Vec::new() };
            Ok((reach, mean_depth))
        })?;
        for (lobe, (reach, mean_depth)) in self.lobes.iter_mut().zip(measured) {
            lobe.reach = reach;
            lobe.mean_depth = mean_depth;
        }
        Ok(())
    }

    fn reach_of_lobe(&self, grid: &Grid, l: usize, id: usize) -> Vec<f32> {
        let body = &self.bodies[id];
        let lobe = &self.lobes[l];
        // The other lobes of the body, by the distance from the center beyond which they may be nearer.
        let mut others: Vec<(f64, usize)> = (body.first_lobe..body.first_lobe + body.lobes)
            .filter(|&k| k != l)
            .map(|k| (norm(sub(self.lobes[k].center, lobe.center)) / (1. + self.lobes[k].depth / lobe.depth), k))
            .collect();
        others.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let nearer_lobe = |pt: Vec3d, r: f64| {
            others.iter().take_while(|other| other.0 < r).any(|&(_, k)| norm(sub(pt, self.lobes[k].center)) / self.lobes[k].depth < r / lobe.depth)
        };
        let step = 0.5 * self.cell;
        let mut log_reach: Vec<f64> = (0..self.directions())
            .map(|direction| {
                let dir = self.direction(direction);
                let mut r = 0.;
                let mut limit = f64::INFINITY;
                loop {
                    let pt = step_along(lobe.center, r + step, dir);
                    let inside = self.node_of(pt).is_some_and(|n| grid.depth[n] != 0. && self.body[n] == id as i32);
                    if !inside || r + step >= limit {
                        break;
                    }
                    if limit == f64::INFINITY && nearer_lobe(pt, r + step) {
                        limit = LOBE_REACH * (r + step);
                    }
                    r += step;
                }
                (r + 0.5 * step).min(limit).ln()
            })
            .collect();
        smooth(&mut log_reach, self.directions() / AZIMUTH, 1);
        log_reach.into_iter().map(|v| v.exp() as f32).collect()
    }

    fn mean_depth_of_lobe(&self, lobe: &Lobe, reach: &[f32]) -> Vec<f32> {
        let mut mean = Vec::with_capacity(reach.len() * (SAMPLES + 1));
        for (d, &reach) in reach.iter().enumerate() {
            let dir = self.direction(d);
            let mut integral = 0f64;
            let mut previous = self.depth(lobe.center);
            mean.push(previous);
            for k in 1..=SAMPLES {
                // Exact for a depth linear between the samples, a + b * tau, weighted by tau^2.
                let t0 = (k - 1) as f64 / SAMPLES as f64;
                let t1 = k as f64 / SAMPLES as f64;
                let d1 = self.depth(step_along(lobe.center, t1 * reach as f64, dir));
                let b = (d1 - previous) * SAMPLES as f64;
                let a = (-b).mul_add(t0, previous);
                integral += a * (t1.powf(3.) - t0.powf(3.)) / 3. + b * (t1.powf(4.) - t0.powf(4.)) / 4.;
                previous = d1;
                mean.push(3. * integral / t1.powf(3.));
            }
        }
        // Smoothed like the reach: sharper profiles shear the pattern across the layer, adding lines.
        smooth(&mut mean, self.directions() / AZIMUTH, SAMPLES + 1);
        mean.into_iter().map(|mean| mean as f32).collect()
    }

    /// AdaptiveInfillField.cpp:455-468. In the 2D modes, the section nearest to each one that has a body.
    fn find_sections(&mut self) {
        let Some(axis) = self.axis else { return };
        let mut has_body = vec![false; self.size[axis]];
        for (i, _) in self.body.iter().enumerate().filter(|(_, &body)| body >= 0) {
            has_body[self.place(i)[axis]] = true;
        }
        let nearest = |k: usize| {
            (0..has_body.len()).find_map(|d| {
                let below = k.checked_sub(d).filter(|&k| has_body[k]);
                below.or_else(|| Some(k + d).filter(|&k| k < has_body.len() && has_body[k]))
            })
        };
        // (Without a body the field is not used.)
        self.section = (0..has_body.len()).map(|k| nearest(k).unwrap_or(0)).collect();
    }

    /// AdaptiveInfillField.cpp:454 and 469-488. Every other node belongs to its nearest body, within its section in the 2D
    /// modes.
    fn spread_bodies(&mut self, grid: &Grid) {
        // Stepped shells and Smooth blend only look up the depth.
        if !self.has_lobes() {
            self.body = Vec::new();
            return;
        }
        if self.bodies.len() == 1 {
            self.body.fill(0);
            return;
        }
        let mut queue: VecDeque<usize> = (0..self.body.len()).filter(|&i| self.body[i] >= 0).collect();
        while let Some(i) = queue.pop_front() {
            let place = self.place(i);
            for &(axis, step) in &grid.steps {
                let within = if step > 0 { place[axis] + 1 < self.size[axis] } else { place[axis] > 0 };
                if !within {
                    continue;
                }
                let j = i.wrapping_add_signed(step);
                if self.body[j] < 0 {
                    self.body[j] = self.body[i];
                    queue.push_back(j);
                }
            }
        }
    }
}
