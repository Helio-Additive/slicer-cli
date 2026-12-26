//! Fill/FillAdaptive.cpp:1280-1842: the paths of an adaptive infill of several lines. The lines of the three directions bounce off
//! each other where they cross, so that the walls printed beside the paths never cross.

use eigen_min::geometry::rotation_2d::Rotation2Dd;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::geometry::geometry::liang_barsky_line_clipping;
use libslic3r::geometry::{BoundingBox, Line, Point, Polyline, Polylines, Vec2d};
use libslic3r::libslic3r::std_sort;
use libslic3r_snapmaker::aabb_tree_lines::{distance_to_segment, Linef, LinesDistancer};
use libslic3r_snapmaker::libslic3r::scale_;
use std::f64::consts::PI;

/// `y = slope * x + offset`
#[derive(Clone, Copy)]
struct Lin {
    slope: f64,
    offset: f64,
}

impl Lin {
    /// The line of a slope through a point
    fn through(slope: f64, p: Vec2d) -> Self {
        Lin { slope, offset: (-slope).mul_add(p.x, p.y) }
    }

    fn at(&self, x: f64) -> f64 {
        self.slope.mul_add(x, self.offset)
    }
}

fn family_dir(family: usize) -> Vec2d {
    match family {
        0 => Vec2d::new(1.0, 0.0),
        1 => Vec2d::new(0.5, 0.5 * 3f64.sqrt()),
        _ => Vec2d::new(0.5, -0.5 * 3f64.sqrt()),
    }
}

struct SweepLine {
    /// `a.x < b.x`
    a: Vec2d,
    b: Vec2d,
    family: usize,
    lin: Lin,
    /// (x, junction)
    junctions: Vec<(f64, usize)>,
}

impl SweepLine {
    fn along(&self, p: Vec2d) -> f64 {
        dot(family_dir(self.family), sub(p, self.a))
    }

    fn length(&self) -> f64 {
        norm(sub(self.b, self.a))
    }
}

struct Junction {
    p: Vec2d,
    lines: Vec<usize>,
    /// (left, right) line of each path through, bottom-up
    pairs: Vec<(usize, usize)>,
    /// (path, bend) of each pair, none where it runs straight
    bends: Vec<Option<(usize, usize)>>,
}

#[derive(Default)]
struct LevelPath {
    /// start, bends, end
    verts: Vec<Vec2d>,
    /// line of each piece
    lines: Vec<usize>,
    /// junction of each bend
    junctions: Vec<usize>,
    /// 1 turning up, -1 turning down
    turn: Vec<i32>,
    cuts: Vec<Vec<Lin>>,
    /// (line, bend) keeping a wall away from a neighbour's cut
    pushes: Vec<(Lin, usize)>,
    /// junction where the path stops on another line
    start_term: Option<usize>,
    end_term: Option<usize>,
}

fn sub(a: Vec2d, b: Vec2d) -> Vec2d {
    Vec2d::new(a.x - b.x, a.y - b.y)
}

fn dot(a: Vec2d, b: Vec2d) -> f64 {
    a.x * b.x + a.y * b.y
}

fn norm(v: Vec2d) -> f64 {
    dot(v, v).sqrt()
}

/// `a + t * d`
fn step_along(a: Vec2d, t: f64, d: Vec2d) -> Vec2d {
    Vec2d::new(a.x + t * d.x, a.y + t * d.y)
}

/// `s * d + c * n`
fn combine(s: f64, d: Vec2d, c: f64, n: Vec2d) -> Vec2d {
    Vec2d::new(s * d.x + c * n.x, s * d.y + c * n.y)
}

fn interpolate(a: Vec2d, b: Vec2d, x: f64) -> f64 {
    if b.x > a.x {
        ((x - a.x) / (b.x - a.x)).mul_add(b.y - a.y, a.y)
    } else {
        b.y
    }
}

/// `std::max(a, b)`
fn max(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}

/// `std::min(a, b)`
fn min(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

/// The x range `clip_profile` works in.
struct ClipRange {
    window: (f64, f64),
    limits: (f64, f64),
    cut_at_window: bool,
    drop_past_limits: bool,
}

/// Moves `f` onto line `c` (`side` 1: from below) wherever `c` lies beyond it, over the stretches overlapping the window.
fn clip_profile(f: &mut Vec<Vec2d>, c: Lin, side: i32, range: &ClipRange) {
    let (w0, w1) = range.window;
    let (lim0, lim1) = range.limits;
    let (r0, r1) = (max(lim0, f[0].x), min(lim1, f[f.len() - 1].x));
    if r1 <= r0 {
        return;
    }
    let ia = f.partition_point(|p| p.x <= r0);
    let ib = ia + f[ia..].partition_point(|p| p.x < r1);
    let mut local = vec![Vec2d::new(r0, interpolate(f[ia - 1], f[ia], r0))];
    local.extend_from_slice(&f[ia..ib]);
    local.push(Vec2d::new(r1, interpolate(f[ib - 1], f[ib], r1)));

    let tol = 1.0;
    let beyond = |p: Vec2d| side as f64 * (c.at(p.x) - p.y) - tol;
    let mut stretches: Vec<(f64, f64)> = Vec::new();
    let mut add = |x0: f64, x1: f64| match stretches.last_mut() {
        Some(last) if last.1 >= x0 => last.1 = x1,
        _ => stretches.push((x0, x1)),
    };
    for pair in local.windows(2) {
        let (p, q) = (pair[0], pair[1]);
        if q.x <= p.x {
            continue;
        }
        let (bp, bq) = (beyond(p), beyond(q));
        if bp > 0.0 && bq > 0.0 {
            add(p.x, q.x);
        } else if bp > 0.0 || bq > 0.0 {
            let x = (bp / (bp - bq)).mul_add(q.x - p.x, p.x);
            if bp > 0.0 {
                add(p.x, x);
            } else {
                add(x, q.x);
            }
        }
    }
    let keep: Vec<(f64, f64)> = stretches
        .into_iter()
        .filter(|&(x0, x1)| !(x1 < w0 || x0 > w1))
        .filter(|&(x0, x1)| !(range.drop_past_limits && ((x0 <= r0 && r0 == lim0) || (x1 >= r1 && r1 == lim1))))
        .map(|(x0, x1)| if range.cut_at_window { (max(x0, w0), min(x1, w1)) } else { (x0, x1) })
        .collect();
    if keep.is_empty() {
        return;
    }

    let y_local = |x: f64| {
        let mut i = 1;
        while i + 1 < local.len() && local[i].x < x {
            i += 1;
        }
        interpolate(local[i - 1], local[i], x)
    };
    let mut out: Vec<Vec2d> = f[..ia].to_vec();
    let push = |out: &mut Vec<Vec2d>, x: f64, y: f64| {
        if out.last().is_none_or(|back| x > back.x || (y - back.y).abs() > 2.0 * tol) {
            out.push(Vec2d::new(x, y));
        }
    };
    let push_stretch = |out: &mut Vec<Vec2d>, (x0, x1): (f64, f64)| {
        push(out, x0, y_local(x0));
        push(out, x0, c.at(x0));
        push(out, x1, c.at(x1));
        push(out, x1, y_local(x1));
    };
    let mut k = 0;
    for p in &local {
        while k < keep.len() && keep[k].1 < p.x {
            push_stretch(&mut out, keep[k]);
            k += 1;
        }
        if k < keep.len() && keep[k].0 <= p.x && p.x <= keep[k].1 {
            continue;
        }
        push(&mut out, p.x, p.y);
    }
    for &stretch in &keep[k..] {
        push_stretch(&mut out, stretch);
    }
    for p in &f[ib..] {
        push(&mut out, p.x, p.y);
    }
    *f = out;
}

fn path_points(path: &LevelPath, lines: &[SweepLine], reach: f64) -> Vec<Vec2d> {
    let mut f = path.verts.clone();
    let nb = path.junctions.len();
    let x_of = |b: usize| path.verts[b + 1].x;
    let sharp = |b: usize| lines[path.lines[b]].family != 0 && lines[path.lines[b + 1]].family != 0;
    let limits = |b: usize| (x_of(b) - reach, x_of(b) + reach);
    // The run of bends turning the same way as bend b, up to the neighbouring bends turning the other way.
    let window = |b: usize, f: &[Vec2d]| {
        let l = (0..b).rev().find(|&l| path.turn[l] != path.turn[b]);
        let r = (b + 1..nb).find(|&r| path.turn[r] != path.turn[b]);
        (l.map_or(f[0].x, x_of), r.map_or(f[f.len() - 1].x, x_of))
    };
    // Sharp bends between the slanted lines go last, so they win at the tip of a small triangle.
    for b in (0..nb).filter(|&b| !sharp(b)) {
        let range = ClipRange { window: window(b, &f), limits: limits(b), cut_at_window: true, drop_past_limits: false };
        for &c in &path.cuts[b] {
            clip_profile(&mut f, c, path.turn[b], &range);
        }
    }
    for b in (0..nb).filter(|&b| sharp(b)) {
        let range = ClipRange { window: (x_of(b), x_of(b)), limits: limits(b), cut_at_window: false, drop_past_limits: true };
        for &c in &path.cuts[b] {
            clip_profile(&mut f, c, path.turn[b], &range);
        }
    }
    for &(c, b) in &path.pushes {
        let range = ClipRange { window: window(b, &f), limits: limits(b), cut_at_window: true, drop_past_limits: true };
        clip_profile(&mut f, c, path.turn[b], &range);
    }
    let mut pts: Vec<Vec2d> = Vec::new();
    for p in f {
        while let [.., before, back] = pts[..] {
            let (v1, v2) = (sub(back, before), sub(p, back));
            let cross2 = v1.x.mul_add(v2.y, -(v1.y * v2.x));
            if cross2.abs() > 1e-9 * norm(v1) * norm(v2) {
                break;
            }
            pts.pop();
        }
        pts.push(p);
    }
    pts
}

fn polyline_length(pts: &[Vec2d]) -> f64 {
    pts.windows(2).fold(0.0, |len, pair| len + norm(sub(pair[1], pair[0])))
}

/// Point at the given distance along `pts`, and the index of the segment it lies on.
fn point_along(pts: &[Vec2d], mut t: f64) -> (Vec2d, usize) {
    for i in 1..pts.len() {
        let d = sub(pts[i], pts[i - 1]);
        let len = norm(d);
        if t <= len {
            return (step_along(pts[i - 1], if len > 0.0 { t / len } else { 0.0 }, d), i);
        }
        t -= len;
    }
    (pts[pts.len() - 1], pts.len() - 1)
}

/// A piece of a line of one family: its distance from the origin and its ends along the direction of the family.
struct Piece {
    c: f64,
    s0: f64,
    s1: f64,
}

/// Lines in the sweep frame, collinear pieces merged. None when a line is not one of the three families.
fn sweep_lines(lines_in: &[Line], to_sweep: &Rotation2Dd, cover: &BoundingBox, eps: f64) -> Option<Vec<SweepLine>> {
    let cast = |p: &Point| Vec2d::new(p.x as f64, p.y as f64);
    let bbox = BoundingBoxf::new_from_points(cast(&cover.min), cast(&cover.max));
    let mut pieces: [Vec<Piece>; 3] = Default::default();
    for line in lines_in {
        let (mut a, mut b) = (cast(&line.a), cast(&line.b));
        if !liang_barsky_line_clipping(&mut a, &mut b, &bbox) || norm(Vec2d::new(b.x - a.x, b.y - a.y)) < 10.0 * eps {
            continue;
        }
        let rotated = |p: Vec2d| {
            let [x, y] = to_sweep.mul_vec(&[p.x, p.y]);
            Vec2d::new(x, y)
        };
        let (a, b) = (rotated(a), rotated(b));
        let angle = (b.y - a.y).atan2(b.x - a.x) / (PI / 3.0);
        if (angle - angle.round()).abs() > 0.01 {
            // Not one of the three families.
            return None;
        }
        let family = (angle.round() as i32).rem_euclid(3) as usize;
        let d = family_dir(family);
        let n = Vec2d::new(-d.y, d.x);
        let (da, db) = (dot(d, a), dot(d, b));
        pieces[family].push(Piece { c: dot(n, a), s0: min(da, db), s1: max(da, db) });
    }

    let mut lines = Vec::new();
    for (family, mut ps) in pieces.into_iter().enumerate() {
        let d = family_dir(family);
        let n = Vec2d::new(-d.y, d.x);
        let slope = d.y / d.x;
        std_sort(&mut ps, |l, r| l.c < r.c);
        let mut rest = ps;
        while !rest.is_empty() {
            let first_c = rest[0].c;
            let count = 1 + rest[1..].iter().take_while(|p| p.c - first_c < eps).count();
            let tail = rest.split_off(count);
            let mut group = std::mem::replace(&mut rest, tail);
            std_sort(&mut group, |l, r| l.s0 < r.s0);
            let c = group.iter().fold(0.0, |c, piece| c + piece.c / count as f64);
            let mut add_line = |s0: f64, s1: f64| {
                let a = combine(s0, d, c, n);
                lines.push(SweepLine { a, b: combine(s1, d, c, n), family, lin: Lin::through(slope, a), junctions: Vec::new() });
            };
            let (mut s0, mut s1) = (group[0].s0, group[0].s1);
            for piece in &group[1..] {
                if piece.s0 <= s1 + eps {
                    s1 = max(s1, piece.s1);
                    continue;
                }
                add_line(s0, s1);
                (s0, s1) = (piece.s0, piece.s1);
            }
            add_line(s0, s1);
        }
    }
    Some(lines)
}

/// Crossings, including the ends of lines stopping on another line.
fn detect_junctions(lines: &mut [SweepLine], eps: f64) -> Vec<Junction> {
    struct Hit {
        p: Vec2d,
        i: usize,
        j: usize,
    }
    let mut hits: Vec<Hit> = Vec::new();
    let mut order: Vec<usize> = (0..lines.len()).collect();
    std_sort(&mut order, |&l, &r| lines[l].a.x < lines[r].a.x);
    for (oi, &i) in order.iter().enumerate() {
        let li = &lines[i];
        for &j in &order[oi + 1..] {
            let lj = &lines[j];
            if !(lj.a.x <= li.b.x + eps) {
                break;
            }
            if li.family == lj.family {
                continue;
            }
            let x = (lj.lin.offset - li.lin.offset) / (li.lin.slope - lj.lin.slope);
            let p = Vec2d::new(x, li.lin.at(x));
            let (ti, tj) = (li.along(p), lj.along(p));
            if ti > -eps && ti < li.length() + eps && tj > -eps && tj < lj.length() + eps {
                hits.push(Hit { p, i, j });
            }
        }
    }
    std_sort(&mut hits, |l, r| l.p.x < r.p.x);
    let mut junctions: Vec<Junction> = Vec::new();
    for hit in &hits {
        let found = (0..junctions.len())
            .rev()
            .take_while(|&k| junctions[k].p.x > hit.p.x - eps)
            .find(|&k| (junctions[k].p.y - hit.p.y).abs() < eps)
            .unwrap_or_else(|| {
                junctions.push(Junction { p: hit.p, lines: Vec::new(), pairs: Vec::new(), bends: Vec::new() });
                junctions.len() - 1
            });
        let jl = &mut junctions[found].lines;
        for li in [hit.i, hit.j] {
            if !jl.contains(&li) {
                jl.push(li);
            }
        }
    }
    for line in lines.iter_mut() {
        line.junctions.clear();
    }
    for (ji, junction) in junctions.iter().enumerate() {
        for &li in &junction.lines {
            lines[li].junctions.push((junction.p.x, ji));
        }
    }
    for line in lines.iter_mut() {
        line.junctions.sort_by(|l, r| l.0.total_cmp(&r.0).then(l.1.cmp(&r.1)));
    }
    junctions
}

fn has_arm(line: &SweepLine, junction: &Junction, right: bool, eps: f64) -> bool {
    let t = line.along(junction.p);
    if right {
        t < line.length() - eps
    } else {
        t > eps
    }
}

/// A line ending on another just past a crossing stops at the crossing, where its stub would leave a hole.
fn shorten_stubs(lines: &mut [SweepLine], mut junctions: Vec<Junction>, d1: f64, eps: f64) -> Vec<Junction> {
    for _pass in 0..3 {
        let mut touched = vec![false; lines.len()];
        let mut changed = false;
        for (ji, junction) in junctions.iter().enumerate() {
            let crosses = |li: usize| has_arm(&lines[li], junction, false, eps) && has_arm(&lines[li], junction, true, eps);
            let [l0, l1] = junction.lines[..] else { continue };
            if touched[l0] || touched[l1] || !crosses(l0) || !crosses(l1) {
                continue;
            }
            // Shortest arm of each line from the junction to the junction where it ends on another line: its length, whether
            // it is at `b`, and that junction.
            let dead = [l0, l1].map(|li| {
                let l = &lines[li];
                let at = l.junctions.iter().position(|&(_, j)| j == ji).expect("the junction is on its lines");
                let t = l.along(junction.p);
                let mut dead = (f64::MAX, false, usize::MAX);
                if let Some(&(_, next)) = l.junctions.get(at + 1) {
                    if l.length() - l.along(junctions[next].p) < eps {
                        dead = (l.length() - t, true, next);
                    }
                }
                if at > 0 {
                    let previous = l.junctions[at - 1].1;
                    if l.along(junctions[previous].p) < eps && t < dead.0 {
                        dead = (t, false, previous);
                    }
                }
                dead
            });
            let k = if dead[0].0 <= dead[1].0 { 0 } else { 1 };
            let (length, at_b, end) = dead[k];
            if length >= 2.0 * d1 {
                continue;
            }
            let line = &mut lines[junction.lines[k]];
            if at_b {
                line.b = junction.p;
            } else {
                line.a = junction.p;
            }
            // Only the shortened line and those it ended on have stale junctions until the next pass.
            for &li in &junctions[end].lines {
                touched[li] = true;
            }
            changed = true;
        }
        if !changed {
            break;
        }
        junctions = detect_junctions(lines, eps);
    }
    junctions
}

/// The paths from left to right, which change lines at the crossings.
fn level_paths(lines: &[SweepLine], junctions: &mut [Junction], eps: f64) -> Vec<LevelPath> {
    // At every crossing the lines bounce off each other, so that every path keeps running left to right.
    for junction in junctions.iter_mut() {
        let mut left: Vec<usize> = junction
            .lines
            .iter()
            .copied()
            .filter(|&li| has_arm(&lines[li], junction, false, eps) && has_arm(&lines[li], junction, true, eps))
            .collect();
        let mut right = left.clone();
        std_sort(&mut left, |&l, &r| lines[l].lin.slope > lines[r].lin.slope);
        std_sort(&mut right, |&l, &r| lines[l].lin.slope < lines[r].lin.slope);
        junction.pairs = left.into_iter().zip(right).collect();
        junction.bends = vec![None; junction.pairs.len()];
    }

    let mut paths: Vec<LevelPath> = Vec::new();
    for (li, l) in lines.iter().enumerate() {
        let start = l.junctions.first().map(|&(_, ji)| ji).filter(|&ji| !has_arm(l, &junctions[ji], false, eps));
        let mut path = LevelPath { start_term: start, ..Default::default() };
        path.verts.push(start.map_or(l.a, |ji| junctions[ji].p));
        path.lines.push(li);
        let mut cur = li;
        let mut x = path.verts[0].x;
        loop {
            let Some(&(junction_x, ji)) = lines[cur].junctions.iter().find(|j| j.0 > 0.25f64.mul_add(eps, x)) else {
                path.verts.push(lines[cur].b);
                break;
            };
            let junction = &mut junctions[ji];
            let Some(k) = junction.pairs.iter().position(|pair| pair.0 == cur) else {
                path.verts.push(junction.p);
                path.end_term = Some(ji);
                break;
            };
            let next = junction.pairs[k].1;
            if next != cur {
                junction.bends[k] = Some((paths.len(), path.junctions.len()));
                path.verts.push(junction.p);
                path.lines.push(next);
                path.junctions.push(ji);
                path.turn.push(if lines[next].lin.slope > lines[cur].lin.slope { 1 } else { -1 });
                cur = next;
            }
            x = junction_x;
        }
        path.cuts = vec![Vec::new(); path.junctions.len()];
        paths.push(path);
    }
    paths
}

/// Cut the two bends of a crossing `d1` apart, no further than the neighbouring bends turning the other way.
fn cut_bends(paths: &mut [LevelPath], junctions: &[Junction], lines: &[SweepLine], d1: f64) {
    for junction in junctions {
        if junction.pairs.len() < 2 {
            continue;
        }
        let last = junction.pairs.len() - 1;
        let (Some((lo, lb)), Some((hi, hb))) = (junction.bends[0], junction.bends[last]) else { continue };
        let family = |li: usize| lines[li].family;
        let n = {
            let v = sub(family_dir(family(junction.pairs[last].1)), family_dir(family(junction.pairs[last].0)));
            let length = norm(v);
            Vec2d::new(v.x / length, v.y / length)
        };
        let cut = |offset: f64| Lin::through(-n.x / n.y, step_along(junction.p, offset, n));
        if junction.pairs.len() == 3 {
            paths[lo].cuts[lb].push(cut(-d1));
            paths[hi].cuts[hb].push(cut(d1));
            continue;
        }
        // Only the tip of a small triangle, between the two slanted families, stops at its neighbouring bends.
        let sharp = family(junction.pairs[0].0) != 0 && family(junction.pairs[0].1) != 0;
        let neighbours = |path: &LevelPath, b: usize, away: i32| -> Vec<usize> {
            let count = path.junctions.len();
            [b.wrapping_sub(1), b + 1].into_iter().filter(|&nb| nb < count && path.turn[nb] == away).collect()
        };
        let room = |path: &LevelPath, b: usize, away: i32, sign: f64| {
            let mut c = f64::MAX;
            let mut reach = |p: Vec2d| c = min(c, sign * dot(n, sub(p, junction.p)));
            if sharp {
                for nb in neighbours(path, b, away) {
                    reach(junctions[path.junctions[nb]].p);
                }
            }
            if b == 0 && path.start_term.is_some() {
                reach(path.verts[0]);
            }
            if b + 1 == path.junctions.len() && path.end_term.is_some() {
                reach(path.verts[path.verts.len() - 1]);
            }
            max(c, 0.0)
        };
        let (c_lo, c_hi) = (room(&paths[lo], lb, 1, -1.0), room(&paths[hi], hb, -1, 1.0));
        let mut d_lo = 0.5 * d1;
        if d1 - c_hi <= c_lo {
            d_lo = d_lo.clamp(d1 - c_hi, c_lo);
        } else if c_lo + c_hi > 0.0 {
            d_lo = d1 * c_lo / (c_lo + c_hi);
        }
        let d_hi = d1 - d_lo;
        paths[lo].cuts[lb].push(cut(-d_lo));
        paths[hi].cuts[hb].push(cut(d_hi));
        if sharp {
            for (pi, b, away, step, offset) in [(lo, lb, 1, -1, -d_lo - d1), (hi, hb, -1, 1, d_hi + d1)] {
                for nb in neighbours(&paths[pi], b, away) {
                    let w = &junctions[paths[pi].junctions[nb]];
                    let line = paths[pi].lines[nb];
                    let k = w.pairs.iter().position(|pair| pair.0 == line).unwrap_or(w.pairs.len()) as i32 + step;
                    if let Some(&Some((other, bend))) = usize::try_from(k).ok().and_then(|k| w.bends.get(k)) {
                        paths[other].pushes.push((cut(offset), bend));
                    }
                }
            }
        }
    }
}

/// The geometry of the paths, and what the trimming of their ends has left of each.
struct Trimming {
    segments: Vec<Linef>,
    /// path of each segment, and the distance along it
    segment_start: Vec<(usize, f64)>,
    tree: LinesDistancer,
    /// stretch of each path left by the trimming
    kept: Vec<(f64, f64)>,
    d1: f64,
    end_clearance: f64,
}

impl Trimming {
    fn clearance(&self, pi: usize, q: Vec2d) -> f64 {
        let mut dist = f64::MAX;
        for s in self.tree.all_lines_in_radius(q, self.d1) {
            let (pj, start) = self.segment_start[s];
            let a = self.segments[s].a;
            let d = sub(self.segments[s].b, a);
            let len = norm(d);
            let (t0, t1) = (max(0.0, self.kept[pj].0 - start), min(len, self.kept[pj].1 - start));
            if pj != pi && len > 0.0 && t0 <= t1 {
                dist = min(dist, distance_to_segment(&Linef { a: step_along(a, t0 / len, d), b: step_along(a, t1 / len, d) }, q));
            }
        }
        dist
    }

    /// Returns the length trimmed off.
    fn trim_front(&self, pi: usize, pts: &mut Vec<Vec2d>) -> f64 {
        let total = polyline_length(pts);
        let step = self.d1 / 32.0;
        let blocked = |t: f64, pts: &[Vec2d]| self.clearance(pi, point_along(pts, t).0) < self.end_clearance;
        let mut t = 0.0;
        while t <= total && blocked(t, pts) {
            t += step;
        }
        if t > total {
            pts.clear();
            return total;
        }
        if t == 0.0 {
            return 0.0;
        }
        let mut lo = max(0.0, t - step);
        while t - lo > step / 256.0 {
            let mid = 0.5 * (lo + t);
            if blocked(mid, pts) {
                lo = mid;
            } else {
                t = mid;
            }
        }
        let (q, seg) = point_along(pts, t);
        pts.drain(..seg - 1);
        pts[0] = q;
        t
    }

    fn trim(&mut self, pi: usize, path: &LevelPath, pts: &mut Vec<Vec2d>) {
        if path.start_term.is_some() {
            self.kept[pi].0 += self.trim_front(pi, pts);
        }
        if path.end_term.is_some() && !pts.is_empty() {
            pts.reverse();
            self.kept[pi].1 -= self.trim_front(pi, pts);
            pts.reverse();
        }
        if pts.len() < 2 || polyline_length(pts) < self.d1 {
            pts.clear();
            self.kept[pi] = (0.0, -1.0);
        }
    }
}

/// A path stopping on the line of another path is trimmed first, so that it gives way to that path.
fn trimming_order(paths: &[LevelPath], junctions: &[Junction], line_count: usize, eps: f64) -> Vec<usize> {
    // x range and path of each piece
    let mut carried: Vec<Vec<(f64, f64, usize)>> = vec![Vec::new(); line_count];
    for (pi, path) in paths.iter().enumerate() {
        for (i, &li) in path.lines.iter().enumerate() {
            carried[li].push((path.verts[i].x, path.verts[i + 1].x, pi));
        }
    }
    let mut stopping_on: Vec<Vec<usize>> = vec![Vec::new(); paths.len()];
    for (pi, path) in paths.iter().enumerate() {
        for (term, own) in [(path.start_term, path.lines[0]), (path.end_term, path.lines[path.lines.len() - 1])] {
            let Some(junction) = term.map(|ji| &junctions[ji]) else { continue };
            for &li in junction.lines.iter().filter(|&&li| li != own) {
                for &(x0, x1, pj) in &carried[li] {
                    if pj != pi && x0 - eps <= junction.p.x && junction.p.x <= x1 + eps {
                        stopping_on[pj].push(pi);
                    }
                }
            }
        }
    }

    fn visit(pi: usize, stopping_on: &[Vec<usize>], visited: &mut [bool], order: &mut Vec<usize>) {
        if visited[pi] {
            return;
        }
        visited[pi] = true;
        for &child in &stopping_on[pi] {
            visit(child, stopping_on, visited, order);
        }
        order.push(pi);
    }
    let mut order = Vec::new();
    let mut visited = vec![false; paths.len()];
    for pi in 0..paths.len() {
        visit(pi, &stopping_on, &mut visited, &mut order);
    }
    order
}

/// FillAdaptive.cpp:1468-1842 `multiline_paths`. Nothing when the lines are not of the three directions.
pub(super) fn multiline_paths(lines_in: &[Line], d1: f64, end_overlap: f64, sweep: i32, cover: &BoundingBox) -> Polylines {
    let eps = scale_(0.002);
    let sweep_angle = -sweep as f64 * PI / 3.0;
    let Some(mut lines) = sweep_lines(lines_in, &Rotation2Dd::new(sweep_angle), cover, eps) else { return Polylines::new() };
    let junctions = detect_junctions(&mut lines, eps);
    let mut junctions = shorten_stubs(&mut lines, junctions, d1, eps);
    let mut paths = level_paths(&lines, &mut junctions, eps);
    cut_bends(&mut paths, &junctions, &lines, d1);

    let geometry: Vec<Vec<Vec2d>> = paths
        .iter()
        .map(|path| if path.junctions.is_empty() { vec![path.verts[0], path.verts[path.verts.len() - 1]] } else { path_points(path, &lines, 4.0 * d1) })
        .collect();
    let mut segments = Vec::new();
    let mut segment_start = Vec::new();
    let mut kept = Vec::new();
    for (pi, pts) in geometry.iter().enumerate() {
        let mut along_path = 0.0;
        for pair in pts.windows(2) {
            segments.push(Linef { a: pair[0], b: pair[1] });
            segment_start.push((pi, along_path));
            along_path += norm(sub(pair[1], pair[0]));
        }
        kept.push((0.0, along_path));
    }

    // A path ending on another line stops end_overlap inside the walls of the others, as trimmed so far.
    let tree = LinesDistancer::new(segments.clone());
    let mut trimming = Trimming { segments, segment_start, tree, kept, d1, end_clearance: d1 - end_overlap };
    let order = trimming_order(&paths, &junctions, lines.len(), eps);
    let mut trimmed: Vec<Vec<Vec2d>> = vec![Vec::new(); paths.len()];
    // Ends grow back where the ends they gave way to were trimmed later; the last pass only shortens them.
    for pass in 0..3 {
        for &pi in &order {
            if pass < 2 {
                trimmed[pi] = geometry[pi].clone();
                trimming.kept[pi] = (0.0, polyline_length(&geometry[pi]));
            } else if trimmed[pi].is_empty() {
                continue;
            }
            trimming.trim(pi, &paths[pi], &mut trimmed[pi]);
        }
    }

    let to_world = Rotation2Dd::new(-sweep_angle);
    let world_point = |p: &Vec2d| {
        let [x, y] = to_world.mul_vec(&[p.x, p.y]);
        Point::new(x.round() as i64, y.round() as i64)
    };
    trimmed.iter().filter(|pts| !pts.is_empty()).map(|pts| Polyline::from_points(pts.iter().map(world_point).collect())).collect()
}
