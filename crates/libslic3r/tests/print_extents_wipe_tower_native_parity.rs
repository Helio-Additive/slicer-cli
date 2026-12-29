//! Native parity of GCode/PrintExtents.cpp 134-190, `get_wipe_tower_extrusions_extents` (the tower's tool changes
//! placed by `Translation2d(x, y) * Rotation2Dd(angle)`, cut at `max_print_z`) and
//! `get_wipe_tower_priming_extrusions_extents`, against vectors the pin's compiled functions wrote on a Print
//! without objects (tests/data/print_extents_wipe_tower/gen.cpp): every bounding box bit-equal.
use libslic3r::config::{ConfigBase, ConfigOptionFloat, ConfigOptionFloats};
use libslic3r::gcode::print_extents::{get_wipe_tower_extrusions_extents, get_wipe_tower_priming_extrusions_extents};
use libslic3r::gcode::wipe_tower::{Extrusion, ToolChangeResult, Vec2f};
use libslic3r::geometry::BoundingBoxF;
use libslic3r::print::faithful::Print;
use std::io::Read;

struct Toks<'a> {
    it: std::str::SplitAsciiWhitespace<'a>,
}

impl<'a> Toks<'a> {
    fn s(&mut self) -> &'a str {
        self.it.next().expect("token")
    }
    fn n(&mut self) -> usize {
        self.s().parse().expect("count")
    }
    fn d(&mut self) -> f64 {
        f64::from_bits(u64::from_str_radix(self.s(), 16).expect("double"))
    }
    fn f(&mut self) -> f32 {
        f32::from_bits(u32::from_str_radix(self.s(), 16).expect("float"))
    }
    fn bbox(&mut self) -> (bool, [u64; 4]) {
        let defined = self.n() == 1;
        (defined, [self.d().to_bits(), self.d().to_bits(), self.d().to_bits(), self.d().to_bits()])
    }
}

fn tcr(t: &mut Toks) -> ToolChangeResult {
    let mut r = ToolChangeResult::default();
    r.print_z = t.f();
    let n = t.n();
    for _ in 0..n {
        let (x, y, w) = (t.f(), t.f(), t.f());
        let tool = t.n();
        r.extrusions.push(Extrusion::new(Vec2f { x, y }, w, tool));
    }
    r
}

fn bits(b: &BoundingBoxF) -> (bool, [u64; 4]) {
    (b.is_defined(), [b.min.x.to_bits(), b.min.y.to_bits(), b.max.x.to_bits(), b.max.y.to_bits()])
}

#[test]
fn wipe_tower_extents_as_the_pin() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/print_extents_wipe_tower/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gzip");
    let mut print = Print::new();
    let (mut cases, mut defined_r, mut defined_p, mut bad) = (0usize, 0usize, 0usize, Vec::new());
    for (line_no, line) in text.lines().enumerate() {
        let mut t = Toks { it: line.split_ascii_whitespace() };
        assert_eq!(t.s(), "C");
        let plate_idx: i32 = t.s().parse().expect("plate");
        let origin = [t.d(), t.d(), t.d()];
        let nx = t.n();
        let wx: Vec<f64> = (0..nx).map(|_| t.d()).collect();
        let ny = t.n();
        let wy: Vec<f64> = (0..ny).map(|_| t.d()).collect();
        let angle = t.d();
        let max_print_z = t.d();
        let layers = t.n();
        let mut tool_changes = Vec::new();
        for _ in 0..layers {
            let k = t.n();
            tool_changes.push((0..k).map(|_| tcr(&mut t)).collect::<Vec<_>>());
        }
        let priming = if t.n() == 1 {
            let k = t.n();
            Some((0..k).map(|_| tcr(&mut t)).collect::<Vec<_>>())
        } else {
            None
        };
        assert_eq!(t.s(), "R");
        let want_r = t.bbox();
        assert_eq!(t.s(), "P");
        let want_p = t.bbox();

        print.m_config.set_key_value("wipe_tower_x", Box::new(ConfigOptionFloats::from_values(wx)));
        print.m_config.set_key_value("wipe_tower_y", Box::new(ConfigOptionFloats::from_values(wy)));
        print.m_config.set_key_value("wipe_tower_rotation_angle", Box::new(ConfigOptionFloat::with_value(angle)));
        print.base.base.set_plate_index(plate_idx);
        print.set_plate_origin(origin);
        print.m_wipe_tower_data.tool_changes = tool_changes;
        print.m_wipe_tower_data.priming = priming;

        let got_r = bits(&get_wipe_tower_extrusions_extents(&print, max_print_z));
        let got_p = bits(&get_wipe_tower_priming_extrusions_extents(&print));
        // An undefined box's coordinates are the C++ default (zero) in both.
        if got_r != want_r || got_p != want_p {
            bad.push(format!("line {}: extents {:?} want {:?}; priming {:?} want {:?}", line_no + 1, got_r, want_r, got_p, want_p));
        }
        cases += 1;
        defined_r += want_r.0 as usize;
        defined_p += want_p.0 as usize;
    }
    assert_eq!(cases, 2000);
    assert!(defined_r > 1000 && defined_p > 500, "{defined_r} / {defined_p} defined boxes");
    assert!(bad.is_empty(), "{} of {cases} cases differ:\n{}", bad.len(), bad.iter().take(10).cloned().collect::<Vec<_>>().join("\n"));
}
