//! eigen-min geometry/homogeneous.rs `transform_mul_colwise_homogeneous` (Eigen 5.0.1's `t *
//! m.colwise().homogeneous()`) and geometry/transform.rs `prescale` / `pretranslate` against the pin's libslic3r
//! compiled with the engine's flags (tests/data/eigen_homogeneous/gen.cpp), on 800 random affine transforms with 2 to
//! 13 points: Point.cpp's double and float `transform`, Polygon::transform (Point(double, double) = lrint; the
//! engine's geometry/polygon.rs Polygon::transform too),
//! transform of a Linef3, BoundingBoxf3::transformed (std::min / std::max over the eight corners), `prescale(Vec3d(s,
//! s, 1))` then `cast<float>()` (TriangleMeshSlicer.cpp 1949) and `pretranslate(v)`, bit for bit.
use eigen_min::geometry::homogeneous::transform_mul_colwise_homogeneous;
use eigen_min::geometry::transform::{prescale, pretranslate};
use std::io::Read;

fn hd(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

fn hf(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).expect("hex"))
}

fn bd(v: f64) -> String {
    format!(" {:016x}", v.to_bits())
}

fn bf(v: f32) -> String {
    format!(" {:08x}", v.to_bits())
}

fn mini(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

fn maxi(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

#[test]
fn eigen_homogeneous_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/eigen_homogeneous/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut cases, mut bad, mut bad_poly) = (0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, row) in text.lines().enumerate() {
        let (lhs, rhs) = row.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let n: usize = t[1].parse().unwrap();
        let mut m = [[0.0f64; 4]; 3];
        for r in 0..3 {
            for c in 0..4 {
                m[r][c] = hd(t[2 + 4 * r + c]);
            }
        }
        let pts: Vec<[f64; 3]> = (0..n).map(|k| [hd(t[14 + 3 * k]), hd(t[15 + 3 * k]), hd(t[16 + 3 * k])]).collect();
        let parts: Vec<&str> = rhs.split(" |").collect();
        let mut got = String::new();
        // Point.cpp 41
        for p in transform_mul_colwise_homogeneous(&m, &pts) {
            got += &(bd(p[0]) + &bd(p[1]) + &bd(p[2]));
        }
        // Point.cpp 22: the transform and the points cast to float
        got += " |";
        let mf: [[f32; 4]; 3] = std::array::from_fn(|r| std::array::from_fn(|c| m[r][c] as f32));
        let pf: Vec<[f32; 3]> = pts.iter().map(|p| [p[0] as f32, p[1] as f32, p[2] as f32]).collect();
        for p in transform_mul_colwise_homogeneous(&mf, &pf) {
            got += &(bf(p[0]) + &bf(p[1]) + &bf(p[2]));
        }
        // Polygon.cpp 402: the points read back from the line (integers), z = 0
        got += " |";
        let poly_part: Vec<&str> = parts[2].split(" ->").collect();
        let ints: Vec<i64> = poly_part[0].split_ascii_whitespace().map(|x| x.parse().unwrap()).collect();
        got += poly_part[0];
        got += " ->";
        let ppts: Vec<[f64; 3]> = ints.chunks(2).map(|c| [c[0] as f64, c[1] as f64, 0.0]).collect();
        for p in transform_mul_colwise_homogeneous(&m, &ppts) {
            got += &format!(" {} {}", p[0].round_ties_even() as i32, p[1].round_ties_even() as i32);
        }
        // and the engine's Polygon::transform (geometry/polygon.rs) on the same points
        let mut t3d = libslic3r::geometry::Transform3D::identity();
        for r in 0..3 {
            for c in 0..4 {
                t3d.set(r, c, m[r][c]);
            }
        }
        let poly = libslic3r::geometry::Polygon::from_points(ints.chunks(2).map(|c| libslic3r::geometry::Point::new(c[0], c[1])).collect());
        let engine: String = poly.transform(&t3d).points.iter().map(|p| format!(" {} {}", p.x, p.y)).collect();
        if engine != poly_part[1] {
            bad_poly += 1;
        }
        // Line.cpp 18
        got += " |";
        for p in transform_mul_colwise_homogeneous(&m, &pts[..2]) {
            got += &(bd(p[0]) + &bd(p[1]) + &bd(p[2]));
        }
        // BoundingBox.cpp 270-293 on the box of the first two points
        got += " |";
        // BoundingBoxf3(pts[0].cwiseMin(pts[1]), pts[0].cwiseMax(pts[1]))
        let lo: [f64; 3] = std::array::from_fn(|j| mini(pts[0][j], pts[1][j]));
        let hi: [f64; 3] = std::array::from_fn(|j| maxi(pts[0][j], pts[1][j]));
        let corners = [
            [lo[0], lo[1], lo[2]],
            [hi[0], lo[1], lo[2]],
            [hi[0], hi[1], lo[2]],
            [lo[0], hi[1], lo[2]],
            [lo[0], lo[1], hi[2]],
            [hi[0], lo[1], hi[2]],
            [hi[0], hi[1], hi[2]],
            [lo[0], hi[1], hi[2]],
        ];
        let dst = transform_mul_colwise_homogeneous(&m, &corners);
        let (mut vmin, mut vmax) = (dst[0], dst[0]);
        for d in &dst[1..] {
            for j in 0..3 {
                vmin[j] = mini(vmin[j], d[j]);
                vmax[j] = maxi(vmax[j], d[j]);
            }
        }
        for v in vmin.iter().chain(vmax.iter()) {
            got += &bd(*v);
        }
        // TriangleMeshSlicer.cpp 1949: prescale then cast<float>
        got += " |";
        let mut m4 = [[0.0f64; 4]; 4];
        for r in 0..3 {
            m4[r] = m[r];
        }
        m4[3] = [0.0, 0.0, 0.0, 1.0];
        let mut t2 = m4;
        let s = 1.0 / libslic3r::libslic3r::scaling_factor();
        prescale(&mut t2, &[s, s, 1.0]);
        for r in 0..3 {
            for c in 0..4 {
                got += &bf(t2[r][c] as f32);
            }
        }
        // pretranslate
        got += " |";
        let pv: Vec<&str> = parts[6].split_ascii_whitespace().collect();
        let v = [hd(pv[0]), hd(pv[1]), hd(pv[2])];
        let mut t3 = m4;
        pretranslate(&mut t3, &v);
        got += &(bd(v[0]) + &bd(v[1]) + &bd(v[2]));
        for r in 0..3 {
            for c in 0..4 {
                got += &bd(t3[r][c]);
            }
        }
        cases += 1;
        if got != rhs {
            bad += 1;
            if first.is_none() {
                let g: Vec<&str> = got.split(" |").collect();
                for (k, (a, b)) in g.iter().zip(parts.iter()).enumerate() {
                    if a != b {
                        eprintln!("line {}: part {k} differs: got {a} want {b}", ln + 1);
                    }
                }
            }
            first.get_or_insert(format!("line {}", ln + 1));
        }
    }
    eprintln!("eigen_homogeneous: {cases} transforms, {bad} differ; Polygon::transform differs in {bad_poly}");
    assert_eq!(cases, 800);
    assert_eq!((bad, bad_poly), (0, 0), "{}", first.unwrap_or_default());
}
