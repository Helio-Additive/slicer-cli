//! CGAL 5.4's `SDF_calculation::calculate_sdf_value_of_facet` / `calculate_sdf_value_of_point`:
//! the segments of every facet's cone (centroid, inward unit normal, the plane's two base
//! vectors, one segment of the tree's diagonal per disk sample) against the segments CGAL's own
//! function casts (tests/data/sdf_cone/gen.cpp records them through the traits), bit for bit.
//! The casting itself is not compared here: the test's `cast` records the segment and reports no
//! intersection.

use std::io::Read;

use cgal_min::surface_mesh::{Point_3, SM_Face_index, Surface_mesh};
use cgal_min::surface_mesh_segmentation::internal::disk_samplers::vogel_disk_sampling;
use cgal_min::surface_mesh_segmentation::internal::sdf_calculation::calculate_sdf_value_of_facet;

fn hexf(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).expect("hex"))
}

#[test]
fn sdf_cone_native_parity() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sdf_cone/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut lines = text.lines();
    let (mut n_meshes, mut n_facets, mut n_segments, mut n_none, mut n_sincos, mut n_default) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    while let Some(line) = lines.next() {
        let t: Vec<&str> = line.split(' ').collect();
        assert_eq!(t[0], "M");
        let nv: usize = t[1].parse().unwrap();
        let nf: usize = t[2].parse().unwrap();
        let mut mesh = Surface_mesh::new();
        let vs: Vec<_> = (0..nv).map(|k| mesh.add_vertex([hexf(t[3 + 3 * k]), hexf(t[4 + 3 * k]), hexf(t[5 + 3 * k])])).collect();
        let o = 3 + 3 * nv;
        let fs: Vec<SM_Face_index> = (0..nf).map(|k| mesh.add_face(vs[t[o + 3 * k].parse::<usize>().unwrap()], vs[t[o + 3 * k + 1].parse::<usize>().unwrap()], vs[t[o + 3 * k + 2].parse::<usize>().unwrap()])).collect();
        let o = o + 3 * nf;
        let cone_angle = hexf(t[o]);
        let number_of_rays: usize = t[o + 1].parse().unwrap();
        let max_diagonal = hexf(t[o + 2]);
        // cos and sin of half the clamped angle: the pin's build makes ONE call of the two
        // (clang's sincos merge; `__sincos_stret` on macOS), whose sine is one ulp away from
        // `sin`'s for a few angles. The port calls `cos` and `sin`; a mesh whose multipliers
        // differ from the generator's is counted and not compared. The default angle, the only
        // one libslic3r passes (`CGAL::sdf_values(mesh, map)`), must agree.
        let half = cgal_min::surface_mesh_segmentation::internal::disk_samplers::CGAL_PI.min(0.0f64.max(cone_angle)) / 2.0;
        let same_multipliers = half.cos().to_bits() == hexf(t[o + 3]).to_bits() && half.sin().to_bits() == hexf(t[o + 4]).to_bits();
        let default_angle = 2.0 / 3.0 * cgal_min::surface_mesh_segmentation::internal::disk_samplers::CGAL_PI;
        if cone_angle == default_angle {
            n_default += 1;
            assert!(same_multipliers, "the default cone angle's multipliers");
        }
        let o = o + 2;
        // Default_sampler: Vogel_disk_sampling<Tuple> (uniform = false), SDF_calculation.h 97-98
        let mut disk_samples = Vec::new();
        vogel_disk_sampling(false, number_of_rays, &mut disk_samples);
        assert_eq!(disk_samples.len(), number_of_rays);
        for (k, d) in disk_samples.iter().enumerate() {
            let want = (hexf(t[o + 3 + 3 * k]), hexf(t[o + 4 + 3 * k]), hexf(t[o + 5 + 3 * k]));
            assert_eq!((d.0.to_bits(), d.1.to_bits(), d.2.to_bits()), (want.0.to_bits(), want.1.to_bits(), want.2.to_bits()), "mesh {n_meshes}: disk sample {k} of {number_of_rays}");
        }
        for (fi, &f) in fs.iter().enumerate() {
            let fl = lines.next().expect("facet line");
            if !same_multipliers {
                continue;
            }
            let ft: Vec<&str> = fl.split(' ').collect();
            assert_eq!(ft[0], "F");
            assert_eq!(ft[1].parse::<usize>().unwrap(), fi);
            let count: usize = ft[2].parse().unwrap();
            let mut got: Vec<String> = Vec::new();
            let mut n = 0usize;
            let mut cast = |source: &Point_3, target: &Point_3, accept_if_acute: bool| {
                assert!(accept_if_acute);
                for c in source.iter().chain(target.iter()) {
                    got.push(format!("{:x}", c.to_bits()));
                }
                n += 1;
                (false, false, 0.0, f)
            };
            let value = calculate_sdf_value_of_facet(&mesh, f, &mut cast, cone_angle, true, &disk_samples, max_diagonal);
            assert!(value.is_none());
            assert_eq!(n, count, "mesh {n_meshes} facet {fi}: segment count");
            if let Some(k) = (0..got.len()).find(|&k| got[k] != ft[3 + k]) {
                panic!("mesh {n_meshes} facet {fi}: segment {} coordinate {} is {} in the port, {} in CGAL", k / 6, k % 6, got[k], ft[3 + k]);
            }
            n_segments += n;
            n_facets += 1;
            if count == 0 {
                n_none += 1;
            }
        }
        if !same_multipliers {
            n_sincos += 1;
        }
        n_meshes += 1;
    }
    eprintln!("sdf_cone_native_parity: {n_meshes} meshes ({n_default} at the default angle; {n_sincos} not compared: the build's merged sincos differs from cos and sin), {n_facets} facets ({n_none} without a cone), {n_segments} segments, all equal");
    assert_eq!(n_meshes, 400);
    assert_eq!(n_sincos, 1);
    assert!(n_default > 200);
    assert!(n_none > 0 && n_segments > 20000);
}

/// `SDF_calculation`'s constructor: the tree of the faces that are not collinear and the diagonal
/// of its box, against the `max_diagonal` of CGAL's object for every mesh of the vectors.
#[test]
fn sdf_max_diagonal_native_parity() {
    use cgal_min::surface_mesh_segmentation::internal::sdf_calculation::SDF_calculation;
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sdf_cone/vectors.txt.gz");
    let mut text = String::new();
    flate2::read::GzDecoder::new(std::fs::File::open(path).expect("vectors")).read_to_string(&mut text).expect("gunzip");
    let mut n_meshes = 0usize;
    for line in text.lines().filter(|l| l.starts_with("M ")) {
        let t: Vec<&str> = line.split(' ').collect();
        let nv: usize = t[1].parse().unwrap();
        let nf: usize = t[2].parse().unwrap();
        let mut mesh = Surface_mesh::new();
        let vs: Vec<_> = (0..nv).map(|k| mesh.add_vertex([hexf(t[3 + 3 * k]), hexf(t[4 + 3 * k]), hexf(t[5 + 3 * k])])).collect();
        let o = 3 + 3 * nv;
        for k in 0..nf {
            mesh.add_face(vs[t[o + 3 * k].parse::<usize>().unwrap()], vs[t[o + 3 * k + 1].parse::<usize>().unwrap()], vs[t[o + 3 * k + 2].parse::<usize>().unwrap()]);
        }
        let o = o + 3 * nf;
        let sdf = SDF_calculation::new(&mesh, false, true);
        assert!(sdf.use_diagonal);
        assert_eq!(format!("{:x}", sdf.max_diagonal.to_bits()), t[o + 2], "mesh {n_meshes}: max_diagonal");
        n_meshes += 1;
    }
    eprintln!("sdf_max_diagonal_native_parity: {n_meshes} meshes, all equal");
    assert_eq!(n_meshes, 400);
}
