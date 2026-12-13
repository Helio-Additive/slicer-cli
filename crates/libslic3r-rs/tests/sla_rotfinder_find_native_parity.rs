//! SLA/Rotfinder.cpp's rotation searches against the pin's own translation unit (tests/data/sla_rotfinder_find/gen.cpp):
//! - `M` `find_best_misalignment_rotation` (327-353): `RotfinderBoilerplate<1000>` (`get_mesh_to_rotate`, `statusfn`,
//!   the stop question) and `opt::AlgBruteForce` maximizing `get_misalginment_score` over [-PI, PI]^2;
//! - `Z` `find_min_z_height_rotation` (432-474): the faces of the 3D convex hull turned down, `find_min_score` over
//!   `bounding_box_with_tr`, `stopcond`.
//! The rotation bit for bit, and how often the status callback was asked for progress and for "stop" (for `M` also
//! the sum of the progress values). Neither function runs an NLopt entry.
use slicer::geometry::geometry::Vec3d;
use slicer::model::{Model, ModelMesh, ModelVolumeType};
use slicer::normal_utils::indexed_triangle_set;
use slicer::sla::rotfinder::{find_best_misalignment_rotation, find_min_z_height_rotation, RotOptimizeParams};
use slicer::triangle_mesh::{Vec3f, Vec3i};
use std::io::Read;
use std::sync::atomic::{AtomicI64, Ordering};
use std::sync::Arc;

fn f(hex: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(hex, 16).unwrap())
}
fn d(hex: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(hex, 16).unwrap())
}

#[test]
fn sla_rotfinder_find_matches_the_pin() {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sla_rotfinder_find/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    let (mut nm, mut nz, mut bad_m, mut bad_z, mut stopped, mut uninit) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ln, line) in text.lines().enumerate() {
        let (lhs, rhs) = line.split_once(" =").expect("=");
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let kind = t[0];
        let acc = f(t[1]);
        let stop_after: i64 = t[2].parse().unwrap();
        let v3 = |k: usize| Vec3d::new(d(t[k]), d(t[k + 1]), d(t[k + 2]));
        let (offset, rotation, scale, mirror) = (v3(3), v3(6), v3(9), v3(12));
        let (nv, nf): (usize, usize) = (t[15].parse().unwrap(), t[16].parse().unwrap());
        let mut its = indexed_triangle_set::default();
        let mut k = 17;
        for _ in 0..nv {
            its.vertices.push(Vec3f::new(f(t[k]), f(t[k + 1]), f(t[k + 2])));
            k += 3;
        }
        for _ in 0..nf {
            its.indices.push(Vec3i::new(t[k].parse().unwrap(), t[k + 1].parse().unwrap(), t[k + 2].parse().unwrap()));
            k += 3;
        }
        assert_eq!(k, t.len(), "line {}", ln + 1);

        // gen.cpp `one`
        let mut model = Model::new();
        let o = model.add_object_new();
        o.add_volume_mesh(ModelMesh::from_its(its), ModelVolumeType::ModelPart, true);
        let i = o.add_instance();
        i.set_offset(&offset);
        i.set_rotation(&rotation);
        i.set_scaling_factor(&scale);
        i.set_mirror(&mirror);
        let (nstatus, nstop, sum) = (Arc::new(AtomicI64::new(0)), Arc::new(AtomicI64::new(0)), Arc::new(AtomicI64::new(0)));
        let mut params = RotOptimizeParams::default();
        {
            let (nstatus, nstop, sum) = (nstatus.clone(), nstop.clone(), sum.clone());
            params.accuracy(acc).statucb(Arc::new(move |v: i32| {
                if v == -1 {
                    nstop.fetch_add(1, Ordering::SeqCst);
                    return !(stop_after >= 0 && nstatus.load(Ordering::SeqCst) >= stop_after);
                }
                nstatus.fetch_add(1, Ordering::SeqCst);
                sum.fetch_add(v as i64, Ordering::SeqCst);
                true
            }));
        }
        if stop_after >= 0 {
            stopped += 1;
        }
        let o = &model.objects[0];
        let (r, got) = match kind {
            "M" => {
                nm += 1;
                let r = find_best_misalignment_rotation(o, &params);
                (r, format!(" {:016x} {:016x} {} {} {}", r.x.to_bits(), r.y.to_bits(), nstatus.load(Ordering::SeqCst), nstop.load(Ordering::SeqCst), sum.load(Ordering::SeqCst)))
            }
            "Z" => {
                nz += 1;
                let r = find_min_z_height_rotation(o, &params);
                (r, format!(" {:016x} {:016x} {} {}", r.x.to_bits(), r.y.to_bits(), nstatus.load(Ordering::SeqCst), nstop.load(Ordering::SeqCst)))
            }
            other => panic!("line kind {other}"),
        };
        let _ = r;
        // A search stopped before its first evaluation: the pin returns `result.optimum` as opt::Result declares it,
        // without an initializer (Optimizer.hpp), i.e. whatever the stack held. Only the counts are compared there.
        let (got, rhs) = if kind == "M" && rhs.split_ascii_whitespace().nth(2) == Some("0") {
            uninit += 1;
            let tail = |s: &str| s.split_ascii_whitespace().skip(2).collect::<Vec<_>>().join(" ");
            (tail(&got), tail(rhs))
        } else {
            (got, rhs.to_string())
        };
        if got != rhs {
            if kind == "M" {
                bad_m += 1;
            } else {
                bad_z += 1;
            }
            let note = format!("line {} {kind} (accuracy {acc}, stop_after {stop_after}, {nv} vertices): got{got} want{rhs}", ln + 1);
            if std::env::var_os("ROTFIND_DEBUG").is_some() {
                eprintln!("DIFF {note}");
            }
            first.get_or_insert(note);
        }
    }
    eprintln!("sla rotfinder find: M {nm}: {bad_m} differ ({uninit} stopped before the first evaluation: counts only); Z {nz}: {bad_z} differ ({stopped} rows with a stop answer)");
    assert_eq!((nm, nz, uninit), (60, 240, 1));
    assert_eq!((bad_m, bad_z), (0, 0), "{}", first.unwrap_or_default());
}
