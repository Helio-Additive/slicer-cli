//! SLA/Rotfinder.cpp's rotation searches against the pin's own translation unit (tests/data/sla_rotfinder_find/gen.cpp):
//! - `M` `find_best_misalignment_rotation` (327-353): `RotfinderBoilerplate<1000>` (`get_mesh_to_rotate`, `statusfn`,
//!   the stop question) and `opt::AlgBruteForce` maximizing `get_misalginment_score` over [-PI, PI]^2;
//! - `Z` `find_min_z_height_rotation` (432-474): the faces of the 3D convex hull turned down, `find_min_score` over
//!   `bounding_box_with_tr`, `stopcond`.
//! The rotation bit for bit, and how often the status callback was asked for progress and for "stop" (for `M` also
//! the sum of the progress values). Neither function runs an NLopt entry.
use libslic3r::geometry::geometry::Vec3d;
use libslic3r::model::{Model, ModelMesh, ModelVolumeType};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::sla::rotfinder::{find_best_misalignment_rotation, find_min_z_height_rotation, RotOptimizeParams};
use libslic3r::triangle_mesh::{Vec3f, Vec3i};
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
        // the R1053 rows (L F S U N B1 B2 B3) have their own tests below
        if !(line.starts_with("M ") || line.starts_with("Z ")) {
            continue;
        }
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

// ---- R1053 rows ----------------------------------------------------------------------------------------------------
use libslic3r::config::{ConfigOptionBool, ConfigOptionFloat, ConfigOptionInt};
use libslic3r::optimize::bruteforce_optimizer::BruteForceOptimizer;
use libslic3r::optimize::optimizer::{Bound, Optimizer, StopCriteria};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::sla::rotfinder::{
    bounding_box_with_tr, find_ground_level, find_least_supports_rotation, find_min_score, get_misalginment_score, get_supportedness_onfloor_score,
    get_supportedness_score, get_supportedness_score_of_mesh, get_transformed_triangle, is_on_floor, sla_print_object_config_apply,
    sla_print_object_config_defaults, sum_score, to_transform3f, Facestats,
};

fn vectors() -> String {
    let file = std::fs::File::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/sla_rotfinder_find/vectors.txt.gz")).expect("vectors");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}
fn hf(v: f32) -> String {
    format!("{:08x}", v.to_bits())
}
fn hd(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}
/// `<nv nf, vertices, faces>` from token `k` on: the mesh and the index of the token after it.
fn mesh_at(t: &[&str], mut k: usize) -> (indexed_triangle_set, usize) {
    let (nv, nf): (usize, usize) = (t[k].parse().unwrap(), t[k + 1].parse().unwrap());
    k += 2;
    let mut its = indexed_triangle_set::default();
    for _ in 0..nv {
        its.vertices.push(Vec3f::new(f(t[k]), f(t[k + 1]), f(t[k + 2])));
        k += 3;
    }
    for _ in 0..nf {
        its.indices.push(Vec3i::new(t[k].parse().unwrap(), t[k + 1].parse().unwrap(), t[k + 2].parse().unwrap()));
        k += 3;
    }
    (its, k)
}

/// L: `find_least_supports_rotation` (Rotfinder.cpp 355-413); F: `is_on_floor` (196-203).
#[test]
fn sla_rotfinder_least_supports_matches_the_pin() {
    let text = vectors();
    let (mut nl, mut nfl, mut bad_l, mut bad_f, mut threw, mut on_floor, mut off_floor, mut stopped) = (0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize, 0usize);
    let mut uninit = 0usize;
    let mut first: Option<String> = None;
    for (ln, line) in text.lines().enumerate() {
        let Some((lhs, rhs)) = line.split_once(" =") else { continue };
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let want: Vec<&str> = rhs.split_ascii_whitespace().collect();
        if t[0] == "F" {
            nfl += 1;
            let mut cfg = sla_print_object_config_defaults();
            cfg.set_key_value("support_object_elevation", Box::new(ConfigOptionFloat::with_value(d(t[1]))));
            cfg.set_key_value("pad_around_object", Box::new(ConfigOptionBool::with_value(t[2] != "0")));
            let got = if is_on_floor(&cfg) { "1" } else { "0" };
            if got != want[0] {
                bad_f += 1;
                first.get_or_insert(format!("line {} F: got {got} want {}", ln + 1, want[0]));
            }
            continue;
        }
        if t[0] != "L" {
            continue;
        }
        nl += 1;
        let acc = f(t[1]);
        let stop_after: i64 = t[2].parse().unwrap();
        let v3 = |k: usize| Vec3d::new(d(t[k]), d(t[k + 1]), d(t[k + 2]));
        let (offset, rotation, scale, mirror) = (v3(3), v3(6), v3(9), v3(12));
        let (its, k) = mesh_at(&t, 15);
        let pk: usize = t[k].parse().unwrap();
        let pelev = d(t[k + 1]);
        let ppad = t[k + 2] != "0";
        let ok: usize = t[k + 3].parse().unwrap();
        let oelev = d(t[k + 4]);
        let opad = t[k + 5] != "0";
        assert_eq!(k + 6, t.len(), "line {}", ln + 1);

        let mut model = Model::new();
        let o = model.add_object_new();
        o.add_volume_mesh(ModelMesh::from_its(its), ModelVolumeType::ModelPart, true);
        let i = o.add_instance();
        i.set_offset(&offset);
        i.set_rotation(&rotation);
        i.set_scaling_factor(&scale);
        i.set_mirror(&mirror);
        let mut pc = DynamicPrintConfig::default();
        if pk == 1 || pk == 3 || pk == 4 {
            pc.set_key_value("support_object_elevation", Box::new(ConfigOptionFloat::with_value(pelev)));
        }
        if pk == 2 {
            pc.set_key_value("pad_around_object", Box::new(ConfigOptionBool::with_value(ppad)));
        }
        if pk == 4 {
            pc.set_key_value("pad_around_object", Box::new(ConfigOptionBool::with_value(false)));
        }
        if pk == 3 {
            pc.set_key_value("wall_loops", Box::new(ConfigOptionInt::with_value(3)));
        }
        let o = &mut model.objects[0];
        match ok {
            1 => drop(o.config.set_key_value("support_object_elevation", Box::new(ConfigOptionFloat::with_value(oelev)))),
            2 => drop(o.config.set_key_value("pad_around_object", Box::new(ConfigOptionBool::with_value(opad)))),
            3 => drop(o.config.set_key_value("wall_loops", Box::new(ConfigOptionInt::with_value(2)))),
            4 => drop(o.config.set_key_value("layer_height", Box::new(ConfigOptionFloat::with_value(0.05)))),
            _ => {}
        }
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
        if pk != 0 {
            params.print_config(Some(&pc));
        }
        if stop_after >= 0 {
            stopped += 1;
        }
        let o = &model.objects[0];
        // the branch, as the generator computes it: the class's defaults, the print's keys, the object's keys
        let floor = (|| {
            let mut pocfg = sla_print_object_config_defaults();
            if pk != 0 {
                sla_print_object_config_apply(&mut pocfg, &pc, true).ok()?;
            }
            sla_print_object_config_apply(&mut pocfg, o.config.get(), false).ok()?;
            Some(is_on_floor(&pocfg))
        })();
        let got: Vec<String> = match find_least_supports_rotation(o, &params) {
            Err(_) => vec!["E".to_string()],
            Ok(r) => {
                let mut g = vec![
                    match floor {
                        Some(true) => "1".to_string(),
                        Some(false) => "0".to_string(),
                        None => "-1".to_string(),
                    },
                    hd(r.x),
                    hd(r.y),
                    nstatus.load(Ordering::SeqCst).to_string(),
                    nstop.load(Ordering::SeqCst).to_string(),
                ];
                // on the floor the objective runs in a parallel loop and the pin's `++status` is not atomic:
                // the progress values (their sum) are compared off the floor only
                if floor == Some(false) {
                    g.push(sum.load(Ordering::SeqCst).to_string());
                }
                g
            }
        };
        match want[0] {
            "E" => threw += 1,
            "1" => on_floor += 1,
            _ => off_floor += 1,
        }
        let want: Vec<&str> = if want[0] == "1" { want[..5].to_vec() } else { want };
        let mut got: Vec<&str> = got.iter().map(String::as_str).collect();
        let mut want = want;
        // off the floor and stopped before the first evaluation: the pin returns an `opt::Result` nothing wrote to
        // (BruteforceOptimizer.hpp 124: no initializer), so the rotation is whatever the stack held: counts only
        if want[0] == "0" && want[3] == "0" && got.len() == want.len() {
            uninit += 1;
            got.drain(1..3);
            want.drain(1..3);
        }
        if got != want {
            bad_l += 1;
            let note = format!("line {} L (accuracy {acc}, stop_after {stop_after}, pk {pk}, ok {ok}): got {got:?} want {want:?}", ln + 1);
            if std::env::var_os("ROTFIND_DEBUG").is_some() {
                eprintln!("DIFF {note}");
            }
            first.get_or_insert(note);
        }
    }
    eprintln!("sla rotfinder least supports: L {nl}: {bad_l} differ ({on_floor} on the floor, {off_floor} off it, {threw} throw, {stopped} with a stop answer, {uninit} stopped before the first evaluation off the floor: counts only); F {nfl}: {bad_f} differ");
    assert_eq!((nl, nfl, uninit), (150, 40, 3));
    assert!(on_floor > 0 && off_floor > 0 && threw > 0);
    assert_eq!((bad_l, bad_f), (0, 0), "{}", first.unwrap_or_default());
}

/// S: the scores of a mesh under a rotation; U: `sum_score`; N: `find_min_score`.
#[test]
fn sla_rotfinder_scores_match_the_pin() {
    let text = vectors();
    let (mut ns, mut nu, mut nn, mut bad_u, mut bad_n) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let mut bad_s: std::collections::BTreeMap<&'static str, usize> = Default::default();
    let mut checked_s: std::collections::BTreeMap<&'static str, usize> = Default::default();
    let mut first: Option<String> = None;
    for (ln, line) in text.lines().enumerate() {
        let Some((lhs, rhs)) = line.split_once(" =") else { continue };
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let want: Vec<&str> = rhs.split_ascii_whitespace().collect();
        match t[0] {
            "S" => {
                ns += 1;
                let threads: usize = t[1].parse().unwrap();
                let rot = [d(t[2]), d(t[3])];
                let (its, k) = mesh_at(&t, 4);
                assert_eq!(k, t.len(), "line {}", ln + 1);
                let tr = to_transform3f(&rot);
                let mut got: Vec<(&'static str, String)> = Vec::new();
                got.push(("get_misalginment_score", hd(get_misalginment_score(&its, &tr))));
                got.push(("get_supportedness_score(mesh)", hd(get_supportedness_score_of_mesh::get_supportedness_score(&its, &tr))));
                got.push(("find_ground_level", hf(find_ground_level(&its, &tr, threads))));
                got.push(("get_supportedness_onfloor_score", hf(get_supportedness_onfloor_score(&its, &tr))));
                let bb = bounding_box_with_tr(&its, &tr);
                got.push(("bounding_box_with_tr", if bb.defined { "1" } else { "0" }.to_string()));
                for v in [bb.min.x, bb.min.y, bb.min.z, bb.max.x, bb.max.y, bb.max.z] {
                    got.push(("bounding_box_with_tr", hd(v)));
                }
                for fi in 0..its.indices.len().min(6) {
                    let tri = get_transformed_triangle(&its, &tr, fi);
                    for v in &tri {
                        for a in 0..3 {
                            got.push(("get_transformed_triangle", hf(v[a])));
                        }
                    }
                    let fc = Facestats::new(&tri);
                    for a in 0..3 {
                        got.push(("Facestats", hf(fc.normal[a])));
                    }
                    got.push(("Facestats", hd(fc.area)));
                    got.push(("get_supportedness_score(fc)", hd(get_supportedness_score(&fc))));
                }
                assert_eq!(got.len(), want.len(), "line {}", ln + 1);
                for ((name, g), w) in got.iter().zip(&want) {
                    *checked_s.entry(name).or_default() += 1;
                    if g != w {
                        *bad_s.entry(name).or_default() += 1;
                        let note = format!("line {} S {name} ({} vertices, rot {rot:?}, threads {threads}): got {g} want {w}", ln + 1, its.vertices.len());
                        if std::env::var_os("ROTFIND_DEBUG").is_some() {
                            eprintln!("DIFF {note}");
                        }
                        first.get_or_insert(note);
                    }
                }
            }
            "U" => {
                nu += 1;
                let (n, threads): (usize, usize) = (t[1].parse().unwrap(), t[2].parse().unwrap());
                let seed = u64::from_str_radix(t[3], 16).unwrap();
                let s: i64 = sum_score(|i: usize| ((seed ^ (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)) >> 34) as i64 - (1i64 << 28), n, threads);
                if s.to_string() != want[0] {
                    bad_u += 1;
                    first.get_or_insert(format!("line {} U (n {n}, threads {threads}): got {s} want {}", ln + 1, want[0]));
                }
            }
            "N" => {
                nn += 1;
                let stop = t[1] != "0";
                let k: usize = t[2].parse().unwrap();
                let table: Vec<f64> = t[3..].iter().map(|s| d(s)).collect();
                assert_eq!(table.len(), k, "line {}", ln + 1);
                let inputs: Vec<[f64; 2]> = (0..k).map(|j| [j as f64, j as f64 / 2. - 3.]).collect();
                let (ncalls, nstop) = (AtomicI64::new(0), AtomicI64::new(0));
                let r = find_min_score::<2, _, _>(
                    |rot: &[f64; 2]| {
                        ncalls.fetch_add(1, Ordering::SeqCst);
                        table[rot[0] as usize]
                    },
                    &inputs,
                    || {
                        nstop.fetch_add(1, Ordering::SeqCst);
                        stop
                    },
                );
                let got = vec![hd(r[0]), hd(r[1]), ncalls.load(Ordering::SeqCst).to_string(), nstop.load(Ordering::SeqCst).to_string()];
                if got.iter().map(String::as_str).collect::<Vec<_>>() != want {
                    bad_n += 1;
                    first.get_or_insert(format!("line {} N (stop {stop}, k {k}): got {got:?} want {want:?}", ln + 1));
                }
            }
            _ => {}
        }
    }
    eprintln!("sla rotfinder scores: S {ns}: differ {bad_s:?} of {checked_s:?}; U {nu}: {bad_u} differ; N {nn}: {bad_n} differ");
    assert_eq!((ns, nu, nn), (400, 60, 200));
    assert!(bad_s.is_empty() && bad_u == 0 && bad_n == 0, "{}", first.unwrap_or_default());
}

/// One B row: `opt::Optimizer<opt::AlgBruteForce>` (BruteforceOptimizer.hpp) in N dimensions. Returns what differs.
fn brute_row<const N: usize>(t: &[&str], want: &[&str]) -> Option<String> {
    let to_min = t[1] != "0";
    let gridsz: usize = t[2].parse().unwrap();
    let (max_iter, absd, reld) = (d(t[3]), d(t[4]), d(t[5]));
    let stop_after: i64 = t[6].parse().unwrap();
    let bounds: [Bound; N] = std::array::from_fn(|i| Bound::new(d(t[7 + 2 * i]), d(t[8 + 2 * i])));
    let ctr: [f64; N] = std::array::from_fn(|i| d(t[7 + 2 * N + i]));
    assert_eq!(t.len(), 7 + 3 * N);
    let ncalls = Arc::new(AtomicI64::new(0));
    let mut stc = StopCriteria::new();
    stc.max_iterations(max_iter);
    {
        let ncalls = ncalls.clone();
        stc.set_stop_condition(move || stop_after >= 0 && ncalls.load(Ordering::SeqCst) >= stop_after);
    }
    if !absd.is_nan() {
        stc.abs_score_diff(absd);
    }
    if !reld.is_nan() {
        stc.rel_score_diff(reld);
    }
    let mut solver = BruteForceOptimizer::new(stc, gridsz);
    if to_min {
        Optimizer::<N>::to_min(&mut solver);
    } else {
        Optimizer::<N>::to_max(&mut solver);
    }
    let init = [0.0f64; N];
    let result = Optimizer::<N>::optimize(
        &mut solver,
        |x: &[f64; N]| {
            ncalls.fetch_add(1, Ordering::SeqCst);
            let mut s = 0.;
            for i in 0..N {
                s += (x[i] - ctr[i]).abs();
            }
            s
        },
        &init,
        &bounds,
    );
    let n = ncalls.load(Ordering::SeqCst);
    let mut got = vec![n.to_string(), hd(result.score)];
    if n > 0 {
        got.extend(result.optimum.iter().map(|v| hd(*v)));
    }
    if got.iter().map(String::as_str).collect::<Vec<_>>() != want {
        return Some(format!("B{N} (to_min {to_min}, gridsz {gridsz}, max_iter {max_iter}, abs {absd}, rel {reld}, stop_after {stop_after}): got {got:?} want {want:?}"));
    }
    None
}

/// B1 / B2 / B3: `opt::Optimizer<opt::AlgBruteForce>::optimize` on a grid in one, two and three dimensions.
#[test]
fn bruteforce_optimizer_matches_the_pin() {
    let text = vectors();
    let (mut n, mut bad) = ([0usize; 3], [0usize; 3]);
    let mut first: Option<String> = None;
    for (ln, line) in text.lines().enumerate() {
        let Some((lhs, rhs)) = line.split_once(" =") else { continue };
        let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
        let want: Vec<&str> = rhs.split_ascii_whitespace().collect();
        let (dim, diff) = match t[0] {
            "B1" => (0, brute_row::<1>(&t, &want)),
            "B2" => (1, brute_row::<2>(&t, &want)),
            "B3" => (2, brute_row::<3>(&t, &want)),
            _ => continue,
        };
        n[dim] += 1;
        if let Some(diff) = diff {
            bad[dim] += 1;
            let note = format!("line {} {diff}", ln + 1);
            if std::env::var_os("ROTFIND_DEBUG").is_some() {
                eprintln!("DIFF {note}");
            }
            first.get_or_insert(note);
        }
    }
    eprintln!("bruteforce optimizer: B1 {}: {} differ; B2 {}: {} differ; B3 {}: {} differ", n[0], bad[0], n[1], bad[1], n[2], bad[2]);
    assert_eq!(n, [200, 300, 200]);
    assert_eq!(bad, [0, 0, 0], "{}", first.unwrap_or_default());
}
