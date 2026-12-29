// Eigen 5.0.1's MatrixXf, VectorXf, MatrixXi, VectorXi and VectorXd against eigen-min's core/matrix.rs, and MatrixXd's
// transpose and adjoint against core/transpose.rs, bit for bit:
// tests/data/eigen_dynamic/gen.cpp prints every result, and this test repeats its inputs.
use eigen_min::core::matrix::{MatrixXd, MatrixXf, MatrixXi, VectorXd, VectorXf, VectorXi};
use std::collections::BTreeMap;

struct Gen(u64);
impl Gen {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        self.0
    }
    fn next_i(&mut self) -> i32 {
        (self.next() >> 40) as i32 - (1 << 23)
    }
    fn next_f(&mut self) -> f32 {
        let s = self.next();
        match (s >> 33) % 7 {
            0 => -0.0,
            1 => 0.0,
            _ => ((s >> 40) as i32 - (1 << 23)) as f32 / 1024.0,
        }
    }
    fn next_d(&mut self) -> f64 {
        let s = self.next();
        match (s >> 33) % 7 {
            0 => -0.0,
            1 => 0.0,
            _ => ((s >> 40) as i32 - (1 << 23)) as f64 / 1024.0,
        }
    }
}

fn fnv(words: impl Iterator<Item = u32>) -> String {
    let mut h: u64 = 1469598103934665603;
    for v in words {
        for i in 0..4 {
            h ^= ((v >> (8 * i)) & 0xff) as u64;
            h = h.wrapping_mul(1099511628211);
        }
    }
    format!("{h:016x}")
}
fn hash_f(data: &[f32]) -> String {
    fnv(data.iter().map(|v| v.to_bits()))
}
fn hash_i(data: &[i32]) -> String {
    fnv(data.iter().map(|v| *v as u32))
}
fn hex(v: f32) -> String {
    format!("{:08x}", v.to_bits())
}
fn hex_d(v: f64) -> String {
    format!("{:016x}", v.to_bits())
}

#[test]
fn eigen_dynamic_objects_match_the_pin() {
    let text = include_str!("data/eigen_dynamic/vectors.txt");
    let mut lines = text.lines();
    assert_eq!(lines.next(), Some("eigen_version 5.0.1"), "the vectors are Eigen 5.0.1's");
    // "<type> <operation> <n> [low high]" -> the result
    let mut want: BTreeMap<String, String> = BTreeMap::new();
    for line in lines {
        let (key, value) = line.rsplit_once(' ').unwrap();
        assert!(want.insert(key.to_string(), value.to_string()).is_none(), "{key} twice");
    }
    let mut got: BTreeMap<String, String> = BTreeMap::new();
    let mut put = |key: String, value: String| {
        assert!(got.insert(key.clone(), value).is_none(), "{key} twice");
    };
    for n in 0..=41usize {
        let mut g = Gen(1000 + n as u64);
        let (mut a, mut b) = (VectorXf::zero(n), VectorXf::zero(n));
        for i in 0..n {
            a[i] = g.next_f();
        }
        for i in 0..n {
            b.set(i, g.next_f());
        }
        put(format!("VectorXf dims {n}"), format!("{} {} {}", a.rows(), a.cols(), a.size()));
        // "dims" rows hold three values: re-key below
        put(format!("VectorXf sum {n}"), hex(a.sum()));
        if n > 0 {
            put(format!("VectorXf minCoeff {n}"), hex(a.min_coeff()));
            put(format!("VectorXf maxCoeff {n}"), hex(a.max_coeff()));
        }
        put(format!("VectorXf Zero {n}"), hash_f(VectorXf::zero(n).data()));
        put(format!("VectorXf Ones {n}"), hash_f(VectorXf::ones(n).data()));
        put(format!("VectorXf cwiseProduct {n}"), hash_f(a.cwise_product(&b).data()));
        put(format!("VectorXf cwiseAbs {n}"), hash_f(a.cwise_abs().data()));
        put(format!("VectorXf cwiseMin0 {n}"), hash_f(a.cwise_min(0.0).data()));
        put(format!("VectorXf cwiseMinNeg0 {n}"), hash_f(a.cwise_min(-0.0).data()));
        put(format!("VectorXf cwiseMin1.5 {n}"), hash_f(a.cwise_min(1.5).data()));
        assert_eq!((0..n).map(|i| a.coeff(i)).map(f32::to_bits).collect::<Vec<_>>(), a.data().iter().map(|v| v.to_bits()).collect::<Vec<_>>());

        let mut m = MatrixXf::zero(n, 3);
        for i in 0..n {
            for j in 0..3 {
                if j == 1 {
                    m.set(i, j, g.next_f());
                } else {
                    m[(i, j)] = g.next_f();
                }
            }
        }
        put(format!("MatrixXf dims {n}"), format!("{} {} {}", m.rows(), m.cols(), m.size()));
        put(format!("MatrixXf sum {n}"), hex(m.sum()));
        if n > 0 {
            put(format!("MatrixXf minCoeff {n}"), hex(m.min_coeff()));
            put(format!("MatrixXf maxCoeff {n}"), hex(m.max_coeff()));
        }
        let rows: Vec<f32> = (0..n).flat_map(|i| m.row(i)).collect();
        put(format!("MatrixXf row {n}"), hash_f(&rows));
        // row(i) = v writes what row(i) reads, and col(j) is the storage's column
        let mut m2 = MatrixXf::ones(n, 3);
        for i in 0..n {
            m2.set_row(i, &m.row(i));
        }
        assert_eq!(hash_f(m2.data()), hash_f(m.data()));
        for j in 0..3 {
            assert_eq!(hash_f(m.col(j)), hash_f(&(0..n).map(|i| m.coeff(i, j)).collect::<Vec<_>>()));
        }
        put(format!("MatrixXf Zero {n}"), hash_f(MatrixXf::zero(n, 3).data()));
        put(format!("MatrixXf Ones {n}"), hash_f(MatrixXf::ones(n, 3).data()));
        put(format!("MatrixXf cwiseMin0Abs {n}"), hash_f(m.cwise_min(0.0).cwise_abs().data()));

        let mut d = VectorXd::zero(n);
        for i in 0..n {
            d[i] = g.next_d();
        }
        put(format!("VectorXd dims {n}"), format!("{} {} {}", d.rows(), d.cols(), d.size()));
        put(format!("VectorXd sum {n}"), hex_d(d.sum()));
        if n > 0 {
            put(format!("VectorXd minCoeff {n}"), hex_d(d.min_coeff()));
            put(format!("VectorXd maxCoeff {n}"), hex_d(d.max_coeff()));
        }

        let mut vi = VectorXi::zero(n);
        for i in 0..n {
            vi[i] = g.next_i();
        }
        put(format!("VectorXi dims {n}"), format!("{} {} {}", vi.rows(), vi.cols(), vi.size()));
        put(format!("VectorXi sum {n}"), vi.sum().to_string());
        if n > 0 {
            put(format!("VectorXi minCoeff {n}"), vi.min_coeff().to_string());
            put(format!("VectorXi maxCoeff {n}"), vi.max_coeff().to_string());
        }
        let mut mi = MatrixXi::zero(n, 3);
        for i in 0..n {
            for j in 0..3 {
                mi[(i, j)] = g.next_i();
            }
        }
        put(format!("MatrixXi dims {n}"), format!("{} {} {}", mi.rows(), mi.cols(), mi.size()));
        put(format!("MatrixXi sum {n}"), mi.sum().to_string());
        if n > 0 {
            put(format!("MatrixXi minCoeff {n}"), mi.min_coeff().to_string());
            put(format!("MatrixXi maxCoeff {n}"), mi.max_coeff().to_string());
        }
        put(format!("MatrixXi Zero {n}"), hash_i(MatrixXi::zero(n, 3).data()));
        let ni = n as i32;
        for (low, high) in [(0, ni - 1), (0, 2 * ni), (5, 2), (-3, 3)] {
            put(format!("VectorXi LinSpaced {n} {low} {high}"), hash_i(VectorXi::lin_spaced(n, low, high).data()));
        }
    }
    // MatrixXd::transpose() and adjoint() (core/transpose.rs), evaluated
    for n in 0..=41usize {
        let mut g = Gen(5000 + n as u64);
        let mut c = MatrixXd::new(n, 3);
        for i in 0..n {
            for j in 0..3 {
                c.set(i, j, g.next_d());
            }
        }
        let show = |m: &MatrixXd| -> String {
            let words = (0..m.cols()).flat_map(|j| m.col(j).to_vec()).flat_map(|v| [v.to_bits() as u32, (v.to_bits() >> 32) as u32]);
            format!("{}:{}:{}", m.rows(), m.cols(), fnv(words))
        };
        put(format!("MatrixXd transpose {n}"), show(&c.transpose()));
        put(format!("MatrixXd adjoint {n}"), show(&c.adjoint()));
    }
    // the generator prints a dims row as "<type> dims <n> <rows> <cols> <size>": its key is cut at the last blank
    let mut want_fixed: BTreeMap<String, String> = BTreeMap::new();
    let mut dims: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for (key, value) in &want {
        let parts: Vec<&str> = key.split(' ').collect();
        if parts[1] == "dims" {
            let mut v: Vec<String> = parts[3..].iter().map(|s| s.to_string()).collect();
            v.push(value.clone());
            dims.insert(parts[..3].join(" "), v);
        } else {
            want_fixed.insert(key.clone(), value.clone());
        }
    }
    for (key, v) in dims {
        want_fixed.insert(key, v.join(" "));
    }
    let mut bad: Vec<String> = Vec::new();
    let mut per_type: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    for (key, w) in &want_fixed {
        let ty = key.split(' ').next().unwrap().to_string();
        let e = per_type.entry(ty).or_insert((0, 0));
        e.0 += 1;
        match got.get(key) {
            Some(g) if g == w => {}
            Some(g) => {
                e.1 += 1;
                bad.push(format!("{key}: Eigen {w}, eigen-min {g}"));
            }
            None => {
                e.1 += 1;
                bad.push(format!("{key}: not computed by the test"));
            }
        }
    }
    for key in got.keys() {
        if !want_fixed.contains_key(key) {
            bad.push(format!("{key}: not in the vectors"));
        }
    }
    let summary: Vec<String> = per_type.iter().map(|(t, (rows, differ))| format!("{t} {rows} rows ({differ} differ)")).collect();
    println!("Eigen 5.0.1 dynamic objects: {}; {} rows, {} differ", summary.join(", "), want_fixed.len(), bad.len());
    assert_eq!(want_fixed.len(), 1586);
    assert!(bad.is_empty(), "{:#?}", &bad[..bad.len().min(40)]);
}
