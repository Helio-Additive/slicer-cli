//! R1054: Eigen 5.0.1's constants (Eigen/src/Core/util/Constants.h: `Dynamic`, `enum StorageOptions`,
//! `enum TransformTraits`, the SVD's `DecompositionOptions`), its index type (Meta.h 75-82) and the layouts of the
//! fixed-size vectors and matrices libslic3r names, against `eigen_min::core::util` and eigen-min's array types.
//! Vectors: tests/data/eigen_constants/gen.cpp, built against the Eigen headers alone. The sizes are those of a
//! 64-bit target, the only kind the engine is built for.
use eigen_min::core::matrix::Matrix3d;
use eigen_min::core::util::constants as c;
use eigen_min::core::util::meta::{DenseIndex, Index};
use eigen_min::scalar::{M4, V3};
use std::mem::{align_of, size_of};

fn value_of(name: &str) -> Option<i64> {
    Some(match name {
        "Dynamic" => c::DYNAMIC as i64,
        "ColMajor" => c::COL_MAJOR as i64,
        "RowMajor" => c::ROW_MAJOR as i64,
        "AutoAlign" => c::AUTO_ALIGN as i64,
        "DontAlign" => c::DONT_ALIGN as i64,
        "Isometry" => c::ISOMETRY as i64,
        "Affine" => c::AFFINE as i64,
        "AffineCompact" => c::AFFINE_COMPACT as i64,
        "Projective" => c::PROJECTIVE as i64,
        "ComputeFullU" => c::COMPUTE_FULL_U as i64,
        "ComputeThinU" => c::COMPUTE_THIN_U as i64,
        "ComputeFullV" => c::COMPUTE_FULL_V as i64,
        "ComputeThinV" => c::COMPUTE_THIN_V as i64,
        "sizeof_Index" => size_of::<Index>() as i64,
        "Index_is_signed" => (Index::MIN < 0) as i64,
        "sizeof_DenseIndex" => size_of::<DenseIndex>() as i64,
        "DenseIndex_is_signed" => (DenseIndex::MIN < 0) as i64,
        // `Eigen::MatrixXd::Index` is `Eigen::Index`: the port has the one type for both.
        "sizeof_MatrixXd_Index" => size_of::<Index>() as i64,
        "MatrixXd_Index_is_Index" => 1,
        "sizeof_Vector3d" | "sizeof_Vec3d_DontAlign" => size_of::<V3>() as i64,
        "alignof_Vector3d" | "alignof_Vec3d_DontAlign" => align_of::<V3>() as i64,
        "sizeof_Matrix3d" | "sizeof_Matrix3d_DontAlign" => size_of::<Matrix3d>() as i64,
        "alignof_Matrix3d" | "alignof_Matrix3d_DontAlign" => align_of::<Matrix3d>() as i64,
        "sizeof_Matrix4d_DontAlign" => size_of::<M4>() as i64,
        "alignof_Matrix4d_DontAlign" => align_of::<M4>() as i64,
        _ => return None,
    })
}

#[test]
fn eigen_constants_match_the_pin() {
    let text = include_str!("data/eigen_constants/vectors.txt");
    let (mut constants, mut layouts) = (0usize, 0usize);
    let mut bad: Vec<String> = Vec::new();
    let mut version = "";
    for line in text.lines() {
        let mut it = line.split_whitespace();
        let (name, value) = (it.next().unwrap(), it.next().unwrap());
        if name == "eigen_version" {
            version = value;
            continue;
        }
        let want: i64 = value.parse().unwrap();
        match value_of(name) {
            Some(got) if got == want => {}
            Some(got) => bad.push(format!("{name}: Eigen {want}, eigen-min {got}")),
            None => bad.push(format!("{name}: no counterpart in eigen-min")),
        }
        if name.starts_with("sizeof_") || name.starts_with("alignof_") || name.contains("_is_") {
            layouts += 1;
        } else {
            constants += 1;
        }
    }
    assert_eq!(version, "5.0.1", "the vectors are Eigen 5.0.1's");
    println!("Eigen {version}: constants {constants}, index and layout rows {layouts}: {} differ", bad.len());
    assert_eq!((constants, layouts), (13, 16));
    assert!(bad.is_empty(), "{bad:#?}");
}
