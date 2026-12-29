//! Eigen/src/Core/util/Meta.h: the index types.

/// `Eigen::DenseIndex` (Meta.h 75): `EIGEN_DEFAULT_DENSE_INDEX_TYPE`, which Macros.h 30-31 defines as
/// `std::ptrdiff_t`.
pub type DenseIndex = isize;
/// `Eigen::Index` (Meta.h 82), and with it `Eigen::MatrixXd::Index` (`typedef Eigen::Index Index` of every dense
/// object): `std::ptrdiff_t`, signed and of the pointer's width.
pub type Index = isize;
