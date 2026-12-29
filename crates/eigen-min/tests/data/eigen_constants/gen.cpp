// The constants, the index type and the fixed-size layouts of Eigen 5.0.1 that eigen-min's core/util and its
// vector and matrix types stand for (Eigen/src/Core/util/Constants.h, Meta.h).
//   c++ -std=c++17 $(pkg-config --cflags eigen3) gen.cpp -o gen && ./gen > vectors.txt
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <cstdio>
#include <type_traits>
#define C(x) std::printf(#x " %lld\n", (long long) (Eigen::x))
#define L(name, ...)                                                \
    std::printf("sizeof_" name " %zu\n", sizeof(__VA_ARGS__));      \
    std::printf("alignof_" name " %zu\n", alignof(__VA_ARGS__))
int main()
{
    std::printf("eigen_version %d.%d.%d\n", EIGEN_MAJOR_VERSION, EIGEN_MINOR_VERSION, EIGEN_PATCH_VERSION);
    C(Dynamic);
    C(ColMajor); C(RowMajor); C(AutoAlign); C(DontAlign);
    C(Isometry); C(Affine); C(AffineCompact); C(Projective);
    C(ComputeFullU); C(ComputeThinU); C(ComputeFullV); C(ComputeThinV);
    std::printf("sizeof_Index %zu\n", sizeof(Eigen::Index));
    std::printf("Index_is_signed %d\n", std::is_signed<Eigen::Index>::value ? 1 : 0);
    std::printf("sizeof_DenseIndex %zu\n", sizeof(Eigen::DenseIndex));
    std::printf("DenseIndex_is_signed %d\n", std::is_signed<Eigen::DenseIndex>::value ? 1 : 0);
    std::printf("sizeof_MatrixXd_Index %zu\n", sizeof(Eigen::MatrixXd::Index));
    std::printf("MatrixXd_Index_is_Index %d\n", std::is_same<Eigen::MatrixXd::Index, Eigen::Index>::value ? 1 : 0);
    L("Vector3d", Eigen::Vector3d);
    L("Matrix3d", Eigen::Matrix3d);
    // Point.hpp's Vec3d and Matrix3d: the same types with DontAlign
    L("Vec3d_DontAlign", Eigen::Matrix<double, 3, 1, Eigen::DontAlign>);
    L("Matrix3d_DontAlign", Eigen::Matrix<double, 3, 3, Eigen::DontAlign>);
    L("Matrix4d_DontAlign", Eigen::Matrix<double, 4, 4, Eigen::DontAlign>);
    return 0;
}
