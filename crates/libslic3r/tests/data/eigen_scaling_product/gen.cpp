// Generator of tests/data/eigen_scaling_product/vectors.txt.gz: the Eigen 5.0.1 operations of
// Geometry.cpp's Transformation::volume_to_bed_transformation (Geometry.cpp 645-674) and of
// TransformationSVD (Geometry.cpp 744-756) compiled with the engine's flags (clang, arm64, -O3,
// -ffp-contract=on), on random inputs:
//   Eigen::Scaling(v) (a DiagonalMatrix) between two Matrix3d, the product's inverse().transpose(),
//   an n x 3 Eigen::MatrixXd times it as an `auto` expression (the coefficient-based product, n + 6 < 20),
//   and the column dots pts.col(i).dot(qs.col(i)) / pts.col(i).dot(pts.col(i)), n = 1..13;
//   Matrix3d * Eigen::DiagonalMatrix<double, 3, 3>(a, b, c), DiagonalMatrix * Matrix3d, and
//   Vector3d::asDiagonal() assigned to a Matrix3d.
// Every double is written as the 16 hex digits of its bits.
//
// Lines:
//   S <n> <9: (R * Scaling(v) * V).inverse().transpose(), row major> <3: dot(pts.col(i), qs.col(i))>
//     <3: dot(pts.col(i), pts.col(i))> <3: the quotients>
//   D <9: m0 * DiagonalMatrix(a, b, c)> <9: DiagonalMatrix(a, b, c) * m0> <9: Matrix3d s = v.asDiagonal()>
// The inputs are drawn here and in the Rust test from the same splitmix64 stream (see `Rng`).
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstdint>
#include <cstdio>
#include <cstring>

struct Rng {
    uint64_t s;
    uint64_t next() {
        uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    // [lo, hi)
    double range(double lo, double hi) { return lo + (hi - lo) * (double(next() >> 11) * (1.0 / 9007199254740992.0)); }
    // A coordinate: mostly random, sometimes a small integer or zero (exact sums).
    double coord(double lo, double hi) {
        uint64_t k = next() % 8;
        if (k == 0) return 0.0;
        if (k == 1) return double(int64_t(next() % 41) - 20);
        return range(lo, hi);
    }
};

static void hx(double v) {
    uint64_t b;
    std::memcpy(&b, &v, 8);
    std::printf(" %016llx", (unsigned long long) b);
}

static Eigen::Matrix3d rand_m3(Rng &r, int family) {
    Eigen::Matrix3d m;
    if (family == 0) {
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) m(i, j) = r.range(-2.0, 2.0);
    } else {
        // A rotation from Euler angles that are multiples of 90 degrees plus, sometimes, a small deviation.
        double a[3];
        for (int i = 0; i < 3; ++i) a[i] = double(int(r.next() % 4)) * (3.14159265358979323846 / 2.0) + ((r.next() % 3 == 0) ? r.range(-1e-3, 1e-3) : 0.0);
        m = (Eigen::AngleAxisd(a[2], Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(a[1], Eigen::Vector3d::UnitY()) *
             Eigen::AngleAxisd(a[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
    }
    return m;
}

int main() {
    Rng r{0x5ca1ab1e2024ULL};
    for (int c = 0; c < 3000; ++c) {
        int n = 1 + int(r.next() % 13);
        int fam = int(r.next() % 2);
        Eigen::Matrix3d R = rand_m3(r, fam);
        Eigen::Matrix3d V = rand_m3(r, fam);
        Eigen::Vector3d v;
        for (int i = 0; i < 3; ++i) {
            double s = r.range(0.05, 8.0);
            v(i) = (r.next() % 4 == 0) ? -s : s;
        }
        auto pts = Eigen::MatrixXd(n, 3);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < 3; ++j) pts(i, j) = r.coord(-60.0, 60.0);
        // Geometry.cpp 666-670
        auto qs = pts * (R * Eigen::Scaling(v) * V).inverse().transpose();
        Eigen::Matrix3d it = (R * Eigen::Scaling(v) * V).inverse().transpose();
        // Geometry.cpp 671-674
        double d1[3], d2[3], q[3];
        for (int i = 0; i < 3; ++i) {
            d1[i] = pts.col(i).dot(qs.col(i));
            d2[i] = pts.col(i).dot(pts.col(i));
            q[i] = pts.col(i).dot(qs.col(i)) / pts.col(i).dot(pts.col(i));
        }
        std::printf("S %d", n);
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) hx(it(i, j));
        for (int i = 0; i < 3; ++i) hx(d1[i]);
        for (int i = 0; i < 3; ++i) hx(d2[i]);
        for (int i = 0; i < 3; ++i) hx(q[i]);
        std::printf("\n");
    }
    for (int c = 0; c < 1000; ++c) {
        Eigen::Matrix3d m0 = rand_m3(r, 0) * r.range(0.1, 50.0);
        double a = (c % 4 == 0) ? -1.0 : r.range(-3.0, 3.0), b = (c % 4 == 0) ? 1.0 : r.range(-3.0, 3.0), cc = (c % 4 == 0) ? 1.0 : r.range(-3.0, 3.0);
        // Geometry.cpp 750
        Eigen::Matrix3d m1 = m0 * Eigen::DiagonalMatrix<double, 3, 3>(a, b, cc);
        Eigen::Matrix3d m2 = Eigen::DiagonalMatrix<double, 3, 3>(a, b, cc) * m0;
        // Geometry.cpp 756
        Eigen::Vector3d sv(a, b, cc);
        Eigen::Matrix3d s = sv.asDiagonal();
        std::printf("D");
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) hx(m1(i, j));
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) hx(m2(i, j));
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) hx(s(i, j));
        std::printf("\n");
    }
    return 0;
}
