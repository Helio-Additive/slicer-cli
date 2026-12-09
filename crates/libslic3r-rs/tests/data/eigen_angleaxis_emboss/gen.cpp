// Generator of tests/data/eigen_angleaxis_emboss/vectors.txt.gz: Eigen 5.0.1 compiled with the engine's flags, as
// Emboss.cpp 1959-1961 writes it: `Eigen::AngleAxis view_rot(angle_view, axis_view); Vec3d wanterd_up_rotated =
// view_rot.matrix().inverse() * wanted_up_dir; wanterd_up_rotated.normalize();` (AngleAxis<double> by class template
// argument deduction), on view angles / unit axes as Emboss.cpp 1949-1957 makes them from a normal, and up directions.
// Lines: <angle> <axis 3> <up 3> | <matrix row major 9> <rotated 3>, doubles %016llx.
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
typedef Eigen::Matrix<double, 3, 1, Eigen::DontAlign> Vec3d;
static uint64_t g = 0x3E8A51D7C2B9064FULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
__attribute__((noinline)) Eigen::Matrix3d mat(double angle, const Vec3d &axis) { Eigen::AngleAxis view_rot(angle, axis); return view_rot.matrix(); }
__attribute__((noinline)) Vec3d rotated(double angle, const Vec3d &axis, const Vec3d &up) {
    Eigen::AngleAxis view_rot(angle, axis);
    Vec3d w = view_rot.matrix().inverse() * up;
    w.normalize();
    return w;
}
int main()
{
    for (int c = 0; c < 4000; ++c) {
        Vec3d normal(rd() - 0.5, rd() - 0.5, rd() - 0.5);
        if (xs() % 6 == 0) normal = Vec3d(0, 0, -1);
        normal.normalize();
        Vec3d emboss_dir = Vec3d::UnitZ(), axis;
        double angle;
        if (normal == -Vec3d::UnitZ()) { axis = Vec3d::UnitY(); angle = M_PI; }
        else { axis = emboss_dir.cross(normal); angle = std::acos(emboss_dir.dot(normal)); axis.normalize(); }
        Vec3d up(rd() - 0.5, rd() - 0.5, rd() - 0.5);
        up.normalize();
        Eigen::Matrix3d m = mat(angle, axis);
        Vec3d w = rotated(angle, axis, up);
        pd(angle); pd(axis.x()); pd(axis.y()); pd(axis.z()); pd(up.x()); pd(up.y()); pd(up.z());
        for (int r = 0; r < 3; ++r) for (int k = 0; k < 3; ++k) pd(m(r, k));
        pd(w.x()); pd(w.y()); pd(w.z());
        std::printf("\n");
    }
    return 0;
}
