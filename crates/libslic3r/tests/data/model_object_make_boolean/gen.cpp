// Vectors for tests/model_object_make_boolean_native_parity.rs (R1051): the engine's own compiled
// ModelObject::make_boolean (Model.cpp 1429-1448), which calls MeshBoolean::mcut::make_boolean
// (MeshBoolean.cpp 949-988) on the object's and the cut object's mesh() and replaces the object's
// single volume by the result's volumes (add_volume(const TriangleMesh&), centred, named
// "<object>_<n>"), linking the engine's libslic3r and mcut/libmcut.a.
// A case is two objects of two models: cubes, spheres and cylinders with float vertices, one
// volume and one instance (moved, turned, scaled) each in the plain variants; an object of two
// volumes (refused: the return value is false and nothing changes), an object of two instances
// (its mesh() is both copies), a cut object away from the object, a cut object without an
// instance (an empty cut mesh), an object without an instance (an empty mesh). The four
// operations in turn. Each case runs in a forked child (the library can crash or hang: the
// parent prints "X <case>" after three hangs or a crash); the child prints its lines only when it
// ends normally.
// Printed per case: "C case op variant", per object "O name volumes instances", per volume its
// mesh ("M nv nf", "V" float bits, "I" indices), per instance "N" with offset, rotation and
// scaling factor (double bits); then "R ret volumes" and per volume of the object afterwards
// "U name type" with "Y" the twelve doubles of get_matrix()'s affine rows (bits) and the mesh
// hashed ("M nv nf", "S# its fnv lines"); "E case".
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (the engine's mcut flags) and its link line (which links
// mcut/libmcut.a). Run: <binary> | gzip -9n > vectors.txt.gz
#include "libslic3r/Model.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <boost/log/core.hpp>
#include <cinttypes>
#include <cstdarg>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/wait.h>
#include <unistd.h>

using namespace Slic3r;

static uint64_t g = 0x9B05688C2B3E6C1FULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }

static std::string out;
static void pr(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void pr(const char *fmt, ...)
{
    char buf[4096];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    out += buf;
}
static uint32_t fb(float v) { uint32_t u; std::memcpy(&u, &v, 4); return u; }
static uint64_t db(double v) { uint64_t u; std::memcpy(&u, &v, 8); return u; }

// FNV-1a over a block's text, as the test computes it
struct Hashed {
    std::string text;
    void add(const char *fmt, ...) __attribute__((format(printf, 2, 3)))
    {
        char buf[256];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        text += buf;
    }
    void emit(const char *tag)
    {
        uint64_t h = 1469598103934665603ULL;
        size_t lines = 0;
        for (unsigned char c : text) { h = (h ^ c) * 1099511628211ULL; lines += c == '\n'; }
        pr("S# %s %016" PRIx64 " %zu\n", tag, h, lines);
    }
};

static void print_its(const indexed_triangle_set &its)
{
    pr("M %zu %zu\n", its.vertices.size(), its.indices.size());
    for (const Vec3f &v : its.vertices) pr("V %08x %08x %08x\n", fb(v.x()), fb(v.y()), fb(v.z()));
    for (const Vec3i &f : its.indices) pr("I %d %d %d\n", f[0], f[1], f[2]);
}

static void hash_its(const indexed_triangle_set &its)
{
    pr("M %zu %zu\n", its.vertices.size(), its.indices.size());
    Hashed h;
    for (const Vec3f &v : its.vertices) h.add("%08x %08x %08x\n", fb(v.x()), fb(v.y()), fb(v.z()));
    for (const Vec3i &f : its.indices) h.add("%d %d %d\n", f[0], f[1], f[2]);
    h.emit("its");
}

// a shape with float vertices near the origin
static indexed_triangle_set shape(int kind, double scale, double dx)
{
    indexed_triangle_set its;
    switch (kind) {
    case 0: its = its_make_cube(scale, scale * (0.6 + rd()), scale * (0.6 + rd())); break;
    case 1: its = its_make_sphere(scale * 0.6, 2 * PI / (8 + int(xs() % 9))); break;
    default: its = its_make_cylinder(scale * 0.5, scale * (0.8 + rd()), 2 * PI / (6 + int(xs() % 11))); break;
    }
    const double tx = -scale * 0.5 * rd() + dx, ty = -scale * 0.5 * rd(), tz = -scale * 0.5 * rd();
    for (Vec3f &v : its.vertices) v = Vec3f(float(v.x() + tx), float(v.y() + ty), float(v.z() + tz));
    return its;
}

struct Inst { Vec3d offset, rotation, scaling; };
struct Obj {
    std::string name;
    std::vector<indexed_triangle_set> volumes;
    std::vector<Inst> instances;
};

static Inst inst(double scale, double dx, bool plain)
{
    Inst i;
    i.offset = Vec3d((rd() - 0.5) * scale * 0.6 + dx, (rd() - 0.5) * scale * 0.6, (rd() - 0.5) * scale * 0.6);
    i.rotation = plain ? Vec3d::Zero() : Vec3d(rd() * 3, rd() * 3, rd() * 3);
    i.scaling = plain ? Vec3d::Ones() : Vec3d(0.7 + rd() * 0.6, 0.7 + rd() * 0.6, 0.7 + rd() * 0.6);
    return i;
}

static ModelObject *build(Model &model, const Obj &o)
{
    ModelObject *mo = model.add_object();
    mo->name = o.name;
    for (const indexed_triangle_set &its : o.volumes) mo->add_volume(TriangleMesh(its));
    for (const Inst &i : o.instances) {
        ModelInstance *mi = mo->add_instance();
        mi->set_offset(i.offset);
        mi->set_rotation(i.rotation);
        mi->set_scaling_factor(i.scaling);
    }
    return mo;
}

static void print_obj(const Obj &o)
{
    pr("O %s %zu %zu\n", o.name.c_str(), o.volumes.size(), o.instances.size());
    for (const indexed_triangle_set &its : o.volumes) print_its(its);
    for (const Inst &i : o.instances) {
        pr("N");
        for (const Vec3d *v : { &i.offset, &i.rotation, &i.scaling })
            for (int k = 0; k < 3; ++k) pr(" %016" PRIx64, db((*v)(k)));
        pr("\n");
    }
}

int main()
{
    static char obuf[1 << 22];
    std::setvbuf(stdout, obuf, _IOFBF, sizeof(obuf));
    boost::log::core::get()->set_logging_enabled(false);
    static const char *ops[4] = { "UNION", "A_NOT_B", "INTERSECTION", "B_NOT_A" };
    const int cases = 96;
    for (int c = 0; c < cases; ++c) {
        // the inputs are drawn in the parent, so every case sees the same generator state
        const char *op = ops[c % 4];
        const int variant = (c / 4) % 8;
        const double scale = 5 + rd() * 20;
        Obj a, b;
        char name[32];
        snprintf(name, sizeof(name), "object_%d", c);
        a.name = name;
        b.name = "cut";
        a.volumes.push_back(shape(int(xs() % 3), scale, 0.));
        b.volumes.push_back(shape(int(xs() % 3), scale * (0.5 + rd() * 0.4), 0.));
        a.instances.push_back(inst(scale, 0., variant == 0));
        b.instances.push_back(inst(scale, variant == 5 ? scale * 6 : 0., variant == 0));
        if (variant == 3) a.volumes.push_back(shape(int(xs() % 3), scale * 0.5, scale * 2)); // two volumes: refused
        if (variant == 4) a.instances.push_back(inst(scale, scale * 4, false));              // two copies
        if (variant == 6) b.instances.clear();                                                // an empty cut mesh
        if (variant == 7) a.instances.clear();                                                // an empty mesh
        for (int attempt = 0; attempt < 3; ++attempt) {
            std::fflush(stdout);
            pid_t pid = fork();
            if (pid == 0) {
                alarm(60);
                out.clear();
                pr("C %d %s %d\n", c, op, variant);
                print_obj(a);
                print_obj(b);
                Model model_a, model_b;
                ModelObject *oa = build(model_a, a);
                ModelObject *ob = build(model_b, b);
                const bool ret = oa->make_boolean(ob, op);
                pr("R %d %zu\n", int(ret), oa->volumes.size());
                for (const ModelVolume *v : oa->volumes) {
                    pr("U %s %d\n", v->name.empty() ? "-" : v->name.c_str(), int(v->type()));
                    const Transform3d m = v->get_matrix();
                    pr("Y");
                    for (int r = 0; r < 3; ++r)
                        for (int k = 0; k < 4; ++k) pr(" %016" PRIx64, db(m.matrix()(r, k)));
                    pr("\n");
                    hash_its(v->mesh().its);
                }
                pr("E %d\n", c);
                std::fwrite(out.data(), 1, out.size(), stdout);
                std::fflush(stdout);
                _exit(0);
            }
            int status = 0;
            waitpid(pid, &status, 0);
            if (WIFSIGNALED(status) && WTERMSIG(status) == SIGALRM && attempt < 2) continue; // hung: run it again
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) std::printf("X %d\n", c);
            break;
        }
    }
    return 0;
}
