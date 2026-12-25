// From GingerSlicer (https://github.com/gingeradditive/GingerSlicer, AGPL-3.0, commit 0df904f1),
// src/libslic3r/Fill/FillBase.cpp and FillRectilinear.cpp: infill printed as one continuous path.
// Pellet printers only: FillParams::connect_polygons is false for every other printer.
// Included by FillBase.cpp inside namespace Slic3r, after BoundaryInfillGraph, which it uses.

// ---------------------------------------------------------------------------------------------
// GINGER_SP_PROFILE=1: per-phase wall-clock profiler of the single-path connector. Pure
// observation - decisions are never touched; when the env var is unset the cost is one cached
// branch per scope. Totals are atomics (TBB threads aggregate lock-free) and are dumped to
// stderr at process exit.
namespace {

struct SPProfile
{
    enum Phase : unsigned {
        phGapBlocked, phExactSolve, phInitPhase, phPhaseSwap, phSectorFlips,
        phFreeRunClosure, phDefectSlide, phLastResort, phAugmentation, phHierholzerEmit,
        phJoinWeld, phSpliceRingScan, phSpliceAttachScan, phRebuildRetrace, phLinkValid,
        N_PHASES
    };
    static const char *name(unsigned i) {
        static const char *names[N_PHASES] = {
            "gap_blocked", "exact_solve", "init_phase", "phase_swap", "sector_flips",
            "freerun_closure", "defect_slide", "last_resort", "augmentation", "hierholzer_emit",
            "join_weld", "splice_ring_scan", "splice_attach_scan", "rebuild_retrace", "link_valid"
        };
        return names[i];
    }
    std::atomic<uint64_t> ns[N_PHASES] {};
    std::atomic<uint64_t> cnt[N_PHASES] {};
    // Work counters paired with the timers (what scales, not just how long).
    std::atomic<uint64_t> flip_iters {}, flip_cands {}, trails_calls {}, slide_steps {},
                          augment_pairs {}, splice_merges {}, clipper_calls {}, islands {};

    static bool enabled() {
        static const bool on = std::getenv("GINGER_SP_PROFILE") != nullptr;
        return on;
    }
    static SPProfile& get() {
        static SPProfile p;
        static const bool registered = []() { std::atexit(&SPProfile::dump); return true; }();
        (void)registered;
        return p;
    }
    static void dump() {
        SPProfile &p = get();
        uint64_t total = 0;
        for (unsigned i = 0; i < N_PHASES; ++ i)
            total += p.ns[i].load(std::memory_order_relaxed);
        fprintf(stderr, "[SPPROF] ============ single-path connector profile ============\n");
        for (unsigned i = 0; i < N_PHASES; ++ i) {
            const uint64_t t = p.ns[i].load(std::memory_order_relaxed);
            if (t == 0)
                continue;
            fprintf(stderr, "[SPPROF] %-20s %10.1f ms  (%8llu calls, %5.1f%%)\n",
                    name(i), double(t) * 1e-6,
                    (unsigned long long) p.cnt[i].load(std::memory_order_relaxed),
                    total > 0 ? 100. * double(t) / double(total) : 0.);
        }
        fprintf(stderr, "[SPPROF] phases total %.1f ms (threads overlap: wall time is lower)\n", double(total) * 1e-6);
        fprintf(stderr, "[SPPROF] islands=%llu flip_iters=%llu flip_cands=%llu trails_calls=%llu"
                        " slide_steps=%llu augment_pairs=%llu splice_merges=%llu clipper_calls=%llu\n",
                (unsigned long long) p.islands.load(), (unsigned long long) p.flip_iters.load(),
                (unsigned long long) p.flip_cands.load(), (unsigned long long) p.trails_calls.load(),
                (unsigned long long) p.slide_steps.load(), (unsigned long long) p.augment_pairs.load(),
                (unsigned long long) p.splice_merges.load(), (unsigned long long) p.clipper_calls.load());
    }
};

// RAII scope timer: negligible when profiling is off (one cached-static branch).
class SPTimer
{
public:
    SPTimer(SPProfile::Phase phase) : m_phase(phase), m_on(SPProfile::enabled()) {
        if (m_on)
            m_t0 = std::chrono::steady_clock::now();
    }
    ~SPTimer() {
        if (m_on) {
            const uint64_t dt = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - m_t0).count();
            SPProfile &p = SPProfile::get();
            p.ns[m_phase].fetch_add(dt, std::memory_order_relaxed);
            p.cnt[m_phase].fetch_add(1, std::memory_order_relaxed);
        }
    }
private:
    SPProfile::Phase                      m_phase;
    bool                                  m_on;
    std::chrono::steady_clock::time_point m_t0;
};

inline void sp_profile_count(std::atomic<uint64_t> SPProfile::*counter, uint64_t n = 1) {
    if (SPProfile::enabled())
        (SPProfile::get().*counter).fetch_add(n, std::memory_order_relaxed);
}

} // anonymous namespace
// ---------------------------------------------------------------------------------------------

// Splice a set of closed loops (e.g. the outline walls of a dilated infill band: one outer wall plus
// the hole walls of the pockets it encloses) into a single closed loop. Loops are linked pairwise at
// their closest approach with two short link segments crossing the empty space in between; the cuts in
// the two loops are staggered by ~one extrusion width, so the links land in the cut gaps instead of
// over already extruded material. Rings that remain (no other ring within reach) are attached to the
// closest open polyline as a detour; open polylines are otherwise left untouched.
void single_path_splice_loops(Polylines &loops, double max_link_distance, double stagger, const Polygons *island)
{
    // Separate the closed loops (normalized to an open ring representation) from open polylines.
    Polylines rings, open;
    for (Polyline &pl : loops) {
        if (pl.size() > 3 && pl.points.front() == pl.points.back()) {
            pl.points.pop_back();
            rings.emplace_back(std::move(pl));
        } else if (pl.size() > 1)
            open.emplace_back(std::move(pl));
    }
    loops.clear();

    // The closest point on the segment (a, b) to p. Clipper outlines have vertices only at corners and
    // caps: the closest approach between two rings (or a ring and a path) usually falls in the middle
    // of a long straight segment, so all searches below project onto segments instead of comparing
    // vertices - a vertex-based link can come out many millimeters long and run nearly parallel to an
    // already extruded wall.
    auto closest_on_segment = [](const Point &p, const Point &a, const Point &b) -> Point {
        Vec2d  ab   = (b - a).cast<double>();
        double len2 = ab.squaredNorm();
        if (len2 <= 0.)
            return a;
        double t = std::clamp((p - a).cast<double>().dot(ab) / len2, 0., 1.);
        return Point((a.cast<double>() + ab * t).cast<coord_t>());
    };

    // Physical link rule (Davide): a link may be ANY length, but (a) it must stay inside the
    // island - it is a real extruded bead - and (b) it must not RETRACE an already extruded
    // line: nearly parallel (<25deg) closer than 0.8 stagger over more than 1.5 stagger
    // accumulated, the same coincidence the gap_blocked rule measures (stagger is the line
    // width at every caller that passes an island). Links up to 1.5 stagger skip the test:
    // too short to accumulate more overlap than a legal gap arc is allowed anyway.
    // With island == nullptr (the trapezoidal multiline caller) every link is accepted.
    const double guard_free = 1.5 * stagger;
    std::vector<Line> retrace_lines;
    std::optional<AABBTreeLines::LinesDistancer<Line>> retrace;
    auto rebuild_retrace = [&]() {
        if (island == nullptr)
            return;
        SPTimer sp_timer_(SPProfile::phRebuildRetrace);
        retrace_lines.clear();
        for (const Polylines *set : { &rings, &open })
            for (const Polyline &pl : *set)
                for (size_t i = 0; i + 1 < pl.size(); ++ i)
                    retrace_lines.emplace_back(pl.points[i], pl.points[i + 1]);
        // A normalized ring is stored open: close it so the seam segment is testable too.
        for (const Polyline &pl : rings)
            if (pl.size() > 2)
                retrace_lines.emplace_back(pl.points.back(), pl.points.front());
        retrace.emplace(retrace_lines);
    };
    auto link_valid = [&](const Point &la, const Point &lb) -> bool {
        if (island == nullptr)
            return true;
        SPTimer sp_timer_(SPProfile::phLinkValid);
        const Vec2d  v   = (lb - la).cast<double>();
        const double len = v.norm();
        if (len <= guard_free)
            return true;
        // No-retrace first: the AABB scan is much cheaper than the Clipper clip below, and it is
        // the test that rejects most invalid candidates (links riding an existing bead).
        if (retrace) {
            const Vec2d  dir     = v / len;
            const double step    = 0.5 * stagger;
            const double d_close = 0.8 * stagger;
            const double cos_par = 0.90630779; // cos 25deg, as in gap_blocked
            double coinc = 0.;
            for (double s = 0.5 * step; s < len && coinc <= guard_free; s += step) {
                const Point p((la.cast<double>() + dir * s).cast<coord_t>());
                const auto [d, idx, np] = retrace->distance_from_lines_extra<false>(p);
                if (std::abs(d) < d_close) {
                    const Vec2d  t  = (retrace_lines[size_t(idx)].b - retrace_lines[size_t(idx)].a).cast<double>();
                    const double tn = t.norm();
                    if (tn > 0. && std::abs(dir.dot(t)) > cos_par * tn)
                        coinc += step;
                }
            }
            if (coinc > guard_free)
                return false;
        }
        sp_profile_count(&SPProfile::clipper_calls);
        Lines  kept = intersection_ln(Line(la, lb), *island);
        double tot  = 0.;
        for (const Line &l : kept)
            tot += l.length();
        return tot + SCALED_EPSILON >= 0.999 * len; // else: would extrude across void outside the part
    };
    // A candidate scan validates at most this many (distance-ordered) candidates before giving
    // up for the round: on an unweldable piece every candidate fails, and each validation ends
    // in a Clipper call - unbounded, that is 100k+ clips on a single pathological layer. The
    // budget counts DISTINCT regions: a failed candidate vetoes its neighborhood, because the
    // invalid cluster around a void (hundreds of point pairs through the same notch, measured
    // on the H part) would otherwise exhaust any budget before the first geometrically distinct
    // candidate gets a chance.
    constexpr size_t max_validations = 64;
    const double     dedup_r  = 3. * stagger;
    std::vector<std::pair<Point, Point>> failed_links;
    auto near_failed = [&failed_links, dedup_r](const Point &a, const Point &b) -> bool {
        for (const auto &f : failed_links) {
            if ((a - f.first).cast<double>().norm() < dedup_r && (b - f.second).cast<double>().norm() < dedup_r)
                return true;
            if ((a - f.second).cast<double>().norm() < dedup_r && (b - f.first).cast<double>().norm() < dedup_r)
                return true;
        }
        return false;
    };
    rebuild_retrace();

    // Traverse the whole ring once, entering at `entry` (a point on the segment R[seg] -> R[seg+1]) and
    // exiting at the point one `stagger` away from the entry on the far side of the walk; the arc
    // between exit and entry is the cut gap the link segments land in. `walk_forward` selects the
    // traversal direction (the cut gap is always on the side the walk does NOT start towards).
    auto walk_ring = [](const Points &R, size_t seg, const Point &entry, double stagger, bool walk_forward) -> Points {
        const size_t m = R.size();
        Points out;
        out.reserve(m + 2);
        out.emplace_back(entry);
        // Locate the exit point at arc distance `stagger` from the entry, moving against the walk
        // direction; the vertices inside that arc belong to the cut gap and are skipped.
        double remaining = stagger;
        Point  cur    = entry;
        size_t n_skip = 0;
        size_t ni     = walk_forward ? seg : (seg + 1) % m;
        while (true) {
            double seg_len = (R[ni] - cur).cast<double>().norm();
            if (seg_len >= remaining || n_skip + 2 >= m)
                break;
            remaining -= seg_len;
            cur = R[ni];
            ni  = walk_forward ? (ni + m - 1) % m : (ni + 1) % m;
            ++ n_skip;
        }
        Vec2d  dir = (R[ni] - cur).cast<double>();
        double dl  = dir.norm();
        Point  exit_pt = dl <= 0. ? cur : Point((cur.cast<double>() + dir * std::min(1., remaining / dl)).cast<coord_t>());
        size_t first   = walk_forward ? (seg + 1) % m : seg;
        for (size_t cnt = 0; cnt < m - n_skip; ++ cnt)
            out.emplace_back(R[walk_forward ? (first + cnt) % m : (first + m - cnt) % m]);
        out.emplace_back(exit_pt);
        return out;
    };

    const double max_link2 = max_link_distance * max_link_distance;
    for (bool merged_any = true; merged_any && rings.size() > 1; ) {
        merged_any = false;
        SPTimer sp_timer_(SPProfile::phSpliceRingScan);
        // Globally closest approach between any two rings: vertices of one against segments of the
        // other. The candidate set is conceptually ALL pairs under max_link_distance, but only a
        // d2-sorted prefix is ever consumed (the first VALID link wins and validation is
        // budget-capped), so enumerating every pair - O(V^2), measured 43s of a 52s slice on the
        // stool racetrack rings - buys nothing. Candidates are collected inside a GROWING RADIUS
        // instead: per-ring segment trees answer all-lines-in-radius queries, the radius only
        // grows while nothing within it validates and budget remains, and each pass processes the
        // exact d2 window [r_prev^2, r^2) so no candidate is seen twice. Ties on d2 order by
        // enumeration (i, j, v, s) via stable_sort: canonical, subset-independent.
        struct RingCand { double d2; size_t i, j, v, s; Point proj; };
        std::vector<RingCand> rcands;
        rcands.reserve(256);
        // Per-ring segment sets, index-aligned with the s of the original enumeration
        // (segment s = A[s] .. A[(s+1) % size], ring-closing seam included).
        std::vector<std::vector<Line>>                                  ring_lines(rings.size());
        std::vector<std::optional<AABBTreeLines::LinesDistancer<Line>>> ring_tree(rings.size());
        for (size_t i = 0; i < rings.size(); ++ i) {
            const Points &A = rings[i].points;
            ring_lines[i].reserve(A.size());
            for (size_t s = 0; s < A.size(); ++ s)
                ring_lines[i].emplace_back(A[s], A[(s + 1) % A.size()]);
            ring_tree[i].emplace(ring_lines[i]);
        }
        size_t bi = 0, bj = 0, b_vert = 0, b_seg = 0;
        Point  b_proj;
        bool   b_found = false;
        size_t tried   = 0;
        failed_links.clear();
        std::vector<size_t> near_segs;
        double r_prev2 = 0.; // exclusive-below bound of the d2 window already processed
        for (double r = std::min(std::max(8. * stagger, scale_(1.)), max_link_distance); ; ) {
            const double r2 = std::min(r * r, max_link2);
            rcands.clear();
            for (size_t i = 0; i < rings.size(); ++ i)
                for (size_t j = 0; j < rings.size(); ++ j) {
                    if (i == j)
                        continue;
                    const Points &B = rings[j].points; // vertices
                    for (size_t v = 0; v < B.size(); ++ v) {
                        // Inflated superset query; the exact filter below uses the same
                        // closest_on_segment arithmetic as the original full enumeration.
                        near_segs = ring_tree[i]->all_lines_in_radius(B[v], r * 1.01);
                        std::sort(near_segs.begin(), near_segs.end());
                        for (size_t s : near_segs) {
                            const Line &ln   = ring_lines[i][s];
                            Point       proj = closest_on_segment(B[v], ln.a, ln.b);
                            double      d    = (B[v] - proj).cast<double>().squaredNorm();
                            if (d >= r_prev2 && d < r2)
                                rcands.push_back({ d, i, j, v, s, proj });
                        }
                    }
                }
            std::stable_sort(rcands.begin(), rcands.end(), [](const RingCand &l, const RingCand &r) { return l.d2 < r.d2; });
            bool budget_out = false;
            for (const RingCand &c : rcands) {
                const Point &pb = rings[c.j].points[c.v];
                if (near_failed(c.proj, pb))
                    continue; // same invalid region: skip without spending budget
                if (++ tried > max_validations) {
                    budget_out = true;
                    break;
                }
                if (link_valid(c.proj, pb)) {
                    bi = c.i; bj = c.j; b_vert = c.v; b_seg = c.s; b_proj = c.proj;
                    b_found = true;
                    break;
                }
                failed_links.emplace_back(c.proj, pb);
            }
            if (b_found || budget_out || r >= max_link_distance)
                break;
            r_prev2 = r2;
            r       = std::min(r * 4., max_link_distance);
        }
        if (! b_found)
            break;
        const Points &A = rings[bi].points;
        const Points &B = rings[bj].points;
        // Cut B at its closest vertex, A at the projected point right across; stagger both cuts and
        // pick the walk direction on A that keeps the closing link short. The merged sequence is
        // B-walk, link, A-walk; the final re-close below adds the second link back to the B entry.
        Points pieceB   = walk_ring(B, b_vert, B[b_vert], stagger, false);
        Points pieceA_f = walk_ring(A, b_seg, b_proj, stagger, true);
        Points pieceA_b = walk_ring(A, b_seg, b_proj, stagger, false);
        // Prefer the A direction whose closing link does not cross the first link, then the shorter one.
        auto segments_cross = [](const Point &a1, const Point &a2, const Point &b1, const Point &b2) -> bool {
            auto ccw = [](const Point &p, const Point &q, const Point &r) -> double {
                return double(q.x() - p.x()) * double(r.y() - p.y()) - double(q.y() - p.y()) * double(r.x() - p.x());
            };
            return ccw(a1, a2, b1) * ccw(a1, a2, b2) < 0. && ccw(b1, b2, a1) * ccw(b1, b2, a2) < 0.;
        };
        bool   f_cross = segments_cross(pieceB.back(), b_proj, pieceA_f.back(), pieceB.front());
        bool   b_cross = segments_cross(pieceB.back(), b_proj, pieceA_b.back(), pieceB.front());
        double f_len   = (pieceA_f.back() - pieceB.front()).cast<double>().squaredNorm();
        double b_len   = (pieceA_b.back() - pieceB.front()).cast<double>().squaredNorm();
        Points &pieceA = (f_cross != b_cross) ? (b_cross ? pieceA_f : pieceA_b)
                                              : (f_len <= b_len ? pieceA_f : pieceA_b);
        Polyline merged;
        merged.points.reserve(pieceA.size() + pieceB.size());
        merged.points.insert(merged.points.end(), pieceB.begin(), pieceB.end());
        merged.points.insert(merged.points.end(), pieceA.begin(), pieceA.end());
        rings[bi] = std::move(merged);
        rings.erase(rings.begin() + bj);
        merged_any = true;
        sp_profile_count(&SPProfile::splice_merges);
        rebuild_retrace();
    }

    // Attach any leftover ring to the closest open polyline (odd multiline with an open centerline:
    // a serpentine over an odd number of rows cannot close, so the centerline stays an open path and
    // the ring wall around it must be reached from it). The path detours from its closest point
    // around the whole ring and back: the out and return links share the junction point but land on
    // the ring one stagger apart, so they diverge instead of overlapping.
    for (bool attached_any = true; attached_any && ! rings.empty() && ! open.empty(); ) {
        attached_any = false;
        SPTimer sp_timer_(SPProfile::phSpliceAttachScan);
        // Same growing-radius collection as the ring-ring scan above (the all-pairs enumeration
        // was 5.2s of the stool slice): per-set segment trees, exact d2 windows, stable_sort with
        // enumeration-order ties - decision-preserving for the same reasons.
        struct AttCand { double d2; size_t r, o, k, seg; Point entry, junction; bool insert_junction; };
        std::vector<AttCand> acands;
        acands.reserve(256);
        std::vector<std::vector<Line>>                                  ring_lines(rings.size()), open_lines(open.size());
        std::vector<std::optional<AABBTreeLines::LinesDistancer<Line>>> ring_tree(rings.size()), open_tree(open.size());
        for (size_t r = 0; r < rings.size(); ++ r) {
            const Points &R = rings[r].points;
            ring_lines[r].reserve(R.size());
            for (size_t s = 0; s < R.size(); ++ s)
                ring_lines[r].emplace_back(R[s], R[(s + 1) % R.size()]);
            ring_tree[r].emplace(ring_lines[r]);
        }
        for (size_t o = 0; o < open.size(); ++ o) {
            const Points &P = open[o].points;
            if (P.size() >= 2) {
                open_lines[o].reserve(P.size() - 1);
                for (size_t k = 0; k + 1 < P.size(); ++ k)
                    open_lines[o].emplace_back(P[k], P[k + 1]);
                open_tree[o].emplace(open_lines[o]);
            }
        }
        size_t br = 0, bo = 0, bk = 0, b_seg = 0;
        Point  b_entry, b_junction;
        bool   b_insert_junction = false;
        bool   b_found = false;
        size_t tried   = 0;
        failed_links.clear();
        std::vector<size_t> near_segs2;
        double r_prev2 = 0.;
        for (double rad = std::min(std::max(8. * stagger, scale_(1.)), max_link_distance); ; ) {
            const double r2 = std::min(rad * rad, max_link2);
            acands.clear();
            for (size_t r = 0; r < rings.size(); ++ r)
                for (size_t o = 0; o < open.size(); ++ o) {
                    const Points &R = rings[r].points;
                    const Points &P = open[o].points;
                    // Path vertex against ring segments...
                    for (size_t k = 0; k < P.size(); ++ k) {
                        near_segs2 = ring_tree[r]->all_lines_in_radius(P[k], rad * 1.01);
                        std::sort(near_segs2.begin(), near_segs2.end());
                        for (size_t s : near_segs2) {
                            const Line &ln   = ring_lines[r][s];
                            Point       proj = closest_on_segment(P[k], ln.a, ln.b);
                            double      d    = (P[k] - proj).cast<double>().squaredNorm();
                            if (d >= r_prev2 && d < r2)
                                acands.push_back({ d, r, o, k, s, proj, P[k], false });
                        }
                    }
                    // ... and ring vertex against path segments (the junction is inserted into the path).
                    if (open_tree[o])
                        for (size_t v = 0; v < R.size(); ++ v) {
                            near_segs2 = open_tree[o]->all_lines_in_radius(R[v], rad * 1.01);
                            std::sort(near_segs2.begin(), near_segs2.end());
                            for (size_t k : near_segs2) {
                                const Line &ln   = open_lines[o][k];
                                Point       proj = closest_on_segment(R[v], ln.a, ln.b);
                                double      d    = (R[v] - proj).cast<double>().squaredNorm();
                                if (d >= r_prev2 && d < r2)
                                    acands.push_back({ d, r, o, k, v, R[v], proj, true });
                            }
                        }
                }
            std::stable_sort(acands.begin(), acands.end(), [](const AttCand &l, const AttCand &r) { return l.d2 < r.d2; });
            bool budget_out = false;
            for (const AttCand &c : acands) {
                if (near_failed(c.junction, c.entry))
                    continue; // same invalid region: skip without spending budget
                if (++ tried > max_validations) {
                    budget_out = true;
                    break;
                }
                if (link_valid(c.junction, c.entry)) {
                    br = c.r; bo = c.o; bk = c.k; b_seg = c.seg;
                    b_entry = c.entry; b_junction = c.junction; b_insert_junction = c.insert_junction;
                    b_found = true;
                    break;
                }
                failed_links.emplace_back(c.junction, c.entry);
            }
            if (b_found || budget_out || rad >= max_link_distance)
                break;
            r_prev2 = r2;
            rad     = std::min(rad * 4., max_link_distance);
        }
        if (! b_found)
            break;
        const Points &R      = rings[br].points;
        Points        walk_f = walk_ring(R, b_seg, b_entry, stagger, true);
        Points        walk_b = walk_ring(R, b_seg, b_entry, stagger, false);
        Points       &walk   = (walk_f.back() - b_junction).cast<double>().squaredNorm() <
                               (walk_b.back() - b_junction).cast<double>().squaredNorm() ? walk_f : walk_b;
        Points ins;
        ins.reserve(walk.size() + 2);
        if (b_insert_junction)
            ins.emplace_back(b_junction);
        ins.insert(ins.end(), walk.begin(), walk.end());
        ins.emplace_back(b_junction); // return link, back to the junction point
        open[bo].points.insert(open[bo].points.begin() + bk + 1, ins.begin(), ins.end());
        rings.erase(rings.begin() + br);
        attached_any = true;
        rebuild_retrace();
    }

    // Re-close the rings and emit everything.
    for (Polyline &pl : rings) {
        if (pl.points.front() != pl.points.back())
            pl.points.emplace_back(pl.points.front());
        loops.emplace_back(std::move(pl));
    }
    append(loops, std::move(open));
}

// Append the boundary points from the vertex at idx_from to the vertex at idx_to (excluding the start
// point, including the end point), walking the contour forward (increasing indices) or backward.
static inline void single_path_append_arc(Points &dst, const Points &contour, size_t idx_from, size_t idx_to, bool forward)
{
    if (idx_from == idx_to)
        return;
    size_t i = idx_from;
    do {
        if (forward) {
            if (++ i == contour.size())
                i = 0;
        } else {
            if (i == 0)
                i = contour.size();
            -- i;
        }
        dst.emplace_back(contour[i]);
    } while (i != idx_to);
}

// Cura-style single-path infill: Eulerian-trail connector.
// Builds a small multigraph and extracts as few extrusion trails as possible:
//   - vertices:        infill fragment end points projected onto the boundary contours,
//   - mandatory edges: the infill fragments themselves (each extruded exactly once),
//   - optional edges:  boundary "gaps" between consecutive vertices along a contour, each usable at
//                      most once (a gap is extruded along the inner wall, never twice).
// Gap selection: (1) greedy in-order matching along each contour (the natural serpentine, CuraEngine's
// connectLines rule of never joining two ends of the same chain), then (2) a repair pass merging the
// remaining components with unused gaps - an extrusion along the inner wall, never a travel move.
// A single gap between two components always exists when they share a contour (the component id has to
// change somewhere along the contour, and that boundary gap cannot have been selected), so all
// components sharing a boundary always merge; the repair simply prefers merges that do not increase the
// number of odd-degree vertices. (3) Odd-degree reduction: loose ends cancel pairwise against free gaps,
// "walking" along the contour when needed, which turns open serpentines into closed circuits; a closed
// trail is emitted as an ExtrusionLoop downstream, so the G-code generator starts it wherever the
// previous wall ended -> no wall->infill travel. Finally Hierholzer's algorithm extracts maximal trails;
// every trail is one travel-free path (components with more than two odd-degree vertices decompose into
// several trails gracefully).
static void connect_infill_single_path(Polylines &&infill_ordered, const BoundaryInfillGraph &graph, const double spacing, Polylines &polylines_out, const bool final_emission, const double line_w, const double anchor_max, const bool wall_lining = false)
{
    sp_profile_count(&SPProfile::islands);
    // Cost of one OPEN trail, measured in closed pieces (see count_trails below). For the final
    // emission an open trail's two fixed ends each force a long, arrival-independent travel, so it
    // is worth up to (open_trail_cost - 1) extra closed loops to avoid one. Intermediate multiline
    // rows are re-closed by connect-before-multiply anyway: keep the plain trail count there (1).
    // `line_w` is the reliable extrusion width in scaled units (lightning's `spacing` is not);
    // `anchor_max` (scaled) is the user's material-generosity knob for closure overlap.
    const size_t open_trail_cost = final_emission ? 4 : 1;
    const std::vector<ContourIntersectionPoint> &cps = graph.map_infill_end_point_to_boundary;
    const size_t n_fragments = infill_ordered.size();
    const size_t n_vertices  = 2 * n_fragments;
    assert(cps.size() == n_vertices);
    const size_t out_begin = polylines_out.size();
    // Island region for the physical link checks (bridges and welds are real extruded beads:
    // they must stay inside the part). Built lazily: most calls never bridge nor weld.
    Polygons island_polys;
    auto island_region = [&island_polys, &graph]() -> const Polygons & {
        if (island_polys.empty() && ! graph.boundary.empty()) {
            island_polys.reserve(graph.boundary.size());
            for (const Points &c : graph.boundary)
                island_polys.emplace_back(c);
        }
        return island_polys;
    };

    // Fragments that cannot take part in the graph: degenerate, closed (e.g. a ring lying fully inside
    // the surface) or with an end point that could not be projected onto the boundary.
    std::vector<bool> standalone(n_fragments, false);
    for (size_t i = 0; i < n_fragments; ++ i) {
        const Polyline &pl = infill_ordered[i];
        standalone[i] = pl.size() < 2 || pl.points.front() == pl.points.back() ||
                        cps[2 * i].contour_idx == boundary_idx_unconnected ||
                        cps[2 * i + 1].contour_idx == boundary_idx_unconnected;
    }

    struct SinglePathEdge {
        size_t v1, v2;      // vertex = index into cps; for fragment edges v1 = 2i (front), v2 = 2i + 1 (back)
        bool   is_gap;
        bool   is_virtual;  // odd-degree pairing edge: never extruded, splits the trail (one travel move)
        size_t contour_idx; // gaps only
        size_t gap_pos;     // gaps only: gap index along the contour
        bool   active;      // a released gap stays in the adjacency lists but is skipped everywhere
        bool   used;
    };
    std::vector<SinglePathEdge>      edges;
    std::vector<std::vector<size_t>> adjacency(n_vertices);
    // Union-find over vertices, tracking connected components while gaps are only being added
    // (passes 1 and 2). Pass 3 releases gaps, where connectivity is re-checked with a BFS instead.
    std::vector<size_t> uf_parent(n_vertices);
    std::iota(uf_parent.begin(), uf_parent.end(), 0);
    auto uf_find = [&uf_parent](size_t x) -> size_t {
        while (uf_parent[x] != x) {
            uf_parent[x] = uf_parent[uf_parent[x]];
            x = uf_parent[x];
        }
        return x;
    };
    auto add_edge = [&edges, &adjacency, &uf_parent, &uf_find](size_t v1, size_t v2, bool is_gap, size_t contour_idx, size_t gap_pos) {
        adjacency[v1].emplace_back(edges.size());
        adjacency[v2].emplace_back(edges.size());
        edges.push_back({ v1, v2, is_gap, false, contour_idx, gap_pos, true, false });
        uf_parent[uf_find(v1)] = uf_find(v2);
    };

    bool has_fragments = false;
    for (size_t i = 0; i < n_fragments; ++ i)
        if (! standalone[i]) {
            add_edge(2 * i, 2 * i + 1, false, 0, 0);
            has_fragments = true;
        }

    if (has_fragments) {
        // Vertices of each contour, sorted along the contour.
        std::vector<std::vector<size_t>> contour_vertices(graph.boundary.size());
        for (size_t v = 0; v < n_vertices; ++ v)
            if (! standalone[v / 2] && cps[v].contour_idx != boundary_idx_unconnected)
                contour_vertices[cps[v].contour_idx].emplace_back(v);
        for (std::vector<size_t> &cv : contour_vertices)
            std::sort(cv.begin(), cv.end(), [&cps](size_t l, size_t r) { return cps[l].param < cps[r].param; });

        // A gap arc that runs nearly PARALLEL to an infill fragment at less than one extrusion width
        // apart would re-extrude that fragment: a row nearly tangent to the wall plus the boundary
        // stretch right under it would be printed twice (an out-and-back spur in the path). Block such
        // gaps for good - the solver treats them as nonexistent and routes around them.
        std::vector<std::vector<char>> gap_blocked(graph.boundary.size());
        {
            SPTimer sp_timer_(SPProfile::phGapBlocked);
            std::vector<Line> fragment_lines;
            for (size_t i = 0; i < n_fragments; ++ i)
                if (! standalone[i])
                    for (size_t j = 1; j < infill_ordered[i].size(); ++ j)
                        fragment_lines.emplace_back(infill_ordered[i].points[j - 1], infill_ordered[i].points[j]);
            AABBTreeLines::LinesDistancer<Line> distancer(fragment_lines);
            const double dist_colliding      = 0.8 * scale_(spacing);
            const double max_coincident      = 1.5 * scale_(spacing);
            const double cos_parallel        = cos(25. * M_PI / 180.);
            for (size_t c = 0; c < contour_vertices.size(); ++ c) {
                const std::vector<size_t> &cv = contour_vertices[c];
                gap_blocked[c].assign(cv.size(), 0);
                const Points &contour = graph.boundary[c];
                for (size_t k = 0; k < cv.size(); ++ k) {
                    size_t idx_from = cps[cv[k]].point_idx;
                    size_t idx_to   = cps[cv[(k + 1) % cv.size()]].point_idx;
                    double coincident = 0.;
                    for (size_t i = idx_from; i != idx_to && coincident <= max_coincident; ) {
                        const Point &prev = contour[i];
                        if (++ i == contour.size())
                            i = 0;
                        Vec2d  seg = (contour[i] - prev).cast<double>();
                        double len = seg.norm();
                        if (len <= 0.)
                            continue;
                        Point mid((prev + contour[i]) / 2);
                        auto [dist, line_idx, np] = distancer.distance_from_lines_extra<false>(mid);
                        if (dist < dist_colliding) {
                            Vec2d frag = (fragment_lines[line_idx].b - fragment_lines[line_idx].a).cast<double>();
                            double frag_len = frag.norm();
                            if (frag_len > 0. && std::abs(seg.dot(frag)) > cos_parallel * len * frag_len)
                                coincident += len;
                        }
                    }
                    if (coincident > max_coincident)
                        gap_blocked[c][k] = 1;
                }
            }
        }

        // Gap k of a contour joins its k-th and (k+1 modulo m)-th vertex along the contour.
        std::vector<std::vector<char>>   gap_taken(graph.boundary.size());
        std::vector<std::vector<size_t>> gap_edge(graph.boundary.size()); // (contour, gap) -> edge index
        std::vector<unsigned>            gap_degree(n_vertices, 0);
        for (size_t c = 0; c < contour_vertices.size(); ++ c) {
            gap_taken[c].assign(contour_vertices[c].size(), 0);
            gap_edge[c].assign(contour_vertices[c].size(), std::numeric_limits<size_t>::max());
        }
        auto take_gap = [&contour_vertices, &gap_taken, &gap_edge, &gap_degree, &edges, &add_edge, &gap_blocked](size_t c, size_t k, bool force_blocked = false) {
            if (gap_blocked[c][k] && ! force_blocked)
                // Re-extrusion of a coincident fragment - this gap may never be selected. Callers
                // (the initial phase and the sector flips) just leave a defect here; the repair
                // machinery and the Euler augmentation handle it like any other deleted gap.
                // force_blocked is the trail-closure LAST RESORT only (pass 3a (c) below).
                return;
            const std::vector<size_t> &cv = contour_vertices[c];
            size_t v1 = cv[k];
            size_t v2 = cv[(k + 1) % cv.size()];
            if (gap_edge[c][k] != std::numeric_limits<size_t>::max() && ! edges[gap_edge[c][k]].active)
                // Re-activate a previously released gap edge.
                edges[gap_edge[c][k]].active = true;
            else {
                gap_edge[c][k] = edges.size();
                add_edge(v1, v2, true, c, k);
            }
            gap_taken[c][k] = 1;
            ++ gap_degree[v1];
            ++ gap_degree[v2];
        };
        auto release_gap = [&contour_vertices, &gap_taken, &gap_edge, &gap_degree, &edges](size_t c, size_t k) {
            const std::vector<size_t> &cv = contour_vertices[c];
            assert(gap_taken[c][k] && gap_edge[c][k] != std::numeric_limits<size_t>::max());
            edges[gap_edge[c][k]].active = false;
            gap_taken[c][k] = 0;
            -- gap_degree[cv[k]];
            -- gap_degree[cv[(k + 1) % cv.size()]];
        };
        auto gap_length = [&graph, &cps](size_t c, size_t v_from, size_t v_to) -> double {
            double d = cps[v_to].param - cps[v_from].param;
            if (d < 0.)
                d += graph.boundary_params[c].back();
            return d;
        };

        // Pass 1+2: alternating-phase selection with greedy sector flips.
        // With every gap available each boundary contour is a ring and the fragments are chords, so
        // every vertex has degree 3. A selection where every vertex keeps exactly ONE of its two gaps
        // (all degrees even) is an alternating "phase" of kept gaps along the ring; a phase boundary
        // ("defect") makes its vertex odd. The number of trails is max(1, odd/2): a pure connected
        // phase is one closed loop, two defects give one open path, and so on. Strategy: start from
        // the per-contour phase that minimizes the component count, then greedily flip sectors
        // (toggling every gap state inside a range) - a flip merges components across its boundary
        // and flips that start or end at existing defects move or cancel them. Whatever odd vertices
        // survive are paired by the Euler augmentation below (one travel each).
        {
            auto component_labels = [&adjacency, &edges, &standalone, n_vertices](std::vector<int> &comp) -> size_t {
                comp.assign(n_vertices, -1);
                std::vector<size_t> stack;
                int                 count = 0;
                for (size_t v = 0; v < n_vertices; ++ v) {
                    if (standalone[v / 2] || comp[v] >= 0)
                        continue;
                    comp[v] = count;
                    stack.assign(1, v);
                    while (! stack.empty()) {
                        size_t u = stack.back();
                        stack.pop_back();
                        for (size_t e : adjacency[u])
                            if (edges[e].active) {
                                size_t w = edges[e].v1 == u ? edges[e].v2 : edges[e].v1;
                                if (comp[w] < 0) {
                                    comp[w] = count;
                                    stack.emplace_back(w);
                                }
                            }
                    }
                    ++ count;
                }
                return size_t(count);
            };
            auto count_odd = [&contour_vertices, &gap_degree]() -> size_t {
                size_t odd = 0;
                for (const std::vector<size_t> &cv : contour_vertices)
                    for (size_t v : cv)
                        if ((gap_degree[v] % 2) == 0)
                            ++ odd;
                return odd;
            };
            // Cost of a selection, in TRAVEL terms at G-code export. A component with all degrees
            // even comes out as ONE CLOSED loop: the exporter enters it wherever the toolhead
            // happens to arrive (free seam), so it costs one short hop. A component with 2k odd
            // vertices comes out as k OPEN trails whose two fixed ends the toolhead must reach and
            // leave EXACTLY there, wherever the construction dropped them - on the real part those
            // forced approaches were 60-290mm each, repeated identically on every layer. An open
            // trail is therefore priced as `open_trail_cost` closed pieces: the selection prefers
            // splitting into a couple of closed loops over one open trail (e.g. a RING region can
            // only close as two stacked serpentine cycles), but does not shatter the surface into
            // arbitrarily many pieces. Note that splitting a component CAN reduce the cost when it
            // splits the odd vertices as well (releasing the one bridge gap between the two ends of
            // an open ring trail turns it into two closed loops).
            auto count_trails = [&contour_vertices, &gap_degree, &component_labels, open_trail_cost]() -> size_t {
                sp_profile_count(&SPProfile::trails_calls);
                std::vector<int> comp;
                size_t n_comp = component_labels(comp);
                if (n_comp == 0)
                    return 0;
                std::vector<size_t> odd(n_comp, 0);
                for (const std::vector<size_t> &cv : contour_vertices)
                    for (size_t v : cv)
                        if ((gap_degree[v] % 2) == 0)
                            ++ odd[size_t(comp[v])];
                size_t cost = 0;
                for (size_t o : odd)
                    cost += o == 0 ? size_t(1) : open_trail_cost * (o / 2);
                return cost;
            };
            auto toggle_gap = [&contour_vertices, &gap_taken, &take_gap, &release_gap](size_t c, size_t k) {
                gap_taken[c][k] ? release_gap(c, k) : take_gap(c, k);
            };
            auto toggle_range = [&contour_vertices, &toggle_gap](size_t c, size_t first, size_t len) {
                const size_t m = contour_vertices[c].size();
                for (size_t l = 0; l < len; ++ l)
                    toggle_gap(c, (first + l) % m);
            };

            // Exact min-pieces solve for a SINGLE-contour island: with 0 defects the selection must
            // alternate (2 candidates); fixing a defect PAIR determines the whole selection up to the
            // same phase bit (the alternation propagates across every non-defect vertex and holds at
            // a defect). The full space is 2 + 2*C(m,2) candidates, small enough to enumerate, and
            // the greedy passes below cannot reach many of its optima: from k closed loops down to
            // one open trail the count_trails cost rises before it falls, which a strictly improving
            // search never crosses (measured on the fumidai H layers: 9 pieces greedy vs 1 exact).
            // Under wall lining (lightning) the cost model carries the max-wall-coverage tie-break
            // as its FINAL criterion, mirroring the greedy swap below. The solver used to be skipped
            // there, leaving the greedy - whose landing spot depends on the contour's point-0
            // ROTATION on degenerate inputs (a junction fragment lying ON the contour): identical
            // three-fragment layers of the real part flipped between the 1-trail mega loop (full
            // wall hug) and 2 closed blobs reached by 130-360mm travels, three layers out of sixty.
            bool exact_solved = false;
            const bool lining_tiebreak = wall_lining && final_emission;
            if (contour_vertices.size() == 1 && contour_vertices[0].size() >= 4 &&
                contour_vertices[0].size() <= 160 && (contour_vertices[0].size() % 2) == 0) {
                SPTimer sp_timer_(SPProfile::phExactSolve);
                const std::vector<size_t> &cv = contour_vertices[0];
                const size_t m = cv.size();
                // Fragment (chord) connectivity is selection-independent: precompute per-vertex pairs.
                std::vector<std::pair<size_t, size_t>> chord_pairs; // ring positions
                {
                    std::vector<size_t> pos_of(n_vertices, std::numeric_limits<size_t>::max());
                    for (size_t p = 0; p < m; ++ p)
                        pos_of[cv[p]] = p;
                    for (size_t i = 0; i < n_fragments; ++ i)
                        if (! standalone[i])
                            chord_pairs.emplace_back(pos_of[2 * i], pos_of[2 * i + 1]);
                }
                std::vector<size_t> uf(m);
                auto solve_components = [&](const std::vector<char> &sel) -> size_t {
                    std::iota(uf.begin(), uf.end(), 0);
                    auto find = [&](size_t x) {
                        while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
                        return x;
                    };
                    for (const auto &cp : chord_pairs)
                        uf[find(cp.first)] = find(cp.second);
                    for (size_t k = 0; k < m; ++ k)
                        if (sel[k])
                            uf[find(k)] = find((k + 1) % m);
                    size_t comps = 0;
                    for (size_t v = 0; v < m; ++ v)
                        if (find(v) == v)
                            ++ comps;
                    return comps;
                };
                // Build the selection determined by a defect set (ring positions) and the phase bit.
                // sel[k] is the state of the gap between vertex k and k+1; crossing a NON-defect
                // vertex flips it, a defect keeps it. Consistent iff the wrap parity matches.
                auto build_sel = [&](size_t da, size_t db, bool phase, std::vector<char> &sel) -> bool {
                    bool cur = phase;
                    for (size_t k = 0; k < m; ++ k) {
                        sel[k] = cur;
                        const size_t v = (k + 1) % m;
                        if (v != da && v != db)
                            cur = ! cur;
                    }
                    const bool v0_defect = (da == 0 || db == 0);
                    return v0_defect ? (sel[0] == sel[m - 1]) : (sel[0] != sel[m - 1]);
                };
                auto vpt = [&](size_t pos) -> const Point & {
                    const size_t v = cv[pos];
                    return graph.boundary[cps[v].contour_idx][cps[v].point_idx];
                };
                // Cost: pieces first, then blocked gaps taken (each is a stretch of doubled bead),
                // then open ends, then the mouth span (shorter = cheaper arrival if unclosed); on
                // the final lightning emission, ties break toward the selection covering MORE wall
                // (the lining "second wall" - material is explicitly not a concern on pellet).
                struct ExactBest { size_t comps, blocked, defects; double mouth, coverage; std::vector<char> sel; };
                ExactBest best { std::numeric_limits<size_t>::max(), 0, 0, 0., -1., {} };
                std::vector<char> sel(m);
                auto consider = [&](size_t da, size_t db, bool phase) {
                    if (! build_sel(da, db, phase, sel))
                        return;
                    const size_t comps = solve_components(sel);
                    size_t blocked_used = 0;
                    for (size_t k = 0; k < m; ++ k)
                        if (sel[k] && gap_blocked[0][k])
                            ++ blocked_used;
                    const size_t ndef  = (da == db) ? 0 : 2;
                    const double mouth = ndef ? (vpt(da) - vpt(db)).cast<double>().norm() : 0.;
                    double       cov   = 0.;
                    if (lining_tiebreak)
                        for (size_t k = 0; k < m; ++ k)
                            if (sel[k])
                                cov += gap_length(0, cv[k], cv[(k + 1) % m]);
                    if (comps < best.comps ||
                        (comps == best.comps && (blocked_used < best.blocked ||
                         (blocked_used == best.blocked && (ndef < best.defects ||
                          (ndef == best.defects && (mouth < best.mouth ||
                           (lining_tiebreak && mouth == best.mouth && cov > best.coverage)))))))) {
                        best = { comps, blocked_used, ndef, mouth, cov, sel };
                    }
                };
                // 0-defect candidates: the sentinel matches no vertex, so the alternation runs the
                // whole ring (the two pure phases).
                const size_t no_defect = std::numeric_limits<size_t>::max();
                for (int phase = 0; phase < 2; ++ phase)
                    consider(no_defect, no_defect, phase != 0);
                for (size_t da = 0; da < m; ++ da)
                    for (size_t db = da + 1; db < m; ++ db)
                        for (int phase = 0; phase < 2; ++ phase)
                            consider(da, db, phase != 0);
                if (! best.sel.empty()) {
                    for (size_t k = 0; k < m; ++ k)
                        if (best.sel[k])
                            take_gap(0, k, /* force_blocked */ gap_blocked[0][k] != 0);
                    exact_solved = true;
                    if (::getenv("GINGER_SINGLE_PATH_DEBUG") != nullptr)
                        std::fprintf(stderr, "[SPEXACT] m=%zu pieces=%zu blocked=%zu defects=%zu mouth=%.1fmm coverage=%.1fmm\n",
                                     m, best.comps, best.blocked, best.defects, best.mouth * SCALING_FACTOR,
                                     best.coverage * SCALING_FACTOR);
                }
            }

            // Initial alternating phase per contour.
            if (! exact_solved) {
                SPTimer sp_timer_(SPProfile::phInitPhase);
                for (size_t c = 0; c < contour_vertices.size(); ++ c)
                    if (contour_vertices[c].size() >= 2)
                        for (size_t k = 0; k < contour_vertices[c].size(); k += 2)
                            if (k + 1 < contour_vertices[c].size() || (contour_vertices[c].size() % 2) == 0)
                                take_gap(c, k);
            }
            // Extruded wall coverage of one contour's current phase (taken gap length).
            auto contour_coverage = [&contour_vertices, &gap_taken, &gap_length](size_t c) -> double {
                const std::vector<size_t> &cv = contour_vertices[c];
                double cov = 0.;
                for (size_t k = 0; k < cv.size(); ++ k)
                    if (gap_taken[c][k])
                        cov += gap_length(c, cv[k], cv[(k + 1) % cv.size()]);
                return cov;
            };
            // Greedy per-contour phase swap (toggle all gaps of one contour) while it helps.
            // WALL LINING (final lightning emission): the two phases of a contour often cost the
            // same in trails - e.g. a lone tree rooted on the wall gives one phase with two tiny
            // arcs and one with the whole wall hug. Demand-driven lightning leaves whole bands of
            // layers with such lone trees, and the tiny-arc phase drops the inner lining bead
            // ("second wall") that every high-demand layer has: banding on the inner surface and
            // no rail carrying the walk to the wall seam (rib). On ties, prefer the phase that
            // covers MORE wall - material is explicitly not a concern (pellet printing).
            if (! exact_solved) {
                SPTimer sp_timer_(SPProfile::phPhaseSwap);
                size_t trails = count_trails();
                for (size_t c = 0; c < contour_vertices.size(); ++ c) {
                    const size_t m = contour_vertices[c].size();
                    if (m < 2)
                        continue;
                    const size_t odds_before = wall_lining ? count_odd() : 0;
                    const double cov_before  = wall_lining ? contour_coverage(c) : 0.;
                    toggle_range(c, 0, m);
                    size_t trails_swapped = count_trails();
                    if (trails_swapped < trails)
                        trails = trails_swapped;
                    else if (wall_lining && final_emission && trails_swapped == trails &&
                             count_odd() == odds_before && contour_coverage(c) > cov_before)
                        ; // equal cost, more wall covered: keep the lining phase
                    else
                        toggle_range(c, 0, m); // revert
                }
            }

            // Greedy sector flips. Candidate sector boundaries: gaps adjacent to defect vertices and
            // deleted gaps on a component frontier; a sector is any range between two candidates of
            // the same contour. Accept the flip that lexicographically improves
            // (components, odd vertices, flipped range length).
            for (size_t guard = 0; ! exact_solved && guard < n_vertices + 16; ++ guard) {
                SPTimer sp_timer_(SPProfile::phSectorFlips);
                sp_profile_count(&SPProfile::flip_iters);
                std::vector<int> comp;
                component_labels(comp);
                size_t trails = count_trails();
                size_t odds   = count_odd();
                if (trails <= 1 && odds == 0)
                    break;
                size_t best_c = 0, best_first = 0, best_len = 0;
                size_t best_trails = trails, best_odds = odds;
                for (size_t c = 0; c < contour_vertices.size(); ++ c) {
                    const std::vector<size_t> &cv = contour_vertices[c];
                    const size_t m = cv.size();
                    if (m < 2)
                        continue;
                    // Candidate boundary gap positions on this contour.
                    std::vector<size_t> cand;
                    for (size_t pos = 0; pos < m; ++ pos) {
                        if ((gap_degree[cv[pos]] % 2) == 0) {
                            // defect vertex: both its gaps qualify as boundaries
                            cand.emplace_back((pos + m - 1) % m);
                            cand.emplace_back(pos);
                        }
                        if (! gap_taken[c][pos] && comp[cv[pos]] != comp[cv[(pos + 1) % m]]) {
                            // deleted frontier gap
                            cand.emplace_back(pos);
                            cand.emplace_back((pos + 1) % m);
                        }
                    }
                    std::sort(cand.begin(), cand.end());
                    cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
                    if (cand.size() < 2)
                        continue;
                    if (cand.size() > 48)
                        // Keep the search bounded on huge islands; the guard loop iterates anyway.
                        cand.resize(48);
                    for (size_t a = 0; a < cand.size(); ++ a)
                        for (size_t b = 0; b < cand.size(); ++ b) {
                            if (a == b)
                                continue;
                            size_t first = cand[a];
                            size_t len   = (cand[b] + m - cand[a]) % m;
                            if (len == 0 || len >= m)
                                continue;
                            sp_profile_count(&SPProfile::flip_cands);
                            toggle_range(c, first, len);
                            size_t trails2 = count_trails();
                            size_t odds2   = count_odd();
                            toggle_range(c, first, len); // revert
                            if (trails2 < best_trails ||
                                (trails2 == best_trails && odds2 < best_odds) ||
                                (trails2 == best_trails && odds2 == best_odds && best_len != 0 && len < best_len)) {
                                best_c = c; best_first = first; best_len = len;
                                best_trails = trails2; best_odds = odds2;
                            }
                        }
                }
                if (best_len == 0 || (best_trails == trails && best_odds >= odds))
                    break;
                toggle_range(best_c, best_first, best_len);
            }

            // Pass 3a: the flips above minimize the trail / defect COUNT, but they leave the surviving
            // defects wherever the search stopped, and every defect pair still costs one travel move
            // (a virtual edge below) whose LENGTH nobody optimized - measured on the real part, those
            // were 60-290mm jumps at a fixed, arrival-independent spot. Two mitigations, both pure
            // extrusion (no travel, no re-extrusion):
            //
            // (a) free-run closure: when two defects are joined by a run of consecutive FREE gaps, take
            //     the whole run. The run's interior vertices gain degree 2 (parity kept), the two ends
            //     gain 1 each -> both defects resolved, and every component the run touches merges into
            //     one, so the trail count can only drop. The run is extruded along the inner wall like
            //     any other gap. Shortest runs first; a run longer than a quarter of its contour is
            //     rejected (a near-full wall-hug is worse than the travel it saves). The flip search
            //     above can miss these: its candidate list is capped and a blocked gap inside a range
            //     silently breaks a flip.
            //
            // (b) defect sliding: pair the remaining defects like the virtual pairing below will
            //     (greedy nearest, per component) and walk them toward each other one gap at a time.
            //     Toggling a single gap flips the parity of exactly its two end vertices, i.e. it
            //     moves the defect to the adjacent vertex. Taking an untaken gap only ever merges
            //     components (always safe); releasing a taken gap may disconnect the serpentine, so
            //     that step is validated with count_trails() and rolled back when it hurts. A blocked
            //     gap stops the walk. Sliding does not remove the final travel move, but it shrinks
            //     it - and once the two ends are within stitch range, run_trail below closes the
            //     trail into a LOOP whose seam the G-code generator places freely (that is the real
            //     prize: a closed sparse path is entered wherever the toolhead happens to arrive).
            if (final_emission && ! exact_solved) {
            size_t sp_runs_closed = 0, sp_slide_steps = 0;
            {
            SPTimer sp_timer_(SPProfile::phFreeRunClosure);
            for (;;) {
                size_t best_c = 0, best_first = 0, best_len = 0;
                double best_cost = std::numeric_limits<double>::max();
                for (size_t c = 0; c < contour_vertices.size(); ++ c) {
                    const std::vector<size_t> &cv = contour_vertices[c];
                    const size_t m = cv.size();
                    if (m < 2)
                        continue;
                    // Free runs hug the wall with clean (non-overlapped) bead; a quarter contour is
                    // the conservative default, the user's anchor length raises it (unlimited for
                    // Davide: the wall-hug connection IS the desired behaviour, material is not a
                    // concern on these prints).
                    const double max_run = std::max(0.25 * graph.boundary_params[c].back(), anchor_max);
                    std::vector<size_t> defects;
                    for (size_t k = 0; k < m; ++ k)
                        if ((gap_degree[cv[k]] % 2) == 0)
                            defects.emplace_back(k);
                    for (size_t a = 0; a + 1 < defects.size(); ++ a)
                        for (size_t b = a + 1; b < defects.size(); ++ b)
                            for (int dir = 0; dir < 2; ++ dir) {
                                const size_t from = dir ? defects[b] : defects[a];
                                const size_t to   = dir ? defects[a] : defects[b];
                                const size_t len  = (to + m - from) % m;
                                if (len == 0 || len >= m)
                                    continue;
                                const double cost = gap_length(c, cv[from], cv[to]);
                                if (cost > max_run || cost >= best_cost)
                                    continue;
                                bool free_run = true;
                                for (size_t l = 0; l < len && free_run; ++ l) {
                                    const size_t k = (from + l) % m;
                                    free_run = ! gap_taken[c][k] && ! gap_blocked[c][k];
                                }
                                if (free_run) {
                                    best_cost = cost; best_c = c; best_first = from; best_len = len;
                                }
                            }
                }
                if (best_len == 0)
                    break;
                const size_t m = contour_vertices[best_c].size();
                for (size_t l = 0; l < best_len; ++ l)
                    take_gap(best_c, (best_first + l) % m);
                ++ sp_runs_closed;
            }
            } // free-run timer scope
            {
                SPTimer sp_timer_(SPProfile::phDefectSlide);
                std::vector<int> comp;
                component_labels(comp);
                constexpr size_t no_pos = std::numeric_limits<size_t>::max();
                // vertex -> its position along its contour (index into contour_vertices[c]).
                std::vector<std::pair<size_t, size_t>> vpos(n_vertices, { no_pos, 0 });
                for (size_t c = 0; c < contour_vertices.size(); ++ c)
                    for (size_t k = 0; k < contour_vertices[c].size(); ++ k)
                        vpos[contour_vertices[c][k]] = { c, k };
                auto defect_point = [&graph, &cps](size_t v) -> const Point& {
                    return graph.boundary[cps[v].contour_idx][cps[v].point_idx];
                };
                std::vector<std::vector<size_t>> defects_by_comp;
                for (const std::vector<size_t> &cv : contour_vertices)
                    for (size_t v : cv)
                        if ((gap_degree[v] % 2) == 0) {
                            if (defects_by_comp.size() <= size_t(comp[v]))
                                defects_by_comp.resize(size_t(comp[v]) + 1);
                            defects_by_comp[size_t(comp[v])].emplace_back(v);
                        }
                for (std::vector<size_t> &defs : defects_by_comp)
                    while (defs.size() >= 2) {
                        // Nearest pair first, mirroring the virtual pairing of pass 3b.
                        size_t bi = 0, bj = 1;
                        double bd = std::numeric_limits<double>::max();
                        for (size_t i = 0; i < defs.size(); ++ i)
                            for (size_t j = i + 1; j < defs.size(); ++ j) {
                                const double d = (defect_point(defs[j]) - defect_point(defs[i])).cast<double>().squaredNorm();
                                if (d < bd) { bd = d; bi = i; bj = j; }
                            }
                        size_t va = defs[bi], vb = defs[bj];
                        defs.erase(defs.begin() + bj);
                        defs.erase(defs.begin() + bi);
                        bool closed = false;
                        for (int who = 0; who < 2 && ! closed; ++ who) {
                            size_t self  = who ? vb : va;
                            size_t other = who ? va : vb;
                            for (int guard2 = 0; guard2 < 512; ++ guard2) {
                                const auto [c, k] = vpos[self];
                                if (c == no_pos)
                                    break;
                                const std::vector<size_t> &cv = contour_vertices[c];
                                const size_t m = cv.size();
                                if (m < 2)
                                    break;
                                const double d_cur = (defect_point(other) - defect_point(self)).cast<double>().norm();
                                size_t best_gap = no_pos, best_to = 0;
                                double best_d   = d_cur;
                                for (int dir = 0; dir < 2; ++ dir) {
                                    const size_t gk = dir ? (k + m - 1) % m : k;
                                    const size_t vt = dir ? cv[(k + m - 1) % m] : cv[(k + 1) % m];
                                    if (vt == self || gap_blocked[c][gk])
                                        continue;
                                    const double d = (defect_point(other) - defect_point(vt)).cast<double>().norm();
                                    if (d < best_d - SCALED_EPSILON) { best_d = d; best_gap = gk; best_to = vt; }
                                }
                                if (best_gap == no_pos)
                                    break;
                                const bool   releases      = gap_taken[c][best_gap] != 0;
                                const size_t trails_before = releases ? count_trails() : 0;
                                const size_t odds_before   = count_odd();
                                toggle_gap(c, best_gap);
                                if (releases && count_trails() > trails_before) {
                                    toggle_gap(c, best_gap); // roll back: it would split the serpentine
                                    break;
                                }
                                ++ sp_slide_steps;
                                sp_profile_count(&SPProfile::slide_steps);
                                if (count_odd() + 2 <= odds_before) {
                                    // Stepped onto another defect: both resolved, the trail closed here.
                                    closed = true;
                                    break;
                                }
                                self = best_to;
                            }
                        }
                    }
            }

            // (c) LAST RESORT: the surviving pairs sit behind arcs the earlier passes cannot use -
            // BLOCKED gaps (the arc runs parallel to a racetrack hugging the wall: taking it is a
            // stretch of overlapped bead) and/or TAKEN gaps (already serving as serpentine links).
            // On the real part these are the top-ring layers, whose 3-metre trails stay open with a
            // 30-140mm mouth that costs a ~250mm fixed-end arrival travel on EVERY layer. Fix by
            // TOGGLING a whole arc between the two defects: a range toggle flips the parity of
            // exactly its two boundary vertices (both defects -> both resolved), releasing the taken
            // gaps inside (the serpentine re-routes; under the seam-free cost splitting into CLOSED
            // pieces is acceptable) and taking the untaken ones, including short blocked stretches
            // (force_blocked). Guards: the forced overlapped-bead length is hard-capped, and the
            // toggle is reverted unless the defect pair is resolved without raising the cost.
            {
            SPTimer sp_timer_(SPProfile::phLastResort);
            for (;;) {
                // Overlap budget for the forced blocked stretches: at least 25 line widths, and
                // beyond that whatever the user's infill-anchor length allows (Davide runs it
                // unlimited: closing the trail into a loop outranks material use on pellet).
                const double max_blocked_take = std::max(25. * line_w, anchor_max);
                bool applied = false;
                // Candidate arcs, shortest first, so the rewiring stays local.
                struct Arc3c { size_t c, first, len; double cost; };
                std::vector<Arc3c> cand;
                for (size_t c = 0; c < contour_vertices.size(); ++ c) {
                    const std::vector<size_t> &cv = contour_vertices[c];
                    const size_t m = cv.size();
                    if (m < 2)
                        continue;
                    std::vector<size_t> defects;
                    for (size_t k = 0; k < m; ++ k)
                        if ((gap_degree[cv[k]] % 2) == 0)
                            defects.emplace_back(k);
                    for (size_t a = 0; a + 1 < defects.size(); ++ a)
                        for (size_t b = a + 1; b < defects.size(); ++ b)
                            for (int dir = 0; dir < 2; ++ dir) {
                                const size_t from = dir ? defects[b] : defects[a];
                                const size_t to   = dir ? defects[a] : defects[b];
                                const size_t len  = (to + m - from) % m;
                                if (len == 0 || len >= m)
                                    continue;
                                double blocked_take = 0.;
                                for (size_t l = 0; l < len; ++ l) {
                                    const size_t k = (from + l) % m;
                                    if (gap_blocked[c][k] && ! gap_taken[c][k])
                                        blocked_take += gap_length(c, cv[k], cv[(k + 1) % m]);
                                }
                                if (blocked_take <= max_blocked_take)
                                    cand.push_back({ c, from, len, gap_length(c, cv[from], cv[to]) });
                            }
                }
                std::sort(cand.begin(), cand.end(), [](const Arc3c &l, const Arc3c &r) { return l.cost < r.cost; });
                for (const Arc3c &a : cand) {
                    const std::vector<size_t> &cv = contour_vertices[a.c];
                    const size_t m = cv.size();
                    // The defect pair may already be resolved by a previous toggle.
                    if ((gap_degree[cv[a.first]] % 2) != 0 || (gap_degree[cv[(a.first + a.len) % m]] % 2) != 0)
                        continue;
                    const size_t trails_before = count_trails();
                    const size_t odds_before   = count_odd();
                    auto flip_range = [&]() {
                        for (size_t l = 0; l < a.len; ++ l) {
                            const size_t k = (a.first + l) % m;
                            if (gap_taken[a.c][k])
                                release_gap(a.c, k);
                            else
                                take_gap(a.c, k, /* force_blocked */ true);
                        }
                    };
                    flip_range();
                    if (count_odd() + 2 <= odds_before && count_trails() <= trails_before) {
                        ++ sp_runs_closed;
                        applied = true;
                        break;
                    }
                    flip_range(); // revert
                }
                if (! applied)
                    break;
            }
            } // last-resort timer scope
            if (::getenv("GINGER_SINGLE_PATH_DEBUG") != nullptr) {
                std::fprintf(stderr, "[SPCLOSE] runs_closed=%zu slide_steps=%zu odds_left=%zu\n",
                             sp_runs_closed, sp_slide_steps, count_odd());
                for (const std::vector<size_t> &cv : contour_vertices)
                    for (size_t v : cv)
                        if ((gap_degree[v] % 2) == 0) {
                            const Point &p = graph.boundary[cps[v].contour_idx][cps[v].point_idx];
                            std::fprintf(stderr, "[SPDEFECT] v=%zu contour=%zu at (%.1f, %.1f) gap_taken(prev,next)=(%d,%d) gap_blocked(prev,next)=(%d,%d)\n",
                                         v, cps[v].contour_idx, p.x() * SCALING_FACTOR, p.y() * SCALING_FACTOR,
                                         [&]{ const auto pr = std::find(contour_vertices[cps[v].contour_idx].begin(), contour_vertices[cps[v].contour_idx].end(), v);
                                              const size_t k = size_t(pr - contour_vertices[cps[v].contour_idx].begin());
                                              const size_t m = contour_vertices[cps[v].contour_idx].size();
                                              return int(gap_taken[cps[v].contour_idx][(k + m - 1) % m]); }(),
                                         [&]{ const auto pr = std::find(contour_vertices[cps[v].contour_idx].begin(), contour_vertices[cps[v].contour_idx].end(), v);
                                              const size_t k = size_t(pr - contour_vertices[cps[v].contour_idx].begin());
                                              return int(gap_taken[cps[v].contour_idx][k]); }(),
                                         [&]{ const auto pr = std::find(contour_vertices[cps[v].contour_idx].begin(), contour_vertices[cps[v].contour_idx].end(), v);
                                              const size_t k = size_t(pr - contour_vertices[cps[v].contour_idx].begin());
                                              const size_t m = contour_vertices[cps[v].contour_idx].size();
                                              return int(gap_blocked[cps[v].contour_idx][(k + m - 1) % m]); }(),
                                         [&]{ const auto pr = std::find(contour_vertices[cps[v].contour_idx].begin(), contour_vertices[cps[v].contour_idx].end(), v);
                                              const size_t k = size_t(pr - contour_vertices[cps[v].contour_idx].begin());
                                              return int(gap_blocked[cps[v].contour_idx][k]); }());
                        }
            }
            } // if (final_emission)
        }

        // Pass 3b: Euler augmentation. The stack-based Hierholzer below is only valid on Eulerian
        // components (all degrees even, or exactly two odd ones when starting at an odd vertex);
        // anything else corrupts the vertex/edge association and materializes retraced segments
        // (double extrusion). Pair ALL remaining odd-degree vertices of each component with virtual
        // edges - a virtual edge is never extruded, it splits the trail there (one travel move), which
        // is exactly the topological lower bound. Components without odd vertices come out as closed
        // loops, components with 2k odd vertices as k open trails.
        {
            SPTimer sp_timer_(SPProfile::phAugmentation);
            // Component labels (BFS over active edges).
            std::vector<int> comp(n_vertices, -1);
            int              n_comp = 0;
            {
                std::vector<size_t> stack;
                for (size_t v = 0; v < n_vertices; ++ v) {
                    if (standalone[v / 2] || comp[v] >= 0)
                        continue;
                    comp[v] = n_comp;
                    stack.assign(1, v);
                    while (! stack.empty()) {
                        size_t u = stack.back();
                        stack.pop_back();
                        for (size_t e : adjacency[u])
                            if (edges[e].active) {
                                size_t w = edges[e].v1 == u ? edges[e].v2 : edges[e].v1;
                                if (comp[w] < 0) {
                                    comp[w] = n_comp;
                                    stack.emplace_back(w);
                                }
                            }
                    }
                    ++ n_comp;
                }
            }
            // Odd-degree vertices per component (degree = 1 fragment + gap_degree -> odd when
            // gap_degree is even). A virtual edge is where the trail gets split, i.e. where the
            // printer travels: pair the odd vertices greedily by EUCLIDEAN distance so that every
            // travel move is as short as possible.
            std::vector<std::vector<size_t>> odd_by_comp(n_comp);
            for (size_t v = 0; v < n_vertices; ++ v)
                if (! standalone[v / 2] && (gap_degree[v] % 2) == 0)
                    odd_by_comp[size_t(comp[v])].emplace_back(v);
            for (std::vector<size_t> &odd : odd_by_comp) {
                assert((odd.size() % 2) == 0);
                while (odd.size() >= 2) {
                    size_t best_i = 0, best_j = 1;
                    double best_d = std::numeric_limits<double>::max();
                    for (size_t i = 0; i < odd.size(); ++ i)
                        for (size_t j = i + 1; j < odd.size(); ++ j) {
                            const Point &pi = graph.boundary[cps[odd[i]].contour_idx][cps[odd[i]].point_idx];
                            const Point &pj = graph.boundary[cps[odd[j]].contour_idx][cps[odd[j]].point_idx];
                            double d = (pj - pi).cast<double>().squaredNorm();
                            if (d < best_d) {
                                best_d = d;
                                best_i = i;
                                best_j = j;
                            }
                        }
                    sp_profile_count(&SPProfile::augment_pairs);
                    adjacency[odd[best_i]].emplace_back(edges.size());
                    adjacency[odd[best_j]].emplace_back(edges.size());
                    edges.push_back({ odd[best_i], odd[best_j], false, true, 0, 0, true, false });
                    // best_j > best_i: erase in this order to keep indices valid.
                    odd.erase(odd.begin() + best_j);
                    odd.erase(odd.begin() + best_i);
                }
            }
        }

        // Pass 4: extract Eulerian trails (Hierholzer) and materialize them into polylines.
        std::vector<size_t> cursor(n_vertices, 0);
        auto next_unused = [&adjacency, &edges, &cursor](size_t v) -> int {
            const std::vector<size_t> &lst = adjacency[v];
            size_t                    &cur = cursor[v];
            while (cur < lst.size() && (edges[lst[cur]].used || ! edges[lst[cur]].active))
                ++ cur;
            return cur < lst.size() ? int(lst[cur]) : -1;
        };
        auto vertex_point = [&graph, &cps](size_t v) -> const Point& {
            return graph.boundary[cps[v].contour_idx][cps[v].point_idx];
        };
        // Mouth-stitch limit for nearly-closed trails: ends this close get joined by one extruded
        // segment so the trail is emitted as a closed loop (seam freely placeable at export). A few
        // line spacings covers ends facing each other across a hole / rib corridor, which the defect
        // sliding above brings together but can never merge exactly (different contours).
        const double stitch_max = final_emission ? 2.5 * line_w : 0.;
        // Virtual edges are extruded (bridged) instead of split whenever physically sound. Up to
        // 1.5 line widths no check is needed: too short to lay more doubled bead than a legal gap
        // arc is allowed anyway. Beyond that the PHYSICAL rule applies (no length policy): the
        // bridge must stay inside the island and must not retrace an extruded fragment.
        const double bridge_free = final_emission ? 1.5 * line_w : 0.;
        size_t sp_bridged = 0;
        double sp_bridged_len = 0.;
        std::vector<Line> bridge_frag_lines;
        std::optional<AABBTreeLines::LinesDistancer<Line>> bridge_dist;
        auto bridge_valid = [&](const Point &a, const Point &b) -> bool {
            if (! final_emission)
                return false;
            const Vec2d  v   = (b - a).cast<double>();
            const double len = v.norm();
            if (len <= 0.)
                return true;
            {
                sp_profile_count(&SPProfile::clipper_calls);
                Lines  kept = intersection_ln(Line(a, b), island_region());
                double tot  = 0.;
                for (const Line &l : kept)
                    tot += l.length();
                if (tot + SCALED_EPSILON < 0.999 * len)
                    return false;
            }
            if (! bridge_dist) {
                for (size_t i = 0; i < n_fragments; ++ i)
                    if (! standalone[i])
                        for (size_t k = 1; k < infill_ordered[i].size(); ++ k)
                            bridge_frag_lines.emplace_back(infill_ordered[i].points[k - 1], infill_ordered[i].points[k]);
                bridge_dist.emplace(bridge_frag_lines);
            }
            if (bridge_frag_lines.empty())
                return true;
            const Vec2d  dir     = v / len;
            const double step    = 0.5 * line_w;
            const double cos_par = 0.90630779; // cos 25deg
            double coinc = 0.;
            for (double s = 0.5 * step; s < len && coinc <= 1.5 * line_w; s += step) {
                const Point p((a.cast<double>() + dir * s).cast<coord_t>());
                const auto [d, idx, np] = bridge_dist->distance_from_lines_extra<false>(p);
                if (std::abs(d) < 0.8 * line_w) {
                    const Vec2d  t  = (bridge_frag_lines[size_t(idx)].b - bridge_frag_lines[size_t(idx)].a).cast<double>();
                    const double tn = t.norm();
                    if (tn > 0. && std::abs(dir.dot(t)) > cos_par * tn)
                        coinc += step;
                }
            }
            return coinc <= 1.5 * line_w;
        };
        auto run_trail = [&adjacency, &edges, &cps, &graph, &infill_ordered, &polylines_out, &next_unused, &vertex_point, stitch_max, bridge_free, &bridge_valid, &sp_bridged, &sp_bridged_len](size_t start) {
            std::vector<std::pair<size_t, int>> stack, trail; // (vertex, edge used to arrive)
            stack.emplace_back(start, -1);
            while (! stack.empty()) {
                std::pair<size_t, int> top = stack.back();
                int e = next_unused(top.first);
                if (e < 0) {
                    trail.emplace_back(top);
                    stack.pop_back();
                } else {
                    edges[size_t(e)].used = true;
                    stack.emplace_back(edges[size_t(e)].v1 == top.first ? edges[size_t(e)].v2 : edges[size_t(e)].v1, e);
                }
            }
            if (trail.size() < 2)
                return;
            std::reverse(trail.begin(), trail.end());
            Polylines pieces;
            Polyline  pl;
            pl.points.emplace_back(vertex_point(trail.front().first));
            for (size_t i = 1; i < trail.size(); ++ i) {
                size_t                v_from = trail[i - 1].first;
                size_t                v_to   = trail[i].first;
                const SinglePathEdge &e      = edges[size_t(trail[i].second)];
                if (e.is_virtual) {
                    const double jump = (vertex_point(v_to) - vertex_point(v_from)).cast<double>().norm();
                    if (jump <= bridge_free || bridge_valid(vertex_point(v_from), vertex_point(v_to))) {
                        // Bridge: extrude across the split instead of traveling (a hop costs a
                        // retract/wipe cycle and an ERS transition; the bead costs nothing on
                        // pellet). Also the only way to join defects on DIFFERENT contours,
                        // which no gap arc can ever connect.
                        pl.points.emplace_back(vertex_point(v_to));
                        ++ sp_bridged;
                        sp_bridged_len += jump;
                    } else {
                        // Trail split point: never extruded, the printer travels here.
                        if (pl.size() > 1)
                            pieces.emplace_back(std::move(pl));
                        pl = Polyline();
                        pl.points.emplace_back(vertex_point(v_to));
                    }
                } else if (e.is_gap)
                    single_path_append_arc(pl.points, graph.boundary[e.contour_idx],
                                           cps[v_from].point_idx, cps[v_to].point_idx, /* forward */ v_from == e.v1);
                else {
                    const Polyline &frag = infill_ordered[v_from / 2];
                    if ((v_from & 1) == 0)
                        pl.points.insert(pl.points.end(), frag.points.begin() + 1, frag.points.end());
                    else
                        pl.points.insert(pl.points.end(), frag.points.rbegin() + 1, frag.points.rend());
                }
            }
            if (pl.size() > 1)
                pieces.emplace_back(std::move(pl));
            // The circuit starts at an arbitrary vertex: when it was split by virtual edges, the first
            // and the last piece are the two halves of one and the same trail - join them back.
            if (pieces.size() > 1 && pieces.front().points.front() == pieces.back().points.back()) {
                pieces.back().points.insert(pieces.back().points.end(), pieces.front().points.begin() + 1, pieces.front().points.end());
                pieces.front() = std::move(pieces.back());
                pieces.pop_back();
            }
            // Close a nearly-closed piece: extrude one short segment across the mouth so the polyline
            // is closed and gets emitted as an ExtrusionLoop downstream - the G-code generator then
            // starts this whole trail wherever the toolhead arrives (a fixed pair of open ends was the
            // single biggest source of long, arrival-independent travels on the real part).
            if (stitch_max > 0.) {
                const bool sp_debug = ::getenv("GINGER_SINGLE_PATH_DEBUG") != nullptr;
                for (Polyline &piece : pieces)
                    if (piece.size() > 2 && piece.points.front() != piece.points.back()) {
                        const double mouth = (piece.points.back() - piece.points.front()).cast<double>().norm();
                        if (mouth <= stitch_max)
                            piece.points.emplace_back(piece.points.front());
                        else if (sp_debug)
                            std::fprintf(stderr, "[SPOPEN] mouth=%.1fmm len=%.1fmm\n",
                                         mouth * SCALING_FACTOR, piece.length() * SCALING_FACTOR);
                    }
            }
            append(polylines_out, std::move(pieces));
        };
        // After the Euler augmentation every component is a circuit; any vertex with unused edges may
        // start it. A circuit containing k virtual edges materializes into k open trails.
        {
            SPTimer sp_timer_(SPProfile::phHierholzerEmit);
            for (size_t v = 0; v < n_vertices; ++ v)
                if (! standalone[v / 2] && next_unused(v) >= 0)
                    run_trail(v);
        }
        if (sp_bridged > 0 && ::getenv("GINGER_SINGLE_PATH_DEBUG") != nullptr)
            std::fprintf(stderr, "[SPBRIDGE] bridged=%zu total=%.1fmm\n", sp_bridged, sp_bridged_len * SCALING_FACTOR);
    }

    // Emit the fragments that could not take part in the graph.
    for (size_t i = 0; i < n_fragments; ++ i)
        if (standalone[i] && infill_ordered[i].size() > 1)
            polylines_out.emplace_back(std::move(infill_ordered[i]));

    // Close-range weld of the emitted pieces (splice, per Davide). A residual closed loop next to
    // another piece costs two chainer hops per layer (enter at the free seam, hop back out); welding
    // it in costs two extruded links instead. Link budget 2.5 line widths: below that the doubled
    // stretch where the diverging links leave the shared junction stays within the coincidence the
    // blocked rule already tolerates on a legal gap arc.
    if (final_emission && polylines_out.size() - out_begin > 1) {
        SPTimer sp_timer_(SPProfile::phJoinWeld);
        Polylines tail(std::make_move_iterator(polylines_out.begin() + out_begin),
                       std::make_move_iterator(polylines_out.end()));
        polylines_out.erase(polylines_out.begin() + out_begin, polylines_out.end());
        const size_t before_join = tail.size();
        // Join OPEN pieces whose ends nearly touch: a trail split re-emitted as two pieces sharing
        // an almost-exact endpoint otherwise survives as a sub-bead travel move. The joint segment
        // is extruded; 1.5 line widths keeps it inside the tolerated coincidence.
        const double join_max2 = (1.5 * line_w) * (1.5 * line_w);
        for (bool joined = true; joined; ) {
            joined = false;
            for (size_t i = 0; i < tail.size() && ! joined; ++ i) {
                Polyline &a = tail[i];
                if (a.size() < 2 || a.points.front() == a.points.back())
                    continue;
                for (size_t j = i + 1; j < tail.size(); ++ j) {
                    Polyline &b = tail[j];
                    if (b.size() < 2 || b.points.front() == b.points.back())
                        continue;
                    const double d_bf = (a.points.back()  - b.points.front()).cast<double>().squaredNorm();
                    const double d_bb = (a.points.back()  - b.points.back()).cast<double>().squaredNorm();
                    const double d_ff = (a.points.front() - b.points.front()).cast<double>().squaredNorm();
                    const double d_fb = (a.points.front() - b.points.back()).cast<double>().squaredNorm();
                    const double dmin = std::min(std::min(d_bf, d_bb), std::min(d_ff, d_fb));
                    if (dmin > join_max2)
                        continue;
                    if      (dmin == d_bb) b.reverse();
                    else if (dmin == d_ff) a.reverse();
                    else if (dmin == d_fb) { a.reverse(); b.reverse(); }
                    a.points.insert(a.points.end(),
                                    a.points.back() == b.points.front() ? b.points.begin() + 1 : b.points.begin(),
                                    b.points.end());
                    tail.erase(tail.begin() + j);
                    joined = true;
                    break;
                }
            }
        }
        // Weld residual pieces into the walk under the physical rule only (no length policy):
        // the search is bounded by the island extent, acceptance by inside-island + no-retrace.
        const size_t before_weld = tail.size();
        BoundingBox  bb;
        for (const Polygon &p : island_region())
            bb.merge(get_extents(p));
        const double search_reach = std::max((bb.max - bb.min).cast<double>().norm(), 10. * line_w);
        single_path_splice_loops(tail, search_reach, line_w, &island_region());
        if (tail.size() != before_join && ::getenv("GINGER_SINGLE_PATH_DEBUG") != nullptr)
            std::fprintf(stderr, "[SPWELD] pieces %zu -> %zu (join %zu, weld %zu)\n",
                         before_join, tail.size(), before_join - before_weld, before_weld - tail.size());
        append(polylines_out, std::move(tail));
    }
}

// Fill::connect_infill() of a single path.
static void pellet_connect_infill(Polylines &&infill_ordered, const std::vector<const Polygon*> &boundary_src, const BoundingBox &bbox, Polylines &polylines_out, const double spacing, const FillParams &params)
{
    // Cura-style single-path infill: multiline_fill() produces closed rings whose seam vertex can fall
    // inside the fill surface. intersection_pl() then splits such a ring into two open fragments that meet
    // at the seam - an interior point which can never be projected onto the boundary graph below, leaving
    // the fragments unconnectable. Stitch fragments sharing an exact endpoint back together first; this is
    // always valid (no travel, no extra extrusion) wherever the shared point lies.
    if (params.connect_polygons && infill_ordered.size() > 1) {
        for (bool stitched = true; stitched; ) {
            stitched = false;
            for (size_t i = 0; i < infill_ordered.size() && ! stitched; ++ i) {
                Polyline &a = infill_ordered[i];
                if (a.empty() || a.points.front() == a.points.back())
                    continue;
                for (size_t j = i + 1; j < infill_ordered.size(); ++ j) {
                    Polyline &b = infill_ordered[j];
                    if (b.empty() || b.points.front() == b.points.back())
                        continue;
                    if      (a.points.back()  == b.points.front()) {}
                    else if (a.points.back()  == b.points.back())  b.reverse();
                    else if (a.points.front() == b.points.front()) a.reverse();
                    else if (a.points.front() == b.points.back())  { a.reverse(); b.reverse(); }
                    else continue;
                    a.points.insert(a.points.end(), b.points.begin() + 1, b.points.end());
                    b.points.clear();
                    stitched = true;
                    break;
                }
            }
        }
        infill_ordered.erase(std::remove_if(infill_ordered.begin(), infill_ordered.end(), [](const Polyline &pl) { return pl.empty(); }), infill_ordered.end());
        if (infill_ordered.empty())
            return;
    }

    // Deviate a fill-line stretch that grazes the boundary (Davide's green line): a stretch running
    // nearly tangent to the contour inside the collision distance makes gap_blocked veto the whole
    // arc under it - on the H part the only arcs that could weld the leg cells into the serpentine
    // (a 157mm scanline tangent to each leg fillet for ~27mm). Re-route just that stretch to sit
    // exactly one line width off the boundary: bead beside bead, the arc becomes legal, and the
    // endpoints stay put so the boundary graph is untouched. Interior stretches only - line ends
    // legitimately land on the contour. NOT under wall lining (lightning): there a wall-hugging
    // stretch is the PRODUCT - the racetrack lining is the "second wall" fused to the perimeter -
    // while on scanline patterns it is a geometric accident. Same signature, opposite meaning.
    // Not in GingerSlicer: also not for lines that are doubled already. There the outer line of a pair belongs
    // at the wall, and moving it inwards puts it on top of its partner.
    if (params.connect_polygons && ! params.sparse_wall_lining && (params.multiline == 1 || params.multiline_intermediate)) {
        const double line_w = params.flow.scaled_width() > 0 ? double(params.flow.scaled_width()) : scale_(spacing);
        Lines bnd;
        for (const Polygon *p : boundary_src)
            append(bnd, p->lines());
        if (! bnd.empty() && line_w > 0.) {
            AABBTreeLines::LinesDistancer<Line> wall(bnd);
            const double d_trip    = 0.8 * line_w;  // the gap_blocked collision distance
            const double d_target  = line_w;        // deviated stretch: one bead off the wall
            const double end_guard = 2.0 * line_w;
            const double scan_step = 0.5 * line_w;
            const double min_run   = 1.5 * line_w;  // the gap_blocked coincidence threshold
            auto point_at = [](const Polyline &pl, double s) -> Point {
                for (size_t i = 0; i + 1 < pl.size(); ++ i) {
                    const double l = (pl.points[i + 1] - pl.points[i]).cast<double>().norm();
                    if (s <= l || i + 2 == pl.size()) {
                        const double t = l > 0. ? std::min(1., s / l) : 0.;
                        return Point((pl.points[i].cast<double>() * (1. - t) + pl.points[i + 1].cast<double>() * t).cast<coord_t>());
                    }
                    s -= l;
                }
                return pl.points.back();
            };
            // Direction of the polyline SEGMENT containing arc length s - same walk as point_at.
            // The riding test must compare segment vs segment (as gap_blocked does): a forward
            // difference taken across a pattern corner points into the next flank and would break
            // a legitimate grazing run right where the trapezoid wave folds.
            auto seg_dir_at = [](const Polyline &pl, double s) -> Vec2d {
                for (size_t i = 0; i + 1 < pl.size(); ++ i) {
                    const Vec2d  v = (pl.points[i + 1] - pl.points[i]).cast<double>();
                    const double l = v.norm();
                    if (s <= l || i + 2 == pl.size())
                        return v;
                    s -= l;
                }
                return Vec2d(0., 0.);
            };
            size_t sp_deviated = 0;
            for (Polyline &pl : infill_ordered) {
                if (pl.size() < 2)
                    continue;
                const double len = pl.length();
                if (len <= 2. * end_guard + min_run)
                    continue;
                // Scan the interior for grazing runs. Same riding metric as gap_blocked: a
                // sample counts only when the line also runs PARALLEL (<25deg) to the projected
                // boundary segment - an angled near-miss (a concave spike reaching toward the
                // line) is not a graze and must not trigger a reroute.
                std::vector<std::pair<double, double>> runs;
                double run_start = -1.;
                for (double s = end_guard; s <= len - end_guard + 0.5 * scan_step; s += scan_step) {
                    const Point q = point_at(pl, s);
                    const auto [d, li, np] = wall.distance_from_lines_extra<false>(q);
                    bool grazing = std::abs(d) < d_trip;
                    if (grazing) {
                        const Line  &bl = bnd[size_t(li)];
                        const Vec2d  bt = (bl.b - bl.a).cast<double>();
                        const Vec2d  ct = seg_dir_at(pl, s);
                        const double bn = bt.norm(), cn = ct.norm();
                        grazing = bn > 0. && cn > 0. && std::abs(ct.dot(bt)) > 0.90630779 * bn * cn; // cos 25deg
                    }
                    if (grazing) {
                        if (run_start < 0.)
                            run_start = s;
                    } else if (run_start >= 0.) {
                        if (s - run_start > min_run)
                            runs.emplace_back(run_start, s);
                        run_start = -1.;
                    }
                }
                if (run_start >= 0. && len - end_guard - run_start > min_run)
                    runs.emplace_back(run_start, len - end_guard);
                if (runs.empty())
                    continue;
                // Compute the replacement points per run - the offset direction comes from the
                // projected boundary SEGMENT's left normal (material is always to the left of a
                // Slic3r contour/hole), which stays stable at distance ~0 where the
                // point-to-projection direction does not - and validate them against the OTHER
                // fill lines: at high densities the deviated stretch could land on the next
                // scanline. A colliding run keeps its original geometry (its arc simply stays
                // blocked, exactly as before this pass existed).
                std::vector<Points> repl(runs.size());
                {
                    std::vector<Line> other_lines;
                    for (const Polyline &pl2 : infill_ordered)
                        if (&pl2 != &pl)
                            for (size_t i2 = 0; i2 + 1 < pl2.size(); ++ i2)
                                other_lines.emplace_back(pl2.points[i2], pl2.points[i2 + 1]);
                    std::optional<AABBTreeLines::LinesDistancer<Line>> others;
                    if (! other_lines.empty())
                        others.emplace(other_lines);
                    for (size_t r = 0; r < runs.size(); ++ r) {
                        double coinc = 0.; // parallel-coincident stretch vs the other fill lines
                        for (double s = runs[r].first; s <= runs[r].second + 1e-9 && coinc <= 1.5 * line_w; s += scan_step) {
                            const Point  q = point_at(pl, std::min(s, runs[r].second));
                            const auto [d, li, np] = wall.distance_from_lines_extra<false>(q);
                            const Line  &bl  = bnd[size_t(li)];
                            Vec2d        dir = (bl.b - bl.a).cast<double>();
                            const double dn  = dir.norm();
                            if (dn <= 0.)
                                continue;
                            const Vec2d nrm(-dir.y() / dn, dir.x() / dn); // left normal = inward
                            const Point dev((Vec2d(np.x(), np.y()) + nrm * d_target).cast<coord_t>());
                            if (others) {
                                // Same physical rule as everywhere else: only RIDING another line
                                // is a collision - parallel (<25deg) closer than 0.8 bead for more
                                // than 1.5 bead accumulated. Passing near a chord end at an angle
                                // is the normal neighborhood of the fillet and must not veto.
                                const auto [od, oi, onp] = others->distance_from_lines_extra<false>(dev);
                                if (std::abs(od) < 0.8 * line_w) {
                                    const Line  &ol = (*others).get_line(size_t(oi));
                                    const Vec2d  ot = (ol.b - ol.a).cast<double>();
                                    const double on = ot.norm();
                                    if (on > 0. && std::abs(dir.dot(ot)) > 0.90630779 * dn * on) // cos 25deg
                                        coinc += scan_step;
                                }
                            }
                            if (repl[r].empty() || (dev - repl[r].back()).cast<double>().norm() > 0.2 * line_w)
                                repl[r].emplace_back(dev);
                        }
                        if (coinc > 1.5 * line_w)
                            repl[r].clear(); // would ride another line: keep the original geometry
                    }
                }
                {
                    std::vector<std::pair<double, double>> keep;
                    std::vector<Points>                    keep_repl;
                    for (size_t r = 0; r < runs.size(); ++ r)
                        if (! repl[r].empty()) {
                            keep.emplace_back(runs[r]);
                            keep_repl.emplace_back(std::move(repl[r]));
                        }
                    runs = std::move(keep);
                    repl = std::move(keep_repl);
                }
                if (runs.empty())
                    continue;
                // Rebuild: original vertices outside the runs, the precomputed points inside.
                Points  out;
                out.reserve(pl.size() + runs.size() * 32);
                double  acc = 0.;
                size_t  ri  = 0;
                bool    ri_emitted = false;
                out.emplace_back(pl.points.front());
                for (size_t i = 0; i + 1 < pl.size(); ++ i) {
                    const double l = (pl.points[i + 1] - pl.points[i]).cast<double>().norm();
                    const double s1 = acc + l;
                    while (ri < runs.size() && runs[ri].first < s1) {
                        if (! ri_emitted) {
                            for (const Point &dev : repl[ri])
                                if (out.empty() || (dev - out.back()).cast<double>().norm() > 0.2 * line_w)
                                    out.emplace_back(dev);
                            ri_emitted = true;
                        }
                        if (runs[ri].second <= s1 + 1e-9) {
                            ++ ri;
                            ri_emitted = false;
                        } else
                            break;
                    }
                    const bool inside_run = ri < runs.size() && runs[ri].first <= s1 && runs[ri].second >= s1;
                    if (! inside_run && (pl.points[i + 1] - out.back()).cast<double>().norm() > 0.)
                        out.emplace_back(pl.points[i + 1]);
                    acc = s1;
                }
                if (out.back() != pl.points.back())
                    out.emplace_back(pl.points.back());
                if (out.size() >= 2) {
                    pl.points = std::move(out);
                    ++ sp_deviated;
                }
            }
            if (sp_deviated > 0 && ::getenv("GINGER_SINGLE_PATH_DEBUG") != nullptr)
                std::fprintf(stderr, "[SPDEVIATE] lines=%zu\n", sp_deviated);
        }
    }

    // The whole inner wall can be traced, so the boundary next to a line is not trimmed.
    BoundaryInfillGraph graph = create_boundary_infill_graph(infill_ordered, boundary_src, bbox, spacing, true);
    connect_infill_single_path(std::move(infill_ordered), graph, spacing, polylines_out, ! params.multiline_intermediate,
                               params.flow.scaled_width() > 0 ? double(params.flow.scaled_width()) : scale_(spacing),
                               double(scale_(params.anchor_length_max)), params.sparse_wall_lining);
}

// Fill::chain_or_connect_infill() of a single path.
static void pellet_chain_or_connect_infill(Polylines &&infill_ordered, const ExPolygon &boundary, Polylines &polylines_out, const double spacing, const FillParams &params)
{
    const double line_w = params.flow.scaled_width() > 0 ? double(params.flow.scaled_width()) : scale_(spacing);

    // (2, BEFORE connect) OPEN closed loops that run along the inner wall, so connect_infill can
    // stitch them into the single path via boundary arcs. multiline>=2 turns a real lightning
    // sub-tree that REACHES the wall into a closed racetrack; connect_infill drops closed loops as
    // standalone, leaving the sub-tree as a separate fragment reached by a travel even though it
    // grazes the wall (the natural connection path). Cutting the loop open at its wall-nearest
    // vertex gives two adjacent endpoints on the wall, which the boundary graph then connects.
    // This applies to a LONE racetrack too: its cut ends project onto the boundary and the Euler
    // connector re-closes the trail through the wall arc, so the loop comes back closed WITH a
    // wall anchor (two approach beads + the arc). A lone tree in the band between two walls used
    // to float unanchored, reached by a ~100-150mm travel on 55 consecutive layers of the real
    // part. (An old guard skipped lone loops because the pre-closure connector could not re-close
    // a self-loop; the closure passes made that obsolete.)
    if (params.connect_polygons && ! infill_ordered.empty()) {
        Lines bnd = boundary.contour.lines();
        for (const Polygon &h : boundary.holes)
            append(bnd, h.lines());
        if (! bnd.empty()) {
            AABBTreeLines::LinesDistancer<Line> wall(bnd);
            // Cut radius: racetracks within the user's infill-anchor reach of the wall are
            // opened so the connector can weld them into the walk via boundary arcs - the
            // approach from the cut vertex to the wall is EXTRUDED (an anchor bead), which
            // on pellet printers beats the travel it replaces (a lone tree pocket 20-30mm
            // off the wall used to stay a separate island reached by a 160mm travel).
            // The radius honours the user's anchor setting AS IS - Davide sets it unlimited
            // and explicitly does not care about material use ("preferiamo estrudere"); an
            // earlier 12-line-width sanity cap silently overrode it and made identical
            // islands weld on some layers and travel on others.
            const double near_wall = std::max(1.5 * line_w, double(scale_(params.anchor_length_max)));
            const bool sp_cut_debug = ::getenv("GINGER_SINGLE_PATH_DEBUG") != nullptr;
            // An endpoint shared by two or more open fragments is an interior JUNCTION of one
            // tree (lightning fragments split at branch points): the fragments already chain
            // there, so the junction needs no anchor. Extending it gave every sharing fragment
            // its own bead to the SAME nearest wall point - coincident mandatory edges the
            // Euler trail was then FORCED to extrude twice (out-and-back full-flow spikes,
            // ~200 on the real part). Only a UNIQUE floating end is a true dead end that
            // needs the approach bead to enter the boundary graph.
            std::map<Point, int> open_end_count;
            for (const Polyline &pl : infill_ordered)
                if (pl.points.size() >= 2 && pl.points.front() != pl.points.back()) {
                    ++ open_end_count[pl.points.front()];
                    ++ open_end_count[pl.points.back()];
                }
            if (sp_cut_debug) {
                BoundingBox bb = get_extents(boundary.contour);
                std::fprintf(stderr, "[SPCUT] z=%.2f call frags=%zu contour_pts=%zu holes=%zu bbox=(%.1f,%.1f)-(%.1f,%.1f)\n",
                             0., infill_ordered.size(), boundary.contour.points.size(), boundary.holes.size(),
                             bb.min.x() * SCALING_FACTOR, bb.min.y() * SCALING_FACTOR,
                             bb.max.x() * SCALING_FACTOR, bb.max.y() * SCALING_FACTOR);
                if (const char *zenv = ::getenv("GINGER_SPCUT_Z"); zenv != nullptr && std::abs(0. - atof(zenv)) < 0.7)
                    for (const Polygon &h : boundary.holes) {
                        BoundingBox hb = get_extents(h);
                        std::fprintf(stderr, "[SPCUT] z=%.2f   hole n=%zu bbox=(%.1f,%.1f)-(%.1f,%.1f)\n",
                                     0., h.points.size(),
                                     hb.min.x() * SCALING_FACTOR, hb.min.y() * SCALING_FACTOR,
                                     hb.max.x() * SCALING_FACTOR, hb.max.y() * SCALING_FACTOR);
                    }
            }
            for (Polyline &pl : infill_ordered) {
                if (pl.points.size() < 4 || pl.points.front() != pl.points.back()) {
                    // OPEN fragment (multiline stub, tree arm): the boundary-graph projection
                    // radius is EPSILON, so an end that does not lie exactly ON the wall makes
                    // the whole fragment unconnectable (standalone -> its own travel). Extend
                    // each floating end with a straight anchor bead to its nearest wall point,
                    // within the user's anchor reach: the end then projects and the connector
                    // welds the fragment into the walk.
                    if (pl.points.size() >= 2 && pl.points.front() != pl.points.back()) {
                        const Point orig_front = pl.points.front();
                        const Point orig_back  = pl.points.back();
                        int    extended  = 0;
                        double dbg_d[2]  = { -1., -1. };
                        for (int side = 0; side < 2; ++ side) {
                            const Point &end = side ? pl.points.back() : pl.points.front();
                            if (auto it = open_end_count.find(end); it != open_end_count.end() && it->second > 1)
                                continue; // interior junction: fragments chain here, a bead would print twice
                            auto [d, li, np] = wall.distance_from_lines_extra<false>(end);
                            dbg_d[side] = std::abs(d);
                            if (std::abs(d) <= double(SCALED_EPSILON) || std::abs(d) >= near_wall)
                                continue;
                            const Point anchor(coord_t(std::round(np.x())), coord_t(std::round(np.y())));
                            if (anchor == (side ? pl.points.front() : pl.points.back()))
                                continue; // degenerate: both ends onto the same wall point
                            if (side)
                                pl.points.emplace_back(anchor);
                            else
                                pl.points.insert(pl.points.begin(), anchor);
                            ++ extended;
                        }
                        if (sp_cut_debug)
                            std::fprintf(stderr, "[SPCUT] z=%.2f open n=%zu ends (%.1f,%.1f)d=%.1f (%.1f,%.1f)d=%.1f len=%.1f extended=%d\n",
                                         0., pl.points.size(),
                                         orig_front.x() * SCALING_FACTOR, orig_front.y() * SCALING_FACTOR, dbg_d[0] * SCALING_FACTOR,
                                         orig_back.x() * SCALING_FACTOR, orig_back.y() * SCALING_FACTOR, dbg_d[1] * SCALING_FACTOR,
                                         pl.length() * SCALING_FACTOR, extended);
                    }
                    continue;
                }
                size_t best_i = 0;
                double best_d = std::numeric_limits<double>::max();
                for (size_t k = 0; k + 1 < pl.points.size(); ++ k) {
                    auto [d, line_idx, np] = wall.distance_from_lines_extra<false>(pl.points[k]);
                    if (std::abs(d) < best_d) { best_d = std::abs(d); best_i = k; }
                }
                // A LONE loop that already hugs the wall (the single spliced loop of the
                // trapezoidal pipeline) is a perfect closed path with a free seam: leave it.
                // Cut a lone loop only when it floats AWAY from the wall and needs the
                // anchor; with company, cut whenever within reach so the weld can happen.
                const bool lone = infill_ordered.size() == 1;
                if (sp_cut_debug) {
                    const char *verdict = (best_d < near_wall && (! lone || best_d > 1.5 * line_w)) ? "CUT" : "keep";
                    std::fprintf(stderr, "[SPCUT] z=%.2f loop n=%zu at (%.1f,%.1f) len=%.1f best_d=%.1f near_wall=%.1f lone=%d -> %s\n",
                                 0., pl.points.size(), pl.points.front().x() * SCALING_FACTOR, pl.points.front().y() * SCALING_FACTOR,
                                 pl.length() * SCALING_FACTOR, best_d * SCALING_FACTOR, near_wall * SCALING_FACTOR, lone ? 1 : 0, verdict);
                }
                if (best_d < near_wall && (! lone || best_d > 1.5 * line_w)) {
                    const size_t n   = pl.points.size() - 1; // closed: last == first
                    const Point  p_a = pl.points[best_i];
                    const Point  p_b = pl.points[(best_i + n - 1) % n];
                    // The graph projection radius is EPSILON: an end that merely comes NEAR
                    // the wall never enters the boundary graph. EXTEND both cut ends with a
                    // straight approach bead to their nearest wall points, so they lie ON
                    // the contour and the connector can weld the tree into the walk - this
                    // is the anchor Davide asks for ("lo sparse si ancora al wall"); a tree
                    // floating mid-band used to stay a separate island reached by a travel.
                    auto [da, ia, npa] = wall.distance_from_lines_extra<false>(p_a);
                    auto [db, ib, npb] = wall.distance_from_lines_extra<false>(p_b);
                    const Point a_a(coord_t(std::round(npa.x())), coord_t(std::round(npa.y())));
                    const Point a_b(coord_t(std::round(npb.x())), coord_t(std::round(npb.y())));
                    if (a_a != a_b) {
                        pl.points.pop_back();                                            // drop duplicated closing vertex
                        std::rotate(pl.points.begin(), pl.points.begin() + best_i, pl.points.end()); // open at the wall-nearest vertex
                        if ((p_a - a_a).cast<double>().squaredNorm() > double(SCALED_EPSILON) * double(SCALED_EPSILON))
                            pl.points.insert(pl.points.begin(), a_a);
                        if ((p_b - a_b).cast<double>().squaredNorm() > double(SCALED_EPSILON) * double(SCALED_EPSILON))
                            pl.points.emplace_back(a_b);
                    }
                }
            }
        }
    }

    const size_t out_start = polylines_out.size();
    Fill::connect_infill(std::move(infill_ordered), boundary, polylines_out, spacing, params);

    // (1, AFTER connect) Remove tiny isolated STRAY fragments from the connector OUTPUT (open OR
    // closed). Post-connection these are the final isolated pieces: connect_infill has already
    // stitched everything it could, so a leftover whose whole extent is < 1.5 line widths in BOTH
    // axes is a negligible lightning stub that would otherwise print as a separate fragment reached
    // by a long travel (the "micro loops" on the real part - some come out OPEN, so closure can't
    // be required). Filtering the OUTPUT (not the input) is what makes it robust: it never touches
    // the short scanlines of line patterns that connect_infill joins into the path. Real small
    // islands ("feet", ~8 mm) and the big interior trees (tens of mm) are kept.
    if (params.connect_polygons && line_w > 0.) {
        const double max_stray = 1.5 * line_w;
        polylines_out.erase(std::remove_if(polylines_out.begin() + out_start, polylines_out.end(),
            [max_stray](const Polyline &pl) {
                if (pl.size() < 2)
                    return true;
                const BoundingBox bb = pl.bounding_box();
                return double(std::max(bb.size().x(), bb.size().y())) < max_stray;
            }), polylines_out.end());
    }
}

void pellet_single_path_lines(Polylines &&lines, const ExPolygon &surface, Polylines &polylines_out, double spacing,
                              const FillParams &params, double min_length)
{
    if (params.multiline > 1) {
        // Join before doubling. The joined line is not printed itself, so only the number of its pieces counts.
        FillParams row_params = params;
        row_params.multiline_intermediate = true;
        Polylines connected;
        for (const ExPolygon &inner : offset_ex(surface, -float(scale_((0.5 * params.multiline + 0.15) * spacing)))) {
            Polylines rows = intersection_pl(lines, inner);
            if (rows.empty())
                continue;
            Polylines joined;
            Fill::connect_infill(std::move(rows), inner, joined, spacing, row_params);
            // With an even count a closed line would double into two loops: open it. With an odd count the
            // line itself is printed too and must stay closed, so that it joins the loops around it.
            if (params.multiline % 2 == 0)
                for (Polyline &pl : joined)
                    if (pl.size() > 3 && pl.points.front() == pl.points.back())
                        pl.points.pop_back();
            multiline_fill(joined, params, float(spacing));
            single_path_splice_loops(joined, scale_(4. * spacing * params.multiline), scale_(spacing), nullptr);
            append(connected, std::move(joined));
        }
        if (connected.empty())
            multiline_fill(lines, params, float(spacing)); // too narrow to join, not too narrow to fill
        else
            lines = std::move(connected);
    }

    // Half a line off the wall, so the path along the wall does not overlap it. GingerSlicer keeps only the
    // first island of a surface that this splits; here each island gets its path.
    ExPolygons islands = offset_ex(surface, -float(scale_(0.5 * spacing)));
    if (islands.empty())
        islands = { surface };
    const size_t first = polylines_out.size();
    for (const ExPolygon &island : islands) {
        Polylines cut = intersection_pl(lines, island);
        cut.erase(std::remove_if(cut.begin(), cut.end(), [min_length](const Polyline &pl) { return pl.size() < 2 || pl.length() < min_length; }), cut.end());
        if (! cut.empty())
            Fill::chain_or_connect_infill(std::move(cut), island, polylines_out, spacing, params);
    }
    for (size_t i = first; i < polylines_out.size(); ++ i)
        polylines_out[i].remove_duplicate_points();
}
