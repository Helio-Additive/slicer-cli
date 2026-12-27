// From GingerSlicer (https://github.com/gingeradditive/GingerSlicer, AGPL-3.0, commit 0df904f1),
// src/libslic3r/GCode.cpp: the order of parts, walls and infill in single path mode, so that the nozzle travels little.
// Included by GCode.cpp inside namespace Slic3r. Used for pellet printers only.

// Order islands into a short OPEN travel tour that begins at `start` (the current nozzle position).
// Each island is described by a set of candidate points (`cand[i]`, a downsampled cloud of its
// extrusion points) so the tour cost uses the real NEAREST APPROACH to each island, not a blurred
// centroid (a centroid mis-orders large/elongated or interlocking islands). Greedy nearest-neighbour
// seed picks, at each step, the unvisited island whose closest candidate is nearest to the current
// point and enters there; a 2-opt pass over the chosen entry points then refines the open tour.
// Islands used to print in fixed construction order, which made every layer jump back across the whole
// part (the same long diagonal repeated on every layer). Fills `entry[i]` = the entry point chosen for
// island i (used to orient the wall seam / look-ahead). Returns a permutation of [0, cand.size()).
static std::vector<size_t> order_islands_tour(const std::vector<std::vector<Point>> &cand, const Point &start, std::vector<Point> &entry)
{
    const size_t n = cand.size();
    entry.assign(n, start);
    std::vector<size_t> order;
    order.reserve(n);
    if (n == 0)
        return order;

    auto nearest_in = [](const std::vector<Point> &pts, const Point &p, double &d2_out) -> Point {
        double best = std::numeric_limits<double>::max();
        Point  bp   = pts.empty() ? p : pts.front();
        for (const Point &q : pts) {
            double d = (q - p).cast<double>().squaredNorm();
            if (d < best) { best = d; bp = q; }
        }
        d2_out = pts.empty() ? std::numeric_limits<double>::max() : best;
        return bp;
    };

    // Greedy nearest-neighbour seed over the real candidate points.
    std::vector<char> used(n, 0);
    Point cur = start;
    for (size_t k = 0; k < n; ++k) {
        size_t best = 0;
        double bd   = std::numeric_limits<double>::max();
        Point  be   = cur;
        for (size_t i = 0; i < n; ++i)
            if (! used[i]) {
                double d;
                Point  e = nearest_in(cand[i], cur, d);
                if (d < bd) { bd = d; best = i; be = e; }
            }
        used[best]   = 1;
        entry[best]  = be;
        order.push_back(best);
        cur = be;
    }

    // 2-opt over the chosen entry points, open tour anchored at `start` (cap to bound the cost).
    if (n > 2 && n <= 256) {
        auto dist = [](const Point &a, const Point &b) { return std::sqrt((a - b).cast<double>().squaredNorm()); };
        bool improved = true;
        int  guard    = 0;
        while (improved && guard++ < 1000) {
            improved = false;
            for (size_t i = 0; i + 1 < n && ! improved; ++i)
                for (size_t j = i + 1; j < n; ++j) {
                    const Point &A = (i == 0) ? start : entry[order[i - 1]];
                    const Point &B = entry[order[i]];
                    const Point &C = entry[order[j]];
                    const bool   has_succ = j + 1 < n;
                    const Point &D = has_succ ? entry[order[j + 1]] : C;
                    double before = dist(A, B) + (has_succ ? dist(C, D) : 0.);
                    double after  = dist(A, C) + (has_succ ? dist(B, D) : 0.);
                    if (after + SCALED_EPSILON < before) {
                        std::reverse(order.begin() + i, order.begin() + j + 1);
                        improved = true;
                    }
                }
        }
    }
    return order;
}

// The order in which to print the islands, and in entry the point where each one starts. Islands without
// anything to print are left out.
template<class Islands>
static std::vector<size_t> pellet_island_order(const Islands &islands, const Point &start, std::vector<Point> &entry)
{
    std::vector<std::vector<Point>> cand;
    std::vector<size_t>             used;
    for (size_t i = 0; i < islands.size(); ++ i) {
        Points pts;
        for (const auto &reg : islands[i].by_region)
            for (const std::vector<const ExtrusionEntity*> *lst : { &reg.perimeters, &reg.infills })
                for (const ExtrusionEntity *ee : *lst)
                    ee->collect_points(pts);
        if (pts.empty())
            continue;
        // About 32 points per island keep the tour cheap and still show its extent.
        const size_t stride = std::max<size_t>(1, pts.size() / 32);
        used.emplace_back(i);
        cand.emplace_back();
        for (size_t k = 0; k < pts.size(); k += stride)
            cand.back().emplace_back(pts[k]);
    }
    std::vector<Point>  used_entry;
    std::vector<size_t> order = order_islands_tour(cand, start, used_entry);
    entry.assign(islands.size(), start);
    for (size_t &i : order) {
        entry[used[i]] = used_entry[i];
        i = used[i];
    }
    return order;
}

// Enumerate every permissible (entry, exit) connection pair of the region's infill and feed it to
// `consider`. Roles whose infill can be hooked: sparse (erInternalInfill, connected into one
// path/loop) plus the solid surfaces (internal solid, top, bottom). Bridges and ironing are excluded
// (special flow / finishing pass).
static void for_each_infill_connection_candidate(const std::vector<const ExtrusionEntity*> &infills, const std::function<void(const Point &entry, const Point &exit)> &consider)
{
    auto is_connectable = [](ExtrusionRole r) {
        return r == erInternalInfill || r == erSolidInfill || r == erTopSolidInfill || r == erBottomSurface;
    };
    std::function<void(const ExtrusionEntity*)> visit = [&](const ExtrusionEntity *ee) {
        if (const auto *eec = dynamic_cast<const ExtrusionEntityCollection*>(ee)) {
            // A no_sort collection of a connectable role (monotonic solid/top/bottom) is ONE ordered
            // path printed in stored order - treat it as a unit. Its only valid entry is the sequence
            // start (the chainer keeps no_sort order, so the wall seam must land there); the exit is the
            // sequence end. Do NOT recurse into the leaves, or the anchor could grab a mid-sequence line
            // end and the chainer would still begin at first_point -> a real wall->infill travel.
            if (eec->no_sort && ! eec->entities.empty() && is_connectable(eec->entities.front()->role())) {
                consider(eec->first_point(), eec->last_point());
                return;
            }
            for (const ExtrusionEntity *c : eec->entities)
                visit(c);
            return;
        }
        if (! is_connectable(ee->role()))
            return;
        if (const auto *loop = dynamic_cast<const ExtrusionLoop*>(ee)) {
            // Closed loop (connected sparse single path): entry == exit == the chosen seam point.
            Points pts;
            loop->collect_points(pts);
            for (const Point &p : pts)
                consider(p, p);
        } else {
            // Open path: enter at one end, exit at the other (both print directions considered).
            consider(ee->first_point(), ee->last_point());
            consider(ee->last_point(),  ee->first_point());
        }
    };
    for (const ExtrusionEntity *ee : infills)
        visit(ee);
}

static bool infill_connection_anchor(const std::vector<const ExtrusionEntity*> &infills, const Point &from, const Point *to, Point &out)
{
    bool   found     = false;
    double best_cost = std::numeric_limits<double>::max();
    for_each_infill_connection_candidate(infills, [&](const Point &entry, const Point &exit) {
        double cost = (entry - from).cast<double>().norm();
        if (to)
            cost += (exit - *to).cast<double>().norm();
        if (cost < best_cost) { best_cost = cost; out = entry; found = true; }
    });
    return found;
}

// Cheapest infill hook when the wall exits at `from`: min over the candidates of |entry - from|
// (+ |exit - to| with a look-ahead target). Used to PRICE a seam position without committing to it.
static bool infill_connection_min_cost(const std::vector<const ExtrusionEntity*> &infills, const Point &from, const Point *to, double &cost_out)
{
    bool found = false;
    cost_out   = std::numeric_limits<double>::max();
    for_each_infill_connection_candidate(infills, [&](const Point &entry, const Point &exit) {
        double cost = (entry - from).cast<double>().norm();
        if (to)
            cost += (exit - *to).cast<double>().norm();
        if (cost < cost_out) { cost_out = cost; found = true; }
    });
    return found;
}

// The walls of an island, with the loops that a wall rib plan joins replaced by the joined loop.
struct PelletWalls
{
    std::vector<const ExtrusionEntity*>             entities;
    std::vector<std::unique_ptr<ExtrusionLoop>>     owned;
    std::map<const ExtrusionEntity*, const Points*> anchors; // the middle of each rib of a joined loop
};

static PelletWalls pellet_walls(const Layer &layer, const std::vector<const ExtrusionEntity*> &perimeters)
{
    PelletWalls walls;
    if (! layer.wall_ribs.empty()) {
        const std::vector<WallRibMerge> &merges = layer.wall_ribs;
        std::vector<int> merge_of(perimeters.size(), -1);
        std::vector<int> matched(merges.size(), 0);
        std::vector<int> emit_at(merges.size(), -1);
        // A planned key is consumed by AT MOST ONE entity, so a spurious hit can never
        // inflate matched[m] past the plan's size. Counting hits per entity instead let a
        // single stray coincidence look like a broken plan and killed the whole island's
        // ribs - while their corridors had already been carved out of the fill surfaces
        // back in PrintObject::generate_wall_ribs, leaving empty slots in the layer (the
        // stool's first layer: 7 hits against 6 keys, ~200 mm3 of bottom surface missing).
        std::vector<std::vector<char>> key_taken(merges.size());
        std::vector<char>              ambiguous(merges.size(), 0);
        for (size_t m = 0; m < merges.size(); ++ m)
            key_taken[m].assign(merges[m].loop_keys.size(), 0);
        for (size_t i = 0; i < perimeters.size(); ++ i) {
            // Only closed loops can be plan members: generate_wall_ribs builds the plan
            // from the island's ExtrusionLoops alone, while Arachne's OPEN beads go into
            // the obstacle field. Such a bead often starts on a wall loop's first vertex
            // (both come out of the same skeletal graph), and testing every entity made
            // that coincidence count as a match. Worse, had the count still added up, the
            // open bead would have been treated as a consumed member and never printed.
            if (dynamic_cast<const ExtrusionLoop*>(perimeters[i]) == nullptr)
                continue;
            const Point fp = perimeters[i]->first_point();
            for (size_t m = 0; m < merges.size() && merge_of[i] < 0; ++ m)
                for (size_t k = 0; k < merges[m].loop_keys.size(); ++ k)
                    if (merges[m].loop_keys[k] == fp) {
                        // Two distinct loops starting on the same vertex: the key cannot
                        // tell them apart, and consuming the wrong one would print the
                        // other one ON TOP of the merged walk. Flag, never guess.
                        if (key_taken[m][k])
                            ambiguous[m] = 1;
                        else {
                            key_taken[m][k] = 1;
                            merge_of[i]     = int(m);
                            ++ matched[m];
                            emit_at[m]      = int(i);
                        }
                        break;
                    }
        }
        bool merged_any = false;
        std::vector<ExtrusionLoop*> merged_loop(merges.size(), nullptr);
        for (size_t m = 0; m < merges.size(); ++ m) {
            if (matched[m] == 0)
                continue;
            // Use the plan only when every source loop is here AND each was identified
            // unambiguously (guards against island or extruder-override splits). The rib
            // corridors were carved out of the fill surfaces during slicing and cannot be
            // given back here, so a drop leaves the rib slots EMPTY - this has to stay a
            // rare, loud fallback rather than a routine outcome.
            if (ambiguous[m] != 0 || size_t(matched[m]) != merges[m].loop_keys.size()) {
                BOOST_LOG_TRIVIAL(warning) << "single_path_wall_ribs: planned merge "
                    << (ambiguous[m] != 0 ? "is ambiguous (two wall loops share a start vertex)"
                                          : "only partially matched")
                    << " at z=" << (layer.print_z)
                    << " - printing the loops separately; the carved rib corridors stay unfilled";
                if (std::getenv("GINGER_RIBS_DEBUG") != nullptr)
                    std::fprintf(stderr, "[RIBSTAT] gcode z=%.2f merge %zu/%zu keys matched%s -> DROPPED at emission\n",
                                 layer.print_z, size_t(matched[m]), merges[m].loop_keys.size(),
                                 ambiguous[m] != 0 ? " AMBIGUOUS" : "");
                for (size_t i = 0; i < merge_of.size(); ++ i)
                    if (merge_of[i] == int(m))
                        merge_of[i] = -1;
                continue;
            }
            // Flow-preserving re-emission: Arachne may have split a source loop into
            // variable-width paths (the wall thickens where two rings approach - measured
            // 3.2->4.3mm); flattening the merged walk to one uniform flow would underextrude
            // those stretches by up to a third. Attribute every merged segment back to the
            // nearest source path (within ~half a bead) and inherit its width/flow; segments
            // near no source path are the rib links and flow like the DOMINANT source path -
            // the longest across all merged loops, never whatever short special stretch (a
            // bridge, an overhang split) some member loop happens to start with. Runs of
            // equal attribution collapse into one ExtrusionPath, so the common all-uniform
            // case still emits the single path it always did.
            Lines                              src_lines;
            std::vector<const ExtrusionPath *> src_owner;
            const ExtrusionPath               *dom     = nullptr;
            double                             dom_len = -1.;
            for (size_t i = 0; i < perimeters.size(); ++ i)
                if (merge_of[i] == int(m))
                    if (const auto *sl = dynamic_cast<const ExtrusionLoop*>(perimeters[i]))
                        for (const ExtrusionPath &p : sl->paths) {
                            const double plen = p.polyline.length();
                            if (plen > dom_len) {
                                dom_len = plen;
                                dom     = &p;
                            }
                            for (size_t j = 1; j < p.polyline.points.size(); ++ j) {
                                src_lines.emplace_back(p.polyline.points[j - 1].to_point(), p.polyline.points[j].to_point());
                                src_owner.emplace_back(&p);
                            }
                        }
            if (dom == nullptr)
                continue;
            const ExtrusionPath &pth = *dom;
            Points closed = merges[m].merged.points;
            closed.emplace_back(closed.front());
            auto merged = std::make_unique<ExtrusionLoop>();
            if (! src_lines.empty()) {
                AABBTreeLines::LinesDistancer<Line> src_dist(src_lines);
                const double tol = 0.6 * scale_(double(pth.width));
                const ExtrusionPath *cur_attr = nullptr;
                ExtrusionPath       *cur_path = nullptr;
                auto start_path = [&](const ExtrusionPath *attr, const Point &pt) {
                    merged->paths.emplace_back(attr != nullptr ? attr->role() : pth.role(),
                                               attr != nullptr ? attr->mm3_per_mm : pth.mm3_per_mm,
                                               attr != nullptr ? attr->width : pth.width,
                                               attr != nullptr ? attr->height : pth.height);
                    cur_path = &merged->paths.back();
                    cur_path->polyline.points.emplace_back(pt.x(), pt.y(), coord_t(0));
                    cur_attr = attr;
                };
                for (size_t j = 1; j < closed.size(); ++ j) {
                    const Point mid((closed[j - 1] + closed[j]) / 2);
                    auto [d, line_idx, np] = src_dist.distance_from_lines_extra<false>(mid);
                    const ExtrusionPath *attr = std::abs(d) <= tol ? src_owner[size_t(line_idx)] : nullptr;
                    const bool same = cur_path != nullptr &&
                        (attr == cur_attr ||
                         (attr != nullptr && cur_attr != nullptr &&
                          attr->role() == cur_attr->role() && attr->width == cur_attr->width &&
                          attr->height == cur_attr->height && attr->mm3_per_mm == cur_attr->mm3_per_mm));
                    if (! same)
                        start_path(attr, closed[j - 1]);
                    cur_path->polyline.points.emplace_back(closed[j].x(), closed[j].y(), coord_t(0));
                }
            }
            if (merged->paths.empty()) {
                ExtrusionPath path(pth.role(), pth.mm3_per_mm, pth.width, pth.height);
                for (const Point &pt : closed)
                        path.polyline.points.emplace_back(pt.x(), pt.y(), coord_t(0));
                merged->paths.emplace_back(std::move(path));
            }
            walls.owned.emplace_back(std::move(merged));
            merged_loop[m] = walls.owned.back().get();
            if (! merges[m].anchors.empty())
                walls.anchors[merged_loop[m]] = &merges[m].anchors;
            merged_any     = true;
        }
        if (merged_any) {
            walls.entities.reserve(perimeters.size());
            for (size_t i = 0; i < perimeters.size(); ++ i) {
                const int m = merge_of[i];
                if (m < 0 || merged_loop[m] == nullptr)
                    walls.entities.emplace_back(perimeters[i]);
                else if (int(i) == emit_at[m])
                    walls.entities.emplace_back(merged_loop[m]);
                // other merged members: consumed by the merged loop, emit nothing
            }
            return walls;
        }
    }
    walls.entities = perimeters;
    return walls;
}

// Where a wall starts, which is also where it ends: inside a rib if it has one, else, for the last wall, where
// the infill starts, else at the point nearest to the nozzle.
static Point pellet_wall_start(const PelletWalls &walls, const ExtrusionEntity *wall, bool is_last, const Point &cur,
                               const std::vector<const ExtrusionEntity*> *infills, const Point *next_island)
{
    Point seam = cur;
    if (auto it = walls.anchors.find(wall); it != walls.anchors.end()) {
        double best = std::numeric_limits<double>::max();
        for (const Point &a : *it->second) {
            double cost = (a - cur).cast<double>().norm();
            double hook;
            if (is_last && infills != nullptr && infill_connection_min_cost(*infills, a, next_island, hook))
                cost += hook;
            else if (is_last && next_island != nullptr)
                cost += (*next_island - a).cast<double>().norm();
            if (cost < best) {
                best = cost;
                seam = a;
            }
        }
    } else if (is_last && infills != nullptr)
        infill_connection_anchor(*infills, cur, next_island, seam);
    return seam;
}

// Ginger single-path infill router (single_path_mode): print the island's infill as ONE spatial
// chain instead of feature-grouped blocks. Units = the individual continuous paths/loops (sortable
// collections are flattened, no_sort collections stay atomic), routed greedy nearest-entry, plus
// LOOP SUSPENSION: while a closed loop (connected sparse) is being laid down and it passes within
// `touch` of another unprinted unit (a solid divider, a pocket of sparse behind it, a top patch),
// the loop is interrupted right there, the touching cluster is printed (chained on by touch), the
// head returns to the interruption point and the loop is completed. Without this, the big ring
// loop is finished first and the head then travels back across the island to the pocket it passed
// right next to (measured on the real part: 263mm + 49mm at Z=652 for a pocket the loop touches).
std::string GCode::extrude_infill_routed(const std::vector<const ExtrusionEntity*> &extrusions, const char *extrusion_name)
{
    std::string gcode;
    struct Unit {
        const ExtrusionEntity *ee;
        const ExtrusionLoop   *loop;   // != nullptr for closed loops (free entry anywhere)
        bool                   atomic; // no_sort collection: stored order, entered at first_point
        bool                   done;
    };
    std::vector<Unit> units;
    std::function<void(const ExtrusionEntity *)> flatten = [&](const ExtrusionEntity *e) {
        if (const auto *c = dynamic_cast<const ExtrusionEntityCollection *>(e)) {
            if (c->entities.empty())
                return;
            if (c->no_sort)
                units.push_back({ e, nullptr, true, false });
            else
                for (const ExtrusionEntity *ch : c->entities)
                    flatten(ch);
            return;
        }
        units.push_back({ e, dynamic_cast<const ExtrusionLoop *>(e), false, false });
    };
    for (const ExtrusionEntity *ee : extrusions)
        flatten(ee);

    // Entry cost of a unit from `from`: loops may be entered anywhere (free seam), open paths at
    // either end, atomic collections only at their stored front.
    auto entry_cost = [](const Unit &u, const Point &from) -> double {
        if (u.loop != nullptr) {
            double best = std::numeric_limits<double>::max();
            for (const ExtrusionPath &p : u.loop->paths)
                for (const Point3 &pt : p.polyline.points)
                    best = std::min(best, (pt.to_point() - from).cast<double>().norm());
            return best;
        }
        if (u.atomic)
            return (u.ee->first_point() - from).cast<double>().norm();
        return std::min((u.ee->first_point() - from).cast<double>().norm(),
                        (u.ee->last_point()  - from).cast<double>().norm());
    };

    // Emit one unit from the current position; open paths pick the nearer end (reversed owned copy,
    // the shared print data is never mutated), loops split at the current position inside
    // extrude_loop, atomic collections print in stored order.
    auto emit_unit = [this, &gcode, extrusion_name](Unit &u) {
        u.done = true;
        if (u.atomic) {
            const auto *eec = static_cast<const ExtrusionEntityCollection *>(u.ee);
            for (const ExtrusionEntity *ee : eec->entities)
                gcode += this->extrude_entity(*ee, extrusion_name);
            return;
        }
        const Point cur = this->last_pos();
        if (u.loop == nullptr && u.ee->can_reverse() &&
            (u.ee->last_point() - cur).cast<double>().squaredNorm() <
            (u.ee->first_point() - cur).cast<double>().squaredNorm()) {
            std::unique_ptr<ExtrusionEntity> rev(u.ee->clone());
            rev->reverse();
            gcode += this->extrude_entity(*rev, extrusion_name);
        } else
            gcode += this->extrude_entity(*u.ee, extrusion_name);
    };

    // Print every unit reachable from the current position through a chain of touches (each hop
    // <= touch). Loops inside a cluster print whole - no nested suspension, bounded complexity.
    auto route_cluster = [&units, &entry_cost, &emit_unit, this](double touch) {
        for (;;) {
            const Point cur  = this->last_pos();
            Unit       *best = nullptr;
            double      bd   = touch;
            for (Unit &u : units)
                if (! u.done) {
                    const double d = entry_cost(u, cur);
                    if (d <= bd) { bd = d; best = &u; }
                }
            if (best == nullptr)
                return;
            emit_unit(*best);
        }
    };

    for (;;) {
        const Point cur  = this->last_pos();
        Unit       *best = nullptr;
        double      bd   = std::numeric_limits<double>::max();
        for (Unit &u : units)
            if (! u.done) {
                const double d = entry_cost(u, cur);
                if (d < bd) { bd = d; best = &u; }
            }
        if (best == nullptr)
            break;
        if (best->loop == nullptr || best->loop->paths.size() != 1) {
            emit_unit(*best);
            continue;
        }
        // Closed single-path loop: look for suspension opportunities before committing to it.
        best->done = true;
        const ExtrusionPath &proto = best->loop->paths.front();
        const double         touch = 4. * scale_(double(proto.width));
        // Rotate a copy of the loop so it starts at the point nearest the head (free seam).
        ExtrusionLoop lp = *best->loop;
        lp.split_at(cur, false);
        const Polyline3 &poly = lp.paths.front().polyline;
        // Contacts: for every unprinted unit, the loop vertex nearest to one of its entries.
        struct Contact { size_t idx; Unit *unit; };
        std::vector<Contact> contacts;
        if (poly.size() >= 3)
            for (Unit &u : units)
                if (! u.done) {
                    Points entries;
                    if (u.loop != nullptr) {
                        Points pts;
                        u.ee->collect_points(pts);
                        const size_t stride = std::max<size_t>(1, pts.size() / 64);
                        for (size_t k = 0; k < pts.size(); k += stride)
                            entries.emplace_back(pts[k]);
                    } else if (u.atomic)
                        entries.emplace_back(u.ee->first_point());
                    else {
                        entries.emplace_back(u.ee->first_point());
                        entries.emplace_back(u.ee->last_point());
                    }
                    double bdist = touch;
                    size_t bidx  = std::numeric_limits<size_t>::max();
                    for (size_t i = 0; i < poly.size(); ++ i)
                        for (const Point &e : entries) {
                            const double d = (poly.points[i].to_point() - e).cast<double>().norm();
                            if (d < bdist) { bdist = d; bidx = i; }
                        }
                    if (bidx != std::numeric_limits<size_t>::max())
                        contacts.push_back({ bidx, &u });
                }
        if (contacts.empty()) {
            // No neighbour to interleave: print the loop whole (identical to the plain path,
            // including seam gap clipping and wipe handling).
            gcode += this->extrude_entity(*best->ee, extrusion_name);
            continue;
        }
        std::sort(contacts.begin(), contacts.end(), [](const Contact &l, const Contact &r) { return l.idx < r.idx; });
        // Walk the loop as arcs, suspending at each contact; the final arc carries the seam gap.
        auto emit_arc = [&](size_t i_from, size_t i_to, bool clip_tail) {
            if (i_to <= i_from)
                return;
            ExtrusionPath arc(proto.role(), proto.mm3_per_mm, proto.width, proto.height);
            arc.polyline.points.assign(poly.points.begin() + i_from, poly.points.begin() + i_to + 1);
            if (clip_tail && m_enable_loop_clipping) {
                const double seam_gap = scale_(m_config.seam_gap.get_abs_value(EXTRUDER_CONFIG(nozzle_diameter)));
                if (arc.polyline.length() > 2. * seam_gap)
                    arc.polyline.clip_end(seam_gap);
            }
            if (arc.polyline.size() >= 2)
                gcode += this->extrude_path(arc, extrusion_name);
        };
        size_t seg_start = 0;
        for (const Contact &c : contacts) {
            if (c.unit->done)
                continue; // consumed by an earlier cluster
            if (c.idx > seg_start)
                emit_arc(seg_start, c.idx, false);
            seg_start = c.idx; // the loop resumes right where it was suspended
            emit_unit(*c.unit);
            route_cluster(touch);
        }
        emit_arc(seg_start, poly.size() - 1, true);
    }
    return gcode;
}
