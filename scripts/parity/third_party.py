"""The checklist's third-party section: per library the pin's libslic3r includes, the functions and types
libslic3r uses, where (file and line of the first use, number of uses), the Rust that ports each, and every
engine call site of a crates.io stand-in for that library. Imported by port_checklist.py; its numbers are
kept apart from libslic3r's.

C++ side (automatic): every symbol of a library the pin's libslic3r writes in its sources (comments and string
literals stripped, an override-layer file read in place of the engine's), as the qualified name it is written
with, template arguments dropped; a namespace alias the file declares is resolved (`namespace PMP =
CGAL::Polygon_mesh_processing;` makes `PMP::corefine` read `CGAL::Polygon_mesh_processing::corefine`). Member
calls cannot be told apart by a regex; for Eigen the decompositions and the other algorithms libslic3r calls as
members are listed by name (`MatrixBase::inverse`, ...), counted wherever such a call is written.

Rust side (automatic): a symbol is *ported* when a function or type of the same name (letters only, case
ignored: `Surface_mesh` = `SurfaceMesh`) exists under the library's Rust roots, or when
`third_party_map.json` maps it to a Rust file that has the named function or type; *verified* when
`port_checklist_verified.json` has an entry with unit `third-party/<library>` naming the symbol as printed.

Stand-ins (automatic): every engine call site of a crates.io crate that stands in for a library whose numbers or
order decide the slicing result (nalgebra's inverses and decompositions for Eigen, earcutr, boostvoronoi); the
goal is none.

Not ported on purpose (the owner's decision of R1041): libraries that are not mathematics for slicing (threads,
JSON, serialization, archives, XML, number parsing, versions, hash maps, boost's strings, files, logs, I/O) are
done with Rust's standard ways (rayon, serde, zip, quick-xml, std). They are listed for reference and not counted.
Where such a library's behaviour decides the G-code (the order a parallel reduction adds in, a hash map's
iteration order, the text of a number), the calling code reproduces that behaviour; the library is not ported.
"""
import json
import os
import re
from collections import OrderedDict, defaultdict

import file_map as fm

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_JSON = os.path.join(HERE, "third_party_map.json")
ENGINE_SRC = [os.path.join(fm.REPO, "crates", "libslic3r-rs", "src"), os.path.join(fm.REPO, "src")]

Q = r"(?:[A-Za-z_]\w*::)*[A-Za-z_]\w*"

# The member functions of Eigen's dense classes that libslic3r calls for an algorithm (a decomposition, an
# inverse, a reduction with its own order): `.name(` written anywhere in libslic3r.
EIGEN_MEMBERS = [
    "inverse", "determinant", "jacobiSvd", "bdcSvd", "ldlt", "llt", "householderQr", "colPivHouseholderQr",
    "fullPivHouseholderQr", "fullPivLu", "partialPivLu", "eulerAngles", "normalized", "squaredNorm", "norm",
    "stableNorm", "lpNorm", "cross", "dot", "solve", "solveInPlace", "transpose", "adjoint", "homogeneous",
    "hnormalized", "cwiseProduct", "cwiseQuotient", "cwiseAbs", "cwiseMin", "cwiseMax", "maxCoeff", "minCoeff",
    "colwise", "rowwise", "asDiagonal", "triangularView", "selfadjointView", "linear", "pretranslate",
    "prerotate", "prescale", "toRotationMatrix", "setFromTwoVectors", "slerp", "angularDistance", "isApprox",
]

# name, the C++ symbol patterns, the Rust roots of its faithful port, the crates.io stand-ins
# (crate, regex of a Rust call site).
LIBRARIES = [
    ("CGAL", [r"\bCGAL::" + Q], ["crates/cgal-min/src"], [
        ("earcutr", r"\bearcutr::")]),
    ("Eigen", [r"\bEigen::" + Q], ["crates/eigen-transform/src", "crates/eigen-min/src"], [
        ("nalgebra", r"(?#needs-import:nalgebra)\.(?:try_inverse|try_inverse_mut|pseudo_inverse|determinant|svd|try_svd|svd_unordered|qr|lu|"
                     r"full_piv_lu|col_piv_qr|cholesky|symmetric_eigen|symmetric_eigenvalues|"
                     r"solve_upper_triangular|solve_lower_triangular|solve_upper_triangular_mut|"
                     r"solve_lower_triangular_mut)\(")]),
    ("boost::geometry", [r"\bboost::geometry::" + Q, r"\bbg::" + Q, r"\bbgi::" + Q],
     ["crates/libslic3r-rs/src/boost_rtree_rstar.rs"], []),
    ("boost::polygon", [r"\bboost::polygon::" + Q], ["crates/boost-polygon-voronoi/src"], [
        # the construction of a diagram (where the stand-in computes); the reads of a built diagram follow it
        ("boostvoronoi", r"\b(?:bv|boostvoronoi::prelude|boostvoronoi::builder)::Builder\b")]),
    ("boost (maths)", [r"\bboost::(?:multiprecision|rational|graph_traits)\b(?:::" + Q + r")?"], [], []),
    ("boost (other)", [r"\bboost::(?!geometry::|polygon::|multiprecision\b|rational\b|graph_traits\b)" + Q], [], []),
    ("libnest2d", [r"\blibnest2d::" + Q], ["crates/libslic3r-rs/src/arrange.rs"], []),
    ("NLopt", [r"\bnlopt_\w+", r"\bnlopt::" + Q], ["crates/libslic3r-rs/src/nlopt"], []),
    ("qhull", [r"\borgQhull::" + Q, r"\bqh_\w+"], ["crates/qhull-min/src"], []),
    ("libigl", [r"\bigl::" + Q], [], []),
    ("mcut", [r"\bmc[A-Z]\w+", r"\bMc[A-Z]\w+", r"\bMC_[A-Z0-9_]+"], ["crates/mcut-min/src"], []),
    ("glu-libtess", [r"\bglu[A-Z]\w+", r"\bGLUtesselator\b", r"\bGLU_TESS_\w+"],
     ["crates/libslic3r-rs/src/glu_libtess"], [("earcutr", r"\bearcutr::")]),
    ("admesh", [r"\bstl_[a-z]\w*"], ["crates/libslic3r-rs/src/stl.rs", "crates/libslic3r-rs/src/stl_repair.rs"], []),
    ("clipper", [r"\bClipperLib::" + Q, r"\bClipperLib_Z::" + Q],
     ["crates/libslic3r-rs/src/clipper.rs", "crates/libslic3r-rs/src/clipper"], []),
    ("clipper2", [r"\bClipper2Lib::" + Q], ["crates/libslic3r-rs/src/clipper2"], []),
    ("miniz", [r"\bmz_\w+", r"\btdefl_\w+", r"\btinfl_\w+"], [], []),
    ("expat", [r"\bXML_[A-Z]\w*"], [], []),
    ("fast_float", [r"\bfast_float::" + Q], [], []),
    ("nlohmann", [r"\bnlohmann::" + Q], [], []),
    ("cereal", [r"\bcereal::" + Q], [], []),
    ("semver", [r"\bsemver_\w+"], ["crates/libslic3r-rs/src/semver.rs"], []),
    ("ankerl", [r"\bankerl::" + Q], [], []),
    ("TBB", [r"\btbb::" + Q], [], []),
]

# The owner's decision of R1041: not mathematics for slicing, so done the standard Rust way and not counted.
NOT_PORTED_ON_PURPOSE = OrderedDict([
    ("boost (other)", "strings, files, logs, I/O, threads and other utilities: Rust's std and crates"),
    ("miniz", "archives: the zip and flate2 crates"),
    ("expat", "XML: the quick-xml crate"),
    ("fast_float", "number parsing: Rust's correctly rounded str::parse"),
    ("nlohmann", "JSON: serde_json"),
    ("cereal", "serialization: serde"),
    ("semver", "version strings"),
    ("ankerl", "hash maps: Rust's collections (where the iteration order matters, the caller keeps the pin's)"),
    ("TBB", "threads: rayon, where a result cannot depend on how the work is split"),
])

_COMMENT = re.compile(r"//[^\n]*|/\*.*?\*/|\"(?:\\.|[^\"\\\n])*\"|'(?:\\.|[^'\\\n])'", re.S)
_ALIAS = re.compile(r"\bnamespace\s+([A-Za-z_]\w*)\s*=\s*(" + Q + r")\s*;")
_RS_TYPE = re.compile(r"\b(?:struct|enum|trait|type)\s+([A-Za-z_]\w*)")
_RS_MACRO = re.compile(r"\bmacro_rules!\s*([A-Za-z_]\w*)\s*\{")


def _rs_types(src):
    """(name, offset) of every type the file defines: `struct` / `enum` / `trait` / `type` items, and the
    types a local `macro_rules!` declares with `struct $name` when invoked as `macro!(Name)`."""
    out = [(m.group(1), m.start()) for m in _RS_TYPE.finditer(src)]
    for m in _RS_MACRO.finditer(src):
        depth, i = 1, m.end()
        while i < len(src) and depth:
            depth += {"{": 1, "}": -1}.get(src[i], 0)
            i += 1
        if not re.search(r"\b(?:struct|enum)\s+\$[A-Za-z_]\w*", src[m.end():i]):
            continue
        for inv in re.finditer(r"\b" + re.escape(m.group(1)) + r"!\s*\(\s*([A-Za-z_]\w*)\s*\)", src[i:]):
            out.append((inv.group(1), i + inv.start()))
    return out


def _strip(src):
    """Comments and string literals blanked, newlines kept (line numbers stay right)."""
    return _COMMENT.sub(lambda m: re.sub(r"[^\n]", " ", m.group(0)), src)


def _cpp_files():
    for (rel_dir, _stem), files in sorted(fm.collect_cpp().items()):
        for f in files:
            yield (rel_dir + "/" + f) if rel_dir else f, fm.cpp_source(rel_dir, f)


def cpp_uses():
    """{library: {symbol: [first use 'file:line', number of uses]}}"""
    out = {name: {} for name, *_ in LIBRARIES}
    members = re.compile(r"\.(" + "|".join(EIGEN_MEMBERS) + r")\s*\(")
    for rel, path in _cpp_files():
        src = _strip(open(path, errors="replace").read())
        aliases = {a: target for a, target in _ALIAS.findall(src)}
        line_starts = [0] + [i + 1 for i, c in enumerate(src) if c == "\n"]

        def line_of(pos):
            lo, hi = 0, len(line_starts) - 1
            while lo < hi:
                mid = (lo + hi + 1) // 2
                if line_starts[mid] <= pos:
                    lo = mid
                else:
                    hi = mid - 1
            return lo + 1

        def add(lib, sym, pos):
            e = out[lib].get(sym)
            if e is None:
                out[lib][sym] = ["%s:%d" % (rel, line_of(pos)), 1]
            else:
                e[1] += 1

        text = src
        for a, target in aliases.items():
            text = re.sub(r"(?<![\w:])" + re.escape(a) + r"::", target + "::", text)
        for name, pats, _roots, _stand in LIBRARIES:
            for pat in pats:
                for m in re.finditer(pat, text):
                    add(name, m.group(0), m.start())
        for m in members.finditer(text):
            add("Eigen", "MatrixBase::" + m.group(1), m.start())
    return out


def _rust_names(roots):
    names = defaultdict(list)
    for root in roots:
        p = os.path.join(fm.REPO, root)
        paths = []
        if os.path.isfile(p):
            paths = [p]
        elif os.path.isdir(p):
            for d, _, fs in os.walk(p):
                paths += [os.path.join(d, f) for f in sorted(fs) if f.endswith(".rs")]
        for path in paths:
            rel = os.path.relpath(path, fm.REPO)
            for f in fm.rust_functions(path):
                if not f["test"]:
                    names[fm.letters(f["name"])].append("%s:%d" % (rel, f["line"]))
            src = open(path, errors="replace").read()
            for name, pos in _rs_types(src):
                names[fm.letters(name)].append("%s:%d" % (rel, src.count("\n", 0, pos) + 1))
    return names


def _load_map():
    if not os.path.exists(MAP_JSON):
        return {}
    out = {}
    for e in json.load(open(MAP_JSON)):
        out[(e["library"], e["symbol"])] = e
    return out


def _mapped(entry):
    """'file:line' of the mapped Rust function or type, None when it is not there."""
    rust = entry.get("rust", "")
    if not rust or ":" not in rust:
        return None
    path, name = rust.rsplit(":", 1)
    full = os.path.join(fm.REPO, path)
    if not os.path.exists(full):
        return None
    for f in fm.rust_functions(full):
        if not f["test"] and f["name"] == name:
            return "%s:%d" % (path, f["line"])
    src = open(full, errors="replace").read()
    for found, pos in _rs_types(src):
        if found == name:
            return "%s:%d" % (path, src.count("\n", 0, pos) + 1)
    # A hand-mapped constant (CGAL's `LEFT_TURN`, an enumerator written as a `pub const`).
    m = re.search(r"\b(?:const|static)\s+" + re.escape(name) + r"\s*:", src)
    return "%s:%d" % (path, src.count("\n", 0, m.start()) + 1) if m else None


def _in_zero_arm(lines, i):
    """Whether line `i` (1-based) of `lines` is in the =0 arm of a gate: the `else` of an `if <gate>(...)` a few
    lines up, or below an `if <gate>(...) { ... return ...; }` earlier in the same function (however far up)."""
    code = lines[i - 1].split("//", 1)[0]
    # A one-line `if <gate>() { a } else { b }` (or one on a variable set from a gate in the function) with the
    # stand-in in `b`.
    m = re.search(r"\bif\s+(?:[\w:]*(?:_pin|_eigen|faithful_gate)\w*\s*\(|(\w+)\s*\{)", code)
    if m and "} else {" in code[m.end():]:
        var = m.group(1)
        if var is None or _gate_variable(lines, i, var):
            return "else-of-line"
    # The earlier arm of a gate: an `if <gate>() {` (or `faithful_gate(`) a few lines up whose `else` holds this
    # line.
    above = "\n".join(lines[max(0, i - 7):i - 1])
    if re.search(r"(_pin|_eigen|faithful_gate)\s*\(", above) and "else" in above:
        return "else-above"
    # Inside the `else` block (at any depth) of an `if <gate>(...) {`.
    if _in_else_block_of_gate(lines, i):
        return "else-block"
    # `if <gate>() { ... return ...; }` earlier in the same function: this line is the gate's =0 arm.
    for k in range(i - 2, -1, -1):
        t = lines[k]
        if re.match(r"\s*(pub(\(\w+\))? )?fn ", t):
            break
        m = re.match(r"(\s*)if [\w:]*(_pin|transformation_eigen|faithful_gate)\w*\s*\(.*\)\s*\{\s*$", t)
        if m:
            ind = m.group(1)
            body = lines[k + 1:i - 1]
            close = next((j for j, b in enumerate(body) if b == ind + "}"), None)
            if close is not None and any("return" in b for b in body[:close]):
                return "early-return"
            break
    return None


def _open_brace_above(lines, k, col_end=None):
    """(line, column) of the unmatched `{` that opens the block holding position (k, col_end) (0-based line k,
    exclusive column; None for the whole line), walking up; None at a function's start or the file's."""
    depth = 0
    first = True
    while k >= 0:
        code = lines[k].split("//", 1)[0]
        if not first and re.match(r"\s*(pub(\(\w+\))? )?fn ", code):
            return None
        part = code if (col_end is None or not first) else code[:col_end]
        for j in range(len(part) - 1, -1, -1):
            ch = part[j]
            if ch == "}":
                depth += 1
            elif ch == "{":
                if depth == 0:
                    return k, j
                depth -= 1
        first = False
        k -= 1
    return None


def _in_else_block_of_gate(lines, i):
    """Line i (1-based) is inside the `else { ... }` of an `if` whose condition calls a gate."""
    pos = (i - 2, None)
    for _ in range(40):
        found = _open_brace_above(lines, pos[0], pos[1])
        if not found:
            return False
        k, j = found
        code = lines[k].split("//", 1)[0]
        head = code[:j]
        if re.search(r"\belse\s*$", head):
            # the `}` closing the `if` block before `else`: find the `{` it closes
            close = head.rfind("}")
            if close >= 0:
                opened = _open_brace_above(lines, k, close)
                if opened:
                    ok, oj = opened
                    cond = " ".join(l.split("//", 1)[0] for l in lines[max(0, ok - 3):ok + 1])
                    if re.search(r"\bif\b", cond) and re.search(r"(_pin|_eigen|faithful_gate)\w*\s*\(", cond):
                        return True
        pos = (k, j)
    return False


def _gate_variable(lines, i, var):
    """`let <var> = <gate>(...)` earlier in the function of line `i`."""
    for k in range(i - 2, -1, -1):
        t = lines[k]
        if re.match(r"\s*(pub(\(\w+\))? )?fn ", t):
            return False
        if re.match(r"\s*let\s+" + re.escape(var) + r"\s*=\s*[\w:]*(_pin|_eigen|faithful_gate)\w*\s*\(", t):
            return True
    return False


def _only_called_from_zero_arms(lines, i):
    """Line `i` is in a private function (not `pub`) every call of which, in the same file and outside its tests,
    is itself in the =0 arm of a gate."""
    name = None
    for k in range(i - 2, -1, -1):
        m = re.match(r"(\s*)(pub(\(\w+\))? )?fn (\w+)", lines[k])
        if m:
            if m.group(2):
                return False
            name = m.group(4)
            break
    if name is None:
        return False
    calls = []
    for j, line in enumerate(lines, 1):
        if line.startswith("#[cfg(test)]"):
            break
        code = line.split("//", 1)[0]
        if re.search(r"\b" + re.escape(name) + r"\s*\(", code) and not re.match(r"\s*(pub(\(\w+\))? )?fn ", code):
            calls.append(j)
    return bool(calls) and all(_in_zero_arm(lines, j) for j in calls)


def stand_in_sites(stand_ins):
    """[(crate, 'file:line', the line's text)] over the engine's Rust sources."""
    out = []
    for crate, pat in stand_ins:
        rx = re.compile(pat)
        # `(?#needs-import:<crate>)`: only files that name the crate (a method of the same name on an engine type,
        # e.g. Transform2D::determinant, is not the stand-in).
        need = re.search(r"\(\?#needs-import:(\w+)\)", pat)
        for root in ENGINE_SRC:
            for d, _, fs in os.walk(root):
                for f in sorted(fs):
                    if not f.endswith(".rs"):
                        continue
                    path = os.path.join(d, f)
                    rel = os.path.relpath(path, fm.REPO)
                    in_test = False
                    text = open(path, errors="replace").read()
                    if need and need.group(1) not in text:
                        continue
                    lines = text.split("\n")
                    for i, line in enumerate(lines, 1):
                        if line.startswith("#[cfg(test)]"):
                            in_test = True
                        code = line.split("//", 1)[0]
                        if not in_test and rx.search(re.sub(r'"(?:[^"\\]|\\.)*"', '""', code)):
                            gated = bool(_in_zero_arm(lines, i)) or _only_called_from_zero_arms(lines, i)
                            out.append((crate, "%s:%d" % (rel, i), code.strip() + (" [the =0 arm of a gate]" if gated else "")))
    return out


def build(verified):
    """[{name, roots, rows: [(symbol, first use, uses, rust, status, note)], stand_ins: [...]}]"""
    uses = cpp_uses()
    mapping = _load_map()
    libs = []
    for name, _pats, roots, stand in LIBRARIES:
        names = _rust_names(roots)
        rows = []
        for sym in sorted(uses[name]):
            first, n = uses[name][sym]
            rust, status, note = "", "not started", ""
            entry = mapping.get((name, sym))
            if entry is not None:
                where = _mapped(entry)
                if where:
                    rust, status = where, "ported"
                elif not entry.get("rust"):
                    note = "not ported on purpose: " + entry.get("note", "")
                else:
                    note = "mapped to %s, not found there" % entry["rust"]
            else:
                hit = names.get(fm.letters(sym.rsplit("::", 1)[-1]))
                if hit:
                    rust, status = hit[0], "ported"
            key = ("third-party/" + name, sym)
            if status == "ported" and key in verified:
                status = "verified"
                note = "R%s: %s" % verified[key]
            rows.append((sym, first, n, rust, status, note))
        # Mapped symbols the regex does not see (member calls): a row of their own.
        for (lib, sym), entry in sorted(mapping.items()):
            if lib != name or sym in uses[name]:
                continue
            where = _mapped(entry)
            status = "ported" if where else "not started"
            note = entry.get("note", "")
            key = ("third-party/" + name, sym)
            if where and key in verified:
                status = "verified"
                note = "R%s: %s" % verified[key]
            rows.append((sym, entry.get("cpp", ""), 0, where or "", status, note))
        libs.append({"name": name, "roots": [r for r in roots if os.path.exists(os.path.join(fm.REPO, r))],
                     "rows": rows, "stand_ins": stand_in_sites(stand),
                     "on_purpose": NOT_PORTED_ON_PURPOSE.get(name)})
    return libs


def render(libs, mark, pct, order):
    o = []
    w = o.append
    counted = [lib for lib in libs if not lib["on_purpose"]]
    rows = [r for lib in counted for r in lib["rows"]]
    n = {s: 0 for s in order}
    for r in rows:
        n[r[4]] += 1
    total = sum(n.values())
    done = n["ported"] + n["verified"]
    sites = sum(len(lib["stand_ins"]) for lib in counted)
    gated = sum(1 for lib in counted for s in lib["stand_ins"] if s[2].endswith("[the =0 arm of a gate]"))
    w("## Third-party code\n")
    w("The libraries the pin's libslic3r includes, the functions and types it uses from each, and the Rust that ports")
    w("them (`scripts/parity/third_party.py`; how a symbol is found and matched is in its header). These numbers are")
    w("kept apart from libslic3r's above. A crates.io crate standing in for a library is listed per engine call")
    w("site; the goal is none (the owner's decision of R1036: faithful ports in minimal crates named after the")
    w("library). Libraries that are not mathematics for slicing are done the standard Rust way and not counted")
    w("(the owner's decision of R1041; the last column says what does their work). Names mapped by hand are in")
    w("`scripts/parity/third_party_map.json`.\n")
    w("**%s of the third-party symbols libslic3r uses from the mathematical libraries are ported or verified (%d of"
      " %d); %d call sites of crates.io stand-ins, %d of them in the =0 arm of a gate whose faithful arm does not use"
      " the stand-in.**\n" % (pct(done, total), done, total, sites, gated))
    w("| Library | Rust | Symbols | not started | partial | ported | verified | Share | Stand-in call sites |")
    w("|-|-|-|-|-|-|-|-|-|")
    for lib in libs:
        c = {s: 0 for s in order}
        for r in lib["rows"]:
            c[r[4]] += 1
        t = sum(c.values())
        st = defaultdict(int)
        for crate, _where, _text in lib["stand_ins"]:
            st[crate] += 1
        if lib["on_purpose"]:
            w("| %s | not ported on purpose | %d | | | | | not counted | %s |" % (lib["name"], t, lib["on_purpose"]))
            continue
        w("| %s | %s | %d | %d | %d | %d | %d | %s | %s |" % (
            lib["name"], ", ".join("`%s`" % r for r in lib["roots"]) or "none", t, c["not started"], c["partial"],
            c["ported"], c["verified"], pct(c["ported"] + c["verified"], t),
            ", ".join("%s %d" % kv for kv in sorted(st.items())) or "0"))
    w("")
    for lib in libs:
        w("### Third-party: %s\n" % lib["name"])
        if lib["on_purpose"]:
            w("Not ported on purpose, not counted (the owner's decision of R1041): %s.\n" % lib["on_purpose"])
        if not lib["rows"]:
            w("No symbol of it written in libslic3r.\n")
        for sym, first, n_uses, rust, st, note in lib["rows"]:
            where = (" → `%s`" % rust) if rust else ""
            use = (" (%s, %d use%s)" % (first, n_uses, "" if n_uses == 1 else "s")) if n_uses else (
                (" (%s)" % first) if first else "")
            w("- %s `%s`%s%s%s" % (mark[st], sym, use, where, (" — " + note) if note else ""))
        if lib["stand_ins"]:
            w("\nCrates.io stand-ins, per call site:\n")
            for crate, where, text in lib["stand_ins"]:
                w("- `%s` at `%s`: `%s`" % (crate, where, text[:140].replace("`", "'")))
        w("")
    return "\n".join(o)
