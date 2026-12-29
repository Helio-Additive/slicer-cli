#!/usr/bin/env python3
"""Which functions of libslic3r the three engines write differently.

    python3 scripts/parity/engine_functions.py            # writes docs/parity/ENGINE_DIFFERENCES.md
    python3 scripts/parity/engine_functions.py --check    # exit 1 when the committed copy is stale
    python3 scripts/parity/engine_functions.py --json F   # also writes every function to F

The shared crate, `crates/libslic3r`, follows Bambu Studio. This is the list of what
`crates/libslic3r-orca` and `crates/libslic3r-snapmaker` have to answer for: every C++ function of
OrcaSlicer's and Snapmaker Orca's `libslic3r` at the pin, against Bambu Studio's of the same name.

A function is the same when its signature and body have the same tokens; comments, white space and
where it stands in its file do not count. Overloads are paired equal ones first, then in the order
they are written. A function that moved to another file is found by its name and class.

The sources are the submodules under `references/`, or what `bun run diff` fetched into
`target/engine-sources/` (scripts/parity/libslic3r_diff.ts). The override layers are not read.
"""
import argparse
import json
import os
import re
import sys
from collections import Counter, OrderedDict, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import file_map as fm  # noqa: E402

OUT_MD = os.path.join(fm.REPO, "docs", "parity", "ENGINE_DIFFERENCES.md")
ENGINES = OrderedDict([("bambu", "BambuStudio"), ("orca", "OrcaSlicer"), ("snapmaker", "SnapmakerOrca")])
TITLES = {"bambu": "Bambu Studio", "orca": "OrcaSlicer", "snapmaker": "Snapmaker Orca"}
TIER_NAMES = {1: "the path from a model to G-code", 2: "supports and other print options", 3: "the rest of the FFF library",
              4: "SLA"}


def source_root(directory):
    for base in ("references", os.path.join("target", "engine-sources")):
        root = os.path.join(fm.REPO, base, directory, "src", "libslic3r")
        if os.path.isdir(root):
            return root
    sys.exit(f"{directory}: neither references/{directory} nor target/engine-sources/{directory} has "
             f"src/libslic3r. `bun run diff` in crates/libslic3r-orca or crates/libslic3r-snapmaker fetches it.")


def leaves(node, src):
    out, stack = [], [node]
    while stack:
        n = stack.pop()
        if n.type == "comment":
            continue
        if n.child_count == 0 or n.type in ("string_literal", "char_literal", "raw_string_literal"):
            out.append(src[n.start_byte:n.end_byte])
            continue
        stack.extend(reversed(n.children))
    return out


CONDITIONAL = re.compile(rb"^[ \t]*#[ \t]*(if|ifdef|ifndef|else|elif|endif)\b.*$", re.M)
DEFINITION = re.compile(rb"^[A-Za-z_][\w:<>&\*, ]*?\b\w+::~?\w+\([^;{}]*\)[^;{}]*\{", re.M)


def functions(path):
    """(class, name, tokens of signature and body) of every function definition of a file."""
    src = fm.read(path)
    out = functions_of(path, src)
    # A preprocessor line inside an initializer list ends the parser's view of the file there
    # (Bambu Studio's Preset.cpp, s_Preset_print_options). Both arms are read then.
    if len(DEFINITION.findall(src)) > len(out) + 3:
        blanked = functions_of(path, CONDITIONAL.sub(lambda m: b" " * len(m.group(0)), src))
        out = max(out, blanked, key=len)
    return out


def functions_of(path, src):
    out = []
    by_line = defaultdict(list)
    for f in fm.cpp_functions(path, src):
        by_line[f["line"]].append(f)
    stack = [fm.CPP.parse(src).root_node]
    while stack:
        n = stack.pop()
        if n.type == "function_definition":
            found = by_line.get(n.start_point[0] + 1)
            if found:
                f = found.pop(0)
                toks = leaves(n, src)
                out.append({"cls": f["cls"], "name": f["name"], "line": f["line"], "tokens": toks})
            continue
        stack.extend(reversed(n.children))
    return out


def collect(root):
    out = []
    for d, _, files in os.walk(root):
        rel_dir = os.path.relpath(d, root)
        rel_dir = "" if rel_dir == "." else rel_dir.replace(os.sep, "/") + "/"
        for f in sorted(files):
            if os.path.splitext(f)[1] in fm.CPP_EXT:
                for fn in functions(os.path.join(d, f)):
                    fn["file"] = rel_dir + f
                    out.append(fn)
    return out


def qual(f):
    return f"{f['cls']}::{f['name']}" if f["cls"] else f["name"]


def pair(base, other):
    """Pairs every function of `other` with one of `base`: [(base or None, other or None)]."""
    pairs, left_b, left_o = [], [], []

    def match(key_of, bs, os_):
        groups_b, groups_o = defaultdict(list), defaultdict(list)
        for f in bs:
            groups_b[key_of(f)].append(f)
        for f in os_:
            groups_o[key_of(f)].append(f)
        rest_b, rest_o = [], []
        for key in list(OrderedDict.fromkeys(list(groups_b) + list(groups_o))):
            b, o = groups_b.get(key, []), groups_o.get(key, [])
            for f in list(o):
                same = next((x for x in b if x["tokens"] == f["tokens"]), None)
                if same is not None:
                    pairs.append((same, f))
                    b.remove(same)
                    o.remove(f)
            for x, f in zip(b, o):
                pairs.append((x, f))
            n = min(len(b), len(o))
            rest_b += b[n:]
            rest_o += o[n:]
        return rest_b, rest_o

    left_b, left_o = match(lambda f: (f["file"].lower(), qual(f)), base, other)
    left_b, left_o = match(lambda f: qual(f), left_b, left_o)
    pairs += [(b, None) for b in left_b] + [(None, o) for o in left_o]
    return pairs


def kind(b, o):
    if b is None:
        return "added"
    if o is None:
        return "gone"
    return "same" if b["tokens"] == o["tokens"] else "changed"


def build():
    fns = {e: collect(source_root(d)) for e, d in ENGINES.items()}
    result = {}
    for e in ("orca", "snapmaker"):
        result[e] = [(kind(b, o), b, o) for b, o in pair(fns["bambu"], fns[e])]
    lineage = [(kind(b, o), b, o) for b, o in pair(fns["orca"], fns["snapmaker"])]
    # A function Snapmaker writes as OrcaSlicer does, where both differ from Bambu Studio.
    orca_of = {id(o): (k, b) for k, b, o in lineage if o is not None}
    for row in result["snapmaker"]:
        o = row[2]
        if o is not None:
            k, orca = orca_of[id(o)]
            o["as_orca"] = k == "same"
    return fns, result


def tally(rows):
    return Counter(k for k, _, _ in rows)


def render(fns, result):
    L = []
    L.append("# Where the three engines' libslic3r differ")
    L.append("")
    L.append("Written by `python3 scripts/parity/engine_functions.py`; do not edit. The C++ functions of")
    L.append("OrcaSlicer's and Snapmaker Orca's `libslic3r` at the pins, against Bambu Studio's, which")
    L.append("`crates/libslic3r` follows. *Changed*: the same function, other code. *Added*: Bambu Studio has")
    L.append("no function of that name. *Gone*: only Bambu Studio has it. A changed or added function is what")
    L.append("`crates/libslic3r-orca` or `crates/libslic3r-snapmaker` has to answer for, unless the difference")
    L.append("turns out to be none (another spelling of the same thing), which a reader decides.")
    L.append("")
    L.append("| | Functions | Same as Bambu Studio | Changed | Added | Gone |")
    L.append("|-|-:|-:|-:|-:|-:|")
    for e in ("orca", "snapmaker"):
        t = tally(result[e])
        total = t["same"] + t["changed"] + t["added"]
        L.append(f"| {TITLES[e]} | {total:,} | {t['same']:,} ({100 * t['same'] / total:.0f}%) | {t['changed']:,} | {t['added']:,} | {t['gone']:,} |")
    L.append("")
    snap = [r for r in result["snapmaker"] if r[0] in ("changed", "added")]
    as_orca = sum(1 for r in snap if r[2].get("as_orca"))
    L.append(f"Of the {len(snap):,} functions Snapmaker Orca changed or added, {as_orca:,} are word for word OrcaSlicer's.")
    L.append("")
    L.append("## By part of the program")
    L.append("")
    L.append("Changed and added functions. The parts are those of `docs/rust-engine/FILE_MAP.md`.")
    L.append("")
    L.append("| Part | OrcaSlicer changed | added | Snapmaker Orca changed | added |")
    L.append("|-|-:|-:|-:|-:|")
    per = {}
    for e in ("orca", "snapmaker"):
        c = Counter()
        for k, b, o in result[e]:
            if k in ("changed", "added"):
                c[(fm.tier_of(o["file"]), k)] += 1
        per[e] = c
    for tier in (1, 2, 3, 4):
        L.append(f"| {TIER_NAMES[tier]} | {per['orca'][(tier, 'changed')]:,} | {per['orca'][(tier, 'added')]:,} | "
                 f"{per['snapmaker'][(tier, 'changed')]:,} | {per['snapmaker'][(tier, 'added')]:,} |")
    L.append("")
    for e in ("orca", "snapmaker"):
        L.append(f"## {TITLES[e]}, file by file")
        L.append("")
        files = defaultdict(lambda: defaultdict(list))
        for k, b, o in result[e]:
            if k != "same":
                f = o or b
                files[f["file"]][k].append(f)
        order = sorted(files, key=lambda f: (fm.tier_of(f), -len(files[f]["changed"]) - len(files[f]["added"]), f))
        tier = None
        for f in order:
            t = fm.tier_of(f)
            if t != tier:
                tier = t
                L.append(f"### {TIER_NAMES[t][0].upper()}{TIER_NAMES[t][1:]}")
                L.append("")
            g = files[f]
            L.append(f"- **{f}**: {len(g['changed'])} changed, {len(g['added'])} added, {len(g['gone'])} gone")
            for k in ("changed", "added"):
                names = list(OrderedDict.fromkeys(qual(x) for x in g[k]))
                if names:
                    L.append(f"  - {k}: " + ", ".join(f"`{n}`" for n in names))
        L.append("")
    return "\n".join(L).rstrip() + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--json")
    args = ap.parse_args()
    fns, result = build()
    text = render(fns, result)
    if args.json:
        rows = [{"engine": e, "kind": k, "name": qual(o or b), "file": (o or b)["file"], "line": (o or b)["line"],
                 "bambu_file": b and b["file"], "bambu_line": b and b["line"], "as_orca": bool(o and o.get("as_orca"))}
                for e in result for k, b, o in result[e]]
        with open(args.json, "w") as f:
            json.dump(rows, f, indent=1)
    if args.check:
        old = open(OUT_MD).read() if os.path.exists(OUT_MD) else ""
        if old != text:
            print(f"{os.path.relpath(OUT_MD, fm.REPO)} is out of date: run python3 scripts/parity/engine_functions.py")
            return 1
        return 0
    with open(OUT_MD, "w") as f:
        f.write(text)
    for e in ("orca", "snapmaker"):
        print(TITLES[e], dict(tally(result[e])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
