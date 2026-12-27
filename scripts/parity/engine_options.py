#!/usr/bin/env python3
"""Writes an engine crate's setting table: what the engine's PrintConfigDef has that Bambu Studio's has not.

  python3 scripts/parity/engine_options.py snapmaker [--check]
  python3 scripts/parity/engine_options.py orca [--check]

Reads
  crates/libslic3r/tests/data/print_config/print_config_def.txt.gz      Bambu Studio's table,
  crates/libslic3r-<engine>/tests/data/print_config_def.txt.gz          the engine's table,
both dumped by the C++ engines themselves (gen.cpp beside the first one and beside
crates/libslic3r/tests/data/engine_print_config), and the engine's PrintConfig.hpp / PrintConfig.cpp at the
pin, for the enums and the line numbers: references/<submodule>, or target/engine-sources/<submodule>, which
`bun run diff` fills. OrcaSlicer's are read with the changes of libslic3r/orcaslicer-pellet, as its build compiles them;
the line numbers stay those of the pin.

Writes
  crates/libslic3r-<engine>/src/print_config/options.rs   the options gone, changed and added, and their order,
  crates/libslic3r-<engine>/src/print_config/enums.rs     the enums that differ from Bambu Studio's,
  crates/libslic3r-<engine>/src/print_config/classes.rs   the members of the static configuration classes.

`--check` writes nothing and exits 1 when a file would change. After an engine's pin moves: dump again, run
this again, and the crate's test compares the table in Rust with the dump, line by line.
"""
import difflib
import gzip
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CORE = ROOT / "crates/libslic3r"
ENGINES = {
    "orca": ("OrcaSlicer", "OrcaSlicer"),
    "snapmaker": ("SnapmakerOrca", "Snapmaker Orca"),
}

# Options the shared table defines for Bambu Studio's pin 7aff212 alone (`pin_7aff212!("CONFIG")` in print_config.rs).
PIN_7AFF212_ONLY = {
    "cross_part_color_penetration", "effect_plate_temp", "effect_plate_temp_initial_layer", "filament_dev_value_count",
    "process_nozzle_diameter_mode", "project_support_top_z_distance", "seam_embedded_headroom",
}

FIELDS = (
    "key type nullable gui_type gui_flags label full_label printer_technology category tooltip sidetext cli "
    "cli_params ratio_over multiline full_width is_code readonly height width min max max_literal mode aliases "
    "shortcut enum_values enum_labels enum_keys_map rank default created"
).split()
TEXT = {"key", "gui_flags", "label", "full_label", "category", "tooltip", "sidetext", "cli", "cli_params", "ratio_over"}
LISTS = {"aliases", "shortcut", "enum_values", "enum_labels"}
BOOLS = {"nullable", "multiline", "full_width", "is_code", "readonly"}

TYPES = {
    0: "CoNone", 1: "CoFloat", 2: "CoInt", 3: "CoString", 4: "CoPercent", 5: "CoFloatOrPercent", 6: "CoPoint",
    7: "CoPoint3", 8: "CoBool", 9: "CoEnum", 0x4001: "CoFloats", 0x4002: "CoInts", 0x4003: "CoStrings",
    0x4004: "CoPercents", 0x4005: "CoFloatsOrPercents", 0x4006: "CoPoints", 0x4008: "CoBools", 0x4009: "CoEnums",
    0x400A: "CoPointsGroups", 0x400B: "CoIntsGroups",
}
TECHNOLOGY = ["PtFFF", "PtSLA", "PtUnknown", "PtAny"]
MODES = {
    "bambu": ["ComSimple", "ComAdvanced", "ComDevelop"],
    "snapmaker": ["ComSimple", "ComAdvanced", "ComDevelop"],
    "orca": ["ComSimple", "ComAdvanced", "ComExpert", "ComDevelop"],
}
GUI = ["Undefined", "IEnumOpen", "FEnumOpen", "Color", "SelectOpen", "Slider", "Legend", "OneString"]
GUI_TYPES = {
    "bambu": GUI + ["MultiVariant"],
    "snapmaker": GUI,
    "orca": GUI + ["PluginPicker", "PluginConfig", "PrinterAgentSelect"],
}


def unhex(t):
    return "" if t == "-" else bytes.fromhex(t).decode()


def double(t):
    return struct.unpack(">d", bytes.fromhex(t))[0]


def read_dump(path, engine):
    """({key: {field: value}}, keys in the order of by_serialization_key_ordinal, {list name: keys})."""
    options, order, lists, exact = {}, [], {}, {}
    for line in gzip.open(path, "rt"):
        t = line.rstrip("\n").split(" ")
        if t[0] == "ordinals":
            order = [unhex(x) for x in t[2:]]
        elif t[0] == "keys":
            lists[t[1]] = [unhex(x) for x in t[3:]]
        elif t[0] == "exact":
            exact[unhex(t[1])] = [double(x) for x in t[3:]]
        elif t[0] == "def":
            at, o = 1, {}

            def take():
                nonlocal at
                at += 1
                return t[at - 1]

            for f in FIELDS:
                if f in LISTS:
                    o[f] = [unhex(take()) for _ in range(int(take()))]
                elif f == "enum_keys_map":
                    n = take()
                    o[f] = None if n == "-" else [(unhex(take()), int(take())) for _ in range(int(n))]
                elif f == "default":
                    kind = take()
                    if kind == "-":
                        o[f] = None
                    else:
                        take()  # type
                        take()  # nullable
                        nil = take() == "1"
                        if kind.startswith("EnumsGeneric"):
                            o[f] = (kind, nil, [int(take()) for _ in range(int(take()))])
                        else:
                            o[f] = (kind, nil, unhex(take()))
                elif f == "created":
                    o[f] = t[at:]
                elif f in TEXT:
                    o[f] = unhex(take())
                elif f in ("min", "max", "max_literal"):
                    o[f] = double(take())
                elif f in BOOLS:
                    o[f] = take() == "1"
                else:
                    o[f] = int(take())
            o["mode"] = MODES[engine][o["mode"]]
            o["gui_type"] = GUI_TYPES[engine][o["gui_type"]]
            options[o["key"]] = o
    for key, values in exact.items():
        options[key]["exact"] = values
    return options, order, lists


def engine_sources(submodule):
    for at in (ROOT / "references" / submodule, ROOT / "target/engine-sources" / submodule):
        if (at / "src/libslic3r/PrintConfig.cpp").is_file():
            return at / "src/libslic3r"
    sys.exit(f"{submodule}: no source; run `git submodule update --init references/{submodule}` or `bun run diff`")


def with_pellet_printers(source, at):
    """cmake/pellet_engine.cmake for the headers and PrintConfig.cpp: a copy of `source` below `at` with the files and the
    patches of libslic3r/orcaslicer-pellet."""
    pellet = ROOT / "libslic3r/orcaslicer-pellet"
    copy = Path(at) / "src/libslic3r"
    for file in [source / "PrintConfig.cpp", *source.rglob("*.hpp")]:
        (copy / file.relative_to(source)).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(file, copy / file.relative_to(source))
    shutil.copytree(pellet / "files", copy, dirs_exist_ok=True)
    for patch in sorted((pellet / "patches").glob("*.patch")):
        only = ["--include=src/libslic3r/*.hpp", "--include=src/libslic3r/PrintConfig.cpp"]
        subprocess.run(["git", "apply", "--whitespace=nowarn", *only, str(patch)], cwd=at, check=True, env={**os.environ, "GIT_CEILING_DIRECTORIES": str(Path(at).resolve().parent)})
    return copy


def lines_of_pin(old, new):
    """For each line of `new`, its number in `old`, or None for a line `old` does not have."""
    out = [None] * (new.count("\n") + 2)
    for a, b, size in difflib.SequenceMatcher(None, old.split("\n"), new.split("\n")).get_matching_blocks():
        out[b + 1 : b + size + 1] = range(a + 1, a + size + 1)
    return out


def strip_comments(text):
    """Comments and their contents blanked, lines kept."""
    blank = lambda m: re.sub(r"[^\n]", " ", m[0])
    return re.sub(r"//[^\n]*|/\*.*?\*/", blank, text, flags=re.S)


def cpp_enums(header):
    """{name: (line, [(enumerator, value)])} of a header."""
    out = {}
    for m in re.finditer(r"\benum\s+(?:class\s+)?(\w+)\s*(?::\s*[\w ]+?)?\s*\{([^}]*)\}", header):
        value, members, known = -1, [], {}
        for part in m[2].split(","):
            part = part.strip()
            if not part or part.startswith("#"):
                continue
            name, _, given = (x.strip() for x in part.partition("="))
            if given:
                value = known[given] if given in known else int(given, 0) if re.fullmatch(r"-?(0x)?[0-9a-fA-F]+", given) else value + 1
            else:
                value += 1
            known[name] = value
            members.append((name, value))
        out[m[1]] = (header.count("\n", 0, m.start()) + 1, members)
    return out


def text(s):
    """A Rust string literal."""
    out = s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n").replace("\t", "\\t").replace("\r", "\\r")
    return f'"{out}"'


def number(v):
    if v == float("inf"):
        return "f64::INFINITY"
    if v == float("-inf"):
        return "f64::NEG_INFINITY"
    if v == 2147483647.0:
        return "i32::MAX as f64"
    if v == -2147483648.0:
        return "i32::MIN as f64"
    if abs(v) == sys.float_info.max:
        return "f64::MAX" if v > 0 else "-f64::MAX"
    if abs(v) > 1e16:
        return f"{v:e}"
    return repr(float(v))


def float_number(v):
    """A `float` limit as the source writes it; print_config_def() rounds it to a float again."""
    if abs(v) > 3.4e38:
        return "f32::MAX as f64" if v > 0 else "f32::MIN as f64"
    for digits in range(1, 10):
        short = float(f"{v:.{digits}g}")
        if struct.unpack("<f", struct.pack("<f", short))[0] == v:
            return number(short)
    return number(v)


def split_strings(s):
    """Config.cpp unescape_strings_cstyle() for the texts a default has."""
    out, at = [], 0
    while at < len(s):
        if s[at] == '"':
            at, cur = at + 1, ""
            while s[at] != '"':
                if s[at] == "\\":
                    at += 1
                    cur += {"n": "\n", "r": "\r"}.get(s[at], s[at])
                else:
                    cur += s[at]
                at += 1
            at += 1
        else:
            end = s.find(";", at)
            end = len(s) if end < 0 else end
            cur, at = s[at:end], end
        out.append(cur)
        if at < len(s):
            at += 1
            if at == len(s):
                out.append("")
    return out


class Writer:
    def __init__(self, engine):
        self.engine = engine
        self.submodule, self.app = ENGINES[engine]
        self.crate = ROOT / f"crates/libslic3r-{engine}"
        self.bambu, _, self.bambu_lists = read_dump(CORE / "tests/data/print_config/print_config_def.txt.gz", "bambu")
        self.options, self.order, self.lists = read_dump(self.crate / "tests/data/print_config_def.txt.gz", engine)
        pin = engine_sources(self.submodule)
        if engine == "orca":
            with tempfile.TemporaryDirectory() as at:
                self.read_sources(pin, with_pellet_printers(pin, at))
        else:
            self.read_sources(pin, pin)

    def read_sources(self, pin, source):
        """The headers and PrintConfig.cpp of `source`, which has its lines from `pin` but for the ones added to it."""
        read = lambda at, name: (at / name).read_text(errors="replace")
        self.pin_lines = {name: lines_of_pin(read(pin, name), read(source, name)) for name in ("PrintConfig.hpp", "PrintConfig.cpp") if source != pin}
        self.hpp = strip_comments(read(source, "PrintConfig.hpp"))
        self.cpp = strip_comments(read(source, "PrintConfig.cpp"))
        self.pellet = strip_comments(read(source, "PelletPrintConfig.inc")) if source != pin else ""
        self.lines = {}
        for m in re.finditer(r'(?:this->add|add_nullable|\badd)\w*\s*\(\s*"(\w+)"', self.cpp):
            self.lines.setdefault(m[1], self.cpp.count("\n", 0, m.start()) + 1)
        self.pellet_lines = {m[1]: self.pellet.count("\n", 0, m.start()) + 1 for m in re.finditer(r'this->add\("(\w+)"', self.pellet)}
        self.enums = {}
        for header in [source / "PrintConfig.hpp", *sorted(source.rglob("*.hpp"))]:
            for name, (line, members) in cpp_enums(strip_comments(header.read_text(errors="replace"))).items():
                self.enums.setdefault(name, (self.place(str(header.relative_to(source)), line), members))
        rust = (CORE / "src/print_config.rs").read_text()
        self.core_enums = {
            m[1]: [(n, int(v)) for n, v in re.findall(r"(\w+)\s*=\s*(\d+)", m[2])]
            for m in re.finditer(r"cpp_enum! \{(?:\s*///[^\n]*)*\s*(\w+) \{([^}]*)\}", rust)
        }
        # config.rs has this one, without the macro.
        self.core_enums["PrinterTechnology"] = [(t, n) for n, t in enumerate(TECHNOLOGY)]
        self.core_maps = {
            m[1]: dict(re.findall(r'\("([^"]*)",\s*(?:\w+::)?(\w+) as i32\)', m[2]))
            for m in re.finditer(r"pub static s_keys_map_(\w+): .*?keys_map\(&\[(.*?)\]\)", rust, re.S)
        }
        self.used = {}  # enum -> the engine's keys map
        self.paths = {}  # enum -> its path in the generated code

    def place(self, name, line):
        """`name:line` with the line of the pin."""
        line = self.pin_lines[name][line] if name in self.pin_lines else line
        return f"{name}:{line}" if line else f"{name} of libslic3r/orcaslicer-pellet"

    # enums ---------------------------------------------------------------------------------------------

    def enum_of(self, key):
        """The enum type whose key map the option `key` uses in the engine's source."""
        line = self.pellet_lines.get(key) or self.lines.get(key) or self.lines.get(key.removeprefix("filament_"))
        if line is None:
            sys.exit(f"{key}: no definition found in PrintConfig.cpp")
        body = "\n".join((self.pellet if key in self.pellet_lines else self.cpp).split("\n")[line : line + 60])
        stop = re.search(r"\bdef\w*\s*=\s*(?:this->)?add", body)
        body = body[: stop.start()] if stop else body
        m = re.search(r"enum_keys_map\s*=\s*&\s*(?:ConfigOptionEnum<\s*(\w+)\s*>::get_enum_values|s_keys_map_(\w+))", body)
        if m:
            return m[1] or m[2]
        # A helper makes the option: the enum whose key map has the option's names.
        names = {k for k, _ in self.options[key]["enum_keys_map"]}
        for at in re.finditer(r"s_keys_map_(\w+)\s*=?\s*\{(.*?)\};", self.cpp, re.S):
            if set(re.findall(r'"([^"]*)"', at[2])) == names:
                return at[1]
        sys.exit(f"{key}: no enum_keys_map in its definition at PrintConfig.cpp:{line}")

    def enum_path(self, name, keys_map):
        """`core::X` when the engine's enum and its key map are Bambu Studio's, else `enums::X`."""
        self.paths[name] = self.path_of(name, keys_map)
        return self.paths[name]

    def path_of(self, name, keys_map):
        members = [(n[0].upper() + n[1:], v) for n, v in self.enums[name][1]]
        core_map = self.core_maps.get(name)
        core = self.core_enums.get(name)
        if core is not None and core_map is not None:
            values = dict(core)
            if core == members and {k: values.get(v) for k, v in core_map.items()} == dict(keys_map):
                return f"core::{name}"
        self.used[name] = keys_map
        return f"enums::{name}"

    def enums_rs(self):
        out = [
            f"//! The enums of {self.app}'s PrintConfig.hpp that are not Bambu Studio's, with their key maps",
            "//! (PrintConfig.cpp). Written by scripts/parity/engine_options.py; do not edit.",
            "",
            "use libslic3r::config::t_config_enum_values;",
            "use libslic3r::print_config::enums::keys_map;",
            "use libslic3r::{config_option_enum_define_static_maps, cpp_enum};",
            "use std::sync::LazyLock;",
            "",
        ]
        place = lambda n: (lambda file, _, line: (file, int(line or 0)))(*self.enums[n][0].partition(":"))
        for name in sorted(self.used, key=place):
            at, members = self.enums[name]
            names = {}
            out.append("cpp_enum! {")
            out.append(f"    /// {at} `enum {name}`")
            out.append(f"    {name} {{")
            for n, v in members:
                names.setdefault(v, n[0].upper() + n[1:])
            for v, n in names.items():
                out.append(f"        {n} = {v},")
            out.append("    }")
            out.append("}")
            at = re.search(rf"s_keys_map_{name}\b", self.cpp)
            out.append("")
            out.append(f"/// {self.place('PrintConfig.cpp', self.cpp.count(chr(10), 0, at.start()) + 1)}")
            out.append("#[allow(non_upper_case_globals)]")
            out.append(f"pub static s_keys_map_{name}: LazyLock<t_config_enum_values> = LazyLock::new(|| {{")
            out.append("    keys_map(&[")
            for k, v in sorted(self.used[name], key=lambda kv: (kv[1], kv[0])):
                out.append(f"        ({text(k)}, {name}::{names[v]} as i32),")
            out.append("    ])")
            out.append("});")
            out.append(f"config_option_enum_define_static_maps!({name}, s_keys_map_{name}, s_keys_names_{name});")
            out.append("")
        return "\n".join(out)

    # static classes ------------------------------------------------------------------------------------

    def classes_rs(self):
        """PRINT_CONFIG_CLASS_DEFINE and PRINT_CONFIG_CLASS_DERIVED_DEFINE(0) of PrintConfig.hpp."""
        out = [
            f"//! The members of {self.app}'s static configuration classes (PrintConfig.hpp). Written by",
            "//! scripts/parity/engine_options.py; do not edit.",
            "",
            "use super::enums;",
            "use libslic3r::config::{ConfigOption, ConfigOptionEnum};",
            "use libslic3r::print_config::config_def::StaticPrintConfigClass;",
            "use libslic3r::print_config::enums as core;",
            "",
            "/// Name, parent classes, members (class of the member, key).",
            "pub static STATIC_PRINT_CONFIG_CLASSES: &[StaticPrintConfigClass] = &[",
        ]
        kinds = set()
        for m in re.finditer(r"^PRINT_CONFIG_CLASS_(DEFINE|DERIVED_DEFINE0?)\(\s*(\w+)\s*,", self.hpp, re.M):
            depth, at = 1, m.end()
            while depth:
                depth += {"(": 1, ")": -1}.get(self.hpp[at], 0)
                at += 1
            body, parents = self.hpp[m.end() : at - 1], []
            if m[1] != "DEFINE":
                head = re.match(r"\s*\(([^)]*)\)", body)
                parents = re.findall(r"\w+", head[1])
                body = body[head.end() :]
            members = re.findall(r"\(\(\s*([\w<>]+)\s*,\s*(\w+)\s*\)\)", body)
            kinds |= {c for c, _ in members}
            out.append(f"    // {self.place('PrintConfig.hpp', self.hpp.count(chr(10), 0, m.start()) + 1)}")
            out.append("    (")
            out.append(f'        "{m[2]}",')
            out.append(f"        &[{', '.join(text(x) for x in parents)}],")
            out.append("        &[")
            out += [f'            ("{c}", "{k}"),' for c, k in members]
            out += ["        ],", "    ),"]
        out += [
            "];",
            "",
            "/// A member whose class is an enum of this engine, default-constructed.",
            "pub fn new_static_member(cls: &str) -> Option<Box<dyn ConfigOption>> {",
            "    Some(match cls {",
        ]
        for c in sorted(k for k in kinds if "<" in k):
            name = re.search(r"<(\w+)>", c)[1]
            path = self.paths.get(name)
            if path is None:  # no option of print_config_def has it
                path = self.enum_path(name, self.map_in_source(name))
            out.append(f'        "{c}" => Box::new(ConfigOptionEnum::<{path}>::new()),')
        out += ["        _ => return None,", "    })", "}"]
        return "\n".join(out) + "\n"

    def map_in_source(self, name):
        """The key map of an enum no option has, from its s_keys_map in the source."""
        m = re.search(rf"s_keys_map_{name}\s*=?\s*\{{(.*?)\}};", self.cpp, re.S)
        values = dict(self.enums[name][1])
        return [(k, values[v]) for k, v in re.findall(r'\{\s*"([^"]*)"\s*,\s*(?:int\(|static_cast<int>\()?\s*(?:\w+::)?(\w+)', m[1])]

    # options -------------------------------------------------------------------------------------------

    def default(self, key, o):
        kind, nil, v = o["default"]
        exact = [number(x) for x in o.get("exact", [])]
        listed = lambda items: "vec![" + ", ".join(items) + "]"
        if kind == "Enum":
            path = self.enum_path(self.enum_of(key), o["enum_keys_map"])
            number_of = dict(o["enum_keys_map"])[v]
            return f"ConfigOptionEnum::<{path}>::with_value({path}::from_i32({number_of}))"
        if kind in ("EnumsGeneric", "EnumsGenericNullable"):
            return f"ConfigOption{kind}::from_values({listed([str(x) for x in v])})"
        if kind == "Bool":
            return f"ConfigOptionBool::with_value({'true' if v == '1' else 'false'})"
        if kind in ("Float", "Percent"):
            return f"ConfigOption{kind}::with_value({exact[0]})"
        if kind == "Int":
            return f"ConfigOptionInt::with_value({v})"
        if kind == "String":
            # ConfigOptionString::serialize() is escape_string_cstyle().
            plain = re.sub(r"\\(.)", lambda m: {"n": "\n", "r": "\r"}.get(m[1], m[1]), v)
            return f"ConfigOptionString::with_value({text(plain)})"
        if kind == "Strings":
            items = split_strings(v) if v else []
            if o["created"][0] == "Strings" and not v:
                return "ConfigOptionStrings::new()"
            return f"ConfigOptionStrings::from_values({listed([text(x) + '.to_string()' for x in items])})"
        if kind == "FloatOrPercent":
            return f"ConfigOptionFloatOrPercent::with_value({exact[0]}, {'true' if v.endswith('%') else 'false'})"
        parts = v.split(",") if v else []
        if kind in ("FloatsOrPercents", "FloatsOrPercentsNullable"):
            items = [f"FloatOrPercent::with({x}, {'true' if p.endswith('%') else 'false'})" for x, p in zip(exact, parts)]
            return f"ConfigOption{kind}::from_values({listed(items)})"
        if kind in ("Floats", "FloatsNullable", "Percents", "PercentsNullable"):
            items = [f"ConfigOption{kind}::nil_value()" if p == "nil" else x for x, p in zip(exact, parts)]
            return f"ConfigOption{kind}::from_values({listed(items)})"
        if kind in ("Ints", "IntsNullable"):
            items = [f"ConfigOption{kind}::nil_value()" if p == "nil" else p for p in parts]
            return f"ConfigOption{kind}::from_values({listed(items)})"
        if kind in ("Bools", "BoolsNullable"):
            if "nil" in parts:
                items = [f"ConfigOption{kind}::nil_value()" if p == "nil" else p for p in parts]
                return f"ConfigOption{kind}::from_values({listed(items)})"
            items = ["true" if p == "1" else "false" for p in parts]
            return f"ConfigOption{kind}::from_bools(&[{', '.join(items)}])"
        if kind == "Point":
            return f"ConfigOptionPoint::with_value(Vec2d::new({exact[0]}, {exact[1]}))"
        if kind == "Points":
            items = [f"Vec2d::new({x}, {y})" for x, y in zip(exact[::2], exact[1::2])]
            return f"ConfigOptionPoints::from_values({listed(items)})"
        sys.exit(f"{key}: a default of class {kind} is not handled")

    def assignments(self, key, new, old):
        """`def.<field> = ...;` for each field of `new` that is not `old`'s."""
        out = []
        for f in FIELDS:
            if f in ("key", "rank", "created") or new[f] == old[f] and f != "default":
                continue
            v = new[f]
            if f == "type":
                out.append(f"def.r#type = ConfigOptionType::{TYPES[v]};")
            elif f == "gui_type":
                out.append(f"def.gui_type = GUIType::{v};")
            elif f == "printer_technology":
                out.append(f"def.printer_technology = PrinterTechnology::{TECHNOLOGY[v]};")
            elif f == "mode":
                out.append(f"def.mode = ConfigOptionMode::{v};")
            elif f in TEXT:
                out.append(f"def.{f} = {text(v)}.to_string();")
            elif f in BOOLS:
                out.append(f"def.{f} = {'true' if v else 'false'};")
            elif f in LISTS:
                out.append(f"def.{f} = strings(&[{', '.join(text(x) for x in v)}]);")
            elif f in ("min", "max") and self.engine == "orca":
                out.append(f"def.{f} = {float_number(v)};")
            elif f in ("min", "max", "max_literal"):
                out.append(f"def.{f} = {number(v)};")
            elif f in ("height", "width"):
                out.append(f"def.{f} = {v};")
            elif f == "enum_keys_map":
                if v is None:
                    out.append("def.enum_keys_map = None;")
                else:
                    path = self.enum_path(self.enum_of(key), v)
                    out.append(f"def.enum_keys_map = Some(ConfigOptionEnum::<{path}>::get_enum_values());")
            elif f == "default":
                same = new["default"] == old["default"] and new.get("exact") == old.get("exact", new.get("exact"))
                # An enum's default is a value of the enum type, so a new type needs it again.
                if new["default"] and new["default"][0] == "Enum" and new["enum_keys_map"] != old["enum_keys_map"]:
                    same = False
                if same:
                    continue
                if v is None:
                    out.append("def.default_value = None;")
                else:
                    out.append(f"def.set_default_value(Box::new({self.default(key, new)}));")
        return out

    def options_rs(self):
        blank = dict(
            key="", type=0, nullable=False, gui_type="Undefined", gui_flags="", label="", full_label="",
            printer_technology=2, category="", tooltip="", sidetext="", cli="", cli_params="", ratio_over="",
            multiline=False, full_width=False, is_code=False, readonly=False, height=-1, width=-1,
            min=-2147483648.0, max=2147483647.0, max_literal=1.0, mode="ComSimple", aliases=[], shortcut=[],
            enum_values=[], enum_labels=[], enum_keys_map=None, default=None,
        )
        single = lambda v: struct.unpack("<f", struct.pack("<f", v))[0]
        unlimited = {"min": -sys.float_info.max, "max": sys.float_info.max}
        if self.engine == "orca":  # Config.hpp:2601-2602: the limits are floats
            largest = single(3.4028234663852886e38)
            blank["min"], blank["max"] = -largest, largest
        gone = sorted(self.bambu.keys() - self.options.keys())
        changed, added = [], []
        for key in dict.fromkeys(self.order):
            new = self.options[key]
            if key in self.bambu and key not in PIN_7AFF212_ONLY:
                old = dict(self.bambu[key])
                for f, limit in unlimited.items():
                    if old[f] == limit:
                        old[f] = blank[f]
                    elif self.engine == "orca":
                        old[f] = single(old[f])
                lines = self.assignments(key, new, old)
                if lines:
                    changed.append((key, lines))
            else:
                old = dict(blank, type=new["type"])
                lines = self.assignments(key, new, old)
                added.append((key, lines))

        def cite(key):
            if key in self.pellet_lines or key.startswith("multi_zone_"):
                return f"PelletPrintConfig.inc:{self.pellet_lines.get(key) or self.pellet.count(chr(10), 0, self.pellet.index('for (int zone')) + 1}"
            return self.place("PrintConfig.cpp", self.lines[key]) if key in self.lines else "PrintConfig.cpp, a generated key"


        def keys(name, doc, names):
            out = [f"/// {doc}", f"pub const {name}: [&str; {len(names)}] = ["]
            line = "   "
            for k in names:
                if len(line) + len(k) + 4 > 116:
                    out.append(line)
                    line = "   "
                line += f' "{k}",'
            return out + [line, "];", ""]

        out = [
            f"//! {self.app}'s options where they are not Bambu Studio's: {len(gone)} of Bambu Studio's {len(self.bambu)} are",
            f"//! gone, {len(changed)} changed, {len(added)} added. Written by scripts/parity/engine_options.py from the table the",
            "//! C++ engine builds (tests/data/print_config_def.txt.gz); do not edit. Line numbers are those of the",
            "//! engine's PrintConfig.cpp at the pin.",
            "",
            "use super::enums;",
            "use libslic3r::config::*;",
            "use libslic3r::geometry::Vec2d;",
            "use libslic3r::print_config::config_def::PrintConfigDef;",
            "use libslic3r::print_config::enums as core;",
            "",
            "fn strings(v: &[&str]) -> Vec<String> {",
            "    v.iter().map(|s| s.to_string()).collect()",
            "}",
            "",
        ]
        out += keys("GONE", f"Bambu Studio's options {self.app} does not have.", gone)
        out += keys("ORDER", "Every option, in the order the engine defines them (`serialization_key_ordinal`), some twice.", self.order)
        out += [
            "/// The options both engines have, where they differ.",
            "pub fn changed(this: &mut PrintConfigDef) {",
            "    let mut def: &mut ConfigOptionDef;",
        ]
        for key, lines in changed:
            out.append(f"    // {cite(key)}")
            out.append(f'    def = this.options.get_mut("{key}").expect("{key}");')
            out += ["    " + l for l in lines]
        out += [
            "}",
            "",
            "/// The options Bambu Studio does not have.",
            "pub fn added(this: &mut PrintConfigDef) {",
            "    let mut def: &mut ConfigOptionDef;",
        ]
        for key, lines in added:
            out.append(f"    // {cite(key)}")
            out.append(f'    def = this.add("{key}", ConfigOptionType::{TYPES[self.options[key]["type"]]});')
            out += ["    " + l for l in lines]
        out += ["}", ""]
        for name in ("extruder_option_keys", "extruder_retract_keys", "filament_option_keys", "filament_retract_keys"):
            out += keys(name.upper(), f"`m_{name}`", self.lists[name])
        body = "\n".join(out).rstrip("\n") + "\n"
        for line, name in (("use super::enums;\n", "enums::"), ("use libslic3r::print_config::enums as core;\n", "core::")):
            if not re.search(rf"(?<!::)\b{name}", body.replace(line, "")):
                body = body.replace(line, "")
        return body


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if len(args) != 1 or args[0] not in ENGINES:
        sys.exit(__doc__)
    w = Writer(args[0])
    options, classes = w.options_rs(), w.classes_rs()
    stale = 0
    for name, body in (("options.rs", options), ("classes.rs", classes), ("enums.rs", w.enums_rs())):
        path = w.crate / "src/print_config" / name
        if path.is_file() and path.read_text() == body:
            continue
        stale = 1
        if "--check" in sys.argv:
            print(f"{path.relative_to(ROOT)} is stale")
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(body)
            print(f"wrote {path.relative_to(ROOT)}")
    sys.exit(stale if "--check" in sys.argv else 0)


if __name__ == "__main__":
    main()
