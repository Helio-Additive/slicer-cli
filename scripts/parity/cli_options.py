#!/usr/bin/env python3
"""Writes the engines' tables of command line options: CLIActionsConfigDef, CLITransformConfigDef, CLIMiscConfigDef.

  python3 scripts/parity/cli_options.py bambu|orca|snapmaker <engine checkout> [--check]

Reads src/libslic3r/PrintConfig.cpp of the engine's checkout at the pin (references/<submodule>, or any other checkout of
it) and writes crates/libslic3r-<engine>/src/cli_config_def.rs. `--check` writes nothing and exits 1 when the file would
change. After an engine's pin moves: run it again.
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
NAMES = {"bambu": "Bambu Studio", "orca": "OrcaSlicer", "snapmaker": "Snapmaker Orca"}
CLASSES = [("actions", "CLIActionsConfigDef"), ("transforms", "CLITransformConfigDef"), ("misc", "CLIMiscConfigDef")]
TOKEN = re.compile(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"', re.S)
LITERAL = r'"(?:\\.|[^"\\])*"'
# The text of an option: literals side by side, in L() or not.
TEXT = rf'(?:L\()?\(?(?:u8)?((?:{LITERAL}\s*)+)\)?\)?'


def text_of(literals):
    """The text of C++ string literals side by side."""
    return "".join(json.loads(t) for t in re.findall(LITERAL, literals))


def rust(text):
    return json.dumps(text, ensure_ascii=False)


def body_of(source, cls):
    head = f"{cls}::{cls}()\n{{"
    at = source.index(head)
    end = source.index("\n}\n", at)
    line = source.count("\n", 0, at) + 1
    code = source[at + len(head):end]
    code = TOKEN.sub(lambda m: m.group(0) if m.group(0)[0] == '"' else "", code)
    return line, source.count("\n", 0, end) + 2, code


def option_lines(cls, code):
    """The statements of the constructor, each as a line of Rust."""
    out = []
    # Statements end in ';' outside of a literal.
    statements = [s.strip() for s in re.findall(rf'(?:{LITERAL}|[^";])+;', code)]
    rest = re.sub(rf'(?:{LITERAL}|[^";])+;', "", code)
    if re.sub(r"\s+|#.*", "", rest):
        sys.exit(f"{cls}: not read: {rest.strip()[:200]}")
    for s in statements:
        s = re.sub(r"^(?:#[^\n]*\n\s*)+", "", s).strip().rstrip(";").strip()
        if s == "ConfigOptionDef* def":
            continue
        if m := re.fullmatch(r'def = this->add\("(\w+)", co(\w+)\)', s):
            out.append(f'    let def = this.add("{m[1]}", ConfigOptionType::Co{m[2]});')
        elif m := re.fullmatch(rf"def->(label|tooltip|cli|cli_params|sidetext) = {TEXT}", s):
            out.append(f"    def.{m[1]} = {rust(text_of(m[2]))}.into();")
        elif m := re.fullmatch(r"def->min = (-?[\d.]+)", s):
            out.append(f"    def.min = {float(m[1])};")
        elif m := re.fullmatch(r"def->set_default_value\(new\s+ConfigOption(\w+)\((.*)\)\)", s, re.S):
            kind, value = m[1], m[2].strip()
            if value == "":
                default = f"ConfigOption{kind}::new()"
            elif kind == "String":
                default = f"ConfigOptionString::with_value({rust(text_of(value))}.to_owned())"
            elif kind == "Float":
                default = f"ConfigOptionFloat::with_value({float(value.rstrip('f'))})"
            elif kind in ("Int", "Bool"):
                default = f"ConfigOption{kind}::with_value({value})"
            else:
                sys.exit(f"{cls}: a default that is not read: {s}")
            out.append(f"    def.set_default_value(Box::new({default}));")
        else:
            sys.exit(f"{cls}: a statement that is not read: {s}")
    return out


def table(engine, checkout):
    source = (Path(checkout) / "src/libslic3r/PrintConfig.cpp").read_text()
    out = [
        f"//! {NAMES[engine]}'s options of the command line that are no print settings (PrintConfig.cpp).",
        "//! Written by scripts/parity/cli_options.py from the engine's source; do not edit.",
        "",
        "use libslic3r::cli_config_def::CliConfigDefs;",
        "use libslic3r::config::*;",
        "",
        "/// `cli_actions_config_def`, `cli_transform_config_def` and `cli_misc_config_def`.",
        "pub fn cli_config_defs() -> CliConfigDefs {",
        "    CliConfigDefs { actions: actions(), transforms: transforms(), misc: misc() }",
        "}",
    ]
    for name, cls in CLASSES:
        first, last, code = body_of(source, cls)
        out += ["", f"/// PrintConfig.cpp:{first}-{last} `{cls}::{cls}()`", f"fn {name}() -> ConfigDef {{", "    let mut this = ConfigDef::new();"]
        out += option_lines(cls, code)
        out += ["    this", "}"]
    return "\n".join(out) + "\n"


def main():
    args = [a for a in sys.argv[1:] if a != "--check"]
    if len(args) != 2 or args[0] not in NAMES:
        sys.exit(__doc__)
    text = table(*args)
    path = ROOT / f"crates/libslic3r-{args[0]}/src/cli_config_def.rs"
    if "--check" in sys.argv:
        if not path.exists() or path.read_text() != text:
            sys.exit(f"{path.relative_to(ROOT)} is not what the source gives")
        return
    path.write_text(text)
    print(f"{path.relative_to(ROOT)}: {text.count('this.add(')} options")


main()
