"""Check release compilation of both the front end and the engine, plus ELF linkage."""

import json
import pathlib
import shlex
import subprocess
import sys


def check_compile_flags(commands):
    expected = {"main.cpp", "bbs_3mf.cpp"}
    for entry in json.loads(pathlib.Path(commands).read_text()):
        source = pathlib.Path(entry["file"]).name
        if source in expected:
            flags = shlex.split(entry["command"])
            for flag in ("-fstack-protector-strong", "-D_FORTIFY_SOURCE=2"):
                if flag not in flags:
                    sys.exit(f"{source} missing {flag}")
            expected.remove(source)
    if expected:
        sys.exit(f"Missing compile commands for {expected}")


def check_elf(binary):
    headers = subprocess.check_output(["readelf", "-lW", binary], text=True)
    dynamic = subprocess.check_output(["readelf", "-dW", binary], text=True)
    if "GNU_RELRO" not in headers or "BIND_NOW" not in dynamic:
        sys.exit(f"{binary} needs RELRO and immediate binding")


if sys.argv[1] == "--packaged":
    if len(sys.argv) < 3:
        sys.exit("--packaged requires at least one binary")
    for binary in sys.argv[2:]:
        check_elf(binary)
else:
    commands, binary = sys.argv[1:]
    check_compile_flags(commands)
    if sys.platform == "linux":
        check_elf(binary)
