"""Check release compilation of both the front end and the engine, plus ELF linkage."""

import json
import pathlib
import shlex
import subprocess
import sys

commands, binary = sys.argv[1:]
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

if sys.platform == "linux":
    headers = subprocess.check_output(["readelf", "-lW", binary], text=True)
    dynamic = subprocess.check_output(["readelf", "-dW", binary], text=True)
    if "GNU_RELRO" not in headers or "BIND_NOW" not in dynamic:
        sys.exit(f"{binary} needs RELRO and immediate binding")
