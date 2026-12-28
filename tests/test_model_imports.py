"""Exercise the model format boundary through both layout commands and Bambu export."""

import base64
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile


def fixtures(root):
    vertices = [(x, y, z) for x in (0, 20) for y in (0, 20) for z in (0, 20)]
    faces = [(0,2,3),(0,3,1),(4,5,7),(4,7,6),(0,1,5),(0,5,4),
             (2,6,7),(2,7,3),(0,4,6),(0,6,2),(1,3,7),(1,7,5)]
    pos = b"".join(struct.pack("<3f", *p) for p in vertices)
    idx = b"".join(struct.pack("<3H", *reversed(t)) for t in faces)
    blob = pos + idx
    model = {
        "asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1}]}],
        "buffers": [{"byteLength": len(blob)}],
        "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": len(pos)},
                        {"buffer": 0, "byteOffset": len(pos), "byteLength": len(idx)}],
        "accessors": [{"bufferView": 0, "componentType": 5126, "count": 8, "type": "VEC3",
                       "min": [0, 0, 0], "max": [20, 20, 20]},
                      {"bufferView": 1, "componentType": 5123, "count": 36, "type": "SCALAR"}],
    }

    def write_glb(name):
        header = json.dumps(model).encode()
        header += b" " * (-len(header) % 4)
        chunks = (struct.pack("<I4s", len(header), b"JSON") + header +
                  struct.pack("<I4s", len(blob), b"BIN\0") + blob)
        (root / name).write_bytes(struct.pack("<4sII", b"glTF", 2, 12 + len(chunks)) + chunks)

    write_glb("blob")
    (root / "mesh.bin").write_bytes(blob)
    model["buffers"][0]["uri"] = "mesh.bin"
    (root / "external.gltf").write_text(json.dumps(model))
    model["buffers"][0]["uri"] = "data:application/octet-stream;base64," + base64.b64encode(blob).decode()
    (root / "embedded.gltf").write_text(json.dumps(model))
    model["images"] = [{"uri": "color.png"}]
    model["textures"] = [{"source": 0}]
    model["materials"] = [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}}]
    model["meshes"][0]["primitives"][0]["material"] = 0
    (root / "texture.gltf").write_text(json.dumps(model))
    del model["buffers"][0]["uri"]
    write_glb("texture.glb")
    (root / "color.png").write_bytes(b"original texture")


def check(binary, root):
    def run(*args):
        return subprocess.run([binary, *args], cwd=root, capture_output=True, text=True, errors="replace")

    engine = json.loads(run("layout", "capabilities", "--json").stdout)["engine"]
    (root / "machine.json").write_text("{}")
    request = {"schemaVersion": 1, "engine": engine, "profilesDir": str(root),
               "profiles": {"machine": "machine.json"},
               "models": [{"id": "cube", "path": "external.gltf"}]}
    (root / "plan.json").write_text(json.dumps(request))
    (root / "layout.json").write_text(json.dumps({"objects": [{"stl": "external.gltf"}]}))
    hint = "Embed external buffers and textures"
    expected = hint if engine == "bambu" else "Unsupported layout model"
    for args in [("--layout", "layout.json"), ("--layout-plan", "--input", "plan.json")]:
        result = run(*args)
        assert result.returncode and expected in result.stderr, result
    if engine != "bambu":
        return
    assert run("embedded.gltf", "--info").returncode == 0
    if os.name != "nt":
        (root / "link.glb").symlink_to("blob")
        linked = run("link.glb", "--info")
        assert linked.returncode == 0, linked
    for model, sidecar in [("external.gltf", "mesh.bin"), ("texture.gltf", "color.png"), ("texture.glb", "color.png")]:
        before = (root / sidecar).read_bytes()
        info = run(model, "--info")
        assert info.returncode and hint in info.stderr, info
        details = run("--engine-info", model)
        assert details.returncode and hint in json.loads(details.stdout)["error"], details
        result = run(model, "--slice", "1", "--printer-preset", "Bambu Lab A1 mini 0.4 nozzle",
                     "--outputdir", model + "-out", "--export-3mf", "../" + sidecar)
        assert result.returncode and (root / sidecar).read_bytes() == before, result
        report = json.loads((root / (model + "-out") / "result.json").read_text())
        assert report["return_code"] == -6 and hint in report["error_string"], report


if len(sys.argv) < 2:
    sys.exit("usage: test_model_imports.py BINARY [BINARY ...]")

for arg in sys.argv[1:]:
    with tempfile.TemporaryDirectory() as directory:
        fixtures(Path(directory))
        check(Path(arg).resolve(), Path(directory))
        print("PASS", arg)
