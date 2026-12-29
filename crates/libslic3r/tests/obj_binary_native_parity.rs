//! R1035: ObjParser's private binary format against the pin (objparser.cpp 835-1010: `savevector`,
//! `savevectornameidx`, `objbinsave`, `loadvector`, `loadvectornameidx`, `objbinload`, `objequal`).
//! `tests/data/obj_binary/gen.cpp` linked against the pinned engine parsed `<n>.obj` with `ObjParser::objparse` and
//! wrote `<n>.objbin` with `objbinsave` (macOS arm64: 8-byte size_t, little endian). The port's objparse +
//! objbinsave must write the same bytes. The loader is not compared: the pin's `objbinload` cannot read its own
//! file (it reads the `size_t` version written by objbinsave into `int ObjData::version`, 4 bytes, and the next
//! count from the wrong offset; on these files `v.assign(cnt, T())` exhausts the memory and the process is killed),
//! where the port returns false on the short read.
use libslic3r::format::objparser::{objbinsave, objparse, ObjData};

#[test]
fn obj_binary_files_match_the_pin() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/obj_binary");
    let tmp = std::env::temp_dir().join(format!("obj_binary_native_parity_{}", std::process::id()));
    std::fs::create_dir_all(&tmp).unwrap();
    for n in 1..=4 {
        let mut data = ObjData::new();
        assert!(objparse(&dir.join(format!("{n}.obj")), &mut data), "{n}.obj");
        let out = tmp.join(format!("{n}.objbin"));
        assert!(objbinsave(&out, &data), "{n}");
        let ours = std::fs::read(&out).unwrap();
        let pins = std::fs::read(dir.join(format!("{n}.objbin"))).unwrap();
        assert_eq!(ours, pins, "{n}.objbin differs from the pin's");
    }
    let _ = std::fs::remove_dir_all(&tmp);
}
