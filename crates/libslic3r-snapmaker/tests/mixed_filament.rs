//! Snapmaker Orca's `MixedFilamentManager` against the C++ at the pin (MixedFilament.cpp): the rows that a definition gives and
//! the physical filament of every layer.
//!
//! `tests/data/mixed_filament/mixed_filament.txt.gz` is the output of `gen.cpp` beside it, whose header describes its lines.

use libslic3r_snapmaker::mixed_filament::MixedFilamentManager;
use std::io::Read;

fn read_vectors() -> String {
    let path = format!("{}/tests/data/mixed_filament/mixed_filament.txt.gz", env!("CARGO_MANIFEST_DIR"));
    let file = std::fs::File::open(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn float(bits: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(bits, 16).expect("the bits of a float"))
}

fn number<T: std::str::FromStr>(text: &str) -> T {
    text.parse().unwrap_or_else(|_| panic!("a number: {text}"))
}

/// The manager of a `case` line and its `definitions` line.
fn manager_of(case: &[&str], definitions: &str) -> MixedFilamentManager {
    MixedFilamentManager::set_auto_generate_enabled(case[0] == "1");
    let n = number(case[1]);
    let mut manager = MixedFilamentManager::default();
    manager.clear_custom_entries();
    manager.auto_generate(n);
    manager.load_custom_entries(definitions, n);
    manager.apply_gradient_settings(number(case[2]), float(case[4]), float(case[5]), case[3] == "1");
    manager
}

fn rows_of(manager: &MixedFilamentManager) -> Vec<String> {
    let row = |mf: &libslic3r_snapmaker::mixed_filament::MixedFilament| {
        let numbers = [
            i64::from(mf.ratio_a),
            i64::from(mf.ratio_b),
            i64::from(mf.mix_b_percent),
            i64::from(mf.distribution_mode),
            i64::from(mf.local_z_max_sublayers),
            i64::from(mf.gradient_enabled),
        ];
        let floats = [mf.gradient_start, mf.gradient_end, mf.component_a_surface_offset, mf.component_b_surface_offset];
        let flags = [mf.enabled, mf.deleted, mf.custom, mf.origin_auto];
        let mut out = format!("{} {} {}", mf.component_a, mf.component_b, mf.stable_id);
        numbers.iter().for_each(|n| out += &format!(" {n}"));
        floats.iter().for_each(|f| out += &format!(" {:08x}", f.to_bits()));
        flags.iter().for_each(|f| out += &format!(" {}", u8::from(*f)));
        out + &format!(" {}|{}|{}|{}", mf.ui_mode, mf.manual_pattern, mf.gradient_component_ids, mf.gradient_component_weights)
    };
    manager.mixed_filaments().iter().map(row).collect()
}

#[test]
fn rows_and_filaments_of_every_layer() {
    libslic3r_snapmaker::install();
    let text = read_vectors();
    let (mut cases, mut rows, mut answers, mut wrong) = (0, 0, 0, Vec::new());
    for case_text in text.split("end\n").filter(|case| !case.is_empty()) {
        cases += 1;
        let mut lines = case_text.lines();
        let case_line = lines.next().expect("a case").strip_prefix("case ").expect("a case");
        let definitions = lines.next().expect("the definitions").strip_prefix("definitions ").expect("the definitions");
        let case: Vec<&str> = case_line.split(' ').collect();
        let n: usize = number(case[1]);
        let manager = manager_of(&case, definitions);

        let want: Vec<&str> = case_text.lines().filter_map(|line| line.strip_prefix("row ")).collect();
        let got = rows_of(&manager);
        rows += want.len();
        if got != want {
            wrong.push(format!("{case_line} {definitions}\n  C++  {want:#?}\n  Rust {got:#?}"));
            continue;
        }
        for line in lines.filter_map(|line| line.strip_prefix("ask ")) {
            let ask: Vec<&str> = line.split(' ').collect();
            let (layer, perimeter): (i32, i32) = (number(ask[0]), number(ask[1]));
            let [z, height, height_a, height_b, base] = [2, 3, 4, 5, 6].map(|i| float(ask[i]));
            let weighted = ask[7] == "1";
            assert_eq!(ask.len() - 8, manager.total_filaments(n) + 2, "{definitions}");
            for (id, want) in ask[8..].iter().enumerate() {
                let id = id as u32;
                let mut got = format!(
                    "{},{},{},{:08x}",
                    manager.resolve(id, n, layer, z, height, weighted),
                    manager.resolve_perimeter(id, n, layer, perimeter, z, height, weighted),
                    manager.effective_painted_region_filament_id(id, n, layer, z, height, height_a, height_b, base),
                    manager.component_surface_offset(id, n, layer, z, height, weighted).to_bits()
                );
                for filament in manager.ordered_perimeter_extruders(id, n, layer, z, height, weighted) {
                    got += &format!(",{filament}");
                }
                answers += 1;
                if got != **want {
                    wrong.push(format!("{case_line} {definitions}\n  filament {id} of {line}\n  C++  {want}\n  Rust {got}"));
                }
            }
        }
    }
    println!("{cases} cases, {rows} rows, {answers} answers");
    assert!(wrong.is_empty(), "{} wrong:\n{}", wrong.len(), wrong[..wrong.len().min(6)].join("\n"));
}
