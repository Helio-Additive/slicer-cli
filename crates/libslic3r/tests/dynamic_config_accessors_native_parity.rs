//! R1036: DynamicConfig's typed accessors (opt_int, opt_enum<T>, opt_bool, opt_bool(key, idx), opt_bool_nullable,
//! opt_int(key, idx), opt_int_nullable, opt_enum(key, idx), opt_enum_nullable, opt<T>), size, the cbegin order and
//! erase (Config.hpp 2755-2843, Config.cpp 1967-1976) against tests/data/dynamic_config_accessors/gen.cpp's output
//! from the pinned engine, on the same eleven options (nil entries and indices past the end included).
use libslic3r::config::*;
use libslic3r::print_config::enums::SeamPosition;

fn join<T: ToString>(v: impl Iterator<Item = T>) -> String {
    v.map(|x| x.to_string()).collect::<Vec<_>>().join(" ")
}

#[test]
fn dynamic_config_accessors_match_the_pin() {
    let want = std::fs::read_to_string(format!("{}/tests/data/dynamic_config_accessors/vectors.txt", env!("CARGO_MANIFEST_DIR"))).unwrap();
    let mut cfg = DynamicConfig::new();
    cfg.set_key_value("i", Box::new(ConfigOptionInt { value: 7 }));
    cfg.set_key_value("eg", Box::new(ConfigOptionEnumGeneric::with_value(Some(ConfigOptionEnum::<SeamPosition>::get_enum_values()), 2)));
    cfg.set_key_value("e", Box::new(ConfigOptionEnum::<SeamPosition> { value: SeamPosition::from_int(3) }));
    cfg.set_key_value("b", Box::new(ConfigOptionBool { value: true }));
    cfg.set_key_value("b0", Box::new(ConfigOptionBool { value: false }));
    cfg.set_key_value("bs", Box::new(ConfigOptionBools { values: vec![0, 1, 1] }));
    cfg.set_key_value("bn", Box::new(ConfigOptionBoolsNullable { values: vec![1, ConfigOptionBoolsNullable::nil_value(), 0] }));
    cfg.set_key_value("is", Box::new(ConfigOptionInts::from_values(vec![4, 5, 6])));
    cfg.set_key_value("in", Box::new(ConfigOptionIntsNullable::from_values(vec![8, ConfigOptionIntsNullable::nil_value()])));
    cfg.set_key_value("es", Box::new(ConfigOptionEnumsGeneric::from_values(vec![1, 0, 2])));
    cfg.set_key_value("en", Box::new(ConfigOptionEnumsGenericNullable::from_values(vec![2, ConfigOptionIntsNullable::nil_value()])));
    let mut got: Vec<String> = Vec::new();
    got.push(format!("opt_int i {}", cfg.opt_int("i")));
    got.push(format!("opt_enum e {}", cfg.opt_enum::<SeamPosition>("e").unwrap().to_int()));
    got.push(format!("opt_enum eg {}", cfg.opt_enum::<SeamPosition>("eg").unwrap().to_int()));
    got.push(format!("opt_bool b {}", cfg.opt_bool("b") as i32));
    got.push(format!("opt_bool b0 {}", cfg.opt_bool("b0") as i32));
    got.push(format!("opt_bool_at bs {}", join((0..5).map(|i| cfg.opt_bool_at("bs", i) as i32))));
    got.push(format!("opt_bool_at bn {}", join((0..5).map(|i| cfg.opt_bool_at("bn", i) as i32))));
    got.push(format!("opt_bool_nullable bn {}", join((0..5).map(|i| cfg.opt_bool_nullable("bn", i) as i32))));
    got.push(format!("opt_int_at is {}", join((0..5).map(|i| cfg.opt_int_at("is", i)))));
    got.push(format!("opt_int_nullable in {}", join((0..4).map(|i| *cfg.opt_int_nullable("in", i)))));
    got.push(format!("opt_enum_at es {}", join((0..5).map(|i| cfg.opt_enum_at("es", i)))));
    got.push(format!("opt_enum_nullable en {}", join((0..4).map(|i| cfg.opt_enum_nullable("en", i)))));
    got.push(format!("opt i {} x {}", cfg.opt::<ConfigOptionInt>("i").is_some() as i32, cfg.opt::<ConfigOptionInt>("x").is_some() as i32));
    got.push(format!("size {}", cfg.size()));
    got.push(format!("keys {}", join(cfg.cbegin().map(|(k, _)| k.clone()))));
    let (e1, e2, e3) = (cfg.erase("bs"), cfg.erase("bs"), cfg.erase("nothing"));
    got.push(format!("erase {} {} {} {}", e1 as i32, e2 as i32, e3 as i32, cfg.size()));
    got.push(format!("keys {}", join(cfg.cbegin().map(|(k, _)| k.clone()))));
    assert_eq!(got, want.lines().collect::<Vec<_>>());
}
