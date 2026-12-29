//! R1036: the option classes' static_type / type / scalar_type, the nil values, ConfigOptionBoolsTempl::get_at,
//! ConfigOptionEnum<T>::from_string (every key of InfillPattern, SeamPosition and SupportMaterialStyle and six
//! strings that are not keys), ConfigOptionDef::set_default_value / get_default_value and ConfigDef::add /
//! add_nullable against tests/data/config_option_types/gen.cpp's output from the pinned engine.
use libslic3r::config::*;
use libslic3r::print_config::enums::{InfillPattern, SeamPosition, SupportMaterialStyle};

fn from_string_of<T: ConfigEnum>(key: &str) -> String {
    let mut v = T::from_int(0);
    let ok = ConfigOptionEnum::<T>::from_string(key, &mut v);
    format!("{} {}", ok as i32, v.to_int())
}

#[test]
fn config_option_types_match_the_pin() {
    let text = std::fs::read_to_string(format!("{}/tests/data/config_option_types/vectors.txt", env!("CARGO_MANIFEST_DIR"))).unwrap();
    let t = |ty: ConfigOptionType| (ty as i32).to_string();
    let mut checked = 0usize;
    for line in text.lines() {
        let (head, want) = if line.starts_with("from_string ") {
            // from_string <enum> '<key>' ok value
            let open = line.find('\'').unwrap();
            let close = line.rfind('\'').unwrap();
            let key = &line[open + 1..close];
            let name = line["from_string ".len()..open].trim();
            let got = match name {
                "InfillPattern" => from_string_of::<InfillPattern>(key),
                "SeamPosition" => from_string_of::<SeamPosition>(key),
                "SupportMaterialStyle" => from_string_of::<SupportMaterialStyle>(key),
                _ => panic!("{name}"),
            };
            assert_eq!(got, line[close + 1..].trim(), "{line}");
            checked += 1;
            continue;
        } else {
            let mut parts = line.splitn(3, ' ');
            let a = parts.next().unwrap();
            let b = parts.next().unwrap();
            ((a.to_string(), b.to_string()), parts.next().unwrap_or("").to_string())
        };
        let got: String = match (head.0.as_str(), head.1.as_str()) {
            ("static_type", "Float") => t(ConfigOptionFloat::static_type()),
            ("static_type", "Floats") => t(ConfigOptionFloats::static_type()),
            ("static_type", "FloatsNullable") => t(ConfigOptionFloatsNullable::static_type()),
            ("static_type", "Int") => t(ConfigOptionInt::static_type()),
            ("static_type", "Ints") => t(ConfigOptionInts::static_type()),
            ("static_type", "IntsNullable") => t(ConfigOptionIntsNullable::static_type()),
            ("static_type", "String") => t(ConfigOptionString::static_type()),
            ("static_type", "Strings") => t(ConfigOptionStrings::static_type()),
            ("static_type", "Percent") => t(ConfigOptionPercent::static_type()),
            ("static_type", "Percents") => t(ConfigOptionPercents::static_type()),
            ("static_type", "PercentsNullable") => t(ConfigOptionPercentsNullable::static_type()),
            ("static_type", "FloatOrPercent") => t(ConfigOptionFloatOrPercent::static_type()),
            ("static_type", "FloatsOrPercents") => t(ConfigOptionFloatsOrPercents::static_type()),
            ("static_type", "FloatsOrPercentsNullable") => t(ConfigOptionFloatsOrPercentsNullable::static_type()),
            ("static_type", "Point") => t(ConfigOptionPoint::static_type()),
            ("static_type", "Points") => t(ConfigOptionPoints::static_type()),
            ("static_type", "Point3") => t(ConfigOptionPoint3::static_type()),
            ("static_type", "PointsGroups") => t(ConfigOptionPointsGroups::static_type()),
            ("static_type", "IntsGroups") => t(ConfigOptionIntsGroups::static_type()),
            ("static_type", "Bool") => t(ConfigOptionBool::static_type()),
            ("static_type", "Bools") => t(ConfigOptionBools::static_type()),
            ("static_type", "BoolsNullable") => t(ConfigOptionBoolsNullable::static_type()),
            ("static_type", "Enum") => t(<ConfigOptionEnum<InfillPattern> as ConfigOptionStaticType>::static_type()),
            ("static_type", "EnumGeneric") => {
                // The inherent function and the trait's give the same type.
                assert_eq!(ConfigOptionEnumGeneric::static_type() as i32, <ConfigOptionEnumGeneric as ConfigOptionStaticType>::static_type() as i32);
                t(<ConfigOptionEnumGeneric as ConfigOptionStaticType>::static_type())
            }
            ("static_type", "EnumsGeneric") => t(ConfigOptionEnumsGeneric::static_type()),
            ("type", "Point3") => t(ConfigOptionPoint3::new().type_()),
            ("type", "IntsGroups") => t(ConfigOptionIntsGroups::new().type_()),
            ("scalar_type", "Floats") => ConfigOptionFloats::new().scalar_type().to_string(),
            ("scalar_type", "Ints") => ConfigOptionInts::new().scalar_type().to_string(),
            ("scalar_type", "Strings") => ConfigOptionStrings::new().scalar_type().to_string(),
            ("scalar_type", "Percents") => ConfigOptionPercents::new().scalar_type().to_string(),
            ("scalar_type", "FloatsOrPercents") => ConfigOptionFloatsOrPercents::new().scalar_type().to_string(),
            ("scalar_type", "Points") => ConfigOptionPoints::new().scalar_type().to_string(),
            ("scalar_type", "Bools") => ConfigOptionBools::new().scalar_type().to_string(),
            ("scalar_type", "PointsGroups") => ConfigOptionPointsGroups::new().scalar_type().to_string(),
            ("scalar_type", "IntsGroups") => ConfigOptionIntsGroups::new().scalar_type().to_string(),
            ("nil_value", "Floats") => format!("{:016x}", ConfigOptionFloatsNullable::nil_value().to_bits()),
            ("nil_value", "Ints") => ConfigOptionIntsNullable::nil_value().to_string(),
            ("nil_value", "FloatsOrPercents") => {
                let v = ConfigOptionFloatsOrPercentsNullable::nil_value();
                format!("{:016x} {}", v.value.to_bits(), v.percent as i32)
            }
            ("nil_value", "Bools") => ConfigOptionBoolsNullable::nil_value().to_string(),
            ("get_at", "BoolsNullable") => {
                let b = ConfigOptionBoolsNullable { values: vec![1, ConfigOptionBoolsNullable::nil_value(), 0] };
                (0..5).map(|i| (b.get_at(i) as i32).to_string()).collect::<Vec<_>>().join(" ")
            }
            ("get_at", "Bools") => {
                let b = ConfigOptionBools { values: vec![0, 1] };
                (0..4).map(|i| (b.get_at(i) as i32).to_string()).collect::<Vec<_>>().join(" ")
            }
            ("default_value", "Float") => {
                let mut def = ConfigOptionDef::default();
                def.set_default_value(Box::new(ConfigOptionFloat::with_value(2.5)));
                format!("{:016x}", def.get_default_value::<ConfigOptionFloat>().unwrap().value.to_bits())
            }
            ("default_value", "Ints") => {
                let mut def = ConfigOptionDef::default();
                def.set_default_value(Box::new(ConfigOptionInts::from_values(vec![3, 4, 5])));
                def.get_default_value::<ConfigOptionInts>().unwrap().values.iter().map(|v| v.to_string()).collect::<Vec<_>>().join(" ")
            }
            ("add", "alpha") | ("add_nullable", "beta") => {
                // The generator's three calls on one definition: add alpha, add_nullable beta, add alpha again.
                checked += 1;
                continue;
            }
            other => panic!("unknown line {other:?}"),
        };
        assert_eq!(got, want, "{line}");
        checked += 1;
    }
    // ConfigDef::add / add_nullable, the generator's sequence on one definition.
    let want: Vec<&str> = text.lines().filter(|l| l.starts_with("add")).collect();
    let mut d = ConfigDef::new();
    let a = d.add("alpha", ConfigOptionType::CoFloats);
    let l1 = format!("add alpha {} {}", a.r#type as i32, a.nullable as i32);
    let l1 = format!("{l1} {}", d.has("alpha") as i32);
    let b = d.add_nullable("beta", ConfigOptionType::CoBools);
    let l2 = format!("add_nullable beta {} {}", b.r#type as i32, b.nullable as i32);
    let l2 = format!("{l2} {}", d.has("beta") as i32);
    let a2 = d.add("alpha", ConfigOptionType::CoInt);
    let l3 = format!("add alpha {} {}", a2.r#type as i32, a2.nullable as i32);
    let l3 = format!("{l3} {}", d.options.len());
    assert_eq!(want, vec![l1.as_str(), l2.as_str(), l3.as_str()]);
    assert_eq!(checked, text.lines().count());
}
