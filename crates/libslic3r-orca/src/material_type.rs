//! MaterialType.cpp and MaterialType.hpp: what the engine knows of each type of filament.

const DEFAULT_MIN_TEMP: i32 = 190;
const DEFAULT_MAX_TEMP: i32 = 300;
const DEFAULT_CHAMBER_MIN_TEMP: i32 = 0;
const DEFAULT_CHAMBER_MAX_TEMP: i32 = 100;
const DEFAULT_ADHESION_COEFFICIENT: f64 = 1.0;
const DEFAULT_YIELD_STRENGTH: f64 = 0.02;
const DEFAULT_THERMAL_LENGTH: f64 = 200.0;

/// MaterialType.hpp `struct MaterialTypeInfo`
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MaterialTypeInfo {
    pub name: &'static str,
    pub min_temp: i32,
    pub max_temp: i32,
    pub chamber_min_temp: i32,
    pub chamber_max_temp: i32,
    pub adhesion_coefficient: f64,
    pub yield_strength: f64,
    pub thermal_length: f64,
}

#[allow(clippy::too_many_arguments)]
const fn info(
    name: &'static str,
    min_temp: i32,
    max_temp: i32,
    chamber_min_temp: i32,
    chamber_max_temp: i32,
    adhesion_coefficient: f64,
    yield_strength: f64,
    thermal_length: f64,
) -> MaterialTypeInfo {
    MaterialTypeInfo { name, min_temp, max_temp, chamber_min_temp, chamber_max_temp, adhesion_coefficient, yield_strength, thermal_length }
}

/// MaterialType.cpp:18-101 `MaterialType::all()`
#[rustfmt::skip]
static MATERIAL_TYPES: [MaterialTypeInfo; 76] = [
    info("ABS", 190, 300, 50, 65, 1.0, 0.1, 100.0),
    info("ABS-CF", 220, 300, 50, 65, 1.0, 0.1, 100.0),
    info("ABS-GF", 240, 280, 50, 65, 1.0, 0.1, 100.0),
    info("ASA", 220, 300, 50, 65, 1.0, 0.1, 100.0),
    info("ASA-CF", 230, 300, 50, 65, 1.0, 0.1, 100.0),
    info("ASA-GF", 240, 300, 50, 65, 1.0, 0.1, 100.0),
    info("ASA-AERO", 240, 280, 50, 65, 1.0, 0.1, 100.0),
    info("BVOH", 190, 240, 0, 70, 1.0, 0.02, 200.0),
    info("CoPE", 190, 240, 0, 45, 1.0, 0.02, 200.0),
    info("EVA", 175, 220, 0, 50, 1.0, 0.02, 200.0),
    info("FLEX", 210, 230, 0, 50, 0.5, 0.02, 1000.0),
    info("HIPS", 220, 270, 50, 60, 1.0, 0.02, 200.0),
    info("PA", 235, 280, 50, 60, 1.0, 0.02, 100.0),
    info("PA-CF", 240, 315, 50, 60, 1.0, 0.02, 100.0),
    info("PA-GF", 240, 290, 50, 60, 1.0, 0.02, 100.0),
    info("PA6", 260, 300, 50, 60, 1.0, 0.02, 100.0),
    info("PA6-CF", 230, 300, 50, 60, 1.0, 0.02, 100.0),
    info("PA6-GF", 260, 300, 50, 60, 1.0, 0.02, 100.0),
    info("PA11", 275, 295, 50, 60, 1.0, 0.02, 100.0),
    info("PA11-CF", 275, 295, 50, 60, 1.0, 0.02, 100.0),
    info("PA11-GF", 275, 295, 50, 60, 1.0, 0.02, 100.0),
    info("PA12", 250, 270, 50, 60, 1.0, 0.02, 100.0),
    info("PA12-CF", 250, 300, 50, 60, 1.0, 0.02, 100.0),
    info("PA12-GF", 255, 270, 50, 60, 1.0, 0.02, 100.0),
    info("PAHT", 260, 310, 55, 65, 1.0, 0.02, 200.0),
    info("PAHT-CF", 270, 310, 55, 65, 1.0, 0.02, 200.0),
    info("PAHT-GF", 270, 310, 55, 65, 1.0, 0.02, 200.0),
    info("PC", 240, 300, 60, 70, 1.0, 0.02, 40.0),
    info("PC-ABS", 230, 270, 60, 70, 1.0, 0.02, 80.0),
    info("PC-CF", 270, 295, 60, 70, 1.0, 0.02, 80.0),
    info("PC-PBT", 260, 300, 60, 70, 1.0, 0.02, 40.0),
    info("PCL", 130, 170, 0, 45, 1.0, 0.02, 200.0),
    info("PCTG", 220, 300, 0, 55, 2.0, 0.02, 200.0),
    info("PE", 175, 260, 45, 60, 1.0, 0.02, 200.0),
    info("PE-CF", 175, 260, 45, 60, 1.0, 0.02, 200.0),
    info("PE-GF", 230, 270, 45, 60, 1.0, 0.02, 200.0),
    info("PEI-1010", 370, 430, 80, 100, 1.0, 0.02, 200.0),
    info("PEI-1010-CF", 380, 430, 80, 100, 1.0, 0.02, 200.0),
    info("PEI-1010-GF", 380, 430, 80, 100, 1.0, 0.02, 200.0),
    info("PEI-9085", 350, 390, 80, 100, 1.0, 0.02, 200.0),
    info("PEI-9085-CF", 365, 390, 80, 100, 1.0, 0.02, 200.0),
    info("PEI-9085-GF", 370, 390, 80, 100, 1.0, 0.02, 200.0),
    info("PEEK", 350, 460, 80, 100, 1.0, 0.02, 200.0),
    info("PEEK-CF", 380, 410, 80, 100, 1.0, 0.02, 200.0),
    info("PEEK-GF", 375, 410, 80, 100, 1.0, 0.02, 200.0),
    info("PEKK", 325, 400, 80, 100, 1.0, 0.02, 200.0),
    info("PEKK-CF", 360, 400, 80, 100, 1.0, 0.02, 200.0),
    info("PES", 340, 390, 80, 100, 1.0, 0.02, 200.0),
    info("PET", 200, 290, 0, 55, 2.0, 0.3, 100.0),
    info("PET-CF", 240, 320, 0, 55, 2.0, 0.3, 100.0),
    info("PET-GF", 280, 320, 0, 55, 2.0, 0.3, 100.0),
    info("PETG", 190, 260, 0, 55, 2.0, 0.3, 100.0),
    info("PETG-CF", 230, 290, 0, 55, 1.0, 0.3, 100.0),
    info("PETG-GF", 210, 270, 0, 55, 1.0, 0.3, 100.0),
    info("PHA", 190, 250, 0, 55, 1.0, 0.02, 200.0),
    info("PI", 390, 410, 90, 100, 1.0, 0.02, 200.0),
    info("PLA", 180, 240, 0, 45, 1.0, 0.02, 200.0),
    info("PLA-AERO", 220, 270, 0, 55, 1.0, 0.02, 200.0),
    info("PLA-CF", 190, 250, 0, 50, 1.0, 0.02, 200.0),
    info("POM", 210, 250, 50, 65, 1.0, 0.02, 200.0),
    info("PP", 200, 240, 45, 60, 1.0, 0.02, 200.0),
    info("PP-CF", 210, 250, 45, 60, 1.0, 0.02, 200.0),
    info("PP-GF", 220, 260, 45, 60, 1.0, 0.02, 200.0),
    info("PPA-CF", 260, 300, 55, 70, 1.0, 0.02, 200.0),
    info("PPA-GF", 260, 290, 55, 70, 1.0, 0.02, 200.0),
    info("PPS", 300, 345, 90, 100, 1.0, 0.02, 200.0),
    info("PPS-CF", 295, 350, 90, 100, 1.0, 0.02, 200.0),
    info("PPSU", 360, 420, 90, 100, 1.0, 0.02, 200.0),
    info("PSU", 350, 380, 90, 100, 1.0, 0.02, 200.0),
    info("PVA", 185, 250, 0, 60, 1.0, 0.02, 200.0),
    info("PVB", 190, 250, 0, 55, 1.0, 0.02, 200.0),
    info("PVDF", 245, 265, 40, 60, 1.0, 0.02, 200.0),
    info("SBS", 195, 250, 0, 55, 1.0, 0.02, 200.0),
    info("TPI", 420, 445, 90, 100, 1.0, 0.02, 200.0),
    info("TPS", 230, 290, 0, 50, 0.5, 0.02, 1000.0),
    info("TPU", 175, 260, 0, 50, 0.5, 0.02, 1000.0),
];

/// MaterialType.cpp:18-101
pub fn all() -> &'static [MaterialTypeInfo] {
    &MATERIAL_TYPES
}

/// MaterialType.cpp:103-108
pub fn find(name: &str) -> Option<&'static MaterialTypeInfo> {
    all().iter().find(|info| info.name == name)
}

/// MaterialType.cpp:110-122: the lowest and the highest temperature, and whether the type is known.
pub fn get_temperature_range(name: &str) -> (i32, i32, bool) {
    find(name).map_or((DEFAULT_MIN_TEMP, DEFAULT_MAX_TEMP, false), |info| (info.min_temp, info.max_temp, true))
}

/// MaterialType.cpp:124-136
pub fn get_chamber_temperature_range(name: &str) -> (i32, i32, bool) {
    find(name).map_or((DEFAULT_CHAMBER_MIN_TEMP, DEFAULT_CHAMBER_MAX_TEMP, false), |info| (info.chamber_min_temp, info.chamber_max_temp, true))
}

/// MaterialType.cpp:138-148. The callers do not ask whether the type is known.
pub fn get_adhesion_coefficient(name: &str) -> f64 {
    find(name).map_or(DEFAULT_ADHESION_COEFFICIENT, |info| info.adhesion_coefficient)
}

/// MaterialType.cpp:150-160
pub fn get_yield_strength(name: &str) -> f64 {
    find(name).map_or(DEFAULT_YIELD_STRENGTH, |info| info.yield_strength)
}

/// MaterialType.cpp:162-172
pub fn get_thermal_length(name: &str) -> f64 {
    find(name).map_or(DEFAULT_THERMAL_LENGTH, |info| info.thermal_length)
}
