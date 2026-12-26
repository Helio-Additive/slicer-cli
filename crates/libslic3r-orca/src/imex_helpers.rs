//! OrcaSlicer's `IMEXHelpers.cpp`: printers with two or more independent carriages (IDEX and its kin). Only the pieces
//! the G-code of one plate asks for; the rest of the file serves the GUI and its validation.

/// IMEXHelpers.cpp:63-70 `int imex_physical_heater_for(bool is_imex, const ConfigOptionInts& pem, int logical_id)`
pub fn imex_physical_heater_for(is_imex: bool, pem: &[i32], logical_id: i32) -> i32 {
    if !is_imex || logical_id < 0 || logical_id >= pem.len() as i32 {
        return logical_id;
    }
    pem[logical_id as usize]
}

/// IMEXHelpers.hpp:29 `kImexPrimaryMode`: no parallel printing is in effect.
pub const IMEX_PRIMARY_MODE: &str = "primary";

/// IMEXHelpers.cpp:50-61 `int imex_pem_tool_for(int filament_id, const std::string& parallel_mode, const ConfigOptionInts& pem)`
pub fn imex_pem_tool_for(filament_id: i32, parallel_mode: &str, pem: &[i32]) -> i32 {
    let imex_parallel = !parallel_mode.is_empty() && parallel_mode != IMEX_PRIMARY_MODE;
    if !imex_parallel || filament_id < 0 || filament_id >= pem.len() as i32 {
        return -1;
    }
    pem[filament_id as usize]
}

/// IMEXHelpers.cpp:72-77 `bool imex_suppresses_bare_toolchange(const std::string& parallel_mode, unsigned int toolchange_count)`
pub fn imex_suppresses_bare_toolchange(parallel_mode: &str, toolchange_count: u32) -> bool {
    toolchange_count <= 1 && !parallel_mode.is_empty() && parallel_mode != IMEX_PRIMARY_MODE
}
