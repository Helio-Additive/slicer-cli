//! The part of OrcaSlicer's `MultiNozzleUtils.cpp` that Bambu Studio's has not got.

/// MultiNozzleUtils.cpp:63-111 `void normalize_nozzle_map_per_layer(std::vector<std::vector<int>> &layer_filament_nozzle_maps,
/// const std::vector<std::vector<unsigned int>> &layer_filaments)`
pub fn normalize_nozzle_map_per_layer(layer_filament_nozzle_maps: &mut [Vec<i32>], layer_filaments: &[Vec<u32>]) {
    let filament_count = layer_filament_nozzle_maps.iter().map(Vec::len).max().unwrap_or(0);
    let mut last_used_nozzle = vec![-1; filament_count];
    // `first_used_nozzle` and `first_used_layer`: the nozzle and the layer of each filament's first use.
    let mut first_used: Vec<Option<(i32, usize)>> = vec![None; filament_count];

    // Forward pass: layers that extrude a filament define its nozzle; layers that don't inherit
    // the nozzle it last used (carry-forward), remembering the first-ever nozzle for the back-fill.
    for (layer_id, layer_map) in layer_filament_nozzle_maps.iter_mut().enumerate() {
        let used = layer_filaments.get(layer_id).map_or(&[][..], Vec::as_slice);
        for (filament_id, nozzle) in layer_map.iter_mut().enumerate() {
            if used.contains(&(filament_id as u32)) {
                last_used_nozzle[filament_id] = *nozzle;
                first_used[filament_id].get_or_insert((*nozzle, layer_id));
            } else if last_used_nozzle[filament_id] >= 0 {
                *nozzle = last_used_nozzle[filament_id];
            }
        }
    }

    // Back-fill pass: layers before a filament's first use inherit the first nozzle it ever uses.
    for (layer_id, layer_map) in layer_filament_nozzle_maps.iter_mut().enumerate() {
        for (nozzle, first_used) in layer_map.iter_mut().zip(&first_used) {
            if let Some((first_nozzle, _)) = first_used.filter(|&(_, first_layer)| layer_id < first_layer) {
                *nozzle = first_nozzle;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::normalize_nozzle_map_per_layer;

    /// Filament 0 prints on the layers 1 and 3 with the nozzles 2 and 4, filament 1 never.
    #[test]
    fn a_filament_keeps_its_nozzle_between_its_layers() {
        let mut maps = vec![vec![0, 0], vec![2, 0], vec![0, 0], vec![4, 0], vec![1, 0]];
        normalize_nozzle_map_per_layer(&mut maps, &[vec![], vec![0], vec![], vec![0]]);
        assert_eq!(maps, [[2, 0], [2, 0], [2, 0], [4, 0], [4, 0]]);
    }
}
