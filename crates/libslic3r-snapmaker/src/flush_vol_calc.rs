//! FlushVolCalc.cpp of Snapmaker Orca: the flush volume between two colours, without the data sets of the other two engines.

use libslic3r::flush_vol_calc::FlushVolCalculator;

/// FlushVolCalc.cpp:10 `g_min_flush_volume_from_support`
pub const G_MIN_FLUSH_VOLUME_FROM_SUPPORT: i32 = 420;
/// FlushVolCalc.cpp:13 `g_max_flush_volume`
pub const G_MAX_FLUSH_VOLUME: i32 = 800;

/// FlushVolCalc.cpp:47-96 `FlushVolCalculator(min, g_max_flush_volume).calc_flush_vol(...)`, the colours as RGBA.
pub fn calc_flush_vol(min_flush_vol: i32, src: [u8; 4], dst: [u8; 4]) -> i32 {
    // BBS: Transparent materials are treated as white materials
    let opaque = |[r, g, b, a]: [u8; 4]| if a == 0 { [255; 3] } else { [r, g, b] };
    let ([src_r, src_g, src_b], [dst_r, dst_g, dst_b]) = (opaque(src), opaque(dst));
    let flush_volume = FlushVolCalculator::calc_flush_vol_hsv(src_r, src_g, src_b, dst_r, dst_g, dst_b) + min_flush_vol as f32;
    (flush_volume as i32).min(G_MAX_FLUSH_VOLUME)
}
