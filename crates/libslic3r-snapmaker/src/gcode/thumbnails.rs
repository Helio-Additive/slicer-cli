//! Snapmaker Orca's `GCode/Thumbnails.cpp` and `GCode/Thumbnails.hpp`: the list of thumbnails a configuration asks for. Bambu
//! Studio has no such file. The compression of a picture (Thumbnails.cpp:46-527) needs a program that renders one, which a
//! command line does not have.

use crate::print_config::enums::GCodeThumbnailsFormat;
use libslic3r::config::{istringstream_double, ConfigOptionEnum};
use libslic3r::enum_bitmask::EnumBitmask;

/// Thumbnails.hpp:17 `enum class ThumbnailError : int`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThumbnailError {
    InvalidVal = 0,
    OutOfRange = 1,
    InvalidExt = 2,
}

impl From<ThumbnailError> for u32 {
    fn from(e: ThumbnailError) -> u32 {
        e as u32
    }
}

/// Thumbnails.hpp:18
pub type ThumbnailErrors = EnumBitmask<ThumbnailError>;

/// Thumbnails.hpp:38 `typedef std::vector<std::pair<GCodeThumbnailsFormat, Vec2d>> GCodeThumbnailDefinitionsList;`
pub type GCodeThumbnailDefinitionsList = Vec<(GCodeThumbnailsFormat, [f64; 2])>;

/// `std::getline(is, item, delim)`: the text up to the delimiter, which is taken from the stream with it; `None` when the
/// stream has nothing left.
fn getline<'a>(is: &mut &'a [u8], delim: u8) -> Option<&'a [u8]> {
    if is.is_empty() {
        return None;
    }
    match is.iter().position(|&c| c == delim) {
        Some(pos) => {
            let item = &is[..pos];
            *is = &is[pos + 1..];
            Some(item)
        }
        None => Some(std::mem::take(is)),
    }
}

/// Thumbnails.cpp:531-580 `make_and_check_thumbnail_list(const std::string& thumbnails_string, const std::string_view def_ext)`
pub fn make_and_check_thumbnail_list(thumbnails_string: &str, def_ext: &str) -> (GCodeThumbnailDefinitionsList, ThumbnailErrors) {
    let mut errors = ThumbnailErrors::default();
    // generate thumbnails data to process it
    let mut thumbnails_list = GCodeThumbnailDefinitionsList::new();
    if thumbnails_string.is_empty() {
        return (thumbnails_list, errors);
    }

    let mut is = thumbnails_string.as_bytes();
    while let Some(point_str) = getline(&mut is, b',') {
        let mut point = [0.0_f64; 2];
        let mut iss = point_str;
        if let Some(coord_str) = getline(&mut iss, b'x').filter(|s| !s.is_empty()) {
            istringstream_double(coord_str, &mut point[0]);
            if let Some(coord_str) = getline(&mut iss, b'/').filter(|s| !s.is_empty()) {
                istringstream_double(coord_str, &mut point[1]);

                if 0.0 < point[0] && point[0] < 1000.0 && 0.0 < point[1] && point[1] < 1000.0 {
                    let mut ext_str = String::from_utf8_lossy(getline(&mut iss, b'/').unwrap_or_default()).into_owned();

                    if ext_str.is_empty() {
                        ext_str = if def_ext.is_empty() { "PNG" } else { def_ext }.to_string();
                    }

                    // check validity of extention
                    ext_str.make_ascii_uppercase();
                    let mut format = GCodeThumbnailsFormat::PNG;
                    if !ConfigOptionEnum::<GCodeThumbnailsFormat>::from_string(&ext_str, &mut format) {
                        format = GCodeThumbnailsFormat::PNG;
                        errors = errors.with(ThumbnailError::InvalidExt);
                    }

                    thumbnails_list.push((format, point));
                } else {
                    errors = errors.with(ThumbnailError::OutOfRange);
                }
                continue;
            }
        }
        errors = errors.with(ThumbnailError::InvalidVal);
    }

    (thumbnails_list, errors)
}

/// Thumbnails.cpp:595-607 `std::string get_error_string(const ThumbnailErrors& errors)`
pub fn get_error_string(errors: &ThumbnailErrors) -> String {
    let mut error_str = String::new();

    if errors.has(ThumbnailError::InvalidVal) {
        error_str += "\n - Invalid input format. Expected vector of dimensions in the following format: \"XxY/EXT, XxY/EXT, ...\"";
    }
    if errors.has(ThumbnailError::OutOfRange) {
        error_str += "\n - Input value is out of range";
    }
    if errors.has(ThumbnailError::InvalidExt) {
        error_str += "\n - Some extension in the input is invalid";
    }

    error_str
}
