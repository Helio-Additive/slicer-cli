//! Time utilities for timestamps and time formatting
//!
//! 1:1 port of BambuStudio `src/libslic3r/Time.{hpp,cpp}`.
//!
//! C++ Reference:
//! - Time.hpp (lines 1-68)
//! - Time.cpp (lines 1-244)
//!
//! Notes on type mapping:
//! - C++ `time_t` is a signed integer (64-bit on the target platforms). We map
//!   it to `i64` so that the `time_t(-1)` failure sentinel and the
//!   `ret < time_t(0)` negative-time checks translate faithfully.
//! - The C++ strftime/strptime emulation (`__get_put_time_emulation`) plus the
//!   `_gmtime_r`/`_localtime_r`/`_mktime`/`_timegm` platform wrappers are
//!   implemented here using the `chrono` crate, which is wasm-safe and provides
//!   the same broken-down-time conversions as `<ctime>`.

use crate::{Error, Result};
use std::time::{SystemTime, UNIX_EPOCH};

// "YYYY-MM-DD at HH:MM::SS [UTC]"
// If TimeZone::utc is used with the conversion functions, it will append the
// UTC letters to the end.
// Time.cpp:22
// C++: static const constexpr char *const SLICER_UTC_TIME_FMT = "%Y-%m-%d at %T";
// Note: strftime's "%T" is equivalent to "%H:%M:%S"; chrono does not support
// "%T", so we expand it to its canonical form for byte-exact output.
const SLICER_UTC_TIME_FMT: &str = "%Y-%m-%d at %H:%M:%S";

// ISO8601Z representation of time, without time zone info
// Time.cpp:25
// C++: static const constexpr char *const ISO8601Z_TIME_FMT = "%Y%m%dT%H%M%SZ";
const ISO8601Z_TIME_FMT: &str = "%Y%m%dT%H%M%SZ";

/// Time zone specification
///
/// Time.hpp:14
/// C++: enum class TimeZone { local, utc };
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimeZone {
    /// Local time zone
    /// Time.hpp:14
    Local,

    /// UTC time zone
    /// Time.hpp:14
    Utc,
}

/// Time format specification
///
/// Time.hpp:15
/// C++: enum class TimeFormat { gcode, iso8601Z };
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimeFormat {
    /// G-code time format: "YYYY-MM-DD at HH:MM:SS"
    /// Time.hpp:15
    /// Time.cpp:22
    GCode,

    /// ISO8601Z format: "YYYYMMDDTHHMMSSZ"
    /// Time.hpp:15
    /// Time.cpp:25
    Iso8601Z,

    /// "YYYY-MM-DD HH:MM:SS" for human-readable display
    /// Time.hpp:16 (R1043 pin), Time.cpp:28
    Datetime,
}

// "YYYY-MM-DD HH:MM:SS" for human-readable display
// Time.cpp:28
// C++: static const constexpr char *const DATETIME_TIME_FMT = "%Y-%m-%d %H:%M:%S";
const DATETIME_TIME_FMT: &str = "%Y-%m-%d %H:%M:%S";

/// Time.cpp:27-35
/// C++: static const char * get_fmtstr(TimeFormat fmt)
/// C++: {
/// C++:     switch (fmt) {
/// C++:     case TimeFormat::gcode: return SLICER_UTC_TIME_FMT;
/// C++:     case TimeFormat::iso8601Z: return ISO8601Z_TIME_FMT;
/// C++:     }
/// C++:     return "";
/// C++: }
fn get_fmtstr(fmt: TimeFormat) -> &'static str {
    match fmt {
        TimeFormat::GCode => SLICER_UTC_TIME_FMT,
        TimeFormat::Iso8601Z => ISO8601Z_TIME_FMT,
        // Time.cpp:34
        TimeFormat::Datetime => DATETIME_TIME_FMT,
    }
}

/// `struct std::tm` (`<ctime>`): the broken-down time the Time.cpp helpers fill and read.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Tm {
    pub tm_sec: i32,
    pub tm_min: i32,
    pub tm_hour: i32,
    pub tm_mday: i32,
    pub tm_mon: i32,
    pub tm_year: i32,
    pub tm_wday: i32,
    pub tm_yday: i32,
    pub tm_isdst: i32,
}

/// Days from 1970-01-01 of a proleptic Gregorian date (month 1-12), the civil algorithm `timegm` / `gmtime_r` use.
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// Time.cpp 122-133 `_gmtime_r(const time_t *timep, struct tm *result)` (POSIX `gmtime_r`): the UTC broken-down time
/// of `t`, with the weekday and the day of the year; `tm_isdst` 0.
pub fn _gmtime_r(t: i64) -> Tm {
    let days = t.div_euclid(86_400);
    let secs = t.rem_euclid(86_400);
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + if m <= 2 { 1 } else { 0 };
    let yday = days - days_from_civil(y, 1, 1);
    Tm {
        tm_sec: (secs % 60) as i32,
        tm_min: ((secs / 60) % 60) as i32,
        tm_hour: (secs / 3600) as i32,
        tm_mday: d as i32,
        tm_mon: (m - 1) as i32,
        tm_year: (y - 1900) as i32,
        tm_wday: (days + 4).rem_euclid(7) as i32,
        tm_yday: yday as i32,
        tm_isdst: 0,
    }
}

/// Time.cpp 157-165 `_timegm(const struct std::tm *tms)` (POSIX `timegm`): the `time_t` of a UTC broken-down time,
/// out-of-range fields carried over (a month past 11 into the year, seconds into minutes, and so on).
pub fn _timegm(tms: &Tm) -> i64 {
    let mon = tms.tm_mon as i64;
    let year = tms.tm_year as i64 + 1900 + mon.div_euclid(12);
    let mon = mon.rem_euclid(12) + 1;
    let days = days_from_civil(year, mon, 1) + tms.tm_mday as i64 - 1;
    days * 86_400 + tms.tm_hour as i64 * 3600 + tms.tm_min as i64 * 60 + tms.tm_sec as i64
}

/// Time.cpp 135-148 `_localtime_r(const time_t *timep, struct tm *result)` (POSIX `localtime_r`): the local broken-down
/// time of `t` (the local time zone through chrono, as `<ctime>` reads TZ).
pub fn _localtime_r(t: i64) -> Tm {
    use chrono::{Datelike, Local, TimeZone as ChronoTimeZone, Timelike};
    let Some(dt) = Local.timestamp_opt(t, 0).single() else { return _gmtime_r(t) };
    let offset = dt.offset().local_minus_utc() as i64;
    // FIDELITY-NOTE: chrono does not say whether daylight saving time is in effect, so tm_isdst stays 0; the date and
    // time fields are localtime_r's.
    let _ = (dt.hour(), dt.day());
    _gmtime_r(t + offset)
}

/// Time.cpp 150-155 `_mktime(const struct std::tm *tms)` (`mktime`): the `time_t` of a local broken-down time; -1 when
/// it does not name one local time.
pub fn _mktime(tms: &Tm) -> i64 {
    use chrono::{Local, TimeZone as ChronoTimeZone};
    let naive_utc = _timegm(tms);
    let Some(naive) = chrono::DateTime::from_timestamp(naive_utc, 0).map(|d| d.naive_utc()) else { return -1 };
    match Local.from_local_datetime(&naive).earliest() {
        Some(dt) => dt.timestamp(),
        None => -1,
    }
}

/// Time.cpp 50-54 `sscanf_fmt_map`: the scanf format the emulated `strptime` reads each of Time.cpp's time formats with.
fn sscanf_fmt(fmt: &str) -> Option<(&'static str, &'static str)> {
    // (the literal parts around the six numbers, as `%04d-%02d-%02d at %02d:%02d:%02d` reads them)
    if fmt == "%Y-%m-%d at %T" || fmt == SLICER_UTC_TIME_FMT {
        Some(("-- at ::", ""))
    } else if fmt == "%Y-%m-%d at %T UTC" || fmt == format!("{SLICER_UTC_TIME_FMT} UTC") {
        Some(("-- at ::", " UTC"))
    } else if fmt == ISO8601Z_TIME_FMT {
        Some(("", "Z"))
    } else {
        None
    }
}

/// Time.cpp 56-73 `strptime(const char *str, const char *const fmt, std::tm *tms)` (the MSVC emulation over
/// `sscanf_fmt_map`): the six numbers of `str` read by the format's scanf pattern into a broken-down time (year since
/// 1900, month 0-11); `None` when the format is not in the map or fewer than six numbers match.
pub fn strptime(s: &str, fmt: &str) -> Option<Tm> {
    sscanf_fmt(fmt)?;
    let iso = fmt == ISO8601Z_TIME_FMT;
    // scanf's %d skips leading white space and reads an optional sign and digits; %04d / %02d read at most 4 / 2 chars.
    let bytes = s.as_bytes();
    let mut pos = 0usize;
    let mut read_int = |pos: &mut usize, width: usize| -> Option<i32> {
        while *pos < bytes.len() && (bytes[*pos] as char).is_ascii_whitespace() {
            *pos += 1;
        }
        let start = *pos;
        let mut end = start;
        if end < bytes.len() && (bytes[end] == b'-' || bytes[end] == b'+') {
            end += 1;
        }
        while end < bytes.len() && end - start < width && bytes[end].is_ascii_digit() {
            end += 1;
        }
        let text = std::str::from_utf8(&bytes[start..end]).ok()?;
        let v: i32 = text.parse().ok()?;
        *pos = end;
        Some(v)
    };
    let lit = |pos: &mut usize, text: &str| -> bool {
        for c in text.bytes() {
            if c == b' ' {
                // a space in a scanf format matches any amount of white space, none included
                while *pos < bytes.len() && (bytes[*pos] as char).is_ascii_whitespace() {
                    *pos += 1;
                }
                continue;
            }
            if *pos >= bytes.len() || bytes[*pos] != c {
                return false;
            }
            *pos += 1;
        }
        true
    };
    let (y, mo, d, h, mi, se);
    if iso {
        // "%04d%02d%02dT%02d%02d%02dZ"
        y = read_int(&mut pos, 4)?;
        mo = read_int(&mut pos, 2)?;
        d = read_int(&mut pos, 2)?;
        if !lit(&mut pos, "T") {
            return None;
        }
        h = read_int(&mut pos, 2)?;
        mi = read_int(&mut pos, 2)?;
        se = read_int(&mut pos, 2)?;
    } else {
        // "%04d-%02d-%02d at %02d:%02d:%02d[ UTC]"
        y = read_int(&mut pos, 4)?;
        if !lit(&mut pos, "-") {
            return None;
        }
        mo = read_int(&mut pos, 2)?;
        if !lit(&mut pos, "-") {
            return None;
        }
        d = read_int(&mut pos, 2)?;
        if !lit(&mut pos, " at ") {
            return None;
        }
        h = read_int(&mut pos, 2)?;
        if !lit(&mut pos, ":") {
            return None;
        }
        mi = read_int(&mut pos, 2)?;
        if !lit(&mut pos, ":") {
            return None;
        }
        se = read_int(&mut pos, 2)?;
    }
    Some(Tm { tm_year: y - 1900, tm_mon: mo - 1, tm_mday: d, tm_hour: h, tm_min: mi, tm_sec: se, ..Tm::default() })
}

/// Time.cpp 86-99 `put_time(const std::tm *tms, const char *fmt)` with its `operator<<` (`strftime` into a 200-character
/// buffer): `tms` formatted by `fmt` in the "C" locale.
pub fn put_time(tms: &Tm, fmt: &str) -> String {
    let date = chrono::NaiveDate::from_ymd_opt(tms.tm_year + 1900, (tms.tm_mon + 1) as u32, tms.tm_mday as u32);
    let time = chrono::NaiveTime::from_hms_opt(tms.tm_hour as u32, tms.tm_min as u32, tms.tm_sec as u32);
    match (date, time) {
        (Some(date), Some(time)) => {
            let out = chrono::NaiveDateTime::new(date, time).format(fmt).to_string();
            // strftime writes nothing when the result does not fit its 200-character buffer
            if out.len() >= 200 { String::new() } else { out }
        }
        _ => String::new(),
    }
}

/// Time.cpp:163-171
/// C++: std::string process_format(const char *fmt, TimeZone zone)
/// C++: {
/// C++:     std::string fmtstr(fmt);
/// C++:     if (fmtstr == SLICER_UTC_TIME_FMT && zone == TimeZone::utc)
/// C++:         fmtstr += " UTC";
/// C++:     return fmtstr;
/// C++: }
fn process_format(fmt: &str, zone: TimeZone) -> String {
    let mut fmtstr = fmt.to_string();

    if fmtstr == SLICER_UTC_TIME_FMT && zone == TimeZone::Utc {
        fmtstr.push_str(" UTC");
    }

    fmtstr
}

/// Get current UTC time as seconds since Unix epoch.
///
/// Time.hpp:11
/// C++: time_t get_current_time_utc();
///
/// Time.cpp:175-179
/// C++: time_t get_current_time_utc()
/// C++: {
/// C++:     using clk = std::chrono::system_clock;
/// C++:     return clk::to_time_t(clk::now());
/// C++: }
pub fn get_current_time_utc() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("System time before Unix epoch")
        .as_secs() as i64
}

/// Get current UTC time as milliseconds since Unix epoch.
///
/// Time.hpp:12
/// C++: time_t get_current_milliseconds_time_utc();
///
/// Time.cpp:181-188
/// C++: time_t get_current_milliseconds_time_utc()
/// C++: {
/// C++:     using clk = std::chrono::system_clock;
/// C++:     auto now = clk::now();
/// C++:     auto duration = now.time_since_epoch();
/// C++:     auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
/// C++:     return static_cast<time_t>(milliseconds);
/// C++: }
pub fn get_current_milliseconds_time_utc() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("System time before Unix epoch")
        .as_millis() as i64
}

/// Format a broken-down time (`chrono::DateTime`) with the given strftime-style
/// format string, using the "C" locale (i.e. chrono's default, locale-agnostic
/// formatting).
///
/// Time.cpp:190-196
/// C++: static std::string tm2str(const std::tm *tms, const char *fmt)
/// C++: {
/// C++:     std::stringstream ss;
/// C++:     ss.imbue(std::locale("C"));
/// C++:     ss << __get_put_time_emulation::put_time(tms, fmt);
/// C++:     return ss.str();
/// C++: }
fn tm2str<Tz: chrono::TimeZone>(tms: &chrono::DateTime<Tz>, fmt: &str) -> String
where
    Tz::Offset: std::fmt::Display,
{
    tms.format(fmt).to_string()
}

/// Convert `time_t` to a formatted string.
///
/// Time.hpp:19
/// C++: std::string time2str(const time_t &t, TimeZone zone, TimeFormat fmt);
///
/// Time.cpp:198-213
/// C++: std::string time2str(const time_t &t, TimeZone zone, TimeFormat fmt)
/// C++: {
/// C++:     std::string ret;
/// C++:     std::tm tms = {};
/// C++:     tms.tm_isdst = -1;
/// C++:     std::string fmtstr = process_format(get_fmtstr(fmt), zone);
/// C++:     switch (zone) {
/// C++:     case TimeZone::local:
/// C++:         ret = tm2str(_localtime_r(&t, &tms), fmtstr.c_str()); break;
/// C++:     case TimeZone::utc:
/// C++:         ret = tm2str(_gmtime_r(&t, &tms), fmtstr.c_str()); break;
/// C++:     }
/// C++:     return ret;
/// C++: }
pub fn time2str(t: i64, zone: TimeZone, fmt: TimeFormat) -> String {
    use chrono::{Local, TimeZone as ChronoTimeZone, Utc};

    // Time.cpp:203
    let fmtstr = process_format(get_fmtstr(fmt), zone);

    // Time.cpp:205-210
    match zone {
        // _localtime_r: time_t -> broken-down local time
        TimeZone::Local => {
            let tms = Local.timestamp_opt(t, 0).unwrap();
            tm2str(&tms, &fmtstr)
        }
        // _gmtime_r: time_t -> broken-down UTC time
        TimeZone::Utc => {
            let tms = Utc.timestamp_opt(t, 0).unwrap();
            tm2str(&tms, &fmtstr)
        }
    }
}

/// Convert the current time to a formatted string.
///
/// Time.hpp:21-24
/// C++: inline std::string time2str(TimeZone zone, TimeFormat fmt)
/// C++: {
/// C++:     return time2str(get_current_time_utc(), zone, fmt);
/// C++: }
pub fn time2str_now(zone: TimeZone, fmt: TimeFormat) -> String {
    time2str(get_current_time_utc(), zone, fmt)
}

/// Convert `time_t` to a UTC timestamp in G-code format.
///
/// Time.hpp:26-29
/// C++: inline std::string utc_timestamp(time_t t)
/// C++: {
/// C++:     return time2str(t, TimeZone::utc, TimeFormat::gcode);
/// C++: }
pub fn utc_timestamp(t: i64) -> String {
    time2str(t, TimeZone::Utc, TimeFormat::GCode)
}

/// Get the current UTC timestamp in G-code format.
///
/// Time.hpp:31-34
/// C++: inline std::string utc_timestamp()
/// C++: {
/// C++:     return utc_timestamp(get_current_time_utc());
/// C++: }
pub fn utc_timestamp_now() -> String {
    utc_timestamp(get_current_time_utc())
}

/// Inner string-to-time conversion. Parses the broken-down time from `stream`
/// using the strptime emulation, then converts it to a `time_t` according to
/// `zone`. Returns `time_t(-1)` on failure.
///
/// Time.cpp:215-231
/// C++: static time_t str2time(std::istream &stream, TimeZone zone, const char *fmt)
/// C++: {
/// C++:     std::tm tms = {};
/// C++:     tms.tm_isdst = -1;
/// C++:     stream >> __get_put_time_emulation::get_time(&tms, fmt);
/// C++:     time_t ret = time_t(-1);
/// C++:     switch (zone) {
/// C++:     case TimeZone::local: ret = _mktime(&tms); break;
/// C++:     case TimeZone::utc:   ret = _timegm(&tms); break;
/// C++:     }
/// C++:     if (stream.fail() || ret < time_t(0)) ret = time_t(-1);
/// C++:     return ret;
/// C++: }
fn str2time_stream(line: &str, zone: TimeZone, fmt: &str) -> i64 {
    use chrono::{Local, NaiveDateTime, TimeZone as ChronoTimeZone, Utc};

    // stream >> get_time(&tms, fmt): parse the broken-down time.
    // The emulation reads a single line (Time.cpp:97-106), so the entire input
    // (already a single line here) is matched against `fmt`. A parse failure
    // sets the stream failbit, which we model as the early return of
    // time_t(-1) below.
    let tms = match NaiveDateTime::parse_from_str(line, fmt) {
        Ok(tms) => tms,
        Err(_) => return -1, // stream.fail() => time_t(-1)
    };

    // time_t ret = time_t(-1);  followed by the zone switch.
    let ret = match zone {
        // _mktime: broken-down local time -> time_t
        TimeZone::Local => match Local.from_local_datetime(&tms).single() {
            Some(dt) => dt.timestamp(),
            None => -1, // mktime returns -1 on failure
        },
        // _timegm: broken-down UTC time -> time_t
        TimeZone::Utc => Utc.from_utc_datetime(&tms).timestamp(),
    };

    // if (stream.fail() || ret < time_t(0)) ret = time_t(-1);
    if ret < 0 {
        -1
    } else {
        ret
    }
}

/// Parse a time string to `time_t`. Returns `time_t(-1)` if parsing fails.
///
/// Returned as `Result` for ergonomic Rust error handling: `Ok(t)` mirrors a
/// non-negative `time_t`, while `Err(..)` mirrors the C++ `time_t(-1)` sentinel.
///
/// Time.hpp:37
/// C++: time_t str2time(const std::string &str, TimeZone zone, TimeFormat fmt);
///
/// Time.cpp:233-240
/// C++: time_t str2time(const std::string &str, TimeZone zone, TimeFormat fmt)
/// C++: {
/// C++:     std::string fmtstr = process_format(get_fmtstr(fmt), zone).c_str();
/// C++:     std::stringstream ss(str);
/// C++:     ss.imbue(std::locale("C"));
/// C++:     return str2time(ss, zone, fmtstr.c_str());
/// C++: }
pub fn str2time(s: &str, zone: TimeZone, fmt: TimeFormat) -> Result<i64> {
    // Time.cpp:235
    let fmtstr = process_format(get_fmtstr(fmt), zone);

    // The C++ reads the input via std::getline, consuming a single line. Mirror
    // that by taking the first line of the input.
    let line = s.lines().next().unwrap_or("");

    let ret = str2time_stream(line, zone, &fmtstr);

    if ret == -1 {
        Err(Error::ParseError(format!(
            "Failed to parse time string '{}'",
            s
        )))
    } else {
        Ok(ret)
    }
}

/// Convert `time_t` to an ISO8601 UTC timestamp.
///
/// Time.hpp:48-51
/// C++: inline std::string iso_utc_timestamp(time_t t)
/// C++: {
/// C++:     return time2str(t, TimeZone::utc, TimeFormat::iso8601Z);
/// C++: }
pub fn iso_utc_timestamp(t: i64) -> String {
    time2str(t, TimeZone::Utc, TimeFormat::Iso8601Z)
}

/// Get the current time as an ISO8601 UTC timestamp.
///
/// Time.hpp:53-56
/// C++: inline std::string iso_utc_timestamp()
/// C++: {
/// C++:     return iso_utc_timestamp(get_current_time_utc());
/// C++: }
pub fn iso_utc_timestamp_now() -> String {
    iso_utc_timestamp(get_current_time_utc())
}

/// Parse an ISO8601 UTC timestamp string to `time_t`.
///
/// Time.hpp:58-61
/// C++: inline time_t parse_iso_utc_timestamp(const std::string &str)
/// C++: {
/// C++:     return str2time(str, TimeZone::utc, TimeFormat::iso8601Z);
/// C++: }
pub fn parse_iso_utc_timestamp(s: &str) -> Result<i64> {
    str2time(s, TimeZone::Utc, TimeFormat::Iso8601Z)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_get_current_time() {
        let t = get_current_time_utc();
        // Should be a reasonable timestamp (after 2020)
        assert!(t > 1577836800); // Jan 1, 2020
    }

    #[test]
    fn test_get_current_milliseconds() {
        let ms = get_current_milliseconds_time_utc();
        let s = get_current_time_utc();
        // Milliseconds should be roughly 1000x seconds
        assert!(ms / 1000 >= s);
        assert!(ms / 1000 <= s + 1);
    }

    #[test]
    fn test_get_fmtstr() {
        assert_eq!(get_fmtstr(TimeFormat::GCode), "%Y-%m-%d at %H:%M:%S");
        assert_eq!(get_fmtstr(TimeFormat::Iso8601Z), "%Y%m%dT%H%M%SZ");
    }

    #[test]
    fn test_process_format() {
        // gcode + utc => " UTC" appended
        assert_eq!(
            process_format(get_fmtstr(TimeFormat::GCode), TimeZone::Utc),
            "%Y-%m-%d at %H:%M:%S UTC"
        );
        // gcode + local => unchanged
        assert_eq!(
            process_format(get_fmtstr(TimeFormat::GCode), TimeZone::Local),
            "%Y-%m-%d at %H:%M:%S"
        );
        // iso8601Z + utc => unchanged (not SLICER_UTC_TIME_FMT)
        assert_eq!(
            process_format(get_fmtstr(TimeFormat::Iso8601Z), TimeZone::Utc),
            "%Y%m%dT%H%M%SZ"
        );
    }

    #[test]
    fn test_time2str_gcode_utc() {
        let t = 1609459200; // 2021-01-01 00:00:00 UTC
        let s = time2str(t, TimeZone::Utc, TimeFormat::GCode);
        assert_eq!(s, "2021-01-01 at 00:00:00 UTC");
    }

    #[test]
    fn test_time2str_iso8601z() {
        let t = 1609459200; // 2021-01-01 00:00:00 UTC
        let s = time2str(t, TimeZone::Utc, TimeFormat::Iso8601Z);
        assert_eq!(s, "20210101T000000Z");
    }

    #[test]
    fn test_utc_timestamp() {
        let t = 1609459200;
        let s = utc_timestamp(t);
        assert_eq!(s, "2021-01-01 at 00:00:00 UTC");
    }

    #[test]
    fn test_iso_utc_timestamp() {
        let t = 1609459200;
        let s = iso_utc_timestamp(t);
        assert_eq!(s, "20210101T000000Z");
    }

    #[test]
    fn test_str2time_gcode_utc() {
        // gcode + utc requires the " UTC" suffix (process_format appends it).
        let s = "2021-01-01 at 00:00:00 UTC";
        let t = str2time(s, TimeZone::Utc, TimeFormat::GCode).unwrap();
        assert_eq!(t, 1609459200);
    }

    #[test]
    fn test_str2time_iso8601z() {
        let s = "20210101T000000Z";
        let t = str2time(s, TimeZone::Utc, TimeFormat::Iso8601Z).unwrap();
        assert_eq!(t, 1609459200);
    }

    #[test]
    fn test_parse_iso_utc_timestamp() {
        let s = "20210101T000000Z";
        let t = parse_iso_utc_timestamp(s).unwrap();
        assert_eq!(t, 1609459200);
    }

    #[test]
    fn test_round_trip_gcode() {
        let t = 1609459200;
        let s = utc_timestamp(t);
        let t2 = str2time(&s, TimeZone::Utc, TimeFormat::GCode).unwrap();
        assert_eq!(t, t2);
    }

    #[test]
    fn test_round_trip_iso8601() {
        let t = 1609459200;
        let s = iso_utc_timestamp(t);
        let t2 = parse_iso_utc_timestamp(&s).unwrap();
        assert_eq!(t, t2);
    }

    #[test]
    fn test_str2time_failure() {
        // Garbage input fails to parse => Err (time_t(-1)).
        assert!(str2time("not a time", TimeZone::Utc, TimeFormat::Iso8601Z).is_err());
    }
}

#[cfg(test)]
mod time_helpers_tests {
    use super::*;

    /// R1044: Time.cpp's `_gmtime_r`, `put_time` and `_timegm` against the pin's public functions that run them
    /// (tests/data/time_helpers: gen.cpp's `time2str(t, utc, ..)` for gcode, iso8601Z and datetime over 13 times, and
    /// `str2time(s, utc, ..)` over well-formed strings). The pin's `str2time` on macOS / Linux reads with the system
    /// `strptime`, not Time.cpp's MSVC emulation, so the malformed strings (where the two differ) are not compared.
    #[test]
    fn time_helpers_match_the_pin() {
        let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/time_helpers/vectors.txt")).unwrap();
        let mut checked = 0;
        for line in text.lines() {
            let (tag, rest) = line.split_once(' ').unwrap();
            let fields: Vec<&str> = rest.split('|').collect();
            match tag {
                "t" => {
                    let t: i64 = fields[0].parse().unwrap();
                    let tm = _gmtime_r(t);
                    let fmts = [TimeFormat::GCode, TimeFormat::Iso8601Z, TimeFormat::Datetime];
                    for (k, fmt) in fmts.into_iter().enumerate() {
                        assert_eq!(put_time(&tm, &process_format(get_fmtstr(fmt), TimeZone::Utc)), fields[k + 1], "{line}");
                    }
                    assert_eq!(_timegm(&tm), t, "{line}");
                    assert_eq!(time2str(t, TimeZone::Utc, TimeFormat::Datetime), fields[3], "{line}");
                    checked += 1;
                }
                "g" | "i" => {
                    let want: i64 = fields[1].parse().unwrap();
                    if want < 0 {
                        continue;
                    }
                    let fmt = if tag == "g" { process_format(get_fmtstr(TimeFormat::GCode), TimeZone::Utc) } else { ISO8601Z_TIME_FMT.to_string() };
                    let tm = strptime(fields[0], &fmt).unwrap_or_else(|| panic!("{line}"));
                    assert_eq!(_timegm(&tm), want, "{line}");
                    checked += 1;
                }
                _ => panic!("{line}"),
            }
        }
        assert_eq!(checked, 13 + 3 + 3);
    }
}
