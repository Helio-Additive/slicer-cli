//! The accessors of nlohmann::json that the command line reads its files with, and the texts of the exceptions they throw.

use std::collections::BTreeMap;

use libslic3r::config::nlohmann_type_name;
use serde_json::Value;

/// `json::value(key, default)`: the value under `key`, `None` without one. Only an object has it.
pub(crate) fn value<'a>(j: &'a Value, key: &str) -> Result<Option<&'a Value>, String> {
    match j {
        Value::Object(map) => Ok(map.get(key)),
        _ => Err(format!("[json.exception.type_error.306] cannot use value() with {}", nlohmann_type_name(j))),
    }
}

/// `json::at(key)`
pub(crate) fn at<'a>(j: &'a Value, key: &str) -> Result<&'a Value, String> {
    match j {
        Value::Object(map) => map.get(key).ok_or_else(|| format!("[json.exception.out_of_range.403] key '{key}' not found")),
        _ => Err(format!("[json.exception.type_error.304] cannot use at() with {}", nlohmann_type_name(j))),
    }
}

/// `json::operator[](index)` of a constant, below its `size()`.
pub(crate) fn entry(j: &Value, index: usize) -> Result<&Value, String> {
    match j {
        Value::Array(items) => Ok(&items[index]),
        _ => Err(format!("[json.exception.type_error.305] cannot use operator[] with a numeric argument with {}", nlohmann_type_name(j))),
    }
}

/// `json::size()`
pub(crate) fn size(j: &Value) -> usize {
    match j {
        Value::Null => 0,
        Value::Array(items) => items.len(),
        Value::Object(map) => map.len(),
        _ => 1,
    }
}

fn wrong_type(wanted: &str, j: &Value) -> String {
    format!("[json.exception.type_error.302] type must be {wanted}, but is {}", nlohmann_type_name(j))
}

/// `get<std::string>()`
pub(crate) fn text_of(j: &Value) -> Result<&str, String> {
    j.as_str().ok_or_else(|| wrong_type("string", j))
}

/// `get<double>()`
pub(crate) fn double_of(j: &Value) -> Result<f64, String> {
    j.as_f64().ok_or_else(|| wrong_type("number", j))
}

/// `get<float>()`: a boolean is a number too.
pub(crate) fn float_of(j: &Value) -> Result<f32, String> {
    match j {
        Value::Bool(on) => Ok(f32::from(u8::from(*on))),
        Value::Number(number) => Ok(match (number.as_u64(), number.as_i64()) {
            (Some(whole), _) => whole as f32,
            (None, Some(whole)) => whole as f32,
            (None, None) => number.as_f64().unwrap_or(0.) as f32,
        }),
        _ => Err(wrong_type("number", j)),
    }
}

/// `get<int>()`: a number is cut to an int, and a boolean is one too.
pub(crate) fn int_of(j: &Value) -> Result<i32, String> {
    match j {
        Value::Bool(on) => Ok(i32::from(*on)),
        Value::Number(number) => Ok(match number.as_i64().or_else(|| number.as_u64().map(|v| v as i64)) {
            Some(whole) => whole as i32,
            None => number.as_f64().unwrap_or(0.) as i32,
        }),
        _ => Err(wrong_type("number", j)),
    }
}

/// `get<bool>()`
pub(crate) fn bool_of(j: &Value) -> Result<bool, String> {
    j.as_bool().ok_or_else(|| wrong_type("boolean", j))
}

/// `get<std::vector<T>>()`, with the reading of its entries.
pub(crate) fn list_of<T>(j: &Value, entry_of: fn(&Value) -> Result<T, String>) -> Result<Vec<T>, String> {
    match j {
        Value::Array(items) => items.iter().map(entry_of).collect(),
        _ => Err(wrong_type("array", j)),
    }
}

/// `get<std::map<std::string, std::string>>()`
pub(crate) fn texts_of(j: &Value) -> Result<BTreeMap<String, String>, String> {
    match j {
        Value::Object(map) => map.iter().map(|(key, value)| Ok((key.clone(), text_of(value)?.to_owned()))).collect(),
        _ => Err(wrong_type("object", j)),
    }
}

pub(crate) fn int_or(j: &Value, key: &str, default: i32) -> Result<i32, String> {
    value(j, key)?.map_or(Ok(default), int_of)
}

pub(crate) fn double_or(j: &Value, key: &str, default: f64) -> Result<f64, String> {
    value(j, key)?.map_or(Ok(default), double_of)
}

/// `j.items()`: the elements of `j` with their keys, an index for those of a list.
pub(crate) fn items(j: &Value) -> Vec<(String, &Value)> {
    match j {
        Value::Object(map) => map.iter().map(|(key, value)| (key.clone(), value)).collect(),
        Value::Array(items) => items.iter().enumerate().map(|(index, value)| (index.to_string(), value)).collect(),
        _ => elements(j).into_iter().map(|value| (String::new(), value)).collect(),
    }
}

/// The elements a range-based loop over `j` visits.
pub(crate) fn elements(j: &Value) -> Vec<&Value> {
    match j {
        Value::Null => Vec::new(),
        Value::Array(items) => items.iter().collect(),
        Value::Object(map) => map.values().collect(),
        _ => vec![j],
    }
}
