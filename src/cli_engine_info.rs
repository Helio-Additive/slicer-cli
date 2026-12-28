//! src/cli_engine_info.cpp: the object ids of a project, which `--skip-objects` and `--simplify-objects` name.

use std::collections::{BTreeMap, BTreeSet};

use libslic3r::model::Model;
use serde_json::{json, Value};

/// cli_engine_info.cpp 17-46 `decode_entities`: the five XML entities and the numeric references; anything else is left as it
/// is written.
fn decode_entities(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = rest.find('&') {
        out += &rest[..at];
        rest = &rest[at..];
        let Some(semi) = rest.find(';') else { break };
        let entity = &rest[1..semi];
        let number = |digits: &str, radix: u32| u32::from_str_radix(digits, radix).ok().and_then(char::from_u32);
        let decoded = match entity {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ => match entity.strip_prefix('#') {
                Some(code) => match code.strip_prefix(['x', 'X']) {
                    Some(hex) => number(hex, 16),
                    None => number(code, 10),
                },
                None => None,
            },
        };
        match decoded {
            Some(c) => out.push(c),
            None => out += &rest[..=semi],
        }
        rest = &rest[semi + 1..];
    }
    out + rest
}

fn xml_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | b'\r')
}

/// cli_engine_info.cpp 54-74 `attr`: the value of attribute `name` in the text of one XML tag, decoded, or the empty text.
fn attr(tag: &str, name: &str) -> String {
    let bytes = tag.as_bytes();
    let skip = |mut pos: usize, stop: &dyn Fn(u8) -> bool| {
        while pos < bytes.len() && !stop(bytes[pos]) {
            pos += 1;
        }
        pos
    };
    let mut pos = skip(0, &xml_space); // the tag's name
    while pos < bytes.len() {
        pos = skip(pos, &|c| !xml_space(c));
        let start = pos;
        pos = skip(pos, &|c| xml_space(c) || matches!(c, b'=' | b'/' | b'>'));
        let attribute = &tag[start..pos];
        pos = skip(pos, &|c| !xml_space(c));
        if bytes.get(pos) != Some(&b'=') {
            if attribute.is_empty() {
                pos += 1;
            }
            continue;
        }
        pos = skip(pos + 1, &|c| !xml_space(c));
        let Some(&quote) = bytes.get(pos).filter(|c| matches!(c, b'"' | b'\'')) else { return String::new() };
        let Some(length) = tag[pos + 1..].find(quote as char) else { return String::new() };
        let value = &tag[pos + 1..pos + 1 + length];
        if attribute == name {
            return decode_entities(value);
        }
        pos += length + 2;
    }
    String::new()
}

/// cli_engine_info.cpp 76-85 `integer_or_null`: `std::stoll` over the whole text.
fn integer_or_null(text: &str) -> Value {
    text.trim_start().parse::<i64>().map_or(Value::Null, Value::from)
}

/// cli_engine_info.cpp 89-155 `project_objects`: every `<model_instance>` of the plates of `Metadata/model_settings.config`, in
/// the order of the file, with the name of its object.
pub(crate) fn project_objects(xml: &str) -> Vec<Value> {
    let mut names: BTreeMap<String, String> = BTreeMap::new();
    let mut objects: Vec<Value> = Vec::new();
    let mut current_object = String::new();
    let (mut in_part, mut in_instance) = (false, false);
    let mut plate = 0;
    let (mut object_id, mut instance_id, mut identify_id) = (String::new(), String::new(), String::new());
    let mut pos = 0;
    while let Some(lt) = xml[pos..].find('<').map(|at| pos + at) {
        if xml[lt..].starts_with("<!--") {
            let Some(end) = xml[lt + 4..].find("-->") else { break };
            pos = lt + 4 + end + 3;
            continue;
        }
        // The tag ends at the first '>' outside a quoted value.
        let mut quote = None;
        let end = xml.as_bytes()[lt + 1..].iter().position(|&c| {
            match quote {
                Some(open) if open == c => quote = None,
                Some(_) => {}
                None if matches!(c, b'"' | b'\'') => quote = Some(c),
                None => return c == b'>',
            }
            false
        });
        let Some(gt) = end.map(|at| lt + 1 + at) else { break };
        let tag = &xml[lt + 1..gt];
        pos = gt + 1;
        match tag.split([' ', '\t', '\n', '\r']).next().map(|word| if word.len() > 1 { word.trim_end_matches('/') } else { word }) {
            Some("object") => {
                current_object = attr(tag, "id");
                in_part = false;
            }
            Some("/object") => current_object.clear(),
            Some("part") => in_part = true,
            Some("/part") => in_part = false,
            Some("plate") => plate += 1,
            Some("model_instance") => {
                in_instance = true;
                object_id.clear();
                instance_id.clear();
                identify_id.clear();
            }
            Some("/model_instance") => {
                in_instance = false;
                objects.push(json!({"id": integer_or_null(&identify_id), "object": integer_or_null(&object_id),
                    "instance": integer_or_null(&instance_id), "plate": plate, "name": object_id}));
            }
            Some("metadata") => {
                let (key, value) = (attr(tag, "key"), attr(tag, "value"));
                if in_instance {
                    match key.as_str() {
                        "object_id" => object_id = value,
                        "instance_id" => instance_id = value,
                        "identify_id" => identify_id = value,
                        _ => {}
                    }
                } else if !current_object.is_empty() && !in_part && key == "name" {
                    names.insert(current_object.clone(), value);
                }
            }
            _ => {}
        }
    }
    for object in &mut objects {
        object["name"] = object["name"].as_str().and_then(|id| names.get(id)).map_or(Value::Null, |name| name.as_str().into());
    }
    objects
}

/// cli_engine_info.cpp 157-163 `project_object_ids`
fn project_object_ids(xml: &str) -> impl Iterator<Item = i32> {
    project_objects(xml).into_iter().filter_map(|object| object["id"].as_i64().map(|id| id as i32))
}

/// cli_engine_info.cpp 165-186 `unknown_object_ids_refusal`
pub(crate) fn unknown_object_ids_refusal(flag: &str, wanted: &[i32], known: &BTreeSet<i32>) -> Option<String> {
    let missing: BTreeSet<i32> = wanted.iter().copied().filter(|id| !known.contains(id)).collect();
    if missing.is_empty() {
        return None;
    }
    let list = |values: &BTreeSet<i32>| values.iter().map(i32::to_string).collect::<Vec<_>>().join(", ");
    // A plain model file gives its objects no id (loaded_id 0): the flags cannot name them.
    Some(if known.iter().all(|id| *id == 0) {
        format!(
            "{flag}: no object has id {}; this file gives its objects no ids (a plain model file). The flag takes the ids --engine-info \
             lists for a project 3MF",
            list(&missing)
        )
    } else {
        format!("{flag}: no object has id {}; the file's object ids are {}", list(&missing), list(known))
    })
}

/// cli_engine_info.cpp 188-207 `known_object_ids`
pub(crate) fn known_object_ids(inputs: &[std::path::PathBuf], model: &Model) -> BTreeSet<i32> {
    let mut known = BTreeSet::new();
    for input in inputs {
        if !input.to_string_lossy().to_ascii_lowercase().ends_with(".3mf") {
            continue;
        }
        if let Some(settings) = libslic3r::app_slice::read_zip_member(input, "Metadata/model_settings.config") {
            known.extend(project_object_ids(&String::from_utf8_lossy(&settings)));
        }
    }
    // The loaded objects too; the loader's 0 for "no id" only when the run has no ids of a project.
    let project_ids = !known.is_empty();
    for instance in model.objects.iter().flat_map(|object| &object.instances) {
        if instance.loaded_id > 0 || !project_ids {
            known.insert(instance.loaded_id as i32);
        }
    }
    known
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_projects_objects_are_read_with_their_names() {
        let xml = r#"<config><object id="2"><metadata key="name" value="Left &gt; Right > &#65;"/><part id="1"><metadata key="name" value="part"/></part></object>
            <!-- <plate> --><plate><model_instance><metadata key="object_id" value="2"/><metadata key='instance_id' value = "0"/>
            <metadata key="identify_id" value="77"/></model_instance></plate></config>"#;
        assert_eq!(project_objects(xml), [json!({"id": 77, "object": 2, "instance": 0, "plate": 1, "name": "Left > Right > A"})]);
    }
}
