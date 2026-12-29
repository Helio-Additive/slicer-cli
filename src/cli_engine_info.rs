//! The placed objects of a project and their ids (cli_engine_info.cpp), which `--engine-info` lists and `--skip-objects`,
//! `--simplify-objects` take.

use libslic3r::model::Model;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

/// Lines 17-50 `decode_entities`: the five entities and the numeric references; anything else is left as written.
fn decode_entities(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(at) = rest.find('&') {
        out.push_str(&rest[..at]);
        rest = &rest[at..];
        let Some(semi) = rest.find(';') else { break };
        let entity = &rest[1..semi];
        let decoded = match entity {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ => entity.strip_prefix('#').and_then(|digits| match digits.strip_prefix(['x', 'X']) {
                Some(hex) => u32::from_str_radix(hex, 16).ok(),
                None => digits.parse().ok(),
            }).and_then(char::from_u32),
        };
        match decoded {
            Some(c) => out.push(c),
            None => out.push_str(&rest[..=semi]),
        }
        rest = &rest[semi + 1..];
    }
    out + rest
}

fn xml_space(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\n' | '\r')
}

/// Lines 54-80 `attr`: the value of an attribute in the text of one tag, or nothing. The attributes are walked as XML spells
/// them, so text inside a quoted value never passes for a name.
fn attr(tag: &str, name: &str) -> String {
    let mut rest = tag.trim_start_matches(|c| !xml_space(c));
    loop {
        rest = rest.trim_start_matches(xml_space);
        if rest.is_empty() {
            return String::new();
        }
        let end = rest.find(|c| xml_space(c) || matches!(c, '=' | '/' | '>')).unwrap_or(rest.len());
        let attribute = &rest[..end];
        rest = rest[end..].trim_start_matches(xml_space);
        let Some(after) = rest.strip_prefix('=') else {
            if attribute.is_empty() {
                let mut chars = rest.chars();
                chars.next();
                rest = chars.as_str();
            }
            continue;
        };
        let after = after.trim_start_matches(xml_space);
        let Some(quote) = after.chars().next().filter(|c| matches!(c, '"' | '\'')) else { return String::new() };
        let Some((value, next)) = after[1..].split_once(quote) else { return String::new() };
        if attribute == name {
            return decode_entities(value);
        }
        rest = next;
    }
}

/// Lines 82-91 `integer_or_null`.
fn integer_or_null(text: &str) -> Value {
    text.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']).parse::<i64>().map_or(Value::Null, Value::from)
}

/// Lines 95-165 `project_objects`: every placed instance of a project's `Metadata/model_settings.config`, in the file's order.
pub fn project_objects(xml: &str) -> Vec<Value> {
    let mut names: BTreeMap<String, String> = BTreeMap::new();
    // The instance's ids, and the object each entry is named after.
    let mut objects: Vec<(Value, String)> = Vec::new();
    let mut current_object = String::new();
    let (mut in_part, mut in_instance) = (false, false);
    let mut plate = 0;
    let (mut object_id, mut instance_id, mut identify_id) = (String::new(), String::new(), String::new());
    let mut rest = xml;
    while let Some(lt) = rest.find('<') {
        rest = &rest[lt..];
        if let Some(comment) = rest.strip_prefix("<!--") {
            let Some(end) = comment.find("-->") else { break };
            rest = &comment[end + 3..];
            continue;
        }
        // The tag ends at the first '>' outside a quoted value.
        let mut quote = None;
        let end = rest[1..].char_indices().find(|(_, c)| {
            match quote {
                Some(open) if *c == open => quote = None,
                Some(_) => {}
                None if matches!(c, '"' | '\'') => quote = Some(*c),
                None => return *c == '>',
            }
            false
        });
        let Some((end, _)) = end else { break };
        let tag = &rest[1..=end];
        rest = &rest[end + 2..];
        let name_end = tag.char_indices().find(|(at, c)| *at > 0 && (*c == '/' || xml_space(*c))).map_or(tag.len(), |(at, _)| at);
        match &tag[..name_end] {
            "object" => {
                current_object = attr(tag, "id");
                in_part = false;
            }
            "/object" => current_object.clear(),
            "part" => in_part = true,
            "/part" => in_part = false,
            "plate" => plate += 1,
            "model_instance" => {
                in_instance = true;
                object_id.clear();
                instance_id.clear();
                identify_id.clear();
            }
            "/model_instance" => {
                in_instance = false;
                let entry = json!({
                    "id": integer_or_null(&identify_id), "object": integer_or_null(&object_id), "instance": integer_or_null(&instance_id),
                    "plate": plate,
                });
                objects.push((entry, object_id.clone()));
            }
            "metadata" => {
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
    let named = |(mut entry, object): (Value, String)| {
        entry["name"] = names.get(&object).map_or(Value::Null, |name| name.clone().into());
        entry
    };
    objects.into_iter().map(named).collect()
}

/// Lines 167-173 `project_object_ids`.
pub fn project_object_ids(xml: &str) -> BTreeSet<i32> {
    project_objects(xml).iter().filter_map(|object| object["id"].as_i64()).map(|id| id as i32).collect()
}

/// Lines 175-200 `unknown_object_ids_refusal`: empty when every id of `wanted` is known.
pub fn unknown_object_ids_refusal(flag: &str, wanted: &[i32], known: &BTreeSet<i32>) -> String {
    let missing: BTreeSet<i32> = wanted.iter().copied().filter(|id| !known.contains(id)).collect();
    if missing.is_empty() {
        return String::new();
    }
    let list = |ids: &BTreeSet<i32>| ids.iter().map(i32::to_string).collect::<Vec<_>>().join(", ");
    // A plain model file gives its objects no id: the flags cannot name them.
    if known.iter().all(|id| *id == 0) {
        return format!(
            "{flag}: no object has id {}; this file gives its objects no ids (a plain model file). The flag takes the ids --engine-info lists for \
             a project 3MF",
            list(&missing)
        );
    }
    format!("{flag}: no object has id {}; the file's object ids are {}", list(&missing), list(known))
}

/// Lines 202-221 `known_object_ids`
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
    fn objects_are_named_after_their_own_metadata() {
        let xml = r#"<config><!-- <plate> --><object id="4"><metadata key="name" value="Left &gt; &#x41;&amp;&bad;"/>
            <part id="1"><metadata key="name" value="part"/></part></object><plate>
            <model_instance><metadata key='object_id' value = "4"/><metadata key="instance_id" value="0"/>
            <metadata key="identify_id" value="77"/></model_instance></plate><plate ><model_instance><metadata key="object_id" value="9"/></model_instance></plate></config>"#;
        assert_eq!(
            Value::from(project_objects(xml)),
            json!([{"id": 77, "object": 4, "instance": 0, "plate": 1, "name": "Left > A&&bad;"},
                   {"id": null, "object": 9, "instance": null, "plate": 2, "name": null}])
        );
        assert_eq!(project_object_ids(xml), BTreeSet::from([77]));
    }

    #[test]
    fn ids_no_object_has_are_named() {
        assert_eq!(unknown_object_ids_refusal("--skip-objects", &[3], &BTreeSet::from([3, 4])), "");
        assert_eq!(
            unknown_object_ids_refusal("--skip-objects", &[9, 5, 9], &BTreeSet::from([3, 4])),
            "--skip-objects: no object has id 5, 9; the file's object ids are 3, 4"
        );
        assert!(unknown_object_ids_refusal("--skip-objects", &[5], &BTreeSet::from([0])).contains("a plain model file"));
    }
}
