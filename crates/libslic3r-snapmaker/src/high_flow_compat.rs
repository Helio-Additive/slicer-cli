//! slic3r/GUI/HighFlowCompat.cpp (11-108), as src/cli_snapmaker.cpp:692-762 has it: whether a filament may go to a nozzle
//! with a high flow. The lists of materials are the application's own (AllowlistManager.cpp).

use std::path::{Path, PathBuf};

/// `HighFlowCompat::Level` and the material a sentence names.
pub enum HighFlowResult {
    Compatible,
    NotRecommended(String),
    Unsupported(String),
}

/// AllowlistManager.cpp: the section `high_flow` of the application's filament_allow_list.json.
pub struct HighFlowLists {
    unavailable: Vec<String>,
    not_recommended: Vec<String>,
}

impl HighFlowLists {
    /// `AllowlistManager::init`: no list at all when the file is missing or a part of it has another form.
    pub fn load(resources: Option<&Path>) -> Self {
        let path: Option<PathBuf> = resources.map(|root| root.join("profiles/Snapmaker/filament/filament_allow_list.json"));
        let root: Option<serde_json::Value> = path.and_then(|path| std::fs::read(path).ok()).and_then(|text| serde_json::from_slice(&text).ok());
        let sections = root.as_ref().filter(|root| root.get("schema_version").and_then(|v| v.as_i64()) == Some(1)).and_then(|root| root.get("sections")?.as_object());
        let well_formed = |sections: &&serde_json::Map<String, serde_json::Value>| {
            sections.values().all(|section| {
                section.as_object().is_some_and(|lists| lists.values().all(|list| list.as_array().is_some_and(|items| items.iter().all(|item| item.is_string()))))
            })
        };
        let high_flow = sections.filter(well_formed).and_then(|sections| sections.get("high_flow"));
        let list = |key: &str| {
            let items = high_flow.and_then(|section| section.get(key)?.as_array());
            items.into_iter().flatten().filter_map(|item| item.as_str().map(str::to_owned)).collect()
        };
        Self { unavailable: list("unavailable_filaments"), not_recommended: list("not_recommended_filaments") }
    }

    /// `HighFlowCompat::check`
    pub fn check(&self, filament_type: &str, preset_name: &str) -> HighFlowResult {
        let (material, name) = (normalize(filament_type), normalize(preset_name));
        if is_listed(&name, &self.unavailable) {
            return HighFlowResult::Unsupported(display_name(preset_name));
        }
        if ["cf", "gf"].iter().any(|fibre| has_token(&material, fibre) || has_token(&name, fibre)) {
            return HighFlowResult::NotRecommended("CF/GF filaments".to_owned());
        }
        if is_listed(&name, &self.not_recommended) {
            return HighFlowResult::NotRecommended(display_name(preset_name));
        }
        HighFlowResult::Compatible
    }
}

/// `std::isspace` of the C locale
fn is_space(ch: char) -> bool {
    matches!(ch, ' ' | '\t'..='\r')
}

/// Lower case, without white space at the ends, one space for each run of it.
fn normalize(value: &str) -> String {
    value.to_ascii_lowercase().split(is_space).filter(|word| !word.is_empty()).collect::<Vec<_>>().join(" ")
}

/// Whether `token` stands in `value` with no letter or digit beside it.
fn has_token(value: &str, token: &str) -> bool {
    let bytes = value.as_bytes();
    value.match_indices(token).any(|(position, _)| {
        let end = position + token.len();
        (position == 0 || !bytes[position - 1].is_ascii_alphanumeric()) && (end == bytes.len() || !bytes[end].is_ascii_alphanumeric())
    })
}

fn is_listed(name: &str, list: &[String]) -> bool {
    list.iter().map(|entry| normalize(entry)).any(|entry| !entry.is_empty() && name.contains(&entry))
}

/// The preset's name without its maker and its printer.
fn display_name(preset_name: &str) -> String {
    const VENDOR_PREFIX: &str = "snapmaker ";
    let mut name = preset_name;
    if normalize(preset_name).starts_with(VENDOR_PREFIX) {
        // The first character past the prefix that is no space.
        let rest = preset_name.get(VENDOR_PREFIX.len()..).map(|rest| rest.trim_start_matches(' '));
        name = rest.filter(|rest| !rest.is_empty()).unwrap_or(preset_name);
    }
    name.split(" @").next().unwrap_or(name).to_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_levels_of_the_applications_list() {
        let Some(resources) = crate::libslic3r_version::resources_of_the_pin() else { return };
        let lists = HighFlowLists::load(Some(&resources));
        let level = |material: &str, name: &str| match lists.check(material, name) {
            HighFlowResult::Compatible => "compatible".to_owned(),
            HighFlowResult::NotRecommended(what) => format!("not recommended: {what}"),
            HighFlowResult::Unsupported(what) => format!("unsupported: {what}"),
        };
        assert_eq!(level("PLA", "Snapmaker PLA SnapSpeed @U1"), "compatible");
        // 2.4.2 lists every TPU as unavailable; 2.4.1 named TPU 85A there and TPU 90A as not recommended.
        assert_eq!(level("TPU", "Snapmaker  TPU  85A @U1"), "unsupported: TPU  85A");
        assert_eq!(level("TPU", "Snapmaker TPU 90A @U1"), "unsupported: TPU 90A");
        assert_eq!(level("PLA", "Snapmaker PLA Wood @U1"), "not recommended: PLA Wood");
        assert_eq!(level("PETG-CF", "Generic"), "not recommended: CF/GF filaments");
        assert_eq!(level("PLA", "ABCF"), "compatible");
    }
}
