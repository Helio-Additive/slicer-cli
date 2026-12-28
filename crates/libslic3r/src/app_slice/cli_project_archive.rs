//! src/cli_project_archive.cpp: what a project archive holds, read without loading it.

use std::io::Read;
use std::path::Path;

/// src/cli_project_archive.hpp:20-21: the largest member `read_zip_member` reads by default.
const MAX_MEMBER_SIZE: u64 = 64 * 1024 * 1024;

/// src/cli_project_archive.cpp:24-44 `read_zip_member`: one member of a zip archive, its name compared without
/// case and with either slash. `None` when the archive or the member cannot be read, or the member is larger
/// than the limit.
pub fn read_zip_member(archive: &Path, member: &str) -> Option<Vec<u8>> {
    let mut zip = zip::ZipArchive::new(std::fs::File::open(archive).ok()?).ok()?;
    // The first member of that name, in the archive's order.
    let index = (0..zip.len()).find(|&index| {
        zip.by_index_raw(index).is_ok_and(|entry| entry.name().replace('\\', "/").eq_ignore_ascii_case(member))
    })?;
    let mut entry = zip.by_index(index).ok()?;
    if entry.size() > MAX_MEMBER_SIZE {
        return None;
    }
    let mut content = Vec::with_capacity(entry.size() as usize);
    entry.read_to_end(&mut content).ok()?;
    Some(content)
}

/// src/cli_project_archive.cpp:47-68 `zip_member_readable`: whether a member unpacks with a matching checksum, whatever its
/// size.
pub fn zip_member_unpacks(archive: &Path, member: &str) -> bool {
    let Some(mut zip) = std::fs::File::open(archive).ok().and_then(|file| zip::ZipArchive::new(file).ok()) else { return false };
    let index = (0..zip.len()).find(|&index| {
        zip.by_index_raw(index).is_ok_and(|entry| entry.name().replace('\\', "/").eq_ignore_ascii_case(member))
    });
    index.is_some_and(|index| zip.by_index(index).is_ok_and(|mut entry| std::io::copy(&mut entry, &mut std::io::sink()).is_ok()))
}

/// src/cli_project_archive.cpp:73-94 `count_3mf_plates`: the plates a project declares, one `<plate>` element
/// each in `Metadata/model_settings.config` (what `load_bbs_3mf` builds its PlateData list from); 0 when the file
/// declares none.
pub fn count_3mf_plates(path: &Path) -> i32 {
    let Some(settings) = read_zip_member(path, "Metadata/model_settings.config") else {
        return 0;
    };
    count_plate_tags(&settings)
}

/// Every `<plate>` start tag, by XML name rules: the name ends at whitespace, `>` or `/`, so `<plate >` and a
/// tag with attributes count and `<plates>` does not; comments are skipped.
fn count_plate_tags(settings: &[u8]) -> i32 {
    let find = |needle: &[u8], from: usize| -> Option<usize> {
        settings.get(from..)?.windows(needle.len()).position(|window| window == needle).map(|at| at + from)
    };
    let starts_with = |pos: usize, text: &[u8]| settings[pos..].starts_with(text);
    let mut plates = 0;
    let mut pos = 0;
    while let Some(at) = find(b"<", pos) {
        pos = at;
        if starts_with(pos, b"<!--") {
            let Some(end) = find(b"-->", pos + 4) else { break };
            pos = end + 3;
            continue;
        }
        if starts_with(pos, b"<plate") && pos + 6 < settings.len() {
            let next = settings[pos + 6];
            if matches!(next, b'>' | b'/' | b' ' | b'\t' | b'\r' | b'\n') {
                plates += 1;
            }
        }
        pos += 1;
    }
    plates
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    #[test]
    fn plate_tags_are_counted_by_their_name() {
        assert_eq!(count_plate_tags(b""), 0);
        assert_eq!(count_plate_tags(b"<config><plate><metadata key=\"plater_id\" value=\"1\"/></plate></config>"), 1);
        // `<plates>` is another name; a tag with attributes, one closed at once and one with a line end count.
        assert_eq!(count_plate_tags(b"<plates><plate id=\"1\"/><plate/><plate\n></plate><plater/></plates>"), 3);
        // A comment is skipped, and an open one ends the count.
        assert_eq!(count_plate_tags(b"<!-- <plate> --><plate>"), 1);
        assert_eq!(count_plate_tags(b"<plate><!-- <plate>"), 1);
        // Nothing follows the name.
        assert_eq!(count_plate_tags(b"<plate"), 0);
    }

    #[test]
    fn a_member_is_found_without_case_and_with_either_slash() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("two-plates.3mf");
        let mut zip = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
        zip.start_file("metadata\\Model_settings.config", zip::write::FileOptions::default()).unwrap();
        zip.write_all(b"<config><plate></plate><plate></plate></config>").unwrap();
        zip.finish().unwrap();
        assert_eq!(count_3mf_plates(&path), 2);
        assert!(read_zip_member(&path, "Metadata/project_settings.config").is_none());
        assert_eq!(count_3mf_plates(&dir.path().join("missing.3mf")), 0);
    }
}
