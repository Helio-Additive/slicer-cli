//! R1038: the port's expat emulation (format/bbs_3mf.rs `expat_parse`, the SAX driver the 3MF readers use) against
//! the real libexpat as the pinned engine drives it (tests/data/expat_semantics/gen.cpp, linked with slicer_cli's
//! link line): sixteen crafted documents (attribute-value normalisation of TAB / LF / CR / CRLF, character
//! references kept, the five predefined entities, line ends in character data, CDATA, numeric references, nesting
//! with mixed content, an XML declaration with a comment and a processing instruction, UTF-8, and the errors
//! "undefined entity", "mismatched tag", "junk after document element", "no element found", "duplicate attribute"
//! with their line numbers; internal entities a DTD declares, which expat expands in text and attributes). Every event, hex-encoded, equal; consecutive character data merged on both sides.
use libslic3r::format::bbs_3mf::{expat_parse, SaxEvent};

fn hex(s: &str) -> String {
    if s.is_empty() {
        return "-".into();
    }
    s.bytes().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn expat_parse_matches_libexpat() {
    let docs: [&[u8]; 18] = [
        b"<a v=\"x\ty\nz\r\nw\rq\"/>",
        b"<a v=\"x&#9;y&#10;z&#13;w&#x20;e\"/>",
        b"<a v=\"&amp;&lt;&gt;&quot;&apos;\">&amp;&lt;&gt;&quot;&apos;</a>",
        b"<a>l1\r\nl2\rl3\nl4</a>",
        b"<a><![CDATA[x<y & z\r\nw]]></a>",
        b"<a>&#x41;&#66;&#x00e9;</a>",
        b"<r><o id=\"1\">t1<m k='v' j=\"w\"/>t2</o>\n<o id=\"2\"/></r>",
        b"<a>&foo;</a>",
        b"<a></b>",
        b"<a/><b/>",
        b"<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!-- c -->\n<?pi x?>\n<a b=\"1\"/>",
        b"",
        b"<a x=\"1\" x=\"2\"/>",
        "<a>\u{e9}\u{20ac}</a>".as_bytes(),
        b"<a>\n<b>\n<c></d>\n</b></a>",
        b"<metadata key=\"Title\">  spaced \t text  </metadata>",
        b"<!DOCTYPE a [<!ENTITY foo \"bar\"><!ENTITY q 'x&amp;y'>]><a v=\"&foo;-&q;\">&foo;&q;</a>",
        b"<!DOCTYPE a [<!ENTITY foo \"bar\">]><a>&baz;</a>",
    ];
    let want = std::fs::read_to_string(format!("{}/tests/data/expat_semantics/vectors.txt", env!("CARGO_MANIFEST_DIR"))).unwrap();
    let want: Vec<&str> = want.lines().collect();
    let mut failures = Vec::new();
    for (i, doc) in docs.iter().enumerate() {
        let mut line = format!("{i}");
        let mut pending: Option<String> = None;
        let result = expat_parse(doc, &mut |event| {
            match event {
                SaxEvent::Characters(s) => pending.get_or_insert_with(String::new).push_str(s),
                SaxEvent::Start(name, atts) => {
                    if let Some(p) = pending.take() {
                        line += &format!(" C:{}", hex(&p));
                    }
                    line += &format!(" S:{}", hex(name));
                    for (k, v) in atts {
                        line += &format!("|{}={}", hex(k), hex(v));
                    }
                }
                SaxEvent::End(name) => {
                    if let Some(p) = pending.take() {
                        line += &format!(" C:{}", hex(&p));
                    }
                    line += &format!(" E:{}", hex(name));
                }
            }
            true
        });
        if let Some(p) = pending.take() {
            line += &format!(" C:{}", hex(&p));
        }
        if let Err(e) = result {
            line += &format!(" ERR:{}:{}", hex(&e.message), e.line);
        }
        if want.get(i) != Some(&line.as_str()) {
            failures.push(format!("doc {i}:\n  rust {line}\n  c++  {}", want.get(i).unwrap_or(&"<none>")));
        }
    }
    assert_eq!(want.len(), docs.len());
    assert!(failures.is_empty(), "{} of {} differ:\n{}", failures.len(), docs.len(), failures.join("\n"));
}
