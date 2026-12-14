//! A process that installs no engine gets no answer from `libslic3r`.

#[test]
fn nothing_installed_is_refused() {
    let asked = std::panic::catch_unwind(|| libslic3r::engine::engine().slic3r_version());
    if libslic3r::engine::BAMBU_PIN_ENGINE {
        // Built together with libslic3r's own tests (`cargo test --workspace`), whose feature makes
        // the pin's identity the answer when nothing is installed.
        assert_eq!(asked.expect("the pin's identity"), libslic3r_bambu::libslic3r_version::SLIC3R_VERSION);
        return;
    }
    let payload = asked.expect_err("no engine, no answer");
    let message = payload.downcast_ref::<String>().cloned().or_else(|| payload.downcast_ref::<&str>().map(|s| s.to_string()));
    assert_eq!(
        message.as_deref(),
        Some("libslic3r: no engine is installed. A program names its engine before it slices, as libslic3r_bambu::install() does.")
    );
}
