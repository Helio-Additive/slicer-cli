//! Run files with the settings and flags of the bambu engine.
mod run_config;

#[test]
fn every_value_says_the_same() {
    run_config::every_value_says_the_same("bambu");
}

#[test]
fn the_committed_schema_is_current() {
    run_config::the_committed_schema_is_current("bambu");
}
