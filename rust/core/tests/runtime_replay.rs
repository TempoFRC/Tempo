mod support;
use support::replay_scenarios as runtime_scenarios;

#[test]
fn lookahead_completion_timing_does_not_change_replay_commands() {
    for name in ["lookahead-replay"] {
        let path = format!(
            "{}/../../tests/fixtures/planning/interactions/{name}.json",
            env!("CARGO_MANIFEST_DIR")
        );
        let scenario = serde_json::from_str(
            &std::fs::read_to_string(&path).unwrap_or_else(|error| panic!("{path}: {error}")),
        )
        .unwrap();
        let expected = runtime_scenarios::check(&scenario).unwrap();
        for _ in 0..16 {
            assert_eq!(runtime_scenarios::check(&scenario).unwrap(), expected);
        }
    }
}
