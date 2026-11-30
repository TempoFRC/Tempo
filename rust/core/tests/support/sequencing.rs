use std::path::PathBuf;

pub fn path(id: &str, kind: &str) -> PathBuf {
    let stem = match id {
        "aim" => "aim",
        "custom-avoid" => "customAvoid",
        "endwhen" => "endWhen",
        "extension" => "extension",
        "flipped-keepin" => "flippedKeepIn",
        "flipped" => "flipped",
        "geometric" => "geometric",
        "giveup-failcase" => "giveUpFailure",
        "heading" => "heading",
        "hooked" => "hooked",
        "hooks-blocking" => "blockingHooks",
        "junctions" => "junctions",
        "keepin" => "keepIn",
        "merged-during" => "mergedDuring",
        "merged-three" => "mergedThree",
        "overrides" => "overrides",
        "pathtight" => "pathTight",
        "required" => "required",
        "single-leg" => "singleLeg",
        "skip-doomed" => "skipDoomed",
        "speeds" => "speeds",
        "tolerance" => "tolerance",
        "triggers" => "triggers",
        _ => panic!("unknown recorded route {id}"),
    };
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/sequencing")
        .join(format!("{stem}.{kind}.json"))
}
