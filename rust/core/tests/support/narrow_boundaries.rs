use serde_json::{json, Value};

pub fn cases() -> Vec<(String, Value)> {
    let fixture: Value = serde_json::from_str(
        &std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../tests/fixtures/planning/narrowTurns/shippedRoute.json"),
        )
        .unwrap(),
    )
    .unwrap();
    let empty = "[meta]\nname=\"clearance\"\nyear=2026\nversion=1\n[field]\nlengthM=10\nwidthM=8\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n";
    let obstacle = format!(
        "{empty}\n[[obstacles]]\nid=\"block\"\nshape=\"rectangle\"\nminM=[4,3]\nmaxM=[5,4]\n"
    );
    let radius = (2.0 * 0.41275_f64.powi(2)).sqrt();
    let mut seed = 0x636c_6561_7261_6e63_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let mut cases = Vec::new();
    for index in 0..128 {
        let mut request = fixture["request"].clone();
        let x = if index % 2 == 0 { 2.0 } else { 3.8 + random() };
        let dx = 0.015 + 1.2 * random();
        let gap = radius + 0.001 + 0.21 * random();
        let end_gap = radius + 0.001 + 0.21 * random();
        let (y, end_y) = if index % 2 == 0 {
            (8.0 - gap, 8.0 - end_gap)
        } else {
            (4.0 + gap, 4.0 + end_gap)
        };
        request["start"] = json!({"x": x, "y": y, "heading": (random()-0.5)*6.0});
        request["targets"] = json!([{"x": x+dx, "y": end_y, "no_narrow_turns": true}]);
        request["keyframes"] = json!([{"seg": 1, "at": 1, "angle": (random()-0.5)*6.0}]);
        request["obstacle_margin_m"] = json!(match index % 4 {
            0 => 0.0,
            1 => 0.1,
            2 => 0.2,
            _ => 0.2 * random(),
        });
        request["samples"] = json!(241);
        if index == 0 {
            request["start"] = json!({"x": 2.0, "y": 7.4, "heading": 0.0});
            request["targets"] = json!([{"x": 2.6, "y": 7.4, "no_narrow_turns": true}]);
            request["keyframes"] = json!([{"seg": 1, "at": 1, "angle": 0.8}]);
            request["obstacle_margin_m"] = json!(0.1);
        }
        cases.push((
            if index % 2 == 0 {
                empty.to_owned()
            } else {
                obstacle.clone()
            },
            request,
        ));
    }
    cases
}
