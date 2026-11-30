//! Portable generated-route measurements. `TEMPO_SCENARIO_OUTPUT` receives JSONL.

mod support;

use std::io::Write;
use std::time::Instant;
use support::planning_scenarios::{plan_digest, Scenario};
use tempo_core::pathfinding::PlanGraphCache;
use tempo_core::replanner::Replanner;

#[test]
#[ignore = "release-mode host and device measurement"]
fn generated_plan_measurements() {
    let count = std::env::var("TEMPO_SCENARIO_CASES").map_or(64, |s| s.parse::<u64>().unwrap());
    let first = std::env::var("TEMPO_SCENARIO_SEED").map_or(0, |s| s.parse::<u64>().unwrap());
    let full_profile = std::env::var_os("TEMPO_SCENARIO_PROFILE").is_some();
    let output = std::env::var("TEMPO_SCENARIO_OUTPUT").expect("TEMPO_SCENARIO_OUTPUT");
    let mut output = std::io::BufWriter::new(std::fs::File::create(output).unwrap());
    for seed in first..first + count {
        let mut case = Scenario::generate(seed);
        if std::env::var_os("TEMPO_SCENARIO_SINGLE").is_some() {
            case.targets.truncate(1);
            case.caps.truncate(1);
        }
        let config = case.config();
        let cache = PlanGraphCache::deferring();
        for warm in [false, true] {
            let began = Instant::now();
            let plan =
                Replanner::plan_route_cached_with_waypoints(&config, case.start, Some(&cache));
            let elapsed_ns = began.elapsed().as_nanos() as u64;
            let (digest, duration, times, profile) =
                plan.map_or((None, None, Vec::new(), None), |(plan, times)| {
                    (
                        Some(plan_digest(&plan)),
                        Some(format!("{:016x}", plan.duration_s().to_bits())),
                        times
                            .into_iter()
                            .map(|t| format!("{:016x}", t.to_bits()))
                            .collect(),
                        full_profile.then(|| {
                            let debug = format!("{plan:?}");
                            format!(
                                "{}; {:?}",
                                debug.split(", foot_chunks:").next().unwrap(),
                                plan.narrow_turn_warning()
                            )
                        }),
                    )
                });
            writeln!(
                output,
                "{}",
                serde_json::json!({"seed":seed, "warm":warm,
                "ns":elapsed_ns, "digest":digest, "duration":duration, "times":times,
                "profile":profile})
            )
            .unwrap();
        }
    }
}
