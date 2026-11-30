// Pins what loading a game pack produces. Every pack the repository carries,
// plus a corpus of small valid and invalid packs, is loaded and dumped in full:
// the whole `GamePack` (geometry, ids, notes, mirrored copies, symmetry, the
// source tag) or the exact error. The dump is compared with
// tests/fixtures/planning/packLoad/packDump.txt, recorded from the loader as
// it stood before the single-pass parse, so any change to a loaded pack or to
// a validation outcome shows as a diff.
//
// TEMPO_PACK_DUMP_OUT=<path> writes the current dump to <path> and skips the
// comparison; the committed file is not rewritten by the test.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use tempo_core::field::{parse_game_pack, GamePack, Point2d};

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// directories whose `*.toml` files are game packs, relative to the repository root.
const PACK_DIRS: &[&str] = &[
    "assets/fields",
    "tests/fixtures/planning/fields",
    "python/tempo/packs",
    "website/public/examples",
];

fn pack_files() -> Vec<(String, String)> {
    let root = repo_root();
    let mut found = Vec::new();
    for dir in PACK_DIRS {
        let mut entries: Vec<_> = std::fs::read_dir(root.join(dir))
            .unwrap_or_else(|e| panic!("cannot list {dir}: {e}"))
            .map(|e| e.unwrap().path())
            .filter(|p| p.extension().is_some_and(|x| x == "toml"))
            .collect();
        entries.sort();
        for path in entries {
            let name = format!("{dir}/{}", path.file_name().unwrap().to_string_lossy());
            let text = std::fs::read_to_string(&path).unwrap();
            found.push((name, text));
        }
    }
    found
}

fn dump_pack(out: &mut String, pack: &GamePack) {
    writeln!(out, "{pack:#?}").unwrap();
    let c = pack.field_center();
    writeln!(
        out,
        "field_center={:?} symmetry={:?} default_avoid_mask={:#x} bounds={:?}",
        c,
        pack.symmetry(),
        pack.default_avoid_mask(),
        pack.coordinate_bounds()
    )
    .unwrap();
    let probe = Point2d::new(1.25, 2.5);
    writeln!(out, "mirror_point={:?}", pack.mirror_point(probe)).unwrap();
    let mut ids: Vec<&str> = pack
        .obstacles
        .iter()
        .map(|o| o.id.as_str())
        .chain(pack.terrain.iter().map(|t| t.obstacle.id.as_str()))
        .chain(pack.zones.iter().map(|z| z.id.as_str()))
        .chain(pack.avoid_zones.iter().map(|a| a.obstacle.id.as_str()))
        .collect();
    ids.sort_unstable();
    ids.dedup();
    for id in ids {
        writeln!(
            out,
            "  {id}: kind={:?} bounds={:?} terrain_idx={:?} avoid_idx={:?}",
            pack.element_kind(id),
            pack.element_bounds(id),
            pack.terrain_indices_by_id(id),
            pack.avoid_zone_index_by_id(id)
        )
        .unwrap();
    }
}

fn dump_text(out: &mut String, text: &str) {
    match parse_game_pack(text) {
        Ok(pack) => dump_pack(out, &pack),
        Err(e) => writeln!(out, "ERR {e:?}\n    display: {e}").unwrap(),
    }
}

const HEADER: &str = "[meta]\nname = \"t\"\nyear = 2026\nversion = 1\n";

fn valid_cases() -> Vec<(&'static str, String)> {
    let field = |origin: &str, sym: &str| {
        format!(
            "[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"{origin}\"\nsymmetry = \"{sym}\"\n"
        )
    };
    vec![
        (
            "minimal rotational",
            format!("{HEADER}{}", field("alwaysBlue", "rotational")),
        ),
        (
            "all shapes rotational",
            format!(
                "{HEADER}{}\n\
                 [[obstacles]]\nid = \"rect\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 3.0]\nnote = \"a note\"\n\
                 [[obstacles]]\nid = \"poly\"\ntype = \"polygon\"\nverticesM = [[3.0, 1.0], [4.0, 1.0], [3.5, 2.0]]\n\
                 [[obstacles]]\nid = \"disc\"\nshape = \"circle\"\ncenterM = [5.0, 4.0]\nradiusM = 0.5\n\
                 [[obstacles]]\nid = \"hex\"\nshape = \"polygon\"\nsides = 6\ncenterM = [6.0, 6.0]\ndiameterM = 1.0\nrotationDeg = 15.0\n\
                 [[obstacles]]\nid = \"red\"\nshape = \"rectangle\"\nminM = [12.0, 1.0]\nmaxM = [13.0, 2.0]\nalliance = \"red\"\n\
                 [[obstacles]]\nid = \"fixed\"\nshape = \"rectangle\"\nminM = [7.0, 7.0]\nmaxM = [7.5, 7.5]\nmirror = false\n\
                 [[terrain]]\nid = \"bump\"\nshape = \"rectangle\"\nminM = [8.0, 2.0]\nmaxM = [9.0, 3.0]\nmirrorH = \"bump2\"\nheightM = 0.1\ncrossable = true\n\
                 [[regions]]\nid = \"zone\"\nshape = \"rectangle\"\nminM = [0.0, 0.0]\nmaxM = [4.0, 8.0]\nalliance = \"blue\"\n\
                 [[regions]]\nid = \"neutral\"\nshape = \"rectangle\"\nminM = [6.0, 0.0]\nmaxM = [10.0, 8.0]\nalliance = \"neutral\"\n\
                 [[regions]]\nid = \"avoidOn\"\nshape = \"circle\"\ncenterM = [3.0, 6.0]\nradiusM = 0.7\neffect = \"avoid\"\n\
                 [[regions]]\nid = \"avoidOff\"\nshape = \"rectangle\"\nminM = [2.0, 4.0]\nmaxM = [2.5, 4.5]\neffect = \"avoid\"\nenabled = false\n",
                field("alwaysBlue", "rotational")
            ),
        ),
        (
            "mirror symmetry",
            format!(
                "{HEADER}{}\n\
                 [[obstacles]]\nid = \"post\"\nshape = \"polygon\"\nverticesM = [[2.0, 1.0], [3.0, 1.0], [2.5, 2.0]]\n\
                 [[terrain]]\nid = \"ramp\"\nshape = \"rectangle\"\nminM = [4.0, 1.0]\nmaxM = [5.0, 2.0]\n\
                 [[regions]]\nid = \"goal\"\nshape = \"circle\"\ncenterM = [2.0, 6.0]\nradiusM = 1.0\n\
                 [[regions]]\nid = \"keepOut\"\nshape = \"rectangle\"\nminM = [1.0, 3.0]\nmaxM = [1.5, 4.0]\neffect = \"avoid\"\n",
                field("alwaysBlue", "mirror")
            ),
        ),
        (
            "no symmetry",
            format!(
                "{HEADER}{}\n\
                 [[obstacles]]\nid = \"post\"\nshape = \"rectangle\"\nminM = [2.0, 1.0]\nmaxM = [3.0, 2.0]\n\
                 [[regions]]\nid = \"goal\"\nshape = \"rectangle\"\nminM = [2.0, 5.0]\nmaxM = [3.0, 6.0]\n",
                field("alwaysBlue", "none")
            ),
        ),
        (
            "field center origin",
            format!(
                "{HEADER}{}\n\
                 [[obstacles]]\nid = \"post\"\nshape = \"rectangle\"\nminM = [-5.0, -1.0]\nmaxM = [-4.0, 1.0]\n\
                 [[terrain]]\nid = \"bump\"\nshape = \"rectangle\"\nminM = [-2.0, 1.0]\nmaxM = [-1.0, 3.0]\nmirrorH = \"bumpFar\"\n\
                 [[regions]]\nid = \"home\"\nshape = \"rectangle\"\nminM = [-8.0, -4.0]\nmaxM = [-6.0, 4.0]\n",
                field("fieldCenter", "rotational")
            ),
        ),
        (
            "explicit field center",
            format!(
                "{HEADER}[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nfieldCenterM = [7.0, 3.5]\n\
                 [[obstacles]]\nid = \"post\"\nshape = \"rectangle\"\nminM = [2.0, 1.0]\nmaxM = [3.0, 2.0]\nmirrorH = \"postLow\"\n"
            ),
        ),
        (
            "explicit red half overrides derived",
            format!(
                "{HEADER}{}\n\
                 [[obstacles]]\nid = \"post\"\nshape = \"rectangle\"\nminM = [2.0, 1.0]\nmaxM = [3.0, 2.0]\n\
                 [[obstacles]]\nid = \"post\"\nshape = \"rectangle\"\nminM = [11.0, 5.0]\nmaxM = [12.0, 6.0]\nalliance = \"red\"\n",
                field("alwaysBlue", "rotational")
            ),
        ),
        (
            "tempoVersion and integer coordinates",
            "[meta]\nname = \"t\"\nyear = 2026\nversion = 1\ntempoVersion = \"1.0\"\n\
             [field]\nlengthM = 16\nwidthM = 8\norigin = \"alwaysBlue\"\n\
             [[obstacles]]\nid = \"a\"\nshape = \"rectangle\"\nminM = [1, 1]\nmaxM = [2, 2]\n"
                .to_string(),
        ),
        (
            "comments, literals and inline tables",
            "# header\nobstacles = [{ id = \"b\", shape = \"rectangle\", minM = [3.0, 1.0], maxM = [4.0, 2.0] }]\n\
             [meta]\nname = 't' # trailing\nyear = 2_026\nversion = 0x1\n\
             [field]\nlengthM = 1.6e1\nwidthM = 8.0\norigin = \"alwaysBlue\"\n\
             [[terrain]]\nid = \"a\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n"
                .to_string(),
        ),
        (
            "legacy layout",
            "[meta]\nname = \"legacy\"\nyear = 2026\nschemaVersion = 1\ntempoVersion = \"1.0\"\n\
             [field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\n\
             [[field.obstacles]]\nid = \"post\"\ntype = \"rectangle\"\nminM = [2.0, 1.0]\nmaxM = [3.0, 2.0]\nalliance = \"blue\"\n\
             [[field.obstacles]]\nid = \"postRed\"\ntype = \"polygon\"\nverticesM = [[13.0, 6.0], [14.0, 6.0], [13.5, 7.0]]\nalliance = \"red\"\nnote = \"legacy note\"\n\
             [[field.zones]]\nid = \"zone\"\ntype = \"circle\"\ncenterM = [8.0, 4.0]\nradiusM = 1.0\n\
             [mirroring.alliance]\nstrategy = \"centerRotate\"\nfieldCenterM = [8.0, 4.0]\n\
             [mirroring.naming]\nallianceSwaps = [{ from = \"Blue\", to = \"Red\" }]\nsymmetrySwaps = [{ from = \"Left\", to = \"Right\" }]\n\
             [mirroring.asymmetric]\nelements = [\"post\"]\n"
                .to_string(),
        ),
    ]
}

fn invalid_cases() -> Vec<(&'static str, String)> {
    let field = "[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\n";
    let rect = |id: &str, extra: &str| {
        format!(
            "[[obstacles]]\nid = \"{id}\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n{extra}"
        )
    };
    vec![
        ("empty", String::new()),
        ("not toml", "this is = = not toml".to_string()),
        ("no meta", field.to_string()),
        ("no version", format!("[meta]\nname = \"t\"\nyear = 2026\n{field}")),
        (
            "wrong version",
            format!("[meta]\nname = \"t\"\nyear = 2026\nversion = 2\n{field}"),
        ),
        (
            "wrong version with unknown field",
            format!("[meta]\nname = \"t\"\nyear = 2026\nversion = 3\nfuture = true\n{field}[bogus]\nx = 1\n"),
        ),
        (
            "both version keys",
            format!("[meta]\nname = \"t\"\nyear = 2026\nversion = 1\nschemaVersion = 1\n{field}"),
        ),
        (
            "legacy wrong version",
            "[meta]\nname = \"t\"\nyear = 2026\nschemaVersion = 7\n[field]\nlengthM = 1.0\nwidthM = 1.0\norigin = \"alwaysBlue\"\n[mirroring.alliance]\nstrategy = \"centerRotate\"\n"
                .to_string(),
        ),
        (
            "unknown meta key",
            format!("[meta]\nname = \"t\"\nyear = 2026\nversion = 1\nauthor = \"x\"\n{field}"),
        ),
        (
            "unknown top-level table",
            format!("{HEADER}{field}[extra]\nk = 1\n"),
        ),
        (
            "unknown field key",
            format!("{HEADER}[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nspeed = 3\n"),
        ),
        (
            "unknown obstacle key",
            format!("{HEADER}{field}{}", rect("a", "color = \"red\"\n")),
        ),
        (
            "unknown terrain key",
            format!(
                "{HEADER}{field}[[terrain]]\nid = \"t\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\ncolor = \"red\"\n"
            ),
        ),
        (
            "incline and speed terrain keys are ignored",
            format!(
                "{HEADER}{field}[[terrain]]\nid = \"t\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\ncrossHeadingRad = 0.0\ncrossToleranceRad = 0.3\nrampUpM = 0.45\nflatM = 0.1\nrampDownM = 0.45\nheightM = 0.12\nmaxCrossSpeedMps = 1.5\ncrossable = true\n"
            ),
        ),
        (
            "unknown region key",
            format!(
                "{HEADER}{field}[[regions]]\nid = \"r\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\nefect = \"avoid\"\n"
            ),
        ),
        (
            "missing year",
            format!("[meta]\nname = \"t\"\nversion = 1\n{field}"),
        ),
        (
            "year not an integer",
            format!("[meta]\nname = \"t\"\nyear = \"x\"\nversion = 1\n{field}"),
        ),
        (
            "negative year",
            format!("[meta]\nname = \"t\"\nyear = -1\nversion = 1\n{field}"),
        ),
        ("bad origin", format!("{HEADER}[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"corner\"\n")),
        (
            "bad symmetry",
            format!("{HEADER}[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"spin\"\n"),
        ),
        ("missing width", format!("{HEADER}[field]\nlengthM = 16.0\norigin = \"alwaysBlue\"\n")),
        (
            "negative length",
            format!("{HEADER}[field]\nlengthM = -1.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\n"),
        ),
        (
            "nan length",
            format!("{HEADER}[field]\nlengthM = nan\nwidthM = 8.0\norigin = \"alwaysBlue\"\n"),
        ),
        (
            "field center outside",
            format!("{HEADER}[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nfieldCenterM = [20.0, 4.0]\n"),
        ),
        (
            "out of bounds",
            format!(
                "{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"rectangle\"\nminM = [15.0, 1.0]\nmaxM = [17.0, 2.0]\n"
            ),
        ),
        (
            "mirrored copy out of bounds",
            format!(
                "{HEADER}[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nfieldCenterM = [15.0, 4.0]\n{}",
                rect("a", "")
            ),
        ),
        (
            "duplicate obstacle id",
            format!("{HEADER}{field}{}{}", rect("a", ""), rect("a", "")),
        ),
        (
            "duplicate terrain id",
            format!(
                "{HEADER}{field}[[terrain]]\nid = \"t\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n[[terrain]]\nid = \"t\"\nshape = \"rectangle\"\nminM = [3.0, 1.0]\nmaxM = [4.0, 2.0]\n"
            ),
        ),
        (
            "mirror true on red",
            format!("{HEADER}{field}{}", rect("a", "alliance = \"red\"\nmirror = true\n")),
        ),
        (
            "mirrorH to itself",
            format!("{HEADER}{field}{}", rect("a", "mirrorH = \"a\"\n")),
        ),
        (
            "unknown shape",
            format!("{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"blob\"\n"),
        ),
        (
            "rectangle with radius",
            format!("{HEADER}{field}{}", rect("a", "radiusM = 1.0\n")),
        ),
        (
            "inverted rectangle",
            format!(
                "{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"rectangle\"\nminM = [3.0, 3.0]\nmaxM = [2.0, 2.0]\n"
            ),
        ),
        (
            "polygon with two vertices",
            format!(
                "{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"polygon\"\nverticesM = [[1.0, 1.0], [2.0, 2.0]]\n"
            ),
        ),
        (
            "bowtie polygon",
            format!(
                "{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"polygon\"\nverticesM = [[1.0, 1.0], [3.0, 3.0], [3.0, 1.0], [1.0, 3.0]]\n"
            ),
        ),
        (
            "circle without radius",
            format!(
                "{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"circle\"\ncenterM = [3.0, 3.0]\n"
            ),
        ),
        (
            "too many sides",
            format!(
                "{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"polygon\"\nsides = 99\ncenterM = [3.0, 3.0]\ndiameterM = 1.0\n"
            ),
        ),
        (
            "coordinate pair with a third element",
            format!(
                "{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"rectangle\"\nminM = [1.0, 1.0, 1.0]\nmaxM = [2.0, 2.0]\n"
            ),
        ),
        (
            "region with unknown effect",
            format!(
                "{HEADER}{field}[[regions]]\nid = \"a\"\nshape = \"rectangle\"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\neffect = \"boost\"\n"
            ),
        ),
        (
            "unknown alliance",
            format!("{HEADER}{field}{}", rect("a", "alliance = \"green\"\n")),
        ),
        (
            "truncated mid table",
            format!("{HEADER}{field}[[obstacles]]\nid = \"a\"\nshape = \"rect"),
        ),
        (
            "duplicate key",
            format!("{HEADER}{field}{}", rect("a", "id = \"b\"\n")),
        ),
        (
            "legacy unknown key",
            "[meta]\nname = \"t\"\nyear = 2026\nschemaVersion = 1\ntempoVersion = \"1\"\n[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nspeed = 1\n[mirroring.alliance]\nstrategy = \"centerRotate\"\n[mirroring.naming]\n"
                .to_string(),
        ),
    ]
}

fn too_many_terrain() -> String {
    let mut s = format!("{HEADER}[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n");
    for i in 0..65 {
        let x = 0.1 + 0.2 * (i % 60) as f64;
        let y = 0.5 + 1.0 * (i / 60) as f64;
        write!(
            s,
            "[[terrain]]\nid = \"t{i}\"\nshape = \"rectangle\"\nminM = [{x}, {y}]\nmaxM = [{}, {}]\n",
            x + 0.1,
            y + 0.5
        )
        .unwrap();
    }
    s
}

fn build_dump() -> String {
    let mut out = String::new();
    // distinct contents, with every path that carries them.
    let mut groups: Vec<(String, Vec<String>)> = Vec::new();
    for (name, text) in pack_files() {
        match groups.iter_mut().find(|(t, _)| *t == text) {
            Some((_, names)) => names.push(name),
            None => groups.push((text, vec![name])),
        }
    }
    groups.sort_by(|a, b| a.1[0].cmp(&b.1[0]));
    for (text, names) in &groups {
        writeln!(out, "== file {} ({} bytes)", names.join(", "), text.len()).unwrap();
        dump_text(&mut out, text);
    }
    for (name, text) in valid_cases().into_iter().chain(invalid_cases()) {
        writeln!(out, "== case {name}").unwrap();
        dump_text(&mut out, &text);
    }
    writeln!(out, "== case sixty-five terrain features").unwrap();
    dump_text(&mut out, &too_many_terrain());
    out
}

#[test]
fn loaded_packs_match_the_recorded_dump() {
    let dump = build_dump();
    if let Ok(path) = std::env::var("TEMPO_PACK_DUMP_OUT") {
        std::fs::write(path, &dump).unwrap();
        return;
    }
    let recorded_path = repo_root().join("tests/fixtures/planning/packLoad/packDump.txt");
    let recorded = std::fs::read_to_string(&recorded_path)
        .unwrap_or_else(|e| panic!("cannot read {}: {e}", recorded_path.display()));
    // Snapshot bodies pin parsing results independently of source-file aliases.
    let actual_blocks: Vec<_> = dump.split("== ").skip(1).collect();
    for expected in recorded.split("== ").skip(1) {
        let (header, body) = expected.split_once('\n').unwrap();
        let names = header
            .strip_prefix("file ")
            .map(|files| files.rsplit_once(" (").unwrap().0);
        for name in names.map_or_else(|| vec![header], |files| files.split(", ").collect()) {
            assert!(
                names.is_none() || repo_root().join(name).is_file(),
                "recorded pack is missing: {name}"
            );
            let actual = actual_blocks.iter().find(|block| {
                let actual_header = block.split_once('\n').unwrap().0;
                if names.is_none() {
                    return actual_header == header;
                }
                actual_header.strip_prefix("file ").is_some_and(|files| {
                    files
                        .rsplit_once(" (")
                        .unwrap()
                        .0
                        .split(", ")
                        .any(|path| path == name)
                })
            });
            assert_eq!(
                actual.map(|block| block.split_once('\n').unwrap().1),
                Some(body),
                "pack parse differs from {}: {name}",
                recorded_path.display()
            );
        }
    }
}

#[test]
fn the_c_entry_point_loads_the_same_pack() {
    let mut texts: Vec<String> = pack_files().into_iter().map(|(_, t)| t).collect();
    texts.extend(valid_cases().into_iter().map(|(_, t)| t));
    for text in texts {
        let direct = parse_game_pack(&text).expect("valid pack");
        let handle = unsafe { tempo_core::ffi::tempo_load_pack(text.as_ptr(), text.len() as u32) };
        assert!(!handle.is_null());
        let via_ffi = unsafe { &*(handle as *const GamePack) };
        assert_eq!(format!("{direct:?}"), format!("{via_ffi:?}"));
        unsafe { tempo_core::ffi::tempo_free_pack(handle) };
    }
}
