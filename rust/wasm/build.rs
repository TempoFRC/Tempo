use std::collections::BTreeSet;
use std::env;
use std::fs;
use std::io;
use std::path::{Component, Path, PathBuf};

const MANIFEST_PATH: &str = "rust/wasm/conformanceSources.txt";
const FNV_OFFSET_BASIS: u64 = 14_695_981_039_346_656_037;
const FNV_PRIME: u64 = 1_099_511_628_211;
const FIXED_INPUTS: &[&str] = &[
    "rust/.cargo/config.toml",
    "rust/Cargo.toml",
    "rust/core/Cargo.toml",
    "rust/wasm/Cargo.lock",
    "rust/wasm/Cargo.toml",
    "rust/wasm/build.rs",
    MANIFEST_PATH,
];
const SOURCE_ROOTS: &[&str] = &["rust/core/src", "rust/wasm/src", "rust/wasm/tests"];

fn main() {
    verify_fingerprint_vectors();

    let crate_dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let repo_root = crate_dir
        .parent()
        .and_then(Path::parent)
        .expect("wasm must remain at rust/wasm");
    let manifest_text = fs::read_to_string(repo_root.join(MANIFEST_PATH))
        .unwrap_or_else(|error| panic!("cannot read {MANIFEST_PATH}: {error}"));
    let discovered_sources = discover_allowed_sources(repo_root)
        .unwrap_or_else(|error| panic!("cannot discover allowed Rust sources: {error}"));
    let entries = validate_entries(&manifest_text, &discovered_sources)
        .unwrap_or_else(|error| panic!("invalid conformance source manifest: {error}"));

    let without_config = entries
        .iter()
        .filter(|entry| entry.as_str() != "rust/.cargo/config.toml")
        .cloned()
        .collect::<Vec<_>>()
        .join("\n");
    assert_eq!(
        validate_entries(&without_config, &discovered_sources).unwrap_err(),
        "missing fixed input 'rust/.cargo/config.toml'",
        "Cargo-config omission control must fail specifically",
    );

    let mut records = Vec::with_capacity(entries.len());
    for entry in &entries {
        let absolute = repo_root.join(entry);
        let metadata = fs::symlink_metadata(&absolute)
            .unwrap_or_else(|error| panic!("cannot stat manifest entry '{entry}': {error}"));
        assert!(
            !metadata.file_type().is_symlink(),
            "manifest entry must not be a symlink: '{entry}'"
        );
        assert!(
            metadata.is_file(),
            "manifest entry is not a file: '{entry}'"
        );
        let bytes = fs::read(&absolute)
            .unwrap_or_else(|error| panic!("cannot read manifest entry '{entry}': {error}"));
        records.push((entry.as_str(), bytes));
        println!("cargo:rerun-if-changed={}", absolute.display());
    }
    for source_root in SOURCE_ROOTS {
        println!(
            "cargo:rerun-if-changed={}",
            repo_root.join(source_root).display()
        );
    }
    let fingerprint = fingerprint(
        records
            .iter()
            .map(|(path, bytes)| (*path, bytes.as_slice())),
    );
    println!("cargo:rustc-env=TEMPO_WASM_CONFORMANCE_SOURCE_FINGERPRINT={fingerprint}");
}

pub(crate) fn validate_entries(
    text: &str,
    discovered_sources: &BTreeSet<String>,
) -> Result<Vec<String>, String> {
    let mut entries = Vec::new();
    let mut seen = BTreeSet::new();
    for (index, entry) in text.lines().enumerate() {
        if entry.is_empty() {
            return Err(format!("blank entry at line {}", index + 1));
        }
        if entry.trim() != entry {
            return Err(format!("whitespace-padded entry at line {}", index + 1));
        }
        if entry.contains('\\') {
            return Err(format!("backslash is forbidden in '{entry}'"));
        }
        if entry
            .split('/')
            .any(|segment| matches!(segment, "." | ".."))
        {
            return Err(format!("dot or parent segment is forbidden in '{entry}'"));
        }
        let path = Path::new(entry);
        if path.is_absolute()
            || path.components().any(|component| {
                matches!(
                    component,
                    Component::CurDir
                        | Component::ParentDir
                        | Component::RootDir
                        | Component::Prefix(_)
                )
            })
        {
            return Err(format!("absolute or traversing entry '{entry}'"));
        }
        if !seen.insert(entry.to_owned()) {
            return Err(format!("duplicate entry '{entry}'"));
        }
        entries.push(entry.to_owned());
    }
    if entries.windows(2).any(|pair| pair[0] >= pair[1]) {
        return Err("entries are not strictly sorted".to_owned());
    }
    for fixed in FIXED_INPUTS {
        if !seen.contains(*fixed) {
            return Err(format!("missing fixed input '{fixed}'"));
        }
    }
    let mut expected = discovered_sources.clone();
    expected.extend(FIXED_INPUTS.iter().map(|entry| (*entry).to_owned()));
    if seen != expected {
        let missing = expected.difference(&seen).cloned().collect::<Vec<_>>();
        let extra = seen.difference(&expected).cloned().collect::<Vec<_>>();
        return Err(format!(
            "WASM conformance source closure mismatch; missing={missing:?}; extra={extra:?}"
        ));
    }
    Ok(entries)
}

pub(crate) fn discover_rust_sources(
    repo_root: &Path,
    directory: &Path,
    output: &mut BTreeSet<String>,
) -> Result<(), io::Error> {
    let mut children = fs::read_dir(directory)?.collect::<Result<Vec<_>, _>>()?;
    children.sort_by_key(|entry| entry.file_name());
    for child in children {
        let path = child.path();
        let kind = child.file_type()?;
        if kind.is_symlink() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("symlink is forbidden in source closure: {}", path.display()),
            ));
        }
        if kind.is_dir() {
            discover_rust_sources(repo_root, &path, output)?;
        } else if kind.is_file() && path.extension().is_some_and(|extension| extension == "rs") {
            let relative = path.strip_prefix(repo_root).map_err(|_| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("source escaped repository root: {}", path.display()),
                )
            })?;
            output.insert(relative.to_string_lossy().replace('\\', "/"));
        }
    }
    Ok(())
}

pub(crate) fn discover_allowed_sources(repo_root: &Path) -> Result<BTreeSet<String>, io::Error> {
    let mut output = BTreeSet::new();
    for source_root in SOURCE_ROOTS {
        discover_rust_sources(repo_root, &repo_root.join(source_root), &mut output)?;
    }
    Ok(output)
}

fn fingerprint<'a>(records: impl IntoIterator<Item = (&'a str, &'a [u8])>) -> String {
    let mut hash = FNV_OFFSET_BASIS;
    for (path, bytes) in records {
        for byte in path
            .as_bytes()
            .iter()
            .copied()
            .chain([0])
            .chain(bytes.iter().copied())
            .chain([0xff])
        {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(FNV_PRIME);
        }
    }
    format!("{hash:016x}")
}

fn verify_fingerprint_vectors() {
    assert_eq!(fingerprint(std::iter::empty()), "cbf29ce484222325");
    assert_eq!(fingerprint([("a", b"b".as_slice())]), "ab4072820d3fd4d7");
    assert_eq!(
        fingerprint([("rust/é.rs", [0x00, 0xff, 0x0a].as_slice())]),
        "d7b7fe6a410b761d"
    );
    assert_eq!(
        fingerprint([("a", b"b".as_slice()), ("rust/é.rs", &[0x00, 0xff, 0x0a]),]),
        "bc29113244c94ccb",
    );
}
