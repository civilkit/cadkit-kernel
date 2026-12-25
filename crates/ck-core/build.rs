// Links the wasm2c-compiled original kernel (differential-test oracle) when
// it is present. If the static library is missing the crate still builds;
// the differential tests are compiled out (they are gated on
// `cfg(ck_oracle)`, which is only set here when the library exists).
use std::path::Path;

fn main() {
    println!("cargo:rustc-check-cfg=cfg(ck_oracle)");
    let c2 = std::env::var("CK_ORACLE_DIR")
        .unwrap_or_else(|_| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../c2").to_string_lossy().into_owned());
    let lib = Path::new(&c2).join("libkerneloracle.a");
    // Cargo treats a missing rerun-if-changed path as always stale, which rebuilt
    // the workspace on every run where there is no oracle. Without the library,
    // watch its directory if there is one (so adding it is noticed); with no
    // directory either, `touch` this file after creating them.
    if lib.exists() {
        println!("cargo:rerun-if-changed={}", lib.display());
    } else if Path::new(&c2).is_dir() {
        println!("cargo:rerun-if-changed={c2}");
    } else {
        println!("cargo:rerun-if-changed=build.rs");
    }
    println!("cargo:rerun-if-env-changed=CK_ORACLE_DIR");
    // Native host builds only, and linked into the integration tests only -
    // never bundled into the ck-core rlib (it would leak into ck-wasm).
    let native = !std::env::var("TARGET").unwrap_or_default().starts_with("wasm32");
    if native && lib.exists() {
        println!("cargo:rustc-cfg=ck_oracle");
        println!("cargo:rustc-link-arg-tests={}", lib.display());
        // the C side needs libm
        println!("cargo:rustc-link-arg-tests=-lm");
    }
}
