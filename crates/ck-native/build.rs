fn main() {
    let h = std::process::Command::new("git")
        .args(["rev-parse", "--short=12", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_else(|| "unknown".into());
    println!("cargo:rustc-env=CK_NATIVE_GIT={h}");
    // Only paths that exist: cargo treats a missing one as always stale. In a
    // linked worktree `.git` is a file, so ask git where HEAD is; with no git at
    // all (a synced source copy) there is nothing to watch.
    let head = "../../.git/HEAD";
    let head = if std::path::Path::new(head).exists() {
        Some(head.to_string())
    } else {
        std::process::Command::new("git")
            .args(["rev-parse", "--git-path", "HEAD"])
            .output()
            .ok()
            .filter(|o| o.status.success())
            .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
    };
    println!("cargo:rerun-if-changed={}", head.as_deref().unwrap_or("build.rs"));
}
