// SPDX-License-Identifier: Apache-2.0
fn main() {
    let base = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap());
    // The simulation library is in the engine's target directory, one level
    // deeper for a cross build (x86 and arm64).
    let mut built = base.ancestors().nth(2).unwrap().join("target");
    let target = std::env::var("TARGET").unwrap();
    if target != std::env::var("HOST").unwrap() {
        built.push(target);
    }
    println!(
        "cargo:rustc-link-search=native={}",
        built.join("release").display()
    );
    println!("cargo:rustc-link-arg=/MANIFEST:EMBED");
    println!(
        "cargo:rustc-link-arg=/MANIFESTINPUT:{}",
        base.join("app.manifest").display()
    );
    // Resource 1: Explorer, the task bar and `set_icon` use it.
    println!("cargo:rerun-if-changed=SweeperSim.ico");
    if std::env::var_os("CARGO_CFG_WINDOWS").is_some() {
        winresource::WindowsResource::new()
            .set_icon("SweeperSim.ico")
            .set("ProductName", "SweeperSim")
            .set("FileDescription", "SweeperSim")
            .compile()
            .expect("compile the icon resource");
    }
}
